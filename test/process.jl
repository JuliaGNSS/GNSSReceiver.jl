@testset "process with number of antennas $i" for i in [1, 4]
    samples = randn(Random.Xoshiro(1), ComplexF64, 20000, i)
    signal = GPSL1CA()
    signals = (signal,)
    key = get_signal_id(signal)
    bk = get_band_id(GNSSReceiver.signal_band(signal))
    sampling_freq = 5e6Hz

    receiver_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        num_ants = NumAnts(i),
    )

    acq_plans = (; key => plan_acquire(signal, float(sampling_freq), collect(1:32)))

    # Pure noise: no satellite clears acquisition's CFAR test.
    next_receiver_state = GNSSReceiver.process(
        receiver_state,
        acq_plans,
        (samples,),
        (signals,),
        sampling_freq,
        (0.0u"Hz",);
        num_ants = NumAnts(i),
    )

    @test length(get_tracked_sats(next_receiver_state.track_state)) == 0

    # Now seed one tracked satellite and confirm it survives a processing step. It is
    # built from the group's template, as acquisition hands satellites over, so for i > 1
    # it carries the `EigenBeamformer` post-correlation filter.
    track_state = add_satellite(
        receiver_state.track_state;
        prn = 1,
        group_key = key,
        code_phase = 0.0,
        carrier_doppler = 20.0u"Hz",
    )
    receiver_sat_states =
        (; key => Dictionary([1], [GNSSReceiver.ReceiverSatState(signal, 1)]))
    acquisition_buffers = NamedTuple{(bk,)}((GNSSReceiver.SampleBuffer(ComplexF64, 20000),))
    last_time_acquisition_ran = NamedTuple{(bk,)}((-Inf * 1.0u"s",))
    pvt = PVTSolution()

    receiver_state = ReceiverState(
        track_state,
        receiver_sat_states,
        acquisition_buffers,
        last_time_acquisition_ran,
        pvt,
        nothing,
        0,
        0.0u"s",
        -Inf * 1.0u"s",
        GNSSReceiver.DEFAULT_CODE_LOCK_CN0_THRESHOLD,
    )

    next_receiver_state = GNSSReceiver.process(
        receiver_state,
        acq_plans,
        (samples,),
        (signals,),
        sampling_freq,
        (0.0u"Hz",);
        num_ants = NumAnts(i),
    )

    @test length(get_tracked_sats(next_receiver_state.track_state)) == 1
end

# A due scalar solve with fewer than four PVT-ready satellites returns the previous
# solution unchanged, while still recording that the solve ran.
@testset "Scalar solve returns the previous solution without enough satellites" begin
    signal = GPSL1CA()
    receiver_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        num_ants = NumAnts(1),
    )
    pvt = PVTSolution()
    # No satellites are in lock, so nothing is PVT-ready and the previous solution
    # is returned as-is (same object). No solve has run yet, so the gate is open.
    pvt_out, pvt_status, last_time_pvt_ran = GNSSReceiver.update_navigation(
        get_tracking_loop(receiver_state.track_state),
        false,
        receiver_state.track_state,
        receiver_state.receiver_sat_states,
        pvt,
        1.0u"s",
        -Inf * u"s";
        sampling_freq = 5e6Hz,
    )
    @test pvt_out === pvt
    @test pvt_status == PositionVelocityTime.insufficient_observations
    @test last_time_pvt_ran == 1.0u"s"
end

# The scalar PVT cadence gate: a scalar solve runs (advancing
# `last_time_pvt_ran` to the current runtime) in the first chunk of each
# `pvt_update_interval` epoch.
@testset "process PVT cadence gate" begin
    signal = GPSL1CA()
    signals = (signal,)
    key = get_signal_id(signal)
    sampling_freq = 5e6Hz
    samples = randn(Random.Xoshiro(1), ComplexF64, 20000, 1)
    base = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        num_ants = NumAnts(1),
    )
    acq_plans = (; key => plan_acquire(signal, float(sampling_freq), collect(1:32)))

    with_pvt_timing(runtime, last_time_pvt_ran) = ReceiverState(
        base.track_state,
        base.receiver_sat_states,
        base.acquisition_buffers,
        base.last_time_acquisition_ran,
        base.pvt,
        base.pvt_status,
        base.navigation_update_index,
        runtime,
        last_time_pvt_ran,
        base.code_lock_cn0_threshold,
    )

    # Gate closed: still in the epoch of the last solve ⇒ `last_time_pvt_ran` unchanged.
    closed = GNSSReceiver.process(
        with_pvt_timing(4.996u"s", 4.9u"s"),
        acq_plans,
        (samples,),
        (signals,),
        sampling_freq,
        (0.0u"Hz",),
    )
    @test closed.last_time_pvt_ran == 4.9u"s"
    @test isnothing(closed.pvt_status)

    # Gate open: a new epoch began ⇒ a solve runs and `last_time_pvt_ran` advances
    # to runtime.
    opened = GNSSReceiver.process(
        with_pvt_timing(5.0u"s", 4.9u"s"),
        acq_plans,
        (samples,),
        (signals,),
        sampling_freq,
        (0.0u"Hz",),
    )
    @test opened.last_time_pvt_ran == 5.0u"s"
    @test opened.pvt_status == PositionVelocityTime.insufficient_observations
end

# Over a long run the scalar solves stay on the `pvt_update_interval` grid. The
# runtime is summed chunk by chunk in floating point, which lands a hair short of
# some boundaries; a gate on the elapsed time since the last solve deferred those
# solves by a chunk (every 100 ms / 104 ms with 4 ms chunks).
@testset "Scalar PVT solves stay on the epoch grid" begin
    signal = GPSL1CA()
    sampling_freq = 5e6Hz
    signal_duration = 20000 / sampling_freq # 4 ms
    state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        num_ants = NumAnts(1),
    )
    tracking_loop = get_tracking_loop(state.track_state)
    pvt = state.pvt
    runtime = 0.0u"s"
    last_time_pvt_ran = -Inf * u"s"
    solve_times = typeof(runtime)[]
    for _ in 1:1000
        pvt, _, solved_at = GNSSReceiver.update_navigation(
            tracking_loop,
            false,
            state.track_state,
            state.receiver_sat_states,
            pvt,
            runtime,
            last_time_pvt_ran;
            sampling_freq,
        )
        solved_at != last_time_pvt_ran && push!(solve_times, solved_at)
        last_time_pvt_ran = solved_at
        runtime += signal_duration
    end
    @test length(solve_times) == 40
    @test all(t -> isapprox(t, 0.1u"s"; atol = 1e-9u"s"), diff(solve_times))
end

@testset "The runtime stays on the sample grid" begin
    # A day of 4 ms chunks at 2.048 MHz. Summed, the chunk durations drift 16 µs off the
    # sample grid; counted in samples, the runtime is the day to the last bit.
    sampling_freq = 2.048e6Hz
    num_samples = 8192
    num_chunks = 21_600_000
    runtime = 0.0u"s"
    for _ = 1:num_chunks
        runtime = GNSSReceiver.advance_runtime(runtime, num_samples, sampling_freq)
    end
    @test runtime == num_chunks * num_samples / sampling_freq
    @test runtime == 86400.0u"s"
end

# Helpers for the reacquisition-path tests below. A satellite is "out of lock" once
# its code lock detector has accumulated out-of-lock time past its threshold; we build
# that state directly instead of driving many `update` calls through `process`.
# `time_out_of_lock` is the `ReceiverSatState`'s own out-of-lock timer, which gates
# the reacquisition back-off (`should_reacquire`) — pass a value past the first
# back-off step (200 ms) to make the sat eligible for reacquisition.
# Driven through `update` rather than written field by field, so it stays correct across a
# retuning of the stage timings (and across the struct layout, which now nests a
# `LockTimer`).
function out_of_lock_code_detector()
    detector = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30.0u"dBHz",
        # GPS L1 C/A's code period, which every timing is a multiple of.
        reference_integration_time = 1u"ms",
    )
    # Enough clean evidence to latch out of the pull-in stage, so the loop below only has to
    # spend the (tighter) steady-state allowance.
    for _ = 1:100
        detector = GNSSReceiver.update(detector, 45.0u"dBHz", 1u"ms", 4u"ms")
    end
    @assert GNSSReceiver.has_pulled_in(detector)
    while GNSSReceiver.is_in_lock(detector)
        detector = GNSSReceiver.update(detector, 0.0u"dBHz", 1u"ms", 4u"ms")
    end
    detector
end

function out_of_lock_sat_state(signal, prn; time_out_of_lock = 0.0u"s")
    GNSSReceiver.ReceiverSatState(
        prn,
        GNSSDecoderState(signal, prn),
        out_of_lock_code_detector(),
        GNSSReceiver.CarrierLockDetector(),
        0.0u"s",
        uconvert(u"s", float(time_out_of_lock)),
        0,
        false,
    )
end

# A single-group track state with one satellite seeded from the group's template, as
# acquisition hands satellites over.
function single_sat_track_state(signal, prn; num_ants = NumAnts(1))
    base = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        num_ants,
    )
    add_satellite(
        base.track_state;
        prn,
        group_key = get_signal_id(signal),
        code_phase = 0.0,
        carrier_doppler = 20.0u"Hz",
    )
end


# ---------------------------------------------------------------------------------------
# The ranging-readiness gate on the PVT solve. `is_in_lock` is deliberately generous
# through the acquisition → tracking handover so a converging satellite is kept rather than
# dropped and reacquired; `is_ranging_ready` is what stops that tolerance from leaking a
# code phase that is still walking the coarse acquisition estimate in — a pseudorange wrong
# by metres to tens of metres — into the solve. The gate decides what `pvt_signal_groups`
# hands the solve, so it is asserted there and not only on the detectors.
# ---------------------------------------------------------------------------------------

# GPS L1 C/A's code period, the reference integration time its detectors are configured in.
const PVT_GATE_REFERENCE_T = 1u"ms"

fresh_code_detector() = GNSSReceiver.CodeLockDetector(;
    cn0_threshold = 30.0u"dBHz",
    reference_integration_time = PVT_GATE_REFERENCE_T,
)

fresh_carrier_detector() =
    GNSSReceiver.CarrierLockDetector(; reference_integration_time = PVT_GATE_REFERENCE_T)

# Detectors driven to ranging readiness through `update` on healthy evidence, exactly as
# `out_of_lock_code_detector` above drives one to loss: the helper never touches a field, so
# it stays independent of the timer's layout, of its stage timings and of how ranging
# readiness is decided. The loop asks the detector instead of counting a fixed number of
# updates (~680 code periods of clean evidence on GPS L1 C/A today), so retuning the
# thresholds cannot silently turn this into a different test; the cap only stops a runaway
# loop if readiness became unreachable.
function ranging_ready_code_detector(; max_updates = 10_000)
    detector = fresh_code_detector()
    updates = 0
    while !GNSSReceiver.is_ranging_ready(detector)
        detector =
            GNSSReceiver.update(detector, 45.0u"dBHz", PVT_GATE_REFERENCE_T, 4u"ms")
        updates += 1
        @assert updates <= max_updates "code detector never reported ranging readiness"
    end
    detector
end

function ranging_ready_carrier_detector(; max_updates = 10_000)
    detector = fresh_carrier_detector()
    # The carrier loop reports itself phase-locked on every chunk.
    updates = 0
    while !GNSSReceiver.is_ranging_ready(detector)
        detector = GNSSReceiver.update(detector, true, 4u"ms")
        updates += 1
        @assert updates <= max_updates "carrier detector never reported ranging readiness"
    end
    detector
end

# A satellite that has been in lock long past `time_in_lock_before_calculating_pvt`, so the
# only thing the PVT gate can still object to is the state of its lock detectors.
function pvt_sat_state(
    signal,
    prn,
    code_lock_detector,
    carrier_lock_detector;
    time_in_lock = 5.0u"s",
    vector_controlled = false,
)
    GNSSReceiver.ReceiverSatState(
        prn,
        GNSSDecoderState(signal, prn),
        code_lock_detector,
        carrier_lock_detector,
        uconvert(u"s", float(time_in_lock)),
        0.0u"s",
        0,
        vector_controlled,
    )
end

@testset "is_ranging_ready on a ReceiverSatState needs both detectors" begin
    signal = GPSL1CA()
    ready_code = ranging_ready_code_detector()
    ready_carrier = ranging_ready_carrier_detector()
    fresh_code = fresh_code_detector()
    fresh_carrier = fresh_carrier_detector()

    # The per-detector premise of the test: driven detectors are ready, fresh ones are not.
    @test GNSSReceiver.is_ranging_ready(ready_code)
    @test GNSSReceiver.is_ranging_ready(ready_carrier)
    @test !GNSSReceiver.is_ranging_ready(fresh_code)
    @test !GNSSReceiver.is_ranging_ready(fresh_carrier)

    combinations = Dictionary(
        [(false, false), (true, false), (false, true), (true, true)],
        [
            pvt_sat_state(signal, 1, fresh_code, fresh_carrier),
            pvt_sat_state(signal, 1, ready_code, fresh_carrier),
            pvt_sat_state(signal, 1, fresh_code, ready_carrier),
            pvt_sat_state(signal, 1, ready_code, ready_carrier),
        ],
    )
    # An AND, not an OR and not just one of the two: only the state whose *both* detectors
    # have settled may be ranged on.
    for ((code_ready, carrier_ready), state) in pairs(combinations)
        @test GNSSReceiver.is_ranging_ready(state) == (code_ready && carrier_ready)
        # And ranging readiness is a strictly later gate than lock: every one of these
        # satellites is in lock, including the three that must not be ranged on.
        @test GNSSReceiver.is_in_lock(state)
    end

    # A vector-loop member is judged on its code detector alone, mirroring `is_in_lock`. The
    # navigation filter steers both its NCOs through an outage, so its code stays aligned
    # while its carrier phase-lock indicator is starved of prompts — ANDing the carrier latch
    # would permanently exclude a member that joined the loop before that latch fired.
    @test GNSSReceiver.is_ranging_ready(
        pvt_sat_state(signal, 1, ready_code, fresh_carrier; vector_controlled = true),
    )
    @test !GNSSReceiver.is_ranging_ready(
        pvt_sat_state(signal, 1, ready_code, fresh_carrier),
    )
    # But a member whose *code* detector has not settled is still not rangeable.
    @test !GNSSReceiver.is_ranging_ready(
        pvt_sat_state(signal, 1, fresh_code, ready_carrier; vector_controlled = true),
    )
end

# The observations `pvt_signal_observations` hands the solve for one GPS L1 C/A group.
pvt_group_sats(signal, sat_states, track_state, threshold) = collect(
    GNSSReceiver.pvt_signal_observations(
        track_state,
        (; get_signal_id(signal) => sat_states),
        threshold,
    )[get_signal_id(signal)],
)

@testset "pvt_signal_observations admits only ranging-ready satellites" begin
    signal = GPSL1CA()
    key = get_signal_id(signal)
    track_state = single_sat_track_state(signal, 5)
    time_in_lock_before_pvt = 2u"s"

    not_ready = pvt_sat_state(signal, 5, fresh_code_detector(), fresh_carrier_detector())
    ready = pvt_sat_state(
        signal,
        5,
        ranging_ready_code_detector(),
        ranging_ready_carrier_detector(),
    )
    # The two states differ in ranging readiness and in nothing else the gate looks at:
    # both are in lock and both are well past the time-in-lock threshold. So a satellite
    # kept by the handover tolerance is still refused a pseudorange.
    for state in (not_ready, ready)
        @test GNSSReceiver.is_in_lock(state)
        @test state.time_in_lock > time_in_lock_before_pvt
    end
    @test !GNSSReceiver.is_ranging_ready(not_ready)
    @test GNSSReceiver.is_ranging_ready(ready)

    @test isempty(
        pvt_group_sats(
            signal,
            Dictionary([5], [not_ready]),
            track_state,
            time_in_lock_before_pvt,
        ),
    )

    states = pvt_group_sats(
        signal,
        Dictionary([5], [ready]),
        track_state,
        time_in_lock_before_pvt,
    )
    @test length(states) == 1
    # PVT is handed the ranging signal, and the satellite's own decoder and code phase.
    @test states[1].signal == GNSSReceiver.ranging_signal(signal)
    @test states[1].code_phase == get_code_phase(get_tracked_sat(track_state, key, 5))
    @test states[1].decoder === ready.decoder

    # The gate is not the time gate in disguise: readiness alone does not admit a satellite
    # that has not yet been in lock long enough to have decoded usable data.
    @test isempty(
        pvt_group_sats(
            signal,
            Dictionary(
                [5],
                [
                    pvt_sat_state(
                        signal,
                        5,
                        ranging_ready_code_detector(),
                        ranging_ready_carrier_detector();
                        time_in_lock = 1.0u"s",
                    ),
                ],
            ),
            track_state,
            time_in_lock_before_pvt,
        ),
    )
end

@testset "PVT waits for the satellites' loops to settle" begin
    # `time_in_lock_before_calculating_pvt` keeps a freshly locked satellite out of the
    # solve until its loops have settled: the pseudorange is built from the tracked code
    # phase, and during pull-in that phase is still a transient. Its detectors are driven to
    # ranging readiness first, so the *time* gate is the only thing this testset varies —
    # `is_ranging_ready`, the other half of the same conjunction, is covered above.
    signal = GPSL1CA()
    key = get_signal_id(signal)
    track_state = single_sat_track_state(signal, 1)
    ready_code = ranging_ready_code_detector()
    ready_carrier = ranging_ready_carrier_detector()
    settled(time_in_lock) = Dictionary(
        [1],
        [
            GNSSReceiver.ReceiverSatState(
                1,
                GNSSDecoderState(signal, 1),
                ready_code,
                ready_carrier,
                time_in_lock,
                0.0u"s",
                0,
                false,
            ),
        ],
    )
    collect_ready(time_in_lock, threshold) =
        pvt_group_sats(signal, settled(time_in_lock), track_state, threshold)

    @test isempty(collect_ready(0.0u"s", 2u"s"))   # just locked
    @test isempty(collect_ready(2.0u"s", 2u"s"))   # exactly at the gate — strictly greater
    @test length(collect_ready(2.5u"s", 2u"s")) == 1
    # A zero threshold admits a satellite the moment it locks, which is what a caller
    # asking for no settling time gets.
    @test length(collect_ready(0.004u"s", 0u"s")) == 1

    # The timer counts *continuous* lock: losing lock resets it, so a satellite that
    # flickers has to earn its settling time again.
    relocked = GNSSReceiver.increase_time_out_of_lock(only(settled(5.0u"s")), 4u"ms")
    @test relocked.time_in_lock == 0.0u"s"
end

@testset "ReceiverSatState lock-timer transitions" begin
    signal = GPSL1CA()
    state = GNSSReceiver.ReceiverSatState(
        1,
        GNSSDecoderState(signal, 1),
        GNSSReceiver.CodeLockDetector(),
        GNSSReceiver.CarrierLockDetector(),
        0.0u"s",
        0.0u"s",
        0,
        false,
    )

    lost = GNSSReceiver.increase_time_out_of_lock(state, 4u"ms")
    @test lost.time_out_of_lock == 4u"ms"
    @test lost.num_unsuccessful_reacquisition == 0

    lost_again = GNSSReceiver.increase_time_out_of_lock(lost, 4u"ms")
    @test lost_again.time_out_of_lock == 8u"ms"

    reattempted = GNSSReceiver.increment_num_unsuccessful_reacquisition(lost)
    @test reattempted.num_unsuccessful_reacquisition == 1
    @test GNSSReceiver.increment_num_unsuccessful_reacquisition(
        reattempted,
    ).num_unsuccessful_reacquisition == 2
end

@testset "remove_lost_satellites drops out-of-lock tracked satellites" begin
    signal = GPSL1CA()
    key = get_signal_id(signal)
    track_state = single_sat_track_state(signal, 5)
    receiver_sat_states = (; key => Dictionary([5], [out_of_lock_sat_state(signal, 5)]))

    pruned = GNSSReceiver.remove_lost_satellites(receiver_sat_states, track_state)
    @test length(get_tracked_sats(pruned)) == 0
end

@testset "update_all_receiver_sat_states advances out-of-lock timer" begin
    signal = GPSL1CA()
    key = get_signal_id(signal)
    track_state = single_sat_track_state(signal, 5)
    receiver_sat_states = (; key => Dictionary([5], [out_of_lock_sat_state(signal, 5)]))

    updated = GNSSReceiver.update_all_receiver_sat_states(
        receiver_sat_states,
        track_state,
        (signal,),
        4u"ms",
    )
    @test updated[key][5].time_out_of_lock == 4u"ms"
    @test !GNSSReceiver.is_in_lock(updated[key][5])
end

@testset "update_all_receiver_sat_states reads TrackingLoops' phase lock" begin
    # The carrier detector judges the carrier loop's own phase-lock verdict rather than
    # recomputing one from the prompts, so after every chunk it has to be exactly the
    # previous detector advanced by the tracked satellite's `is_phase_locked`. Noise only,
    # which leaves the satellite in lock through the code detector's warm-up and allowance;
    # 40 chunks of 4 ms run past the indicator's 100 ms time constant.
    signal = GPSL1CA()
    key = get_signal_id(signal)
    bk = get_band_id(GNSSReceiver.signal_band(signal))
    sampling_freq = 5e6u"Hz"
    num_samples = 20000
    track_state = single_sat_track_state(signal, 5)
    receiver_sat_states =
        (; key => Dictionary([5], [GNSSReceiver.ReceiverSatState(signal, 5)]))
    carrier_detector_of(states) = states[key][5].carrier_lock_detector
    rng = Random.Xoshiro(1)
    for _ = 1:40
        samples = randn(rng, ComplexF64, num_samples)
        band_samples = NamedTuple{(bk,)}((BandSamples(samples, sampling_freq),))
        track_state = track!(band_samples, track_state)
        previous_detector = carrier_detector_of(receiver_sat_states)
        receiver_sat_states = GNSSReceiver.update_all_receiver_sat_states(
            receiver_sat_states,
            track_state,
            (signal,),
            num_samples / sampling_freq,
        )
        @test GNSSReceiver.is_in_lock(receiver_sat_states[key][5])
        loop_state = get_loop_state(get_tracked_sat(track_state, key, 5))
        @test carrier_detector_of(receiver_sat_states) == GNSSReceiver.update(
            previous_detector,
            is_phase_locked(loop_state),
            num_samples / sampling_freq,
        )
    end
end

# An acquisition result handed over through the receiver lands in the track state's slot,
# built from the group's template: for multiple antennas that includes the
# `EigenBeamformer` post-correlation filter.
@testset "acquisition hands a satellite over to tracking ($i antennas)" for i in [1, 4]
    signal = GPSL1CA()
    key = get_signal_id(signal)
    base = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        num_ants = NumAnts(i),
    )
    acq = Acquisition.AcquisitionResults(;
        signal,
        prn = 5,
        sampling_frequency = 5e6u"Hz",
        carrier_doppler = 100.0u"Hz",
        code_phase = 10.0,
        cn0 = 45.0u"dBHz",
        noise_power = 1.0,
        peak_to_noise_ratio = 1000.0,
        doppler_bins = (-5000.0:1000.0:5000.0)u"Hz",
    )
    track_state, _, acquired = GNSSReceiver.update_states_from_acquisition_results(
        [acq],
        GNSSReceiver.DEFAULT_CODE_LOCK_CN0_THRESHOLD,
        base.track_state,
        base.receiver_sat_states[key],
        signal,
    )
    @test acquired == [5]
    sat = get_tracked_sat(track_state, key, 5)
    @test get_code_phase(sat) == 10.0
    @test get_carrier_doppler(sat) == 100.0u"Hz"
    @test Tracking.get_post_corr_filter(sat, 1) isa
          (i == 1 ? TrackingLoops.DefaultPostCorrFilter : GNSSReceiver.EigenBeamformer{i})
end

# The code-lock threshold is set once, on the state: `process` carries it from chunk to
# chunk, and a satellite it acquires gets a code lock detector built with it.
@testset "process judges code lock by the state's threshold" begin
    signal = GPSL1CA()
    key = get_signal_id(signal)
    sampling_freq = 5e6Hz
    receiver_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        code_lock_cn0_threshold = 25.0u"dBHz",
    )
    @test receiver_state.code_lock_cn0_threshold == 25.0u"dBHz"
    acq_plans = (; key => plan_acquire(signal, float(sampling_freq), collect(1:32)))
    next_receiver_state = GNSSReceiver.process(
        receiver_state,
        acq_plans,
        (randn(Random.Xoshiro(1), ComplexF64, 20000, 1),),
        ((signal,),),
        sampling_freq,
    )
    @test next_receiver_state.code_lock_cn0_threshold == 25.0u"dBHz"

    acq = Acquisition.AcquisitionResults(;
        signal,
        prn = 5,
        sampling_frequency = 5e6u"Hz",
        carrier_doppler = 100.0u"Hz",
        code_phase = 10.0,
        cn0 = 45.0u"dBHz",
        noise_power = 1.0,
        peak_to_noise_ratio = 1000.0,
        doppler_bins = (-5000.0:1000.0:5000.0)u"Hz",
    )
    _, receiver_sat_states, _ = GNSSReceiver.update_states_from_acquisition_results(
        [acq],
        next_receiver_state.code_lock_cn0_threshold,
        next_receiver_state.track_state,
        next_receiver_state.receiver_sat_states[key],
        signal,
    )
    @test receiver_sat_states[5].code_lock_detector.cn0_threshold == 25.0u"dBHz"
end

@testset "update_states_from_acquisition_results is a no-op without detections" begin
    signal = GPSL1CA()
    base = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
    )
    empty_track_state = base.track_state
    empty_receiver_sat_states = base.receiver_sat_states[get_signal_id(signal)]

    # No acquisition results leaves both the track state and the receiver-sat-state
    # dictionary untouched. (The detection-handover path is covered end-to-end by the
    # reacquisition integration test, which feeds it real acquisition results.)
    ts, rss, acquired = GNSSReceiver.update_states_from_acquisition_results(
        Acquisition.AcquisitionResults[],
        GNSSReceiver.DEFAULT_CODE_LOCK_CN0_THRESHOLD,
        empty_track_state,
        empty_receiver_sat_states,
        signal,
    )
    @test ts === empty_track_state
    @test rss === empty_receiver_sat_states
    @test isempty(acquired)
end

@testset "try_to_reacquire_lost_satellites counts failed reacquisitions" begin
    signal = GPSL1CA()
    sampling_freq = 5e6Hz
    acq_plan = plan_acquire(signal, float(sampling_freq), collect(1:32))

    # Fill the acquisition buffer with noise so the reacquisition attempt runs but the
    # (deterministic) acquisition finds nothing, driving the failed-reacquisition
    # counter path.
    rng = Random.Xoshiro(1)
    noise = randn(rng, ComplexF64, 20000) * 512
    acquisition_buffer = GNSSReceiver.SampleBuffers.buffer(
        GNSSReceiver.SampleBuffer(ComplexF64, 20000),
        noise,
    )
    @test GNSSReceiver.SampleBuffers.isfull(acquisition_buffer)

    track_state = single_sat_track_state(signal, 5)
    receiver_sat_states = Dictionary(
        [5],
        [out_of_lock_sat_state(signal, 5; time_out_of_lock = 0.25u"s")],
    )
    @test GNSSReceiver.should_reacquire(receiver_sat_states[5])

    _, updated_receiver_sat_states = GNSSReceiver.try_to_reacquire_lost_satellites(
        track_state,
        receiver_sat_states,
        signal,
        acq_plan,
        acquisition_buffer,
        0.0u"Hz",
        GNSSReceiver.DEFAULT_CODE_LOCK_CN0_THRESHOLD,
        20000,
        true,
    )
    @test updated_receiver_sat_states[5].num_unsuccessful_reacquisition == 1
end
