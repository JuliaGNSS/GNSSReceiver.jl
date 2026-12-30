# Deterministic multi-antenna noise channel for the extract-hook tests below: the
# noise (and hence any acquisition false alarm) is reproducible, and nothing is ever
# actually acquired, so the tests exercise the payload plumbing, not tracking.
function make_noise_channel(type, num_samples, num_ants)
    GNSSReceiver.spawn_signal_channel_thread(;
        T = type,
        num_samples,
        num_antenna_channels = num_ants,
    ) do ch
        rng = Random.Xoshiro(1234)
        foreach(1:20) do _
            put!(ch, type.(round.(randn(rng, ComplexF32, num_samples, num_ants) * 512)))
        end
    end
end

@testset "Receive signal matrix of type $(type)" for type in [
    ComplexF64,
    ComplexF32,
    Complex{Int16},
]
    sampling_freq = 5e6Hz
    signal = GPSL1CA()
    key = get_signal_id(signal)
    num_samples = 20000
    num_ants = 4

    sample_channel = GNSSReceiver.spawn_signal_channel_thread(;
        T = type,
        num_samples,
        num_antenna_channels = num_ants,
    ) do ch
        # Seed a local RNG so the noise — and hence any acquisition false alarms — is
        # deterministic and this test isn't flaky. An explicit Xoshiro avoids the
        # task-local RNG nondeterminism of the producer running in a spawned task.
        rng = Random.Xoshiro(1234)
        if type <: Complex{Int16}
            foreach(
                i -> put!(
                    ch,
                    type.(round.(randn(rng, ComplexF32, num_samples, num_ants) * 512)),
                ),
                1:20,
            )
        else
            foreach(i -> put!(ch, randn(rng, type, num_samples, num_ants) * 512), 1:20)
        end
    end

    # The `Complex{Int16}` variant auto-selects Tracking's integer backend, which needs
    # `max_sample_amplitude`; the noise is `round.(randn) * 512`, so `2^12` covers its
    # full-scale. `max_sample_amplitude` is ignored for the float element types.
    data_channel = receive(
        sample_channel,
        signal,
        sampling_freq;
        max_sample_amplitude = 2^12,
    )

    GNSSReceiver.consume_channel(data_channel) do data
        @test length(data.sat_data) == 0
        @test isnothing(data.pvt)
        # Every output but the last comes from a solve, which failed on noise.
        @test data.pvt_status in (nothing, PositionVelocityTime.insufficient_observations)
    end
end

@testset "The antennas are those of the sample channels" begin
    num_samples = 20000
    channel(num_ants) = make_noise_channel(ComplexF32, num_samples, num_ants)
    for num_ants in (1, 4)
        data_channel = receive(channel(num_ants), GPSL1CA(), 5e6Hz)
        sat_data_type = eltype(fieldtype(eltype(data_channel), :sat_data))
        prompt_type = fieldtype(sat_data_type, :prompt)
        @test prompt_type <: (num_ants == 1 ? Complex : SVector{num_ants})
        close(data_channel)
    end
    @test_throws "same number of antenna channels" receive(
        (channel(1), channel(2)),
        ((GPSL1CA(),), (GPSL5I(),)),
        5e6Hz,
    )
end

@testset "Complex{Int16} samples need max_sample_amplitude" begin
    num_samples = 20000
    receive_int16(; kwargs...) = receive(
        make_noise_channel(Complex{Int16}, num_samples, 1),
        GPSL1CA(),
        5e6Hz;
        kwargs...,
    )
    @test_throws "max_sample_amplitude" receive_int16()
    # Not with an explicit backend, which is also how to choose the float one.
    @test !isempty(
        collect_data(
            receive_int16(;
                downconvert_and_correlator = Tracking.CPUDownconvertAndCorrelator(;
                    threaded = true,
                ),
            ),
        ),
    )
end

@testset "Rejects a pilot-only (non-decodable) signal" begin
    # A bare pilot carries no navigation data, so it has no decoder and must be
    # rejected up front rather than failing deep in decoder construction.
    @test_throws ArgumentError GNSSReceiver.ReceiverState(
        ComplexF64,
        GPSL5Q();
        num_samples_for_acquisition = 20000,
        num_ants = NumAnts(1),
    )
    # The message names the offending component the way an ICD does
    # (`get_signal_name`), not by its type name.
    @test occursin(
        "GPS L5-Q",
        try
            GNSSReceiver.assert_decodable((GPSL5Q(),))
        catch e
            e.msg
        end,
    )
    # A CombinedSignal that pairs the pilot with its data component is accepted.
    @test GNSSReceiver.ReceiverState(
        ComplexF64,
        GNSSReceiver.CombinedSignal(GPSL5Q(), GPSL5I());
        num_samples_for_acquisition = 20000,
        num_ants = NumAnts(1),
    ) isa GNSSReceiver.ReceiverState
    # Guard predicate directly: pilot not decodable, data / combined are.
    @test !GNSSReceiver.is_decodable(GPSL5Q())
    @test GNSSReceiver.is_decodable(GPSL5I())
    @test GNSSReceiver.is_decodable(GNSSReceiver.CombinedSignal(GPSL5Q(), GPSL5I()))
end

@testset "Rejects signals spanning more than one RF band" begin
    # One sample stream carries one carrier, so a genuinely un-tunable mix must be
    # rejected — while signals of different constellations sharing a carrier are fine.
    @test isnothing(GNSSReceiver.assert_single_band((GPSL1CA(), GalileoE1B())))
    @test_throws ArgumentError GNSSReceiver.assert_single_band((GPSL1CA(), GPSL5I()))
    # The message names the bands (`get_band_name`) rather than showing the `Band`
    # instances, which would read "(L1(), L5())".
    msg = try
        GNSSReceiver.assert_single_band((GPSL1CA(), GPSL5I()))
    catch e
        e.msg
    end
    @test occursin("L1, L5", msg)
end

@testset "Receive with a custom extract hook" begin
    sampling_freq = 5e6Hz
    signal = GPSL1CA()
    num_samples = 20000
    num_ants = 4
    max_sample_amplitude = 2^12

    sample_channel = make_noise_channel(Complex{Int16}, num_samples, num_ants)

    # A custom payload instead of the default ReceiverDataOfInterest: the runtime and
    # the number of currently tracked satellites.
    my_extract(rs) =
        (runtime = rs.runtime, num_sats = length(Tracking.get_tracked_sats(rs.track_state)))

    # `pvt_update_interval = 4u"ms"` (one chunk) makes every chunk emit a payload, so
    # the 80 ms noise run yields a real sequence rather than a single snapshot.
    data_channel = receive(
        sample_channel,
        signal,
        sampling_freq;
        max_sample_amplitude,
        pvt_update_interval = 4u"ms",
        extract = my_extract,
    )

    # The channel element type is inferred from `extract` and is the concrete
    # payload type `extract` returns, not `ReceiverDataOfInterest`.
    @test isconcretetype(eltype(data_channel))
    @test eltype(data_channel) <: NamedTuple
    @test !(eltype(data_channel) <: GNSSReceiver.ReceiverDataOfInterest)

    # collect_data works on the custom-payload channel too.
    data = collect_data(data_channel)
    @test eltype(data) == eltype(data_channel)
    @test !isempty(data)
    @test all(d -> d.num_sats == 0, data)                # pure noise ⇒ nothing tracked
    @test issorted([d.runtime for d in data])            # runtime advances monotonically
end

@testset "Receive a signal none of the requested PRNs broadcasts" begin
    # GPS PRNs 2 and 5 broadcast no L5, so the band has no acquisition plan and a buffer of
    # no samples; the receiver runs on, searching nothing.
    data_channel = receive(
        make_noise_channel(Complex{Int16}, 20000, 1),
        GNSSReceiver.CombinedSignal(GPSL5Q(), GPSL5I()),
        20e6Hz;
        max_sample_amplitude = 2^12,
        prns = (GPS = [2, 5],),
        pvt_update_interval = 1u"ms",
    )
    data = collect_data(data_channel)
    @test !isempty(data)
    @test all(d -> isempty(d.sat_data), data)
end

@testset "Receive falls back to a runtime call for a non-inferrable extract" begin
    sampling_freq = 5e6Hz
    signal = GPSL1CA()
    num_samples = 20000
    num_ants = 4
    max_sample_amplitude = 2^12

    sample_channel = make_noise_channel(Complex{Int16}, num_samples, num_ants)

    # An extract whose return type inference can't pin down concretely (the
    # inference barrier hides it as `Any`), even though every call returns an `Int`.
    # `Base.promote_op` yields a non-concrete type, so `receive` falls back to
    # calling `extract` on the initial state to learn the concrete payload type.
    opaque_extract(rs) =
        Base.inferencebarrier(length(Tracking.get_tracked_sats(rs.track_state)))::Any

    data_channel = receive(
        sample_channel,
        signal,
        sampling_freq;
        max_sample_amplitude,
        extract = opaque_extract,
    )

    # The fallback pins the concrete element type from the initial state's payload.
    @test eltype(data_channel) == Int
    data = collect_data(data_channel)
    @test !isempty(data)
    @test eltype(data) == Int
end

# The wiring that puts the lock stage into the emitted payload. `SatelliteDataOfInterest`
# reports `is_ranging_ready` so that a satellite kept through the acquisition handover — in
# lock, deliberately, but not yet trustworthy to range on — is distinguishable from one the
# PVT solve is ignoring for no visible reason.
@testset "Emitted satellite data reports the ranging stage" begin
    # Detectors driven through `update`, never by writing fields, so this stays independent
    # of the timer's layout and of how ranging readiness is decided.
    function ready_code_detector()
        detector = GNSSReceiver.CodeLockDetector(;
            cn0_threshold = 30.0u"dBHz",
            reference_integration_time = 1u"ms",
        )
        updates = 0
        while !GNSSReceiver.is_ranging_ready(detector)
            detector = GNSSReceiver.update(detector, 45.0u"dBHz", 1u"ms", 4u"ms")
            updates += 1
            @assert updates <= 10_000 "detector never reported ranging readiness"
        end
        detector
    end

    sat_state(code_detector) = GNSSReceiver.ReceiverSatState(
        1,
        GNSSDecoderState(GPSL1CA(), 1),
        code_detector,
        GNSSReceiver.CarrierLockDetector(; reference_integration_time = 1u"ms"),
        5.0u"s",
        0.0u"s",
        0,
        false,
    )

    # A fresh detector is in lock but not ranging-ready; a driven one is both.
    fresh = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30.0u"dBHz",
        reference_integration_time = 1u"ms",
    )
    settling = sat_state(fresh)
    @test GNSSReceiver.is_in_lock(settling)
    @test !GNSSReceiver.is_ranging_ready(settling)

    states = Dictionary([1], [settling])
    @test !GNSSReceiver.is_sat_ranging_ready_at(states, 1)
    # The carrier detector gates too, so a ready *code* detector alone is not enough.
    @test !GNSSReceiver.is_sat_ranging_ready_at(
        Dictionary([1], [sat_state(ready_code_detector())]),
        1,
    )
    # Absent state must never read as ready — the same fail-safe direction as
    # `is_sat_healthy_at`, which a satellite the receiver holds no state for also fails.
    @test !GNSSReceiver.is_sat_ranging_ready_at(states, 99)
    @test !GNSSReceiver.is_sat_healthy_at(states, 99)

    # The lock verdict is reported alongside it, and is NOT constant-true in the payload: a
    # vector-loop member that has lost lock is deliberately kept in tracking
    # (`remove_lost_satellites`), and its ranging readiness stays latched from before the
    # outage. So readiness alone does not answer "would the receiver range on this satellite
    # right now?" — `collect_pvt_sat_states!` requires both, and a consumer needs both.
    @test GNSSReceiver.is_sat_in_lock_at(states, 1)
    @test !GNSSReceiver.is_sat_in_lock_at(states, 99)
    # So is the time in lock, by which a consumer notices a satellite that was lost and
    # acquired again between two payloads. A new satellite starts at zero.
    @test GNSSReceiver.sat_time_in_lock_at(states, 1) == 5.0u"s"
    @test GNSSReceiver.sat_time_in_lock_at(states, 99) == 0.0u"s"
    @test GNSSReceiver.ReceiverSatState(GPSL1CA(), 1).time_in_lock == 0.0u"s"
    coasting = sat_state(GNSSReceiver.set_out_of_lock(ready_code_detector()))
    coasting = @set coasting.vector_controlled = true
    coasted_states = Dictionary([1], [coasting])
    @test GNSSReceiver.is_sat_ranging_ready_at(coasted_states, 1)
    @test !GNSSReceiver.is_sat_in_lock_at(coasted_states, 1)
end

@testset "The output has a solution only if its chunk produced one" begin
    state = GNSSReceiver.ReceiverState(ComplexF64, GPSL1CA(); num_samples_for_acquisition = 20000)
    # The state keeps the latest solution, as the next solve starts from it.
    state = @set state.pvt = PVTSolution(; time = TAITime(TAIEpoch(2022, 10, 8)))
    output(status) = GNSSReceiver.default_data_of_interest(@set state.pvt_status = status)

    solved = output(PositionVelocityTime.solved)
    @test solved.pvt === state.pvt
    @test solved.pvt_status == PositionVelocityTime.solved
    for status in (
        nothing,
        PositionVelocityTime.insufficient_observations,
        PositionVelocityTime.degenerate_geometry,
    )
        unsolved = output(status)
        @test isnothing(unsolved.pvt)
        @test unsolved.pvt_status === status
    end
end

# The processing loop emits each navigation solution once, in the chunk that produced
# it — not on an output timer of its own, which drifts against the solution cadence and
# hands out stale fixes while skipping others. Only the fields the decision reads are
# modelled.
@testset "Output follows the navigation solution" begin
    interval = 100u"ms"
    state(runtime, last_time_pvt_ran) = (; runtime, last_time_pvt_ran)
    emits(current_state, previous_state, last_output) =
        GNSSReceiver.should_emit(current_state, previous_state, last_output, interval)

    # A new solution is emitted right away, however recently the last output went out.
    @test emits(state(0.204u"s", 0.2u"s"), state(0.2u"s", 0.1u"s"), 0.104u"s")
    # Between solutions nothing is emitted, even once a full interval has passed since
    # the last output: a timer firing here would emit a stale fix.
    @test !emits(state(0.208u"s", 0.1u"s"), state(0.204u"s", 0.1u"s"), 0.104u"s")
    # Without solutions (vector tracking before its first cycle) a timer still emits,
    # 1.5 intervals after the last output.
    @test !emits(state(0.148u"s", -Inf * u"s"), state(0.144u"s", -Inf * u"s"), 0.0u"s")
    @test emits(state(0.152u"s", -Inf * u"s"), state(0.148u"s", -Inf * u"s"), 0.0u"s")
    # The very first chunk is always emitted.
    @test emits(state(0.004u"s", -Inf * u"s"), state(0.0u"s", -Inf * u"s"), -Inf * u"s")
end

# A reader that fails must not look like the end of the recording.
@testset "Errors reach the consumer of the data channel" begin
    receive_noise(channel) = receive(
        channel,
        GPSL1CA(),
        4e6Hz;
        max_sample_amplitude = 2^12,
        pvt_update_interval = 4ms,   # every chunk
    )
    # Three good chunks, then an error
    broken_channel() = GNSSReceiver.spawn_signal_channel_thread(;
        T = Complex{Int16},
        num_samples = 16000,
    ) do ch
        foreach(_ -> put!(ch, rand(Complex{Int16}.(-9:9), 16000, 1)), 1:3)
        error("broken chunk")
    end

    @testset "collect_data" begin
        missing_file = joinpath(mktempdir(), "none.dat")
        @test_throws "none.dat" collect_data(receive_noise(read_files(missing_file, 16000)))
        @test_throws "broken chunk" collect_data(receive_noise(broken_channel()))
    end

    @testset "The data before the error arrives" begin
        data_channel = receive_noise(broken_channel())
        @test [take!(data_channel).runtime for _ = 1:3] ≈ [4ms, 8ms, 12ms]
        @test_throws "broken chunk" take!(data_channel)
    end

    @testset "save_data writes the data before the error" begin
        filename = joinpath(mktempdir(), "data.jld2")
        @test_throws "broken chunk" wait(
            save_data(receive_noise(broken_channel()); filename),
        )
        @test length(load(filename, "data_over_time")) == 3
    end

    @testset "get_gui_data_channel" begin
        gui_data_channel = get_gui_data_channel(receive_noise(broken_channel()))
        @test_throws "broken chunk" foreach(identity, gui_data_channel)
    end

    @testset "An error in the processing" begin
        data_channel = receive(
            make_noise_channel(Complex{Int16}, 16000, 1),
            GPSL1CA(),
            4e6Hz;
            max_sample_amplitude = 2^12,
            extract = state -> state.runtime > 0ms ? error("broken extract") : 1,
        )
        @test_throws "broken extract" collect_data(data_channel)
    end
end
