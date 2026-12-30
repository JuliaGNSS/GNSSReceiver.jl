# Note: this file is included from runtests.jl which provides all `using` statements.
#
# Vector tracking itself — the navigation processor, its filter and its satellite lifecycle
# — is TrackingLoops' `VectorTrackingLoop` and tested there. What is tested here is the
# receiver's side of it: which tracking loop a receiver state is built with and how it is
# configured, and how the receiver reads the vector loop's reports into its own satellite
# states, its PVT solution and its payload. The end-to-end run is in
# `ion_rtlsdr_integration.jl`.

# A stand-in for TrackingLoops' `SatelliteReport`: the receiver reads only these fields.
fake_report(;
    vector_controlled = true,
    release_reason = TrackingLoops.VT_NOT_RELEASED,
    release_update_index = 0,
) = (; vector_controlled, release_reason, release_update_index)

@testset "Mixed sampling/IF units normalise to Hz for the tracking pass" begin
    # `process` builds `BandSamples(m, sampling_freq; intermediate_frequency)`. When the two
    # carry different units — a MHz sampling frequency and an Hz IF, as in a real front end —
    # Unitful's `promote` collapses both to the SI base `s^-1`, which the `Hz`-typed loop
    # states reject. `process` guards this by normalising both to `Hz`; document the trap and
    # the fix here.
    m = zeros(Complex{Int16}, 8, 1)
    raw = BandSamples(m, 2.048u"MHz"; intermediate_frequency = 0.0u"Hz")
    @test Unitful.unit(raw.sampling_frequency) == u"s^-1"        # the trap
    fixed = BandSamples(
        m,
        uconvert(u"Hz", 2.048u"MHz");
        intermediate_frequency = uconvert(u"Hz", 0.0u"Hz"),
    )
    @test Unitful.unit(fixed.sampling_frequency) == u"Hz"        # the normalisation
end

@testset "Tracking loop selection and receiver-state wiring" begin
    # The tracking loop follows from the mode alone.
    @test GNSSReceiver.tracking_loop_for(false, (GPSL1CA(),)) isa ScalarTrackingLoop
    @test GNSSReceiver.tracking_loop_for(true, (GPSL1CA(),)) isa VectorTrackingLoop
    @test GNSSReceiver.tracking_loop_for(
        GNSSReceiver.NavFilterConfig(),
        (GPSL1CA(),),
    ) isa VectorTrackingLoop

    receiver_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        GPSL1CA();
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
    )
    tracking_loop = get_tracking_loop(receiver_state.track_state)
    @test tracking_loop isa VectorTrackingLoop
    # Nothing has run yet: no navigation update, and the filter is not seeded.
    @test receiver_state.navigation_update_index == 0
    @test get_navigation_update_index(tracking_loop) == 0
    @test !get_navigation_status(tracking_loop).vector_tracking_active

    scalar_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        GPSL1CA();
        num_samples_for_acquisition = 20000,
        vector_tracking = false,
    )
    @test get_tracking_loop(scalar_state.track_state) isa ScalarTrackingLoop
    @test isnothing(
        get_navigation_update_index(get_tracking_loop(scalar_state.track_state)),
    )

    # A `NavFilterConfig` in place of `true` both enables the filter and configures
    # it, and the navigation keywords configure the vector loop's updates: it runs the
    # navigation itself, so it takes them at construction.
    config = NavFilterConfig(;
        h0 = 1.3e-22,
        hm2 = 2e-22,
        acceleration_noise_std = 1.0u"m/s^2",
        measurement_deficit_timeout = 25.0u"s",
    )
    configured_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        GPSL1CA();
        num_samples_for_acquisition = 20000,
        vector_tracking = config,
        pvt_update_interval = 200u"ms",
        approximate_year = 2017,
        enable_ionospheric_correction = false,
    )
    configured_loop = get_tracking_loop(configured_state.track_state)
    @test configured_loop isa VectorTrackingLoop
    @test TrackingLoops.get_nav_filter_config(configured_loop) === config
    @test TrackingLoops.get_navigation_update_interval(configured_loop) == 0.2u"s"
    # The vector loop keeps TrackingLoops' own C/N₀ mask; the code-lock threshold is the
    # receiver's, for the code lock detectors `process` builds, and does not reach it.
    default_mask = TrackingLoops.get_min_tracking_cn0(configured_loop)
    @test default_mask ==
          TrackingLoops.get_min_tracking_cn0(VectorTrackingLoop(GPSL1CA()))
    lowered_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        GPSL1CA();
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
        code_lock_cn0_threshold = 25.0u"dBHz",
    )
    @test TrackingLoops.get_min_tracking_cn0(
        get_tracking_loop(lowered_state.track_state),
    ) == default_mask
    @test lowered_state.code_lock_cn0_threshold == 25.0u"dBHz"
    # The scalar loop each satellite runs until the filter takes it over is the receiver's
    # scalar loop.
    @test TrackingLoops.get_scalar_loop(configured_loop) ==
          GNSSReceiver.SCALAR_TRACKING_LOOP

    # Multi-constellation vector tracking: one vector loop over both ranging signals.
    multi_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        (GPSL1CA(), GalileoE1B());
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
    )
    multi_loop = get_tracking_loop(multi_state.track_state)
    @test multi_loop isa VectorTrackingLoop
    @test isnothing(get_satellite_report(multi_loop, GPSL1CA(), 1))
    @test isnothing(get_satellite_report(multi_loop, GalileoE1B(), 1))
end

@testset "Vector tracking ranges on a combined signal's pilot and decodes its data" begin
    # A `CombinedSignal` is handed to the vector loop as `pilot => data`: the satellite
    # ranges on the pilot that drives its loops, and the vector loop decodes the data
    # component.
    combined = CombinedSignal(GalileoE1C(), GalileoE1B())
    # GNSSSignals' signal instances define no `==`, so compare their types.
    @test typeof(GNSSReceiver.vector_tracking_signal(combined)) ==
          Pair{typeof(GalileoE1C()),typeof(GalileoE1B())}
    @test GNSSReceiver.vector_tracking_signal(combined).first === combined.pilot
    @test GNSSReceiver.vector_tracking_signal(combined).second === combined.data
    @test GNSSReceiver.vector_tracking_signal(combined.data) === combined.data

    signal = combined
    key = GNSSReceiver.signal_group_key(signal)
    sampling_freq = 24.552e6Hz
    receiver_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 100,
        vector_tracking = true,
    )
    tracking_loop = get_tracking_loop(receiver_state.track_state)
    @test tracking_loop isa VectorTrackingLoop

    # Seed one satellite and step it on noise. The vector loop registers the satellite on
    # its first records and reports it under the pilot, lending the *data* component's
    # decoder, which the receiver borrows into a satellite state typed for that decoder; a
    # decoder of the wrong type could not be stored back.
    prn = 11
    track_state = add_satellite(
        receiver_state.track_state;
        prn,
        group_key = key,
        code_phase = 0.0,
        carrier_doppler = 0.0u"Hz",
    )
    state = ReceiverState(
        track_state,
        (; key => Dictionary([prn], [GNSSReceiver.ReceiverSatState(signal, prn)])),
        receiver_state.acquisition_buffers,
        # Acquisition just ran, so no scan is due during these chunks.
        map(_ -> 0.0u"s", receiver_state.last_time_acquisition_ran),
        receiver_state.pvt,
        receiver_state.pvt_status,
        receiver_state.navigation_update_index,
        receiver_state.runtime,
        receiver_state.last_time_pvt_ran,
        receiver_state.code_lock_cn0_threshold,
    )
    acq_plans = (; key => plan_acquire(GalileoE1B(), float(sampling_freq), [prn]))
    rng = Random.Xoshiro(3)
    num_samples = Int(upreferred(sampling_freq * 4u"ms"))
    for _ = 1:3
        state = GNSSReceiver.process(
            state,
            acq_plans,
            (randn(rng, ComplexF64, num_samples, 1) .* 10,),
            ((signal,),),
            sampling_freq;
            acquisition_interval = 1000u"s",
        )
    end
    @test !isnothing(get_satellite_report(tracking_loop, GalileoE1C(), prn))
    decoder = get_decoder(tracking_loop, GalileoE1C(), prn)
    @test decoder isa GNSSReceiver.decoder_state_type(signal)
    # Reports and decoders are keyed by the driver: there is none under the data component.
    @test isnothing(get_satellite_report(tracking_loop, GalileoE1B(), prn))
    @test isnothing(get_decoder(tracking_loop, GalileoE1B(), prn))
    # Still within its lock detectors' warm-up, so in lock and updated every chunk.
    @test GNSSReceiver.is_in_lock(state.receiver_sat_states[key][prn])
    @test state.receiver_sat_states[key][prn].decoder === decoder
end

@testset "Reading the vector loop's satellite reports" begin
    # A scalar tracking loop reports `nothing` for every satellite: never a member, never
    # released.
    @test !GNSSReceiver.is_vector_loop_member(nothing)
    @test !GNSSReceiver.is_released_for_cause(nothing, 0)

    # Membership is the latest update's decision.
    @test GNSSReceiver.is_vector_loop_member(fake_report())
    @test !GNSSReceiver.is_vector_loop_member(fake_report(; vector_controlled = false))

    # Released for cause — ineligible or below the horizon — is forced out of lock; a
    # fallback hands the satellite back to its scalar loop and keeps it.
    released(reason; last_navigation_update_index = 2) = GNSSReceiver.is_released_for_cause(
        fake_report(;
            vector_controlled = false,
            release_reason = reason,
            release_update_index = 3,
        ),
        last_navigation_update_index,
    )
    @test released(TrackingLoops.VT_INELIGIBLE)
    @test released(TrackingLoops.VT_BELOW_HORIZON)
    @test !released(TrackingLoops.VT_FALLBACK)
    @test !released(TrackingLoops.VT_NOT_RELEASED)
    # The report keeps the latest release through later updates, so it is acted on once:
    # in the chunk whose updates made it, however many ran in it.
    @test released(TrackingLoops.VT_INELIGIBLE; last_navigation_update_index = 0)
    @test !released(TrackingLoops.VT_INELIGIBLE; last_navigation_update_index = 3)
    @test !released(TrackingLoops.VT_INELIGIBLE; last_navigation_update_index = 5)

    # The vector loop decodes every satellite it steps, so the receiver borrows its decoder
    # (see "Vector tracking ranges on a combined signal's pilot and decodes its data"); a
    # satellite it has no slot for yet keeps the receiver's.
    signal = GPSL1CA()
    own_decoder = GNSSDecoderState(signal, 3)
    vector_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
    )
    @test GNSSReceiver.updated_decoder(
        get_tracking_loop(vector_state.track_state),
        own_decoder,
        vector_state.track_state,
        signal,
        3,
    ) === own_decoder
end

@testset "Re-acquiring a satellite leaves the vector loop's decoders alone" begin
    # Under vector tracking the receiver's decoder of a satellite is the one the vector loop
    # lent it, and the vector loop reuses a freed slot's containers for the next satellite
    # that registers on it (`reset_decoder_state!(decoder, prn)`, which keeps the buffers).
    # Satellite 5 dropped out and its slot went to satellite 7, so the decoder still held
    # for 5 shares its soft-symbol buffer with 7's live one: re-acquiring 5 must not reset
    # that decoder in place.
    signal = GPSL1CA()
    key = GNSSReceiver.signal_group_key(signal)
    dropped_prn, new_prn = 5, 7
    dropped_decoder = GNSSDecoderState(signal, dropped_prn)
    live_decoder = decode!(
        reset_decoder_state!(dropped_decoder, new_prn),
        ones(100),
        100,
    )
    @test live_decoder.cache === dropped_decoder.cache
    buffered = collect(live_decoder.cache.soft_buffer)
    @test !isempty(buffered)

    receiver_sat_states = Dictionary(
        [dropped_prn],
        [GNSSReceiver.ReceiverSatState(
            dropped_prn,
            dropped_decoder,
            GNSSReceiver.CodeLockDetector(),
            GNSSReceiver.CarrierLockDetector(),
            0.0u"s",
            1.0u"s",
            0,
            false,
        )],
    )
    acq = Acquisition.AcquisitionResults(;
        signal,
        prn = dropped_prn,
        sampling_frequency = 5e6u"Hz",
        carrier_doppler = 100.0u"Hz",
        code_phase = 10.0,
        cn0 = 45.0u"dBHz",
        noise_power = 1.0,
        peak_to_noise_ratio = 1000.0,
        doppler_bins = (-5000.0:1000.0:5000.0)u"Hz",
    )
    @test GNSSReceiver.is_detected(acq; pfa = GNSSReceiver.ACQUISITION_PFA)

    vector_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
    )
    _, vector_sat_states, acquired = GNSSReceiver.update_states_from_acquisition_results(
        [acq],
        GNSSReceiver.DEFAULT_CODE_LOCK_CN0_THRESHOLD,
        vector_state.track_state,
        receiver_sat_states,
        signal,
    )
    @test acquired == [dropped_prn]
    @test collect(live_decoder.cache.soft_buffer) == buffered
    reacquired_decoder = vector_sat_states[dropped_prn].decoder
    @test reacquired_decoder.prn == dropped_prn
    @test reacquired_decoder.cache !== live_decoder.cache

    # A scalar receiver owns its decoder, so it restarts that one's sync in place and
    # keeps its decoded data.
    scalar_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        vector_tracking = false,
    )
    _, scalar_sat_states, _ = GNSSReceiver.update_states_from_acquisition_results(
        [acq],
        GNSSReceiver.DEFAULT_CODE_LOCK_CN0_THRESHOLD,
        scalar_state.track_state,
        receiver_sat_states,
        signal,
    )
    @test scalar_sat_states[dropped_prn].decoder.cache === dropped_decoder.cache
    @test isempty(dropped_decoder.cache.soft_buffer)
end

@testset "Vector-loop members stay tracked through an outage" begin
    signal = GPSL1CA()
    key = get_signal_id(signal)
    prn = 9
    receiver_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
    )
    track_state = add_satellite(
        receiver_state.track_state;
        prn,
        group_key = key,
        code_phase = 0.0,
        carrier_doppler = 20.0u"Hz",
    )

    # A member out of code lock is neither reacquired nor removed.
    out_of_lock_member = GNSSReceiver.ReceiverSatState(
        prn,
        GNSSDecoderState(signal, prn),
        out_of_lock_code_detector(),
        GNSSReceiver.CarrierLockDetector(),
        0.0u"s",
        1.0u"s",
        0,
        true,
    )
    @test !GNSSReceiver.is_in_lock(out_of_lock_member)
    @test !GNSSReceiver.should_reacquire(out_of_lock_member)
    member_states = (; key => Dictionary([prn], [out_of_lock_member]))
    @test length(get_tracked_sats(
        GNSSReceiver.remove_lost_satellites(member_states, track_state),
    )) == 1
    # The same satellite out of the loop is removed.
    non_member_states =
        (; key => Dictionary([prn], [@set out_of_lock_member.vector_controlled = false]))
    @test isempty(get_tracked_sats(
        GNSSReceiver.remove_lost_satellites(non_member_states, track_state),
    ))

    # While in the vector loop, lock follows the code detector alone.
    code_locked_member = GNSSReceiver.ReceiverSatState(
        prn,
        GNSSDecoderState(signal, prn),
        GNSSReceiver.CodeLockDetector(),
        GNSSReceiver.set_out_of_lock(GNSSReceiver.CarrierLockDetector()),
        0.0u"s",
        0.0u"s",
        0,
        true,
    )
    @test GNSSReceiver.is_in_lock(code_locked_member)
    @test !GNSSReceiver.is_in_lock(@set code_locked_member.vector_controlled = false)

    # Forcing out of lock trips both detectors so the satellite is removed and
    # reacquired through the normal path.
    forced = GNSSReceiver.force_out_of_lock(code_locked_member)
    @test !GNSSReceiver.is_in_lock(forced.code_lock_detector)
    @test !GNSSReceiver.is_in_lock(forced.carrier_lock_detector)
end

@testset "The receiver copies the vector loop's solution once per update" begin
    signal = GPSL1CA()
    receiver_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        signal;
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
    )
    tracking_loop = get_tracking_loop(receiver_state.track_state)
    previous = PVTSolution()
    navigate(new_update; previous = previous) = GNSSReceiver.update_navigation(
        tracking_loop,
        new_update,
        receiver_state.track_state,
        receiver_state.receiver_sat_states,
        previous,
        3.0u"s",
        2.9u"s",
    )

    # No update ran in the chunk: the previous solution and its time carry forward.
    pvt, pvt_status, last_time_pvt_ran = navigate(false)
    @test pvt === previous
    @test isnothing(pvt_status)
    @test last_time_pvt_ran == 2.9u"s"

    # An update ran: the vector loop's solution, as an independent copy — the vector loop
    # reuses its containers in the next update, while the receiver emits this one.
    pvt, pvt_status, last_time_pvt_ran = navigate(true)
    solution = get_navigation_solution(tracking_loop)
    @test last_time_pvt_ran == 3.0u"s"
    @test pvt !== solution
    @test pvt.position == solution.position
    @test pvt.observations == solution.observations
    @test pvt.observations !== solution.observations
    # The vector loop has no solution yet, and does not say why.
    @test isnothing(pvt_status)

    # Its solution is a new one if its time differs from that of the previous one.
    time = TAITime(TAIEpoch(2022, 10, 8))
    navigation_processor = tracking_loop.navigation_processor
    navigation_processor.pvt = PVTSolution(; time)
    @test navigate(true)[2] == PositionVelocityTime.solved
    @test isnothing(navigate(true; previous = PVTSolution(; time))[2])
    @test pvt.inter_system_biases !== solution.inter_system_biases
    @test pvt.inter_frequency_biases !== solution.inter_frequency_biases
end

@testset "Vector-tracking status in the payload" begin
    scalar_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        GPSL1CA();
        num_samples_for_acquisition = 20000,
    )
    scalar_payload = GNSSReceiver.default_data_of_interest(scalar_state)
    @test isnothing(scalar_payload.vector_tracking_status)
    @test isempty(scalar_payload.vector_tracking_members)

    vt_state = GNSSReceiver.ReceiverState(
        ComplexF64,
        GPSL1CA();
        num_samples_for_acquisition = 20000,
        vector_tracking = true,
    )
    payload = GNSSReceiver.default_data_of_interest(vt_state)
    tracking_loop = get_tracking_loop(vt_state.track_state)
    # TrackingLoops' own status, carried as the vector loop reports it.
    @test payload.vector_tracking_status === get_navigation_status(tracking_loop)
    @test !payload.vector_tracking_status.vector_tracking_active
    # Not running: the filter has no uncertainty to report.
    @test isnan(payload.vector_tracking_status.position_std)
    @test isempty(payload.vector_tracking_members)
    # The per-member report is a copy, not the vector loop's own container.
    @test payload.vector_tracking_members !== get_vector_tracking_members(tracking_loop)
end

@testset "set_out_of_lock lock detectors" begin
    code_detector = GNSSReceiver.CodeLockDetector()
    @test GNSSReceiver.is_in_lock(code_detector)
    @test !GNSSReceiver.is_in_lock(GNSSReceiver.set_out_of_lock(code_detector))
    carrier_detector = GNSSReceiver.CarrierLockDetector()
    @test GNSSReceiver.is_in_lock(carrier_detector)
    @test !GNSSReceiver.is_in_lock(GNSSReceiver.set_out_of_lock(carrier_detector))
end
