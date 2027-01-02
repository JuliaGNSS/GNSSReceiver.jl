# Note: this file is included from runtests.jl which provides all `using` statements.

# A receiver state with satellites 1 to `num_sats` of GPS L1 C/A and of Galileo E1B, two
# signal groups of different types, all phase-locked. Both signals are plain ones: picking
# a `CombinedSignal`'s component allocates in Tracking, whatever the group lookup does.
const _TWO_GROUPS = (GPSL1CA(), GalileoE1B())
function _two_group_state(num_sats)
    state = GNSSReceiver.ReceiverState(
        ComplexF64,
        _TWO_GROUPS;
        num_samples_for_acquisition = 20000,
    )
    track_state = state.track_state
    for signal in _TWO_GROUPS, prn = 1:num_sats
        group_key = get_signal_id(signal)
        track_state = add_satellite(
            track_state;
            prn,
            group_key,
            code_phase = 0.0,
            carrier_doppler = 0.0Hz,
        )
        sat = get_tracked_sat(track_state, group_key, prn)
        sat = @set sat.loop_state.staging.lock_detector.indicator = 1.0
        track_state = add_satellite(track_state, group_key, sat)
        insert!(
            state.receiver_sat_states[group_key],
            prn,
            GNSSReceiver.ReceiverSatState(signal, prn),
        )
    end
    @set state.track_state = track_state
end

_two_group_logger() = GNSSReceiver.RinexLogger(
    RinexConfig(; obs_file = joinpath(mktempdir(), "groups.obs"), nav_file = nothing),
    (_TWO_GROUPS,),
    (0.0Hz,);
    approximate_year = 2020,
)

# The least a call allocates, which leaves out compilation and growing containers.
_least_allocated(f) = minimum(_ -> (@allocated f()), 1:10)

@testset "The work of every chunk copies no satellite to the heap" begin
    # Looked up under a group key known only at run time, a satellite's state is copied to
    # the heap, 700 bytes and more. Without that the allocations hardly grow with the number
    # of satellites; `build_sat_data` returns under 200 bytes for each.
    few, many = 4, 16
    added_bytes(allocated) =
        (allocated(many) - allocated(few)) / ((many - few) * length(_TWO_GROUPS))

    @test added_bytes() do num_sats
        state = _two_group_state(num_sats)
        _least_allocated() do
            GNSSReceiver.update_all_receiver_sat_states(
                state.receiver_sat_states,
                state.track_state,
                _TWO_GROUPS,
                0.0ms,
            )
        end
    end < 500
    @test added_bytes() do num_sats
        state = _two_group_state(num_sats)
        _least_allocated() do
            GNSSReceiver.remove_lost_satellites(
                state.receiver_sat_states,
                state.track_state,
            )
        end
    end < 500
    @test added_bytes() do num_sats
        state = _two_group_state(num_sats)
        _least_allocated(() -> GNSSReceiver.build_sat_data(state))
    end < 500
    @test added_bytes() do num_sats
        state = _two_group_state(num_sats)
        logger = _two_group_logger()
        allocated = _least_allocated() do
            logger.chunk_count += 1
            GNSSReceiver.update_carrier_phases!(logger, state, 1.0)
        end
        # Every satellite has an arc, so all of the work was done.
        @test length(logger.accumulators) == 2 * num_sats
        close(logger)
        allocated
    end < 500
end

# The state with a decoded time of week for every satellite and a PVT solution of them all.
function _two_group_solution_state(num_sats)
    state = _two_group_state(num_sats)
    for sat_states in state.receiver_sat_states, prn = 1:num_sats
        sat_state = sat_states[prn]
        data = sat_state.decoder.data
        data = @set data.TOW = 82596
        decoder = GNSSDecoderState(
            sat_state.decoder;
            data,
            raw_data = data,
            num_bits_since_time_reference = 0,
        )
        sat_state = @set sat_state.decoder = decoder
        sat_states[prn] = @set sat_state.time_in_lock = 10.0u"s"
    end
    observed = [(get_signal_id(signal), prn) for signal in _TWO_GROUPS for prn = 1:num_sats]
    residuals = PositionVelocityTime.ObservationResiduals(
        Geodesy.ECEF(1.5e7, 1.2e7, 1.8e7),
        82596.0u"s",
        0.1u"m",
        0.0u"m/s",
    )
    @set state.pvt = PositionVelocityTime.PVTSolution(;
        position = Geodesy.ECEF(4.1e6, 6.0e5, 4.8e6),
        observations = Dictionary(observed, fill(residuals, length(observed))),
        reference_system = GNSSSignals.GPST(),
    )
end

# The observation epoch of `state`, 70 ms after the satellites transmitted.
function _build_two_group_epoch(logger, state)
    logger.epoch_grid.solution_runtime = ustrip(u"s", state.runtime)
    timing = GNSSReceiver.ObsEpochTiming(2124, 82596.0, 82596.07, 0.0)
    GNSSReceiver.build_obs_epoch(logger, state, timing)
end

@testset "An observation epoch copies no satellite to the heap" begin
    few, many = 4, 16
    allocated(num_sats) = begin
        state = _two_group_solution_state(num_sats)
        logger = _two_group_logger()
        @test length(_build_two_group_epoch(logger, state).satellites) == 2 * num_sats
        bytes = _least_allocated(() -> _build_two_group_epoch(logger, state))
        close(logger)
        bytes
    end
    # The observations themselves take under 1 kB for each satellite, and looking the
    # satellites up under a key known only at run time took over ten times that.
    @test (allocated(many) - allocated(few)) / ((many - few) * length(_TWO_GROUPS)) < 2000
end

@testset "An observation epoch holds the solution's satellites that are still tracked" begin
    state = _two_group_solution_state(3)
    gps, galileo = map(get_signal_id, _TWO_GROUPS)
    # GPS 1 is no longer tracked, and Galileo 2 is tracked but not in the solution.
    state = @set state.track_state =
        remove_satellite(state.track_state; prn = 1, group_key = gps)
    delete!(state.pvt.observations, (galileo, 2))
    logger = _two_group_logger()
    epoch = _build_two_group_epoch(logger, state)
    close(logger)
    @test [(sat.satellite_system, sat.prn) for sat in epoch.satellites] == [('E', 1), ('E', 3), ('G', 2), ('G', 3)]
end

@testset "Satellites of several groups are kept apart" begin
    state = _two_group_state(3)
    gps, galileo = map(get_signal_id, _TWO_GROUPS)
    # The same PRN is lost in one group only.
    state.receiver_sat_states[galileo][2] = out_of_lock_sat_state(GalileoE1B(), 2)
    sat_data = GNSSReceiver.build_sat_data(state)
    @test issetequal(keys(sat_data), [(key, prn) for key in (gps, galileo) for prn = 1:3])
    @test sat_data[(gps, 2)].is_in_lock
    @test !sat_data[(galileo, 2)].is_in_lock

    pruned =
        GNSSReceiver.remove_lost_satellites(state.receiver_sat_states, state.track_state)
    @test issetequal(keys(get_tracked_sats(pruned, gps)), 1:3)
    @test issetequal(keys(get_tracked_sats(pruned, galileo)), [1, 3])
end
