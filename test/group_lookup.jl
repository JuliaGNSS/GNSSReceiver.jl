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
