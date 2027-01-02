# Observation epochs: when one is due on the epoch grid, and the observables it carries.

"""
    ObsEpochTiming

When one observation epoch happens, in the time system of the file (`RinexLogger`'s
`time_system`).

  - `week`, `time_of_week`: the steered (nominal) epoch the record is stamped with, the week
    on the time system's own count (GPS, GST or BDT week), as RINEXParser's `epoch_time`
    takes it.
  - `receive_time`: the time of week of the measurement instant, the solution's own epoch
    carried on to it. Pseudoranges are differences against this, so they
    never touch an absolute seconds count.
  - `propagation`: how far the observables have to be carried, with their own Doppler, to
    land on the steered epoch — back over less than one chunk.
"""
struct ObsEpochTiming
    week::Int
    time_of_week::Float64
    receive_time::Float64
    propagation::Float64
end


# The receiver time [s, on the run's sample grid] the solution's epoch was measured at: the
# end of the chunk for the scalar PVT, which solves on the chunk it is handed, and the
# navigation update's epoch for the vector loop, whose solution — the seed fix included — is
# dated on that grid.
solution_runtime(::AbstractTrackingLoop, runtime) = runtime
function solution_runtime(tracking_loop::VectorTrackingLoop, runtime)
    epoch = get_navigation_elapsed_time(tracking_loop)
    isnothing(epoch) ? runtime : ustrip(s, epoch)
end

# The timing of this chunk's observation epoch, or `nothing` when it is not due to produce
# one (see [`RinexLogger`](@ref)).
function obs_epoch_timing(logger::RinexLogger, receiver_state)
    isnothing(logger.config.obs_file) && return nothing
    epoch_grid = logger.epoch_grid
    runtime = ustrip(s, receiver_state.runtime)
    previous_runtime = epoch_grid.previous_runtime
    previous_slot = epoch_grid.previous_slot
    epoch_grid.previous_runtime = runtime
    epoch_grid.previous_slot = nothing
    interval = ustrip(s, logger.config.interval)
    isfinite(previous_runtime) &&
        runtime - previous_runtime > interval &&
        warn_interval_below_chunk(logger)
    pvt = receiver_state.pvt
    isnothing(pvt.time) && return nothing
    isempty(pvt.observations) && return nothing
    # The solution's epoch is the receive time it solved for, clock bias applied, where the
    # solver measured (see `solution_runtime`).
    if pvt.time != epoch_grid.last_pvt_time
        epoch_grid.last_pvt_time = pvt.time
        epoch_grid.solution_runtime =
            solution_runtime(get_tracking_loop(receiver_state.track_state), runtime)
    end
    # The measurement instant: the end of this chunk, where every observable below is read.
    # The solution's epoch is carried there over the span of receiver time in between, which
    # the receiver clock's drift scales onto system time. A solution that stopped coming
    # (too few satellites) is not carried on for long.
    span = runtime - epoch_grid.solution_runtime
    span > epoch_grid.max_solution_age && return nothing
    # The epoch's week and time of week on the file's time system, the whole weeks taken
    # off in integer seconds (`get_time_of_week`): the absolute count, around 1.2e9 s, would
    # leave a `Float64` only 0.2 µs, 70 m of pseudorange.
    week = get_week(logger.time_system, pvt.time)
    receive_time =
        get_time_of_week(logger.time_system, pvt.time) +
        span * (1 - relative_clock_drift(pvt))
    if receive_time >= SECONDS_PER_WEEK
        week += 1
        receive_time -= SECONDS_PER_WEEK
    end

    # The grid point at or before the measurement instant. It is due on the chunk that
    # crossed it, so the propagation back onto it is shorter than the chunk; without the
    # previous chunk's slot (the first chunk with a solution) only if it lies within this
    # chunk's span.
    index = floor(Int, receive_time / interval)
    time_of_week = index * interval
    slot = (week, index)
    epoch_grid.previous_slot = slot
    if isnothing(previous_slot)
        receive_time - time_of_week < runtime - previous_runtime || return nothing
    else
        previous_slot == slot && return nothing
    end
    # A solution update can step the receive time back across a grid point that was already
    # written; it is not written twice.
    !isnothing(epoch_grid.last_written) && slot <= epoch_grid.last_written && return nothing
    epoch_grid.last_written = slot

    ObsEpochTiming(
        week,
        time_of_week,
        receive_time,
        fold_week_crossover(time_of_week - receive_time),
    )
end

# An epoch is written on the chunk that crosses its grid point, so a chunk longer than the
# interval crosses several and writes only the last: the file has fewer epochs than its
# `INTERVAL` says.
function warn_interval_below_chunk(logger::RinexLogger)
    logger.warned_interval && return nothing
    logger.warned_interval = true
    @warn "RinexConfig.interval is $(logger.config.interval), shorter than a processed " *
          "chunk, so RINEX epochs are written once per chunk rather than once per " *
          "interval. Choose an interval longer than a chunk."
    nothing
end

# Whether a tracked satellite of the PVT solution can still be measured, `time_since_solution`
# [s] after it. The solution is kept until the next one, so a satellite may have been lost and
# reacquired since. Then it has been in lock for less time than has passed, its decoder was
# reset, and its loops may not have settled again.
function is_measurable_since_solution(sat_state, time_since_solution)
    ustrip(s, sat_state.time_in_lock) > time_since_solution &&
        !isnothing(get_decoded_time_of_week(sat_state.decoder))
end

# Build one observation epoch, steered onto `timing`'s nominal epoch, from the satellites of
# the PVT solution that have been tracked without a break since. `nothing` if none is left.
function build_obs_epoch(logger::RinexLogger, receiver_state, timing::ObsEpochTiming)
    track_state = receiver_state.track_state
    time_since_solution =
        ustrip(s, receiver_state.runtime) - logger.epoch_grid.solution_runtime
    # Group the per-signal observations by satellite: a satellite tracked on several signals
    # contributes one RINEX record carrying each signal's observation types. `SatObs` takes
    # their placement from the header, so they are collected by descriptor and in any order.
    satellites = Dict{Tuple{Char,Int},Vector{Pair{String,ObsValue}}}()
    # The satellites of the PVT solution had a decoded time of week, and so a transmit time
    # and a pseudorange.
    for (group_key, sat_states) in pairs(receiver_state.receiver_sat_states)
        layout = get(logger.layouts, group_key, nothing)
        isnothing(layout) && continue
        add_observations!(
            satellites,
            logger,
            receiver_state.pvt,
            get_tracked_sats(track_state, group_key),
            sat_states,
            layout,
            group_key,
            timing,
            time_since_solution,
        )
    end
    isempty(satellites) && return nothing

    (; time, fractional_second) = epoch_time(
        logger.time_system;
        week = timing.week,
        time_of_week = timing.time_of_week,
    )
    # Deterministic satellite order within the epoch, as RINEX files conventionally carry.
    sats = [
        SatObs(
            logger.header,
            satellite_system,
            prn,
            satellites[(satellite_system, prn)],
        ) for (satellite_system, prn) in sort!(collect(keys(satellites)))
    ]
    ObsEpoch(time, sats; fractional_second)
end

# Add the observations of one signal group's satellites to `satellites`: those of the PVT
# solution that are still tracked. The groups' types differ, so each goes through a call of its
# own, or every satellite's state would be copied to the heap several times.
function add_observations!(
    satellites,
    logger,
    pvt,
    tracked_sats,
    sat_states,
    layout,
    group_key,
    timing,
    time_since_solution,
)
    for sat_state in tracked_sats
        prn = get_prn(sat_state)
        haskey(pvt.observations, (group_key, prn)) || continue
        receiver_sat_state = sat_states[prn]
        is_measurable_since_solution(receiver_sat_state, time_since_solution) || continue
        decoder = receiver_sat_state.decoder
        # Doppler on GNSS time, the receiver oscillator's common-mode offset removed, as the
        # epochs, pseudoranges and phases are.
        doppler =
            ustrip(Hz, get_carrier_doppler(sat_state)) +
            relative_clock_drift(pvt) * layout.center_frequency
        # In dB-Hz, the unit of the S observable. An estimate that has not converged is not
        # finite, which RINEXParser writes blank.
        cn0 = ustrip(estimate_cn0(sat_state, RANGING_SIGNAL_INDEX))
        ssi = signal_strength_indicator(cn0)

        # A difference of nearby times of week: one of absolute seconds would quantize the
        # range to tens of metres.
        # The signal is the satellite's rather than `layout.signal`, whose type is abstract.
        transmit_time = uncorrected_transmit_time(
            decoder,
            get_signal(sat_state, RANGING_SIGNAL_INDEX),
            sat_state,
            logger.time_system,
        )
        range = fold_week_crossover(timing.receive_time - transmit_time) * SPEED_OF_LIGHT
        # Carried onto the steered epoch at its own rate, `-λ·f_d`.
        pseudorange = range - wavelength(layout) * doppler * timing.propagation

        observations =
            get!(() -> Pair{String,ObsValue}[], satellites, (layout.satellite_system, prn))
        codes = layout.codes
        push!(observations, codes.C => ObsValue(pseudorange; ssi))
        # A satellite whose carrier loop measures no phase now has no arc; its phase field
        # stays blank.
        accumulator = get(logger.accumulators, (group_key, prn), nothing)
        if !isnothing(accumulator)
            phase, lli = carrier_phase!(
                accumulator,
                logger,
                layout,
                range,
                doppler,
                timing.propagation,
            )
            push!(observations, codes.L => ObsValue(phase; lli, ssi))
        end
        push!(observations, codes.D => ObsValue(doppler))
        push!(observations, codes.S => ObsValue(cn0))
    end
    nothing
end

# The carrier phase [cycles] of an arc and its loss-of-lock indicator: the negated beat phase
# on system time, with a whole-cycle ambiguity near the arc's first `range`, carried onto the
# steered epoch at its own rate, `-f_d`.
function carrier_phase!(accumulator, logger, layout, range, doppler, propagation)
    beat_phase =
        carrier_beat_phase(accumulator) + layout.center_frequency * logger.clock.phase
    isnan(accumulator.anchor) &&
        (accumulator.anchor = round(range / wavelength(layout) + beat_phase))
    carrier_phase =
        accumulator.anchor - beat_phase - doppler * propagation +
        something(layout.phase_shift, 0.0)
    # The loss-of-lock indicator flags the first epoch of an arc; after it the phase is
    # continuous with the previous epoch's. Without the carrier's polarity the phase may be
    # half a cycle off, which the half-cycle bit says.
    lli = loss_of_lock_indicator(;
        loss_of_lock = accumulator.restarted,
        half_cycle = iszero(accumulator.polarity),
    )
    accumulator.restarted = false
    carrier_phase, lli
end
