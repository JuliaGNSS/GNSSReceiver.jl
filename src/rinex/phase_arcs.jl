# Phase arcs
#
# Per chunk, each tracked satellite either continues its arc, starts a new one, or has none:
#
#   1. `phase_measurable`: whether the carrier loop measures a phase on this chunk at all.
#      Where it does not, the satellite gets no arc.
#   2. `continues_arc`: whether the existing arc can take this chunk. It cannot after the
#      satellite left the vector loop, or where the carrier's polarity contradicts the arc's.
#   3. Otherwise a new arc starts, as long as the carrier loop is in phase lock.
#
# The polarity an arc goes by is `carrier_polarity`, counted for the arc only once the
# decoder synchronised within it (`arc_polarity`).

"""
    carrier_polarity(track_state, group, prn, layout::RinexSignalLayout, decoder) -> Int8

The polarity of the incoming carrier against the replica: `1` where the replica is on it,
`-1` where the Costas loop locked half a cycle off it, `0` where it is not known.

A pilot with a secondary code gives it directly: the sign its sync read off the prompts for
the known overlay (`get_bit_polarity`). Otherwise it is the decoder's bit polarity times the
sign the bit synchronizer locked at, as the bits the decoder is fed already carry that sign;
both have to be known. In the vector loop the prompts are decoded on the replica plus the
residual PLL's correction, so the same rule holds for the beat phase that includes it. The
convention is GNSSDecoder's, a positive soft bit for a 0 bit.
"""
function carrier_polarity(track_state, group, prn, layout::RinexSignalLayout, decoder)
    if is_dataless_with_secondary_code(layout.signal)
        return get_bit_polarity(track_state, group, prn, RANGING_SIGNAL_INDEX)
    end
    isnothing(get_decoded_time_of_week(decoder)) && return Int8(0)
    # The data signal is always the last of its group (see `data_signal_index`). An index
    # known only at run time would copy the satellite's signals to the heap.
    sat_state = get_tracked_sat(track_state, group, prn)
    bit_polarity = get_bit_polarity(last(get_signals(sat_state)))
    Int8(bit_polarity * (decoder.is_polarity_inverted ? -1 : 1))
end

# The `carrier_polarity` an arc started at `arc_start` can take, given that the decoder
# last synchronised at `synced_at` (both receiver time [s]). The decoder reads its polarity
# off each preamble and keeps it until the next one, so after the loop has been out of phase
# lock, which may have left it half a cycle further on, the polarity it still holds is the
# old one for up to a frame. The bit sync, too, holds the sign it locked at. So a data
# component's polarity counts for an arc only once a preamble was read within it; a pilot's
# is read off every prompt and is current.
arc_polarity(polarity, layout, synced_at, arc_start) =
    is_dataless_with_secondary_code(layout.signal) || synced_at >= arc_start ? polarity :
    Int8(0)

# The receiver time [s] the decoder of `key` last found a preamble at, as far as the chunks
# seen show it: its count of bits since the frame its time of week stamps restarts there.
# A decoder first seen synchronised counts as synchronising now; one not synchronised has
# none.
function note_decoder_sync!(logger, key, decoder, runtime)
    bits = decoder.num_bits_since_time_reference
    if isnothing(bits)
        delete!(logger.decoder_syncs, key)
        return -Inf
    end
    previous = get(logger.decoder_syncs, key, nothing)
    # Under vector tracking the count is moved by a bit now and then to follow the code
    # phase, which is no sync.
    synced_at = isnothing(previous) || bits < first(previous) - 1 ? runtime : last(previous)
    logger.decoder_syncs[key] = (bits, synced_at)
    synced_at
end

# How long a scalar carrier loop may report itself out of phase lock before its arc ends. Its
# verdict is that of an indicator averaged over 0.1 s, which a phase-locked GPS L1 C/A signal
# fails on about 1% of chunks at 30 dB-Hz, so a single failing chunk is no evidence of a slip;
# 100 ms of them in a row is.
const ARC_UNLOCKED_TIME = 0.1

# Whether the carrier loop measures a phase this chunk that the arc `accumulator` (or a new
# one, where it is `nothing`) can take. In the vector loop the residual PLL measures nothing
# once out of phase lock or once the signal is gone (`signal_present` false, when it is held
# on the filter's prediction though its own lock test may pass). A scalar loop keeps steering
# its replica onto the carrier, so only `ARC_UNLOCKED_TIME` out of phase lock ends its arc.
function phase_measurable(
    accumulator,
    phase_locked,
    vector_controlled,
    signal_present,
    runtime,
)
    vector_controlled && !signal_present && return false
    phase_locked && return true
    (isnothing(accumulator) || vector_controlled) && return false
    accumulator.unlocked_time + (runtime - accumulator.runtime) < ARC_UNLOCKED_TIME
end

# Whether the arc `accumulator` continues with the carrier `polarity` measured now and the
# satellite `vector_controlled`. Leaving the vector loop ends it, as the correction drops to
# zero and the phase steps by the residual; joining it does not, as the residual PLL starts
# at zero. A known polarity the arc does not have ends it — it would move the phase by half
# a cycle — unless no epoch was written yet, when `take_polarity!` latches it.
function continues_arc(accumulator, polarity, vector_controlled)
    accumulator.vector_controlled && !vector_controlled && return false
    iszero(polarity) ||
        polarity == accumulator.polarity ||
        (iszero(accumulator.polarity) && isnan(accumulator.anchor))
end

# Latch a known polarity into an arc that `continues_arc` under it.
take_polarity!(accumulator, polarity) =
    iszero(polarity) || (accumulator.polarity = polarity)

# The C/N₀ below which the vector loop takes a satellite's signal for absent and holds its
# residual PLL on the filter's prediction; no satellite is in a vector loop otherwise.
vector_min_tracking_cn0(tracking_loop::VectorTrackingLoop) =
    get_min_tracking_cn0(tracking_loop)
vector_min_tracking_cn0(::AbstractTrackingLoop) = -Inf * dBHz

# Keep one accumulator per tracked, in-lock satellite up to date, and forget the arcs that
# ended so their next appearance starts a fresh, loss-of-lock-flagged one.
function update_carrier_phases!(logger::RinexLogger, receiver_state, runtime)
    for (group_key, sat_states) in pairs(receiver_state.receiver_sat_states)
        layout = get(logger.layouts, group_key, nothing)
        isnothing(layout) && continue
        update_carrier_phases!(
            logger,
            receiver_state.track_state,
            sat_states,
            layout,
            Val(group_key),
            runtime,
        )
    end
    # Anything not advanced on this chunk lost lock, so its arc ended.
    filter!(pair -> last(pair).last_chunk == logger.chunk_count, logger.accumulators)
    nothing
end

# One signal group's satellites. The groups' types differ, so each goes through a call of
# its own, with its key as a `Val`: looked up under a `Symbol` known only at run time, every
# satellite's state would be copied to the heap several times per chunk.
function update_carrier_phases!(
    logger::RinexLogger,
    track_state,
    sat_states,
    layout,
    group::Val{group_key},
    runtime,
) where {group_key}
    for sat_state in get_tracked_sats(track_state, group)
        prn = get_prn(sat_state)
        (haskey(sat_states, prn) && is_in_lock(sat_states[prn])) || continue
        key = (group_key, prn)
        decoder = sat_states[prn].decoder
        # Read on every chunk, so a preamble is seen whether or not an arc is running.
        synced_at = note_decoder_sync!(logger, key, decoder, runtime)
        loop_state = get_loop_state(sat_state)
        vector_controlled = get_carrier_loop_stage(loop_state) == VECTOR_LOOP
        phase_locked = is_phase_locked(loop_state)
        signal_present =
            estimate_cn0(sat_state, RANGING_SIGNAL_INDEX) >=
            vector_min_tracking_cn0(get_tracking_loop(track_state))
        previous = get(logger.accumulators, key, nothing)
        # Left unadvanced, an arc ends below.
        measurable = phase_measurable(
            previous,
            phase_locked,
            vector_controlled,
            signal_present,
            runtime,
        )
        measurable || continue

        # Tracking counts the carrier phase the replica accumulated from the carrier
        # Doppler, every cycle; `get_carrier_phase` reports the replica's phase wrapped
        # into one cycle, which a new arc takes its fraction from. In the vector loop
        # the replica's phase is the NCO's, which the navigation filter sets; the
        # correction, in cycles too, brings it onto the carrier.
        accumulated = get_accumulated_carrier_phase(sat_state)
        correction = calc_carrier_phase_correction(track_state, group, prn)
        polarity = carrier_polarity(track_state, group, prn, layout, decoder)

        arc_start = isnothing(previous) ? runtime : previous.start_runtime
        known_polarity = arc_polarity(polarity, layout, synced_at, arc_start)
        continues =
            !isnothing(previous) &&
            continues_arc(previous, known_polarity, vector_controlled)
        if continues
            take_polarity!(previous, known_polarity)
            previous.unlocked_time =
                phase_locked ? 0.0 : previous.unlocked_time + (runtime - previous.runtime)
            advance!(previous, accumulated, runtime, logger.chunk_count)
            previous.correction = correction
            previous.vector_controlled = vector_controlled
        elseif phase_locked
            logger.accumulators[key] = CarrierPhaseAccumulator(
                get_carrier_phase(sat_state),
                accumulated,
                runtime,
                logger.chunk_count;
                intermediate_frequency = layout.intermediate_frequency,
                polarity = arc_polarity(polarity, layout, synced_at, runtime),
                correction,
                vector_controlled,
            )
        end
    end
    nothing
end
