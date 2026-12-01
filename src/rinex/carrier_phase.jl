# Continuous carrier phase
#
# Tracking counts the carrier phase the replica accumulates from the carrier Doppler, every
# cycle and without the intermediate frequency (`get_accumulated_carrier_phase`). An arc
# differences that count against its value at the arc's start, and takes the fraction from
# the replica's phase at the start, which the count, starting at zero, does not carry.

"""
    CarrierPhaseAccumulator(fractional, accumulated, runtime, chunk;
                            intermediate_frequency = 0.0, polarity = 0, correction = 0.0,
                            vector_controlled = false)

Continuous carrier phase of one tracking arc of one satellite, in cycles, against the
receiver's oscillator (`update_clock_phase!` takes its drift out), started from the
replica's fractional phase `fractional` and Tracking's accumulated carrier phase
`accumulated` at receiver time `runtime`. Advanced once per processed chunk by
[`advance!`](@ref). When an arc ends and a new one starts is set out in `phase_arcs.jl`;
each new arc's first epoch carries the loss-of-lock indicator.
"""
mutable struct CarrierPhaseAccumulator
    # Tracking's accumulated carrier phase [cycles] at the arc's start.
    accumulated_start::Float64
    # Receiver time [s] of the chunk this arc was last advanced on.
    runtime::Float64
    # Index of the chunk this arc was last advanced on, so an arc that ended (the satellite
    # was not advanced on the current chunk) is recognised without comparing times.
    last_chunk::Int
    # The carrier phase the replica accumulated from the carrier Doppler since this arc
    # started [cycles].
    phase::Float64
    # The carrier beat phase [cycles] at the arc's start: the replica's fractional phase with
    # the IF ramp taken out, so it is measured against the receiver's oscillator as every
    # satellite's is. With `phase` it is the beat phase now.
    beat_phase::Float64
    # In the vector loop the navigation filter sets the carrier NCO, so the replica drifts off
    # the carrier: the residual PLL's estimate of that [cycles, every cycle counted] at the
    # latest chunk's end, `0` out of the vector loop. And whether the satellite was in it.
    correction::Float64
    vector_controlled::Bool
    # The carrier's polarity against the replica, latched for the arc (`0` until known):
    # `-1` where the Costas loop locked half a cycle off it (see `carrier_polarity`).
    polarity::Int8
    # The RINEX phase ambiguity: a whole number of cycles (`NaN` until set), chosen on the
    # arc's first pseudorange to keep the written cycle counts in the range a receiver would
    # report. Whole, so the fractional part stays the measured one.
    anchor::Float64
    # True while the arc's first epoch has not been written yet, so that epoch carries the
    # loss-of-lock indicator.
    restarted::Bool
    # How long [s] the scalar carrier loop has reported itself out of phase lock in a row,
    # which ends the arc at `ARC_UNLOCKED_TIME` (see `phase_measurable`).
    unlocked_time::Float64
    # Receiver time [s] the arc started at: a polarity the decoder resolved before it does
    # not speak for it (see `arc_polarity`).
    start_runtime::Float64
end

CarrierPhaseAccumulator(
    fractional,
    accumulated,
    runtime,
    chunk;
    intermediate_frequency = 0.0,
    polarity = 0,
    correction = 0.0,
    vector_controlled = false,
) = CarrierPhaseAccumulator(
    accumulated,
    runtime,
    chunk,
    0.0,
    rem(fractional - intermediate_frequency * runtime, 1.0, RoundNearest),
    correction,
    vector_controlled,
    Int8(polarity),
    NaN,
    true,
    0.0,
    runtime,
)

# The arc's beat phase now [cycles]: the replica's, corrected onto the carrier in the vector
# loop, and half a cycle on where the loop locked off the carrier.
carrier_beat_phase(acc::CarrierPhaseAccumulator) =
    acc.beat_phase + acc.phase + acc.correction + (acc.polarity < 0 ? 0.5 : 0.0)

"""
    advance!(acc::CarrierPhaseAccumulator, accumulated, runtime, chunk)

Advance `acc` to `chunk`, which ended at `runtime` with Tracking's accumulated carrier phase
`accumulated` (cycles). Returns `acc`.
"""
function advance!(acc::CarrierPhaseAccumulator, accumulated, runtime, chunk)
    # Only the Doppler tracks the changing range, which is what Tracking counts. The
    # oscillator's drift stays in, alike for every satellite (`update_clock_phase!`).
    acc.phase = accumulated - acc.accumulated_start
    acc.runtime = runtime
    acc.last_chunk = chunk
    acc
end
