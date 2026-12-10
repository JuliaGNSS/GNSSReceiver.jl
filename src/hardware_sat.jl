# ─────────────────────────────────────────────────────────────────────────────
# One satellite on a hardware channel, as the receiver keeps it between the
# loop process's events: its decoder and lock detectors, the bits waiting to be
# decoded, the newest loop states, and the integrations since the last lock
# update. Nothing here talks to the loop process; `receive_hardware.jl` feeds it.
# ─────────────────────────────────────────────────────────────────────────────

# How many of a satellite's loop states are kept for the common boundary.
const LOOP_STATE_HISTORY = 16

"""
    HardwareSat

One satellite on a hardware channel, as the receiver sees it through the loop's
events: its decoder and lock detectors (a [`ReceiverSatState`](@ref)), the bits
waiting for the decoder, the latest loop states and this chunk's integrations.
"""
mutable struct HardwareSat{DS<:GNSSDecoderState,S<:AbstractGNSSSignal}
    const signal::S
    const group_key::Symbol
    const prn::Int
    const channel::Int
    const arm_sequence::UInt64
    state::ReceiverSatState{DS}
    confirmed::Bool
    rejected::Bool
    # When the arm was sent and the latest integration came, in wall time (`time()`).
    armed_at::Float64
    last_record_at::Float64
    # Bits not yet decoded, with the device sample their integration ended at. A
    # NaN entry is a break in the bit stream — the loop lost its bit sync, or
    # events were lost — where the decoder must start its sync over.
    const bit_samples::Vector{Int64}
    const bit_values::Vector{Float32}
    sync_losses::Int
    # The newest loop states, a ring keyed by boundary.
    const loop_state_boundaries::Vector{Int64}
    const loop_states::Vector{HLP.LoopStateEvent}
    loop_state_head::Int
    # The integrations since the last lock update, one entry each: the prompt, the
    # C/N₀ the loop published with it in dB-Hz (the latest one where it had none
    # yet), the device samples it integrated and the code periods it spans. The
    # detectors run on these, integration by integration: their clock is the
    # device's, not the arrival of raw chunks, which comes in bursts whenever this
    # process has been held up.
    const prompts::Vector{ComplexF64}
    const record_cn0s::Vector{Float64}
    const record_samples::Vector{Int64}
    const record_code_periods::Vector{Int32}
    last_prompt::ComplexF64
    cn0_dbhz::Float64
    # The carrier loop's phase-lock indicator, recomputed on the published prompts:
    # the wire carries the loop's prompts but not its verdict.
    phase_lock::TrackingLoops.PhaseLockDetector
end

function HardwareSat(signal, prn::Int, channel::Int, sequence::UInt64, code_lock_cn0_threshold, now::Float64;
                     decoder = nothing)
    # A satellite tracked before keeps what it decoded; only its sync starts over.
    decoder = isnothing(decoder) ? GNSSDecoderState(data_signal(signal), prn) : reset_decoder_state!(decoder)
    state = ReceiverSatState(signal, prn, decoder, float(code_lock_cn0_threshold))
    HardwareSat(
        ranging_signal(signal), signal_group_key(signal), prn, channel, sequence, state, false, false, now, -Inf,
        Int64[], Float32[], 0,
        fill(typemin(Int64), LOOP_STATE_HISTORY), Vector{HLP.LoopStateEvent}(undef, LOOP_STATE_HISTORY), 0,
        ComplexF64[], Float64[], Int64[], Int32[], complex(0.0, 0.0), -Inf, TrackingLoops.PhaseLockDetector(),
    )
end

# One integration of the satellite's, for the next lock update. `cn0_dbhz` is
# `-Inf` where the loop had no C/N₀ for it (its noise reference not measured
# yet): the latest one stands in.
function push_record!(sat::HardwareSat, prompt, num_integrated_samples, cn0_dbhz, num_code_periods = 1)
    isfinite(cn0_dbhz) && (sat.cn0_dbhz = cn0_dbhz)
    push!(sat.prompts, prompt)
    push!(sat.record_cn0s, sat.cn0_dbhz)
    push!(sat.record_samples, num_integrated_samples)
    push!(sat.record_code_periods, num_code_periods)
    sat.last_prompt = prompt
    sat
end

function _push_loop_state!(sat::HardwareSat, boundary::Int64, ev::HLP.LoopStateEvent)
    sat.loop_state_head = mod1(sat.loop_state_head + 1, LOOP_STATE_HISTORY)
    sat.loop_state_boundaries[sat.loop_state_head] = boundary
    sat.loop_states[sat.loop_state_head] = ev
    nothing
end

latest_boundary(sat::HardwareSat) =
    sat.loop_state_head == 0 ? typemin(Int64) : sat.loop_state_boundaries[sat.loop_state_head]

function loop_state_at(sat::HardwareSat, boundary::Int64)
    for k in eachindex(sat.loop_state_boundaries)
        sat.loop_state_boundaries[k] == boundary && return sat.loop_states[k]
    end
    nothing
end

# A break in the satellite's bit stream at device sample `sample`.
function push_bit_break!(sat::HardwareSat, sample::Int64)
    push!(sat.bit_samples, sample)
    push!(sat.bit_values, NaN32)
    sat
end

# Decode every queued bit that completed at or before `boundary`, in order,
# starting the decoder's sync over at every break.
function decode_until!(sat::HardwareSat, boundary::Int64)
    n = 0
    while n < length(sat.bit_samples) && sat.bit_samples[n+1] <= boundary
        n += 1
    end
    n == 0 && return sat
    st = sat.state
    decoder = st.decoder
    first = 1
    for k = 1:n
        isnan(sat.bit_values[k]) || continue
        k > first && (decoder = decode!(decoder, view(sat.bit_values, first:(k-1)), k - first))
        decoder = reset_decoder_state!(decoder)
        first = k + 1
    end
    n >= first && (decoder = decode!(decoder, view(sat.bit_values, first:n), n - first + 1))
    sat.state = @set st.decoder = decoder
    deleteat!(sat.bit_samples, 1:n)
    deleteat!(sat.bit_values, 1:n)
    sat
end

# The phase-lock detector after one more prompt, and whether it reads lock: the
# indicator TrackingLoops' carrier-loop staging keeps on the same filtered prompts,
# with its time constant and threshold, so the receiver's carrier lock answers the
# question the loop's own `is_phase_locked` does.
function _advance_phase_lock(detector, signal, prompt, num_code_periods)
    time_constant = TrackingLoops._phase_lock_time_constant(signal, num_code_periods)
    detector = TrackingLoops._advance_lock_detector(detector, prompt, time_constant)
    detector, detector.indicator >= TrackingLoops._PHASE_LOCK_THRESHOLD
end

# The integrations since the last update into the satellite's lock detectors, one
# at a time, each with its own C/N₀ for the signal time it covered. However many
# integrations a chunk drains — hundreds after this process was held up — the
# detectors end where they would have integration by integration: a burst is not
# judged by its last C/N₀ alone, charged with the whole burst's duration.
function update_lock!(sat::HardwareSat, sampling_freq)
    st = sat.state
    # Nothing measured since (the arm has not landed, or no integration arrived):
    # the detectors wait — `_stale` decides when waiting has gone on too long.
    (!sat.confirmed || isempty(sat.prompts)) && return sat
    code = st.code_lock_detector
    carrier = st.carrier_lock_detector
    phase_lock = sat.phase_lock
    covered = 0.0s
    for k in eachindex(sat.prompts)
        duration = uconvert(s, sat.record_samples[k] / sampling_freq)
        code = update(code, sat.record_cn0s[k] * dBHz, duration, duration)
        phase_lock, phase_locked =
            _advance_phase_lock(phase_lock, sat.signal, sat.prompts[k], sat.record_code_periods[k])
        carrier = update(carrier, phase_locked, duration)
        covered += duration
    end
    sat.phase_lock = phase_lock
    sat.state = ReceiverSatState(st.prn, st.decoder, code, carrier, st.time_in_lock + covered, 0.0s, 0, false)
    empty!(sat.prompts)
    empty!(sat.record_cn0s)
    empty!(sat.record_samples)
    empty!(sat.record_code_periods)
    sat
end
