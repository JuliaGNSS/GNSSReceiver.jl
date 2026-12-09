# ─────────────────────────────────────────────────────────────────────────────
# `receive` over a hardware correlator's loop process.
#
# Per chunk of raw samples:
#   1. acquisition — on the CPU, in a task of its own so the events keep
#      draining while it runs; a detected satellite is armed on a free hardware
#      channel with the code phase it had at the device sample the acquisition
#      window started at;
#   2. events — every channel's integrations feed the satellite's lock
#      detectors, its bits are queued with the device sample they completed at,
#      its loop states are kept for the common NCO update boundary;
#   3. lock — a satellite whose detectors lose it is released and later
#      reacquired;
#   4. navigation — every `pvt_update_interval`, the decoders are brought up to
#      one NCO update boundary B that every channel has passed, and the PVT is
#      solved from the loop states at B: code phases on one reception instant and
#      the bits that completed by it.
#
# The raw stream must be one the device names sample for sample: host sample k
# is device sample `sample_index_offset() + k` (GNSSM2SDR's raw stream fills a
# lost DMA buffer with zeros to keep it so).
# ─────────────────────────────────────────────────────────────────────────────

# How many of a satellite's loop states are kept for the common boundary.
const LOOP_STATE_HISTORY = 16

# How long, in seconds of wall time, an arm may wait for the loop's
# confirmation before it is given up, and a confirmed satellite's records may
# stop before it is let go. The loop confirms arms and publishes records in real
# time, while the raw samples this process runs on can arrive faster — a
# backlog after it was held up, at its start say — so these are not measured on
# the signal's clock, which runs ahead in such a burst.
const ARM_CONFIRM_TIMEOUT = 2.0
const RECORDS_STALE_AFTER = 1.0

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

# A confirmed satellite whose records stopped (the loop process stalled or
# dropped it) is as good as lost.
_stale(sat::HardwareSat, now) = sat.confirmed && now - sat.last_record_at > RECORDS_STALE_AFTER

# An arm the loop has not confirmed in time went missing, or its confirmation did.
_arm_timed_out(sat::HardwareSat, now) = !sat.confirmed && now - sat.armed_at > ARM_CONFIRM_TIMEOUT

"""
    HardwareReceiverState

What `receive` keeps over a loop process between chunks: the satellites by
hardware channel, the noise reference per band, the acquisition plans and
buffer, the latest PVT solution and the clocks.
"""
mutable struct HardwareReceiverState{Sig<:Tuple,Plans<:NamedTuple,B,Sats,DS<:GNSSDecoderState}
    const signals::Sig
    const acq_plans::Plans
    acquisition_buffer::B
    const channels::Vector{Union{Nothing,Sats}}
    # The decoders of satellites whose channels were freed, by group and PRN: a
    # satellite acquired again keeps what it decoded, as in the software
    # receiver, and only has its sync start over.
    const decoders::Dict{Tuple{Symbol,Int},DS}
    noise_channel::Int
    noise_sequence::UInt64
    noise_confirmed::Bool
    noise_armed_at::Float64             # wall time, as a satellite's arm
    pvt::PVTSolution
    runtime::typeof(1.0s)
    host_samples::Int64
    last_acquisition::typeof(1.0s)
    acquisition::Union{Nothing,Task}
    last_pvt::typeof(1.0s)
    last_output::typeof(1.0s)
    last_pvt_boundary::Int64
    arms::Int
    rejections::Int
    releases::Int
    # Outputs dropped because the consumers were behind.
    outputs_dropped::Int
end

function HardwareReceiverState(signals::Tuple, acq_plans::NamedTuple, acquisition_buffer, num_channels::Integer)
    signal = first(signals)
    HardwareReceiverState(
        signals, acq_plans, acquisition_buffer,
        Union{Nothing,_hardware_sat_type(signal)}[nothing for _ = 1:num_channels],
        Dict{Tuple{Symbol,Int},decoder_state_type(signal)}(),
        0, UInt64(0), false, -Inf, PVTSolution(), 0.0s, Int64(0), -Inf * 1.0s, nothing, -Inf * 1.0s,
        -Inf * 1.0s, typemin(Int64), 0, 0, 0, 0,
    )
end

# One satellite type for every group: the receiver's signals share one type
# here (several constellations would need a type per group; see the
# limitations in the docstring of `receive`).
_hardware_sat_type(signal) =
    HardwareSat{decoder_state_type(signal),typeof(ranging_signal(signal))}

"""
    receive(loop::HardwareLoop, measurement_channel, signals, sampling_freq;
            sample_index_offset, kwargs...)

Run the receiver over a hardware correlator: acquire from the raw samples on
`measurement_channel`, track on the FPGA through `loop`'s process, decode and
solve the PVT here. Returns a channel of [`ReceiverDataOfInterest`](@ref), one
per PVT solution, like the software [`receive`](@ref). Unlike it, a consumer
that falls 16 outputs behind misses outputs rather than holding up tracking.

`sample_index_offset` is the device's sample index of the stream's first
sample: an integer, or a function returning it (called once the first chunk
has arrived, so a stream that learns it from the samples can supply it).
The satellites are correlated on the band table's first band, whose RF input,
device and sampling frequency the loop process selects.

Keywords as the software receiver's where they apply — `acquire_every`,
`prns`, `pvt_update_interval`, `time_in_lock_before_calculating_pvt`,
`code_lock_cn0_threshold`, `enable_ionospheric_correction`,
`enable_tropospheric_correction`, `approximate_year` — plus `noise_prn` (the
decoy the band's noise reference starts on), `acquisition_doppler_coverage`
(the Doppler span the acquisition searches, wide by default because a hardware
front end's oscillator offset adds to the satellites' Doppler),
`acquisition_doppler_resolution` (the Doppler bin; finer bins integrate longer
and find weaker satellites; by default half the carrier Doppler pull-in range
the loop process publishes in its signal table, as the software receiver sizes
it from its own loop's) and `debug` (log each satellite's state and the solve
once a second).

Limitations: one band, one antenna, plain (non-combined) signals of one type,
scalar tracking, and no carrier phase: the accumulated carrier phase the loop
publishes, and its correction, are not read yet.
"""
function receive(
    loop::HardwareLoop,
    measurement_channel::SignalChannel,
    signals,
    sampling_freq;
    sample_index_offset,
    acquire_every = 10s,
    prns = nothing,
    pvt_update_interval = 100ms,
    time_in_lock_before_calculating_pvt = 2s,
    code_lock_cn0_threshold = DEFAULT_CODE_LOCK_CN0_THRESHOLD,
    enable_ionospheric_correction = true,
    enable_tropospheric_correction = true,
    approximate_year::Integer = year(now(UTC)),
    noise_prn::Integer = 32,
    acquisition_doppler_coverage = 20_000.0Hz,
    acquisition_doppler_resolution = nothing,
    debug::Bool = false,
)
    signals = as_signals(signals)
    assert_single_band(signals)
    assert_decodable(signals)
    all(s -> s isa AbstractGNSSSignal, signals) ||
        throw(ArgumentError("the hardware path tracks plain signals; a CombinedSignal is not supported yet"))
    allequal(map(typeof, signals)) ||
        throw(ArgumentError("the hardware path tracks one signal type for now"))
    num_antenna_channels(measurement_channel) == 1 ||
        throw(ArgumentError("the hardware path takes one antenna's raw samples"))
    sampling_frequency_hz = Float64(ustrip(Hz, sampling_freq))
    band = first(loop.bands)
    band.sampling_frequency_hz == sampling_frequency_hz ||
        throw(ArgumentError(
            "the loop runs at $(band.sampling_frequency_hz) Hz, the stream at $sampling_frequency_hz Hz"))

    # The software receiver's bin (half the loop's pull-in range) unless asked for
    # finer: a finer bin integrates longer coherently, which finds weaker
    # satellites and hands them over closer to their Doppler.
    resolutions = map(signals) do signal
        something(acquisition_doppler_resolution, 2 * 0.5 * carrier_doppler_pull_in_range(loop, signal))
    end
    _, acq_plans, num_acq_samples = plan_band_acquisition(signals, sampling_freq, resolutions; prns,
                                                          min_doppler_coverage = acquisition_doppler_coverage)
    T = eltype(eltype(measurement_channel))
    state = HardwareReceiverState(signals, acq_plans, SampleBuffer(T, num_acq_samples), loop.num_channels)
    data_channel = Channel{ReceiverDataOfInterest{SatelliteDataOfInterest{ComplexF64}}}(16)
    offset_ref = Ref{Int64}(-1)
    # On the interactive threadpool when there is one (`julia -t auto,1`, one
    # more if the raw stream's reader holds one): the acquisition's FFT tasks
    # fill the default pool for seconds, and a chunk loop waiting behind them
    # lets the raw stream overflow.
    Base.errormonitor(
        Threads.@spawn :interactive try
            while true
                measurement = try
                    take!(measurement_channel)
                catch e
                    e isa InvalidStateException && break
                    rethrow(e)
                end
                if offset_ref[] < 0
                    offset_ref[] = sample_index_offset isa Integer ? Int64(sample_index_offset) :
                                   Int64(sample_index_offset())
                end
                loop.segment.open || break
                new_pvt = @lock loop.lock process_hardware_chunk!(
                    state, loop, measurement, sampling_freq, offset_ref[];
                    acquire_every, pvt_update_interval, time_in_lock_before_calculating_pvt,
                    code_lock_cn0_threshold, enable_ionospheric_correction,
                    enable_tropospheric_correction, approximate_year, noise_prn, debug,
                )
                # The loop was closed under the run: there is nothing to track with.
                loop.segment.open || break
                if new_pvt || state.runtime - state.last_output >= 3 * pvt_update_interval / 2
                    try
                        _offer!(data_channel, hardware_data_of_interest(state)) ||
                            (state.outputs_dropped += 1)
                    catch e
                        e isa InvalidStateException || rethrow(e)
                        break
                    end
                    state.last_output = state.runtime
                end
            end
        catch e
            # The run failed — the loop process stopped beating, say. Closing the
            # channel quietly would end the consumers' loop as if the stream had
            # ended; with the exception, their next `take!` throws it.
            close(data_channel, e)
            rethrow()
        finally
            # Not over a failure's exception: a plain `close` would replace it.
            isopen(data_channel) && close(data_channel)
            close(measurement_channel)
        end
    )
    data_channel
end

# Hand `d` to the consumers unless they are behind: a full channel would block
# the chunk loop, and with it the heartbeat and the draining of the event rings,
# so a slow GUI would lose tracking history. A dropped output is superseded by
# the next. Throws `InvalidStateException` once the consumers have closed it.
function _offer!(ch::Channel, d)
    @lock ch begin
        isopen(ch) || throw(InvalidStateException("Channel is closed.", :closed))
        Base.n_avail(ch) < ch.sz_max || return false
        put!(ch, d)
    end
    true
end

"""
    process_hardware_chunk!(state, loop, measurement, sampling_freq, sample_index_offset; kwargs...) -> Bool

One chunk: acquisition, arms, events, lock, navigation. Returns whether a new
PVT solution was computed.
"""
function process_hardware_chunk!(
    state::HardwareReceiverState,
    loop::HardwareLoop,
    measurement,
    sampling_freq,
    sample_index_offset::Int64;
    acquire_every,
    pvt_update_interval,
    time_in_lock_before_calculating_pvt,
    code_lock_cn0_threshold,
    enable_ionospheric_correction,
    enable_tropospheric_correction,
    approximate_year,
    noise_prn,
    debug = false,
    now = time(),
)
    sampling_frequency_hz = Float64(ustrip(Hz, sampling_freq))
    num_samples = size(measurement, 1)
    signal_duration = num_samples / sampling_freq
    loop.segment.open || return false
    HLP.receiver_heartbeat!(loop.segment)
    # The loop process is the only source of tracking: without it the run is over.
    if fld(state.runtime, 1.0s) != fld(state.runtime + signal_duration, 1.0s) && !is_alive(loop)
        error("the loop process at $(loop.path) stopped beating")
    end
    state.host_samples += num_samples
    chunk_end = sample_index_offset + state.host_samples          # device sample after the chunk

    _acquire!(state, loop, measurement, sampling_freq, chunk_end, acquire_every; code_lock_cn0_threshold, now)
    _drain!(state, loop, now)
    # After the drain: a confirmation that came while this process was held up
    # is read before the arm is given up on.
    _arm_noise_reference!(state, loop, chunk_end, sampling_frequency_hz; noise_prn, now)

    # Lock, and the satellites it lets go.
    for (ch, sat) in pairs(state.channels)
        isnothing(sat) && continue
        if sat.rejected
            # The loop freed the channel itself.
            _free_channel!(state, loop, ch; release = false)
            continue
        end
        if _arm_timed_out(sat, now)
            # The arm (or its confirmation) went missing: free the channel.
            _free_channel!(state, loop, ch)
            continue
        end
        update_lock!(sat, sampling_freq)
        if !is_in_lock(sat.state) || _stale(sat, now)
            _free_channel!(state, loop, ch)
        end
    end

    state.runtime += signal_duration
    _navigate!(state, loop; pvt_update_interval, time_in_lock_before_calculating_pvt,
               enable_ionospheric_correction, enable_tropospheric_correction, approximate_year, debug)
end

# The band's noise reference: the C/N₀ of every satellite is measured against
# it, so an arm that was rejected or never confirmed is tried again — the
# receiver's own, and the decoys the loop re-arms it onto by itself.
function _arm_noise_reference!(state::HardwareReceiverState, loop::HardwareLoop, application_sample_index::Integer,
                               sampling_frequency_hz::Float64; noise_prn, now = time())
    state.noise_confirmed && return state
    now - state.noise_armed_at > ARM_CONFIRM_TIMEOUT || return state
    ch = loop.num_channels
    state.noise_sequence = send_command!(loop, HLP.COMMAND_ARM, ch, arm_command(
        first(state.signals), noise_prn; carrier_doppler = 3000.0Hz, code_phase = 0.0, application_sample_index,
        sampling_frequency_hz, signal_index = 0))
    state.noise_channel = ch
    state.noise_armed_at = now
    state
end

# Free hardware channel `ch`: release it on the loop, unless the loop freed it
# itself, and keep its satellite's decoder for when the satellite is acquired
# again.
function _free_channel!(state::HardwareReceiverState, loop::HardwareLoop, ch::Integer; release::Bool = true)
    sat = state.channels[ch]
    if release
        send_command!(loop, HLP.COMMAND_RELEASE, ch, HLP.ReleaseCommand())
        state.releases += 1
    end
    state.decoders[(sat.group_key, sat.prn)] = sat.state.decoder
    state.channels[ch] = nothing
    state
end

# ── Acquisition ──────────────────────────────────────────────────────────────

function _acquire!(state, loop, measurement, sampling_freq, chunk_end, acquire_every; code_lock_cn0_threshold,
                   now = time())
    task = state.acquisition
    if !isnothing(task)
        istaskdone(task) || return nothing
        state.acquisition = nothing
        state.last_acquisition = state.runtime
        state.acquisition_buffer = SampleBuffers.reset(state.acquisition_buffer)
        if istaskfailed(task)
            # A failed search costs one interval, not the run.
            @error "acquisition failed" exception = (task.exception, task.backtrace) maxlog = 5
            return nothing
        end
        results, application_sample_index = fetch(task)
        _arm_acquired!(state, loop, results, application_sample_index, Float64(ustrip(Hz, sampling_freq));
                       code_lock_cn0_threshold,
                       now)
        return nothing
    end
    state.runtime - state.last_acquisition >= acquire_every || return nothing
    any(isnothing, view(state.channels, 1:(loop.num_channels-1))) || return nothing
    state.acquisition_buffer = buffer(state.acquisition_buffer, @view(measurement[:, 1]))
    SampleBuffers.isfull(state.acquisition_buffer) || return nothing
    # The window's first sample, on the device's counter.
    window = copy(SampleBuffers.get_samples(state.acquisition_buffer))
    application_sample_index = chunk_end - length(window)
    tracked = Set((sat.group_key, sat.prn) for sat in state.channels if !isnothing(sat))
    plans = state.acq_plans
    signals = state.signals
    # The band's samples put zero Doppler at its IF; the Dopplers found are
    # relative to it, as the loop's are.
    intermediate_frequency = first(loop.bands).intermediate_frequency_hz * Hz
    state.acquisition = loop.acquisition = Threads.@spawn begin
        # Each of a group's plans searches the PRNs it was built for (see
        # `plan_band_acquisition`).
        results = map(signals) do signal
            key = signal_group_key(signal)
            mapreduce(vcat, acquisition_plans(plans[key]); init = Any[]) do plan
                prns = [p for p in plan.prns if !((key, p) in tracked)]
                isempty(prns) ? Any[] : acquire!(plan, window, prns; intermediate_frequency)
            end
        end
        results, application_sample_index
    end
    nothing
end

function _arm_acquired!(state, loop, results, application_sample_index, sampling_frequency_hz;
                        code_lock_cn0_threshold = DEFAULT_CODE_LOCK_CN0_THRESHOLD, now = time())
    for (signal, group_results) in zip(state.signals, results)
        key = signal_group_key(signal)
        for res in sort(filter(r -> is_detected(r; pfa = ACQUISITION_PFA), group_results); by = r -> r.cn0, rev = true)
            any(s -> !isnothing(s) && s.group_key == key && s.prn == res.prn, state.channels) && continue
            ch = findfirst(isnothing, view(state.channels, 1:(loop.num_channels-1)))
            isnothing(ch) && return nothing
            seq = send_command!(loop, HLP.COMMAND_ARM, ch, arm_command(
                ranging_signal(signal), res.prn; carrier_doppler = res.carrier_doppler, code_phase = res.code_phase,
                application_sample_index, sampling_frequency_hz, group_key = key))
            seq == 0 && return nothing          # the command ring is full: the next search retries
            state.channels[ch] = HardwareSat(signal, res.prn, ch, seq, code_lock_cn0_threshold, now;
                                             decoder = pop!(state.decoders, (key, res.prn), nothing))
            state.arms += 1
        end
    end
    nothing
end

# ── Events ───────────────────────────────────────────────────────────────────

function _drain!(state::HardwareReceiverState, loop::HardwareLoop, now = time())
    on_lost = ch -> begin
        sat = state.channels[ch]
        # Bits may be among what was lost: the decoder cannot count across it.
        isnothing(sat) || push_bit_break!(sat, isempty(sat.bit_samples) ? latest_boundary(sat) : last(sat.bit_samples))
        nothing
    end
    drain_events!(loop; on_lost) do ch, tag, ring, view
        sat = state.channels[ch]
        kind = tag.kind
        if kind == HLP.EVENT_STATUS
            ev = HLP.payload(HLP.StatusEvent, ring, view)
            isnothing(ev) && return nothing
            if ch == state.noise_channel && ev.sequence == state.noise_sequence
                if ev.code == HLP.STATUS_ARMED
                    state.noise_confirmed = true
                elseif ev.code == HLP.STATUS_ARM_REJECTED
                    # The receiver's arm, or one of the loop's own re-arms onto a
                    # fresh decoy, which the device could not commit: either way
                    # the loop freed the channel, and it is armed again.
                    @warn "the loop process rejected the noise reference; retrying" reason = Int(ev.reason) maxlog = 5
                    state.noise_confirmed = false
                    state.noise_armed_at = -Inf
                end
            end
            isnothing(sat) && return nothing
            ev.sequence == sat.arm_sequence || ev.code == HLP.STATUS_SYNC_LOST || return nothing
            if ev.code == HLP.STATUS_ARMED
                sat.confirmed = true
                sat.last_record_at = now
            elseif ev.code == HLP.STATUS_ARM_REJECTED
                sat.rejected = true
                state.rejections += 1
                @warn "the loop process rejected an arm" channel = ch prn = sat.prn reason = Int(ev.reason) maxlog = 20
            elseif ev.code == HLP.STATUS_SYNC_LOST
                # In the queue where it happened: the bits before it were
                # published before it.
                push_bit_break!(sat, tag.sample_index)
                sat.sync_losses += 1
            end
            return nothing
        end
        (isnothing(sat) || !sat.confirmed || Int(tag.prn) != sat.prn) && return nothing
        if kind == HLP.EVENT_INTEGRATION
            ev = HLP.payload(HLP.IntegrationEvent, ring, view)
            isnothing(ev) && return nothing
            push_record!(sat, ev.prompt, ev.num_integrated_samples, ev.cn0_dbhz, ev.num_code_periods)
            sat.last_record_at = now
        elseif kind == HLP.EVENT_BIT
            ev = HLP.payload(HLP.BitEvent, ring, view)
            isnothing(ev) && return nothing
            push!(sat.bit_samples, tag.sample_index)
            push!(sat.bit_values, ev.soft_bit)
        elseif kind == HLP.EVENT_LOOP_STATE
            ev = HLP.payload(HLP.LoopStateEvent, ring, view)
            isnothing(ev) && return nothing
            _push_loop_state!(sat, tag.sample_index, ev)
        end
        nothing
    end
end

# ── Navigation ───────────────────────────────────────────────────────────────

# The newest NCO update boundary whose bits every satellite has published: each
# one's loop state at the boundary after it has been read.
function _common_boundary(state::HardwareReceiverState)
    common = typemax(Int64)
    any_sat = false
    for sat in state.channels
        isnothing(sat) && continue
        sat.confirmed || continue
        latest = latest_boundary(sat)
        latest == typemin(Int64) && continue
        previous = sat.loop_state_head == 0 ? typemin(Int64) :
                   sat.loop_state_boundaries[mod1(sat.loop_state_head - 1, LOOP_STATE_HISTORY)]
        previous == typemin(Int64) && continue
        common = min(common, previous)
        any_sat = true
    end
    any_sat ? common : typemin(Int64)
end

function _navigate!(state::HardwareReceiverState, loop; pvt_update_interval, time_in_lock_before_calculating_pvt,
                    enable_ionospheric_correction, enable_tropospheric_correction, approximate_year,
                    debug = false)
    B = _common_boundary(state)
    B == typemin(Int64) && return false
    # Keep every decoder current up to B.
    for sat in state.channels
        isnothing(sat) || decode_until!(sat, B)
    end
    state.runtime - state.last_pvt >= pvt_update_interval || return false
    B > state.last_pvt_boundary || return false
    observations = NamedTuple{map(signal_group_key, state.signals)}(map(state.signals) do signal
        key = signal_group_key(signal)
        ranging = ranging_signal(signal)
        Obs = PositionVelocityTime.SignalObservation{Float64,decoder_state_type(signal),typeof(ranging)}
        prns = Int[]
        group_observations = Obs[]
        for sat in state.channels
            (isnothing(sat) || sat.group_key != key) && continue
            is_pvt_ready(sat.state, time_in_lock_before_calculating_pvt) || continue
            ev = loop_state_at(sat, B)
            isnothing(ev) && continue
            push!(prns, sat.prn)
            push!(group_observations, Obs(;
                decoder = sat.state.decoder,
                signal = ranging,
                code_phase = ev.code_phase_chips,
                carrier_doppler = ev.carrier_doppler_hz * Hz,
            ))
        end
        Dictionary(prns, group_observations)
    end)
    # An update it cannot solve — too few PVT-ready satellites, or a degenerate
    # geometry — keeps the previous solution, as in the software receiver.
    result = calc_pvt(observations, state.pvt; enable_ionospheric_correction, enable_tropospheric_correction,
                      approximate_year)
    result.status == PositionVelocityTime.solved && (state.pvt = result.solution)
    if debug && fld(state.runtime, 1.0s) != fld(state.runtime - pvt_update_interval, 1.0s)
        for sat in state.channels
            isnothing(sat) && continue
            st = sat.state
            dec = st.decoder
            ev = loop_state_at(sat, B)
            @info "hardware sat" prn = sat.prn channel = sat.channel confirmed = sat.confirmed in_lock = is_in_lock(st) ranging_ready = is_ranging_ready(st) time_in_lock = st.time_in_lock has_state_at_B = !isnothing(ev) code_phase = (isnothing(ev) ? NaN : ev.code_phase_chips) sync = (isnothing(ev) ? false : (ev.flags & HLP.STATE_BIT_OR_SECONDARY_CODE_SYNCED) != 0) bits_since_time_reference = dec.num_bits_since_time_reference positioning_data = has_positioning_data(dec) healthy = is_sat_healthy(dec) sync_losses = sat.sync_losses queued_bits = length(sat.bit_values)
        end
        @info "hardware pvt" B status = result.status fix = !isnothing(state.pvt.time) observations = length(state.pvt.observations)
    end
    state.last_pvt = state.runtime
    state.last_pvt_boundary = B
    true
end

# ── Output ───────────────────────────────────────────────────────────────────

function hardware_data_of_interest(state::HardwareReceiverState)
    sat_data = Dictionary{Tuple{Symbol,Int},SatelliteDataOfInterest{ComplexF64}}()
    for sat in state.channels
        isnothing(sat) && continue
        sat.confirmed || continue
        insert!(sat_data, (sat.group_key, sat.prn), SatelliteDataOfInterest(
            sat.cn0_dbhz * dBHz, sat.last_prompt, is_sat_healthy(sat.state.decoder), false,
            is_ranging_ready(sat.state), is_in_lock(sat.state)))
    end
    ReceiverDataOfInterest(sat_data, state.pvt, state.runtime)
end
