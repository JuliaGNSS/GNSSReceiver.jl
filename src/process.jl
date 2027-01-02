# Acquire / reacquire the constellations of ONE band from its own sample chunk,
# threading the receiver-wide `TrackState`. Only acquisition is per-band (each
# band buffers its own RF stream); tracking, decoding and PVT run once across all
# bands in `process`. `receiver_sat_states`, `acquisition_buffer` and
# `last_time_acquisition_ran` are this band's slices. Returns the threaded
# `track_state` plus this band's updated satellite-state dicts, buffer and timer.
function acquire_band(
    track_state,
    receiver_sat_states,
    acquisition_buffer,
    signals,
    acq_plans,
    chunk,
    last_time_acquisition_ran,
    interm_freq,
    runtime,
    acquisition_interval,
    code_lock_cn0_threshold,
    subsample_interpolation,
)
    num_samples = size(chunk, 1)

    # Only fill the acquisition buffer when acquisition could plausibly fire —
    # the periodic interval has elapsed, or some satellite qualifies for
    # reacquisition. This avoids a memcpy on every steady-state chunk. A chunk
    # that skips buffering empties the buffer instead (an O(1) length reset):
    # whatever it held is no longer contiguous with the next pushed chunk, and
    # both `acquire!`'s coherent integration and `correct_code_phases` require
    # the buffered window to be gap-free and to end at the current chunk.
    needs_buffering =
        runtime - last_time_acquisition_ran >= acquisition_interval ||
        any(sat_state_dict -> any(should_reacquire, sat_state_dict), values(receiver_sat_states))
    acquisition_buffer = if needs_buffering
        buffer(acquisition_buffer, @view(chunk[:, 1]))
    else
        SampleBuffers.reset(acquisition_buffer)
    end

    run_periodic_acquisition =
        SampleBuffers.isfull(acquisition_buffer) &&
        runtime - last_time_acquisition_ran >= acquisition_interval

    # Acquire / reacquire per constellation, threading the shared TrackState.
    # A type-stable fold over the signals tuple keeps `receiver_sat_states`
    # concretely typed; a plain loop collecting into a Vector{Any} would box the
    # per-signal dicts and make the whole per-chunk path type-unstable.
    # `receiver_sat_states` and `acq_plans` are this band's per-group slices, already
    # ordered to match `signals` by the caller (`_acquire_all_bands` selects them by
    # `map(signal_group_key, signals)`), so their `values` zip positionally with
    # `signals` inside `_acquire_all_signals`.
    track_state, new_sat_state_dicts = _acquire_all_signals(
        track_state,
        signals,
        values(receiver_sat_states),
        values(acq_plans),
        (
            acquisition_buffer,
            interm_freq,
            code_lock_cn0_threshold,
            num_samples,
            run_periodic_acquisition,
            subsample_interpolation,
        ),
    )
    receiver_sat_states = NamedTuple{keys(receiver_sat_states)}(new_sat_state_dicts)
    if run_periodic_acquisition
        last_time_acquisition_ran = runtime
        # Reset buffer after periodic acquisition so stale samples aren't reused.
        acquisition_buffer = SampleBuffers.reset(acquisition_buffer)
    end

    track_state, receiver_sat_states, acquisition_buffer, last_time_acquisition_ran
end

# Type-stable recursion over the aligned per-band tuples: acquire each band in
# turn, threading the shared `track_state` and merging each band's updated
# satellite-state dicts, acquisition buffer and acquisition timer back into the
# receiver-wide NamedTuples. `invariant_acq_args` bundles the invariant (band-independent)
# acquisition arguments. `acq_plans` is the receiver-wide plan NamedTuple; each
# band selects its own entries by group key.
@inline _acquire_all_bands(
    track_state,
    receiver_sat_states,
    acquisition_buffers,
    last_time_acquisition_ran,
    ::Tuple{},
    ::Tuple{},
    ::Tuple{},
    ::Tuple{},
    acq_plans,
    invariant_acq_args,
) = (track_state, receiver_sat_states, acquisition_buffers, last_time_acquisition_ran)
@inline function _acquire_all_bands(
    track_state,
    receiver_sat_states,
    acquisition_buffers,
    last_time_acquisition_ran,
    band_keys::Tuple,
    band_signals::Tuple,
    chunks::Tuple,
    interm_freqs::Tuple,
    acq_plans,
    invariant_acq_args,
)
    band_key = first(band_keys)
    signals = first(band_signals)
    group_keys = map(signal_group_key, signals)
    track_state, band_receiver_sat_states, band_acquisition_buffer, band_last_time_acquisition_ran = acquire_band(
        track_state,
        receiver_sat_states[group_keys],
        acquisition_buffers[band_key],
        signals,
        acq_plans[group_keys],
        first(chunks),
        last_time_acquisition_ran[band_key],
        first(interm_freqs),
        invariant_acq_args...,
    )
    receiver_sat_states = merge(receiver_sat_states, band_receiver_sat_states)
    acquisition_buffers = merge(acquisition_buffers, NamedTuple{(band_key,)}((band_acquisition_buffer,)))
    last_time_acquisition_ran =
        merge(last_time_acquisition_ran, NamedTuple{(band_key,)}((band_last_time_acquisition_ran,)))
    _acquire_all_bands(
        track_state,
        receiver_sat_states,
        acquisition_buffers,
        last_time_acquisition_ran,
        Base.tail(band_keys),
        Base.tail(band_signals),
        Base.tail(chunks),
        Base.tail(interm_freqs),
        acq_plans,
        invariant_acq_args,
    )
end

# Run `_acquire_all_bands` only when it can change something — a periodic scan
# is due on some band, or a satellite qualifies for reacquisition — since on a
# steady-state chunk its per-band buffer resets and NamedTuple merges would
# allocate for a no-op. When skipping, any buffer still holding samples is
# emptied so the next scan's coherent window stays gap-free. Returns the same
# four values (`track_state`, per-group satellite states, per-band acquisition
# buffers and timers), same types, on both paths.
function acquire_if_due(
    receiver_state,
    band_keys,
    band_signals,
    band_chunks,
    interm_freqs,
    acq_plans,
    runtime;
    acquisition_interval,
    code_lock_cn0_threshold,
    subsample_interpolation,
)
    acq_due = any(
        t -> runtime - t >= acquisition_interval,
        values(receiver_state.last_time_acquisition_ran),
    )
    reacq_due =
        any(d -> any(should_reacquire, d), values(receiver_state.receiver_sat_states))
    if acq_due || reacq_due
        _acquire_all_bands(
            receiver_state.track_state,
            receiver_state.receiver_sat_states,
            receiver_state.acquisition_buffers,
            receiver_state.last_time_acquisition_ran,
            band_keys,
            band_signals,
            band_chunks,
            interm_freqs,
            acq_plans,
            (
                runtime,
                acquisition_interval,
                code_lock_cn0_threshold,
                subsample_interpolation,
            ),
        )
    else
        buffers =
            all(b -> b.current_length == 0, values(receiver_state.acquisition_buffers)) ?
            receiver_state.acquisition_buffers :
            map(SampleBuffers.reset, receiver_state.acquisition_buffers)
        (
            receiver_state.track_state,
            receiver_state.receiver_sat_states,
            buffers,
            receiver_state.last_time_acquisition_ran,
        )
    end
end

"""
    process(receiver_state, acq_plans, chunks, band_signals, sampling_freq,
            interm_freqs = map(_ -> 0.0Hz, band_signals); kwargs...)

Advance the receiver by one chunk of samples per band and return the next
`ReceiverState`.

A single chunk runs the whole per-cycle pipeline: it (re)acquires satellites per band via
`acq_plans` at most every `acquisition_interval` (buffering samples only when acquisition
could fire), tracks every band's satellites from one `TrackState`, updates their lock
detectors and, once enough have been locked for `time_in_lock_before_calculating_pvt`,
recomputes the fused multi-GNSS PVT solution every `pvt_update_interval`.
Satellites that drop out of lock are removed and reacquired
with a bounded quadratic back-off. `chunks`, `band_signals` and `interm_freqs` are
tuples aligned band-by-band (`interm_freqs` defaults to `0 Hz` for every band), and
`acq_plans` is one `NamedTuple` keyed by group key across all bands. This is the function
[`receive`](@ref) calls for each chunk; see it for the remaining keyword arguments.
"""
function process(
    receiver_state::ReceiverState,
    acq_plans,
    chunks::Tuple,
    band_signals::Tuple,
    sampling_freq,
    interm_freqs::Tuple = map(_ -> 0.0Hz, band_signals);
    downconvert_and_correlator = CPUDownconvertAndCorrelator(; threaded = true),
    num_ants::NumAnts{N} = NumAnts(1),
    acquisition_interval = 10s,
    pvt_update_interval = 100ms,
    time_in_lock_before_calculating_pvt = 2s,
    subsample_interpolation = true,
    enable_ionospheric_correction = true,
    enable_tropospheric_correction = true,
    approximate_year::Integer = year(now(UTC)),
) where {N}
    # A single-antenna band delivers an N×1 chunk; `Tracking` wants a plain vector
    # for one antenna and the matrix (rows = samples) for an array.
    band_chunks = map(m -> N == 1 ? vec(m) : m, chunks)
    # `band_keys` are exactly the acquisition-buffer NamedTuple's keys (both derive from
    # `get_band_id(signal_band(first(signals)))`), so read them off the type instead of
    # recomputing them from `band_signals` every chunk.
    band_keys = keys(receiver_state.acquisition_buffers)
    all_signals = _flatten_signals(band_signals)

    runtime = receiver_state.runtime
    # All bands advance from equal-length chunks of the same time base, so they
    # share one runtime and signal duration.
    signal_duration = size(first(band_chunks), 1) / sampling_freq

    # (Re)acquire per band, but only when a scan is actually due — see `acquire_if_due`.
    track_state, receiver_sat_states, acquisition_buffers, last_time_acquisition_ran =
        acquire_if_due(
            receiver_state,
            band_keys,
            band_signals,
            band_chunks,
            interm_freqs,
            acq_plans,
            runtime;
            acquisition_interval,
            code_lock_cn0_threshold = receiver_state.code_lock_cn0_threshold,
            subsample_interpolation,
        )

    # Single multi-band tracking pass: one `BandSamples` per band, keyed by
    # band, fed to one `track!` call over the shared multi-band `TrackState`.
    #
    # `BandSamples` promotes its two frequencies to a common unit, so mixing units here
    # (e.g. a `MHz` sampling frequency with an `Hz` intermediate frequency) collapses both
    # to the SI base `s^-1`. Normalise both to `Hz` so the stored sampling frequency
    # matches the `Hz`-typed loop filters and loop states.
    band_samples = NamedTuple{band_keys}(
        map(
            (m, interm_freq) -> BandSamples(
                m,
                uconvert(Hz, sampling_freq);
                intermediate_frequency = uconvert(Hz, interm_freq),
            ),
            band_chunks,
            interm_freqs,
        ),
    )
    # Advance every band's satellites by one tracking pass over the shared
    # `TrackState`, mutating it in place (`track!`): the receiver discards the
    # previous `ReceiverState` each chunk, so this is safe and allocation-free.
    track_state = track!(band_samples, track_state; downconvert_and_correlator)

    # Under vector tracking the vector loop runs its navigation updates inside `track!`;
    # a changed update index means an update ran in this chunk.
    tracking_loop = get_tracking_loop(track_state)
    navigation_update_index = something(get_navigation_update_index(tracking_loop), 0)
    new_navigation_update =
        navigation_update_index != receiver_state.navigation_update_index

    receiver_sat_states = update_all_receiver_sat_states(
        receiver_sat_states,
        track_state,
        all_signals,
        signal_duration,
        receiver_state.navigation_update_index,
    )

    track_state = remove_lost_satellites(receiver_sat_states, track_state)

    pvt, pvt_status, last_time_pvt_ran = update_navigation(
        tracking_loop,
        new_navigation_update,
        track_state,
        receiver_sat_states,
        receiver_state.pvt,
        runtime,
        receiver_state.last_time_pvt_ran;
        sampling_freq,
        pvt_update_interval,
        time_in_lock_before_calculating_pvt,
        enable_ionospheric_correction,
        enable_tropospheric_correction,
        approximate_year,
    )

    ReceiverState(
        track_state,
        receiver_sat_states,
        acquisition_buffers,
        last_time_acquisition_ran,
        pvt,
        pvt_status,
        navigation_update_index,
        advance_runtime(runtime, size(first(band_chunks), 1), sampling_freq),
        last_time_pvt_ran,
        receiver_state.code_lock_cn0_threshold,
    )
end

# Advance the navigation solution, dispatched on the tracking loop. Returns the new
# `(pvt, pvt_status, last_time_pvt_ran)`; see `ReceiverState` for the first two.

# The receiver time after `num_samples` more samples. Counted in samples rather than summed
# chunk by chunk: a chunk's duration is rarely exact in binary, and summing it lets the
# runtime drift off the sample grid, by 16 µs over a day of 4 ms chunks at 2.048 MHz. The
# RINEX carrier phase takes the intermediate frequency's ramp out over the runtime, so the
# drift would shift every new arc's fractional phase by the intermediate frequency times it.
advance_runtime(runtime, num_samples, sampling_freq) = uconvert(
    s,
    (round(Int, ustrip(NoUnits, runtime * sampling_freq)) + num_samples) / sampling_freq,
)

# Index of the `pvt_update_interval` epoch that time `t` falls in. `runtime` is a whole
# number of samples, but `t * sampling_freq` can land a hair off it in floating point, so
# `t` is snapped to the sample grid before dividing.
pvt_epoch(t, pvt_update_interval, sampling_freq) = fld(
    round(Int, ustrip(NoUnits, t * sampling_freq)),
    ustrip(NoUnits, pvt_update_interval * sampling_freq),
)

# Scalar receiver: solve the PVT over the satellites the receiver decoded in the
# first chunk of each `pvt_update_interval` epoch — the same grid the vector
# loop runs its updates on — and carry the previous solution forward
# otherwise. Gating on the elapsed time since the last solve instead would let the
# float rounding above defer every few solves by a chunk. One `calc_pvt` covers every
# band's PVT-ready satellites: the groups mix constellations and frequency bands, which
# is exactly what it resolves (a clock column per GNSS time system and an
# inter-frequency-bias column per extra band). An epoch it cannot solve — too few
# PVT-ready satellites, or a degenerate geometry — keeps the previous solution, and the
# status says why.
function update_navigation(
    ::AbstractTrackingLoop,
    new_navigation_update,
    track_state,
    receiver_sat_states,
    pvt,
    runtime,
    last_time_pvt_ran;
    sampling_freq,
    pvt_update_interval = 100ms,
    time_in_lock_before_calculating_pvt = 2s,
    enable_ionospheric_correction = true,
    enable_tropospheric_correction = true,
    approximate_year::Integer = year(now(UTC)),
)
    isfinite(last_time_pvt_ran) &&
        pvt_epoch(runtime, pvt_update_interval, sampling_freq) <=
        pvt_epoch(
            last_time_pvt_ran,
            pvt_update_interval,
            sampling_freq,
        ) &&
        return pvt, nothing, last_time_pvt_ran
    result = calc_pvt(
        pvt_signal_observations(
            track_state,
            receiver_sat_states,
            time_in_lock_before_calculating_pvt,
        ),
        pvt;
        enable_ionospheric_correction,
        enable_tropospheric_correction,
        approximate_year,
    )
    new_pvt = result.status == PositionVelocityTime.solved ? result.solution : pvt
    new_pvt, result.status, runtime
end

# Vector-tracking receiver: the vector loop decoded the satellites and ran its own
# navigation update (the scalar PVT until its first fix seeds the navigation filter,
# a filter iteration after that) on its `pvt_update_interval` grid inside `track!`.
# Take a copy of the solution whenever a new update ran — the vector loop reuses the
# solution's containers in its next update, and the receiver emits this one. The
# navigation keywords were baked into the vector loop at construction.
#
# An update without a solution keeps the previous one, which its unchanged time tells: every
# solution, the filter's predictions through an outage included, has the time of its update.
function update_navigation(
    tracking_loop::VectorTrackingLoop,
    new_navigation_update,
    track_state,
    receiver_sat_states,
    pvt,
    runtime,
    last_time_pvt_ran;
    kwargs...,
)
    new_navigation_update || return pvt, nothing, last_time_pvt_ran
    new_pvt = copy(get_navigation_solution(tracking_loop))
    pvt_status = new_pvt.time == pvt.time ? nothing : PositionVelocityTime.solved
    new_pvt, pvt_status, runtime
end

function remove_lost_satellites(receiver_sat_states, track_state)
    for (group_key, group_sat_states) in pairs(receiver_sat_states)
        isempty(group_sat_states) && continue
        track_state = remove_lost_satellites(group_sat_states, track_state, Val(group_key))
    end
    track_state
end

# One signal group's satellites. The groups' types differ, so each goes through a call of
# its own, or every satellite's state would be copied to the heap.
function remove_lost_satellites(
    group_sat_states,
    track_state,
    group::Val{group_key},
) where {group_key}
    tracked_prns = keys(get_tracked_sats(track_state, group))
    for receiver_sat_state in group_sat_states
        # A satellite in the vector loop is never removed here — the
        # navigation filter keeps steering it through outages and decides
        # itself when to release it.
        if !is_in_lock(receiver_sat_state) &&
           !receiver_sat_state.vector_controlled &&
           receiver_sat_state.prn in tracked_prns
            track_state =
                remove_satellite(track_state; prn = receiver_sat_state.prn, group_key)
        end
    end
    track_state
end

# Whether a satellite is ready to enter the PVT solve: it is in lock, its loops have
# settled enough to range on (`is_ranging_ready`), and it has been in lock for
# `time_in_lock_before_calculating_pvt` — long enough to have decoded usable data.
# `calc_pvt` itself further filters to satellites whose navigation data is fully decoded
# and healthy.
#
# The `is_ranging_ready` gate is what keeps the lock detectors' tolerance through the
# acquisition → tracking handover from costing accuracy. `is_in_lock` is deliberately generous
# there — the whole point is to keep a converging satellite rather than drop and reacquire it —
# but while the loops are still walking the coarse acquisition estimate in, the code phase
# carries a converging bias, and a pseudorange built from it is wrong by tens of metres
# (measured on a 0.25-chip GPS L1 C/A handover: 47-59 m after 200 ms, 6-32 m after 600 ms).
# `time_in_lock_before_calculating_pvt` alone does not cover this: it counts from the handover
# rather than from clean evidence, so it can elapse while the loops are still settling — a weak
# satellite's carrier pull-in, say, that keeps the phase-lock indicator from coming up.
is_pvt_ready(receiver_sat_state, time_in_lock_before_calculating_pvt) =
    is_in_lock(receiver_sat_state) &&
    is_ranging_ready(receiver_sat_state) &&
    receiver_sat_state.time_in_lock > time_in_lock_before_calculating_pvt

# The decoders of one group's PVT-ready satellites, keyed by PRN as the tracking group is.
function pvt_ready_decoders(group_sat_states, time_in_lock_before_calculating_pvt)
    ready = filter(
        state -> is_pvt_ready(state, time_in_lock_before_calculating_pvt),
        group_sat_states,
    )
    map(state -> state.decoder, ready)
end

# One epoch's observations of the PVT-ready satellites, one `Dictionary` per tracking
# group and keyed like it. Each group ranges on its *ranging* signal (the pilot, for a
# combined signal), the group's first — PVT derives the code / carrier terms from it, and
# the group-delay ISC through GNSSDecoder's `get_group_delay`, which dispatches on e.g.
# `GPSL5Q`/`GPSL1C_P` — and reads the decoded time from the decoder of the *data*
# component; the combined `TrackedSat` carries the shared, pilot-driven code phase.
function pvt_signal_observations(
    track_state,
    receiver_sat_states,
    time_in_lock_before_calculating_pvt,
)
    get_signal_observations(
        track_state,
        map(
            group_sat_states ->
                pvt_ready_decoders(group_sat_states, time_in_lock_before_calculating_pvt),
            receiver_sat_states,
        ),
    )
end

function update_all_receiver_sat_states(
    receiver_sat_states,
    track_state,
    signals,
    signal_duration,
    last_navigation_update_index = 0,
)
    group_keys = keys(receiver_sat_states)
    tracking_loop = get_tracking_loop(track_state)
    # Map over `signals` (aligned with `group_keys`) so each group carries its own
    # ranging/data signal selectors: CN0 and carrier lock are read from the ranging
    # signal, the navigation bits decoded from the data signal.
    #
    # The inner in-place `map!` reuses each group's dictionary storage instead of
    # allocating a fresh one every chunk (the keys are unchanged; only the
    # `ReceiverSatState` values update). Safe because the emitted `sat_data` copies the
    # values it needs, so no consumer holds a reference into this dictionary.
    new_vals = map(signals) do signal
        group_key = signal_group_key(signal)
        # As a `Val`, or the closure below would look up every satellite under a `Symbol`
        # known only at run time, which copies its state to the heap.
        group = Val(group_key)
        group_states = receiver_sat_states[group_key]
        map!(group_states, group_states) do receiver_sat_state
            prn = receiver_sat_state.prn
            report = get_satellite_report(tracking_loop, ranging_signal(signal), prn)
            vector_controlled = is_vector_loop_member(report)
            # A satellite in the vector loop keeps decoding and updating its
            # detectors even while out of (code) lock — the navigation filter
            # carries it through the outage and decides itself when to let it go.
            state = if is_in_lock(receiver_sat_state) || vector_controlled
                sat_state = get_tracked_sat(track_state, group, prn)
                loop_state = get_loop_state(sat_state)
                ReceiverSatState(
                    prn,
                    updated_decoder(
                        tracking_loop,
                        receiver_sat_state.decoder,
                        track_state,
                        signal,
                        prn,
                    ),
                    update(
                        receiver_sat_state.code_lock_detector,
                        estimate_cn0(sat_state, RANGING_SIGNAL_INDEX),
                        # Every Tracking CN0 estimator normalises by this same integration
                        # time, so the detector's `CN0 · T` test recovers the record's raw
                        # post-integration SNR — independent of which estimator produced
                        # the CN0 and of how it normalised.
                        get_last_coherent_integration_time(
                            sat_state,
                            RANGING_SIGNAL_INDEX,
                        ),
                        signal_duration,
                    ),
                    update(
                        receiver_sat_state.carrier_lock_detector,
                        # The carrier loop's own verdict, over every record of the chunk.
                        is_phase_locked(loop_state),
                        signal_duration,
                    ),
                    receiver_sat_state.time_in_lock + signal_duration,
                    0.0s,
                    0,
                    vector_controlled,
                )
            else
                increase_time_out_of_lock(
                    @set(receiver_sat_state.vector_controlled = false),
                    signal_duration,
                )
            end
            # A satellite the navigation filter released for cause — no longer eligible, or
            # below the horizon — is forced out of lock, so that it is removed from tracking
            # and recovered through the normal reacquisition path. A fallback, where vector
            # tracking stops as a whole, hands every member back to its scalar loop instead.
            # The report keeps a satellite's latest release, so each one is acted on once:
            # in the chunk whose updates made it, however many ran.
            is_released_for_cause(report, last_navigation_update_index) ?
            force_out_of_lock(state) : state
        end
    end
    NamedTuple{group_keys}(new_vals)
end

# What the vector loop reports of a satellite, read through these so that a scalar
# tracking loop — which reports `nothing` — needs no method of its own.
is_vector_loop_member(::Nothing) = false
is_vector_loop_member(report) = report.vector_controlled

# Whether the vector loop released the satellite for cause in an update after
# `last_navigation_update_index`, the last one the receiver read.
is_released_for_cause(::Nothing, last_navigation_update_index) = false
is_released_for_cause(report, last_navigation_update_index) =
    report.release_update_index > last_navigation_update_index && (
        report.release_reason == VT_INELIGIBLE || report.release_reason == VT_BELOW_HORIZON
    )

# The satellite's decoder after this chunk. Under vector tracking the vector loop decodes
# every satellite it steps, so the receiver borrows its decoder (`get_decoder`) rather
# than decoding the same bits a second time — its buffers are the vector loop's, which only
# the health and data reads of this chunk see, and it is borrowed afresh every chunk; a
# satellite the vector loop has no slot for yet keeps its decoder. A scalar receiver
# decodes the data signal's soft bits itself.
updated_decoder(::VectorTrackingLoop, decoder, track_state, signal, prn) =
    something(get_decoder(track_state, ranging_signal(signal), prn), decoder)
function updated_decoder(::AbstractTrackingLoop, decoder, track_state, signal, prn)
    group = Val(signal_group_key(signal))
    data_idx = data_signal_index(signal)
    decode!(
        decoder,
        get_soft_bits(track_state, group, prn, data_idx),
        get_num_bits(track_state, group, prn, data_idx),
    )
end

# Trip both lock detectors, so the satellite is removed from tracking on this chunk and
# recovered through normal reacquisition.
function force_out_of_lock(state::ReceiverSatState)
    state = @set state.code_lock_detector = set_out_of_lock(state.code_lock_detector)
    @set state.carrier_lock_detector = set_out_of_lock(state.carrier_lock_detector)
end

# The decoder of a re-acquired PRN. A scalar receiver owns its decoder and keeps its
# decoded data, restarting only the sync. Under vector tracking the decoder it holds is
# borrowed from the vector loop (see `updated_decoder`), whose containers a freed slot may
# since have handed to another satellite, so resetting it in place would wipe that
# satellite's buffers. It takes a fresh one instead: the vector loop restarts its own
# decoder when the satellite registers, and the next chunk borrows that one.
reacquired_decoder(::VectorTrackingLoop, decoder, data, prn) = GNSSDecoderState(data, prn)
reacquired_decoder(::AbstractTrackingLoop, decoder, data, prn) =
    reset_decoder_state!(decoder)

# Returns `(track_state, receiver_sat_states, acquired_prns)`. `acquired_prns`
# lists the PRNs that passed the CFAR detector and were merged; the reacquisition
# path uses it to distinguish a real re-lock from a detection that was rejected.
function update_states_from_acquisition_results(
    acquisition_results,
    code_lock_cn0_threshold,
    track_state,
    receiver_sat_states,
    signal,
)
    group_key = signal_group_key(signal)

    # CFAR alone decides detection: a result is accepted when its peak-to-noise ratio
    # clears the CFAR threshold for the configured false-alarm probability.
    acq_res_valids =
        filter(res -> is_detected(res; pfa = ACQUISITION_PFA), acquisition_results)
    acquired_prns = map(res -> res.prn, acq_res_valids)
    isempty(acq_res_valids) && return track_state, receiver_sat_states, acquired_prns

    # Build the decoder from the *data* signal, never from `res.signal`: with
    # pilot acquisition `res.signal` is the dataless pilot, which has no decoder.
    data = data_signal(signal)
    new_receiver_sat_states = map(acq_res_valids) do res
        decoder =
            res.prn in keys(receiver_sat_states) ?
            reacquired_decoder(
                get_tracking_loop(track_state),
                receiver_sat_states[res.prn].decoder,
                data,
                res.prn,
            ) : GNSSDecoderState(data, res.prn)
        ReceiverSatState(signal, res.prn, decoder, code_lock_cn0_threshold)
    end

    # Hand each detection over to tracking. The satellite starts from a copy of its
    # group's template (see `ReceiverState`), seeded with the acquired code phase and
    # Doppler. Acquisition ran on the pilot or the data component (see
    # `acquisition_signal`); either shares the signal's primary-code epoch, so its code
    # phase seeds every replica. `add_satellite!` replaces a re-acquired PRN in place.
    for res in acq_res_valids
        track_state = add_satellite!(
            track_state;
            prn = res.prn,
            group_key,
            code_phase = res.code_phase,
            carrier_doppler = res.carrier_doppler,
        )
    end

    new_receiver_sat_states_dictionary = merge(
        receiver_sat_states,
        Dictionary(acquired_prns, new_receiver_sat_states),
    )
    track_state, new_receiver_sat_states_dictionary, acquired_prns
end

# Type-stable fold over the constellations: threads the shared TrackState and
# collects each signal's updated ReceiverSatState dict into a concrete tuple.
# `invariant_acq_args` bundles the invariant per-chunk arguments (splatted into
# `acquire_satellites`). Recursion over the concrete `signals`/`sat_state_dicts`/`acq_plans`
# tuples unrolls at compile time, so no `Any` boxing.
@inline _acquire_all_signals(
    track_state,
    ::Tuple{},
    ::Tuple{},
    ::Tuple{},
    invariant_acq_args,
) = (track_state, ())
@inline function _acquire_all_signals(
    track_state,
    signals::Tuple,
    sat_state_dicts::Tuple,
    acq_plans::Tuple,
    invariant_acq_args,
)
    track_state, sat_state_dict = acquire_satellites(
        track_state,
        first(sat_state_dicts),
        first(signals),
        first(acq_plans),
        invariant_acq_args...,
    )
    track_state, rest_dicts = _acquire_all_signals(
        track_state,
        Base.tail(signals),
        Base.tail(sat_state_dicts),
        Base.tail(acq_plans),
        invariant_acq_args,
    )
    (track_state, (sat_state_dict, rest_dicts...))
end

function acquire_satellites(
    track_state,
    receiver_sat_states,
    signal,
    acq_plan,
    acquisition_buffer,
    interm_freq,
    code_lock_cn0_threshold,
    num_samples,
    run_periodic_acquisition,
    subsample_interpolation,
)
    track_state, receiver_sat_states = try_to_reacquire_lost_satellites(
        track_state,
        receiver_sat_states,
        signal,
        acq_plan,
        acquisition_buffer,
        interm_freq,
        code_lock_cn0_threshold,
        num_samples,
        subsample_interpolation,
    )

    if run_periodic_acquisition
        missing_satellites = vcat(
            filter(
                prn -> !(prn in keys(receiver_sat_states)),
                searched_prns(acq_plan),
            ),
            collect(
                keys(
                    filter(
                        state -> !is_in_lock(state) && !state.vector_controlled,
                        receiver_sat_states,
                    ),
                ),
            ),
        )
        if !isempty(missing_satellites)
            track_state, receiver_sat_states, _ = acquire_and_update_states(
                track_state,
                receiver_sat_states,
                signal,
                acq_plan,
                acquisition_buffer,
                missing_satellites,
                interm_freq,
                code_lock_cn0_threshold,
                num_samples,
                subsample_interpolation,
            )
        end
    end
    track_state, receiver_sat_states
end

# A group's acquisition plans: none without PRNs, one, or one per bit period its PRNs
# broadcast at (see `plan_band_acquisition`), each searching the PRNs it was built for.
acquisition_plans(plan::Acquisition.AcquisitionPlan) = (plan,)
acquisition_plans(plans::Tuple) = plans
searched_prns(acq_plan) =
    reduce(vcat, map(plan -> collect(plan.prns), acquisition_plans(acq_plan)); init = Int[])

# One acquisition pass over `prns` on the buffered window, merged back into the
# receiver: acquire, advance the detected code phases to the current chunk, then
# update the tracking and satellite states. Shared by the periodic scan and fast
# reacquisition, which differ only in how they select `prns` and what they do
# with the returned `acquired_prns`. Each of the group's plans searches the PRNs among
# `prns` it was built for; a recursion over the plans' tuple keeps it type-stable.
function acquire_and_update_states(
    track_state,
    receiver_sat_states,
    signal,
    acq_plan,
    acquisition_buffer,
    prns,
    args...,
)
    acquire_on_plans(
        track_state,
        receiver_sat_states,
        Int[],
        acquisition_plans(acq_plan),
        signal,
        acquisition_buffer,
        prns,
        args,
    )
end

acquire_on_plans(track_state, receiver_sat_states, acquired_prns, ::Tuple{}, _, _, _, _) =
    track_state, receiver_sat_states, acquired_prns
function acquire_on_plans(
    track_state,
    receiver_sat_states,
    acquired_prns,
    plans::Tuple,
    signal,
    acquisition_buffer,
    prns,
    args,
)
    plan = first(plans)
    plan_prns = filter(in(plan.prns), prns)
    if !isempty(plan_prns)
        track_state, receiver_sat_states, plan_acquired_prns = acquire_with_plan(
            track_state,
            receiver_sat_states,
            signal,
            plan,
            acquisition_buffer,
            plan_prns,
            args...,
        )
        append!(acquired_prns, plan_acquired_prns)
    end
    acquire_on_plans(
        track_state,
        receiver_sat_states,
        acquired_prns,
        Base.tail(plans),
        signal,
        acquisition_buffer,
        prns,
        args,
    )
end

function acquire_with_plan(
    track_state,
    receiver_sat_states,
    signal,
    acq_plan,
    acquisition_buffer,
    prns,
    intermediate_frequency,
    code_lock_cn0_threshold,
    num_samples,
    subsample_interpolation,
)
    acq_res = acquire!(
        acq_plan,
        SampleBuffers.get_samples(acquisition_buffer),
        prns;
        intermediate_frequency,
        subsample_interpolation,
    )

    corrected_acq_res = correct_code_phases(acq_res, acquisition_buffer, num_samples)

    update_states_from_acquisition_results(
        corrected_acq_res,
        code_lock_cn0_threshold,
        track_state,
        receiver_sat_states,
        signal,
    )
end

# Advance the acquired code phase from the start of the acquisition buffer to the
# start of the current chunk, where `track` will pick these satellites up. The
# offset is purely the buffer geometry — the number of buffered samples ahead of
# the current chunk — computed as `current_length - num_samples` (the current
# chunk is the most recent `num_samples` samples in the buffer). Deriving it from
# a running processed-sample counter instead would drift: with the
# `needs_buffering` optimisation, chunks skipped from the buffer make the buffer's
# sample counter fall behind the processed count, over-estimating the gap.
function correct_code_phases(acq_res, acquisition_buffer, num_samples)
    offset = acquisition_buffer.current_length - num_samples
    # Collect into the concrete `eltype(acq_res)`, not the abstract UnionAll
    # `Acquisition.AcquisitionResults` (it is parametric, `{S,T,D}`): `advance_code_phase`
    # preserves the type via `@set`, so this keeps the vector concretely typed and avoids
    # boxing/type-instability.
    eltype(acq_res)[advance_code_phase(res, offset) for res in acq_res]
end

function advance_code_phase(acq_res::Acquisition.AcquisitionResults, num_samples)
    signal = acq_res.signal
    # The replica's code frequency: the nominal chip rate plus the carrier Doppler scaled
    # onto the code.
    code_freq =
        get_chip_rate(signal) +
        acq_res.carrier_doppler * get_chip_rate_to_center_frequency_ratio(signal)
    advanced_code_phase = mod(
        code_freq * num_samples / acq_res.sampling_frequency + acq_res.code_phase,
        get_code_length(signal),
    )
    # Copy every field and override only the advanced code phase.
    @set acq_res.code_phase = advanced_code_phase
end

# Fast per-satellite reacquisition with a *bounded* attempt rate (quadratic
# back-off). `time_out_of_lock` grows every chunk a sat is unlocked;
# `num_unsuccessful_reacquisition` (`n`) grows by one per failed fast attempt
# (see `try_to_reacquire_lost_satellites`). Fire the (n+1)-th attempt only once
# `time_out_of_lock` has reached the n-th back-off step, so attempts land at
# ~0.2, 0.8, 1.8, 3.2 s … out of lock — never every chunk. The bound matters: an
# unthrottled full-grid `acquire!` per chunk is prohibitively expensive at high
# sampling rates on churny urban signal. The optimistic lock detector bounds the
# rate further — a re-detected sat is `is_in_lock` for its detector's warm-up, so
# `time_out_of_lock` stays 0 and no new attempt fires while it is converging. That
# grace is 80 primary code periods of the ranging signal, which is 20 updates only
# on GPS L1 C/A at the default 4 ms chunk; on a 10 ms code it is 200 updates, as
# the warm-up is counted in the records the carrier detector's averages need.
# `reacquire_backoff` sets the base step; `max_reacquire_attempts` caps total
# attempts before falling back to the periodic full scan (`acquisition_interval`).
function should_reacquire(state; reacquire_backoff = 200ms, max_reacquire_attempts = 5)
    n = state.num_unsuccessful_reacquisition
    # Never reacquire a satellite in the vector loop — it is still tracked,
    # with its NCOs driven by the navigation filter.
    !state.vector_controlled &&
        !is_in_lock(state) &&
        n < max_reacquire_attempts &&
        state.time_out_of_lock >= (n + 1)^2 * reacquire_backoff
end

function try_to_reacquire_lost_satellites(
    track_state,
    receiver_sat_states,
    signal,
    acq_plan,
    acquisition_buffer,
    interm_freq,
    code_lock_cn0_threshold,
    num_samples,
    subsample_interpolation,
)
    SampleBuffers.isfull(acquisition_buffer) || return track_state, receiver_sat_states

    any(should_reacquire, receiver_sat_states) || return track_state, receiver_sat_states

    # Only now allocate the filtered Dictionary (preserves type stability)
    out_of_lock_receiver_sat_states = filter(should_reacquire, receiver_sat_states)
    prns = collect(keys(out_of_lock_receiver_sat_states))

    # The FM-DBZP algorithm searches the full Doppler grid in a single pass, so
    # reacquisition just re-runs the main plan on the lost PRNs.
    track_state, receiver_sat_states, acquired_prns = acquire_and_update_states(
        track_state,
        receiver_sat_states,
        signal,
        acq_plan,
        acquisition_buffer,
        prns,
        interm_freq,
        code_lock_cn0_threshold,
        num_samples,
        subsample_interpolation,
    )

    # Any attempted PRN that was not actually re-acquired counts as an
    # unsuccessful reacquisition, advancing its back-off.
    unsuccessful_prns = filter(prn -> !(prn in acquired_prns), prns)
    if !isempty(unsuccessful_prns)
        receiver_sat_states = map(receiver_sat_states) do state
            state.prn in unsuccessful_prns ?
            increment_num_unsuccessful_reacquisition(state) : state
        end
    end

    return track_state, receiver_sat_states
end
