"""
    GNSSReceiver

A software GNSS receiver: it acquires, tracks, decodes and computes a
position/velocity/time (PVT) solution from GNSS signal samples, whether streamed live
from a SoapySDR device or replayed from recorded files.

The high-level entry points are [`gnss_receiver_gui`](@ref) (live device + terminal
GUI), [`gnss_write_to_file`](@ref) (record raw samples) and [`receive`](@ref) (the
acquire → track → decode → PVT pipeline over a sample channel). Results can be shown
with [`get_gui_data_channel`](@ref) or persisted with [`save_data`](@ref).
"""
module GNSSReceiver

using StaticArrays,
    GNSSDecoder,
    Tracking,
    PositionVelocityTime,
    GNSSSignals,
    Acquisition,
    Unitful,
    JLD2,
    LinearAlgebra,
    SoapySDR,
    AstroTime,
    Accessors,
    Dictionaries,
    Dates

# The protocol a hardware correlator's loop process speaks (see
# `hardware_loop.jl`); the loop process itself is HardwareLoopCore's.
import HardwareLoopProtocol

# The tracking loops themselves — the scalar loop, and vector tracking's
# `VectorTrackingLoop`, whose navigation processor decodes every satellite, solves the
# PVT and closes the loops itself — live in TrackingLoops. Tracking re-exports the
# readers of their results (`get_navigation_status`, `get_satellite_report`,
# `get_carrier_loop_stage`, …) but not the loops, so those are imported by name rather
# than wholesale, so that TrackingLoops' wholesale exports cannot clash with the
# receiver's own names.
import TrackingLoops
using TrackingLoops:
    NumAnts,
    AbstractTrackingLoop,
    AbstractPostCorrFilter,
    ScalarTrackingLoop,
    DefaultPostCorrFilter,
    VectorTrackingLoop,
    NavFilterConfig,
    VectorTrackingStatus,
    VT_INELIGIBLE,
    VT_BELOW_HORIZON,
    is_dataless_with_secondary_code,
    get_scalar_loop,
    get_min_tracking_cn0,
    calc_carrier_doppler_pull_in_range

using Unitful: m, s, ms, Hz, dBHz, dB, °, uconvert, NoUnits

# Sample channel primitives, the readers for recorded files (re-exported below) and SoapySDR
# device streaming come from their own packages.
# The SDR streaming (`stream_data` / `SDRChannelConfig`) comes from SignalChannels' SoapySDR
# extension, which `using SoapySDR` above loads. RINEX 3.05 file formatting lives in its own
# receiver-agnostic package, and so does the mapping of GNSSDecoder's messages and
# GNSSSignals' signals onto its records, in its package extensions; `rinex/` is only the
# glue that turns receiver state into its record types.
using RINEXParser:
    RINEXParser,
    RinexDirectory,
    file_path,
    header_written,
    set_header!,
    RinexObsHeader,
    RinexObsWriter,
    ObsEpoch,
    ObsValue,
    SatObs,
    loss_of_lock_indicator,
    signal_strength_indicator,
    write_epoch!,
    RinexNavHeader,
    RinexNavWriter,
    GPSEphemeris,
    GalileoEphemeris,
    BeiDouEphemeris,
    LeapSeconds,
    PhaseShift,
    phase_correction,
    write_ephemeris!,
    rinex_ephemeris,
    has_rinex_ephemeris,
    add_header_records!,
    observation_code,
    observation_codes,
    nav_satellite_system,
    satellite_system,
    gnss_time_system,
    epoch_time
# The constants `rinex/` works in are unexported where they are defined, so they are bound
# here by name.
using PositionVelocityTime: SPEED_OF_LIGHT
using GNSSSignals: SECONDS_PER_WEEK

using SignalChannels:
    SignalChannels,
    SignalChannel,
    SDRChannelConfig,
    consume_channel,
    num_antenna_channels,
    read_files,
    read_multiband_files,
    read_uint8_iq_file,
    spawn_signal_channel_thread,
    stream_data,
    write_to_file

export ReceiverState,
    receive,
    NavFilterConfig,
    NumAnts,
    CombinedSignal,
    read_files,
    read_multiband_files,
    read_uint8_iq_file,
    save_data,
    collect_data,
    get_gui_data_channel,
    write_to_file,
    gnss_receiver_gui,
    gnss_write_to_file,
    RinexConfig,
    HardwareLoop

include("lock_detector.jl")
include("beamformer.jl")
include("sample_buffer.jl")

using GNSSReceiver.SampleBuffers

# Throughout the receiver, a satellite is keyed `(signal_id, prn)`; see `signal_group_key`.

# Default PRNs to search per signal. Kept conservative to bound the
# acquisition cost; override via the `prns` keyword of `receive`. The
# per-constellation supertypes let us default to each signal's allocated PRN range:
# GPS 1:32, Galileo 1:36, BeiDou 1:63 — searching only 1:32 would silently skip the
# higher Galileo PRNs, and, on BeiDou, every satellite above it.
#
# BeiDou's 1:63 is the allocated ranging-code space GNSSSignals bakes codes over, NOT a
# satellite count: BDS flies far fewer than 63, and the space is sparse in the middle.
# It is still the right default. A range that is too wide costs acquisition time, one
# that is too narrow silently drops a satellite, and the only way to narrow it honestly
# would be a hand-maintained snapshot of which PRNs are live — the very thing the GPS
# block lists below have to carry a caveat for. 1:32 in particular would not be a
# conservative choice here but a wrong one, since BDS assigns PRNs either side of it
# (its GEO satellites alone run 59-63, BDS-SIS-ICD-B1I-3.0 §5.1.1).
default_prns(::AbstractGNSSSignal) = 1:32
default_prns(::AbstractGalileoSignal) = 1:36
default_prns(::AbstractBeiDouSignal) = 1:63

# PRNs that broadcast a given signal today. The modernized GPS civil signals live only on
# newer satellite blocks — L1C on Block III, L5 on Block IIF and III, L2C on Block IIR-M,
# IIF and III — whereas L1 C/A (and every Galileo signal) is on the whole constellation.
# Narrowing a constellation-wide search to these PRNs avoids blind-searching satellites
# that cannot carry the signal (the GPS L5 search drops from 32 PRNs to ~20, L1C to ~10).
# `nothing` means "no restriction".
#
# The block membership is from the USCG NAVCEN constellation status (checked
# December 2026); PRN↔satellite assignments change as satellites are launched and
# retired, so this reflects the constellation at time of writing and narrows only
# constellation-wide PRNs (see `search_prns`).
const GPS_BLOCK_III_PRNS = [1, 4, 11, 13, 14, 18, 20, 21, 23, 28]
const GPS_BLOCK_IIF_PRNS = [3, 6, 8, 9, 10, 24, 25, 26, 27, 30, 32]
const GPS_BLOCK_IIRM_PRNS = [5, 7, 12, 15, 17, 29, 31]
const GPS_L1C_PRNS = GPS_BLOCK_III_PRNS
const GPS_L5_PRNS = sort(union(GPS_L1C_PRNS, GPS_BLOCK_IIF_PRNS))
const GPS_L2C_PRNS = sort(union(GPS_L5_PRNS, GPS_BLOCK_IIRM_PRNS))

current_prns(::AbstractGNSSSignal) = nothing
current_prns(::Union{GPSL1C_D,GPSL1C_P}) = GPS_L1C_PRNS
current_prns(::Union{GPSL5I,GPSL5Q}) = GPS_L5_PRNS
current_prns(::Union{GPSL2CM,GPSL2CL}) = GPS_L2C_PRNS

# BeiDou splits the same way, and one generation further: B1I and B3I are carried by every
# satellite BDS has flown, while B1C, B2a and B2b are BDS-3 signals broadcast by its MEO
# and IGSO satellites only ("shall not be transmitted by the Geostationary Earth Orbit
# (GEO) satellites", BDS-SIS-ICD-B1C-1.0 §1, matched by B2a's §1). Because BDS assigns
# PRNs by generation and orbit, that turns into a PRN range: BDS-3 MEO and IGSO
# satellites occupy PRN 19-50, the GEO satellites the ICD's 59-63 block, and every PRN
# below 19 is BDS-2. B2b's ranging codes independently stop in the same place — the ICD
# defines them for PRN 6-58 only, and an all-zero GNSSSignals code column correlates to
# nothing.
#
# Unlike the GPS snapshot above, this follows from the ICD rather than from which
# satellites happen to be up, so it never goes stale and applies to every list. B1I and
# B3I take the unrestricted default: this predicate answers "can a satellite at this PRN
# carry this signal at all", not "is one live there now" — availability is the tracking
# loops' business.
const BEIDOU_BDS3_MEO_IGSO_PRNS = 19:50

broadcasting_prns(::AbstractGNSSSignal) = nothing
broadcasting_prns(::Union{BeiDouB1C_D,BeiDouB1C_P,BeiDouB2aI,BeiDouB2aQ,BeiDouB2bI}) =
    BEIDOU_BDS3_MEO_IGSO_PRNS

# The keys a per-signal `prns` list may go by for `signal`, a plain signal or a
# `CombinedSignal`: its group key (`signal_group_key`, the ranging signal's id, which
# `sat_data` and `pvt.observations` are keyed by) and its data component's id.
signal_prn_keys(signal) =
    unique((signal_group_key(signal), get_signal_id(data_signal(signal))))

# The list given for `signal` itself, or `nothing` if there is none.
signal_specific_prns(prns, signal) = nothing
function signal_specific_prns(prns::Union{NamedTuple,AbstractDict}, signal)
    keys = filter(key -> haskey(prns, key), signal_prn_keys(signal))
    isempty(keys) && return nothing
    length(keys) == 1 || throw(
        ArgumentError(
            "prns lists $(join(keys, " and ")) for the same signal; give only one",
        ),
    )
    prns[only(keys)]
end

# The PRNs chosen for `signal`'s constellation. `prns` may be:
#   * `nothing`                       ⇒ the constellation default (`default_prns`);
#   * a `NamedTuple` / `Dict` keyed by GNSSSignals' `get_constellation_id` (`:GPS`, …),
#     falling back to the default for a constellation not listed;
#   * any other collection            ⇒ used for every signal.
constellation_prns(::Nothing, signal) = default_prns(signal)
constellation_prns(prns::Union{NamedTuple,AbstractDict}, signal) =
    get(prns, get_constellation_id(signal), default_prns(signal))
constellation_prns(prns, signal) = prns

# Both drop repeated PRNs: acquisition would search a repeated PRN once per repeat, and
# detecting a satellite twice in one pass would key two states by its PRN.
restrict_prns(prns, ::Nothing) = unique(prns)
restrict_prns(prns, allowed) = intersect(prns, allowed)

# PRNs to actually acquire for `signal`, a plain signal or a `CombinedSignal`: the list
# given for the signal itself, or failing that its constellation's PRNs narrowed to the
# satellites broadcasting the signal today (`current_prns`); either way restricted to the
# PRNs that can carry the signal at all (`broadcasting_prns`), each once and in request
# order. Empty is legal — the band simply has nothing to acquire for that signal.
function search_prns(prns, signal)
    data = data_signal(signal)
    specific = signal_specific_prns(prns, signal)
    requested = if isnothing(specific)
        restrict_prns(constellation_prns(prns, data), current_prns(data))
    else
        specific
    end
    restrict_prns(requested, broadcasting_prns(data))
end

# Warn about keys of a `NamedTuple` / `Dict` `prns` that name neither a constellation nor
# a signal being received, since such a list would be silently ignored (a typo, say, or a
# String key from a config file where a Symbol is needed).
warn_unused_prn_keys(prns, signals) = nothing
function warn_unused_prn_keys(prns::Union{NamedTuple,AbstractDict}, signals)
    known = union(
        map(signal -> get_constellation_id(data_signal(signal)), signals),
        mapreduce(signal_prn_keys, vcat, signals; init = Symbol[]),
    )
    unused = setdiff(collect(keys(prns)), known)
    isempty(unused) && return nothing
    hint =
        any(key -> key isa AbstractString, unused) ?
        " (keys must be Symbols, e.g. `:GPS`, not `\"GPS\"`)" : ""
    @warn(
        "prns keys that name no constellation or signal being received are ignored" * hint,
        unused,
        known,
    )
    nothing
end

# The C/N₀ a satellite must hold for its code lock detector to keep it in lock, referred to
# a one-code-period record (see `CodeLockDetector`).
const DEFAULT_CODE_LOCK_CN0_THRESHOLD = 30.0dBHz

# The fraction of the carrier loop's pull-in range the acquisition Doppler bin spans on
# either side (bin = 2·margin·pull_in, TrackingLoops' `calc_carrier_doppler_pull_in_range`),
# so the worst-case post-acquisition residual lands inside the loop's capture range; a
# smaller margin gives finer bins.
const PULL_IN_MARGIN = 0.5

# CFAR false-alarm probability of acquisition detection, the sole acquisition detector (no
# C/N₀ floor). Fixed rather than a keyword: a false detection costs little, as the code
# lock detector drops it within its allowance, and the receiver sets acquisition's
# sensitivity through the coherent integration length instead.
const ACQUISITION_PFA = 1e-4

struct ReceiverSatState{DS<:GNSSDecoderState}
    prn::Int
    decoder::DS
    code_lock_detector::CodeLockDetector
    carrier_lock_detector::CarrierLockDetector
    time_in_lock::typeof(1.0s)
    time_out_of_lock::typeof(1.0s)
    num_unsuccessful_reacquisition::Int
    # Whether the satellite's tracking loops are closed by the vector-tracking
    # navigation filter (TrackingLoops' `VectorTrackingLoop`). Cached from the
    # vector loop's satellite report every chunk so lock handling and reacquisition
    # — which run without the tracking loop at hand — can consult it.
    vector_controlled::Bool
end

# A fresh satellite of `signal`, a plain signal or a `CombinedSignal`: the decoder runs on
# the data component, the lock detectors on the ranging signal, one primary code period of
# which is their reference integration time.
function ReceiverSatState(
    signal,
    prn::Int,
    decoder::GNSSDecoderState = GNSSDecoderState(data_signal(signal), prn),
    code_lock_cn0_threshold::typeof(1.0dBHz) = DEFAULT_CODE_LOCK_CN0_THRESHOLD,
)
    reference_integration_time = get_code_period(ranging_signal(signal))
    ReceiverSatState(
        prn,
        decoder,
        CodeLockDetector(;
            cn0_threshold = code_lock_cn0_threshold,
            reference_integration_time,
        ),
        CarrierLockDetector(; reference_integration_time),
        0.0s,
        0.0s,
        0,
        false,
    )
end

function is_in_lock(state::ReceiverSatState)
    if state.vector_controlled
        # Code lock only: vector tracking feeds on the code (pseudorange)
        # measurements and does not strictly need carrier phase lock, so a
        # satellite returning from an outage re-enters the measurement set on
        # code lock alone rather than waiting on the carrier lock detector.
        # Recovery is quick regardless: the navigation filter keeps the code
        # and carrier NCOs steered from the PVT solution through the outage, so
        # the code stays aligned and the frequency-aided carrier phase drifts
        # at most about a cycle — both relock fast once the signal returns.
        is_in_lock(state.code_lock_detector)
    else
        is_in_lock(state.code_lock_detector) && is_in_lock(state.carrier_lock_detector)
    end
end

# Whether the satellite's loops have settled enough to range on. `is_in_lock` decides whether
# to keep *tracking* a satellite and is deliberately tolerant through the handover; this
# decides whether its measurements are trustworthy. See
# `is_ranging_ready(::AbstractLockDetector)`.
function is_ranging_ready(state::ReceiverSatState)
    if state.vector_controlled
        # Code detector only, mirroring `is_in_lock` above and for a sharper reason: a
        # coasted vector-loop member's carrier phase-lock indicator is starved through the
        # outage, so its carrier latch may never have fired. ANDing it unconditionally would
        # permanently exclude a member that joined the loop before that happened — while the
        # navigation filter was steering both its NCOs and keeping the code aligned, which is
        # exactly the state in which its pseudorange *is* usable.
        is_ranging_ready(state.code_lock_detector)
    else
        is_ranging_ready(state.code_lock_detector) &&
            is_ranging_ready(state.carrier_lock_detector)
    end
end

function increase_time_out_of_lock(state::ReceiverSatState, time::Unitful.Time)
    @reset state.time_in_lock = 0.0s
    @reset state.time_out_of_lock = state.time_out_of_lock + time
    return state
end

function increment_num_unsuccessful_reacquisition(state::ReceiverSatState)
    @reset state.num_unsuccessful_reacquisition = state.num_unsuccessful_reacquisition + 1
    return state
end

# One receiver state spanning every RF band. `Tracking` tracks all bands from a
# single `TrackState` (its groups carry their own band tag; `track` takes one
# `BandSamples` per band — see `process`), so `track_state`,
# `receiver_sat_states`, `pvt`, `runtime` and `last_time_pvt_ran` are shared
# across bands and stored once. Only acquisition is intrinsically per-band — each
# band buffers its own RF stream — so `acquisition_buffers` and
# `last_time_acquisition_ran` are NamedTuples keyed by `band_key` (`get_band_id`:
# `:L1`, `:L5`, …), one entry per band. `receiver_sat_states` is a NamedTuple keyed by each
# signal's group key (`get_signal_id`, the ranging signal's id, unique across
# bands), each value a per-constellation dictionary of `ReceiverSatState` by PRN.
#
# Under vector tracking the navigation state — decoders, PVT and the navigation
# filter — lives in the `TrackState`'s tracking loop (`VectorTrackingLoop`), which
# `track!` advances; `navigation_update_index` is the vector loop's
# `get_navigation_update_index` the receiver last read — the solution it last copied,
# and the satellite releases it has acted on. A scalar receiver leaves it at `0`.
#
# `pvt` is the latest solution there is, however old, as the next solve starts from it.
# `pvt_status` belongs to this chunk only: `solved` if it produced `pvt`, why not if its solve
# failed, and `nothing` if there was no solve or the vector loop, which does not report why
# its scalar solve failed, has no solution.
#
# `code_lock_cn0_threshold` is the C/N₀ a satellite must hold to be in lock, fixed at
# construction: `process` builds every satellite's code lock detector with it.
struct ReceiverState{
    TS<:TrackState,
    RS<:NamedTuple,
    AB<:NamedTuple,
    LT<:NamedTuple,
    P<:PVTSolution,
}
    track_state::TS
    receiver_sat_states::RS
    acquisition_buffers::AB
    last_time_acquisition_ran::LT
    pvt::P
    pvt_status::Union{Nothing,PVTStatus}
    navigation_update_index::Int
    runtime::typeof(1.0s)
    last_time_pvt_ran::typeof(1.0s)
    code_lock_cn0_threshold::typeof(1.0dBHz)
end

# Flatten a tuple of per-band signal tuples into one flat tuple of signals.
# Recursion (rather than `reduce`/splat) keeps every step concretely typed.
_flatten_signals(::Tuple{}) = ()
_flatten_signals(band_signals::Tuple) =
    (first(band_signals)..., _flatten_signals(Base.tail(band_signals))...)

# The post-correlation filter every satellite starts from: the eigen-beamformer for an
# antenna array, none for a single antenna. `TrackState` takes it as the template each
# satellite gets a copy of, and measures each signal's noise floor on the same `num_ants`
# antennas, which the beamformer's weights reduce to the satellite's own (`N₀ = wᴴR̂w`).
create_post_corr_filter(::NumAnts{N}) where {N} = EigenBeamformer(N)
create_post_corr_filter(::NumAnts{1}) = DefaultPostCorrFilter()

# ─────────────────────────────────────────────────────────────────────────────
# Pilot + data combined tracking
#
# Many GNSS signals split into a data component carrying the navigation message
# (e.g. Galileo E1B, GPS L5I) and a dataless pilot (e.g. Galileo E1C, GPS L5Q).
# `Tracking` tracks both in one group off a single shared carrier/code loop: the
# receiver ranges on the *pilot* (dataless, so its prompt has no navigation-bit
# transitions to squash the discriminator) and decodes the message from the *data*.
#
# `CombinedSignal(pilot, data)` declares such a pair. Everywhere the receiver takes
# a *signal* it is either a plain `AbstractGNSSSignal` (data-only) or a
# `CombinedSignal`; the helpers below map a signal to the component each stage needs
# (`ranging_signal`, `data_signal`, `tracking_signals`), keeping the rest of the receiver
# agnostic of the pairing.
"""
    CombinedSignal(pilot, data)

A pilot + data signal pair tracked jointly in one group off a shared carrier/code loop: the
receiver ranges on the dataless `pilot` (its prompt has no navigation-bit transitions to
squash the discriminator) and decodes the navigation message from the `data` component —
e.g. `CombinedSignal(GalileoE1C(), GalileoE1B())` or `CombinedSignal(GPSL5Q(), GPSL5I())`.

Pass it anywhere [`receive`](@ref) / [`ReceiverState`](@ref) take a signal; a plain
`AbstractGNSSSignal` (e.g. `GPSL1CA()`) is the data-only alternative.
"""
struct CombinedSignal{P<:AbstractGNSSSignal,D<:AbstractGNSSSignal}
    pilot::P
    data::D
end

# The signal whose navigation message is decoded, and that identifies the
# satellite everywhere downstream (tracking-group key, PVT `signal`,
# constellation, `sat_data` key).
data_signal(signal::AbstractGNSSSignal) = signal
data_signal(signal::CombinedSignal) = signal.data

# The signal the code/carrier loops range on — the `Tracking` loop driver
# (first entry of `tracking_signals`), and the one the CN0 and lock detectors
# read.
ranging_signal(signal::AbstractGNSSSignal) = signal
ranging_signal(signal::CombinedSignal) = signal.pilot

# The signal acquisition runs on. For a CombinedSignal the (dataless) pilot is the
# better target — more power, and its known secondary code can be stripped
# (`use_secondary_code=true`) to integrate past the data component's navigation-bit
# cap; tracking ranges on the pilot regardless and its code phase seeds the group.
#
# But Acquisition's rotation search takes a secondary code only in whole periods, and only
# up to its rotation cap (see `get_num_coherently_integrated_code_periods`). So prefer the
# pilot ONLY when it has a coherent window meeting the resolution and that window is no
# longer in time than the data component's (no over-integration). Over-integration comes
# from rounding up to whole secondary-code periods (L5Q needs 20 ms vs L5I's 10 ms at
# 100 Hz) or a long primary code (L2CL's 1.5 s code overshoots even at one code period);
# comparing windows in absolute time catches both.
#
# Net: L1C-P / B1C-P take the pilot; L5Q pilot at ≤50 Hz else L5I data; E1C pilot at
# ≤10 Hz else E1B data; L2CL falls to L2CM data above ~0.67 Hz; E5aQ / E5bQ / E6-C /
# B2a-Q (L=100>32) always fall back to data. A plain (non-combined) signal — B1I, B3I
# and B2b-I among them, none of which has a pilot component — is its own acquisition
# signal.
acquisition_signal(signal::AbstractGNSSSignal, acq_doppler_resolution) = signal
function acquisition_signal(signal::CombinedSignal, acq_doppler_resolution)
    pilot, data = signal.pilot, signal.data
    pilot_window = coherent_window(pilot, acq_doppler_resolution)
    isnothing(pilot_window) && return data
    pilot_window <= coherent_window(data, acq_doppler_resolution) ? pilot : data
end

# The coherent window [s] Acquisition plans `signal` on for `acq_doppler_resolution`, the
# same `plan_acquire_groups` builds in `plan_band_acquisition`; `nothing` if none meets it.
function coherent_window(signal::AbstractGNSSSignal, acq_doppler_resolution)
    num_code_periods = get_num_coherently_integrated_code_periods(
        signal,
        Int[];
        max_doppler_bin_spacing = acq_doppler_resolution,
    )
    isnothing(num_code_periods) ? nothing : num_code_periods * get_code_period(signal)
end

# The signal tuple handed to a `Tracking` group: the ranging (driver) signal
# first, the data signal last. For a plain signal the two coincide, so the
# group tracks that single signal.
tracking_signals(signal::AbstractGNSSSignal) = (signal,)
tracking_signals(signal::CombinedSignal) = (signal.pilot, signal.data)

# Per-signal selectors into `tracking_signals(signal)` for the `Tracking`
# accessors: ranging is always the first signal, data always the last. Both are
# `1` for a plain signal.
const RANGING_SIGNAL_INDEX = 1
data_signal_index(signal) = length(tracking_signals(signal))

# Tracking-group key / `sat_data` key for a signal: the id of the signal the loops range on
# — the pilot for a `CombinedSignal`, and the signal itself (its data component) for a plain
# signal. This is exactly what PVT keys `pvt.observations` by (we hand `calc_pvt` the
# ranging signal), so tracking groups, `receiver_sat_states`, acq plans, `sat_data` and
# `pvt.observations` all share one `(signal, prn)` namespace. Decoding still runs on the
# group's data component regardless of the key.
signal_group_key(signal) = get_signal_id(ranging_signal(signal))

# RF band of a signal, taken from its ranging signal (a pilot/data pair shares one
# band). Used by `assert_single_band`.
signal_band(signal) = get_band(ranging_signal(signal))

# Normalise a single signal or a collection of signals to a tuple of signals.
as_signals(signals::Tuple) = signals
as_signals(signal::AbstractGNSSSignal) = (signal,)
as_signals(signal::CombinedSignal) = (signal,)

# A single sample stream (SDR front-end or file) can only carry one RF band, so
# every requested signal must share one. `get_band` exposes the shared carrier
# at the type level — GPS L1 C/A and Galileo E1B both report `L1()`, so multi-GNSS
# L1 works — letting us reject a genuinely un-tunable mix (e.g. L1 + L5) instead
# of silently dropping the rest of the signals.
function assert_single_band(signals)
    bands = map(signal_band, signals)
    allequal(bands) || throw(
        ArgumentError(
            "All signals must share one RF band; got bands " *
            join(map(get_band_name, bands), ", "),
        ),
    )
    nothing
end

# A pilot component carries no navigation data, so a signal is only trackable if its
# data component is decodable — i.e. `GNSSDecoderState` has a method for it. The
# decoder method table is the authoritative definition of "data-carrying", so no
# separate pilot trait is needed.
is_decodable(signal) = hasmethod(GNSSDecoderState, Tuple{typeof(data_signal(signal)),Int})

# The decoder-state type of a signal's data component, used to type the (still empty)
# per-satellite dictionaries. Asked of inference rather than read off a throwaway instance:
# building one allocates the whole decoder — for Galileo an AFF3CT Viterbi decoder, which
# cannot be constructed at all where `libaff3ct_jl` is missing (Windows) — long before any
# satellite is acquired. The constructors are trivial and type-stable, so this resolves to
# the same concrete type; were inference ever to give up, `ReceiverSatState`'s
# `DS<:GNSSDecoderState` bound would reject the result loudly rather than silently.
decoder_state_type(signal) =
    Base.promote_op(GNSSDecoderState, typeof(data_signal(signal)), Int)

# Reject a signal whose data component cannot be decoded — e.g. a bare pilot such as
# `GPSL5Q()` passed as a signal, or a `CombinedSignal` with a non-data `.data` slot.
# Tracking a pilot alone yields no navigation message, ephemeris or PVT, and would
# otherwise fail deep in decoder construction with a cryptic `MethodError`.
function assert_decodable(signals)
    for signal in signals
        is_decodable(signal) || throw(
            ArgumentError(
                "Signal with data component $(get_signal_name(data_signal(signal))) is " *
                "not decodable; tracking a pilot-only signal is not supported — pair it " *
                "with its data component via `CombinedSignal(pilot, data)`.",
            ),
        )
    end
    nothing
end

# RF centre frequency to tune the front-end to for a single-band group of signals:
# the shared band's carrier, taken from the ranging signal. Used to set the SDR RX
# frequency (see `rx_center_frequency` caller in the SoapySDR setup).
function rx_center_frequency(signals)
    assert_single_band(signals)
    get_center_frequency(ranging_signal(first(signals)))
end

# The scalar loop every satellite runs fresh from acquisition: TrackingLoops' default,
# the FLL-assisted PLL/DLL, under vector tracking too, where `VectorTrackingLoop` wraps it
# until the navigation filter takes the satellite over. Acquisition sizes its Doppler
# bins from this loop's pull-in range.
const SCALAR_TRACKING_LOOP = ScalarTrackingLoop()

# How a signal is given to the vector loop: a plain signal is ranged on and decoded
# alike; a `CombinedSignal` as `pilot => data`, so the satellite ranges on the pilot that
# drives its loops and the vector loop decodes the data component.
vector_tracking_signal(signal::AbstractGNSSSignal) = signal
vector_tracking_signal(signal::CombinedSignal) = signal.pilot => signal.data

# The tracking loop for the `vector_tracking` mode, which is either a switch or the
# navigation filter's configuration: `false` gives the FLL-assisted PLL/DLL for scalar
# tracking, `true` vector tracking with the `NavFilterConfig` defaults, and a
# `NavFilterConfig` both enables it and describes the platform and oscillator. Vector
# tracking runs TrackingLoops' `VectorTrackingLoop` over every signal (see
# `vector_tracking_signal`), which wraps that same scalar loop and owns the whole
# navigation pipeline — decoding, the scalar PVT that seeds the filter and the filter
# itself, run once every `pvt_update_interval`. Not user-selectable — the mode alone
# determines it.
tracking_loop_for(vector_tracking::Bool, signals; kwargs...) =
    vector_tracking ? tracking_loop_for(NavFilterConfig(), signals; kwargs...) :
    SCALAR_TRACKING_LOOP

# The vector loop keeps its own C/N₀ mask (TrackingLoops' `min_tracking_cn0`), below which a
# member's measurements stay out of the navigation update and it coasts on the filter's
# prediction. It is not the receiver's code-lock threshold: that one decides whether to keep
# tracking a satellite at all, and tests the post-integration SNR rather than the C/N₀.
function tracking_loop_for(
    nav_filter_config::NavFilterConfig,
    signals;
    pvt_update_interval = 100ms,
    enable_ionospheric_correction = true,
    enable_tropospheric_correction = true,
    approximate_year::Integer = year(now(UTC)),
)
    VectorTrackingLoop(
        map(vector_tracking_signal, signals)...;
        scalar_loop = SCALAR_TRACKING_LOOP,
        nav_filter_config,
        navigation_update_interval = pvt_update_interval,
        approximate_year,
        enable_ionospheric_correction,
        enable_tropospheric_correction,
    )
end

# Primary constructor: build one multi-band receiver state from the per-band
# signal tuples and pre-built per-band acquisition buffers (keyed by `band_key`).
# All signals across all bands become tracking groups in a single `TrackState`,
# keyed by their (unique) group key. The navigation keywords configure the vector
# loop, which runs the navigation updates itself; a scalar receiver takes them
# per chunk in `process` instead.
function ReceiverState(
    band_signals::Tuple,
    acquisition_buffers::NamedTuple;
    num_ants::NumAnts = NumAnts(1),
    vector_tracking::Union{Bool,NavFilterConfig} = false,
    pvt_update_interval = 100ms,
    enable_ionospheric_correction = true,
    enable_tropospheric_correction = true,
    approximate_year::Integer = year(now(UTC)),
    code_lock_cn0_threshold::typeof(1.0dBHz) = DEFAULT_CODE_LOCK_CN0_THRESHOLD,
)
    signals = _flatten_signals(band_signals)
    assert_decodable(signals)
    tracking_loop = tracking_loop_for(
        vector_tracking,
        signals;
        pvt_update_interval,
        enable_ionospheric_correction,
        enable_tropospheric_correction,
        approximate_year,
    )
    group_keys = map(signal_group_key, signals)
    # One tracking group per signal: a plain signal alone, a `CombinedSignal` as its
    # pilot (ranging driver) + data component (see `tracking_signals`). Each group
    # carries its own band, so a single `TrackState` spans every band. Every satellite
    # `process` hands over from acquisition starts from a copy of the group's template,
    # with each signal's default correlator and C/N₀ estimator and the receiver's
    # post-correlation filter; `TrackState` measures the noise floor of every signal the
    # C/N₀ estimators read, once per signal id and on the groups' `num_ants` antennas.
    track_state = TrackState(;
        signals = NamedTuple{group_keys}(map(tracking_signals, signals)),
        tracking_loop,
        num_ants,
        post_corr_filter = create_post_corr_filter(num_ants),
    )
    receiver_sat_states = NamedTuple{group_keys}(map(signals) do signal
        DS = decoder_state_type(signal)
        Dictionary{Int,ReceiverSatState{DS}}()
    end)
    # One acquisition timer per band, keyed like the buffers.
    band_keys = keys(acquisition_buffers)
    last_time_acquisition_ran = NamedTuple{band_keys}(map(_ -> -Inf * 1.0s, band_keys))
    ReceiverState(
        track_state,
        receiver_sat_states,
        acquisition_buffers,
        last_time_acquisition_ran,
        PVTSolution(),
        nothing,
        0,
        0.0s,
        -Inf * 1.0s,
        code_lock_cn0_threshold,
    )
end

"""
    ReceiverState(T, signals; num_samples_for_acquisition, num_ants = NumAnts(1), kwargs...)

Build the initial receiver state for tracking `signals`, where `T` is the element type of
the incoming signal samples (e.g. `ComplexF64` or `Complex{Int16}`).

`signals` is a single GNSS signal, a [`CombinedSignal`](@ref) pilot+data pair, or a tuple of
these sharing one RF band; each becomes a tracking group in a single `TrackState`, keyed by
its ranging signal's id. `num_samples_for_acquisition` sizes the acquisition sample buffer,
and `num_ants` selects single- versus multi-antenna processing. `vector_tracking = true`
closes the tracking loops through a navigation filter instead of per-satellite loop filters
(the tracking loop follows from this: TrackingLoops' FLL-assisted `ScalarTrackingLoop` for
scalar, its `VectorTrackingLoop` for vector tracking); pass a
[`NavFilterConfig`](https://JuliaGNSS.github.io/TrackingLoops.jl/stable/vector_tracking/)
instead of `true` to describe the platform's dynamics and the receiver's oscillator to that
filter. The vector loop decodes the satellites and solves the PVT itself, so it takes the
remaining keywords — `pvt_update_interval` (its navigation update interval),
`enable_ionospheric_correction`, `enable_tropospheric_correction` and `approximate_year` —
here, at construction. `code_lock_cn0_threshold` (30 dB-Hz by default) sets the C/N₀ a
satellite must hold for its code lock detector to keep it in lock; the state carries it, so
`process` judges every satellite by it. A [`CombinedSignal`](@ref) ranges on its pilot and
decodes its data component under vector tracking too. One `ReceiverState` spans every band;
pass the per-band signal tuples and pre-built acquisition buffers to the primary
constructor for the multi-band case.
"""
function ReceiverState(
    ::Type{T}, # Must be the same type as the incoming signal
    signals;
    num_samples_for_acquisition,
    kwargs...,
) where {T}
    signals = as_signals(signals)
    band_key = get_band_id(signal_band(first(signals)))
    buffers = NamedTuple{(band_key,)}((SampleBuffer(T, num_samples_for_acquisition),))
    ReceiverState((signals,), buffers; kwargs...)
end

# RINEX output. In dependency order: each file uses the types of the ones above it.
include("rinex/time.jl")
include("rinex/config.jl")
include("rinex/signals.jl")
include("rinex/carrier_phase.jl")
include("rinex/logger.jl")
include("rinex/epochs.jl")
include("rinex/phase_arcs.jl")
include("rinex/navigation.jl")
include("rinex/writer.jl")
include("receive.jl")
include("process.jl")
include("gui.jl")
# The terminal dashboard is a Tachikoma app in its own module, so the UI framework's
# exports stay out of `GNSSReceiver`'s namespace; only `gui` crosses back over.
include("dashboard.jl")
using .Dashboard: gui
include("save_data.jl")
include("hardware_loop.jl")
include("hardware_sat.jl")
include("receive_hardware.jl")

"""
    gnss_receiver_gui(; signal = GPSL1CA(), sampling_frequency = 2e6Hz, kwargs...)

Acquire, track and compute a PVT solution from a live SoapySDR device and display the
result in a live terminal GUI. When the stream ends the final frame stays on screen; the
call blocks until you quit the dashboard with `q`.

`signal` is a single signal or a tuple of signals sharing one RF band (see [`receive`](@ref)
/ [`CombinedSignal`](@ref)). The device selected by `dev_args` is configured for
`sampling_frequency`, tuned to the shared band's centre frequency and streamed for
`run_time` — all handled by SignalChannels' `stream_data`, which buffers a few seconds of
signal for acquisition headroom and rechunks to the `chunk_time` processing length. Set
`gain` to a fixed value or leave it `nothing` for automatic gain control; `antenna`,
`intermediate_frequency` and `num_ants` override the RF front end and antenna-channel count
(one identical channel config is used per antenna). Samples are streamed as `stream_type`
(default `ComplexF32`); pass `stream_type = Complex{Int16}` to use Tracking's fast integer
backend on an Int16-native device, in which case `max_sample_amplitude` (the front-end
full-scale) is required. It is ignored for float stream types.

Set `write_rinex = true` (or a [`RinexConfig`](@ref)) to record RINEX 3.05 observation and
navigation files alongside the live display; see [`receive`](@ref).
"""
function gnss_receiver_gui(;
    signal = GPSL1CA(),
    sampling_frequency = 2e6Hz,
    # Duration of each processing chunk fed to `receive` (tracking granularity /
    # latency). The acquisition coherent-integration length is chosen internally by
    # `receive`, not by this value.
    chunk_time = 4ms,
    run_time = 40s,
    num_ants::NumAnts{N} = NumAnts(1),
    dev_args = first(Devices()),
    intermediate_frequency = 0.0Hz,
    gain::Union{Nothing,<:Unitful.Gain} = nothing,
    antenna = nothing,
    stream_type = ComplexF32,
    # Front-end full-scale, required only when `stream_type` is `Complex{Int16}` (the
    # integer downconvert-and-correlator); ignored for float stream types (see `receive`).
    max_sample_amplitude = nothing,
    # RINEX 3.05 recording: `false`, `true`, or a `RinexConfig` (see `receive`).
    write_rinex::Union{Bool,RinexConfig} = false,
) where {N}
    signals = as_signals(signal)
    # Before the device is opened, as it throws if `max_sample_amplitude` is missing.
    downconvert_and_correlator =
        default_downconvert_and_correlator(stream_type, max_sample_amplitude)
    num_samples_per_chunk = Int(upreferred(sampling_frequency * chunk_time))
    eval_num_samples = Int(upreferred(sampling_frequency * run_time))

    # One identical RX config per antenna channel. SignalChannels' `stream_data` opens
    # and configures the device (sample rate, bandwidth, centre frequency, gain / AGC,
    # antenna), buffers `buffer_time` of signal for acquisition headroom, and rechunks
    # the stream to the processing chunk length.
    channel_config = SDRChannelConfig(;
        sample_rate = sampling_frequency,
        frequency = rx_center_frequency(signals),
        bandwidth = sampling_frequency,
        gain,
        antenna,
    )
    configs = ntuple(_ -> channel_config, N)

    data_stream, warning_channel = stream_data(
        stream_type,
        dev_args,
        configs,
        eval_num_samples;
        chunk_size = num_samples_per_chunk,
        buffer_time = 5s,
    )
    # Surface SDR overflow/timeout warnings without blocking the pipeline.
    warning_task = Threads.@spawn for w in warning_channel
        @warn "SDR stream warning" type = w.type time = w.time_str
    end
    Base.errormonitor(warning_task)

    # Performing GNSS acquisition and tracking. `receive`'s single-channel convenience
    # method wraps the stream and signals into the one-band tuple form.
    data_channel = receive(
        data_stream,
        signals,
        sampling_frequency;
        intermediate_frequency,
        downconvert_and_correlator,
        write_rinex,
    )

    gui_channel = get_gui_data_channel(data_channel)

    # Display the GUI and block
    GNSSReceiver.gui(gui_channel)
end

"""
    gnss_write_to_file(; signal = GPSL1CA(), sampling_frequency = 2e6Hz, run_time = 4s,
                       dev_args = first(Devices()), output_file = "gnss_test_data",
                       gain = 50dB)

Stream `run_time` of raw `Complex{Int16}` samples from a SoapySDR device (tuned to the
shared band's centre frequency, at `gain` or AGC when `gain === nothing`) to disk, for
later offline replay with [`read_files`](@ref) and [`receive`](@ref). SignalChannels'
`write_to_file` names each antenna channel's file `"\$(output_file)\$(type)\$(channel).dat"`
— e.g. `"gnss_test_dataComplex{Int16}1.dat"` with the defaults — so pass that full name
(not `output_file` itself) to `read_files` when replaying. Blocks until the recording
finishes.
"""
function gnss_write_to_file(;
    signal = GPSL1CA(),
    sampling_frequency = 2e6Hz,
    run_time = 4s,
    dev_args = first(Devices()),
    output_file = "gnss_test_data",
    gain::Union{Nothing,<:Unitful.Gain} = 50dB,
)
    eval_num_samples = Int(upreferred(sampling_frequency * run_time))

    channel_config = SDRChannelConfig(;
        sample_rate = sampling_frequency,
        frequency = rx_center_frequency(as_signals(signal)),
        bandwidth = sampling_frequency,
        gain,
    )
    # Record raw Complex{Int16} samples, matching `read_files`' default element type.
    data_stream, warning_channel =
        stream_data(Complex{Int16}, dev_args, channel_config, eval_num_samples)

    wait(write_to_file(data_stream, output_file))

    # Recording is done and the stream is closed; drain any SDR warnings.
    for w in warning_channel
        @warn "SDR stream warning" type = w.type time = w.time_str
    end
end

include("precompile.jl")

end
