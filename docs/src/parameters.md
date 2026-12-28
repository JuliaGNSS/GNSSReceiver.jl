# Acquisition & Tracking Parameters

Almost everything about how the receiver behaves is controlled through keyword arguments
to [`receive`](@ref) (and, for the live path, [`gnss_receiver_gui`](@ref)). This page
groups those keywords by pipeline stage and shows how to set them. The full, authoritative
list lives in the [`receive` docstring](@ref receive) at the bottom of the page.

## Systems: multi-constellation and multi-band

`receive`'s second argument selects which signals to receive:

- A **single signal** — a GNSS signal such as `GPSL1CA()`, or a
  [`CombinedSignal`](@ref) pilot+data pair:

  ```julia
  receive(measurement_channel, GPSL1CA(), sampling_freq)
  ```

- A **tuple of signals** sharing one RF band, fused into a single multi-GNSS PVT
  solution. GPS L1 C/A and Galileo E1 both live on L1, so they can share one stream:

  ```julia
  receive(measurement_channel, (GPSL1CA(), GalileoE1B()), sampling_freq)
  ```

  (All signals in the tuple must share one RF band; mixing bands — e.g. L1 and L5 —
  throws.)

  !!! note "Galileo E1B's full CBOC signal needs a high sampling frequency"
      `GalileoE1B()` builds the BOC(1,1) replica, which ignores the BOC(6,1) component
      of the CBOC(6,1,1/11) signal and correlates fine at typical low SDR rates — like
      the 2.048 MHz used in the examples on these pages — at a small C/N₀ penalty. The
      full signal, `GalileoE1B(CBOC)` (likewise `GalileoE1C(CBOC)`), requires a
      sampling frequency above ~12.3 MHz (Nyquist for the 6.138 MHz subcarrier).

- For **several RF bands**, use the multi-band method: a tuple of measurement channels
  (one per band), a tuple of per-band signal groups and a tuple of
  `intermediate_frequencies`, all aligned band-by-band. Every band is fused into one
  solution with per-constellation clock biases and per-band inter-frequency biases:

  ```julia
  receive(
      (l1_channel, l5_channel),
      ((GPSL1CA(),), (CombinedSignal(GPSL5Q(), GPSL5I()),)),
      sampling_freq;
      intermediate_frequencies = (0.0u"Hz", 0.0u"Hz"),
  )
  ```

  For recordings, [`read_multiband_files`](@ref) returns such a tuple of channels, see
  [Reading several bands](@ref "4. Reading several bands").

A [`CombinedSignal`](@ref)`(pilot, data)` tracks the dataless pilot (which the loops range
on) and the data component (whose navigation message is decoded) together in one group.

## Acquisition

Acquisition is the search that finds which satellites are visible and gives a first
estimate of their code phase and Doppler. It re-runs at most every `acquisition_interval` of
signal time. Its **coherent integration length and Doppler resolution are not user
knobs** — they are derived internally, per signal, from the tracking loop's carrier-Doppler
*pull-in range*, so that the worst-case post-acquisition residual always lands inside the
loop's capture range. A detection is accepted purely on a CFAR test (constant false-alarm
rate) at a fixed internal false-alarm probability — there is no acquisition CN0 threshold.

| Keyword | Default | Meaning |
|---|---|---|
| `acquisition_interval` | `10u"s"` | How often (in signal time) acquisition re-runs to look for new satellites. |
| `prns` | `nothing` | Which PRNs to search for. `nothing` ⇒ each constellation's default range; a `NamedTuple`/`Dict` keyed by constellation and/or by signal; or a plain collection applied to every signal. |

### Restricting the PRN search

`prns` narrows (or widens) the satellites acquisition searches for. For a multi-GNSS run
you can give a per-constellation list keyed by constellation name:

```julia
data_channel = receive(
    measurement_channel, (GPSL1CA(), GalileoE1B()), sampling_freq;
    prns = (GPS = [1, 8, 30], Galileo = [3, 9, 24]),
)
```

A plain collection is applied to every signal, and `nothing` uses each constellation's
default range — GPS 1:32, Galileo 1:36, BeiDou 1:63. For GPS L1C, L5 and L2C, a
constellation's PRNs (default or listed) are further narrowed to the satellites that
broadcast the signal — the Block III (L1C), IIF/III (L5) and IIR-M/IIF/III (L2C) satellites
as of December 2026 — so the list above searches L1 C/A on PRN 1, 8 and 30 but L1C only on
PRN 1.

To search a signal on exactly the PRNs you choose, key a list by the signal instead (its
`get_signal_id`; for a `CombinedSignal`, its pilot's or its data component's). A signal's
own list wins over its constellation's and is not narrowed to today's satellites, which is
what a capture from before or after that snapshot needs:

```julia
prns = (GPS = [1, 8, 30], GPSL5Q = [1, 7, 8])
```

BeiDou B1C, B2a and B2b are always limited to PRN 19-50, the BDS-3 MEO and IGSO satellites
their ICDs define them for, whichever way their PRNs are given. A key that names no
constellation or signal being received is ignored with a warning.

## Front end & correlator

| Keyword | Default | Meaning |
|---|---|---|
| `num_ants` | `NumAnts(1)` | Number of antenna channels. Must match the columns of the measurement channel(s). |
| `intermediate_frequency` / `intermediate_frequencies` | `0.0u"Hz"` | Intermediate frequency of the incoming samples (single-band `intermediate_frequency`; a tuple `intermediate_frequencies` for the multi-band method). |
| `downconvert_and_correlator` | auto (by element type) | The correlator backend. `nothing` auto-selects: Tracking's fast integer backend for `Complex{Int16}` samples, the float `CPUDownconvertAndCorrelator(; threaded = true)` otherwise. Pass one explicitly to override. |
| `max_sample_amplitude` | `nothing` | Front-end full-scale (largest `\|real\|`/`\|imag\|` of any sample, e.g. `2^11` for a 12-bit ADC). **Required** for `Complex{Int16}` samples (the integer backend); ignored for float samples or when `downconvert_and_correlator` is given. |

The correlator backend is auto-selected from the sample element type: `Complex{Int16}`
recordings use Tracking's fast integer downconvert-and-correlator (which needs `max_sample_amplitude`),
and every other element type uses the float `CPUDownconvertAndCorrelator(; threaded = true)`. You can
therefore either pass `Complex{Int16}` samples with `max_sample_amplitude` (for
[`read_uint8_iq_file`](@ref) that is its `center`, 128 by default), or read integer recordings
as `ComplexF32` (`read_uint8_iq_file(...; center = 127.5, type = ComplexF32)`) to use the
float backend with no full-scale value. See [Getting Started](@ref).

## Lock detection

A satellite contributes to the PVT solution only while it is *in lock*. Lock is declared per
satellite by a [`CodeLockDetector`](@ref GNSSReceiver.CodeLockDetector) — a threshold on the
post-integration SNR — **and** a
[`CarrierLockDetector`](@ref GNSSReceiver.CarrierLockDetector) — the carrier loop's own
phase-lock verdict: for a scalar loop a threshold on the phase-lock indicator
`⟨I²−Q²⟩/A²` that TrackingLoops keeps for its carrier-loop staging, an estimate of `cos 2φ`
normalised by a noise-free estimate of the signal power `A²`; in the vector loop the
residual PLL's lock. Both track elapsed signal
time, so their behaviour is independent of how the signal is chunked. Both count the
evidence they weigh in the ranging signal's primary code periods, so it means the same thing
on every signal, and time the acquisition handover in seconds, as the tracking loops settle
(see [Which timings scale with the code period](@ref)).

The detector thresholds and timings (the code-lock CN0 threshold and the out-of-lock and
warm-up windows) are set at
detector construction from per-signal defaults; see their docstrings in the
[API Reference](@ref).

The CN0 threshold is referred to a record spanning **one primary code period**, because what
decides detectability is the post-integration SNR `CN0 · T` rather than CN0 on its own.
When tracking integrates over `N` code periods per record, a satellite therefore holds lock
at `10·log10(N)` dB less CN0 — 3 dB at two blocks — since the longer coherent integration
recovers exactly that much. Anchoring to the code period rather than to the bit period
keeps the number meaning the same thing for the default one-block cadence and stays
defined for pilot signals, which have no bit rate.

The CN0 itself is estimated by Tracking, whose default estimator is the measured noise
reference (`NoiseReferencedCN0Estimator`): it divides each record's prompt power
by a noise density measured by despreading the signal's own code at a randomised phase,
through the same correlator the satellites go through, rather than inferring a floor from
the prompt stream. The receiver provisions one such reference per tracked signal
automatically, so nothing has to be configured for it.

It has no noise-only floor to clear — on pure noise the estimate is `-Inf dBHz` or single
digits, against the moment ratio's median ~24 dB-Hz — so a dead or falsely acquired channel
drops out of lock promptly rather than clearing a 30 dB-Hz threshold on ~10 % of records.
And because the floor is measured rather than inferred, the number is the true CN0: a
narrowband/wideband ratio, which charges the loop's phase noise to the signal, reads a
median 1.0 dB lower on the ION reference recording, and up to 2.4 dB lower on the least
steadily tracked satellite. The threshold is 30 dB-Hz by default, and each satellite's
`CodeLockDetector` is constructed with it; `receive` and `ReceiverState` take
`code_lock_cn0_threshold` to trade sensitivity against it. The estimate is also what
`sat_data[…].cn0` reports and what the GUI plots.

### Two stages: handover, then steady state

The acquisition → tracking handover is deliberately coarse — the acquisition Doppler bin is
half the tracking loop's pull-in range, and the code phase is only resolved to the sample
grid, halved by `subsample_interpolation`. Until the loops have pulled those errors in, the
prompt correlator sits off the correlation peak and reports *less* power than the satellite
really has, and the carrier phase is still spinning at the residual Doppler, so a perfectly
healthy satellite looks weak to both detectors.

Both detectors therefore run a **pull-in stage** with a generous out-of-lock allowance,
latching permanently into a tighter **steady state** once the satellite has either strung
together enough good evidence to count as converged or exhausted its pull-in window. This buys
handover tolerance without making a genuine signal loss slower to notice. Measured on
synthetic handovers at this receiver's own worst-case residual, a satellite with a few dB of
margin barely draws on it — at most 28 ms on GPS L1 C/A from 34 dB-Hz up — but nearer the
30 dB-Hz threshold the demand reaches 320 ms on GPS L1 C/A at 32 dB-Hz, more than the 200 ms
steady-state allowance tolerates, which is why a single un-staged allowance drops it.

Ranging is gated separately from tracking, and on a *later* criterion. A satellite in its
pull-in stage is still *kept* — that is the point — but it does not contribute to the PVT
solution until its loops have settled, because a code phase that is still converging produces
a pseudorange biased by tens of metres: measured at a 0.25-chip GPS L1 C/A handover, the
residual is 0.16 to 0.20 chip (47 to 59 m) after 200 ms of clean evidence and 0.02 to 0.11
chip (6 to 32 m) after 600 ms. `time_in_lock_before_calculating_pvt` alone would not achieve
this: it counts from the handover rather than from clean evidence, so it can elapse while the
loops are still settling.

Ranging readiness needs a **timer** as well as an evidence path, for the same reason the
pull-in stage does: the evidence clock is reset by any out-of-lock verdict, so an uninterrupted
run is a bar a satellite can fail to clear indefinitely — and it would then be tracked,
converged, and silently absent from the PVT solve forever. Since PVT needs four satellites,
that trades a degraded fix for no fix. Under Tracking's default noise-reference estimator the
code detector rarely blocks the run (measured steady-state per-chunk out-of-lock rates are 0.58
at the 30 dB-Hz threshold itself, 0.10 one dB above it and 0.00 from two dB up), but the
carrier detector does: its phase-lock indicator takes up to 1.6 s to come up through the
handover on GPS L1 C/A at 34 dB-Hz. And against any disturbance recurring on a period
shorter than the run the evidence path never fires at all, at any C/N0. The backstop admits such a satellite once
enough signal has *elapsed* — two code-loop time constants — with its out-of-lock clock paid
down to zero. What it shortens is the *length* of the clean run it asks for, not the
requirement that the channel be clean: a channel failing steadily enough never to pay its debt
off is dropped by the timer rather than admitted here. What it concedes is a few metres of
extra code-phase thermal jitter (1σ of 0.039 chip, 11 m, at 30 dB-Hz against 0.004 chip,
1.2 m, at 45), not a converging handover bias.

One residual case is left open deliberately: a satellite whose accumulated out-of-lock time
parks *between* the steady-state and pull-in allowances — 200 to 600 ms on GPS L1 C/A — never
leaves the pull-in stage, and so never becomes ranging-ready either. Reaching it takes a burst
of failures followed by a sustained near-50% duty cycle; under a stochastic signal the clock
random-walks out of that band, either down to zero (whereupon it latches) or up past the
pull-in allowance (whereupon lock is lost and the satellite is reacquired). Closing it would
mean letting the pull-in stage latch while its clock is still above the steady-state threshold,
which is exactly the discontinuity the latch guard exists to prevent.

### Which timings scale with the code period

The detector timings come in two kinds, and only one of them scales with the ranging signal's
**primary code period** `T`:

- **Evidence counts** — the warm-up, the clean run that ends the pull-in stage, and the
  steady-state allowances — count how much of a detector's statistic it has seen, and both
  statistics are built record by record, one record per code period. So they are counts of
  `T`, and the same count means the same evidence on every signal.
- **Handover timings** — the pull-in window and allowance, the clean run that admits a
  satellite to ranging, and the ranging backstop — wait for the tracking loops to settle.
  TrackingLoops sets the loop bandwidths in hertz: the code loop runs at 1 Hz on every signal,
  the carrier loop pulls in at 50 Hz (capped at 22.5 Hz on a 4 ms code and 9 Hz on a 10 ms
  one) and narrows to 18 Hz once locked. So these are durations, the same on every signal
  unless an evidence count they are floored at is longer.

| Signal | Code period | Warm-up (80 `T`) | Code allowance (200 `T`) | Pull-in allowance (600 ms) | Ranging ready (≥ 80 `T` + max(200 `T`, 600 ms)) | Ranging backstop (2 s) |
|---|---|---|---|---|---|---|
| GPS L1 C/A | 1 ms | 80 ms | 200 ms | 600 ms | ≥ 680 ms | 2 s |
| Galileo E1B | 4 ms | 320 ms | 800 ms | 800 ms¹ | ≥ 1.12 s | 2 s |
| GPS L1C-D | 10 ms | 800 ms | 2 s | 2 s¹ | ≥ 2.8 s | 2.8 s² |

¹ Floored at the code allowance, so on these signals the code detector is effectively
unstaged.
² Floored at the earliest the evidence path can fire.

"Ranging ready" is the evidence path — the warm-up plus an uninterrupted run — so it is a
floor rather than a typical value: measured on synthetic handovers it lands at 0.8 to 2 s on
GPS L1 C/A from 34 dB-Hz up, because the carrier loop has its own Doppler pull-in to do before
the phase-lock indicator stops resetting the run. On Galileo E1B and GPS L1C-D the loops have
settled well before the floor: their residual code phase is under 0.008 and 0.03 chip by
0.5 s. "Ranging backstop" is the timer that bounds the wait for a satellite whose evidence
never comes cleanly. The carrier detector's own allowance is 4000 `T` (4 s on GPS L1 C/A)
and, being floored at that, is unstaged: it clears outright on any favourable chunk, so
declaring loss already needs a consecutive run of failures far longer than any handover
transient.

Counted the other way round, each kind goes wrong. An allowance fixed in seconds means
something different on every signal: 200 ms is 200 records on GPS L1 C/A but only 50 on
Galileo E1B and 20 on GPS L1C-D, too few to ride out a handover on the slower signals. And a
handover timing counted in code periods makes a Galileo E1B satellite wait four times and a
GPS L1C-D one ten times as long as GPS L1 C/A for ranging, although their loops settle as
fast. The GPS L1 C/A timings are the same either way.

A healthy satellite is therefore ranging-ready within `receive`'s default 2 s
`time_in_lock_before_calculating_pvt` on GPS L1 C/A and Galileo E1B, so that gate still binds
there; on GPS L1C-D the evidence path's 2.8 s binds instead. Either way the extra time is
dwarfed by the tens of seconds of subframe decoding that set time to first fix.

The counts themselves are set at detector construction; see the
[`CodeLockDetector`](@ref GNSSReceiver.CodeLockDetector) and
[`CarrierLockDetector`](@ref GNSSReceiver.CarrierLockDetector) docstrings in the
[API Reference](@ref) for the defaults.

## PVT

| Keyword | Default | Meaning |
|---|---|---|
| `time_in_lock_before_calculating_pvt` | `2u"s"` | A satellite must be locked this long before it is used for PVT. |
| `pvt_update_interval` | `100u"ms"` | How often the PVT solution is recomputed (also the rate at which the data channel emits). |
| `enable_ionospheric_correction` | `true` | Apply the broadcast ionospheric correction. |
| `enable_tropospheric_correction` | `true` | Apply the tropospheric correction. |
| `approximate_year` | current UTC year | Resolves the GPS week-number rollover for old recordings. |

`approximate_year` matters for archived data: an old recording processed with the wrong
year lands ~19.6 years off. The [Worked Example (Real Data)](@ref) sets
`approximate_year = 2017` for its 2017 recording.

```julia
data_channel = receive(
    measurement_channel, GPSL1CA(), 2.048e6u"Hz";
    pvt_update_interval = 200u"ms",
    enable_tropospheric_correction = false,
    approximate_year = 2017,
)
```

## Vector tracking

By default every satellite closes its own code/carrier loops (scalar tracking).
`vector_tracking = true` switches the receiver to vector tracking, run by the
[`VectorTrackingLoop`](https://JuliaGNSS.github.io/TrackingLoops.jl/stable/vector_tracking/)
tracking loop of TrackingLoops.jl. Its navigation processor decodes every satellite's
navigation message, solves the scalar PVT and, once a first fix is available, a navigation
Kalman filter fuses all satellites' accumulated discriminator outputs into one
position/velocity/clock solution and closes every tracking loop centrally from it (a vector
delay/frequency lock loop, VDFLL). Weak or briefly obscured satellites are carried through
outages by the collective solution, and the emitted PVT solutions come from the navigation
filter, one per navigation update every `pvt_update_interval`. They carry the same
per-satellite diagnostics as a scalar fix, including the post-fit pseudorange and
range-rate residuals (`ObservationResiduals.residual` and `ObservationResiduals.rate_residual`).

```julia
data_channel = receive(
    measurement_channel, (GPSL1CA(), GalileoE1B()), 2.048e6u"Hz";
    vector_tracking = true,
)
```

Multi-constellation and multi-band configurations are supported with the same bias model
as the scalar solve: the filter estimates one receiver clock bias per GNSS time system
(all driven by the one oscillator's clock drift) and one receiver inter-frequency bias
per band beyond a reference band. The pseudorange measurements are corrected for the
broadcast ionospheric model and the Saastamoinen tropospheric delay, exactly like
`calc_pvt` (toggled by the same `enable_ionospheric_correction` /
`enable_tropospheric_correction` keywords). The vector loop admits a satellite to its solution
on its own test — bit sync, a C/N₀ above its own mask (TrackingLoops' `min_tracking_cn0`,
30 dB-Hz), a decoded and healthy navigation message — so
`time_in_lock_before_calculating_pvt` applies to scalar tracking only. The mask is not the
receiver's code-lock threshold: below it a member stays in the loop and coasts on the
filter's prediction, whereas the code lock detector decides whether to keep tracking a
satellite at all, and tests the post-integration SNR rather than the C/N₀.

A [`CombinedSignal`](@ref GNSSReceiver.CombinedSignal) works under vector tracking as under
scalar tracking: the satellite ranges on the dataless pilot, whose prompt has no data-bit
transitions, and the vector loop decodes the data component.

`vector_tracking = true` runs the filter with its default configuration. To configure it,
pass a [`NavFilterConfig`](https://JuliaGNSS.github.io/TrackingLoops.jl/stable/vector_tracking/)
(re-exported from TrackingLoops.jl) instead — it both enables vector tracking and describes
the platform and the front end, which is worth doing whenever either is known: the defaults
assume vehicular dynamics and a TCXO-grade oscillator, and both the dynamics
(`acceleration_noise_std`) and the oscillator stability (`h0`, `hm2`) materially change how
the filter weighs its prediction against the measurements. The same struct also selects the
measurement set (`use_pseudorange_rates = false` for a pseudorange-only VDLL instead of the
default VDFLL), the motion and clock model orders, the inter-frequency-bias process noise and
how long the filter may coast before falling back to scalar tracking:

```julia
data_channel = receive(
    measurement_channel, (GPSL1CA(), GalileoE1B()), 2.048e6u"Hz";
    vector_tracking = NavFilterConfig(;
        acceleration_noise_std = 1.0u"m/s^2",   # pedestrian dynamics
        measurement_deficit_timeout = 30.0u"s",
    ),
)
```

Each emitted payload then reports what the filter is doing: its `vector_tracking_status`,
TrackingLoops' `VectorTrackingStatus` (whether it is running, its own position and clock
uncertainty and how long it has been coasting on epochs it could not solve), and its
`vector_tracking_members`, every loop member's post-fit residuals, coasted members
included (see [`ReceiverDataOfInterest`](@ref GNSSReceiver.ReceiverDataOfInterest)).

## Custom per-chunk output

`extract` replaces the per-chunk payload builder; the default
[`default_data_of_interest`](@ref GNSSReceiver.default_data_of_interest) emits a
[`ReceiverDataOfInterest`](@ref GNSSReceiver.ReceiverDataOfInterest). Pass your own
`extract(receiver_state)` to emit anything else — see [Custom Receiver Output](@ref).

## Multi-antenna processing

For multiple antennas (`NumAnts(N)` with `N > 1`) the post-correlation filter is an
[`EigenBeamformer`](@ref GNSSReceiver.EigenBeamformer). The number of antenna channels in
each measurement channel must equal `N` in `num_ants`.

The reported C/N₀ is referenced to the beamformer's own output: Tracking measures the
array's `N×N` spatial noise covariance `R̂` once per signal and each satellite reduces it
through its current weights, `N₀ = wᴴR̂w`. So the array gain a well-steered beam buys shows
up in C/N₀, and only that — a beamformer's weight scaling cancels out of the ratio.

## Full reference

The complete, authoritative list of keyword arguments — with their exact defaults — is in
the docstrings of [`receive`](@ref) and [`ReceiverState`](@ref) in the
[API Reference](@ref).
