# Changelog

## [8.1.1](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v8.1.0...v8.1.1) (2027-01-02)


### Performance Improvements

* **process:** look up signal groups at compile time ([a410ef5](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/a410ef5b2769ef415bacde16c18c4651eeae8860))
* **receive:** look up signal groups at compile time ([7d2449a](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/7d2449abf2e75ae960f1f1b1a05b2b1b3bd169e8))
* **rinex:** build observation epochs group by group ([a3a6332](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/a3a633229ac5f3b457d36f0f0b0201e2c4169c7d))
* **rinex:** look up signal groups at compile time ([484ea2f](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/484ea2f36709e0ca50c59efc9ebc968bf808fd25))

# [8.1.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v8.0.1...v8.1.0) (2027-01-01)


### Features

* **rinex:** write RINEX 4.02 with RinexConfig(; version = 4.02) ([77d2bf2](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/77d2bf2f8b354dca612b79a57650fd9879b5cdb8))

## [8.0.1](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v8.0.0...v8.0.1) (2026-12-31)


### Bug Fixes

* **rinex:** leave out satellites lost since the solution ([9671385](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/9671385c5657ff0ca3bce26774e7813be6b41e31))

# [8.0.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v7.1.0...v8.0.0) (2026-12-30)


* build(deps)!: require SignalChannels 8 and drop PipeChannels ([be06cf1](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/be06cf133c57e2f130ba008298ea44f7ea62c5a6))
* feat!: take the file readers from SignalChannels ([da9a3e9](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/da9a3e9b0068efafa006fe3dedf9488d458353e4))
* feat(receive)!: don't repeat the previous solution if a solve fails ([3eb99fa](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/3eb99fab296ab9ec1b30711dde74f4f86f10efaa))
* feat(receive)!: report how long each satellite has been in lock ([8c57912](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/8c579123e48307aac16914e85c43afd2a0533d01))
* feat(receive)!: require max_sample_amplitude for Complex{Int16} samples ([be96228](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/be962280d0d9d507c277774cd923f49736db47eb))
* feat(receive)!: take the number of antennas from the sample channels ([6532d21](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/6532d21f572761b801ad7a930c87cde160d4de46))


### Bug Fixes

* pass errors of the samples and the processing on to the consumer ([a50d71d](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/a50d71de12e650e97b58b4e9d2e1b92b3e7d7415))


### BREAKING CHANGES

* The field pvt of ReceiverDataOfInterest is nothing if there
is no new solution, rather than an old or an empty one: check
isnothing(data.pvt) instead of isnothing(data.pvt.time). This usually applies
to the last output of a run. ReceiverDataOfInterest and ReceiverState have the
new field pvt_status.

Co-Authored-By: Claude Code <noreply@anthropic.com>
* SatelliteDataOfInterest has the new field time_in_lock, and
SatelliteDataOfInterest and ReceiverDataOfInterest can only be constructed
with all fields.

Co-Authored-By: Claude Code <noreply@anthropic.com>
* receive has no keyword num_ants any more: leave it out. The
default num_ants of gnss_receiver_gui is NumAnts(1) instead of NumAnts(2).

Co-Authored-By: Claude Code <noreply@anthropic.com>
* receive and gnss_receiver_gui throw an ArgumentError for
Complex{Int16} samples without max_sample_amplitude. Pass the front-end
full-scale, or, for the float correlator used so far,
downconvert_and_correlator = CPUDownconvertAndCorrelator(; threaded = true)
to receive.

Co-Authored-By: Claude Code <noreply@anthropic.com>
* The chunks of read_files and read_uint8_iq_file are
overwritten after the next one is taken. Pass reuse_buffers = false to keep
them, e.g. with collect or tee. The keyword read_measurement! of read_files is
called unpack_samples!. An integer end_condition no longer reads one chunk
more than asked for.

Co-Authored-By: Claude Code <noreply@anthropic.com>
* GNSSReceiver requires SignalChannels 8. A SignalChannel, as
receive takes it, is an AbstractChannel of its matrices rather than of their
elements, and is built on Base.Channel instead of PipeChannel.

Co-Authored-By: Claude Code <noreply@anthropic.com>

# [7.1.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v7.0.0...v7.1.0) (2026-12-20)


### Bug Fixes

* **prn:** search a repeated PRN once ([ef5484d](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/ef5484d0c8614d3e1e657ae29badcc5e72116dd6))


### Features

* **prn:** accept PRN lists per signal, searched without the GPS L5/L2C snapshot ([298fef1](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/298fef13dedba775b57b4d1278ff407abc703ca4))
* **prn:** narrow GPS L1C searches to the Block III satellites ([9c5f1eb](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/9c5f1ebda2fc98fcc1405f658ac561961c50ad27))

# [7.0.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v6.1.1...v7.0.0) (2026-12-09)


* build(deps)!: build on GNSSSignals 5, GNSSDecoder 6, PositionVelocityTime 8, TrackingLoops 7, Tracking 12, Acquisition 4.1 and RINEXParser 5 ([4635da3](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/4635da3cf28e968b4be3adafb0cf45a9536de646))
* feat(rinex)!: take the carrier phase from Tracking's accumulated count ([317507e](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/317507e6ba01d5d6be0162ecf9124ee52b4de04d))
* refactor!: call the lock detectors' out-of-lock timer LockTimer ([ba9b3e8](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/ba9b3e89b3fd00b9a2fea4e22d0881f456bf237c))
* refactor!: fix the acquisition false-alarm probability inside the receiver ([6e9a63f](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/6e9a63f029a21ca88f99bee14f1ff933cbbe7a50))
* refactor!: keep only the carrier loop's verdict in CarrierLockDetector ([75b1796](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/75b1796c0d98afd315a68d9fde5d10aa261314c1))
* refactor!: keep the vector loop's C/N₀ mask apart from the code-lock threshold ([e8dd87c](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/e8dd87c6739fd5bd0c5093f835b29a73cbaaf998))
* refactor!: name things one way ([2eb856e](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/2eb856ea5685a01170ca6293ea2e2d3ebc881c4f))
* refactor!: spell out the frequency keywords, and call the year approximate_year ([8a08b40](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/8a08b40a6f1c6eee2125d204b61373401fcc5a26))


### Bug Fixes

* **process:** count the runtime in samples rather than summing chunk durations ([3f73f6e](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/3f73f6ebd8f8f5f173ecf0ff7ed0b330cfc76ae6))


### BREAKING CHANGES

* LockDwell is LockTimer, and the field CodeLockDetector and
CarrierLockDetector hold it in is timer rather than dwell, without deprecated aliases. The
keywords the detectors forward to it are unchanged.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* GNSSReceiver requires Tracking 12.1. CarrierPhaseAccumulator's second
argument is Tracking's accumulated carrier phase at the arc's start rather than the
carrier Doppler, and advance!(acc, accumulated, runtime, chunk) takes the count rather
than the fractional phase, Doppler and intermediate frequency.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* code_lock_cn0_threshold of receive and ReceiverState no longer sets the
vector loop's min_tracking_cn0, and takes a C/N₀ rather than nothing (30 dB-Hz by
default); get_default_code_lock_cn0_threshold is removed. ReceiverState drops its type
parameter for the threshold.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* process no longer takes the keyword acq_pfa.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* GNSSReceiver requires GNSSSignals 5, GNSSDecoder 6,
PositionVelocityTime 8, TrackingLoops 7, Tracking 12, Acquisition 4.1 and RINEXParser 5,
and its payloads carry PositionVelocityTime 8's PVTSolution: observations instead of
sats, and no clock bias (see its release notes). VTStatus is removed:
ReceiverDataOfInterest's field vt is vector_tracking_status, a
TrackingLoops.VectorTrackingStatus or nothing, and the loop's members are its new field
vector_tracking_members (empty under scalar tracking); GUIData's field vt is
vector_tracking_status. Renamed, without deprecated aliases:
- the re-exported NavigationFilterConfig is NavFilterConfig, and its
  insufficient_meas_timeout keyword is measurement_deficit_timeout;
- ReceiverState's navigation_cycle is navigation_update_index;
- RinexSignalLayout loses its sampling_frequency, which the carrier phase correction
  reads off the tracking state, and RinexLogger its sampling-frequency argument.
GalileoE1B() and GalileoE1C() track the BOC(1,1) replicas; pass GalileoE1B(CBOC) /
GalileoE1C(CBOC) for the full signals.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* CarrierLockDetector loses its phase_lock_indicator and phase_locked
fields and the phase_lock_indicator accessor (and the internal is_out_of_phase_lock);
update(::CarrierLockDetector, phase_locked, signal_duration) takes no indicator. Read the
indicator off the satellite's Doppler-estimator state with
TrackingLoops.phase_lock_indicator.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* renamed, without deprecated aliases:
- gnss_receiver_gui's and gnss_write_to_file's keyword system is signal;
- the keyword max_meas of receive and gnss_receiver_gui is max_sample_amplitude;
- SatelliteDataOfInterest's and ReceiverSatState's field in_vt_loop is
  vector_controlled, and VTStatus's member_sats is vector_tracking_members;
- EigenBeamformer's field beamformer is weights;
- RinexLogger's field systems is satellite_systems;
- the keyword acquire_every of receive and process is acquisition_interval.
receive's positional systems and systems_per_band, and ReceiverState's systems, are
documented as signals and signals_per_band; positional names are not part of the API,
so calls are unchanged.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* keywords are renamed, without deprecated aliases.
- receive's interm_freq is intermediate_frequency, and the multi-band method's
  interm_freqs intermediate_frequencies.
- gnss_receiver_gui's sampling_freq and interm_freq are sampling_frequency and
  intermediate_frequency, and gnss_write_to_file's sampling_freq
  sampling_frequency.
- read_files' and read_uint8_iq_file's sample_rate is sampling_frequency.
- pvt_approximate_year is approximate_year.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>

## [6.1.1](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v6.1.0...v6.1.1) (2026-10-23)


### Bug Fixes

* **prn:** search PRN 13 for GPS L5 ([0d0099a](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/0d0099a031ee4504cf82860bfc9a2e9f8c0eb829))

# [6.1.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v6.0.0...v6.1.0) (2026-10-23)


### Features

* RINEX 3.05 observation and navigation output ([3f64441](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/3f644414ffc63d7444f11a0fe48081ce9b59a00a))

# [6.0.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v5.0.1...v6.0.0) (2026-10-21)


* feat!: support Tracking 11.1 and TrackingLoops 6 ([f9f37be](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/f9f37be39dd9e2f14fb0d23acae31cecab34bce2))
* feat(lock)!: judge carrier lock on the carrier loop's own phase-lock verdict ([43cf7f0](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/43cf7f0d16e4d12297d037099ea7dd01c9a1172d))


### BREAKING CHANGES

* CarrierLockDetector no longer takes phase_lock_threshold
or smoothing_records: it judges the carrier loop's own verdict.
update(::CarrierLockDetector, ...) takes the loop's phase-lock indicator
and its phase_locked verdict in place of the chunk's prompts:
update(detector, phase_lock_indicator, phase_locked, signal_duration).

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* requires Tracking 11.1 and TrackingLoops 6. The carrier
loop now pulls in at 50 Hz FLL-assisted and narrows to 18 Hz on phase
lock, so tracking results differ. GNSSReceiver re-exports
NavigationFilterConfig instead of VectorTracking: pass vector_tracking =
NavigationFilterConfig(; ...) where VectorTracking(; ...) was passed;
the keywords and defaults are unchanged. LockDwell, CodeLockDetector and
CarrierLockDetector take pull_in_time, pull_in_out_of_lock_time,
ranging_confirm_time and ranging_pull_in_time as durations in place of
pull_in_code_periods, pull_in_out_of_lock_code_periods,
ranging_confirm_code_periods and ranging_pull_in_code_periods. process
no longer takes code_lock_cn0_threshold: pass it to ReceiverState or
receive. ReceiverState gains a code_lock_cn0_threshold field, so its
positional constructor takes it last.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>

## [5.0.1](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v5.0.0...v5.0.1) (2026-10-15)


### Bug Fixes

* **process:** run scalar PVT solves on the update-interval epoch grid ([6fc310f](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/6fc310f45f3e6ace80ac607a7507f191942628bb))
* **receive:** emit each navigation solution in the chunk that produced it ([b154d96](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/b154d96cb9f437d02f664699703b5ef99e56c816))

# [5.0.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.6.1...v5.0.0) (2026-10-14)


* feat(vt)!: vector tracking from TrackingLoops' VectorPLLAndDLL ([d93a070](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/d93a07081e0575ef18fd97874cfde310bef7d640)), closes [JuliaGNSS/TrackingLoops.jl#36](https://github.com/JuliaGNSS/TrackingLoops.jl/issues/36)
* feat(vt)!: vector tracking on combined signals with TrackingLoops 4 ([2dfa02b](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/2dfa02b7f2af6515e2f4ddbb1c82775864c7f201))


### Bug Fixes

* **vt:** give a re-acquired satellite a fresh decoder under vector tracking ([a064b00](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/a064b0039eb6c80841fdd05923531da0d8984fcb))


### BREAKING CHANGES

* requires Tracking 10 and TrackingLoops 4. Carrier loops now run at their configured bandwidth (18 Hz by default) instead of an effective ~100 Hz, which narrows the Doppler pull-in and slows its settling (about 1.1 s instead of 0.4 s).

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Vector tracking requires TrackingLoops 3, Tracking 9,
GNSSDecoder 5 and PositionVelocityTime 6. `vector_tracking` no longer accepts
a `CombinedSignal`: TrackingLoops' engine decodes the signal that drives the
loops, and a combined signal is driven by its dataless pilot (tracked in

## [4.6.1](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.6.0...v4.6.1) (2026-09-30)

No changes to the package. Replaces the accidental 5.0.0 release.

# [4.6.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.5.0...v4.6.0) (2026-09-05)


### Bug Fixes

* **vt:** difference vector-loop times on the GPS Time count ([d93b200](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/d93b20030d7960bc32e47ba5ec21db428a4e9955))


### Features

* support the Galileo E5b/E6 and BeiDou signals ([5ac815a](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/5ac815a6cd9442045d985d305eecc554a2a9fb01))
* **vt:** collapse onto any hub system, following PositionVelocityTime ([97524b6](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/97524b612a4cfb9426456e55a926e91f4fc191d9))

# [4.5.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.4.0...v4.5.0) (2026-09-03)


### Features

* support GNSSSignals 4 ([3356c5e](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/3356c5ebd389736f61ae05ecee2c3ba15b0d541a))

# [4.4.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.3.0...v4.4.0) (2026-09-03)


### Features

* precompile the multi-system and two-band receive shapes too ([47c70bf](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/47c70bfcf14f78321d18cd5f0d94d5409d5539b4))
* precompile the receive pipeline ([816777b](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/816777b17b79a06cab50c6eac59fe1eeaff45345)), closes [#107](https://github.com/JuliaGNSS/GNSSReceiver.jl/issues/107)

# [4.3.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.2.0...v4.3.0) (2026-08-20)


### Bug Fixes

* enforce the lock dwell's documented invariants in the code ([568dad6](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/568dad6a11ed220cf787ec9bbe7a0f9ce77c6ea9)), closes [#118](https://github.com/JuliaGNSS/GNSSReceiver.jl/issues/118)
* **gui:** treat a coasting vector-loop member as not contributing ([9a97b65](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/9a97b6554151e8aacf020d8f285a66f58b146c0c))


### Features

* **gui:** draw still-settling satellites yellow in the CN0 panel ([874f402](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/874f4028d4b115b161af11a33173a0d27242e13c))
* read every prompt into a Van Dierendonck carrier phase-lock indicator ([38a71cb](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/38a71cb2da3c4d07879dd591708335912cf64cd0))
* scale the lock detectors' timings to the ranging signal's code period ([cdf3b4b](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/cdf3b4b4cde02c9e31506edfbcef61464c44c1c2))
* stage the lock detectors through the acquisition handover ([9b89bff](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/9b89bff12ecb4d9497ee12978ad2d57b1d80bb70)), closes [#118](https://github.com/JuliaGNSS/GNSSReceiver.jl/issues/118) [#118](https://github.com/JuliaGNSS/GNSSReceiver.jl/issues/118) [#118](https://github.com/JuliaGNSS/GNSSReceiver.jl/issues/118)

# [4.2.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.1.0...v4.2.0) (2026-08-20)


### Features

* support Tracking 8; reference the C/N₀ to the beamformer's own noise ([1dcc956](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/1dcc9568c300c62c6d82fed5d80c74d2aec8ba6f)), closes [JuliaGNSS/PositionVelocityTime.jl#73](https://github.com/JuliaGNSS/PositionVelocityTime.jl/issues/73)

# [4.1.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v4.0.0...v4.1.0) (2026-08-18)


### Features

* support Tracking 7; measure the noise floor per tracked signal ([7c1d962](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/7c1d962bee9330ddfbef017fe82c0e5da6f0e7d0))

# [4.0.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v3.3.1...v4.0.0) (2026-08-13)


* feat(vt)!: vector tracking (VDLL / VDFLL) through a navigation Kalman filter ([01b4a79](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/01b4a79ddb4f487ed445a9b2a53dab951012cb3f))


### BREAKING CHANGES

* `receive` no longer accepts `code_lock_cn0_threshold`, and
`ReceiverState` no longer accepts `doppler_estimator`. Both entry points take
`vector_tracking::Union{Bool,VectorTracking} = false` instead, from which the
Doppler estimator is derived — `VectorPLLAndDLL` when
true, the conventional FLL-assisted PLL/DLL when false — so that the estimator
sizing acquisition is always the one the receiver state bakes in. The C/N0 code
lock threshold now always comes from the per-system
`get_default_code_lock_cn0_threshold`. The GUI's fixed "not enough satellites" threshold
is likewise gone — the minimum count is layout-dependent (3 + one clock per
GNSS time system + one IFB per extra band), so the dashboard reports decoding
progress and lets the fix's own appearance signal success.

The dependency floors move with it: PositionVelocityTime 5.0.3 replacing `4.0.1`, and
KalmanFilters and Geodesy become direct dependencies. Tracking needs no bump — 3.3.0
already pins the `Tracking = "6"` major that `VectorPLLAndDLL` requires.

Co-Authored-By: Claude Opus 5 (1M context) <noreply@anthropic.com>

## [3.3.1](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v3.3.0...v3.3.1) (2026-08-12)


### Bug Fixes

* **gui:** keep the inter-system-bias anchor as a compact id ([cc38edb](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/cc38edb8bab76e156f14952cd96e7216cf289874))

# [3.3.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v3.2.0...v3.3.0) (2026-08-05)


### Features

* support Tracking 6 ([ea83490](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/ea834901861a3f843c39efd2f8efb443caa5d409))

# [3.2.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v3.1.0...v3.2.0) (2026-08-04)


### Features

* support Tracking 5; credit integration time in the code lock detector ([e077c33](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/e077c33e40e4df19ee1d8a934828a4c7a3e4fe65))

# [3.1.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v3.0.0...v3.1.0) (2026-07-27)


### Features

* OpenStreetMap map view in the Map panel ([8c2b9c8](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/8c2b9c856e72fb274e2147931a4b9cb4419929fa))

# [3.0.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v2.1.0...v3.0.0) (2026-07-27)


* feat!: replace terminal GUI with an interactive Tachikoma dashboard ([d3b9850](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/d3b9850d858c9d0547d548b6956c59c01e0d542d))


### Bug Fixes

* pace real-time file replay against an absolute deadline ([5d0ebee](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/5d0ebeec9eadff14baa363582200dad72122960d))
* UnicodeMaps 1.0 compat, docs xref, and Aqua persistent-tasks timeout ([eb2d77f](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/eb2d77fbf100e157f71b2cb53e742d8c120d365c))


### Features

* drop UnicodeMaps map; show coordinates + Google Maps link ([5d4d2f6](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/5d4d2f649ed3aba7bbb174486807235bd8b977ab))
* full DOP breakdown by default, clickable maps link, round sky plot ([a72e3cd](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/a72e3cde2094ff0f3b1c2109b95ae81a9f0050bf))
* real-time file replay + keep the TUI open after the stream ends ([dd3fd7d](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/dd3fd7d05fa6e717d3863e7f017a0c3613e11463))


### BREAKING CHANGES

* `GNSSReceiver.gui` no longer accepts the documented `io`
positional argument or the `construct_gui_panels` keyword; its signature is now
`gui(channel; fps = 12)`. Output always goes to the terminal that Tachikoma
owns, and the "Customising the display" hook for supplying your own panel
constructor is gone — panels are laid out by the dashboard's `view`. The
exported `gnss_receiver_gui` entry point is unchanged.

Co-Authored-By: Claude Opus 4.8 (1M context) <noreply@anthropic.com>

# [2.1.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v2.0.0...v2.1.0) (2026-07-26)


### Features

* support Tracking 4 ([76338f7](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/76338f7))

# [2.0.0](https://github.com/JuliaGNSS/GNSSReceiver.jl/compare/v1.0.0...v2.0.0) (2026-07-19)


* feat!: multi-constellation, multi-band reception ([deb6956](https://github.com/JuliaGNSS/GNSSReceiver.jl/commit/deb695644185ae1bb29bc4e6f4350de58001de75))


### BREAKING CHANGES

* receive/process/ReceiverState now take signal objects and new
acquisition/PVT keywords.

Co-Authored-By: Claude Opus 4.8 (1M context) <noreply@anthropic.com>
Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>
