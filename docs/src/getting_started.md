# Getting Started

This page introduces the building blocks of GNSSReceiver.jl and shows the three ways to
feed it with samples: a **live SDR**, a **file already stored in the sample element
type**, and a **raw 8-bit offset-binary I/Q recording**.

Throughout, `receive`'s second argument names the signals to receive: a GNSS signal such as
`GPSL1CA()`, a [`CombinedSignal`](@ref) pilot+data pair, or a **tuple** of these that
share one RF band (e.g. `(GPSL1CA(), GalileoE1B())`) — every constellation in the tuple is
acquired, tracked and decoded and all are fused into a single multi-GNSS PVT solution. The
examples below use a single signal; see [Acquisition & Tracking Parameters](@ref) for the
multi-constellation and multi-band forms. Note that `GalileoE1B()` builds the BOC(1,1)
replica, which correlates at low sampling frequencies; the full CBOC signal,
`GalileoE1B(CBOC)`, needs one above ~12.3 MHz (details on the parameters page).

## The pipeline in one picture

At the centre of the package is [`receive`](@ref). It consumes a *measurement channel* —
a buffered channel of sample matrices (one column per antenna) — and returns a *data
channel* of [`ReceiverDataOfInterest`](@ref GNSSReceiver.ReceiverDataOfInterest)
snapshots, one per processed chunk:

```
measurement channel ──▶ receive(...) ──▶ data channel ──┬─▶ get_gui_data_channel ─▶ gui
   (raw samples)                    (PVT + per-sat CN0)  ├─▶ save_data   (to a JLD2 file)
                                                         └─▶ collect_data (to a Vector)
```

Everything runs on spawned tasks, so `receive` returns immediately and the pipeline
processes samples as they arrive. A data-channel snapshot carries:

- `sat_data` — a `Dictionaries.Dictionary` mapping each tracked satellite, keyed by
  `(signal_id, prn)` (e.g. `(:GPSL1CA, 5)`), to its
  [`SatelliteDataOfInterest`](@ref GNSSReceiver.SatelliteDataOfInterest) (carrier-to-noise
  ratio, prompt correlator value, health flag). Keying by `(signal_id, prn)` lets the same
  PRN appear on several constellations or bands without colliding, and matches
  `pvt.observations`;
- `pvt` — the current PVT solution (position, velocity, time, DOP, …);
- `runtime` — the elapsed *signal* time.

## Consuming the results

You typically hand the data channel to exactly one of three consumers:

| Consumer | What it does |
|---|---|
| [`get_gui_data_channel`](@ref) → [`gui`](@ref GNSSReceiver.gui) | Live terminal display (see [Graphical User Interface](@ref)). |
| [`save_data`](@ref) | Consume on a background task and write a JLD2 file when the stream ends. |
| [`collect_data`](@ref) | Block until the stream ends and return a `Vector` for offline analysis/plotting. |

Want more than one? Split the channel with `SignalChannels.tee` and attach a consumer to
each branch (see [Graphical User Interface](@ref) for an example).

## 1. Receiving live from an SDR

The one-call convenience [`gnss_receiver_gui`](@ref) opens a SoapySDR device, configures
it, runs [`receive`](@ref) and shows the GUI:

```julia
using SoapyRTLSDR_jll          # or SoapyLMS7_jll, SoapyBladeRF_jll, SoapyUHD_jll, …
using GNSSReceiver, GNSSSignals, Tracking, SoapySDR, Unitful

gnss_receiver_gui(;
    signal = GPSL1CA(),
    sampling_frequency = 2e6u"Hz",
    chunk_time = 4u"ms",           # processing chunk length (tracking granularity)
    run_time = 40u"s",
    num_ants = NumAnts(1),
    dev_args = first(Devices()),   # pick the first attached device
)
```

`signal` here can also be a tuple of signals sharing one RF band, e.g.
`signal = (GPSL1CA(), GalileoE1B())`, to receive several constellations at once.

To record raw samples now and process them later, use [`gnss_write_to_file`](@ref).

## 2. Replaying a file stored in the sample element type

If your recording already holds samples you can read with [`read_files`](@ref), pass one
path per antenna channel. Read them as `ComplexF32` so the default
`CPUDownconvertAndCorrelator(; threaded = true)` handles them with no extra configuration:

```julia
using GNSSReceiver, GNSSSignals, Tracking, Unitful
using Unitful: Hz, ms

signal = GPSL1CA()
sampling_freq = 5e6u"Hz"
files = map(i -> "antenna$i.dat", 1:4)     # one file per antenna channel

# The chunk length sets the processing/tracking granularity. A few milliseconds is a
# sensible default.
num_samples = Int(upreferred(sampling_freq * 4ms))

measurement_channel = read_files(files, num_samples; type = ComplexF32)

data_channel = receive(
    measurement_channel,
    signal,
    sampling_freq;
    num_ants = NumAnts(4),
)

gui_channel = get_gui_data_channel(data_channel)
GNSSReceiver.gui(gui_channel)      # watch the GUI update live
```

!!! note "Sample element type and the correlator backend"
    `receive` picks its downconvert-and-correlator from the default
    `CPUDownconvertAndCorrelator(; threaded = true)`, which works with float samples (e.g.
    `ComplexF32`). If a recording is stored in an integer type such as `Complex{Int16}`,
    read it as `ComplexF32` (`read_files(...; type = ComplexF32)` above) — no per-front-end
    full-scale value is needed.

!!! note "Reusing chunk buffers"
    The file readers cycle through a fixed set of matrices instead of allocating one per
    chunk, which is noticeably faster on wideband recordings. This is safe here because
    [`receive`](@ref) is done with a chunk before it takes the next one. Pass
    `reuse_buffers = false` if you `collect` or `tee` the measurement channel, or keep its
    chunks in any other way: they would be overwritten.

## 3. Reading a raw 8-bit offset-binary recording

Many SDRs and public sample sets store samples as interleaved **8-bit unsigned
offset-binary** I/Q bytes (128 ≈ zero). [`read_uint8_iq_file`](@ref) reads that format
directly, recentring each byte and emitting baseband samples — so you don't have to write
the byte-unpacking loop yourself. Read as `ComplexF32` (with `center = 127.5` for exact
midscale recentring) so the default correlator backend applies:

```julia
using GNSSReceiver, GNSSSignals, Unitful

sampling_freq = 2.048e6u"Hz"
num_samples = Int(upreferred(sampling_freq * 4u"ms"))

measurement_channel =
    read_uint8_iq_file("RTLSDR_Bands-L1.uint8", num_samples; center = 127.5, type = ComplexF32)

data_channel = receive(measurement_channel, GPSL1CA(), sampling_freq)

results = collect_data(data_channel)   # gather the whole run for analysis
```

To use Tracking's fast integer correlator instead, read the samples as `Complex{Int16}` (the
default `type`, with the default `center = 128`) and pass `max_sample_amplitude = 128`, the
`center`, to [`receive`](@ref): no recentred sample is larger than that.

The [Worked Example (Real Data)](@ref) uses the `ComplexF32` path on a public recording and
plots a real fix.

## 4. Reading several bands

[`read_multiband_files`](@ref) returns one measurement channel per band, aligned in time, which
go straight into the multi-band method of [`receive`](@ref). If each band has a file of its
own, pass the files in the order of the bands:

```julia
measurement_channels = read_multiband_files(["l1.dat", "l5.dat"], num_samples)
```

Some front ends interleave the bands in one file instead. That file is read in a single pass,
but you supply the function that unpacks its samples into one chunk per band.

The example reads the NTLab recordings of the
[TEX-CUP](https://radionavlab.ae.utexas.edu/texcup/) data set. Each byte holds one sampling
instant of four real 2-bit channels, from the most significant bit down as `M0 S0 M1 S1 M2 S2
M3 S3`. The magnitude bit `M` selects 1 or 3 and the sign bit `S` is set for positive samples.
Channel 0 is L1 and channel 2 is L5:

```julia
using GNSSReceiver, GNSSSignals, Unitful

function ntlab_unpacker(band_channels)
    bytes = UInt8[]   # reused for every chunk
    function (streams, chunks)
        resize!(bytes, size(first(chunks), 1))
        read!(only(streams), bytes)   # throws an `EOFError` at the end of the file
        foreach(chunks, band_channels) do chunk, band_channel
            unpack_ntlab!(chunk, bytes, band_channel)
        end
    end
end

function unpack_ntlab!(chunk, bytes, band_channel)
    sign_bit = 6 - 2 * band_channel   # the magnitude bit is one above
    @inbounds for i in eachindex(bytes)
        magnitude = isodd(bytes[i] >> (sign_bit + 1)) ? Int16(3) : Int16(1)
        is_positive = isodd(bytes[i] >> sign_bit)
        chunk[i, 1] = complex(is_positive ? magnitude : -magnitude, Int16(0))
    end
end

sampling_freq = 79.5e6u"Hz"
num_samples = Int(upreferred(sampling_freq * 4u"ms"))

measurement_channels = read_multiband_files(
    "ntlab.bin",
    num_samples;
    num_bands = 2,
    unpack_samples! = ntlab_unpacker((0, 2)),
)

data_channel = receive(
    measurement_channels,
    ((GPSL1CA(), GalileoE1B()), (GPSL5I(), GalileoE5aI())),
    sampling_freq;
    # Real samples hold every signal at both signs of its intermediate frequency. This front
    # end inverts the spectrum, so the upright copy is the one at the negative frequency.
    intermediate_frequencies = (-14.58e6u"Hz", -23.55e6u"Hz"),
    max_sample_amplitude = 3,   # selects the fast integer correlator
    approximate_year = 2019,
)

results = collect_data(data_channel)
```

If you consume the channels yourself, take from all of them in turn, e.g. with
`for (l1, l5) in zip(measurement_channels...)`. One task fills them all, so draining one
channel before the other blocks once the other's buffer is full.
