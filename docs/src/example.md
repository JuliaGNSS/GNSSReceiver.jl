# Worked Example (Real Data)

This page runs the **complete receiver pipeline on a real GNSS recording** and computes an
actual position fix. Every code block below is executed when the documentation is built,
so the numbers and plots you see were produced by GNSSReceiver.jl on live data — not
hand-written.

The recording is the public [ION SDR sample
data](https://sdr.ion.org/api-sample-data.html): 8-bit unsigned offset-binary I/Q at
2.048 MS/s, GPS L1, captured on 2017-09-10 in Oegstgeest, NL. It is the same signal used
by the package's integration test.

## Download the recording

We only need the first ~47 seconds to acquire the satellites and decode enough of the
navigation message for a fix, so we fetch a prefix of the file with an HTTP range request
(≈ 193 MB) rather than the full 60-second, ~246 MB recording.

```@example iondata
using Downloads

url = "https://sdr.ion.org/RTL_SDR/RTLSDR_Bands-L1.uint8"
file = joinpath(tempdir(), "RTLSDR_Bands-L1_prefix.uint8")
nbytes = 193_000_000

if !isfile(file) || filesize(file) < nbytes
    Downloads.download(url, file; headers = ["Range" => "bytes=0-$(nbytes - 1)"])
end
filesize(file)
```

## Run the receiver

Reading the raw offset-binary file, running the pipeline and collecting the results is
three calls — [`read_uint8_iq_file`](@ref), [`receive`](@ref) and [`collect_data`](@ref):

```@example iondata
using GNSSReceiver, GNSSSignals, Unitful

sampling_freq = 2.048e6u"Hz"
signal = GPSL1CA()
num_samples = Int(upreferred(sampling_freq * 4u"ms"))   # 4 ms chunks

sample_channel =
    read_uint8_iq_file(file, num_samples; center = 127.5, type = ComplexF32)

data_channel = receive(
    sample_channel,
    signal,
    sampling_freq;
    approximate_year = 2017,   # resolves the GPS week-number rollover for old data
)

results = collect_data(data_channel)
length(results)   # one snapshot per `pvt_update_interval`, plus the final state
```

!!! note "Reading the raw offset-binary file"
    The raw file stores each I and Q value as an 8-bit **unsigned** byte (`0…255`) in
    *offset-binary* form: the zero-signal level sits at the middle of the range, `128`,
    rather than at `0`. So a byte of `128` means ≈ zero amplitude, `255` means maximum
    positive and `0` means maximum negative.

    [`read_uint8_iq_file`](@ref) turns that into normal signed baseband samples by
    **recentring** — subtracting `center` from every byte. Reading as `ComplexF32` with
    `center = 127.5` recentres exactly on midscale and produces float baseband samples, so
    [`receive`](@ref)'s default `CPUDownconvertAndCorrelator(; threaded = true)` processes them with
    no extra configuration.

`results` is a `Vector` of [`ReceiverDataOfInterest`](@ref
GNSSReceiver.ReceiverDataOfInterest) snapshots. The last one is the final state of the
receiver:

```@example iondata
final = last(results)
final.runtime
```

## Carrier-to-noise ratio per satellite

The estimated CN0 of every tracked satellite — this is the same information the live GUI
shows as a bar chart:

`sat_data` is a `Dictionaries.Dictionary` keyed by `(signal_id, prn)`, so iterate it with
`pairs`:

```@example iondata
using UnicodePlots

labels = String[]
cn0s = Float64[]
for ((signal_id, prn), sd) in pairs(final.sat_data)
    push!(labels, string(signal_id, " ", prn))
    push!(cn0s, ustrip(sd.cn0))
end

barplot(
    labels,
    round.(cn0s; digits = 1);
    xlabel = "CN0 [dBHz]",
    ylabel = "Satellite",
    title = "Carrier-to-Noise-Density Ratio",
)
```

## The position fix

Ephemeris decoding takes about half a minute, so the first PVT solution appears roughly
35 seconds into the recording. A snapshot has a `pvt` only if its chunk produced a new
solution, which the very last one usually did not. So here is the last fix:

```@example iondata
using PositionVelocityTime: get_lla

last_fix = results[findlast(snapshot -> !isnothing(snapshot.pvt), results)]
pvt = last_fix.pvt
lla = get_lla(pvt)

println("Time (TAI):        ", pvt.time)
println("Latitude:          ", lla.lat)
println("Longitude:         ", lla.lon)
println("Altitude:          ", round(lla.alt; digits = 1), " m")
println("Satellites in fix: ", length(pvt.observations))
println("Position DOP:      ", round(pvt.dop.PDOP; digits = 2))
```

The recording was made at roughly **52.177° N, 4.490° E** in Oegstgeest, Netherlands —
which is exactly what the receiver reports. You can drop those coordinates straight into a
map:

```@example iondata
println("https://www.google.com/maps/search/$(ustrip(lla.lat)),$(ustrip(lla.lon))")
```

## There's more in each snapshot

The summary is compact, but the PVT solution it carries is the full
`PositionVelocityTime.PVTSolution`, so a lot more is available from the same snapshot
without any extra work:

```@example iondata
println("Velocity (ECEF):     ", round.(pvt.velocity; digits = 2), " m/s")
println("Clock drift:         ", pvt.clock_drift)
println("GDOP / HDOP / VDOP:  ", round(pvt.dop.GDOP; digits = 2), " / ",
        round(pvt.dop.HDOP; digits = 2), " / ", round(pvt.dop.VDOP; digits = 2))
# `sat_data` is keyed by (signal_id, prn):
some_key = first(keys(final.sat_data))
println("Prompt ($some_key):  ", final.sat_data[some_key].prompt)
```

If you need a quantity that the summary does **not** carry at all — the raw carrier
Doppler, code phase or carrier phase of the tracking loops, or the decoded navigation data
— you can have [`receive`](@ref) emit a payload of your own. See
[Custom Receiver Output](@ref).

## Watch it live in the terminal

To watch this unfold live instead of post-processing it, hand the data channel to the
live [Graphical User Interface](@ref) instead of [`collect_data`](@ref). Using the same
`file` and settings as above:

```julia
using GNSSReceiver, GNSSSignals, Unitful

sampling_frequency = 2.048e6u"Hz"
num_samples = Int(upreferred(sampling_frequency * 4u"ms"))

# `sampling_frequency` paces the file replay to real time, so the dashboard updates at the
# speed the signal was recorded instead of flashing past and closing immediately.
sample_channel = read_uint8_iq_file(
    file,
    num_samples;
    center = 127.5,
    type = ComplexF32,
    sampling_frequency,
)
data_channel = receive(
    sample_channel, GPSL1CA(), sampling_frequency; approximate_year = 2017)

# Opens the interactive dashboard (CN0 bars, sky plot, PVT, map). Press `q` to quit.
GNSSReceiver.gui(get_gui_data_channel(data_channel))
```

This block is not run when the docs are built because the dashboard takes over the
terminal. Run it in a real terminal — ideally with an interactive thread
(`julia -t auto,1`) so the render loop is never starved. With `sampling_frequency` set the
replay runs at real time, so the fix appears after the receiver has decoded enough of the
navigation message (~35 s in), and the final frame stays on screen until you press `q`.
