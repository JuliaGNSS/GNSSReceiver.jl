# Hardware Correlator

```@meta
CurrentModule = GNSSReceiver
```

With a hardware correlator, the downconversion and correlation of every tracked
satellite run on an FPGA, and the receiver splits into two processes:

- the **loop process** sits next to the device, reads every correlator record,
  closes the carrier and code loops and writes the NCO commands back within a
  millisecond — allocation-free and GC-free, so nothing can make it miss that
  deadline. It is built on
  [HardwareLoopCore.jl](https://github.com/JuliaGNSS/HardwareLoopCore.jl) and is
  typically a trimmed executable (`juliac --trim=safe`);
- **this receiver** keeps everything that may allocate: acquisition on the raw
  samples, the lock detectors, decoding and the PVT solution.

The two share one
[HardwareLoopProtocol.jl](https://github.com/JuliaGNSS/HardwareLoopProtocol.jl)
segment, a file under `/dev/shm`: the receiver sends arm and release commands,
the loop process publishes per hardware channel the integrations, the
navigation bits and the loop states (Dopplers, code phase, carrier phase and
sync state at an NCO update boundary common to all channels), and in its signal
table the carrier Doppler pull-in range of its tracking loop for each signal.

```julia
using GNSSReceiver, GNSSSignals, Unitful
using GNSSM2SDR: sample_index_offset    # the LiteX-M2SDR's driver package

loop = HardwareLoop("/dev/shm/gnss-loop-m2sdr0"; spawn = `gnss_loop --csr=… --rf-input=2`)
data = receive(loop, raw_channel, GPSL1CA(), 4e6u"Hz";
               sample_index_offset = () -> sample_index_offset(raw_channel))
for d in data
    isnothing(d.pvt.time) || println(d.pvt.position)
end
```

`raw_channel` is the device's raw sample stream (a `SignalChannel` of one
antenna). The receiver acquires on it and arms each detected satellite with the
code phase it had at the *device* sample the acquisition window started at,
which is why it needs `sample_index_offset`: the device's sample index of the
stream's first sample. A device driver that tags its raw stream (the
LiteX-M2SDR's does) knows it exactly; the stream must then keep host sample `k`
at device sample `sample_index_offset + k`, e.g. by filling a lost buffer with zeros.

The satellites are correlated on the band table's first band, which names the
RF input, the device and the sampling frequency. The loop process hands the
correlator outputs over on the software correlator's scale, so the prompts the
receiver reads need no device-specific scaling.

The output is the same [`ReceiverDataOfInterest`](@ref) as the software
receiver's, so [`get_gui_data_channel`](@ref), [`save_data`](@ref) and the
dashboard work unchanged.

## What happens per chunk

1. **Acquisition** runs on the CPU in a task of its own, every `acquire_every`,
   for the PRNs not tracked yet, so the events keep draining while it searches.
   Its Doppler span (`acquisition_doppler_coverage`, 20 kHz) is wider than the
   software receiver's because a hardware front end's oscillator offset adds to
   the satellites' Doppler; its Doppler bin is half the pull-in range the loop
   process publishes for the signal, as the software receiver sizes it from its
   own tracking loop's.
   The search fills the default threadpool for seconds, so start Julia with an
   interactive thread for the chunk loop (`julia -t auto,1`), which then keeps
   up with the raw stream while it searches — and one more if the raw stream's
   reader holds one of its own (GNSSM2SDR's does: `julia -t auto,2`).
   `close(loop)` waits for a search still in flight.
2. **Events**: each satellite's integrations feed its lock detectors one by one,
   each with the C/N₀ the loop published with it and for the device time it
   covered — not on the arrival of raw chunks, which comes in bursts whenever
   this process has been held up, so a burst is judged as the integrations it
   holds. The carrier lock detector judges the phase-lock indicator of the
   carrier loop's staging, recomputed here on the published prompts, as the
   wire carries the prompts but not the loop's verdict. Its bits are queued with
   the device sample they completed at; its loop states are kept.
3. **Lock**: a satellite whose detectors lose it, or whose records stop for a
   second, is released and reacquired later — keeping what it decoded, so only
   its sync and time of week start over. One hardware channel per band is
   the loop's noise reference, which every C/N₀ is measured against.
4. **Navigation**: every `pvt_update_interval` the decoders are brought up to an
   NCO update boundary B that every channel has passed — every bit that
   completed by B has then been published — and the PVT is solved from the loop
   states at B, so all code phases refer to one reception instant.

## Limitations

- One band, one antenna, plain (non-combined) signals of one type for now, and
  scalar tracking: the receiver does not read the solution a loop process
  running vector tracking publishes on its nav ring yet.
- The loop's correlator layout is the default correlator bank's for each signal.
- No carrier phase: the receiver does not read the accumulated carrier phase
  the loop publishes with each loop state, nor its vector-tracking correction,
  so there is no carrier-phase measurement (and no RINEX output) yet.

## API

```@docs
HardwareLoop
receive(::HardwareLoop, ::SignalChannel, ::Any, ::Any)
```
