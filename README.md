# GNSSReceiver

[![Stable](https://img.shields.io/badge/docs-stable-blue.svg)](https://JuliaGNSS.github.io/GNSSReceiver.jl/stable)
[![Dev](https://img.shields.io/badge/docs-dev-blue.svg)](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev)

A software-defined GNSS receiver in pure Julia: it acquires, tracks, decodes and computes
a position/velocity/time (PVT) solution from GNSS signal samples — streamed live from a
SoapySDR device or replayed from a file.

📖 **[Read the documentation](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev)** for a
guided introduction, the full list of acquisition/tracking parameters, and a worked
example that computes a real position fix from a public recording.

![Exemplary output](media/output.png)

## Installation

```julia
julia> ]
pkg> add GNSSReceiver
```

## Usage

See the **[documentation](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev)** for usage —
all examples there are run automatically when the docs are built, so they stay in sync
with the code. Multiple constellations that share one RF band and sample stream (e.g.
`receive(measurement_channel, (GPSL1CA(), GalileoE1B()), sampling_freq)`) are fused into a
single multi-GNSS PVT solution:

- [Getting Started](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev/getting_started/) —
  receive live from an SDR or replay from a file.
- [Acquisition & Tracking Parameters](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev/parameters/)
  — every knob you can set (coherent integration length, lock thresholds, …).
- [Worked Example (Real Data)](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev/example/) —
  a complete position fix computed from a public recording.
- [Custom Receiver Output](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev/custom_output/)
  — emit your own per-chunk data.
- [RINEX Output](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev/rinex/) — stream RINEX 3.05
  observation and navigation files while receiving (`write_rinex = true`), for
  post-processing in RTKLIB, gLAB or any other GNSS toolchain.
- [Graphical User Interface](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev/gui/) — the
  live terminal GUI.
- [Hardware Correlator](https://JuliaGNSS.github.io/GNSSReceiver.jl/dev/hardware_correlator/)
  — track on an FPGA, with the loops closed in a separate allocation-free process
  (e.g. the LiteX-M2SDR through [GNSSM2SDR.jl](https://github.com/JuliaGNSS/GNSSM2SDR.jl)).
