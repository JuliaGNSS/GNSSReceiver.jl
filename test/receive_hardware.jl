# The hardware-correlator path end to end, without hardware: HardwareLoopCore's
# `SimulatedDevice` correlates the ION recording, its `LoopCore` closes the loops
# and publishes into a file-backed HardwareLoopProtocol segment, and
# `receive(::HardwareLoop, …)` acquires, decodes and solves the PVT from what
# the segment carries — the same two halves, and the same wire, a board uses.
#
# Note: included from runtests.jl after the ION integration test, which downloads
# the recording into the same scratch space.

# An acquisition result the receiver takes as a detection.
detected(signal, prn; fs = 2.048e6Hz) = Acquisition.AcquisitionResults(;
    signal,
    prn,
    sampling_frequency = fs,
    carrier_doppler = 1000.0Hz,
    code_phase = 100.0,
    cn0 = 45.0dBHz,
    noise_power = 1.0,
    peak_to_noise_ratio = 1e6,
    doppler_bins = -5000.0Hz:100.0Hz:5000.0Hz,
)

@testset "hardware receive: the ION recording through a simulated correlator" begin
    dat_file = joinpath(@get_scratch!("rtl_sdr_test_data"), "RTLSDR_Bands-L1.uint8")
    if !isfile(dat_file)
        @warn "ION recording not available; skipping the hardware-loop integration test"
        return
    end
    fs = 2.048e6
    chunk = 8192                       # 4 ms
    seconds = 45
    num_channels = 12
    path = joinpath(mktempdir(), "gnss-loop-test")
    dev = SimulatedDevice(GPSL1CA(); sampling_frequency_hz = fs, num_channels)
    seg = create_segment(path, SegmentConfig(;
        channel_count = num_channels,
        bands = driver_capabilities(dev).bands,
        signals = signal_table_entries((GPSL1CA(),)),
        event_capacity = 1 << 16,
    ))
    core = LoopCore(dev, (GPSL1CA(),), seg)
    loop_heartbeat!(seg)
    loop = HardwareLoop(path)
    @test loop.num_channels == num_channels

    raw = GNSSReceiver.SignalChannel{Complex{Int16},1}(chunk, 64)
    stop = Threads.Atomic{Bool}(false)
    producer = Threads.@spawn begin
        io = open(dat_file)
        bytes = Vector{UInt8}(undef, 2chunk)
        samples = Vector{ComplexF64}(undef, chunk)
        try
            for _ = 1:round(Int, seconds * fs / chunk)
                stop[] && break
                readbytes!(io, bytes) < 2chunk && break
                frame = Matrix{Complex{Int16}}(undef, chunk, 1)
                @inbounds for i = 1:chunk
                    frame[i, 1] = complex(Int16(bytes[2i-1]) - Int16(128), Int16(bytes[2i]) - Int16(128))
                    samples[i] = frame[i, 1]
                end
                # A search in flight takes wall time the recording does not:
                # on a board the samples arrive in real time and an arm hands
                # over from a window at most a search old. Hold the recording
                # while one runs, so the test does not depend on how fast this
                # machine searches.
                while (task = loop.acquisition; !isnothing(task) && !istaskdone(task))
                    sleep(0.001)
                end
                # The device first, then the receiver: like a board, whose
                # correlator sees a sample before the host's raw stream does.
                correlate_chunk!(dev, samples)
                service_pass!(core; wait_ms = 0)
                put!(raw, frame)
            end
        finally
            close(io)
            close(raw)
        end
    end
    data = receive(loop, raw, GPSL1CA(), fs * Hz; sample_index_offset = 0, approximate_year = 2017)
    fixes = PVTSolution[]
    tracked = Set{Int}()
    first_fix = nothing
    statuses = Set{Any}()
    for d in data
        foreach(((_, prn),) -> push!(tracked, prn), keys(d.sat_data))
        push!(statuses, d.pvt_status)
        # A solution only with a solve that produced it, never a repeated one.
        @test isnothing(d.pvt) == (d.pvt_status != PositionVelocityTime.solved)
        isnothing(d.pvt) || @test isempty(fixes) || d.pvt.time != last(fixes).time
        if !isnothing(d.pvt)
            push!(fixes, d.pvt)
            isnothing(first_fix) && (first_fix = d.runtime)
        end
    end
    stop[] = true
    wait(producer)
    close(loop)
    # `close` waited for the search in flight, so none outlives the loop.
    @test isnothing(loop.acquisition) || istaskdone(loop.acquisition)
    close(seg)

    @info "hardware loop" tracked = sort(collect(tracked)) fixes = length(fixes) first_fix commands = core.commands_handled lost = loop.lost_events
    @test length(tracked) >= 8
    @test !isempty(fixes)
    # Outputs without an update come too, between the solves.
    @test nothing in statuses
    # The software receiver's fix on this recording (ion_rtlsdr_integration.jl).
    expected = [3.9074087926e6, 3.0683836901e5, 5.0149608655e6]
    final = last(fixes)
    @test norm([final.position.x, final.position.y, final.position.z] - expected) < 15
    @test length(final.observations) >= 6
    @test loop.lost_events == 0
end

@testset "hardware receive: a satellite acquired again keeps what it decoded" begin
    with_test_loop() do loop, _
        signal = GPSL1CA()
        key = GNSSReceiver.signal_group_key(signal)
        fs = 2.048e6
        state = GNSSReceiver.HardwareReceiverState((signal,), NamedTuple(), nothing, loop.num_channels)
        arm!(prn) = GNSSReceiver._arm_acquired!(state, loop, ([detected(signal, prn)],), 0, fs)
        arm!(7)
        ch = findfirst(s -> !isnothing(s) && s.prn == 7, state.channels)
        sat = state.channels[ch]
        # Its ephemeris decoded, and the time of week.
        decoder = sat.state.decoder
        decoder = GNSSDecoderState(decoder;
            raw_data = GNSSDecoder.GPSLNAVData(decoder.raw_data; WN = 2391, sqrt_A = 5153.6, TOW = 345_600))
        st = sat.state
        sat.state = @set st.decoder = decoder

        GNSSReceiver._free_channel!(state, loop, ch)
        @test all(isnothing, state.channels)
        @test state.releases == 1
        @test haskey(state.decoders, (key, 7))

        arm!(7)
        again = state.channels[findfirst(!isnothing, state.channels)]
        @test again.prn == 7
        @test again.state.decoder.raw_data.WN == 2391
        @test again.state.decoder.raw_data.sqrt_A == 5153.6
        # Only the sync starts over: the time of week comes with the next subframe.
        @test isnothing(again.state.decoder.raw_data.TOW)
        @test isnothing(again.state.decoder.num_bits_since_time_reference)
        @test isempty(state.decoders)

        # A satellite never tracked before starts from scratch.
        arm!(9)
        fresh = state.channels[findfirst(s -> !isnothing(s) && s.prn == 9, state.channels)]
        @test isnothing(fresh.state.decoder.raw_data.WN)
    end
end

@testset "hardware receive: a noise reference the loop rejects later is armed again" begin
    with_test_loop() do loop, seg
        signal = GPSL1CA()
        state = GNSSReceiver.HardwareReceiverState((signal,), NamedTuple(), nothing, loop.num_channels)
        arm!() = GNSSReceiver._arm_noise_reference!(state, loop, 0, 2.048e6; noise_prn = 32)
        ch = loop.num_channels
        answer!(code, reason, sequence) = HLP.publish!(HLP.event_ring(seg, ch), HLP.EventTag(HLP.EVENT_STATUS, ch, 0),
                                                       HLP.StatusEvent(code, reason, 0, sequence))
        arm!()
        armed = state.noise_sequence
        @test state.noise_channel == ch && armed != 0

        answer!(HLP.STATUS_ARMED, HLP.REJECT_NONE, armed)
        GNSSReceiver._drain!(state, loop)
        @test state.noise_confirmed
        arm!()
        @test state.noise_sequence == armed            # confirmed: nothing to do

        # The loop re-arms the reference onto fresh decoys by itself, under the
        # receiver's sequence, and answers one the device could not commit with a
        # rejection, freeing the channel.
        answer!(HLP.STATUS_ARM_REJECTED, HLP.REJECT_DEVICE_ERROR, armed)
        Base.CoreLogging.with_logger(Base.CoreLogging.NullLogger()) do
            GNSSReceiver._drain!(state, loop)
        end
        @test !state.noise_confirmed
        arm!()
        @test state.noise_sequence > armed
    end
end

@testset "hardware receive: a loop process that stops beating fails the consumers" begin
    with_test_loop() do loop, _
        chunk = 2048                              # 1 ms
        raw = GNSSReceiver.SignalChannel{Complex{Int16},1}(chunk, 2000)
        foreach(_ -> put!(raw, zeros(Complex{Int16}, chunk, 1)), 1:1500)
        close(raw)
        # The loop side beat once, when the segment was made; let it go stale.
        sleep(0.6)
        Base.CoreLogging.with_logger(Base.CoreLogging.NullLogger()) do
            data = receive(loop, raw, GPSL1CA(), 2.048e6Hz; sample_index_offset = 0, prns = [1])
            # Not a quiet end of the stream: the consumers see why.
            @test_throws "stopped beating" foreach(identity, data)
        end
    end
end

@testset "hardware receive: a burst of samples does not time out the loop" begin
    # Two channels: the satellite's and the noise reference's, so no search runs.
    with_test_loop(; num_channels = 2) do loop, seg
        signal = GPSL1CA()
        fs = 2.048e6
        state = GNSSReceiver.HardwareReceiverState((signal,), NamedTuple(), nothing, loop.num_channels)
        t0 = time()
        GNSSReceiver._arm_acquired!(state, loop, ([detected(signal, 7)],), 0, fs; now = t0)
        sat = state.channels[1]
        chunk = zeros(Complex{Int16}, 2048, 1)        # 1 ms
        process!(now) = GNSSReceiver.process_hardware_chunk!(state, loop, chunk, fs * Hz, 0;
            acquire_every = 10u"s", pvt_update_interval = 100ms, time_in_lock_before_calculating_pvt = 2u"s",
            code_lock_cn0_threshold = GNSSReceiver.DEFAULT_CODE_LOCK_CN0_THRESHOLD,
            enable_ionospheric_correction = true, enable_tropospheric_correction = true, approximate_year = 2026,
            noise_prn = 32, now)
        function burst!(seconds, now)
            for _ = 1:round(Int, seconds * 1000)
                loop_heartbeat!(seg)
                process!(now)
            end
        end

        # 2.5 s of samples in a burst, as the raw stream's backlog arrives after
        # this process was held up: the loop has had no time to confirm the arm.
        burst!(2.5, t0 + 0.1)
        @test state.runtime > 2u"s"
        @test state.channels[1] === sat

        # Confirmed, then another burst without a record in between.
        HLP.publish!(HLP.event_ring(seg, 1), HLP.EventTag(HLP.EVENT_STATUS, 1, 0; prn = 7),
                     HLP.StatusEvent(HLP.STATUS_ARMED, HLP.REJECT_NONE, 0, sat.arm_sequence))
        process!(t0 + 0.2)
        @test sat.confirmed
        burst!(2.5, t0 + 0.3)
        @test state.channels[1] === sat

        # Only when its records have really stopped for a second is it let go.
        process!(t0 + 1.3)
        @test isnothing(state.channels[1])

        # And an arm the loop really leaves unconfirmed is given up after 2 s.
        GNSSReceiver._arm_acquired!(state, loop, ([detected(signal, 9)],), 0, fs; now = t0 + 2.0)
        process!(t0 + 3.9)
        @test state.channels[1].prn == 9
        process!(t0 + 4.1)
        @test isnothing(state.channels[1])
        @test haskey(state.decoders, (GNSSReceiver.signal_group_key(signal), 9))
    end
end

@testset "hardware receive: an output the consumers are behind on is dropped" begin
    ch = Channel{Int}(2)
    @test GNSSReceiver._offer!(ch, 1) && GNSSReceiver._offer!(ch, 2)
    @test !GNSSReceiver._offer!(ch, 3)             # full: dropped, not blocked
    @test take!(ch) == 1 && GNSSReceiver._offer!(ch, 4)
    @test collect(Iterators.take(ch, 2)) == [2, 4]
    close(ch)
    @test_throws InvalidStateException GNSSReceiver._offer!(ch, 5)
end
