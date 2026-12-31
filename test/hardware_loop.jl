# The receiver's handle on a hardware correlator's loop process, against a
# HardwareLoopProtocol segment whose loop side the tests play themselves.

using HardwareLoopCore
using HardwareLoopProtocol: create_segment, SegmentConfig, loop_heartbeat!
import HardwareLoopProtocol as HLP

# A segment whose loop side has just beaten, and the receiver's handle on it: for
# the tests of the receiver's own bookkeeping, which command a loop that never
# answers unless the test answers for it.
function with_test_loop(f; num_channels = 4, fs = 2.048e6, event_capacity = 1 << 10, command_capacity = 256)
    path = joinpath(mktempdir(), "gnss-loop-unit")
    dev = SimulatedDevice(GPSL1CA(); sampling_frequency_hz = fs, num_channels)
    seg = create_segment(path, SegmentConfig(;
        channel_count = num_channels,
        bands = driver_capabilities(dev).bands,
        signals = signal_table_entries((GPSL1CA(),)),
        event_capacity,
        command_capacity,
    ))
    loop_heartbeat!(seg)
    loop = HardwareLoop(path)
    try
        f(loop, seg)
    finally
        close(loop)
        close(seg)
    end
end

# Every command on the segment's command ring, as (tag, body) of type `T`, consumed.
function take_commands!(seg, ::Type{T}) where {T}
    ring = HLP.command_ring(seg)
    commands = Tuple{HLP.CommandTag,T}[]
    while true
        status, view, _ = HLP.peek!(ring, HLP.CommandTag)
        status === :empty && return commands
        push!(commands, (view.tag, HLP.payload(T, ring, view)))
        HLP.commit!(ring, view)
    end
end

@testset "hardware loop: attaching releases every channel" begin
    with_test_loop(; num_channels = 3) do loop, seg
        @test loop.num_channels == 3
        @test GNSSReceiver.is_alive(loop)
        released = take_commands!(seg, HLP.ReleaseCommand)
        @test [tag.kind for (tag, _) in released] == fill(HLP.COMMAND_RELEASE, 3)
        @test [Int(tag.channel) for (tag, _) in released] == 1:3
        # Numbered from one, as the acknowledging status events echo them.
        @test [Int(tag.sequence) for (tag, _) in released] == 1:3
    end
end

@testset "hardware loop: an arm carries the loop's correlator layout" begin
    with_test_loop() do loop, seg
        take_commands!(seg, HLP.ReleaseCommand)
        fs = 2.048e6
        cmd = GNSSReceiver.arm_command(GPSL1CA(), 7; carrier_doppler = 1540.0Hz, code_phase = 512.25,
                                       application_sample_index = 4096, sampling_frequency_hz = fs)
        seq = GNSSReceiver.send_command!(loop, HLP.COMMAND_ARM, 2, cmd)
        (tag, arm) = only(take_commands!(seg, HLP.ArmCommand))
        @test tag.channel == 2 && tag.sequence == seq
        @test arm.prn == 7 && arm.band == 1 && arm.signal_index == 1
        @test Symbol(arm.signal) == Symbol(arm.group_key) == :GPSL1CA
        @test arm.carrier_doppler_hz == 1540.0
        @test arm.code_doppler_hz ≈ 1.0                  # 1540 Hz / 1540
        @test arm.code_phase_chips == 512.25
        @test arm.application_sample_index == 4096
        # Early, prompt and late, half a chip apart: the default correlator bank's.
        offsets, num = GNSSReceiver.hardware_correlator_sample_offsets(GPSL1CA(), fs, NumAnts(1))
        @test arm.num_correlators == num == 3
        @test arm.correlator_sample_offsets == offsets
    end
end

@testset "hardware loop: a full command ring drops the command" begin
    with_test_loop(; num_channels = 2, command_capacity = 4) do loop, seg
        # The two releases of the attach are still on the ring: two more fit.
        @test GNSSReceiver.send_command!(loop, HLP.COMMAND_RELEASE, 1, HLP.ReleaseCommand()) != 0
        @test GNSSReceiver.send_command!(loop, HLP.COMMAND_RELEASE, 2, HLP.ReleaseCommand()) != 0
        @test GNSSReceiver.send_command!(loop, HLP.COMMAND_RELEASE, 1, HLP.ReleaseCommand()) == 0
        @test loop.commands_dropped == 1
    end
end

@testset "hardware loop: events are drained channel by channel, lost history reported" begin
    with_test_loop(; num_channels = 2, event_capacity = 4) do loop, seg
        status!(ch, sequence) = HLP.publish!(HLP.event_ring(seg, ch), HLP.EventTag(HLP.EVENT_STATUS, ch, 0),
                                             HLP.StatusEvent(HLP.STATUS_ARMED, HLP.REJECT_NONE, 0, sequence))
        status!(2, 21)
        status!(1, 11)
        status!(1, 12)
        seen = Tuple{Int,Int}[]
        GNSSReceiver.drain_events!(loop) do ch, tag, ring, view
            push!(seen, (ch, Int(HLP.payload(HLP.StatusEvent, ring, view).sequence)))
        end
        @test seen == [(1, 11), (1, 12), (2, 21)]
        @test loop.events == 3 && loop.lost_events == 0

        # Six events on a ring of four: the two oldest are overwritten.
        foreach(k -> status!(1, k), 1:6)
        lost_on = Int[]
        seen = Int[]
        GNSSReceiver.drain_events!(loop; on_lost = ch -> push!(lost_on, ch)) do ch, tag, ring, view
            push!(seen, Int(HLP.payload(HLP.StatusEvent, ring, view).sequence))
        end
        @test lost_on == [1]
        @test loop.lost_events == 2
        @test seen == 3:6
    end
end

@testset "hardware loop: the pull-in range comes from the signal table" begin
    with_test_loop() do loop, _
        @test GNSSReceiver.carrier_doppler_pull_in_range(loop, GPSL1CA()) ==
              only(signal_table_entries((GPSL1CA(),))).carrier_doppler_pull_in_range_hz * Hz
        @test_throws ArgumentError GNSSReceiver.carrier_doppler_pull_in_range(loop, GalileoE1B())
    end
end

@testset "hardware loop: closing an attached loop releases its channels" begin
    with_test_loop(; num_channels = 2) do loop, seg
        take_commands!(seg, HLP.ReleaseCommand)
        close(loop)
        @test !loop.segment.open
        @test !GNSSReceiver.is_alive(loop)
        # Read through a fresh handle on the same file: the receiver's is unmapped.
        seg2 = HLP.attach_segment(loop.path)
        try
            @test [Int(tag.channel) for (tag, _) in take_commands!(seg2, HLP.ReleaseCommand)] == 1:2
        finally
            close(seg2)
        end
    end
end
