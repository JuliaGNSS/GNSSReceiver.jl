# The per-satellite bookkeeping of the hardware path: decoding across breaks in
# the bit stream and judging the lock detectors integration by integration.

@testset "hardware satellite: bits are decoded in order across a break" begin
    signal = GPSL1CA()
    sat = GNSSReceiver.HardwareSat(signal, 7, 1, UInt64(1), 30.0dBHz, 0.0)
    for k = 1:10
        push!(sat.bit_samples, 1000k)
        push!(sat.bit_values, isodd(k) ? 1.0f0 : -1.0f0)
    end
    GNSSReceiver.push_bit_break!(sat, 10_000)
    for k = 11:15
        push!(sat.bit_samples, 1000k)
        push!(sat.bit_values, 1.0f0)
    end
    # Up to the break and three bits past it: the rest stays queued.
    GNSSReceiver.decode_until!(sat, 13_000)
    @test sat.bit_samples == [14_000, 15_000]
    @test all(!isnan, sat.bit_values)
    # The decoder saw no sync in this noise, and starts over at the break.
    @test isnothing(sat.state.decoder.num_bits_since_time_reference)
end

@testset "hardware satellite: a burst of records is judged record by record" begin
    signal = GPSL1CA()
    fs = 4e6u"Hz"
    prompt = complex(1.0, 0.1)                    # phase-locked
    function settled_sat()
        sat = GNSSReceiver.HardwareSat(signal, 7, 1, UInt64(1), 30.0dBHz, 0.0)
        sat.confirmed = true
        # 3 s of 1 ms records at 33 dB-Hz, one lock update each: past the pull-in
        # stage, so 200 ms out of lock loses the satellite.
        for _ = 1:3000
            GNSSReceiver.push_record!(sat, prompt, 4000, 33.0)
            GNSSReceiver.update_lock!(sat, fs)
        end
        @test GNSSReceiver.has_pulled_in(sat.state.code_lock_detector)
        @test GNSSReceiver.is_in_lock(sat.state.carrier_lock_detector)
        sat
    end
    # 300 ms of records, as a chunk drains them after this process was held up:
    # all at 33 dB-Hz but the last, at 29.
    burst = [(prompt, 4000, k == 300 ? 29.0 : 33.0) for k = 1:300]

    batched = settled_sat()
    foreach(r -> GNSSReceiver.push_record!(batched, r...), burst)
    GNSSReceiver.update_lock!(batched, fs)
    # One weak record is 1 ms out of lock, not the burst's 300 ms.
    @test GNSSReceiver.is_in_lock(batched.state)

    one_by_one = settled_sat()
    for r in burst
        GNSSReceiver.push_record!(one_by_one, r...)
        GNSSReceiver.update_lock!(one_by_one, fs)
    end
    @test batched.state.code_lock_detector === one_by_one.state.code_lock_detector
    @test batched.state.carrier_lock_detector === one_by_one.state.carrier_lock_detector
    @test batched.phase_lock === one_by_one.phase_lock
    @test batched.state.time_in_lock ≈ one_by_one.state.time_in_lock
    @test isempty(batched.prompts) && isempty(batched.record_cn0s) && isempty(batched.record_samples) &&
          isempty(batched.record_code_periods)

    # A record without a C/N₀ (the noise reference not measured yet) carries the
    # latest one rather than reading as no signal.
    GNSSReceiver.push_record!(batched, prompt, 4000, -Inf)
    @test only(batched.record_cn0s) == 29.0
end

@testset "hardware satellite: carrier lock follows the phase of the published prompts" begin
    signal = GPSL1CA()
    fs = 4e6u"Hz"
    sat = GNSSReceiver.HardwareSat(signal, 7, 1, UInt64(1), 30.0dBHz, 0.0)
    sat.confirmed = true
    for _ = 1:3000
        GNSSReceiver.push_record!(sat, complex(1.0, 0.1), 4000, 45.0)
        GNSSReceiver.update_lock!(sat, fs)
    end
    @test GNSSReceiver.is_in_lock(sat.state)
    # The same power, but the phase spun round: the code stays locked, the
    # carrier does not, once its consecutive allowance has run out.
    for k = 1:6000
        GNSSReceiver.push_record!(sat, cis(0.7k), 4000, 45.0)
        GNSSReceiver.update_lock!(sat, fs)
    end
    @test GNSSReceiver.is_in_lock(sat.state.code_lock_detector)
    @test !GNSSReceiver.is_in_lock(sat.state.carrier_lock_detector)
    @test !GNSSReceiver.is_in_lock(sat.state)
end
