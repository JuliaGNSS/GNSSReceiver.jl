# The file readers live in SignalChannels and are tested there. Here: that they are exported,
# and that `receive` works with them, also when they reuse their chunks.

@testset "File readers are exported and work" begin
    exported = names(GNSSReceiver)
    @test all(in(exported), (:read_files, :read_multiband_files, :read_uint8_iq_file))
    mktempdir() do dir
        samples = [complex(Int16(i), Int16(-i)) for i = 1:8]
        file = joinpath(dir, "iq16.dat")
        write(file, samples)
        expected = [reshape(samples[1:4], 4, 1), reshape(samples[5:8], 4, 1)]
        @test collect(read_files(file, 4; reuse_buffers = false)) == expected
        band1, band2 = read_multiband_files([file, file], 4; reuse_buffers = false)
        @test collect(zip(band1, band2)) == [(chunk, chunk) for chunk in expected]
        uint8_file = joinpath(dir, "iq.uint8")
        write(uint8_file, UInt8[128, 129, 0, 255])
        @test only(collect(read_uint8_iq_file(uint8_file, 2))) ==
              Complex{Int16}[0+1im; -128+127im;;]
    end
end

# One signal of PRN 1 in noise as `Complex{Int16}`, `num_samples × num_ants`, each antenna
# with its own phase and noise.
function simulate_antennas(rng, signal, sampling_freq, num_samples, num_ants)
    doppler = 1000.0Hz
    code = gen_code(num_samples, signal, 1, sampling_freq, get_chip_rate(signal), 123.0)
    carrier = cis.(2π .* (0:(num_samples-1)) .* ustrip(Unitful.NoUnits, doppler / sampling_freq))
    noise = randn(rng, ComplexF64, num_samples, num_ants)
    antennas = transpose(cis.(0.7 .* (0:(num_ants-1))))
    return Complex{Int16}.(round.(100 .* (0.3 .* code .* carrier .* antennas .+ noise)))
end

@testset "Receive with reused chunk buffers: $(length(signals)) band(s), $num_ants antenna(s)" for (
    signals,
    num_ants,
    sampling_freq,
) in (
    ((GPSL1CA(),), 1, 4e6Hz),
    ((GPSL1CA(),), 4, 4e6Hz),
    ((GPSL1CA(), GPSL5I()), 2, 20.46e6Hz),
)
    chunk_samples = Int(upreferred(sampling_freq * 1ms))
    num_chunks = 200
    rng = Random.Xoshiro(1234)
    mktempdir() do dir
        band_files = map(signals) do signal
            samples = simulate_antennas(
                rng,
                signal,
                sampling_freq,
                chunk_samples * num_chunks,
                num_ants,
            )
            map(1:num_ants) do antenna
                file = joinpath(dir, "$(get_signal_id(signal))_$antenna.dat")
                write(file, samples[:, antenna])
                file
            end
        end
        run(; reuse_buffers) = map(
            data -> (data.runtime, sort(collect(pairs(data.sat_data)); by = first)),
            collect_data(
                receive(
                    map(files -> read_files(files, chunk_samples; reuse_buffers), band_files),
                    map(tuple, signals),
                    sampling_freq;
                    num_ants = NumAnts(num_ants),
                    # Serial, so that two runs are identical to the last bit
                    downconvert_and_correlator = Tracking.Int16DownconvertAndCorrelator(;
                        max_sample_amplitude = 2^10,
                        threaded = false,
                    ),
                    prns = (GPS = [1],),
                    pvt_update_interval = 1ms,   # every chunk
                ),
            ),
        )
        expected = run(; reuse_buffers = false)
        @test length(expected) == num_chunks
        # Every band acquired and still tracks its satellite, so the samples matter.
        @test first.(last(last(expected))) == sort([(get_signal_id(s), 1) for s in signals])
        @test isequal(run(; reuse_buffers = true), expected)
    end
end

@testset "Multi-band receive from one recording" begin
    # L1 and L5 in one file, as alternating blocks of one chunk each
    sampling_freq = 20.46e6Hz
    signals = (GPSL1CA(), GPSL5I())
    num_samples = Int(upreferred(sampling_freq * 1ms))
    num_chunks = 100
    rng = Random.Xoshiro(1234)
    mktempdir() do dir
        file = joinpath(dir, "l1_l5.dat")
        bands = map(signals) do signal
            samples =
                simulate_antennas(rng, signal, sampling_freq, num_samples * num_chunks, 1)
            reshape(samples, num_samples, :)
        end
        open(file, "w") do io
            for i = 1:num_chunks, band in bands
                write(io, band[:, i])
            end
        end
        @testset "reuse_buffers = $reuse_buffers" for reuse_buffers in (false, true)
            channels = read_multiband_files(
                file,
                num_samples;
                num_bands = 2,
                unpack_samples! = (streams, chunks) ->
                    foreach(chunk -> read!(only(streams), chunk), chunks),
                reuse_buffers,
            )
            data = collect_data(
                receive(
                    channels,
                    map(tuple, signals),
                    sampling_freq;
                    max_sample_amplitude = 2^10,
                    prns = (GPS = [1],),
                    pvt_update_interval = 1ms,   # every chunk
                ),
            )
            @test length(data) == num_chunks
            @test Set(keys(last(data).sat_data)) ==
                  Set((get_signal_id(signal), 1) for signal in signals)
        end
    end
end
