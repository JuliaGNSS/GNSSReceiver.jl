@testset "Per-GNSS PRN selection and signal-capability filtering" begin
    G = GNSSReceiver

    # L1 C/A and every Galileo signal broadcast on the whole constellation;
    # modernized GPS signals only on newer blocks.
    # The GPS restriction is a snapshot of today's constellation (`current_prns`), not an
    # ICD limit (`broadcasting_prns`).
    @test G.current_prns(GPSL1CA()) === nothing
    @test G.current_prns(GalileoE5aI()) === nothing
    @test G.current_prns(GalileoE5bI()) === nothing
    @test G.current_prns(GalileoE6B()) === nothing
    @test !isnothing(G.current_prns(GPSL5I()))
    @test issubset(G.current_prns(GPSL5I()), G.current_prns(GPSL2CM()))
    # L1C is on Block III only, a subset of the L5 satellites.
    @test G.current_prns(GPSL1C_D()) == G.current_prns(GPSL1C_P()) == G.GPS_L1C_PRNS
    @test issubset(G.GPS_L1C_PRNS, G.GPS_L5_PRNS)
    @test length(G.GPS_L1C_PRNS) < length(G.GPS_L5_PRNS) < length(G.GPS_L2C_PRNS)
    for signal in (GPSL1CA(), GPSL5I(), GPSL5Q(), GPSL2CM(), GPSL2CL(), GalileoE1B())
        @test G.broadcasting_prns(signal) === nothing
    end

    # B1C/B2a/B2b are BDS-3 MEO/IGSO signals, so they are restricted to the PRNs BDS-3
    # assigns those orbits (19-50) — its GEO satellites (59-62) and all of BDS-2 (below
    # 19) are excluded. B1I/B3I are on every BeiDou satellite ever flown, so unrestricted.
    for signal in (BeiDouB1C_D(), BeiDouB1C_P(), BeiDouB2aI(), BeiDouB2aQ(), BeiDouB2bI())
        @test G.broadcasting_prns(signal) == 19:50
        # Inside the PRNs the B2b ICD defines a ranging code for; outside them GNSSSignals
        # has an all-zero code column, which correlates to nothing.
        @test issubset(G.broadcasting_prns(signal), 6:58)
    end
    @test G.broadcasting_prns(BeiDouB1I()) === nothing
    @test G.broadcasting_prns(BeiDouB3I()) === nothing

    gps = [1, 4, 7, 8, 9, 11, 13, 17, 18, 19, 28, 30]
    gal = [3, 9, 11, 12, 24, 25, 31, 33]
    prns = (GPS = gps, Galileo = gal)

    # L1 C/A: no capability restriction ⇒ full GPS request, order preserved.
    @test G.search_prns(prns, GPSL1CA()) == gps
    # L5: request restricted to L5-capable PRNs (drops IIR/IIR-M PRNs 7,17,19).
    l5 = G.search_prns(prns, GPSL5I())
    @test l5 == [1, 4, 8, 9, 11, 13, 18, 28, 30]
    @test !any(in([7, 17, 19]), l5)
    # L2C (data signal L2CM) additionally keeps the IIR-M PRNs 7 and 17.
    l2c = G.search_prns(prns, GPSL2CM())
    @test l2c == [1, 4, 7, 8, 9, 11, 13, 17, 18, 28, 30]
    @test issubset(l5, l2c)
    # L1C keeps only the Block III PRNs 1, 4, 11, 13, 18 and 28.
    @test G.search_prns(prns, GPSL1C_D()) == [1, 4, 11, 13, 18, 28]
    @test G.search_prns(nothing, GPSL1C_P()) == G.GPS_L1C_PRNS
    @test G.search_prns((GPSL1C_D = [2, 4],), GPSL1C_D()) == [2, 4]
    # Galileo lists apply unchanged to both Galileo signals.
    @test G.search_prns(prns, GalileoE1B()) == gal
    @test G.search_prns(prns, GalileoE5aI()) == gal

    # A missing constellation falls back to the default range (filtered by capability).
    @test G.search_prns((GPS = gps,), GalileoE1B()) == collect(1:36)
    @test G.search_prns((Galileo = gal,), GPSL5I()) == G.GPS_L5_PRNS

    # `nothing` ⇒ constellation default, still capability-filtered.
    @test G.search_prns(nothing, GPSL1CA()) == collect(1:32)
    @test G.search_prns(nothing, GPSL5I()) == G.GPS_L5_PRNS

    # BeiDou's default is its whole 1:63 PRN space — a GPS-sized 1:32 default would
    # silently skip most of BDS-3 — and the BDS-3 signals narrow it to the MEO/IGSO PRNs.
    @test G.search_prns(nothing, BeiDouB1I()) == collect(1:63)
    @test G.search_prns(nothing, BeiDouB2aI()) == collect(19:50)
    @test G.search_prns((BeiDou = [3, 20, 60],), BeiDouB1I()) == [3, 20, 60]
    # 3 is BDS-2 and 60 is a BDS-3 GEO; neither carries B1C.
    @test G.search_prns((BeiDou = [3, 20, 60],), BeiDouB1C_D()) == [20]

    # Backwards compatible: a plain collection applies to every signal.
    @test G.search_prns([1, 8, 30, 7], GPSL5I()) == [1, 8, 30]  # 7 is not L5-capable
    @test G.search_prns([1, 8, 30, 7], GPSL1CA()) == [1, 8, 30, 7]

    # `Dict` form is accepted too.
    @test G.search_prns(Dict(:GPS => gps, :Galileo => gal), GalileoE1B()) == gal

    # A list for the signal itself wins over its constellation's and is searched as given,
    # free of the GPS snapshot: the way to reach a PRN that carried L5 at capture time.
    @test G.search_prns((GPS = gps, GPSL5I = [7, 19, 1]), GPSL5I()) == [7, 19, 1]
    @test G.search_prns((GPS = gps, GPSL5I = [7, 19, 1]), GPSL1CA()) == gps
    @test G.search_prns((GPS = gps, GPSL5I = [7, 19, 1]), GPSL2CM()) == l2c
    @test G.search_prns((GPSL1CA = [2, 5],), GPSL1CA()) == [2, 5]
    @test G.search_prns((GPSL1CA = [2, 5],), GPSL5I()) == G.GPS_L5_PRNS
    @test G.search_prns(Dict(:GPSL2CM => [7, 2]), GPSL2CM()) == [7, 2]
    @test G.search_prns((GPSL5I = Int[],), GPSL5I()) == Int[]

    # A `CombinedSignal` is keyed by its group key (the pilot's id) or its data component's.
    l5 = G.CombinedSignal(GPSL5Q(), GPSL5I())
    @test G.signal_prn_keys(l5) == [:GPSL5Q, :GPSL5I]
    @test G.signal_prn_keys(GPSL1CA()) == [:GPSL1CA]
    @test G.search_prns((GPSL5Q = [2, 7],), l5) == [2, 7]
    @test G.search_prns((GPSL5I = [2, 7],), l5) == [2, 7]
    @test G.search_prns((GPS = [2, 7, 8],), l5) == [8]
    @test_throws ArgumentError G.search_prns((GPSL5Q = [2], GPSL5I = [7]), l5)

    # The ICD limit on BeiDou's BDS-3 signals holds for a signal's own list too.
    @test G.search_prns((BeiDouB1C_D = [3, 20, 60],), BeiDouB1C_D()) == [20]
    @test G.search_prns((BeiDouB2bI = 1:63,), BeiDouB2bI()) == collect(19:50)
    b1c = G.CombinedSignal(BeiDouB1C_P(), BeiDouB1C_D())
    @test G.search_prns((BeiDouB1C_P = [3, 20, 60],), b1c) == [20]

    # Keys naming no constellation or signal being received warn, and only those.
    signals = (GPSL1CA(), l5, GalileoE1B())
    @test_logs G.warn_unused_prn_keys(nothing, signals)
    @test_logs G.warn_unused_prn_keys(1:32, signals)
    @test_logs G.warn_unused_prn_keys(
        (GPS = gps, Galileo = gal, GPSL1CA = gps, GPSL5Q = [1], GPSL5I = [1], GalileoE1B = gal),
        signals,
    )
    @test_logs (:warn, r"ignored") G.warn_unused_prn_keys((GPS = gps, GPSL5 = [7]), signals)
    @test_logs (:warn, r"ignored") G.warn_unused_prn_keys(Dict(:BeiDou => 1:63), signals)
    # A String key, as read from a config file, is pointed at the Symbol it needs to be.
    string_keys = Dict("GPS" => gps)
    @test_logs (:warn, r"must be Symbols") G.warn_unused_prn_keys(string_keys, signals)
    plain = "prns keys that name no constellation or signal being received are ignored"
    @test_logs (:warn, plain) G.warn_unused_prn_keys((GPSL5 = [7],), signals)

    # A repeated PRN is searched once, whichever way it is given and whatever restricts it.
    @test G.search_prns([7, 1, 7, 1], GPSL1CA()) == [7, 1]
    @test G.search_prns((GPS = [7, 1, 7],), GPSL1CA()) == [7, 1]
    @test G.search_prns((GPS = [8, 1, 8],), GPSL5I()) == [8, 1]
    @test G.search_prns((GPSL5I = [7, 1, 7],), GPSL5I()) == [7, 1]
    @test G.search_prns((Galileo = 3:5, GalileoE1B = [4, 4]), GalileoE1B()) == [4]
    @test G.search_prns((BeiDouB1C_D = [20, 3, 20],), BeiDouB1C_D()) == [20]
    @test G.search_prns(Dict(:BeiDou => [5, 5]), BeiDouB1I()) == [5]
end
