# One primary code period: the reference integration time the CN0 threshold is anchored
# to, so a record of this length is credited exactly `cn0_threshold` (no relaxation).
const REFERENCE_T = 1u"ms"

# Absolute timings (80 ms warm-up, a single 200 ms allowance) in place of the detectors'
# evidence counts in code periods, reproduced by passing the equivalent code-period counts —
# so a test can assert that they fail where the code-period counts hold.
absolute_code_kwargs(code_period) = (
    warm_up_code_periods = round(Int, ustrip(u"s", 80u"ms") / ustrip(u"s", code_period)),
    out_of_lock_code_periods = round(Int, ustrip(u"s", 200u"ms") / ustrip(u"s", code_period)),
    # A single unstaged allowance: no pull-in credit at all.
    pull_in_time = 0u"ms",
    confirm_code_periods = 0,
    pull_in_out_of_lock_time = 200u"ms",
)

# ---------------------------------------------------------------------------------------
# LockTimer — the staging shared by both detectors
# ---------------------------------------------------------------------------------------

@testset "LockTimer accumulates nothing during the warm-up" begin
    timer = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 80,
    )
    for _ = 1:20
        timer = GNSSReceiver.update(timer, true, 4u"ms")
    end
    # Exactly 80 ms of signal has passed, all of it warm-up.
    @test timer.elapsed ≈ 80u"ms"
    @test timer.out_of_lock_time == 0u"s"
    @test GNSSReceiver.is_in_lock(timer)

    # The very next chunk is past the warm-up and does count.
    timer = GNSSReceiver.update(timer, true, 4u"ms")
    @test timer.out_of_lock_time ≈ 4u"ms"
end

@testset "LockTimer tolerates more while pulling in than in steady state" begin
    timer = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        out_of_lock_code_periods = 200,
        pull_in_out_of_lock_time = 600u"ms",
        pull_in_time = 800u"ms",
    )
    @test !timer.pulled_in
    # 400 ms of continuous out-of-lock evidence — twice the steady-state threshold — is
    # still tolerated, because the handover has not finished.
    for _ = 1:100
        timer = GNSSReceiver.update(timer, true, 4u"ms")
    end
    @test timer.out_of_lock_time ≈ 400u"ms"
    @test !timer.pulled_in
    @test GNSSReceiver.is_in_lock(timer)
    @test GNSSReceiver.current_out_of_lock_time_threshold(timer) ≈ 600u"ms"

    # Past the pull-in threshold it is lost: 600 ms accumulated.
    for _ = 1:50
        timer = GNSSReceiver.update(timer, true, 4u"ms")
    end
    @test timer.out_of_lock_time >= 600u"ms"
    @test !GNSSReceiver.is_in_lock(timer)
end

@testset "LockTimer's pull-in stage can never be stricter than steady state" begin
    # The floor is applied in the constructor body, not in the keyword default, so it binds
    # for a caller that passes the keyword too. Otherwise `pulled_in` latching would *loosen*
    # the detector: a freshly acquired satellite would be held to the tighter allowance of
    # the two and a converged one to the looser, which is the staging inverted.
    inverted = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        out_of_lock_code_periods = 200,
        pull_in_out_of_lock_time = 50u"ms",
    )
    @test inverted.pull_in_out_of_lock_time_threshold ≈ 200u"ms"
    @test GNSSReceiver.current_out_of_lock_time_threshold(inverted) ≈ 200u"ms"
    # A pull-in allowance above the steady-state allowance is of course kept as given.
    staged = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        out_of_lock_code_periods = 200,
        pull_in_out_of_lock_time = 600u"ms",
    )
    @test staged.pull_in_out_of_lock_time_threshold ≈ 600u"ms"
    # And the default floor still holds against a steady-state allowance longer than it —
    # the carrier detector's own 4000 code periods, which leaves it deliberately unstaged.
    unstaged = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        out_of_lock_code_periods = 4000,
    )
    @test unstaged.pull_in_out_of_lock_time_threshold ≈ 4000u"ms"
end

@testset "LockTimer latches steady state on sustained good evidence" begin
    timer = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        confirm_code_periods = 200,
        pull_in_time = 800u"ms",
    )
    # 196 ms of clean evidence is not yet a confirmation.
    for _ = 1:49
        timer = GNSSReceiver.update(timer, false, 4u"ms")
    end
    @test !timer.pulled_in
    @test timer.settled_time ≈ 196u"ms"

    # 200 ms is, and it latches well before `pull_in_time_threshold` (800 ms) expires.
    timer = GNSSReceiver.update(timer, false, 4u"ms")
    @test timer.pulled_in
    @test timer.elapsed ≈ 200u"ms"
    @test GNSSReceiver.current_out_of_lock_time_threshold(timer) ≈ 200u"ms"

    # And it never goes back: a later bad patch keeps the tighter steady threshold, which
    # is what makes a fade after a successful handover detected on the steady timescale.
    for _ = 1:10
        timer = GNSSReceiver.update(timer, true, 4u"ms")
    end
    @test timer.pulled_in
    @test timer.settled_time == 0u"s"
end

@testset "Ranging readiness is a separate, later latch than the pull-in one" begin
    # The two questions have different natural timescales and one threshold cannot serve
    # both. `pulled_in` may fire as soon as the C/N0 deficit clears, so a fade is caught on
    # the steady-state timescale; ranging must wait for the CODE LOOP, which is far slower.
    # On BPSK the prompt only loses `1 − |Δτ|`, so a GPS L1 C/A satellite looks healthy
    # almost at once while its DLL (`1/B_n` = 1 s) is still walking the handover error in:
    # measured residual code phase after 200 ms of clean evidence is 0.16-0.20 chip (47-59 m
    # of pseudorange error) at 34 to 38 dBHz, versus 0.02-0.11 chip (6-32 m) after 600 ms.
    timer = GNSSReceiver.LockTimer(;
        reference_integration_time = get_code_period(GPSL1CA()),
    )
    @test timer.ranging_confirm_time_threshold > timer.confirm_time_threshold
    @test timer.ranging_confirm_time_threshold >= 0.5u"s"   # ≥ half a DLL time constant
    # Still free against `receive`'s own 2 s `time_in_lock_before_calculating_pvt` gate on
    # GPS L1 C/A, so being conservative costs no time to first fix.
    @test timer.warm_up_time_threshold + timer.ranging_confirm_time_threshold < 2u"s"
    # Ranging can never be ready before the handover is declared over, however it is configured.
    floored = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        confirm_code_periods = 500,
        ranging_confirm_time = 100u"ms",
    )
    @test floored.ranging_confirm_time_threshold >= floored.confirm_time_threshold

    # Driven end to end: the allowance tightens first, ranging follows later.
    d = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        confirm_code_periods = 200,
        ranging_confirm_time = 600u"ms",
    )
    for _ = 1:50
        d = GNSSReceiver.update(d, false, 4u"ms")
    end
    @test GNSSReceiver.has_pulled_in(d)          # allowance tightened at 200 code periods
    @test !GNSSReceiver.is_ranging_ready(d)      # but not yet trustworthy to range on
    for _ = 1:100
        d = GNSSReceiver.update(d, false, 4u"ms")
    end
    @test GNSSReceiver.is_ranging_ready(d)       # 600 code periods of clean evidence
    # Both latches are monotone: a later bad patch does not revoke them.
    for _ = 1:10
        d = GNSSReceiver.update(d, true, 4u"ms")
    end
    @test GNSSReceiver.has_pulled_in(d)
    @test GNSSReceiver.is_ranging_ready(d)
end

@testset "Ranging readiness has a timer backstop, so it cannot be blocked forever" begin
    # The property this exists for: `settled_time` is cleared by ANY out-of-lock verdict, so an
    # uninterrupted run of `ranging_confirm_time` is a bar a satellite can fail
    # indefinitely — and `is_in_lock` will happily keep tracking it meanwhile, which means it is
    # excluded from the PVT solve silently and permanently. That is an availability regression,
    # because PVT needs four satellites.
    #
    # The regime is real, not adversarial. Under Tracking's default noise-reference estimator
    # the CODE detector rarely blocks the run — measured steady-state per-chunk out-of-lock
    # rates with no handover error are 0.58 at the 30 dBHz threshold itself, 0.10 one dB above
    # it and 0.00 from two dB up — but the CARRIER detector does: its phase-lock indicator
    # needs up to 1.6 s to come up through the handover (measured on GPS L1 C/A at 34 dBHz),
    # well after the code detector is happy, and `is_ranging_ready` on a
    # `ReceiverSatState` ANDs the two. Either way the deterministic case decides it: any
    # disturbance recurring on a period shorter than the required run defeats the evidence
    # path at every C/N0, which is what the sweep below covers.
    #
    # Any disturbance recurring faster than the required run defeats the evidence path, so it is
    # tested over a range of periods, including 2 — a 50% duty cycle, which also defeats the
    # obvious alternative of accumulating the evidence cumulatively with payback (zero net drift,
    # so a paying accumulator never reaches the bar either).
    for period in (2, 4, 10, 20, 50, 150)
        timer = GNSSReceiver.LockTimer(; reference_integration_time = REFERENCE_T)
        for i = 1:1000                       # 4 s of signal
            timer = GNSSReceiver.update(timer, mod(i, period) == 0, 4u"ms")
        end
        @test GNSSReceiver.is_in_lock(timer)         # tracked throughout
        @test GNSSReceiver.has_pulled_in(timer)      # and pulled in, via its own timer
        @test timer.settled_time < timer.ranging_confirm_time_threshold  # never a clean run
        @test GNSSReceiver.is_ranging_ready(timer)   # yet admitted to ranging, by the backstop
    end

    # It latches on the timer, at the timer — not earlier, not on the evidence path.
    timer = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        ranging_pull_in_time = 2000u"ms",
    )
    for i = 1:500
        timer = GNSSReceiver.update(timer, isodd(i), 4u"ms")
        @test GNSSReceiver.is_ranging_ready(timer) == (timer.elapsed >= 2000u"ms")
    end

    # A healthy satellite still latches on the evidence, well before the timer: the documented
    # GPS L1 C/A behaviour (80 code periods of warm-up plus 600 of clean evidence) is unchanged.
    healthy = GNSSReceiver.LockTimer(;
        reference_integration_time = get_code_period(GPSL1CA()),
    )
    ready_at = nothing
    for _ = 1:1000
        healthy = GNSSReceiver.update(healthy, false, 4u"ms")
        GNSSReceiver.is_ranging_ready(healthy) && ready_at === nothing &&
            (ready_at = healthy.elapsed)
    end
    @test ready_at ≈ 680u"ms"
    @test ready_at < healthy.ranging_pull_in_time_threshold

    # On GPS L1 C/A the backstop is 2 s, exactly `receive`'s default
    # `time_in_lock_before_calculating_pvt` — `time_in_lock` accumulates from the handover at the
    # same rate as `elapsed`, so the backstop costs no time to first fix there at all.
    @test healthy.ranging_pull_in_time_threshold ≈ 2u"s"
    # Two code-loop time constants (`1/B_n` = 1 s for TrackingLoops' 1 Hz DLL): the loop has
    # had over three times the elapsed time the evidence path needs.
    @test healthy.ranging_pull_in_time_threshold ≈ 2 * 1u"s"

    # The backstop is guarded on a *zero* out-of-lock clock: what it relaxes is the length of
    # the clean run, not the requirement that the channel be clean. A timer with anything
    # left on the clock is not admitted however long it has run; it is admitted once the
    # debt is paid off in full — being merely inside what steady state tolerates is not
    # enough.
    guarded = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        out_of_lock_code_periods = 200,
        pull_in_out_of_lock_time = 600u"ms",
        pull_in_time = 100u"ms",
        # Short enough that the 300 ms of accumulation below happens after the backstop has
        # expired, which is the situation the guard exists for. Both confirm counts have to
        # come down with it, since the backstop is floored at the larger of them.
        confirm_code_periods = 100,
        ranging_confirm_time = 100u"ms",
        ranging_pull_in_time = 200u"ms",
    )
    for _ = 1:75                            # 300 ms out of lock: over the steady threshold
        guarded = GNSSReceiver.update(guarded, true, 4u"ms")
    end
    @test guarded.elapsed >= guarded.ranging_pull_in_time_threshold
    @test guarded.out_of_lock_time > guarded.out_of_lock_time_threshold
    @test !GNSSReceiver.is_ranging_ready(guarded)
    for _ = 1:30                            # back under the steady threshold, but not to zero
        guarded = GNSSReceiver.update(guarded, false, 4u"ms")
    end
    @test guarded.out_of_lock_time < guarded.out_of_lock_time_threshold
    @test !iszero(guarded.out_of_lock_time)
    @test !GNSSReceiver.is_ranging_ready(guarded)
    for _ = 1:45                            # pay off the rest of the debt
        guarded = GNSSReceiver.update(guarded, false, 4u"ms")
    end
    @test iszero(guarded.out_of_lock_time)
    @test GNSSReceiver.is_ranging_ready(guarded)

    # The guard has to be *reachable*, which is what makes it a health test rather than
    # decoration. A tolerance guard is not: the clock can never exceed
    # `elapsed - warm_up_time_threshold`, so wherever the allowance outlasts the backstop it
    # cannot fail before the timer fires. That is the carrier detector's own configuration —
    # a 4000-code-period allowance, 4 s here, against a 2 s backstop — and a channel whose
    # phase-lock indicator never once passes must not be admitted to ranging there.
    never_passing = GNSSReceiver.CarrierLockDetector(;
        reference_integration_time = REFERENCE_T,
    )
    @test never_passing.timer.out_of_lock_time_threshold >
          never_passing.timer.ranging_pull_in_time_threshold
    for _ = 1:1200                          # 4.8 s: past both the backstop and the allowance
        # The carrier loop never reports phase lock.
        never_passing = GNSSReceiver.update(never_passing, false, 4u"ms")
        @test !GNSSReceiver.is_ranging_ready(never_passing)
    end
    @test !GNSSReceiver.is_in_lock(never_passing)   # dropped by the timer, as it should be

    # Sustained failure is never admitted: pure out-of-lock evidence loses lock and stays out.
    failing = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
    )
    for _ = 1:1000
        failing = GNSSReceiver.update(failing, true, 4u"ms")
    end
    @test !GNSSReceiver.is_in_lock(failing)
    @test !GNSSReceiver.is_ranging_ready(failing)

    # `is_ranging_ready ⟹ has_pulled_in` holds structurally, not by the thresholds happening to
    # be ordered: the timer path takes the freshly computed `pulled_in` as a conjunct, so even a
    # backstop configured to expire before the pull-in timer cannot admit ranging first.
    # Both confirm counts are 100 code periods against runs that never get past one chunk, so
    # neither evidence path can fire: `pulled_in` can only be promoted by its timer at 800 code
    # periods, and ranging only by its backstop, which the flooring leaves at 100.
    perverse = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        confirm_code_periods = 100,
        pull_in_time = 800u"ms",
        ranging_confirm_time = 100u"ms",
        ranging_pull_in_time = 100u"ms",
    )
    # The backstop is 700 code periods early, and must still wait for `pulled_in`.
    longest_run = 0u"ms"
    for i = 1:400
        perverse = GNSSReceiver.update(perverse, isodd(i), 4u"ms")
        longest_run = max(longest_run, perverse.settled_time)
        GNSSReceiver.is_ranging_ready(perverse) && @test GNSSReceiver.has_pulled_in(perverse)
    end
    @test longest_run <= 4.001u"ms"
    @test GNSSReceiver.has_pulled_in(perverse)
    @test GNSSReceiver.is_ranging_ready(perverse)

    # And floored at `ranging_confirm_time`: a backstop expiring before the evidence path
    # could fire would replace the criterion rather than back it up.
    floored_backstop = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        ranging_confirm_time = 600u"ms",
        ranging_pull_in_time = 100u"ms",
    )
    @test floored_backstop.ranging_pull_in_time_threshold >=
          floored_backstop.ranging_confirm_time_threshold

    # Floored against the *effective* evidence bar, not the raw keyword: `confirm_code_periods`
    # can be what raised it, and a backstop ordered only against the raw value would then
    # expire before the evidence path could possibly fire — the very case the floor exists for.
    transitively_floored = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        confirm_code_periods = 500,
        ranging_confirm_time = 100u"ms",
        ranging_pull_in_time = 300u"ms",
    )
    @test transitively_floored.ranging_confirm_time_threshold ≈ 500u"ms"
    @test transitively_floored.ranging_pull_in_time_threshold >=
          transitively_floored.ranging_confirm_time_threshold

    # And floored past the warm-up too, since the evidence path cannot fire before that is over:
    # with the 80-code-period warm-up and the 200-code-period confirm run, GPS L1C-D's evidence
    # path fires at 2.8 s at the earliest, so its 2 s default backstop is lifted to that.
    l1c_timer = GNSSReceiver.LockTimer(;
        reference_integration_time = get_code_period(GPSL1C_D()),
    )
    @test l1c_timer.ranging_pull_in_time_threshold ≈ 2.8u"s"
    @test l1c_timer.ranging_pull_in_time_threshold ≈
          l1c_timer.warm_up_time_threshold + l1c_timer.ranging_confirm_time_threshold

    # The backstop must not touch the allowance: a fade after a successful handover is still
    # noticed on the steady-state timescale (200 code periods), which is the whole reason
    # the two latches are separate in the first place.
    faded = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
    )
    for _ = 1:200
        faded = GNSSReceiver.update(faded, false, 4u"ms")
    end
    @test GNSSReceiver.is_ranging_ready(faded)
    fade_chunks = 0
    while GNSSReceiver.is_in_lock(faded)
        faded = GNSSReceiver.update(faded, true, 4u"ms")
        fade_chunks += 1
    end
    @test 50 <= fade_chunks <= 51                # 200 ms, not the 600 ms pull-in allowance
    @test GNSSReceiver.is_ranging_ready(faded)   # still monotone through the fade
end

@testset "LockTimer rejects a configuration that would silently kill the channel" begin
    # These counts are multiplied by the code period into thresholds, so a bad one is not
    # rejected anywhere downstream — it just scales into a threshold that is never met. A
    # negative allowance makes `out_of_lock_time < threshold` false from the first update,
    # i.e. a channel that is out of lock before it has seen any evidence, and a zero one
    # does the same because `is_in_lock` tests `<`. Fail loudly at construction instead.
    ok(; kwargs...) = GNSSReceiver.LockTimer(; reference_integration_time = REFERENCE_T, kwargs...)
    @test ok() isa GNSSReceiver.LockTimer
    # The evidence counts are code periods, the handover timings durations; both are checked
    # alike, each in its own unit.
    for (zero_allowed, unit) in (
        (:warm_up_code_periods, 1),
        (:confirm_code_periods, 1),
        (:pull_in_time, u"ms"),
        (:ranging_confirm_time, u"ms"),
        (:ranging_pull_in_time, u"ms"),
    )
        @test ok(; (zero_allowed => 0 * unit,)...) isa GNSSReceiver.LockTimer
        @test_throws ArgumentError ok(; (zero_allowed => -1 * unit,)...)
        @test_throws ArgumentError ok(; (zero_allowed => NaN * unit,)...)
    end
    # The two allowances additionally have to be strictly positive.
    for (timer_kwarg, unit) in
        ((:out_of_lock_code_periods, 1), (:pull_in_out_of_lock_time, u"ms"))
        @test_throws ArgumentError ok(; (timer_kwarg => 0 * unit,)...)
        @test_throws ArgumentError ok(; (timer_kwarg => -200 * unit,)...)
        @test_throws ArgumentError ok(; (timer_kwarg => Inf * unit,)...)
    end
    # A handover timing is a duration: a bare number is not one.
    @test_throws Exception ok(; pull_in_time = 800)
    # `reference_integration_time` is one primary code period, so it has to be a positive
    # duration; zero would collapse every threshold to zero at once.
    @test_throws ArgumentError GNSSReceiver.LockTimer(; reference_integration_time = 0u"ms")
    @test_throws ArgumentError GNSSReceiver.LockTimer(; reference_integration_time = -1u"ms")
    @test_throws ArgumentError GNSSReceiver.LockTimer(; reference_integration_time = Inf * u"s")
end

@testset "LockTimer needs an uninterrupted run to confirm" begin
    # A satellite that only intermittently looks good must NOT be promoted to steady state
    # early — that is the regime a struggling pull-in is in, and it needs the credit.
    timer = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        confirm_code_periods = 200,
        pull_in_time = 800u"ms",
    )
    for i = 1:150
        timer = GNSSReceiver.update(timer, isodd(i), 4u"ms")
        # Every other chunk is favourable, so the run never gets past a single chunk.
        @test timer.settled_time <= 4.001u"ms"
    end
    # 600 ms of alternating evidence never accumulated a 200 ms clean run.
    @test timer.elapsed ≈ 600u"ms"
    @test !timer.pulled_in
end

@testset "LockTimer never declares loss at the stage transition" begin
    # Accumulate more than the steady-state threshold during pull-in, then let the pull-in
    # timer expire. If the tighter threshold simply took over, the satellite would be
    # declared lost on the spot; the latch must wait until the clock is back under it.
    timer = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        out_of_lock_code_periods = 200,
        pull_in_out_of_lock_time = 600u"ms",
        # Long enough that the whole 300 ms of accumulation below happens inside the
        # pull-in window, so the window expires with the clock already over the
        # steady-state threshold — the situation the guard exists for.
        pull_in_time = 300u"ms",
    )
    for _ = 1:75
        timer = GNSSReceiver.update(timer, true, 4u"ms")
    end
    @test timer.out_of_lock_time ≈ 300u"ms"   # over the steady threshold
    @test timer.elapsed >= timer.pull_in_time_threshold
    @test !timer.pulled_in                     # so it has NOT been promoted
    @test GNSSReceiver.is_in_lock(timer)       # and is still held

    # Paying the clock back down below the steady threshold promotes it, and it stays
    # locked throughout — no discontinuity.
    for _ = 1:30
        timer = GNSSReceiver.update(timer, false, 4u"ms")
        @test GNSSReceiver.is_in_lock(timer)
    end
    @test timer.pulled_in
    @test timer.out_of_lock_time < 200u"ms"
end

@testset "LockTimer credits good evidence by payback or by reset" begin
    paying = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        resets_on_lock = false,
    )
    resetting = GNSSReceiver.LockTimer(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 0,
        resets_on_lock = true,
    )
    for _ = 1:25
        paying = GNSSReceiver.update(paying, true, 4u"ms")
        resetting = GNSSReceiver.update(resetting, true, 4u"ms")
    end
    @test paying.out_of_lock_time ≈ 100u"ms"
    @test resetting.out_of_lock_time ≈ 100u"ms"

    # One good chunk: the paying timer gives back one chunk, the resetting one clears.
    paying = GNSSReceiver.update(paying, false, 4u"ms")
    resetting = GNSSReceiver.update(resetting, false, 4u"ms")
    @test paying.out_of_lock_time ≈ 96u"ms"
    @test resetting.out_of_lock_time == 0u"s"

    # Payback never goes negative.
    for _ = 1:100
        paying = GNSSReceiver.update(paying, false, 4u"ms")
    end
    @test paying.out_of_lock_time == 0u"s"
end

# ---------------------------------------------------------------------------------------
# CodeLockDetector
# ---------------------------------------------------------------------------------------

@testset "Evidence counts scale with the primary code period, handover timings do not" begin
    # The evidence counts must become proportionally longer absolute times on a longer code,
    # since each record the statistics are built from is one code period. The handover
    # timings wait for the tracking loops, whose bandwidths TrackingLoops sets in hertz — the
    # code loop at 1 Hz on every signal — so they are the same durations everywhere, except
    # where a floor against a longer evidence count lifts them.
    for (code_period, factor) in ((1u"ms", 1), (4u"ms", 4), (10u"ms", 10))
        code = GNSSReceiver.CodeLockDetector(; reference_integration_time = code_period)
        @test code.reference_integration_time ≈ code_period
        @test code.timer.out_of_lock_time_threshold ≈ factor * 200u"ms"
        @test code.timer.warm_up_time_threshold ≈ factor * 80u"ms"
        @test code.timer.confirm_time_threshold ≈ factor * 200u"ms"
        @test code.timer.pull_in_time_threshold ≈ 800u"ms"
        @test code.timer.pull_in_out_of_lock_time_threshold ≈
              max(600u"ms", factor * 200u"ms")
        @test code.timer.ranging_confirm_time_threshold ≈ max(600u"ms", factor * 200u"ms")
        # 2 s, unless the warm-up and confirm run outlast it (2.8 s on a 10 ms code).
        @test code.timer.ranging_pull_in_time_threshold ≈
              max(2u"s", factor * 80u"ms" + max(600u"ms", factor * 200u"ms"))

        carrier = GNSSReceiver.CarrierLockDetector(; reference_integration_time = code_period)
        @test carrier.timer.out_of_lock_time_threshold ≈ factor * 4u"s"
        @test carrier.timer.warm_up_time_threshold ≈ factor * 80u"ms"
        # `pull_in_out_of_lock_time` is floored at the steady value, so the carrier
        # detector's two stages are equal: it is deliberately unstaged.
        @test carrier.timer.pull_in_out_of_lock_time_threshold ≈ factor * 4u"s"
    end

    # A Galileo E1B satellite may range after 80 + 200 code periods of evidence, 1.12 s,
    # rather than the 2.72 s that 80 + 600 code periods made it wait; a GPS L1C-D one, whose
    # 200-code-period confirm run is itself 2 s, after 2.8 s rather than 6.8 s.
    for (code_period, ready_after) in ((4u"ms", 1.12u"s"), (10u"ms", 2.8u"s"))
        timer =
            GNSSReceiver.CodeLockDetector(; reference_integration_time = code_period).timer
        ready_at = nothing
        while ready_at === nothing
            timer = GNSSReceiver.update(timer, false, code_period)
            GNSSReceiver.is_ranging_ready(timer) && (ready_at = timer.elapsed)
        end
        @test ready_at ≈ ready_after
    end

    # On GPS L1 C/A the defaults reproduce the historical absolute timings exactly, so the
    # signal the receiver was tuned against sees no change at all.
    l1ca = get_code_period(GPSL1CA())
    @test GNSSReceiver.CodeLockDetector(;
        reference_integration_time = l1ca,
    ).timer.out_of_lock_time_threshold ≈ 200u"ms"
    @test GNSSReceiver.CarrierLockDetector(;
        reference_integration_time = l1ca,
    ).timer.out_of_lock_time_threshold ≈ 4u"s"

    # Tracking reports integration times in `Hz^-1`; that must configure identically, so the
    # constructors have to `uconvert` rather than assume seconds.
    in_inverse_hz = uconvert(u"Hz^-1", 4u"ms")
    @test GNSSReceiver.CodeLockDetector(;
        reference_integration_time = in_inverse_hz,
    ).timer.out_of_lock_time_threshold ≈ 800u"ms"
    @test GNSSReceiver.CarrierLockDetector(;
        reference_integration_time = in_inverse_hz,
    ).timer.warm_up_time_threshold ≈ 320u"ms"

    # A count that cannot describe a timing is rejected rather than silently scaled into a
    # negative threshold, which would read as "out of lock" from the very first update.
    @test_throws ArgumentError GNSSReceiver.CodeLockDetector(; out_of_lock_code_periods = 0)
    @test_throws ArgumentError GNSSReceiver.CodeLockDetector(; warm_up_code_periods = -1)
    @test_throws ArgumentError GNSSReceiver.CarrierLockDetector(;
        out_of_lock_code_periods = NaN,
    )
    @test_throws ArgumentError GNSSReceiver.CodeLockDetector(;
        reference_integration_time = 0u"ms",
    )
end

@testset "CodeLockDetector accumulates and pays back out-of-lock time" begin
    # Warm up past the wait-time threshold with a healthy CN0 so the detector
    # starts arming its out-of-lock timer.
    detector = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = REFERENCE_T,
        out_of_lock_code_periods = 200,
        warm_up_code_periods = 80,
    )
    for _ = 1:20
        detector = GNSSReceiver.update(detector, 45u"dBHz", REFERENCE_T, 4u"ms")
    end
    @test GNSSReceiver.is_in_lock(detector)
    @test detector.timer.out_of_lock_time == 0u"s"

    # CN0 below threshold accumulates out-of-lock time until lock is declared lost. A fresh
    # detector is still in its pull-in stage, so what it tolerates is the 600 ms pull-in
    # allowance, not the 200 ms of steady state: 150 updates of 4 ms.
    for _ = 1:150
        detector = GNSSReceiver.update(detector, 10u"dBHz", REFERENCE_T, 4u"ms")
    end
    @test !GNSSReceiver.is_in_lock(detector)
    @test detector.timer.out_of_lock_time >= 600u"ms"
    @test !GNSSReceiver.has_pulled_in(detector)

    # A healthy CN0 again pays the accumulated out-of-lock time back down.
    accumulated = detector.timer.out_of_lock_time
    detector = GNSSReceiver.update(detector, 45u"dBHz", REFERENCE_T, 4u"ms")
    @test detector.timer.out_of_lock_time < accumulated
    @test detector.timer.out_of_lock_time == accumulated - 4u"ms"
end

@testset "CodeLockDetector caps the out-of-lock clock so recovery is bounded" begin
    # The clock is paid back at the rate it is spent, so an uncapped accumulation would make
    # re-declaring lock take as long as the outage before it — minutes for a vector-tracking
    # member carried through a tunnel, which is exactly the case the bridging is for.
    detector = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = REFERENCE_T,
        out_of_lock_code_periods = 200,
        warm_up_code_periods = 80,
    )
    for _ = 1:20
        detector = GNSSReceiver.update(detector, 45u"dBHz", REFERENCE_T, 4u"ms")
    end
    # A 60 s outage at 4 ms per update.
    for _ = 1:15_000
        detector = GNSSReceiver.update(detector, 10u"dBHz", REFERENCE_T, 4u"ms")
    end
    @test !GNSSReceiver.is_in_lock(detector)
    # The cap follows the *current stage*, not the fixed steady-state threshold. Capping a
    # pull-in detector at twice 200 ms would silently truncate its 600 ms allowance to 400.
    @test !GNSSReceiver.has_pulled_in(detector)
    @test detector.timer.out_of_lock_time ==
          GNSSReceiver.OUT_OF_LOCK_TIME_CAP_FACTOR *
          GNSSReceiver.current_out_of_lock_time_threshold(detector)
    @test detector.timer.out_of_lock_time == 1200u"ms"

    # One stage threshold's worth of good signal therefore brings it back, not sixty
    # seconds': 151 updates of 4 ms pay 604 ms off the 1200 ms cap, crossing back under the
    # 600 ms the pull-in stage tolerates.
    for _ = 1:151
        detector = GNSSReceiver.update(detector, 45u"dBHz", REFERENCE_T, 4u"ms")
    end
    @test GNSSReceiver.is_in_lock(detector)
    @test detector.timer.out_of_lock_time <
          GNSSReceiver.current_out_of_lock_time_threshold(detector)

    # Once the handover has latched closed the cap tightens with the stage: twice 200 ms.
    settled = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = REFERENCE_T,
    )
    for _ = 1:100
        settled = GNSSReceiver.update(settled, 45u"dBHz", REFERENCE_T, 4u"ms")
    end
    @test GNSSReceiver.has_pulled_in(settled)
    for _ = 1:15_000
        settled = GNSSReceiver.update(settled, 10u"dBHz", REFERENCE_T, 4u"ms")
    end
    @test settled.timer.out_of_lock_time == 400u"ms"
    for _ = 1:51
        settled = GNSSReceiver.update(settled, 45u"dBHz", REFERENCE_T, 4u"ms")
    end
    @test GNSSReceiver.is_in_lock(settled)
end

@testset "CodeLockDetector stays neutral before the wait time elapses" begin
    # Before the warm-up elapses a bad CN0 must not accumulate any
    # out-of-lock time (the detector is still warming up).
    detector = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = 80,
    )
    detector = GNSSReceiver.update(detector, 5u"dBHz", REFERENCE_T, 4u"ms")
    @test detector.timer.out_of_lock_time == 0u"s"
    @test GNSSReceiver.is_in_lock(detector)
end

@testset "CodeLockDetector credits the record's integration time" begin
    detector = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = REFERENCE_T,
    )
    # The test is on `CN0 · T`, so an N-period record clears the detector at
    # 10·log10(N) dB less CN0 — 3.01 dB at the two-period records flown on sky.
    below = 30u"dBHz" - 2u"dB"
    @test GNSSReceiver.is_below_cn0_threshold(detector, below, REFERENCE_T)
    @test !GNSSReceiver.is_below_cn0_threshold(detector, below, 2 * REFERENCE_T)

    # The relaxation is 10·log10(N) and no more, to within 0.01 dB. Probed just off the
    # boundary rather than on it: the exact boundary lands one ulp low through the dB
    # round trip (250.0 Hz · 4 ms == 0.9999999999999998).
    boundary = 30u"dBHz" - 10 * log10(4) * u"dB"
    four_periods = 4 * REFERENCE_T
    @test !GNSSReceiver.is_below_cn0_threshold(detector, boundary + 0.01u"dB", four_periods)
    @test GNSSReceiver.is_below_cn0_threshold(detector, boundary - 0.01u"dB", four_periods)

    # Tracking reports the integration time in `Hz^-1` (code periods · chips / chip rate),
    # which must compare the same as the equivalent `s`.
    in_inverse_hz = uconvert(u"Hz^-1", REFERENCE_T)
    @test GNSSReceiver.is_below_cn0_threshold(detector, below, in_inverse_hz)
    @test !GNSSReceiver.is_below_cn0_threshold(detector, below, 2 * in_inverse_hz)
end

@testset "CodeLockDetector clamps the credit at the coherence limit" begin
    # With the credit capped at one code period, a longer record buys nothing.
    detector = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = REFERENCE_T,
        coherence_limit = REFERENCE_T,
    )
    below = 30u"dBHz" - 2u"dB"
    @test GNSSReceiver.is_below_cn0_threshold(detector, below, REFERENCE_T)
    @test GNSSReceiver.is_below_cn0_threshold(detector, below, 20 * REFERENCE_T)
end

@testset "CodeLockDetector treats a non-finite CN0 as out of lock" begin
    # The moments CN0 estimator degenerates to `NaN` for an all-zero prompt buffer (a
    # dead correlator channel) and to `Inf` when it sees no noise at all. `NaN` must
    # count as out of lock rather than hold lock forever through a failed comparison.
    # `-Inf dBHz` is the default estimator's "no detectable signal" — an unmeasured
    # channel, or a noise reference whose per-record terms have not cleared zero — so it is
    # a value a channel actually reports.
    detector = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = REFERENCE_T,
    )
    nan_cn0 = uconvert(u"dBHz", NaN * u"Hz")
    inf_cn0 = uconvert(u"dBHz", Inf * u"Hz")
    minus_inf_cn0 = uconvert(u"dBHz", 0.0u"Hz")
    @test ustrip(minus_inf_cn0) == -Inf
    @test GNSSReceiver.is_below_cn0_threshold(detector, nan_cn0, REFERENCE_T)
    @test !GNSSReceiver.is_below_cn0_threshold(detector, inf_cn0, REFERENCE_T)
    @test GNSSReceiver.is_below_cn0_threshold(detector, minus_inf_cn0, REFERENCE_T)
    # Not even a record long enough to credit `10·log10(N)` dB rescues it.
    @test GNSSReceiver.is_below_cn0_threshold(detector, minus_inf_cn0, 20 * REFERENCE_T)
end

@testset "CodeLockDetector survives the handover transient" begin
    # What the code-period allowance and the staging are for, as a deterministic case. A
    # marginal satellite reads below its true C/N0 through the handover, because the prompt
    # sits off the correlation peak until the loops have pulled the coarse acquisition
    # estimate in. Measured on synthetic handovers at this receiver's own worst-case
    # residual, the peak accumulated out-of-lock demand for a satellite the receiver should
    # keep reaches 0.51 s on GPS L1C-D at 31 dBHz and 320 ms on GPS L1 C/A at 32 dBHz — more
    # than an absolute 200 ms allowance tolerates.
    #
    # Replayed here on a 10 ms code, where that absolute 200 ms allowance is only 20 code
    # periods: a satellite 4 dB under threshold for 1 s is dropped by it and held by the
    # 200-code-period allowance, which is 2 s here.
    code_period = get_code_period(GPSL1C_D())
    @test code_period ≈ 10u"ms"
    transient_cn0 = 26u"dBHz"
    recovered_cn0 = 40u"dBHz"

    scaled = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = code_period,
    )
    absolute = GNSSReceiver.CodeLockDetector(;
        cn0_threshold = 30u"dBHz",
        reference_integration_time = code_period,
        absolute_code_kwargs(code_period)...,
    )
    # On a 10 ms code the 200-code-period steady-state allowance already outlasts the 600 ms
    # handover allowance, so the floor makes the two stages one.
    @test scaled.timer.pull_in_out_of_lock_time_threshold ≈ 2u"s"
    @test scaled.timer.out_of_lock_time_threshold ≈ 2u"s"

    # 1 s of depressed CN0 at 10 ms records, then recovery.
    for _ = 1:100
        scaled = GNSSReceiver.update(scaled, transient_cn0, code_period, 10u"ms")
        absolute = GNSSReceiver.update(absolute, transient_cn0, code_period, 10u"ms")
    end
    @test !GNSSReceiver.is_in_lock(absolute)   # the absolute allowance drops it
    @test GNSSReceiver.is_in_lock(scaled)      # the code-period allowance holds it

    # Recovery: 0.2 s of out-of-lock time to pay back (the first 0.8 s fell in the warm-up),
    # then `confirm_code_periods` (200, i.e. 2 s here) of uninterrupted good evidence.
    for _ = 1:300
        scaled = GNSSReceiver.update(scaled, recovered_cn0, code_period, 10u"ms")
    end
    @test GNSSReceiver.is_in_lock(scaled)
    @test scaled.timer.out_of_lock_time == 0u"s"
    @test scaled.timer.pulled_in
    @test GNSSReceiver.is_ranging_ready(scaled)

    # A genuine fade is noticed after 200 code periods — 2 s on this 10 ms code.
    for _ = 1:199
        scaled = GNSSReceiver.update(scaled, 5u"dBHz", code_period, 10u"ms")
    end
    @test GNSSReceiver.is_in_lock(scaled)
    for _ = 1:2
        scaled = GNSSReceiver.update(scaled, 5u"dBHz", code_period, 10u"ms")
    end
    @test !GNSSReceiver.is_in_lock(scaled)
end

@testset "ReceiverSatState anchors the threshold to the ranging signal's code period" begin
    # The reference must come from the signal the detector actually runs on, not from a
    # hard-coded 1 ms: GPS L1 C/A's code period is 1 ms, Galileo E1B's is 4 ms.
    state = GNSSReceiver.ReceiverSatState(GPSL1CA(), 1)
    @test state.code_lock_detector.reference_integration_time ==
          get_code_period(GPSL1CA())
    # Both detectors must be anchored, not just the code one.
    @test state.code_lock_detector.timer.out_of_lock_time_threshold ≈ 200u"ms"
    @test state.carrier_lock_detector.timer.out_of_lock_time_threshold ≈ 4u"s"

    # Galileo E1B's 4 ms code period gives allowances 4× longer, the same number of its 4×
    # longer records — the property whose absence made lock detection fail on the slower
    # signals. Built from the code period directly rather than through
    # `ReceiverSatState(GalileoE1B(), 1)`: that would construct a `GNSSDecoderState`,
    # pulling in Galileo's FEC decoder (Aff3ct), whose binary does not load on Windows. The
    # `ReceiverSatState` wiring is already covered by the GPS L1 C/A case above; what is
    # E1B-specific here is only the code period.
    e1b_period = get_code_period(GalileoE1B())
    @test GNSSReceiver.CodeLockDetector(;
        reference_integration_time = e1b_period,
    ).timer.out_of_lock_time_threshold ≈ 800u"ms"
    @test GNSSReceiver.CarrierLockDetector(;
        reference_integration_time = e1b_period,
    ).timer.out_of_lock_time_threshold ≈ 16u"s"
end

# ---------------------------------------------------------------------------------------
# Synthetic-signal tests. The testsets above feed the detector fabricated CN0 numbers; the
# ones below drive it through TrackingLoops' real CN0 estimators and the two numbers
# `process` reads off a tracked signal (its `estimate_cn0` and
# `get_last_coherent_integration_time`), so the seam between the estimators' normalization
# and the detector's `CN0 · T` test is covered rather than assumed.
#
# Prompt model: a coherent prompt correlator output for a signal at carrier-to-noise density
# ratio `cn0` integrated over `T` is a constant signal amplitude in complex Gaussian noise.
# The estimators recover `SNR = A²/σ²`, and `randn(ComplexF64)` has unit total power, so
# `σ² = 1` and `A = √(CN0·T)`. The amplitude is constant — a perfectly phase-locked loop —
# so both estimators reach the truth here; in a real loop the residual phase noise shrinks
# the prompt and costs a fraction of a dB near threshold (see `CodeLockDetector`).
#
# Two estimators are exercised: Tracking's per-signal default
# (`NoiseReferencedCN0Estimator`, what the receiver actually runs on), and the
# `MomentsCN0Estimator`, which infers its floor from the prompts. Fed the identical prompt
# stream, so anything that holds for both is a property of the detector rather than of one
# estimator's normalization. Passed as a zero-argument factory because both buffer into a
# mutable array that must not be shared between realizations.
#
# Both are fed the record's `CN0UpdateContext`, as the tracking loop feeds them: the moment
# ratio infers its noise floor from the prompt stream and ignores it, while the noise
# reference divides by a *measured* density and reads that density and the record's own
# integration time from it. In this model the noise is `randn(ComplexF64)`, i.e. unit power
# per record, so the density that reproduces it is `N₀ = σ²·T = T`: `|P|²/N₀ - 1/T` then has
# expectation `(CN0·T + 1)/T - 1/T = CN0`, the same truth the moment ratio recovers from
# `A²/σ²`.
# ---------------------------------------------------------------------------------------

const NUM_PROMPTS = 100
default_estimator() = TrackingLoops.default_cn0_estimator(GPSL1CA(), NUM_PROMPTS)
moments_estimator() = MomentsCN0Estimator(; num_averaged_integrations = NUM_PROMPTS)

# One record as `process` sees it: the estimator its prompts were folded into and the
# record's integration time, which `process` reads off the tracked signal as
# `estimate_cn0` and `get_last_coherent_integration_time`. The context is the one the
# tracking loop builds for a record before bit sync (no bit grid).
function synthetic_record(
    cn0,
    num_code_periods,
    seed;
    num_prompts = NUM_PROMPTS,
    make_estimator = moments_estimator,
)
    signal = GPSL1CA()
    integration_time = num_code_periods * get_code_period(signal)
    amplitude = sqrt(ustrip(uconvert(NoUnits, Unitful.linear(cn0) * integration_time)))
    # Unit noise power per record ⇒ a measured density of `T` (see above). Only a
    # noise-referenced estimator reads either.
    context = TrackingLoops.CN0UpdateContext(
        signal,
        num_code_periods,
        -1,
        integration_time,
        integration_time,
    )
    rng = Random.Xoshiro(seed)
    estimator = make_estimator()
    for _ = 1:num_prompts
        estimator =
            TrackingLoops.update!(estimator, amplitude + randn(rng, ComplexF64), context)
    end
    (; estimator, integration_time)
end
record_cn0(record) = estimate_cn0(record.estimator, record.integration_time)

# The same prompts read as a record of `num_code_periods` code periods.
relabel(record, num_code_periods) = (;
    record.estimator,
    integration_time = num_code_periods * get_code_period(GPSL1CA()),
)

# The decision `process` makes, from the two numbers it reads off a tracked signal.
synthetic_is_below(detector, record) = GNSSReceiver.is_below_cn0_threshold(
    detector,
    record_cn0(record),
    record.integration_time,
)

synthetic_detector() = GNSSReceiver.CodeLockDetector(;
    cn0_threshold = 30u"dBHz",
    reference_integration_time = get_code_period(GPSL1CA()),
)

# Fraction of independent noise realizations the detector would call in-lock. Both
# estimators have several dB of spread at 100 prompts, so near-threshold behaviour is only
# meaningful as a rate — no single realization proves anything.
synthetic_hold_rate(detector, cn0, num_code_periods; trials = 200, kwargs...) =
    count(
        !synthetic_is_below(detector, synthetic_record(cn0, num_code_periods, s; kwargs...))
        for s = 1:trials
    ) / trials

# Drive `update` over `seeds` at a fixed CN0 and record length, as `process` would.
function synthetic_drive(
    detector,
    cn0,
    num_code_periods,
    seeds;
    signal_duration = 4u"ms",
    kwargs...,
)
    for seed in seeds
        record = synthetic_record(cn0, num_code_periods, seed; kwargs...)
        detector = GNSSReceiver.update(
            detector,
            record_cn0(record),
            record.integration_time,
            signal_duration,
        )
    end
    detector
end

@testset "Detector statistic is immune to Tracking's CN0 normalization (moments)" begin
    # One prompt buffer, presented as an N-period record for several N. The moment ratio
    # divides by the record's integration time when the estimate is *read*, so it reports
    # 10·log10(N) dB lower — but the detector multiplies the same time back in, so its
    # statistic must be the same up to rounding, and its decision identical. This is what
    # makes the threshold independent of how the estimator chooses to normalize. The default
    # divides per record instead, which the testset below covers.
    #
    # At 40 dBHz, clear of the moment ratio's floor (which reads no signal, `-Inf dBHz`,
    # from a window whose moments leave none), so every estimate here is finite.
    make_estimator = moments_estimator
    detector = synthetic_detector()
    one_period = synthetic_record(40.0dBHz, 1, 7; make_estimator)
    reference_cn0 = record_cn0(one_period)
    reference_snr =
        uconvert(NoUnits, Unitful.linear(reference_cn0) * one_period.integration_time)

    for num_periods in (2, 4, 20)
        relabelled = relabel(one_period, num_periods)
        cn0 = record_cn0(relabelled)
        # Exactly 10·log10(N) dB lower — the only thing that changed is the divisor.
        @test ustrip(reference_cn0) - ustrip(cn0) ≈ 10 * log10(num_periods)
        snr = uconvert(NoUnits, Unitful.linear(cn0) * relabelled.integration_time)
        @test snr ≈ reference_snr
        @test synthetic_is_below(detector, relabelled) ==
              synthetic_is_below(detector, one_period)
    end
end

@testset "The noise reference applies the integration time per record" begin
    # The other half of the same seam, for the estimator TrackingLoops defaults to. It
    # divides by `T` as it folds each record — where that record's own length is known — so
    # `estimate_cn0` reports the true CN0 whatever the record length, and relabelling a
    # buffer after the fact cannot move it. The detector needs no case distinction either
    # way: what it thresholds is the record's post-integration SNR, and it multiplies the
    # record's own `T` back in regardless of when the estimator divided it out.
    one_period = synthetic_record(30.0dBHz, 1, 7; make_estimator = default_estimator)
    @test isapprox(ustrip(record_cn0(one_period)), 30.0, atol = 2.0)

    for num_periods in (2, 4, 20)
        # Bit-identical, not merely close: `estimate_cn0` never reads the argument.
        @test record_cn0(relabel(one_period, num_periods)) == record_cn0(one_period)

        # A genuine N-period record at the same CN0 — the amplitude grows with the record,
        # and the per-record divisor grows with it — lands on the same truth rather than on
        # N times it. That is what makes the number the detector credits `T` to a real CN0
        # under this estimator as much as under the moment ratio.
        folded = synthetic_record(
            30.0dBHz,
            num_periods,
            7;
            make_estimator = default_estimator,
        )
        @test isapprox(ustrip(record_cn0(folded)), 30.0, atol = 2.0)
    end
end

@testset "An N-period record buys exactly 10·log10(N) dB of CN0 ($name)" for (
    name,
    make_estimator,
) in (("default estimator", default_estimator), ("moments", moments_estimator))
    # At a fixed CN0 the prompt amplitude grows as √(N·T), so an N-period record at CN0 `x`
    # produces the identical prompt buffer to a one-period record at `x + 10·log10(N)` dB.
    # The detector must therefore make the identical decision — per realization, not just
    # on average. This is the property the fix exists to provide.
    detector = synthetic_detector()
    for num_periods in (2, 4, 20), cn0 in (18.0dBHz, 25.0dBHz, 31.0dBHz)
        equivalent = cn0 + 10 * log10(num_periods) * u"dB"
        for seed = 1:25
            @test synthetic_is_below(
                detector,
                synthetic_record(cn0, num_periods, seed; make_estimator),
            ) == synthetic_is_below(
                detector,
                synthetic_record(equivalent, 1, seed; make_estimator),
            )
        end
    end
end

@testset "Longer records hold lock on signals a one-period record drops ($name)" for (
    name,
    make_estimator,
) in (("default estimator", default_estimator), ("moments", moments_estimator))
    # The statistical consequence of the above, over many noise realizations, with wide
    # margins rather than any single realization's outcome. The margins are wide enough to
    # hold for both estimators even though they disagree by ~1 dB near threshold: at a true
    # 25 dBHz the noise reference's median is 25.1, while the moment ratio's noise floor
    # puts it at 26.4.
    detector = synthetic_detector()

    # 22 dBHz is ~8 dB under the threshold: a one-period record almost always drops it,
    # while 20 code periods (13 dB of credit) puts it comfortably above.
    @test synthetic_hold_rate(detector, 22.0dBHz, 1; make_estimator) < 0.4
    @test synthetic_hold_rate(detector, 22.0dBHz, 20; make_estimator) > 0.95
    # Monotone in the number of code periods credited.
    rates =
        [synthetic_hold_rate(detector, 25.0dBHz, n; make_estimator) for n in (1, 2, 4, 20)]
    @test issorted(rates)
    @test rates[1] < 0.4
    @test rates[end] > 0.95

    # A strong signal is held whatever the record length.
    @test synthetic_hold_rate(detector, 45.0dBHz, 1; make_estimator) == 1.0
    @test synthetic_hold_rate(detector, 45.0dBHz, 20; make_estimator) == 1.0
end

@testset "Crediting integration time does not raise the noise-only false-alarm rate" begin
    # On pure noise the detector's statistic reduces to the estimator's raw SNR whatever `N`
    # is — the estimator divides the record's integration time out and the detector
    # multiplies it straight back in — so crediting a longer record must not make a
    # noise-only channel any more likely to be called locked. Checked on the moment ratio,
    # which is the estimator that actually has a noise-only false-alarm rate to raise.
    detector = synthetic_detector()
    false_alarm_one_period = synthetic_hold_rate(detector, 0.0dBHz, 1)
    false_alarm_twenty_periods = synthetic_hold_rate(detector, 0.0dBHz, 20)
    @test isapprox(false_alarm_one_period, false_alarm_twenty_periods; atol = 0.05)

    # That rate is not small: `cn0_threshold` is a fixed number, not a CFAR threshold
    # calibrated against the estimator's noise distribution, and `MomentsCN0Estimator`
    # reports a median of ~24 dBHz on pure noise at 100 prompts, clearing 30 dBHz on ~10% of
    # them. Pinned here so a future move to a false-alarm-parameterized threshold shows up
    # as a deliberate change.
    @test 0.05 < false_alarm_one_period < 0.2

    # The out-of-lock allowance is what actually suppresses those transients: end to end,
    # pure noise loses lock for every record length. 500 updates rather than 200, because a
    # fresh detector is in its pull-in stage (600 code periods) and the moment ratio pays
    # time back on the ~10% of noise realizations that clear the threshold, so the clock
    # climbs at only ~0.8 of `signal_duration` per update.
    for num_code_periods in (1, 20)
        driven = synthetic_drive(synthetic_detector(), 0.0dBHz, num_code_periods, 1:500)
        @test !GNSSReceiver.is_in_lock(driven)
        @test driven.timer.out_of_lock_time >=
              GNSSReceiver.current_out_of_lock_time_threshold(driven)
    end
end

@testset "Tracking's default estimator has no noise-only false alarms" begin
    # What Tracking's default estimator changes for the detector. The moment ratio
    # manufactures a median ~24 dBHz out of pure noise; the noise reference divides by a
    # floor it measured rather than by one it inferred from the same prompts, so on pure
    # noise its per-record terms average to about zero — `-Inf dBHz` on about half the
    # realizations, single digits on the rest. Either way a dead or falsely acquired channel
    # clears no threshold at all, at any record length.
    detector = synthetic_detector()
    for num_code_periods in (1, 20)
        @test synthetic_hold_rate(
            detector,
            0.0dBHz,
            num_code_periods;
            make_estimator = default_estimator,
        ) == 0.0
    end

    # The consequence end to end: the out-of-lock allowance is spent monotonically instead
    # of being paid back on the realizations the moment ratio let through, so lock is lost
    # in exactly the warm-up plus the allowance the detector's *current stage* allows — a
    # fresh detector is in pull-in, so 20 + 150 updates of 4 ms.
    duration = 4u"ms"
    for num_updates in (169, 170)
        driven = synthetic_drive(
            synthetic_detector(),
            0.0dBHz,
            1,
            1:num_updates;
            signal_duration = duration,
            make_estimator = default_estimator,
        )
        @test GNSSReceiver.is_in_lock(driven) == (num_updates < 170)
        @test driven.timer.out_of_lock_time ≈ (num_updates - 20) * duration
    end
end

@testset "Synthetic CN0 drives the detector's lock transitions ($name)" for (
    name,
    make_estimator,
) in (("default estimator", default_estimator), ("moments", moments_estimator))
    # End to end through `update`: the timers and the lock decision, fed by CN0 estimates
    # that came out of Tracking's estimator rather than being fabricated.

    # Note on drive lengths: they are sized for the moment ratio, which clears the threshold
    # on ~10% of noise realizations, so a failing signal accumulates out-of-lock time at
    # only ~0.8·signal_duration per update (the detector pays time back on the realizations
    # that pass) and needs ~80 updates, warm-up included, to cross a 200 ms threshold. 200
    # updates leaves comfortable margin; the noise reference gets there in 70.

    # A healthy signal warms up, stays locked, and latches out of its pull-in stage.
    healthy = synthetic_drive(synthetic_detector(), 45.0dBHz, 1, 1:200; make_estimator)
    @test GNSSReceiver.is_in_lock(healthy)
    @test healthy.timer.out_of_lock_time == 0u"s"
    @test GNSSReceiver.has_pulled_in(healthy)

    # Then it collapses: lock is lost once the steady-state allowance is spent — the tighter
    # threshold, because the handover latched closed while the signal was healthy.
    collapsed = synthetic_drive(healthy, 5.0dBHz, 1, 201:400; make_estimator)
    @test !GNSSReceiver.is_in_lock(collapsed)
    @test collapsed.timer.out_of_lock_time >=
          GNSSReceiver.current_out_of_lock_time_threshold(collapsed)

    # A 20 dBHz signal is 10 dB under the threshold, so one-period records drop it — but
    # 20-period records hold it without ever accumulating any out-of-lock time at all,
    # because the 13 dB of credited integration time covers the shortfall. Same CN0, same
    # code path; only the record length differs. This is the fix in one comparison.
    on_one_period =
        synthetic_drive(synthetic_detector(), 20.0dBHz, 1, 1:500; make_estimator)
    on_twenty_periods =
        synthetic_drive(synthetic_detector(), 20.0dBHz, 20, 1:500; make_estimator)
    @test !GNSSReceiver.is_in_lock(on_one_period)
    @test GNSSReceiver.is_in_lock(on_twenty_periods)
    @test on_twenty_periods.timer.out_of_lock_time == 0u"s"
end

# ---------------------------------------------------------------------------------------
# CarrierLockDetector — a timer over the carrier loop's phase-lock verdict
# ---------------------------------------------------------------------------------------

carrier_detector(; kwargs...) =
    GNSSReceiver.CarrierLockDetector(; reference_integration_time = REFERENCE_T, kwargs...)

@testset "CarrierLockDetector loses lock on a sustained failure and regains it at once" begin
    detector = carrier_detector()
    for _ = 1:200
        detector = GNSSReceiver.update(detector, false, 4u"ms")
    end
    @test detector.timer.out_of_lock_time > 0u"s"
    @test GNSSReceiver.is_in_lock(detector)
    # Sustained, it loses lock once the 4 s allowance is exhausted.
    for _ = 1:1000
        detector = GNSSReceiver.update(detector, false, 4u"ms")
    end
    @test !GNSSReceiver.is_in_lock(detector)

    # One favourable chunk clears the accumulated time outright — the "optimistic" credit, so
    # a *consecutive* run of failures is needed to declare loss. TrackingLoops' indicator is
    # itself averaged over 0.1 s, so a single reading above threshold is not a single prompt.
    detector = GNSSReceiver.update(detector, true, 4u"ms")
    @test detector.timer.out_of_lock_time == 0u"s"
    @test GNSSReceiver.is_in_lock(detector)
end

@testset "CarrierLockDetector needs a consecutive run of failures" begin
    # Intermittent dips must not accumulate: a marginal satellite's indicator crosses the
    # threshold in both directions, and a paying-back accumulator would random-walk into a
    # spurious loss.
    detector = carrier_detector()
    for i = 1:2000
        detector = GNSSReceiver.update(detector, isodd(i), 4u"ms")
    end
    @test GNSSReceiver.is_in_lock(detector)
    @test detector.timer.out_of_lock_time <= 4.001u"ms"
end

@testset "CarrierLockDetector drops a loop that never reports phase lock" begin
    # The warm-up keeps a fresh channel in lock.
    fresh = carrier_detector()
    @test GNSSReceiver.is_in_lock(fresh)

    # TrackingLoops reports a loop as not phase-locked until its indicator's averages span
    # 0.1 s, and for good once a dead correlator has made the indicator non-finite, so a
    # channel that never produces a reading is dropped by the timer rather than held in
    # lock forever.
    nan_fed = GNSSReceiver.update(fresh, false, 4u"ms")
    for _ = 1:1100                          # 4.4 s: past the warm-up and the 4 s allowance
        nan_fed = GNSSReceiver.update(nan_fed, false, 4u"ms")
    end
    @test !GNSSReceiver.is_in_lock(nan_fed)
    @test !GNSSReceiver.is_ranging_ready(nan_fed)

    # GPS L1 C/A's 80 ms warm-up ends before TrackingLoops' first reading at 100 ms; the
    # 20 ms between cost the timer nothing, and lock evidence from then on is credited.
    filling = carrier_detector()
    for k = 1:250                           # 1 s
        filling = GNSSReceiver.update(filling, k * 4 > 100, 4u"ms")
    end
    @test GNSSReceiver.is_in_lock(filling)
    @test GNSSReceiver.has_pulled_in(filling)
    @test GNSSReceiver.is_ranging_ready(filling)
end

@testset "Lock detector constructors validate their timer" begin
    # The timer's own validation reaches through the detector constructors'
    # `timer_kwargs...`.
    @test_throws ArgumentError carrier_detector(; out_of_lock_code_periods = 0)
    @test_throws ArgumentError GNSSReceiver.CodeLockDetector(;
        reference_integration_time = REFERENCE_T,
        warm_up_code_periods = -80,
    )
end
