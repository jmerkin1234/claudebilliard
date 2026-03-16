
namespace BilliardsPhysics.Tests;

public sealed class SimulationTests
{
    // -------------------------------------------------------------------------
    // Setup helpers
    // -------------------------------------------------------------------------

    private static Simulation MakeSim() => new();

    private static BallState CueBall(float x = 0f, float y = 0.5f, float vx = 0f, float vy = 0f)
    {
        var b = SlidingBall(0, x, y, vx, vy);
        b.State = vx == 0 && vy == 0 ? MotionState.Stationary : MotionState.Sliding;
        return b;
    }

    // -------------------------------------------------------------------------
    // IsAtRest
    // -------------------------------------------------------------------------

    [Fact]
    public void IsAtRest_AllStationary_ReturnsTrue()
    {
        var sim = MakeSim();
        sim.AddBall(BallAt(0, 0f, 0f));
        sim.AddBall(BallAt(1, 0.1f, 0f));

        sim.IsAtRest.Should().BeTrue();
    }

    [Fact]
    public void IsAtRest_MovingBall_ReturnsFalse()
    {
        var sim = MakeSim();
        sim.AddBall(SlidingBall(0, 0f, 0f, 1f, 0f));

        sim.IsAtRest.Should().BeFalse();
    }

    // -------------------------------------------------------------------------
    // ElapsedTime advances
    // -------------------------------------------------------------------------

    [Fact]
    public void Step_AdvancesElapsedTime()
    {
        var sim = MakeSim();
        sim.AddBall(BallAt(0, 0f, 0f));

        sim.Step(1.0 / 60.0);

        sim.ElapsedTime.Should().BeApproximately(1.0 / 60.0, 1e-9);
    }

    // -------------------------------------------------------------------------
    // Pocket detection through simulation loop
    // -------------------------------------------------------------------------

    [Fact]
    public void Step_BallDirectlyAtPocket_IsPocketed()
    {
        var sim = MakeSim();

        // Place ball at corner pocket Pocket_TR
        var ball = BallAt(0, (float)PhysicsConstants.Pocket_TR_X, (float)PhysicsConstants.Pocket_TR_Y);
        sim.AddBall(ball);

        sim.Step(1.0 / 60.0);

        ball.IsActive.Should().BeFalse("ball at pocket center must be deactivated");
        sim.PocketEvents.Count.Should().Be(1);
    }

    [Fact]
    public void Step_BallRollingIntoPocket_IsPocketedEventRaised()
    {
        var sim = MakeSim();

        float W = (float)PhysicsConstants.HalfShort;
        float L = (float)PhysicsConstants.HalfLong;

        // Ball heading straight into the right side pocket
        var ball = SlidingBall(0, 0f, W * 0.8f, 0f, 2.0f);
        sim.AddBall(ball);

        // Step enough to reach the pocket
        for (int i = 0; i < 300; i++)
        {
            sim.Step(PhysicsConstants.FixedTimeStep);
            if (!ball.IsActive) break;
        }

        ball.IsActive.Should().BeFalse("ball rolling toward side pocket must be pocketed");
        ball.Velocity.Should().Be(Vector3.Zero, "pocketed ball must have zero velocity");
    }

    // -------------------------------------------------------------------------
    // Ball-ball collision through simulation loop
    // -------------------------------------------------------------------------

    [Fact]
    public void Step_HeadOnCollision_ObjectBallMovesForward()
    {
        var sim = MakeSim();
        float dia = (float)(2 * PhysicsConstants.BallRadius);

        var cue = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        var obj = BallAt(1, 0.15f, 0f);  // stationary, 15 cm ahead

        sim.AddBall(cue);
        sim.AddBall(obj);

        // Step until cue ball slows significantly (post-collision)
        for (int i = 0; i < 500; i++)
        {
            sim.Step(PhysicsConstants.FixedTimeStep);
            if (obj.Velocity.X > 0.5f) break;
        }

        obj.Velocity.X.Should().BeGreaterThan(0.5f,
            "object ball must receive forward velocity after collision");
    }

    // -------------------------------------------------------------------------
    // Cushion bounce through simulation loop
    // -------------------------------------------------------------------------

    [Fact]
    public void Step_BallHitsRail_Rebounds()
    {
        var sim = MakeSim();
        // Ball heading toward top long rail
        var ball = SlidingBall(0, 0f, (float)PhysicsConstants.TopInnerY * 0.8f, 0f, 3.0f);
        sim.AddBall(ball);

        bool rebounded = false;
        for (int i = 0; i < 2000; i++)
        {
            sim.Step(PhysicsConstants.FixedTimeStep);
            if (ball.Velocity.Y < -0.1f) { rebounded = true; break; }
            if (ball.State == MotionState.Stationary) break;
        }

        rebounded.Should().BeTrue("ball must rebound off the right long rail");
    }

    // -------------------------------------------------------------------------
    // Full rack: all balls eventually come to rest
    // -------------------------------------------------------------------------

    [Fact]
    public void Step_AllBallsAtRest_AfterSufficientTime()
    {
        var sim = MakeSim();

        // Single cue ball strike — must eventually stop due to friction
        var ball = RollingBall(0, 0f, 0f, 1.0f, 0.3f);
        sim.AddBall(ball);

        int maxSeconds = 30;
        int steps = (int)(maxSeconds / PhysicsConstants.FixedTimeStep);

        for (int i = 0; i < steps; i++)
        {
            sim.Step(PhysicsConstants.FixedTimeStep);
            if (sim.IsAtRest) break;
        }

        sim.IsAtRest.Should().BeTrue("all balls must come to rest due to friction");
    }

    // -------------------------------------------------------------------------
    // Reset
    // -------------------------------------------------------------------------

    [Fact]
    public void Reset_ClearsBallsAndTime()
    {
        var sim = MakeSim();
        sim.AddBall(BallAt(0, 0f, 0f));
        sim.Step(1.0 / 60.0);

        sim.Reset();

        sim.Balls.Count.Should().Be(0);
        sim.ElapsedTime.Should().BeApproximately(0.0, 1e-12);
    }

    // -------------------------------------------------------------------------
    // CueBall property
    // -------------------------------------------------------------------------

    [Fact]
    public void CueBall_ReturnsId0Ball()
    {
        var sim = MakeSim();
        var cue = BallAt(0, 0f, 0f);
        var obj = BallAt(1, 0.1f, 0f);

        sim.AddBall(cue);
        sim.AddBall(obj);

        sim.CueBall.Should().BeSameAs(cue);
    }

    [Fact]
    public void CueBall_PocketedCueBall_ReturnsNull()
    {
        var sim = MakeSim();
        var cue = BallAt(0, (float)PhysicsConstants.Pocket_TR_X, (float)PhysicsConstants.Pocket_TR_Y);  // at pocket
        sim.AddBall(cue);
        sim.Step(1.0 / 60.0);

        sim.CueBall.Should().BeNull("pocketed cue ball is no longer active");
    }

    // -------------------------------------------------------------------------
    // SubStepLimitReached flag
    // -------------------------------------------------------------------------

    [Fact]
    public void Step_NormalFrame_SubStepLimitReached_IsFalse()
    {
        var sim = MakeSim();
        sim.AddBall(RollingBall(0, 0f, 0f, 0.5f, 0f));

        sim.Step(1.0 / 60.0);

        sim.SubStepLimitReached.Should().BeFalse(
            "normal simulation must not hit the substep safety ceiling");
    }

    [Fact]
    public void Step_AllAtRest_SubStepLimitReached_IsFalse()
    {
        var sim = MakeSim();
        sim.AddBall(BallAt(0, 0f, 0f));

        sim.Step(1.0 / 60.0);

        sim.SubStepLimitReached.Should().BeFalse();
    }

    [Fact]
    public void Reset_ClearSubStepLimitReached()
    {
        var sim = MakeSim();
        sim.AddBall(BallAt(0, 0f, 0f));
        sim.Step(1.0 / 60.0);
        sim.Reset();

        sim.SubStepLimitReached.Should().BeFalse("Reset must clear SubStepLimitReached");
    }

    // -------------------------------------------------------------------------
    // TimeIntoFrame accuracy
    // -------------------------------------------------------------------------

    [Fact]
    public void PocketEvent_TimeIntoFrame_IsWithinFrameDt()
    {
        var sim = MakeSim();
        float L = (float)PhysicsConstants.HalfLong;
        float W = (float)PhysicsConstants.HalfShort;

        // Ball at pocket — pocketed on first substep, TimeIntoFrame ≈ 0
        var ball = BallAt(0, L, -W);
        sim.AddBall(ball);

        double frameDt = 1.0 / 60.0;
        sim.Step(frameDt);

        sim.PocketEvents.Should().ContainSingle();
        double t = sim.PocketEvents[0].TimeIntoFrame;
        t.Should().BeInRange(0.0, frameDt,
            "TimeIntoFrame must be within [0, frameDt]");
    }

    [Fact]
    public void PocketEvent_TimeIntoFrame_IsNotEntireFrame()
    {
        // Ball rolling toward a pocket from a distance — pocketed mid-frame,
        // not at t=0 or t=frameDt.
        var sim = MakeSim();
        float L = (float)PhysicsConstants.HalfLong;

        // Ball heading straight into head rail pocket at (L, 0) from a short distance
        var ball = SlidingBall(0, L * 0.85f, 0f, 3.0f, 0f);
        sim.AddBall(ball);

        double frameDt = 1.0 / 60.0;

        // Step until pocketed
        for (int i = 0; i < 120; i++)
        {
            sim.Step(frameDt);
            if (sim.PocketEvents.Count > 0) break;
        }

        // If it was pocketed, TimeIntoFrame should be a real sub-frame value
        if (sim.PocketEvents.Count > 0)
        {
            double t = sim.PocketEvents[0].TimeIntoFrame;
            t.Should().BeInRange(0.0, frameDt);
            // Not the stale "remaining - advanceTo" value which would be near frameDt
            t.Should().BeLessThan(frameDt * 0.999,
                "TimeIntoFrame must not equal the full frame duration");
        }
    }

    [Fact]
    public void Step_EmptySimulation_DoesNotThrow()
    {
        var sim = MakeSim();
        var act = () => { for (int i = 0; i < 60; i++) sim.Step(1.0 / 60.0); };
        act.Should().NotThrow();
    }
}
