
namespace BilliardsPhysics.Tests;

public sealed class BallDynamicsTests
{
    private static readonly double Dt = PhysicsConstants.FixedTimeStep;

    // -------------------------------------------------------------------------
    // Stationary guard
    // -------------------------------------------------------------------------

    [Fact]
    public void Integrate_StationaryBall_DoesNothing()
    {
        var ball = BallAt(0, 0f, 0f);
        var positionBefore = ball.Position;

        BallDynamics.Integrate(ball, Dt);

        ball.Position.Should().Be(positionBefore);
        ball.State.Should().Be(MotionState.Stationary);
        ball.Velocity.Should().Be(Vector3.Zero);
    }

    // -------------------------------------------------------------------------
    // Sliding: linear deceleration
    // -------------------------------------------------------------------------

    [Fact]
    public void Integrate_SlidingBall_DeceleratesLinearly()
    {
        var ball = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        double speedBefore = Speed(ball);

        BallDynamics.Integrate(ball, Dt);

        double speedAfter = Speed(ball);
        speedAfter.Should().BeLessThan(speedBefore, "kinetic friction must decelerate the ball");
    }

    [Fact]
    public void Integrate_SlidingBall_FrictionOpposesMomentum()
    {
        // Ball moving in +X: after one step, Vx must be smaller (still positive)
        var ball = SlidingBall(0, 0f, 0f, 3.0f, 0f);

        BallDynamics.Integrate(ball, Dt);

        ball.Velocity.X.Should().BePositive("friction opposes, not reverses, motion in one step");
        ball.Velocity.X.Should().BeLessThan(3.0f);
    }

    [Fact]
    public void Integrate_SlidingBall_SpinGrowsTowardRoll()
    {
        // Cue ball with pure topspin=0, sliding: friction at contact point
        // applies torque that brings ω toward the no-slip value.
        var ball = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        ball.AngularVelocity = Vector3.Zero;  // no initial spin

        double R = PhysicsConstants.BallRadius;
        double noSlipOmegaY = -2.0f / R;  // ω_y for pure roll at v=2 m/s in +X

        BallDynamics.Integrate(ball, Dt);

        // After one step ω_y should have moved toward (not past) noSlipOmegaY
        ((double)ball.AngularVelocity.Y).Should().BeLessThan(0.0,
            "torque from forward-sliding friction drives negative ω_y");
    }

    // -------------------------------------------------------------------------
    // Rolling: rolling resistance
    // -------------------------------------------------------------------------

    [Fact]
    public void Integrate_RollingBall_SlowsDown()
    {
        var ball = RollingBall(0, 0f, 0f, 1.5f, 0f);
        double speedBefore = Speed(ball);

        BallDynamics.Integrate(ball, Dt);

        Speed(ball).Should().BeLessThan(speedBefore, "rolling resistance must reduce speed");
    }

    [Fact]
    public void Integrate_RollingBall_MaintainsNoSlipCondition()
    {
        var ball = RollingBall(0, 0f, 0f, 1.0f, 0f);

        // Run for 100 steps — ω should stay consistent with V
        for (int i = 0; i < 100; i++)
            BallDynamics.Integrate(ball, Dt);

        if (ball.State == MotionState.Stationary) return;  // fine if it stopped

        double R  = PhysicsConstants.BallRadius;
        double vx = ball.Velocity.X;
        double wy = ball.AngularVelocity.Y;
        // Pure roll condition: ω_y = −vx / R
        wy.Should().BeApproximately(-vx / R, Tol,
            "rolling ball must satisfy no-slip: ω_y = −vx/R");
    }

    // -------------------------------------------------------------------------
    // Slide → Roll → Stationary transition
    // -------------------------------------------------------------------------

    [Fact]
    public void Integrate_SlidingBall_EventuallyReachesRolling()
    {
        var ball = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        ball.AngularVelocity = Vector3.Zero;

        int maxSteps = 10_000;
        bool reachedRolling = false;

        for (int i = 0; i < maxSteps; i++)
        {
            BallDynamics.Integrate(ball, Dt);
            if (ball.State == MotionState.Rolling)
            {
                reachedRolling = true;
                break;
            }
        }

        reachedRolling.Should().BeTrue("a sliding ball must eventually reach pure roll");
    }

    [Fact]
    public void Integrate_RollingBall_EventuallyStops()
    {
        var ball = RollingBall(0, 0f, 0f, 0.5f, 0f);

        int maxSteps = 100_000;
        for (int i = 0; i < maxSteps; i++)
        {
            BallDynamics.Integrate(ball, Dt);
            if (ball.State == MotionState.Stationary) break;
        }

        ball.State.Should().Be(MotionState.Stationary,
            "rolling resistance must bring a ball to rest");
        ball.Velocity.Should().Be(Vector3.Zero);
    }

    [Fact]
    public void Integrate_FrictionCannotReverseVelocity()
    {
        // Very slow ball — friction must stop it, not flip its direction
        var ball = SlidingBall(0, 0f, 0f, 0.0001f, 0f);

        BallDynamics.Integrate(ball, Dt);

        // Velocity X must be >= 0 (stopped or still moving forward, never reversed)
        ((double)ball.Velocity.X).Should().BeGreaterThanOrEqualTo(0.0,
            "friction cannot reverse a ball's velocity in one step");
    }

    // -------------------------------------------------------------------------
    // Energy monotonically decreasing
    // -------------------------------------------------------------------------

    [Fact]
    public void Integrate_KineticEnergy_MonotonicallyDecreases()
    {
        var ball = SlidingBall(0, 0f, 0f, 3.0f, 1.5f);
        ball.AngularVelocity = new Vector3(0f, 0f, 5f);  // some side spin

        double prevEnergy = KineticEnergy(ball);

        for (int i = 0; i < 500; i++)
        {
            BallDynamics.Integrate(ball, Dt);
            double energy = KineticEnergy(ball);
            energy.Should().BeLessOrEqualTo(prevEnergy + 1e-6,
                $"energy must not increase at step {i}");
            prevEnergy = energy;
            if (ball.State == MotionState.Stationary) break;
        }
    }

    // -------------------------------------------------------------------------
    // Position integration
    // -------------------------------------------------------------------------

    [Fact]
    public void Integrate_PositionAdvances_ByVelocityTimesDt()
    {
        var ball = RollingBall(0, 0f, 0f, 2.0f, 0f);
        float expectedDx = ball.Velocity.X * (float)Dt;
        float x0 = ball.Position.X;

        BallDynamics.Integrate(ball, Dt);

        // Allow for friction slightly modifying V before position update
        ((double)(ball.Position.X - x0)).Should().BeApproximately(expectedDx, 1e-4);
    }
}
