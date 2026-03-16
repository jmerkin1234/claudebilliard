
namespace BilliardsPhysics.Tests;

public sealed class CushionCollisionTests
{
    private static readonly float R = (float)PhysicsConstants.BallRadius;

    // A single cushion along the bottom of the table (Y = 0), normal pointing +Y
    private static CushionSegment BottomRail() => new(
        new Vector3(-1f, 0f, 0f),
        new Vector3( 1f, 0f, 0f),
        new Vector3( 0f, 1f, 0f));

    // -------------------------------------------------------------------------
    // Depenetration
    // -------------------------------------------------------------------------

    [Fact]
    public void ResolveAll_PenetratingBall_IsDepenetrated()
    {
        var ball = SlidingBall(0, 0f, R * 0.5f, 0f, -1f);  // inside rail
        CushionCollision.ResolveAll(ball, [BottomRail()]);

        ball.Position.Y.Should().BeGreaterThanOrEqualTo(R - 0.001f,
            "ball must be pushed out of the cushion to at least Y=R");
    }

    // -------------------------------------------------------------------------
    // Normal velocity reflection
    // -------------------------------------------------------------------------

    [Fact]
    public void ResolveAll_BallHittingRail_ReversesNormalVelocity()
    {
        var ball = SlidingBall(0, 0f, R * 0.99f, 0f, -2f);  // approaching rail

        CushionCollision.ResolveAll(ball, [BottomRail()]);

        ball.Velocity.Y.Should().BePositive(
            "normal velocity component must reverse after cushion impact");
    }

    [Fact]
    public void ResolveAll_BallHittingRail_NormalSpeedReducedByRestitution()
    {
        var ball = SlidingBall(0, 0f, R * 0.99f, 0f, -2f);
        float vnBefore = Math.Abs(ball.Velocity.Y);

        CushionCollision.ResolveAll(ball, [BottomRail()]);

        float vnAfter = Math.Abs(ball.Velocity.Y);
        ((double)vnAfter).Should().BeLessThan((double)vnBefore,
            "restitution < 1 must reduce normal speed");
        ((double)vnAfter).Should().BeGreaterThan((double)vnBefore * 0.4,
            "cushion should not absorb more than 60% of normal energy");
    }

    // -------------------------------------------------------------------------
    // Tangential velocity largely preserved
    // -------------------------------------------------------------------------

    [Fact]
    public void ResolveAll_AngleBounce_TangentialSpeedNearlyPreserved()
    {
        // Ball hitting rail at 45° angle: tangential (X) component preserved by e_x ≈ 0.98
        var ball = SlidingBall(0, 0f, R * 0.99f, 2f, -2f);
        float vxBefore = ball.Velocity.X;

        CushionCollision.ResolveAll(ball, [BottomRail()]);

        // X velocity reduced by tangential restitution ~0.98 minus small friction
        ((double)ball.Velocity.X).Should().BeGreaterThan(
            (double)vxBefore * 0.85,
            "tangential speed should be mostly preserved (e_x ≈ 0.98)");
    }

    // -------------------------------------------------------------------------
    // Ball moving away: no resolution
    // -------------------------------------------------------------------------

    [Fact]
    public void ResolveAll_BallMovingAwayFromRail_NotAffected()
    {
        // Ball near rail but moving away (+Y away from rail at Y=0)
        var ball = SlidingBall(0, 0f, R * 0.99f, 0f, 2f);
        var velBefore = ball.Velocity;

        CushionCollision.ResolveAll(ball, [BottomRail()]);

        // Velocity should not change (ball is moving away)
        ((double)(ball.Velocity - velBefore).Length())
            .Should().BeApproximately(0.0, Tol);
    }

    // -------------------------------------------------------------------------
    // Ball far from rail: not affected
    // -------------------------------------------------------------------------

    [Fact]
    public void ResolveAll_BallFarFromRail_NotAffected()
    {
        var ball = SlidingBall(0, 0f, 0.5f, 0f, -1f);  // 50cm from rail — no contact
        var velBefore = ball.Velocity;
        var posBefore = ball.Position;

        CushionCollision.ResolveAll(ball, [BottomRail()]);

        ball.Velocity.Should().Be(velBefore);
        ball.Position.Should().Be(posBefore);
    }

    // -------------------------------------------------------------------------
    // Full-table: ball bounces off all four long/short cushions correctly
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData( 0f,  0f,  3f,  0f)]   // toward head rail (+X = long axis)
    [InlineData( 0f,  0f, -3f,  0f)]   // toward foot rail (-X = long axis)
    [InlineData( 0f,  0f,  0f,  3f)]   // toward right long rail (+Y = short axis)
    [InlineData( 0f,  0f,  0f, -3f)]   // toward left long rail (-Y = short axis)
    public void ResolveAll_BallHitsCushion_SimulationRailBounces(
        float x0, float y0, float vx, float vy)
    {
        var table = new TableGeometry();
        var ball  = SlidingBall(0, x0, y0, vx, vy);

        // Simulate until the ball hits something or times out
        bool bounced = false;
        var speedBefore = Speed(ball);

        for (int step = 0; step < 10_000; step++)
        {
            BallDynamics.Integrate(ball, PhysicsConstants.FixedTimeStep);
            int prevState = (int)ball.State;
            CushionCollision.ResolveAll(ball, table.Cushions);

            if (ball.State == MotionState.Sliding && prevState != (int)MotionState.Sliding)
                bounced = true;  // friction state changed by cushion

            // If ball is moving back toward center, cushion has resolved it
            bool movingBack = (vx > 0 && ball.Velocity.X < 0)
                           || (vx < 0 && ball.Velocity.X > 0)
                           || (vy > 0 && ball.Velocity.Y < 0)
                           || (vy < 0 && ball.Velocity.Y > 0);
            if (movingBack) { bounced = true; break; }

            if (ball.State == MotionState.Stationary) break;
        }

        bounced.Should().BeTrue("ball must bounce off the rail");
    }
}
