
namespace BilliardsPhysics.Tests;

public sealed class CCDTests
{
    private static readonly double Dt   = PhysicsConstants.FixedTimeStep;
    private static readonly double Dia  = 2.0 * PhysicsConstants.BallRadius;

    // -------------------------------------------------------------------------
    // Head-on collision
    // -------------------------------------------------------------------------

    [Fact]
    public void BallBallTest_HeadOn_DetectsCollision()
    {
        // Two balls 10 cm apart, approaching each other at 2 m/s each
        var a = SlidingBall(0, -0.05f, 0f,  2f, 0f);
        var b = SlidingBall(1,  0.05f, 0f, -2f, 0f);

        bool hit = CCD.BallBallTest(a, b, 1.0, out double toi);

        hit.Should().BeTrue();
        toi.Should().BeInRange(0.0, 1.0);
    }

    [Fact]
    public void BallBallTest_HeadOn_TOI_IsAccurate()
    {
        // Balls separated by exactly 3 diameters, approaching at 4 m/s relative.
        // They should touch after travelling 2 diameters total → t = 2D / 4 = D/2
        double gap     = 2.0 * Dia;  // surface-to-surface gap
        double sepCtr  = gap + Dia;  // center-to-center separation
        double relV    = 4.0;        // m/s relative closing speed

        var a = SlidingBall(0, 0f, 0f,  (float)(relV / 2.0), 0f);
        var b = SlidingBall(1, (float)sepCtr, 0f, -(float)(relV / 2.0), 0f);

        CCD.BallBallTest(a, b, 1.0, out double toi);

        double expected = gap / relV;
        toi.Should().BeApproximately(expected, 1e-5,
            "TOI should equal gap / relative_speed");
    }

    // -------------------------------------------------------------------------
    // Non-collision cases
    // -------------------------------------------------------------------------

    [Fact]
    public void BallBallTest_BallsMovingApart_ReturnsFalse()
    {
        var a = SlidingBall(0,  0.05f, 0f,  2f, 0f);
        var b = SlidingBall(1, -0.05f, 0f, -2f, 0f);  // moving away

        bool hit = CCD.BallBallTest(a, b, 1.0, out _);

        hit.Should().BeFalse("balls moving apart cannot collide");
    }

    [Fact]
    public void BallBallTest_BothStationary_ReturnsFalse()
    {
        var a = BallAt(0,  0.10f, 0f);
        var b = BallAt(1, -0.10f, 0f);

        bool hit = CCD.BallBallTest(a, b, Dt, out _);

        hit.Should().BeFalse("two stationary balls cannot collide");
    }

    [Fact]
    public void BallBallTest_ParallelTracks_ReturnsFalse()
    {
        // Balls moving in the same direction on parallel lines, never converge
        var a = SlidingBall(0, 0f,  0.20f, 2f, 0f);
        var b = SlidingBall(1, 0f, -0.20f, 2f, 0f);

        bool hit = CCD.BallBallTest(a, b, 1.0, out _);

        hit.Should().BeFalse("parallel tracks never collide");
    }

    [Fact]
    public void BallBallTest_MissByTinyMargin_ReturnsFalse()
    {
        // Ball B passes just outside ball A's radius
        double missDistance = Dia + 0.001;  // 1 mm clearance
        var a = SlidingBall(0, 0f,                  0f,  0f, 0f);
        var b = SlidingBall(1, 0f, (float)missDistance, 2f, 0f);

        bool hit = CCD.BallBallTest(a, b, 1.0, out _);

        hit.Should().BeFalse("near-miss should not register as a collision");
    }

    // -------------------------------------------------------------------------
    // TOI within dt window
    // -------------------------------------------------------------------------

    [Fact]
    public void BallBallTest_CollisionBeyondDt_ReturnsFalse()
    {
        // Balls are 1 meter apart approaching at 0.1 m/s — won't meet within 1 ms
        double sepCtr = 1.0;
        var a = SlidingBall(0, 0f,             0f,  0.05f, 0f);
        var b = SlidingBall(1, (float)sepCtr, 0f, -0.05f, 0f);

        bool hit = CCD.BallBallTest(a, b, 0.001, out _);

        hit.Should().BeFalse("collision occurs beyond the given dt window");
    }

    // -------------------------------------------------------------------------
    // Already overlapping (degenerate)
    // -------------------------------------------------------------------------

    [Fact]
    public void BallBallTest_AlreadyOverlapping_ReturnsZeroTOI()
    {
        // Place balls closer than 2R (should never happen in normal sim, but handle it)
        var a = new BallState
        {
            Id = 0, Position = new Vector3(0f, 0f, (float)PhysicsConstants.BallRadius),
            Velocity = new Vector3(1f, 0f, 0f), State = MotionState.Sliding
        };
        var b = new BallState
        {
            Id = 1, Position = new Vector3(0.01f, 0f, (float)PhysicsConstants.BallRadius),
            Velocity = new Vector3(-1f, 0f, 0f), State = MotionState.Sliding
        };

        bool hit = CCD.BallBallTest(a, b, Dt, out double toi);

        hit.Should().BeTrue("overlapping balls are in contact");
        toi.Should().BeApproximately(0.0, 1e-9);
    }

    // -------------------------------------------------------------------------
    // FindEarliest returns minimum TOI across multiple pairs
    // -------------------------------------------------------------------------

    [Fact]
    public void FindEarliestBallBallCollision_ReturnsClosestEvent()
    {
        // Three balls in a line. The rightmost pair (closer together) should hit first.
        var cue   = SlidingBall(0, -0.50f, 0f,  3.0f, 0f);   // moving right
        var close = SlidingBall(1,  0.10f, 0f,  0.0f, 0f);   // stationary, close
        var far   = SlidingBall(2,  0.40f, 0f,  0.0f, 0f);   // stationary, far

        var evt = CCD.FindEarliestBallBallCollision([cue, close, far], 1.0);

        evt.Should().NotBeNull();
        evt!.BallA.Id.Should().BeOneOf(0, 1);
        evt.BallB.Id.Should().BeOneOf(0, 1);
    }

    [Fact]
    public void FindEarliestBallBallCollision_NoActiveCollisions_ReturnsNull()
    {
        var a = BallAt(0,  0.5f, 0f);  // stationary, far apart
        var b = BallAt(1, -0.5f, 0f);

        var evt = CCD.FindEarliestBallBallCollision([a, b], Dt);

        evt.Should().BeNull();
    }
}
