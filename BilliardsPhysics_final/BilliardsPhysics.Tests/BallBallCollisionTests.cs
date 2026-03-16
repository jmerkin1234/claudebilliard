
namespace BilliardsPhysics.Tests;

public sealed class BallBallCollisionTests
{
    private static readonly double R   = PhysicsConstants.BallRadius;
    private static readonly float  Dia = (float)(2.0 * R);

    // -------------------------------------------------------------------------
    // Head-on: full momentum transfer (equal mass, restitution ≈ 1)
    // -------------------------------------------------------------------------

    [Fact]
    public void Resolve_HeadOn_TransfersMomentum()
    {
        // Classic "dead ball" shot: cue ball stops, object ball takes full speed.
        // Slightly imperfect due to e=0.95, but the object ball should be near initial cue speed.
        var cue = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        var obj = BallAt(1, Dia, 0f);
        obj.State = MotionState.Stationary;

        var p0 = TotalLinearMomentum(cue, obj);
        BallBallCollision.Resolve(cue, obj);
        var p1 = TotalLinearMomentum(cue, obj);

        // Total linear momentum conserved
        ((double)(p1 - p0).Length()).Should().BeApproximately(0.0, TolTight,
            "linear momentum must be conserved");
    }

    [Fact]
    public void Resolve_HeadOn_ObjectBallMovesForward()
    {
        var cue = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        var obj = BallAt(1, Dia, 0f);
        obj.State = MotionState.Stationary;

        BallBallCollision.Resolve(cue, obj);

        obj.Velocity.X.Should().BePositive("object ball must move in cue ball's original direction");
    }

    [Fact]
    public void Resolve_HeadOn_RestitutionReducesTotalKE()
    {
        var cue = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        var obj = BallAt(1, Dia, 0f);

        double ke0 = KineticEnergy(cue) + KineticEnergy(obj);
        BallBallCollision.Resolve(cue, obj);
        double ke1 = KineticEnergy(cue) + KineticEnergy(obj);

        ke1.Should().BeLessThan(ke0, "inelastic collision (e=0.95) must lose energy");
        // But not too much — e=0.95 means ~10% loss in relative normal KE
        ke1.Should().BeGreaterThan(ke0 * 0.85);
    }

    // -------------------------------------------------------------------------
    // Stun shot: cue ball with backspin stops dead
    // -------------------------------------------------------------------------

    [Fact]
    public void Resolve_StunShot_CueBallNearlyStops()
    {
        // Stun shot: cue ball sliding (no spin), head-on. With e=0.95 the cue
        // ball should rebound very slightly or nearly stop.
        var cue = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        cue.AngularVelocity = Vector3.Zero;  // no spin = stun
        var obj = BallAt(1, Dia, 0f);

        BallBallCollision.Resolve(cue, obj);

        // Cue ball Vx should be close to 0 or slightly negative (rebound due to e<1)
        Math.Abs(cue.Velocity.X).Should().BeLessThan(0.3f,
            "stun shot: cue ball nearly stops after head-on with stationary ball");
    }

    // -------------------------------------------------------------------------
    // Throw: oblique collision causes tangential deflection
    // -------------------------------------------------------------------------

    [Fact]
    public void Resolve_ObliqueCollision_CueBallDeflects()
    {
        // 30° cut shot: cue ball moving in +X, object ball offset in +Y
        float cutAngle = MathF.PI / 6f;  // 30 degrees
        float objX = Dia * MathF.Cos(cutAngle);
        float objY = Dia * MathF.Sin(cutAngle);

        var cue = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        var obj = BallAt(1, objX, objY);
        obj.State = MotionState.Stationary;

        BallBallCollision.Resolve(cue, obj);

        // Object ball should deflect along the contact normal direction
        obj.Velocity.Length().Should().BeGreaterThan(0.1f,
            "object ball must receive velocity after oblique collision");

        // Cue ball must deflect off its original axis
        Math.Abs(cue.Velocity.Y).Should().BeGreaterThan(0.01f,
            "cue ball must deflect in Y after oblique collision");
    }

    [Fact]
    public void Resolve_ThrowEffect_ObjectBallHasTangentialComponent()
    {
        // Ball with heavy side spin hitting a stationary ball head-on.
        // The throw effect should give the object ball a small tangential velocity.
        var cue = SlidingBall(0, 0f, 0f, 1.5f, 0f);
        cue.AngularVelocity = new Vector3(0f, 0f, 20f);  // heavy right-hand side spin

        var obj = BallAt(1, Dia, 0f);
        obj.State = MotionState.Stationary;

        BallBallCollision.Resolve(cue, obj);

        // Due to throw, object ball should have a small Y component
        Math.Abs(obj.Velocity.Y).Should().BeGreaterThan(1e-4f,
            "throw effect must give object ball a tangential velocity component");
    }

    // -------------------------------------------------------------------------
    // Separating balls: no impulse applied
    // -------------------------------------------------------------------------

    [Fact]
    public void Resolve_BallsAlreadySeparating_DoesNothing()
    {
        // Balls already moving apart — resolver should not apply impulse
        var a = new BallState
        {
            Id = 0, IsActive = true,
            Position = new Vector3(0f,   0f, (float)R),
            Velocity = new Vector3(-1f,  0f, 0f),
            State    = MotionState.Sliding
        };
        var b = new BallState
        {
            Id = 1, IsActive = true,
            Position = new Vector3(Dia,  0f, (float)R),
            Velocity = new Vector3( 1f,  0f, 0f),
            State    = MotionState.Sliding
        };

        var va = a.Velocity;
        var vb = b.Velocity;

        BallBallCollision.Resolve(a, b);

        a.Velocity.Should().Be(va, "separating balls should not be affected");
        b.Velocity.Should().Be(vb, "separating balls should not be affected");
    }

    // -------------------------------------------------------------------------
    // Symmetry: swap A/B, result should be equivalent
    // -------------------------------------------------------------------------

    [Fact]
    public void Resolve_HeadOn_Symmetric_SwappingAandB()
    {
        var cue1 = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        var obj1 = BallAt(1, Dia, 0f);

        var cue2 = SlidingBall(0, 0f, 0f, 2.0f, 0f);
        var obj2 = BallAt(1, Dia, 0f);

        BallBallCollision.Resolve(cue1, obj1);
        BallBallCollision.Resolve(obj2, cue2);  // swapped order

        // Results should be identical (Newton's 3rd law symmetry)
        ((double)(cue1.Velocity - cue2.Velocity).Length())
            .Should().BeApproximately(0.0, TolTight);
        ((double)(obj1.Velocity - obj2.Velocity).Length())
            .Should().BeApproximately(0.0, TolTight);
    }
}
