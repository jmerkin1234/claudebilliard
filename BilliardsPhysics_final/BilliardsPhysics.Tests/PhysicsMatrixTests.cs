namespace BilliardsPhysics.Tests;

/// <summary>
/// Parameterised matrix tests covering physics edge cases that require
/// sweeping across angles, speeds, and offset values rather than a single scenario.
/// </summary>
public sealed class PhysicsMatrixTests
{
    // -------------------------------------------------------------------------
    // CCD: collision detected across a range of closing speeds
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(0.5)]
    [InlineData(1.0)]
    [InlineData(2.0)]
    [InlineData(5.0)]
    [InlineData(10.0)]
    [InlineData(20.0)]   // very hard break speed
    public void CCD_HeadOn_DetectsCollisionAcrossClosingSpeeds(double closingSpeed)
    {
        double R   = PhysicsConstants.BallRadius;
        double gap = 4.0 * R;   // 2 ball-diameters separation

        var a = new BallState
        {
            Id = 0, IsActive = true,
            Position        = new Vector3(0f, 0f, (float)R),
            Velocity        = new Vector3((float)(closingSpeed * 0.5), 0f, 0f),
            State           = MotionState.Sliding
        };
        var b = new BallState
        {
            Id = 1, IsActive = true,
            Position        = new Vector3((float)(gap + 2 * R), 0f, (float)R),
            Velocity        = new Vector3(-(float)(closingSpeed * 0.5), 0f, 0f),
            State           = MotionState.Sliding
        };

        bool hit = CCD.BallBallTest(a, b, 10.0, out double toi);

        hit.Should().BeTrue($"closing speed {closingSpeed} m/s must produce a collision");
        toi.Should().BeInRange(0.0, 10.0);
        // Expected TOI: gap / closingSpeed
        double expected = gap / closingSpeed;
        toi.Should().BeApproximately(expected, 1e-3);
    }

    // -------------------------------------------------------------------------
    // BallBallCollision: momentum conserved at all cut angles
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(0f)]      // head-on
    [InlineData(15f)]
    [InlineData(30f)]
    [InlineData(45f)]
    [InlineData(60f)]
    [InlineData(75f)]
    public void BallBallCollision_MomentumConservedAtAllCutAngles(float cutDegrees)
    {
        double R   = PhysicsConstants.BallRadius;
        float  Dia = (float)(2 * R);
        float  rad = cutDegrees * MathF.PI / 180f;

        // Object ball offset by cut angle
        float objX = Dia * MathF.Cos(rad);
        float objY = Dia * MathF.Sin(rad);

        var cue = new BallState
        {
            Id = 0, IsActive = true,
            Position = new Vector3(0f, 0f, (float)R),
            Velocity = new Vector3(2f, 0f, 0f),
            State    = MotionState.Sliding
        };
        var obj = new BallState
        {
            Id = 1, IsActive = true,
            Position = new Vector3(objX, objY, (float)R),
            State    = MotionState.Stationary
        };

        var p0 = TotalLinearMomentum(cue, obj);
        BallBallCollision.Resolve(cue, obj);
        var p1 = TotalLinearMomentum(cue, obj);

        ((double)(p1 - p0).Length()).Should().BeApproximately(0.0, TolTight,
            $"momentum must be conserved at {cutDegrees}° cut angle");
    }

    // -------------------------------------------------------------------------
    // BallBallCollision: KE always decreases (inelastic) at all cut angles
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(0f)]
    [InlineData(20f)]
    [InlineData(45f)]
    [InlineData(70f)]
    public void BallBallCollision_KEDecreases_AtAllCutAngles(float cutDegrees)
    {
        double R   = PhysicsConstants.BallRadius;
        float  Dia = (float)(2 * R);
        float  rad = cutDegrees * MathF.PI / 180f;

        var cue = new BallState
        {
            Id = 0, IsActive = true,
            Position = new Vector3(0f, 0f, (float)R),
            Velocity = new Vector3(2f, 0f, 0f),
            State    = MotionState.Sliding
        };
        var obj = new BallState
        {
            Id = 1, IsActive = true,
            Position = new Vector3(Dia * MathF.Cos(rad), Dia * MathF.Sin(rad), (float)R),
            State    = MotionState.Stationary
        };

        double ke0 = KineticEnergy(cue) + KineticEnergy(obj);
        BallBallCollision.Resolve(cue, obj);
        double ke1 = KineticEnergy(cue) + KineticEnergy(obj);

        ke1.Should().BeLessThan(ke0,
            $"KE must decrease (e=0.95) at {cutDegrees}° cut angle");
    }

    // -------------------------------------------------------------------------
    // CueBallStrike: squirt angle increases monotonically with tip offset
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(0.0)]
    [InlineData(0.1)]
    [InlineData(0.2)]
    [InlineData(0.3)]
    [InlineData(0.5)]
    [InlineData(0.7)]
    [InlineData(0.9)]
    public void CueBallStrike_SquirtAngle_MonotonicallyIncreases_WithOffset(double offsetFraction)
    {
        double R = PhysicsConstants.BallRadius;
        double a = R * offsetFraction;
        double aSmall = R * Math.Max(0, offsetFraction - 0.1);

        var cue1 = BallAt(0, 0f, 0f);
        var cue2 = BallAt(0, 0f, 0f);

        var r1 = CueBallStrike.Apply(cue1, Vector3.UnitX, 50.0, tipOffsetA: aSmall, tipOffsetB: 0);
        var r2 = CueBallStrike.Apply(cue2, Vector3.UnitX, 50.0, tipOffsetA: a,      tipOffsetB: 0);

        r2.SquirtAngleRadians.Should().BeGreaterThanOrEqualTo(r1.SquirtAngleRadians,
            $"squirt must increase as offset increases from {aSmall:F4} to {a:F4} m");
    }

    // -------------------------------------------------------------------------
    // BallDynamics: final rolling speed proportional to initial speed
    // (energy scaling: faster balls roll further before stopping)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(0.5f)]
    [InlineData(1.0f)]
    [InlineData(2.0f)]
    [InlineData(4.0f)]
    public void BallDynamics_FasterBall_TakesLongerToStop(float initialSpeed)
    {
        double dt = PhysicsConstants.FixedTimeStep;

        var ball = RollingBall(0, 0f, 0f, initialSpeed, 0f);
        int stepsToStop = 0;

        for (int i = 0; i < 1_000_000; i++)
        {
            BallDynamics.Integrate(ball, dt);
            stepsToStop++;
            if (ball.State == MotionState.Stationary) break;
        }

        // Store result keyed by speed — just verify faster == more steps
        // (use the [Theory] to assert ordering via a known relationship)
        // Rolling deceleration: a = μ_r * g → t_stop = v0 / (μ_r * g)
        double expected = initialSpeed / (PhysicsConstants.MuRoll * PhysicsConstants.Gravity);
        double actual   = stepsToStop * dt;

        // Actual stop time should be within 20% of the analytic estimate
        actual.Should().BeApproximately(expected, expected * 0.20,
            $"stop time for v0={initialSpeed} m/s should be ≈ {expected:F2}s");
    }

    // -------------------------------------------------------------------------
    // Cushion bounce: angle of incidence ≈ angle of reflection (along rail)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(30f)]
    [InlineData(45f)]
    [InlineData(60f)]
    public void CushionCollision_AngleOfReflection_ApproximatesIncidenceAngle(float incomingAngleDeg)
    {
        // Ball hitting a bottom rail (Y = 0, normal = +Y) at varying angles.
        // Tangential (X) restitution ≈ 0.98, normal (Y) restitution varies.
        // The reflection angle won't be exact (restitution difference), but
        // should be within a reasonable band of the incidence angle.
        float R   = (float)PhysicsConstants.BallRadius;
        float rad = incomingAngleDeg * MathF.PI / 180f;

        float speed = 2.0f;
        float vx    =  speed * MathF.Cos(rad);   // along rail
        float vy    = -speed * MathF.Sin(rad);   // toward rail

        var ball = new BallState
        {
            Id = 0, IsActive = true,
            Position = new Vector3(0f, R * 0.99f, R),
            Velocity = new Vector3(vx, vy, 0f),
            State    = MotionState.Sliding
        };

        var rail = new CushionSegment(
            new Vector3(-1f, 0f, 0f),
            new Vector3( 1f, 0f, 0f),
            new Vector3( 0f, 1f, 0f));

        CushionCollision.ResolveAll(ball, [rail]);

        // After bounce, Vy must be positive (reflected), Vx same sign
        ball.Velocity.Y.Should().BePositive($"ball must reflect off rail at {incomingAngleDeg}°");
        Math.Sign(ball.Velocity.X).Should().Be(Math.Sign(vx),
            "tangential direction must be preserved through cushion bounce");

        // Reflection angle should be within 30° of incidence (accounting for restitution difference)
        float incidenceAngle   = MathF.Atan2(MathF.Abs(vy), MathF.Abs(vx)) * 180f / MathF.PI;
        float reflectionAngle  = MathF.Atan2(ball.Velocity.Y, MathF.Abs(ball.Velocity.X)) * 180f / MathF.PI;
        float angleDiff        = MathF.Abs(reflectionAngle - incidenceAngle);

        angleDiff.Should().BeLessThan(30f,
            $"reflection at {incomingAngleDeg}° should be within 30° of incidence (got reflection {reflectionAngle:F1}°)");
    }

    // -------------------------------------------------------------------------
    // Simulation: pocket all 6 pocket positions are reachable
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData( 0,  1)]   // foot-left corner
    [InlineData( 1,  1)]   // foot-right corner
    [InlineData( 2,  1)]   // head-left corner
    [InlineData( 3,  1)]   // head-right corner
    [InlineData( 4,  0)]   // left side
    [InlineData( 5,  0)]   // right side
    public void Simulation_BallCanReachAllSixPockets(int pocketIndex, int _unused)
    {
        var sim  = new Simulation();
        var ball = new BallState
        {
            Id       = 0,
            IsActive = true,
            Position = sim.Table.Pockets[pocketIndex].Center with
                       { Z = (float)PhysicsConstants.BallRadius },
            State    = MotionState.Stationary
        };

        sim.AddBall(ball);
        sim.Step(PhysicsConstants.FixedTimeStep);

        ball.IsActive.Should().BeFalse(
            $"ball placed at pocket {pocketIndex} center must be pocketed");
        sim.PocketEvents.Should().ContainSingle(e => e.Ball.Id == 0);
    }
}
