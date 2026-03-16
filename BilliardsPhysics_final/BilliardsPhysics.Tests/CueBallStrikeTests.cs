
namespace BilliardsPhysics.Tests;

public sealed class CueBallStrikeTests
{
    private static readonly double R = PhysicsConstants.BallRadius;
    private static readonly Vector3 StrikeRight = Vector3.UnitX;  // default strike direction

    // -------------------------------------------------------------------------
    // Center strike: no spin, no squirt
    // -------------------------------------------------------------------------

    [Fact]
    public void Apply_CenterStrike_ProducesNoSpin()
    {
        var cue = BallAt(0, 0f, 0f);

        var result = CueBallStrike.Apply(cue, StrikeRight, force: 50.0, tipOffsetA: 0, tipOffsetB: 0);

        ((double)cue.AngularVelocity.Length())
            .Should().BeApproximately(0.0, Tol, "center hit must produce zero spin");
    }

    [Fact]
    public void Apply_CenterStrike_ProducesZeroSquirt()
    {
        var cue = BallAt(0, 0f, 0f);

        var result = CueBallStrike.Apply(cue, StrikeRight, force: 50.0, tipOffsetA: 0, tipOffsetB: 0);

        result.SquirtAngleRadians.Should().BeApproximately(0.0, TolAngle,
            "center hit must produce zero squirt");
    }

    [Fact]
    public void Apply_CenterStrike_VelocityAlongStrikeDirection()
    {
        var cue = BallAt(0, 0f, 0f);

        CueBallStrike.Apply(cue, StrikeRight, force: 50.0, tipOffsetA: 0, tipOffsetB: 0);

        cue.Velocity.X.Should().BeGreaterThan(0f, "ball must move in strike direction");
        Math.Abs(cue.Velocity.Y).Should().BeLessThan(0.001f, "no lateral velocity for center hit");
    }

    [Fact]
    public void Apply_ForceScalesVelocity_Linearly()
    {
        var cue1 = BallAt(0, 0f, 0f);
        var cue2 = BallAt(0, 0f, 0f);

        CueBallStrike.Apply(cue1, StrikeRight, force:  50.0, tipOffsetA: 0, tipOffsetB: 0);
        CueBallStrike.Apply(cue2, StrikeRight, force: 100.0, tipOffsetA: 0, tipOffsetB: 0);

        double ratio = cue2.Velocity.X / cue1.Velocity.X;
        ratio.Should().BeApproximately(2.0, 0.001, "velocity scales linearly with force");
    }

    // -------------------------------------------------------------------------
    // Topspin: positive B offset
    // -------------------------------------------------------------------------

    [Fact]
    public void Apply_TopspinStrike_ProducesForwardSpin()
    {
        var cue = BallAt(0, 0f, 0f);
        double topOffset = R * 0.5;  // hit above center

        CueBallStrike.Apply(cue, StrikeRight, force: 50.0, tipOffsetA: 0, tipOffsetB: topOffset);

        // Striking above center in +X direction: ω_y should be negative (topspin for +X motion)
        ((double)cue.AngularVelocity.Y)
            .Should().BeLessThan(0.0, "above-center hit creates topspin (negative ω_y for +X motion)");
    }

    // -------------------------------------------------------------------------
    // Draw (backspin): negative B offset
    // -------------------------------------------------------------------------

    [Fact]
    public void Apply_DrawStrike_ProducesBackspin()
    {
        var cue = BallAt(0, 0f, 0f);
        double drawOffset = -R * 0.5;  // hit below center

        CueBallStrike.Apply(cue, StrikeRight, force: 50.0, tipOffsetA: 0, tipOffsetB: drawOffset);

        ((double)cue.AngularVelocity.Y)
            .Should().BeGreaterThan(0.0, "below-center hit creates backspin (positive ω_y for +X motion)");
    }

    // -------------------------------------------------------------------------
    // Side spin: A offset → squirt
    // -------------------------------------------------------------------------

    [Fact]
    public void Apply_RightSideSpin_ProducesSquirtToLeft()
    {
        var cue = BallAt(0, 0f, 0f);
        double rightOffset = R * 0.3;  // hit right of center

        var result = CueBallStrike.Apply(cue, StrikeRight, force: 50.0,
            tipOffsetA: rightOffset, tipOffsetB: 0);

        result.SquirtAngleRadians.Should().BeGreaterThan(0.0,
            "right tip offset produces positive squirt angle");

        // Actual direction should deflect left (−Y component in result)
        result.ActualDirection.Y.Should().BeLessThan(0f,
            "right tip offset deflects cue ball to the left");
    }

    [Fact]
    public void Apply_LeftSideSpin_ProducesSquirtToRight()
    {
        var cue = BallAt(0, 0f, 0f);
        double leftOffset = -R * 0.3;

        var result = CueBallStrike.Apply(cue, StrikeRight, force: 50.0,
            tipOffsetA: leftOffset, tipOffsetB: 0);

        result.SquirtAngleRadians.Should().BeLessThan(0.0);
        result.ActualDirection.Y.Should().BeGreaterThan(0f,
            "left tip offset deflects cue ball to the right");
    }

    [Fact]
    public void Apply_SquirtAngle_ScalesWithOffset()
    {
        var cue1 = BallAt(0, 0f, 0f);
        var cue2 = BallAt(0, 0f, 0f);

        var r1 = CueBallStrike.Apply(cue1, StrikeRight, force: 50.0, tipOffsetA: R * 0.2, tipOffsetB: 0);
        var r2 = CueBallStrike.Apply(cue2, StrikeRight, force: 50.0, tipOffsetA: R * 0.4, tipOffsetB: 0);

        r2.SquirtAngleRadians.Should().BeGreaterThan(r1.SquirtAngleRadians,
            "larger tip offset produces larger squirt angle");
    }

    // -------------------------------------------------------------------------
    // Offset clamping
    // -------------------------------------------------------------------------

    [Fact]
    public void Apply_ExcessiveOffset_IsClampedToMaximum()
    {
        var cue = BallAt(0, 0f, 0f);

        // Should not throw, should clamp to ~0.99 * R
        var act = () => CueBallStrike.Apply(cue, StrikeRight, force: 50.0,
            tipOffsetA: 1.0,   // way beyond R
            tipOffsetB: -1.0);

        act.Should().NotThrow("extreme offsets must be clamped, not cause errors");
    }

    // -------------------------------------------------------------------------
    // State: ball always enters Sliding after strike
    // -------------------------------------------------------------------------

    [Fact]
    public void Apply_AlwaysSetsStateToSliding()
    {
        var cue = BallAt(0, 0f, 0f);
        cue.State = MotionState.Stationary;

        CueBallStrike.Apply(cue, StrikeRight, force: 30.0, tipOffsetA: 0, tipOffsetB: 0);

        cue.State.Should().Be(MotionState.Sliding,
            "any strike must set the ball to Sliding state");
    }

    // -------------------------------------------------------------------------
    // Non-default strike direction
    // -------------------------------------------------------------------------

    [Fact]
    public void Apply_DiagonalStrike_VelocityAlignedWithActualDirection()
    {
        var cue = BallAt(0, 0f, 0f);
        var dir = new Vector3(1f, 1f, 0f);  // 45° diagonal

        var result = CueBallStrike.Apply(cue, dir, force: 50.0, tipOffsetA: 0, tipOffsetB: 0);

        // Velocity should be parallel to actual direction (no squirt since a=0)
        float vx = cue.Velocity.X;
        float vy = cue.Velocity.Y;
        float dx = result.ActualDirection.X;
        float dy = result.ActualDirection.Y;

        // Cross product of 2D vectors should be ~0 if parallel
        double cross = (double)vx * dy - (double)vy * dx;
        cross.Should().BeApproximately(0.0, TolTight,
            "velocity must be parallel to actual direction for center strike");
    }
}
