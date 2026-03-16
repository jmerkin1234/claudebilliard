
namespace BilliardsPhysics.Tests;

public sealed class TableGeometryTests
{
    private readonly TableGeometry _table = new();

    // -------------------------------------------------------------------------
    // Structure
    // -------------------------------------------------------------------------

    [Fact]
    public void Table_HasTenCushions()
    {
        _table.Cushions.Count.Should().Be(10,
            "9-ft table has 6 straight segments + 4 corner jaw segments = 10");
    }

    [Fact]
    public void Table_HasSixPockets()
    {
        _table.Pockets.Count.Should().Be(6, "9-ft table has 6 pockets");
    }

    [Fact]
    public void Cushions_AllHaveUnitNormals()
    {
        foreach (var c in _table.Cushions)
        {
            ((double)c.OutwardNormal.Length())
                .Should().BeApproximately(1.0, 1e-5,
                    $"cushion normal {c.OutwardNormal} must be unit length");
        }
    }

    [Fact]
    public void Cushions_NormalsPointInward()
    {
        // All outward normals should point toward the table center (origin)
        // Dot product of normal with negative of the segment midpoint should be positive
        foreach (var c in _table.Cushions)
        {
            var mid = (c.Start + c.End) * 0.5f;
            float dot = Vector3.Dot(c.OutwardNormal, -mid);
            dot.Should().BeGreaterThan(0f,
                $"normal of cushion at {mid} must point toward table center");
        }
    }

    // -------------------------------------------------------------------------
    // Pocket capture
    // -------------------------------------------------------------------------

    [Fact]
    public void IsPocketed_BallAtCornerPocket_ReturnsTrue()
    {
        float R = (float)PhysicsConstants.BallRadius;

        // Place ball exactly at a corner pocket center (Pocket_TR)
        var ball = BallAt(0, (float)PhysicsConstants.Pocket_TR_X, (float)PhysicsConstants.Pocket_TR_Y);

        bool result = _table.IsPocketed(ball, out var pocket);

        result.Should().BeTrue("ball at corner pocket center must be pocketed");
        pocket.Should().NotBeNull();
    }

    [Fact]
    public void IsPocketed_BallAtSidePocket_ReturnsTrue()
    {
        float R = (float)PhysicsConstants.BallRadius;

        var ball = BallAt(0, (float)PhysicsConstants.Pocket_TC_X, (float)PhysicsConstants.Pocket_TC_Y);

        _table.IsPocketed(ball, out var pocket).Should().BeTrue();
        pocket.Should().NotBeNull();
    }

    [Fact]
    public void IsPocketed_BallAtTableCenter_ReturnsFalse()
    {
        var ball = BallAt(0, 0f, 0f);

        _table.IsPocketed(ball, out var pocket).Should().BeFalse();
        pocket.Should().BeNull();
    }

    [Fact]
    public void IsPocketed_BallJustOutsidePocket_ReturnsFalse()
    {
        float W = (float)PhysicsConstants.HalfShort;
        float L = (float)PhysicsConstants.HalfLong;
        float pr = (float)PhysicsConstants.PocketRadius;

        // Place ball just beyond the pocket radius
        var ball = BallAt(0, L - (pr + 0.01f), -W);

        _table.IsPocketed(ball, out _).Should().BeFalse(
            "ball just outside pocket radius must not be pocketed");
    }

    // -------------------------------------------------------------------------
    // Special positions
    // -------------------------------------------------------------------------

    [Fact]
    public void FootSpot_IsInsideTable()
    {
        float L = (float)PhysicsConstants.HalfLong;

        _table.FootSpot.X.Should().BeInRange(-L, L);
        _table.FootSpot.Y.Should().BeApproximately(0f, 1e-4f, "foot spot must be centered on Y axis");
    }

    [Fact]
    public void HeadSpot_IsInsideTable()
    {
        float L = (float)PhysicsConstants.HalfLong;

        _table.HeadSpot.X.Should().BeInRange(-L, L);
        _table.HeadSpot.Y.Should().BeApproximately(0f, 1e-4f, "head spot must be centered on Y axis");
    }

    [Fact]
    public void FootSpot_AndHeadSpot_AreOnCenterLine()
    {
        _table.FootSpot.X.Should().BeApproximately(0f, 1e-4f,
            "foot spot must be on long (X) axis");
        _table.HeadSpot.X.Should().BeApproximately(0f, 1e-4f,
            "head spot must be on long (X) axis");
    }

    [Fact]
    public void FootSpot_AndHeadSpot_AreSymmetric()
    {
        _table.FootSpot.X.Should().BeApproximately(-_table.HeadSpot.X, (float)Tol,
            "foot and head spots must be symmetric about table center on X axis");
    }
}
