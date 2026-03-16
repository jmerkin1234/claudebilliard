namespace BilliardsPhysics.Tests;

public sealed class Vector3ExtensionsTests
{
    // -------------------------------------------------------------------------
    // LengthSquared
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(3f, 4f, 0f, 25f)]
    [InlineData(1f, 0f, 0f,  1f)]
    [InlineData(0f, 0f, 0f,  0f)]
    [InlineData(1f, 1f, 1f,  3f)]
    public void LengthSquared_ReturnsCorrectValue(float x, float y, float z, float expected)
    {
        var v = new Vector3(x, y, z);
        v.LengthSquared().Should().BeApproximately(expected, 1e-5f);
    }

    // -------------------------------------------------------------------------
    // LengthDouble
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(3.0f, 4.0f, 0.0f, 5.0)]
    [InlineData(0.0f, 0.0f, 0.0f, 0.0)]
    [InlineData(1.0f, 0.0f, 0.0f, 1.0)]
    public void LengthDouble_ReturnsDoublePrecisionMagnitude(float x, float y, float z, double expected)
    {
        var v = new Vector3(x, y, z);
        v.LengthDouble().Should().BeApproximately(expected, 1e-9);
    }

    // -------------------------------------------------------------------------
    // SafeNormalize
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(3f, 0f, 0f)]
    [InlineData(0f, 5f, 0f)]
    [InlineData(1f, 1f, 1f)]
    [InlineData(0.001f, 0f, 0f)]
    public void SafeNormalize_NonZeroVector_ReturnsUnitVector(float x, float y, float z)
    {
        var v = new Vector3(x, y, z).SafeNormalize();
        ((double)v.Length()).Should().BeApproximately(1.0, 1e-5, "normalized vector must have unit length");
    }

    [Fact]
    public void SafeNormalize_ZeroVector_ReturnsZero()
    {
        var v = Vector3.Zero.SafeNormalize();
        v.Should().Be(Vector3.Zero, "zero vector SafeNormalize must return zero, not NaN");
    }

    [Fact]
    public void SafeNormalize_NearZeroVector_ReturnsZero()
    {
        var v = new Vector3(1e-12f, 0f, 0f).SafeNormalize();
        v.Should().Be(Vector3.Zero);
    }

    // -------------------------------------------------------------------------
    // ProjectOnto / RejectFrom orthogonality
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(3f, 4f, 0f,  1f, 0f, 0f)]   // project onto X axis
    [InlineData(3f, 4f, 0f,  0f, 1f, 0f)]   // project onto Y axis
    [InlineData(1f, 1f, 1f,  1f, 0f, 0f)]
    public void ProjectOnto_PlusRejectFrom_ReconstructsOriginal(
        float vx, float vy, float vz,
        float dx, float dy, float dz)
    {
        var v   = new Vector3(vx, vy, vz);
        var dir = new Vector3(dx, dy, dz).SafeNormalize();

        var proj   = v.ProjectOnto(dir);
        var reject = v.RejectFrom(dir);

        var reconstructed = proj + reject;
        ((double)(reconstructed - v).Length()).Should().BeApproximately(0.0, 1e-5,
            "project + reject must equal original vector");
    }

    [Theory]
    [InlineData(3f, 4f, 0f,  1f, 0f, 0f)]
    [InlineData(1f, 2f, 3f,  0f, 1f, 0f)]
    public void RejectFrom_IsPerpendicularToDirection(
        float vx, float vy, float vz,
        float dx, float dy, float dz)
    {
        var v    = new Vector3(vx, vy, vz);
        var dir  = new Vector3(dx, dy, dz).SafeNormalize();
        var rej  = v.RejectFrom(dir);

        float dot = Vector3.Dot(rej, dir);
        ((double)dot).Should().BeApproximately(0.0, 1e-5,
            "rejection must be perpendicular to the direction vector");
    }

    // -------------------------------------------------------------------------
    // XY zeroes Z
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(1f, 2f,  5f)]
    [InlineData(0f, 0f, -3f)]
    [InlineData(9f, 8f,  0f)]
    public void XY_ZerosZComponent(float x, float y, float z)
    {
        var v = new Vector3(x, y, z).XY();
        v.X.Should().BeApproximately(x, 1e-6f);
        v.Y.Should().BeApproximately(y, 1e-6f);
        v.Z.Should().BeApproximately(0f, 1e-6f);
    }

    // -------------------------------------------------------------------------
    // LengthXY ignores Z
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(3f, 4f,  99f, 5f)]   // ignores Z=99
    [InlineData(1f, 0f,  -5f, 1f)]
    [InlineData(0f, 0f,   1f, 0f)]
    public void LengthXY_IgnoresZComponent(float x, float y, float z, float expectedLen)
    {
        float len = new Vector3(x, y, z).LengthXY();
        ((double)len).Should().BeApproximately(expectedLen, 1e-5);
    }

    // -------------------------------------------------------------------------
    // FromDoubles round-trips
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(1.0, 2.0, 3.0)]
    [InlineData(-0.5, 0.0, 1e-3)]
    public void FromDoubles_ProducesCorrectVector(double x, double y, double z)
    {
        var v = Vector3Extensions.FromDoubles(x, y, z);
        ((double)v.X).Should().BeApproximately(x, 1e-6);
        ((double)v.Y).Should().BeApproximately(y, 1e-6);
        ((double)v.Z).Should().BeApproximately(z, 1e-6);
    }

    // -------------------------------------------------------------------------
    // ClosestPointOnSegment
    // -------------------------------------------------------------------------

    [Fact]
    public void ClosestPointOnSegment_PointAboveMidpoint_ReturnsMidpoint()
    {
        // Segment along X from 0 to 2, point at (1, 5, 0) — closest is (1, 0, 0)
        var p = new Vector3(1f, 5f, 0f);
        var a = new Vector3(0f, 0f, 0f);
        var b = new Vector3(2f, 0f, 0f);

        var closest = Vector3Extensions.ClosestPointOnSegment(p, a, b, out float t);

        ((double)closest.X).Should().BeApproximately(1.0, 1e-5);
        ((double)closest.Y).Should().BeApproximately(0.0, 1e-5);
        ((double)t).Should().BeApproximately(0.5, 1e-5);
    }

    [Fact]
    public void ClosestPointOnSegment_PointBeyondEnd_ClampsToEndpoint()
    {
        var p = new Vector3(5f, 0f, 0f);  // beyond b
        var a = new Vector3(0f, 0f, 0f);
        var b = new Vector3(2f, 0f, 0f);

        var closest = Vector3Extensions.ClosestPointOnSegment(p, a, b, out float t);

        ((double)t).Should().BeApproximately(1.0, 1e-5, "t must be clamped to 1 at the end");
        ((double)(closest - b).Length()).Should().BeApproximately(0.0, 1e-5);
    }

    [Fact]
    public void ClosestPointOnSegment_PointBeforeStart_ClampsToStart()
    {
        var p = new Vector3(-3f, 0f, 0f);  // before a
        var a = new Vector3(0f, 0f, 0f);
        var b = new Vector3(2f, 0f, 0f);

        var closest = Vector3Extensions.ClosestPointOnSegment(p, a, b, out float t);

        ((double)t).Should().BeApproximately(0.0, 1e-5, "t must be clamped to 0 at the start");
        ((double)(closest - a).Length()).Should().BeApproximately(0.0, 1e-5);
    }

    [Fact]
    public void ClosestPointOnSegment_DegenerateSegment_ReturnsStart()
    {
        // Zero-length segment — should return start without NaN
        var p = new Vector3(1f, 1f, 1f);
        var a = new Vector3(0f, 0f, 0f);

        var closest = Vector3Extensions.ClosestPointOnSegment(p, a, a, out float t);

        float.IsNaN(closest.X).Should().BeFalse("degenerate segment must not produce NaN");
        ((double)t).Should().BeApproximately(0.0, 1e-5);
    }

    // -------------------------------------------------------------------------
    // SpinSurfaceVelocity: ω × r
    // -------------------------------------------------------------------------

    [Fact]
    public void SpinSurfaceVelocity_PureTopspinAboutY_GivesCorrectSurfaceVelocity()
    {
        // ω = (0, −10, 0) rad/s (topspin for ball moving in +X)
        // r = (0, 0, −R) (contact point below center)
        // ω × r = (−10, 0, 0) × (0, 0, −R) = ... let's compute:
        // cross((0, -10, 0), (0, 0, -R)) = (-10*(-R) - 0*0, 0*0 - 0*(-R), 0*0 - (-10)*0)
        //                                = (10R, 0, 0)
        float R = (float)PhysicsConstants.BallRadius;
        var omega = new Vector3(0f, -10f, 0f);
        var r     = new Vector3(0f,   0f, -R);

        var result = Vector3Extensions.SpinSurfaceVelocity(omega, r);

        ((double)result.X).Should().BeApproximately(10.0 * R, 1e-5);
        ((double)result.Y).Should().BeApproximately(0.0,      1e-5);
        ((double)result.Z).Should().BeApproximately(0.0,      1e-5);
    }

    [Fact]
    public void SpinSurfaceVelocity_ZeroOmega_ReturnsZero()
    {
        var result = Vector3Extensions.SpinSurfaceVelocity(Vector3.Zero, Vector3.UnitX);
        result.Should().Be(Vector3.Zero);
    }
}
