
namespace BilliardsPhysics.Tests;

/// <summary>
/// Shared factory helpers and numeric tolerances for all test classes.
/// </summary>
internal static class TestHelpers
{
    // -------------------------------------------------------------------------
    // Tolerances
    // -------------------------------------------------------------------------

    /// <summary>General floating-point tolerance for physics assertions (1 µm or µm/s).</summary>
    public const double Tol = 1e-4;

    /// <summary>Tight tolerance for energy/momentum conservation checks.</summary>
    public const double TolTight = 1e-3;

    /// <summary>Loose tolerance for angle comparisons (0.1°).</summary>
    public const double TolAngle = 0.002;   // ~0.1 degrees in radians

    // -------------------------------------------------------------------------
    // Ball factories
    // -------------------------------------------------------------------------

    /// <summary>Creates a ball at rest at a given position.</summary>
    public static BallState BallAt(int id, float x, float y, float z = (float)PhysicsConstants.BallRadius)
        => new()
        {
            Id       = id,
            Position = new Vector3(x, y, z),
            State    = MotionState.Stationary,
        };

    /// <summary>Creates a sliding ball with given velocity.</summary>
    public static BallState SlidingBall(int id, float x, float y, float vx, float vy)
        => new()
        {
            Id       = id,
            Position = new Vector3(x, y, (float)PhysicsConstants.BallRadius),
            Velocity = new Vector3(vx, vy, 0f),
            State    = MotionState.Sliding,
        };

    /// <summary>Creates a rolling ball (ω consistent with V, no-slip).</summary>
    public static BallState RollingBall(int id, float x, float y, float vx, float vy)
    {
        float R = (float)PhysicsConstants.BallRadius;
        // Pure roll: ω = (1/R)(ẑ × V) → (vy/R, −vx/R, 0)
        return new()
        {
            Id              = id,
            Position        = new Vector3(x, y, R),
            Velocity        = new Vector3(vx, vy, 0f),
            AngularVelocity = new Vector3(vy / R, -vx / R, 0f),
            State           = MotionState.Rolling,
        };
    }

    // -------------------------------------------------------------------------
    // Numeric helpers
    // -------------------------------------------------------------------------

    public static double Speed(BallState b) =>
        Math.Sqrt((double)b.Velocity.X * b.Velocity.X +
                  (double)b.Velocity.Y * b.Velocity.Y);

    public static double KineticEnergy(BallState b)
    {
        double m = PhysicsConstants.BallMass;
        double I = PhysicsConstants.BallInertia;
        double v2 = b.Velocity.LengthSquared();
        double w2 = b.AngularVelocity.LengthSquared();
        return 0.5 * m * v2 + 0.5 * I * w2;
    }

    public static Vector3 LinearMomentum(BallState b) =>
        b.Velocity * (float)PhysicsConstants.BallMass;

    public static Vector3 TotalLinearMomentum(params BallState[] balls)
    {
        var sum = Vector3.Zero;
        foreach (var b in balls) sum += LinearMomentum(b);
        return sum;
    }
}
