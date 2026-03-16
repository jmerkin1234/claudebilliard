
namespace BilliardsPhysics.Core;

/// <summary>
/// Extension and utility methods for <see cref="Vector3"/> used throughout the physics engine.
/// All overloads that accept or return physics-relevant scalars use <see langword="double"/>
/// internally and convert at the boundary to maintain numerical accuracy.
/// </summary>
public static class Vector3Extensions
{
    // -------------------------------------------------------------------------
    // Magnitude helpers
    // -------------------------------------------------------------------------

    /// <summary>Returns the magnitude squared (avoids sqrt when only comparison needed).</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static float LengthSquared(this Vector3 v) => v.X * v.X + v.Y * v.Y + v.Z * v.Z;

    /// <summary>Returns a double-precision magnitude.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static double LengthDouble(this Vector3 v) =>
        Math.Sqrt((double)v.X * v.X + (double)v.Y * v.Y + (double)v.Z * v.Z);

    // -------------------------------------------------------------------------
    // Safe normalise (returns zero vector if near-zero length)
    // -------------------------------------------------------------------------

    /// <summary>
    /// Returns the unit vector, or <see cref="Vector3.Zero"/> if the length is below
    /// <paramref name="epsilon"/> (avoids NaN from dividing by zero).
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector3 SafeNormalize(this Vector3 v, float epsilon = 1e-10f)
    {
        float len = v.Length();
        return len < epsilon ? Vector3.Zero : v / len;
    }

    // -------------------------------------------------------------------------
    // Projection & rejection
    // -------------------------------------------------------------------------

    /// <summary>Component of <paramref name="v"/> along unit direction <paramref name="dir"/>.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector3 ProjectOnto(this Vector3 v, Vector3 dir) =>
        Vector3.Dot(v, dir) * dir;

    /// <summary>Component of <paramref name="v"/> perpendicular to <paramref name="dir"/>.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector3 RejectFrom(this Vector3 v, Vector3 dir) =>
        v - v.ProjectOnto(dir);

    // -------------------------------------------------------------------------
    // XY-plane utilities (cloth surface lives in Z=0)
    // -------------------------------------------------------------------------

    /// <summary>Returns a copy of <paramref name="v"/> with the Z component zeroed.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector3 XY(this Vector3 v) => new(v.X, v.Y, 0f);

    /// <summary>2-D length in the cloth plane (ignores Z).</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static float LengthXY(this Vector3 v) =>
        MathF.Sqrt(v.X * v.X + v.Y * v.Y);

    // -------------------------------------------------------------------------
    // Double-precision construction helpers
    // -------------------------------------------------------------------------

    /// <summary>Creates a <see cref="Vector3"/> from double-precision components.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector3 FromDoubles(double x, double y, double z) =>
        new((float)x, (float)y, (float)z);

    // -------------------------------------------------------------------------
    // Closest-point on line-segment (used by cushion geometry)
    // -------------------------------------------------------------------------

    /// <summary>
    /// Returns the closest point on segment [<paramref name="a"/>, <paramref name="b"/>]
    /// to point <paramref name="p"/>, and the normalised parameter <paramref name="t"/> ∈ [0,1].
    /// </summary>
    public static Vector3 ClosestPointOnSegment(
        Vector3 p, Vector3 a, Vector3 b, out float t)
    {
        Vector3 ab = b - a;
        float lenSq = ab.LengthSquared();

        if (lenSq < 1e-12f)
        {
            t = 0f;
            return a;
        }

        t = Math.Clamp(Vector3.Dot(p - a, ab) / lenSq, 0f, 1f);
        return a + t * ab;
    }

    // -------------------------------------------------------------------------
    // Spin-coupling helper
    // -------------------------------------------------------------------------

    /// <summary>
    /// Given angular velocity <paramref name="omega"/> and the vector from ball center
    /// to surface contact <paramref name="r"/>, returns the surface velocity contribution:
    /// <c>omega × r</c>.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector3 SpinSurfaceVelocity(Vector3 omega, Vector3 r) =>
        Vector3.Cross(omega, r);
}
