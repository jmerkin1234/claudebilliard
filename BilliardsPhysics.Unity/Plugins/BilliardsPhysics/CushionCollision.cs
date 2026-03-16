using BilliardsPhysics.Table;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using BilliardsPhysics.Core;


namespace BilliardsPhysics.Collision;

/// <summary>
/// Resolves ball–cushion collisions.
///
/// <para>
/// Each rail is modelled as a <see cref="CushionSegment"/> (line segment + outward normal).
/// When a ball's centre approaches within R of the segment, a collision is triggered.
/// </para>
///
/// <para>
/// The restitution model follows Marlow (1994): the normal-to-rail restitution e_y
/// depends on contact height h (height of ball centre at contact, as fraction of 2R).
/// The tangential (along-rail) restitution e_x ≈ 0.98 (low friction along rail face).
/// </para>
/// </summary>
public static class CushionCollision
{
    private static readonly double s_R  = PhysicsConstants.BallRadius;
    private static readonly double s_m  = PhysicsConstants.BallMass;
    private static readonly double s_I  = PhysicsConstants.BallInertia;
    private static readonly double s_μ  = PhysicsConstants.MuCushion;
    private static readonly double s_ex = PhysicsConstants.RestitutionCushionTangential;

    // -------------------------------------------------------------------------
    // Cushion proximity test (discrete — called after each substep)
    // -------------------------------------------------------------------------

    /// <summary>
    /// Checks all cushions against <paramref name="ball"/> and resolves any penetration.
    /// Call once per ball per substep (after position has been updated).
    /// </summary>
    /// <param name="ball">Ball to test. Modified in place if collision found.</param>
    /// <param name="cushions">All rail segments for this table.</param>
    public static void ResolveAll(BallState ball, IReadOnlyList<CushionSegment> cushions)
    {
        if (!ball.IsActive) return;

        foreach (var cushion in cushions)
            TryResolve(ball, cushion);
    }

    // -------------------------------------------------------------------------
    // Single cushion test + resolution
    // -------------------------------------------------------------------------

    private static void TryResolve(BallState ball, CushionSegment cushion)
    {
        // Closest point on the cushion line to the ball centre
        var closest = Vector3Extensions.ClosestPointOnSegment(
            ball.Position, cushion.Start, cushion.End, out _);

        var delta = ball.Position - closest;
        float dist = delta.Length();

        if (dist >= (float)s_R) return;   // no contact

        // ------------------------------------------------------------------
        // 1. Depenetrate: push ball back so it sits exactly at R from cushion
        // ------------------------------------------------------------------
        var nHat = dist > 1e-6f
            ? delta / dist
            : cushion.OutwardNormal;  // fallback if perfectly on the line

        float penetration = (float)s_R - dist;
        ball.Position += nHat * penetration;

        // ------------------------------------------------------------------
        // 2. Determine contact height → restitution e_y
        //
        //    In a regulation table the cushion nose is at height ≈ 0.635 * 2R.
        //    We use the ball's Z position (assumed 0 = cloth surface, Z = R
        //    when resting) to determine whether the cushion nose catches the
        //    ball low, nominal, or high.
        //
        //    h = ball centre Z / (2R)  … on a flat table this is always 0.5,
        //    but the field is kept open for table-tilt or ball-on-ball stacking
        //    extensions.
        // ------------------------------------------------------------------
        double h = (double)ball.Position.Z / (2.0 * s_R);
        double ey = CushionRestitution(h);

        // ------------------------------------------------------------------
        // 3. Decompose velocity into normal and tangential components
        //    n̂ = outward normal from cushion (same direction we used above)
        // ------------------------------------------------------------------
        var vN = nHat * Vector3.Dot(ball.Velocity, nHat);   // component into cushion
        var vT = ball.Velocity - vN;                         // component along rail

        float vNdotN = Vector3.Dot(ball.Velocity, nHat);

        // Only resolve if ball is moving toward the cushion
        if (vNdotN >= 0f) return;

        // ------------------------------------------------------------------
        // 4. Apply restitution + tangential friction impulse
        //
        //    Reflected normal velocity: v_n' = −e_y * v_n
        //    Tangential impulse (Coulomb): reduce v_t by min(μ*|Δv_n|, |v_t|)
        // ------------------------------------------------------------------
        var vNreflected = -nHat * (float)(ey * (double)Math.Abs(vNdotN));

        // Tangential relative velocity (ball surface vs. cushion, cushion is stationary)
        var rContact = -nHat * (float)s_R;  // ball center → contact point
        var vSurface = ball.Velocity + Vector3.Cross(ball.AngularVelocity, rContact);
        var vSurfaceT = vSurface - nHat * Vector3.Dot(vSurface, nHat);

        float vSurfTMag = vSurfaceT.Length();
        Vector3 vTnew = vT * (float)s_ex;  // tangential restitution along rail

        Vector3 angularDelta = Vector3.Zero;

        if (vSurfTMag > 1e-6f)
        {
            // Tangential friction impulse (affects both linear and angular)
            var tHat = -vSurfaceT / vSurfTMag;  // direction opposing surface slip

            // Effective mass for tangential direction
            var rCxT = Vector3.Cross(rContact, tHat);
            double denomT = 1.0 / s_m + (double)rCxT.LengthSquared() / s_I;

            double deltaVn = (double)Math.Abs(vNdotN) * (1.0 + ey);
            double JtMax   = (double)vSurfTMag / denomT;
            double JtFric  = s_μ * s_m * deltaVn;
            double Jt      = Math.Min(JtMax, JtFric);

            vTnew += tHat * (float)(Jt / s_m);
            angularDelta = Vector3.Cross(rContact, tHat * (float)Jt) / (float)s_I;
        }

        ball.Velocity        = vNreflected + vTnew;
        ball.AngularVelocity += angularDelta;

        // Re-classify state
        ball.State = ball.Velocity.LengthSquared() < (float)(PhysicsConstants.VelocityEpsilon * PhysicsConstants.VelocityEpsilon)
            ? MotionState.Stationary : MotionState.Sliding;
    }

    // -------------------------------------------------------------------------
    // Height-dependent restitution profile (Marlow 1994)
    // -------------------------------------------------------------------------

    /// <summary>
    /// Returns the normal-to-cushion restitution for a given contact height fraction h.
    /// Linearly interpolates between the three profile points.
    /// </summary>
    private static double CushionRestitution(double h)
    {
        const double hLow  = PhysicsConstants.CushionHeightLow;
        const double hNom  = PhysicsConstants.CushionHeightNominal;
        const double hHigh = PhysicsConstants.CushionHeightHigh;
        const double eLow  = PhysicsConstants.RestitutionCushionLow;
        const double eNom  = PhysicsConstants.RestitutionCushionNominal;
        const double eHigh = PhysicsConstants.RestitutionCushionHigh;

        if (h <= hLow)  return eLow;
        if (h <= hNom)  return Lerp(eLow,  eNom,  (h - hLow)  / (hNom  - hLow));
        if (h <= hHigh) return Lerp(eNom,  eHigh, (h - hNom)  / (hHigh - hNom));
        return eHigh;
    }

    private static double Lerp(double a, double b, double t) => a + t * (b - a);
}
