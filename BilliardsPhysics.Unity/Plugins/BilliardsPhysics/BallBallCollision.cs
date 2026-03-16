using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using BilliardsPhysics.Core;


namespace BilliardsPhysics.Collision;

/// <summary>
/// Resolves ball–ball collisions using an impulse-based solver that models both
/// the normal restitution component and the tangential <em>throw</em> component
/// (Mathavan et al. 2010, §4).
///
/// <para>
/// <b>Throw</b> arises because, at the instant of contact, the two ball surfaces
/// have relative tangential velocity (due to spin and/or oblique approach angle).
/// Coulomb friction at the contact point transfers a tangential impulse, which:
/// <list type="bullet">
///   <item>Deflects the object ball (throw angle).</item>
///   <item>Affects cue-ball angular velocity (topspin, draw, side spin transfer).</item>
/// </list>
/// </para>
/// </summary>
public static class BallBallCollision
{
    private static readonly double s_m  = PhysicsConstants.BallMass;
    private static readonly double s_I  = PhysicsConstants.BallInertia;
    private static readonly double s_R  = PhysicsConstants.BallRadius;
    private static readonly double s_e  = PhysicsConstants.RestitutionBallBall;
    private static readonly double s_μ  = PhysicsConstants.MuBallBall;

    /// <summary>
    /// Applies the collision impulse to both balls at the exact moment of contact.
    /// Caller must have already advanced both balls to the time of impact (TOI).
    /// </summary>
    /// <param name="a">First ball. Modified in place.</param>
    /// <param name="b">Second ball. Modified in place.</param>
    public static void Resolve(BallState a, BallState b)
    {
        // ------------------------------------------------------------------
        // 1. Collision normal n̂ (from b toward a, normalised)
        // ------------------------------------------------------------------
        var dp = a.Position - b.Position;
        float dist = dp.Length();

        // Guard: balls must be touching (dist ≈ 2R); if somehow separating, skip
        if (dist < 1e-6f) return;

        var nHat = dp / dist;  // unit normal pointing from b → a

        // ------------------------------------------------------------------
        // 2. Relative velocity at contact point
        //    V_rel = V_a − V_b + (ω_a × r_a − ω_b × r_b)
        //    r_a = −R * n̂  (contact point relative to a's center)
        //    r_b = +R * n̂  (contact point relative to b's center)
        // ------------------------------------------------------------------
        var rA = -nHat * (float)s_R;   // vector: a's center → contact
        var rB =  nHat * (float)s_R;   // vector: b's center → contact

        var vRel = (a.Velocity + Vector3.Cross(a.AngularVelocity, rA))
                 - (b.Velocity + Vector3.Cross(b.AngularVelocity, rB));

        double vRelN = Vector3.Dot(vRel, nHat);  // normal component

        // Balls already separating — do not apply impulse
        if (vRelN > 0.0) return;

        // ------------------------------------------------------------------
        // 3. Normal impulse (restitution)
        //    J_n = −(1 + e) * v_rel_n / (1/m_a + 1/m_b + (r_a × n̂)²/I_a + (r_b × n̂)²/I_b)
        //
        //    For equal-mass, equal-inertia balls this simplifies, but the
        //    general form is kept for future heterogeneous ball support.
        // ------------------------------------------------------------------
        var rAxN = Vector3.Cross(rA, nHat);
        var rBxN = Vector3.Cross(rB, nHat);

        double denom = 2.0 / s_m
            + (double)rAxN.LengthSquared() / s_I
            + (double)rBxN.LengthSquared() / s_I;

        double Jn = -(1.0 + s_e) * vRelN / denom;
        var jNormal = nHat * (float)Jn;

        // ------------------------------------------------------------------
        // 4. Tangential impulse (throw via Coulomb friction)
        //
        //    Tangential relative velocity at contact:
        //      V_rel_t = V_rel − (V_rel · n̂) n̂
        //
        //    Desired tangential impulse to zero slip:
        //      J_t_unclamped = −m_eff * |V_rel_t| (in V_rel_t direction)
        //
        //    Coulomb clamp:
        //      |J_t| ≤ μ * |J_n|
        // ------------------------------------------------------------------
        var vRelT = vRel - nHat * (float)vRelN;   // tangential part
        float vRelTMag = vRelT.Length();

        Vector3 jTangent = Vector3.Zero;

        if (vRelTMag > 1e-6f)
        {
            var tHat = vRelT / vRelTMag;  // unit tangential direction

            // Effective mass for tangential direction
            var rAxT = Vector3.Cross(rA, tHat);
            var rBxT = Vector3.Cross(rB, tHat);
            double denomT = 2.0 / s_m
                + (double)rAxT.LengthSquared() / s_I
                + (double)rBxT.LengthSquared() / s_I;

            double JtMax = (double)vRelTMag / denomT;    // impulse to kill all slip
            double JtCoulomb = s_μ * Math.Abs(Jn);       // Coulomb friction limit

            double Jt = -Math.Min(JtMax, JtCoulomb);     // negative: opposes slip
            jTangent = tHat * (float)Jt;
        }

        // ------------------------------------------------------------------
        // 5. Apply impulses to both balls
        //    Ball a: receives +J in direction of collision
        //    Ball b: receives −J (Newton's third law)
        // ------------------------------------------------------------------
        var J = jNormal + jTangent;

        // Linear velocity change: ΔV = J/m
        a.Velocity +=  J / (float)s_m;
        b.Velocity -=  J / (float)s_m;

        // Angular velocity change: Δω = (r × J) / I
        a.AngularVelocity += Vector3.Cross(rA,  J) / (float)s_I;
        b.AngularVelocity += Vector3.Cross(rB, -J) / (float)s_I;

        // ------------------------------------------------------------------
        // 6. Re-classify motion states after impulse
        // ------------------------------------------------------------------
        a.State = a.Velocity.LengthSquared() < (float)(PhysicsConstants.VelocityEpsilon * PhysicsConstants.VelocityEpsilon)
            ? MotionState.Stationary : MotionState.Sliding;

        b.State = b.Velocity.LengthSquared() < (float)(PhysicsConstants.VelocityEpsilon * PhysicsConstants.VelocityEpsilon)
            ? MotionState.Stationary : MotionState.Sliding;
    }
}
