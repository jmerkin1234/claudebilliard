using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using BilliardsPhysics.Core;


namespace BilliardsPhysics.Collision;

/// <summary>
/// Continuous Collision Detection (CCD) for billiard balls using the
/// <em>swept-sphere</em> method (Leckie &amp; Greenspan 2006).
///
/// <para>
/// Given two balls with constant velocities over interval [0, dt], the distance
/// between their centres as a function of time t is:
/// <code>
///   |P_a(t) − P_b(t)|² = (2R)²
///   ⟹ |ΔP + t·ΔV|² = 4R²
///   ⟹ |ΔV|² t² + 2(ΔP·ΔV) t + (|ΔP|² − 4R²) = 0
/// </code>
/// Taking the smaller root gives the <em>time of impact</em> (TOI).
/// </para>
/// </summary>
public static class CCD
{
    /// <summary>Diameter squared, precomputed once.</summary>
    private static readonly double s_2R    = 2.0 * PhysicsConstants.BallRadius;
    private static readonly double s_2RSq  = s_2R * s_2R;

    /// <summary>
    /// Tolerance added to (2R)² to prevent balls that are already touching from
    /// producing a spurious TOI of 0 every frame.
    /// </summary>
    private const double SeparationTolerance = 1e-7;

    /// <summary>
    /// Tests whether balls <paramref name="a"/> and <paramref name="b"/> will collide
    /// within the interval [0, <paramref name="dt"/>].
    /// </summary>
    /// <param name="a">First ball.</param>
    /// <param name="b">Second ball.</param>
    /// <param name="dt">Timestep to sweep over (seconds).</param>
    /// <param name="toi">
    ///   When the method returns <see langword="true"/>, contains the time of impact
    ///   in [0, dt]. Undefined when returning <see langword="false"/>.
    /// </param>
    /// <returns><see langword="true"/> if a collision occurs within [0, dt].</returns>
    public static bool BallBallTest(BallState a, BallState b, double dt, out double toi)
    {
        toi = 0.0;

        // Both stationary — can't collide
        if (a.State == MotionState.Stationary && b.State == MotionState.Stationary)
            return false;

        // ΔP = P_a − P_b  (double precision)
        double dpx = (double)a.Position.X - b.Position.X;
        double dpy = (double)a.Position.Y - b.Position.Y;
        double dpz = (double)a.Position.Z - b.Position.Z;

        // ΔV = V_a − V_b
        double dvx = (double)a.Velocity.X - b.Velocity.X;
        double dvy = (double)a.Velocity.Y - b.Velocity.Y;
        double dvz = (double)a.Velocity.Z - b.Velocity.Z;

        double distSq = dpx*dpx + dpy*dpy + dpz*dpz;

        // If balls are overlapping by more than tolerance, they are already in contact —
        // treat as TOI = 0 to resolve immediately.
        if (distSq < s_2RSq - SeparationTolerance)
        {
            toi = 0.0;
            return true;
        }

        // Quadratic coefficients
        double a_coef = dvx*dvx + dvy*dvy + dvz*dvz;
        double b_coef = 2.0 * (dpx*dvx + dpy*dvy + dpz*dvz);
        double c_coef = distSq - s_2RSq;

        // Balls moving apart or parallel — no collision
        if (b_coef >= 0.0) return false;

        // Linear case (one ball stationary relative to other)
        if (Math.Abs(a_coef) < 1e-14)
        {
            // Balls not moving relative to each other but ΔP exists: no impact
            return false;
        }

        double discriminant = b_coef * b_coef - 4.0 * a_coef * c_coef;
        if (discriminant < 0.0) return false;

        double sqrtDisc = Math.Sqrt(discriminant);
        double t = (-b_coef - sqrtDisc) / (2.0 * a_coef);  // smaller root = first contact

        if (t < 0.0 || t > dt) return false;

        toi = t;
        return true;
    }

    /// <summary>
    /// Finds the earliest ball–ball collision among all active ball pairs within [0, dt].
    /// </summary>
    /// <param name="balls">All active balls.</param>
    /// <param name="dt">Current timestep.</param>
    /// <returns>
    ///   The earliest <see cref="BallCollisionEvent"/>, or <see langword="null"/> if none occur.
    /// </returns>
    public static BallCollisionEvent? FindEarliestBallBallCollision(
        IReadOnlyList<BallState> balls, double dt)
    {
        BallCollisionEvent? earliest = null;
        double earliestToi = dt;

        for (int i = 0; i < balls.Count; i++)
        {
            if (!balls[i].IsActive) continue;

            for (int j = i + 1; j < balls.Count; j++)
            {
                if (!balls[j].IsActive) continue;

                if (BallBallTest(balls[i], balls[j], dt, out double toi) && toi <= earliestToi)
                {
                    earliestToi = toi;
                    earliest = new BallCollisionEvent(balls[i], balls[j], toi);
                }
            }
        }

        return earliest;
    }
}

/// <summary>
/// Represents a pending ball–ball collision event produced by CCD.
/// </summary>
/// <param name="BallA">First ball involved.</param>
/// <param name="BallB">Second ball involved.</param>
/// <param name="TimeOfImpact">Seconds from the start of the current timestep.</param>
public sealed record BallCollisionEvent(
    BallState BallA,
    BallState BallB,
    double    TimeOfImpact);
