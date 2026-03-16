using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using BilliardsPhysics.Core;


namespace BilliardsPhysics.Dynamics;

/// <summary>
/// Applies per-ball friction dynamics over a fixed timestep.
/// Implements the Slide → Roll → Stationary finite-state machine described in
/// Mathavan et al. (2010), §2–3.
///
/// <para>
/// State transitions:
/// <list type="bullet">
///   <item>
///     <b>Sliding</b>: |V_cp| &gt; ε — kinetic friction force opposes contact-point
///     velocity direction; both linear and angular velocity change independently.
///   </item>
///   <item>
///     <b>Rolling</b>: |V_cp| ≤ ε — no-slip constraint couples ω to V;
///     rolling resistance decelerates the ball.
///   </item>
///   <item>
///     <b>Stationary</b>: |V| &lt; ε — all motion zeroed.
///   </item>
/// </list>
/// </para>
/// </summary>
public static class BallDynamics
{
    // Cached constants (avoids repeated property lookups in tight loop)
    private static readonly double s_R   = PhysicsConstants.BallRadius;
    private static readonly double s_m   = PhysicsConstants.BallMass;
    private static readonly double s_I   = PhysicsConstants.BallInertia;
    private static readonly double s_g   = PhysicsConstants.Gravity;
    private static readonly double s_μs  = PhysicsConstants.MuSlide;
    private static readonly double s_μr  = PhysicsConstants.MuRoll;
    private static readonly double s_εv  = PhysicsConstants.VelocityEpsilon;
    private static readonly double s_εω  = PhysicsConstants.AngularEpsilon;
    private static readonly double s_εcp = PhysicsConstants.ContactVelocityEpsilon;

    /// <summary>
    /// Advances <paramref name="ball"/> by one fixed timestep <paramref name="dt"/>,
    /// applying the appropriate friction model and updating <see cref="BallState.State"/>.
    /// </summary>
    /// <param name="ball">Ball to integrate. Modified in place.</param>
    /// <param name="dt">Timestep in seconds (typically 1/600).</param>
    public static void Integrate(BallState ball, double dt)
    {
        if (ball.State == MotionState.Stationary) return;

        // Promote to double for integration accuracy
        var (vx, vy, vz) = ((double)ball.Velocity.X,
                             (double)ball.Velocity.Y,
                             (double)ball.Velocity.Z);

        var (ox, oy, oz) = ((double)ball.AngularVelocity.X,
                             (double)ball.AngularVelocity.Y,
                             (double)ball.AngularVelocity.Z);

        // Contact-point velocity: V_cp = V + ω × (−R ẑ)
        // ω × (−R ẑ) = (−R) * (ω × ẑ) = (−R)(oy, −ox, 0)
        double cpx = vx + (-s_R) *  oy;
        double cpy = vy + (-s_R) * (-ox);
        double cpMag = Math.Sqrt(cpx * cpx + cpy * cpy);

        if (cpMag > s_εcp)
        {
            // ---- SLIDING: kinetic friction opposes contact-point velocity ----
            ball.State = MotionState.Sliding;

            double invCp = 1.0 / cpMag;
            double ux = cpx * invCp;   // unit vector along V_cp (XY plane)
            double uy = cpy * invCp;

            // Friction force magnitude: f = μ_s * m * g
            double f = s_μs * s_m * s_g;

            // Linear acceleration: a = −f/m * û = −μ_s * g * û
            double ax = -f / s_m * ux;
            double ay = -f / s_m * uy;

            // Torque from friction: τ = (−R ẑ) × F_friction
            // F_friction = f * (−ux, −uy, 0)
            // (−R ẑ) × F = (−R)(0,0,1) × f(−ux,−uy,0)
            //             = (−R)*f * (ẑ × (−ux, −uy, 0))
            //             = (−R)*f * (−uy, ux, 0)
            // Angular acceleration: α = τ / I
            double tauX = (-s_R) * f * (-uy);
            double tauY = (-s_R) * f * ( ux);
            double αx = tauX / s_I;
            double αy = tauY / s_I;

            // Euler integration
            vx += ax * dt;
            vy += ay * dt;
            ox += αx * dt;
            oy += αy * dt;
        }
        else
        {
            // ---- ROLLING: enforce no-slip, apply rolling resistance ----
            // Snap ω to match V (pure roll: ω = (1/R)(ẑ × V) for flat table)
            // ω_roll = (1/R) * ẑ × V = (1/R)(vy, −vx, 0)
            ox = ( vy) / s_R;
            oy = (-vx) / s_R;
            oz = 0.0;

            double vMag = Math.Sqrt(vx * vx + vy * vy);
            if (vMag < s_εv)
            {
                // ---- STATIONARY ----
                ball.Velocity        = Vector3.Zero;
                ball.AngularVelocity = Vector3.Zero;
                ball.State           = MotionState.Stationary;
                return;
            }

            ball.State = MotionState.Rolling;

            // Rolling resistance: a = −μ_r * g * V̂
            double invV = 1.0 / vMag;
            double ax = -s_μr * s_g * vx * invV;
            double ay = -s_μr * s_g * vy * invV;

            vx += ax * dt;
            vy += ay * dt;

            // Prevent overshoot (friction can't reverse direction)
            double vMagNew = Math.Sqrt(vx * vx + vy * vy);
            if (vMagNew > vMag)
            {
                vx = 0.0;
                vy = 0.0;
            }

            // Keep ω consistent with new V
            ox = ( vy) / s_R;
            oy = (-vx) / s_R;
            oz = 0.0;
        }

        // Write back (clamp tiny residuals to zero)
        ball.Velocity = new Vector3(
            Math.Abs(vx) < s_εv ? 0f : (float)vx,
            Math.Abs(vy) < s_εv ? 0f : (float)vy,
            (float)vz);

        ball.AngularVelocity = new Vector3(
            Math.Abs(ox) < s_εω ? 0f : (float)ox,
            Math.Abs(oy) < s_εω ? 0f : (float)oy,
            Math.Abs(oz) < s_εω ? 0f : (float)oz);

        // Advance position
        ball.Position += ball.Velocity * (float)dt;

        // Final state classification for next frame
        if (ball.Velocity.LengthSquared() < (float)(s_εv * s_εv) &&
            ball.AngularVelocity.LengthSquared() < (float)(s_εω * s_εω))
        {
            ball.Velocity        = Vector3.Zero;
            ball.AngularVelocity = Vector3.Zero;
            ball.State           = MotionState.Stationary;
        }
    }
}
