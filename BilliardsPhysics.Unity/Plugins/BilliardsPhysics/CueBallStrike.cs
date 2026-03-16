using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using BilliardsPhysics.Core;


namespace BilliardsPhysics.Dynamics;

/// <summary>
/// Translates a cue strike into the initial linear and angular velocity of the cue ball,
/// including the <b>squirt</b> (cue ball deflection) effect caused by off-center tip contact.
///
/// <para>
/// Reference: Marlow (1994), Ch. 6; Alciatore "The Illustrated Principles of Pool and
/// Billiards," Principle 4.14.
/// </para>
///
/// <para>
/// Coordinate convention (right-hand, Z up):
/// <list type="bullet">
///   <item>The cue strikes toward +X by default; the strike direction is parameterised.</item>
///   <item>Tip offset <c>(a, b)</c>: a = horizontal offset (positive = right of center),
///         b = vertical offset (positive = above center). Both in meters.</item>
/// </list>
/// </para>
/// </summary>
public static class CueBallStrike
{
    private static readonly double s_R    = PhysicsConstants.BallRadius;
    private static readonly double s_m    = PhysicsConstants.BallMass;
    private static readonly double s_I    = PhysicsConstants.BallInertia;
    private static readonly double s_αTip = PhysicsConstants.CueTipMassRatio;

    /// <summary>
    /// Applies a cue strike to <paramref name="cueBall"/>.
    /// </summary>
    /// <param name="cueBall">The cue ball; modified in place.</param>
    /// <param name="strikeDirection">
    ///   Unit vector in the XY plane pointing from tip toward ball center
    ///   (the <em>intended</em> cue direction before squirt is applied).
    /// </param>
    /// <param name="force">
    ///   Peak cue force in Newtons. The impulse is <c>force * CueContactDuration</c>.
    /// </param>
    /// <param name="tipOffsetA">
    ///   Horizontal tip offset in meters (right = positive, left = negative).
    ///   Valid range: [−R, +R].
    /// </param>
    /// <param name="tipOffsetB">
    ///   Vertical tip offset in meters (above center = positive, below = negative).
    ///   Valid range: [−R, +R].
    /// </param>
    /// <returns>
    ///   The <see cref="StrikeResult"/> containing the applied velocities and computed
    ///   squirt angle for caller logging / HUD display.
    /// </returns>
    public static StrikeResult Apply(
        BallState cueBall,
        Vector3   strikeDirection,
        double    force,
        double    tipOffsetA,
        double    tipOffsetB)
    {
        // ------------------------------------------------------------------
        // 1. Clamp tip offsets to physically possible range
        // ------------------------------------------------------------------
        double maxOffset = s_R * 0.99;
        tipOffsetA = Math.Clamp(tipOffsetA, -maxOffset, maxOffset);
        tipOffsetB = Math.Clamp(tipOffsetB, -maxOffset, maxOffset);

        // Ensure strike direction is a unit vector in the XY plane
        var dir2D = new Vector3(strikeDirection.X, strikeDirection.Y, 0f);
        dir2D = dir2D.SafeNormalize();

        // ------------------------------------------------------------------
        // 2. Squirt angle (deflection of cue ball from intended line)
        //
        //    θ_squirt = arctan( a / (R * (1 + m_tip / m_ball)) )
        //
        //    The cue ball deflects AWAY from the tip offset side.
        //    A positive horizontal offset (right tip) causes the cue ball to
        //    deflect to the left of the intended direction.
        // ------------------------------------------------------------------
        double squirtAngle = Math.Atan2(tipOffsetA, s_R * (1.0 + s_αTip));

        // Rotate the strike direction by −squirtAngle (ball deflects opposite to offset)
        float cosA = (float)Math.Cos(-squirtAngle);
        float sinA = (float)Math.Sin(-squirtAngle);
        var actualDir = new Vector3(
            dir2D.X * cosA - dir2D.Y * sinA,
            dir2D.X * sinA + dir2D.Y * cosA,
            0f);

        // ------------------------------------------------------------------
        // 3. Linear velocity
        //
        //    Impulse J = force * dt_contact
        //    V0 = J / m  (along actualDir)
        // ------------------------------------------------------------------
        double impulse = force * PhysicsConstants.CueContactDuration;
        double v0 = impulse / s_m;

        var v0Vec = actualDir * (float)v0;

        // ------------------------------------------------------------------
        // 4. Angular velocity from tip offset
        //
        //    The tip contact point relative to ball center:
        //      r_contact = (a, 0, b) expressed in cue-local frame, then
        //      rotated to world frame.
        //
        //    Torque impulse: L = r_contact × (J * strikeDir_world)
        //    ΔΩ = L / I
        //
        //    In cue-local frame (cue along +x, up = +z):
        //      r = (0, −a, b)   [contact offset perpendicular to cue axis]
        //      F_impulse = (J, 0, 0)
        //      L_local = r × F  = (0*0 − b*0, b*J − 0*0, 0*0 − (−a)*J)
        //                       = (0, b*J, a*J)
        //
        //    Rotate L_local to world frame using the strike direction matrix.
        // ------------------------------------------------------------------

        // Build rotation: cue-local +x → world actualDir
        //   right = actualDir, up = ẑ, forward = cross(right, up) … but we're 3D:
        //   local_x = actualDir
        //   local_z = (0,0,1)
        //   local_y = cross(local_z, local_x) = (−actualDir.y, actualDir.x, 0)
        var localX = actualDir;
        var localZ = Vector3.UnitZ;
        var localY = Vector3.Cross(localZ, localX).SafeNormalize();

        // L_local = (0, b*J, a*J)
        double Llocal_y = tipOffsetB * impulse;
        double Llocal_z = tipOffsetA * impulse;

        // L_world = Llocal_y * localY + Llocal_z * localZ
        var L = localY * (float)Llocal_y + localZ * (float)Llocal_z;

        var omega0 = L / (float)s_I;

        // ------------------------------------------------------------------
        // 5. Write back to ball state
        // ------------------------------------------------------------------
        cueBall.Velocity        = v0Vec;
        cueBall.AngularVelocity = omega0;
        cueBall.State           = MotionState.Sliding;   // always starts sliding

        return new StrikeResult(
            InitialVelocity:    v0Vec,
            InitialAngular:     omega0,
            SquirtAngleRadians: squirtAngle,
            ActualDirection:    actualDir);
    }
}

/// <summary>
/// Immutable result of a cue ball strike, useful for HUD display and logging.
/// </summary>
/// <param name="InitialVelocity">Applied linear velocity (m/s).</param>
/// <param name="InitialAngular">Applied angular velocity (rad/s).</param>
/// <param name="SquirtAngleRadians">
///   Computed squirt deflection angle in radians (positive = deflects left for right-offset tip).
/// </param>
/// <param name="ActualDirection">
///   The actual direction the cue ball travels after squirt is applied.
/// </param>
public sealed record StrikeResult(
    Vector3 InitialVelocity,
    Vector3 InitialAngular,
    double  SquirtAngleRadians,
    Vector3 ActualDirection);
