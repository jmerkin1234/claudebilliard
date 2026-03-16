using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;


namespace BilliardsPhysics.Core;

/// <summary>
/// Describes the motion regime of a ball, driving which friction model is applied.
/// </summary>
public enum MotionState
{
    /// <summary>Ball is at rest; no dynamics applied.</summary>
    Stationary,

    /// <summary>
    /// Contact-point velocity is non-zero: the ball is skidding on the cloth.
    /// Kinetic sliding friction decelerates both linear and angular velocity.
    /// </summary>
    Sliding,

    /// <summary>
    /// Contact-point velocity ≈ 0: the ball rolls without slipping.
    /// Rolling resistance decelerates linear (and coupled angular) velocity.
    /// </summary>
    Rolling,
}

/// <summary>
/// Full rigid-body state for a single billiard ball.
/// Uses <see cref="Vector3"/> (single-precision) for renderer compatibility;
/// all physics calculations are promoted to double where precision matters.
/// </summary>
public sealed class BallState
{
    // -------------------------------------------------------------------------
    // Identity
    // -------------------------------------------------------------------------

    /// <summary>
    /// Unique ball identifier.
    /// Convention: 0 = cue ball, 1–9 for object balls (9-ball), 1–15 (8-ball).
    /// </summary>
    public int Id { get; init; }

    /// <summary>Whether this ball is still active on the table.</summary>
    public bool IsActive { get; set; } = true;

    // -------------------------------------------------------------------------
    // Rigid body state
    // -------------------------------------------------------------------------

    /// <summary>Position of the ball center in world space (meters).</summary>
    public Vector3 Position;

    /// <summary>Linear velocity of the ball center (m/s).</summary>
    public Vector3 Velocity;

    /// <summary>
    /// Angular velocity vector (rad/s).
    /// Direction follows right-hand rule; magnitude is spin rate.
    /// </summary>
    public Vector3 AngularVelocity;

    // -------------------------------------------------------------------------
    // Motion state
    // -------------------------------------------------------------------------

    /// <summary>Current friction regime. Updated each simulation substep.</summary>
    public MotionState State { get; set; } = MotionState.Stationary;

    // -------------------------------------------------------------------------
    // Derived helpers (promote to double for physics)
    // -------------------------------------------------------------------------

    /// <summary>
    /// Velocity of the contact point with the cloth surface.
    /// <para>
    ///   V_cp = Velocity + ω × (−R ẑ)
    ///        = Velocity − R (ω × ẑ)
    /// </para>
    /// Only the X and Y components are meaningful (cloth plane).
    /// </summary>
    public Vector3 ContactPointVelocity
    {
        get
        {
            // −R ẑ is the vector from ball center to contact point
            var contactOffset = new Vector3(0f, 0f, -(float)PhysicsConstants.BallRadius);
            return Velocity + Vector3.Cross(AngularVelocity, contactOffset);
        }
    }

    /// <summary>Returns a deep copy of this ball state.</summary>
    public BallState Clone() => new()
    {
        Id = Id,
        IsActive = IsActive,
        Position = Position,
        Velocity = Velocity,
        AngularVelocity = AngularVelocity,
        State = State,
    };

    /// <inheritdoc/>
    public override string ToString() =>
        $"Ball[{Id}] {State} pos={Position} vel={Velocity} ω={AngularVelocity}";
}
