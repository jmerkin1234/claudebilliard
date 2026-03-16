// BilliardsPhysics Unity Bridge
// Converts between System.Numerics.Vector3 (physics engine, Z-up)
// and UnityEngine.Vector3 (Unity, Y-up).
//
// Axis mapping:
//   Physics  X → Unity X  (table long axis)
//   Physics  Y → Unity Z  (table short axis)
//   Physics  Z → Unity Y  (vertical / height)
//
// Place this file anywhere inside your Unity project's Assets folder.

using UnityEngine;
using SNVector3 = System.Numerics.Vector3;

namespace BilliardsPhysics.Unity
{
    /// <summary>
    /// Extension methods for converting between the physics engine's
    /// Z-up coordinate system and Unity's Y-up coordinate system.
    /// </summary>
    public static class PhysicsVectorBridge
    {
        /// <summary>
        /// Converts a physics engine vector (Z-up) to a Unity world-space vector (Y-up).
        /// <para>physics.X → unity.x, physics.Y → unity.z, physics.Z → unity.y</para>
        /// </summary>
        public static Vector3 ToUnity(this SNVector3 v)
            => new Vector3(v.X, v.Z, v.Y);

        /// <summary>
        /// Converts a Unity world-space vector (Y-up) to a physics engine vector (Z-up).
        /// <para>unity.x → physics.X, unity.z → physics.Y, unity.y → physics.Z</para>
        /// </summary>
        public static SNVector3 ToPhysics(this Vector3 v)
            => new SNVector3(v.x, v.z, v.y);

        /// <summary>
        /// Returns the ball's position as a Unity world-space Vector3.
        /// Ball Z (height above cloth) maps to Unity Y.
        /// </summary>
        public static Vector3 UnityPosition(this BilliardsPhysics.Core.BallState ball)
            => ball.Position.ToUnity();

        /// <summary>
        /// Returns the ball's angular velocity as a Unity Vector3.
        /// Suitable for driving a Rigidbody.angularVelocity or an animation.
        /// </summary>
        public static Vector3 UnityAngularVelocity(this BilliardsPhysics.Core.BallState ball)
            => ball.AngularVelocity.ToUnity();
    }
}
