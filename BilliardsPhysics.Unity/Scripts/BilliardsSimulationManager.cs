// BilliardsSimulationManager.cs
// Drop onto a GameObject in your scene.
// Drives the BilliardsPhysics engine and syncs ball transforms each frame.
//
// Setup in Inspector:
//   1. Assign one prefab per ball to BallPrefabs (index 0 = cue ball, 1–9 = object balls).
//   2. Wire OnBallPocketed / OnAllBallsAtRest UnityEvents for score/sound.
//   3. Call Strike() from your input handler when the player shoots.

using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Events;
using BilliardsPhysics;
using BilliardsPhysics.Core;
using BilliardsPhysics.Dynamics;
using BilliardsPhysics.Unity;
using SNVector3 = System.Numerics.Vector3;

namespace BilliardsPhysics.Unity
{
    public class BilliardsSimulationManager : MonoBehaviour
    {
        // ─── Inspector ────────────────────────────────────────────────────────

        [Tooltip("One prefab per ball. Index 0 = cue ball, 1–9 = object balls.")]
        public GameObject[] BallPrefabs = new GameObject[10];

        [Tooltip("Parent transform for instantiated ball GameObjects (optional).")]
        public Transform BallRoot;

        [Tooltip("World-space Y of the cloth surface. Adjust to match your table mesh.")]
        public float TableSurfaceY = 0f;

        // ─── UnityEvents (wire in Inspector or subscribe in code) ─────────────

        [System.Serializable]
        public class BallPocketedEvent : UnityEvent<int, Vector3> { }

        [Tooltip("Fired when a ball is pocketed. Args: ball ID, pocket centre (Unity world space).")]
        public BallPocketedEvent OnBallPocketed = new BallPocketedEvent();

        [Tooltip("Fired once when all balls come to rest after a shot.")]
        public UnityEvent OnAllBallsAtRest = new UnityEvent();

        // ─── Public read-only state ────────────────────────────────────────

        /// <summary>True when all active balls are stationary.</summary>
        public bool IsAtRest => _sim != null && _sim.IsAtRest;

        /// <summary>
        /// Returns the cue ball's current position in Unity world space,
        /// or <see langword="null"/> if the cue ball is not active.
        /// Use this to position the cue stick visual and aim line origin.
        /// </summary>
        public Vector3? CueBallWorldPosition
        {
            get
            {
                var cb = _sim.CueBall;
                if (cb == null) return null;
                var up = cb.UnityPosition();
                return new Vector3(up.x, TableSurfaceY + up.y, up.z);
            }
        }

        /// <summary>Returns true if the cue ball is active on the table.</summary>
        public bool CueBallActive => _sim?.CueBall != null;

        // ─── Private ───────────────────────────────────────────────────────

        private Simulation _sim;
        private bool _wasAtRest = true;

        private readonly Dictionary<int, Transform>  _ballTransforms
            = new Dictionary<int, Transform>();

        // Pre-computed per-ball rotation each Update (avoids allocation)
        private readonly Dictionary<int, Quaternion> _ballRotations
            = new Dictionary<int, Quaternion>();

        // ─── Unity lifecycle ───────────────────────────────────────────────

        private void Awake()
        {
            _sim = new Simulation();
        }

        private void Start()
        {
            SetupNineBallRack();
        }

        private void Update()
        {
            bool atRest = _sim.IsAtRest;

            if (!atRest)
            {
                _sim.Step((double)Time.deltaTime);
                SyncBallTransforms();
                ProcessPocketEvents();
            }

            // Fire at-rest event on the first frame everything stops
            if (!_wasAtRest && _sim.IsAtRest)
                OnAllBallsAtRest.Invoke();

            _wasAtRest = _sim.IsAtRest;

            if (_sim.SubStepLimitReached)
                Debug.LogWarning("[BilliardsPhysics] SubStepLimitReached — possible degenerate overlap. Check initial ball placement.");
        }

        // ─── Transform sync ────────────────────────────────────────────────

        private void SyncBallTransforms()
        {
            foreach (var ball in _sim.Balls)
            {
                if (!_ballTransforms.TryGetValue(ball.Id, out var t)) continue;

                if (!ball.IsActive)
                {
                    if (t.gameObject.activeSelf)
                        t.gameObject.SetActive(false);
                    continue;
                }

                // Position: physics Z-up → Unity Y-up, offset by table height
                var up = ball.UnityPosition();
                t.position = new Vector3(up.x, TableSurfaceY + up.y, up.z);

                // Rotation: derive from angular velocity using axis-angle.
                // ω (rad/s) → angle = |ω| * dt radians this frame → Quaternion
                float omegaMag = ball.AngularVelocity.Length();
                if (omegaMag > 1e-4f)
                {
                    var axis  = ball.UnityAngularVelocity().normalized;
                    float deg = omegaMag * Time.deltaTime * Mathf.Rad2Deg;
                    t.rotation = Quaternion.AngleAxis(deg, axis) * t.rotation;
                }
            }
        }

        private void ProcessPocketEvents()
        {
            foreach (var evt in _sim.PocketEvents)
            {
                var pocketUnity = evt.Pocket.Center.ToUnity();
                var worldPocket = new Vector3(
                    pocketUnity.x, TableSurfaceY + pocketUnity.y, pocketUnity.z);

                OnBallPocketed.Invoke(evt.Ball.Id, worldPocket);
            }
        }

        // ─── Public API ────────────────────────────────────────────────────

        /// <summary>
        /// Strike the cue ball.
        /// </summary>
        /// <param name="directionUnity">Strike direction in Unity world space (XZ plane).</param>
        /// <param name="force">Cue force in Newtons. Typical values: 80–300 N.</param>
        /// <param name="tipOffsetRight">Horizontal tip offset (metres). Positive = right english.</param>
        /// <param name="tipOffsetUp">Vertical tip offset (metres). Positive = topspin, negative = draw.</param>
        public StrikeResult Strike(
            Vector3 directionUnity,
            float   force          = 150f,
            float   tipOffsetRight = 0f,
            float   tipOffsetUp    = 0f)
        {
            var cueBall = _sim.CueBall;
            if (cueBall == null)
            {
                Debug.LogWarning("[BilliardsPhysics] Strike ignored — cue ball not active.");
                return null;
            }

            // Convert Unity XZ direction to physics XY, flatten and normalise
            var phys = directionUnity.ToPhysics();
            var dir2D = new SNVector3(phys.X, phys.Y, 0f);
            float len = dir2D.Length();
            if (len < 1e-6f)
            {
                Debug.LogWarning("[BilliardsPhysics] Strike ignored — zero direction vector.");
                return null;
            }
            dir2D /= len;

            return CueBallStrike.Apply(
                cueBall,
                strikeDirection: dir2D,
                force:           (double)force,
                tipOffsetA:      (double)tipOffsetRight,
                tipOffsetB:      (double)tipOffsetUp);
        }

        /// <summary>
        /// Places the cue ball at a Unity world-space position (cue-ball-in-hand after scratch).
        /// Ball is placed on the cloth surface regardless of the Y component passed in.
        /// </summary>
        public void PlaceCueBall(Vector3 unityPosition)
        {
            // Re-add cue ball to sim if it was pocketed
            BallState cueBall = null;
            foreach (var b in _sim.Balls)
            {
                if (b.Id == 0) { cueBall = b; break; }
            }

            if (cueBall == null)
            {
                cueBall = new BallState { Id = 0 };
                _sim.AddBall(cueBall);
            }

            var phys = unityPosition.ToPhysics();
            cueBall.Position        = new SNVector3(phys.X, phys.Y, (float)PhysicsConstants.BallRadius);
            cueBall.Velocity        = SNVector3.Zero;
            cueBall.AngularVelocity = SNVector3.Zero;
            cueBall.State           = MotionState.Stationary;
            cueBall.IsActive        = true;

            if (_ballTransforms.TryGetValue(0, out var t))
            {
                t.gameObject.SetActive(true);
                t.position = unityPosition;
            }
        }

        /// <summary>Resets and re-racks all 9 balls in a standard diamond rack.</summary>
        public void SetupNineBallRack()
        {
            _sim.Reset();

            // Destroy old ball GameObjects
            foreach (var t in _ballTransforms.Values)
                if (t != null) Destroy(t.gameObject);
            _ballTransforms.Clear();

            float R      = (float)PhysicsConstants.BallRadius;
            float dia    = 2f * R;
            float rowGap = (float)(System.Math.Sqrt(3.0) * dia / 2.0);
            float footX  = _sim.Table.FootSpot.X;

            // (id, yOffset, xOffset-from-footspot)
            var rack = new (int id, float dy, float dx)[]
            {
                (1,  0,               0),
                (2, -dia * 0.5f,      rowGap),
                (3,  dia * 0.5f,      rowGap),
                (4, -dia,             rowGap * 2f),
                (9,  0,               rowGap * 2f),
                (5,  dia,             rowGap * 2f),
                (6, -dia * 0.5f,      rowGap * 3f),
                (7,  dia * 0.5f,      rowGap * 3f),
                (8,  0,               rowGap * 4f),
            };

            foreach (var (id, dy, dx) in rack)
                SpawnBall(id, new SNVector3(footX + dx, dy, R));

            // Cue ball at head spot, centred on Y
            SpawnBall(0, new SNVector3(_sim.Table.HeadSpot.X, 0f, R));

            _wasAtRest = true;
        }

        // ─── Internal helpers ──────────────────────────────────────────────

        private void SpawnBall(int id, SNVector3 physPos)
        {
            var ball = new BallState
            {
                Id = id, IsActive = true,
                Position = physPos,
                State    = MotionState.Stationary,
            };
            _sim.AddBall(ball);

            if (id < BallPrefabs.Length && BallPrefabs[id] != null)
            {
                var up = physPos.ToUnity();
                var go = Instantiate(
                    BallPrefabs[id],
                    new Vector3(up.x, TableSurfaceY + up.y, up.z),
                    Quaternion.identity,
                    BallRoot != null ? BallRoot : transform);
                _ballTransforms[id] = go.transform;
            }
        }
    }
}
