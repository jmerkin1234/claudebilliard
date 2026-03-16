// CueInputHandler.cs
// Attach to the same GameObject as BilliardsSimulationManager.
//
// Controls:
//   Mouse / Touch drag  →  aim direction
//   Scroll wheel        →  shot force
//   Q / E               →  left / right english
//   W / S               →  topspin / draw
//   R                   →  reset english to center
//   Right-click / tap   →  shoot

using UnityEngine;

namespace BilliardsPhysics.Unity
{
    [RequireComponent(typeof(BilliardsSimulationManager))]
    public class CueInputHandler : MonoBehaviour
    {
        // ─── Inspector ────────────────────────────────────────────────────────

        [Header("Force")]
        [Range(50f, 350f)]  public float Force = 180f;
        [Range(0f,  1f)]    public float ScrollSensitivity = 0.05f;
        private const float ForceMin = 50f;
        private const float ForceMax = 350f;

        [Header("English limits")]
        [Range(0f, 0.9f), Tooltip("Max tip offset as fraction of ball radius")]
        public float MaxOffsetFraction = 0.7f;

        [Header("Aim line (optional)")]
        [Tooltip("Assign a 2-point LineRenderer to visualise the aim direction.")]
        public LineRenderer AimLine;
        [Tooltip("Length of the aim line in world units.")]
        public float AimLineLength = 1.5f;

        // ─── Private ───────────────────────────────────────────────────────

        private BilliardsSimulationManager _sim;

        // Aim state
        private Vector3 _aimDir      = Vector3.forward;
        private Vector2 _dragOrigin;
        private bool    _isDragging;

        // English state
        private float _tipRight;
        private float _tipUp;

        // ─── Lifecycle ──────────────────────────────────────────────────────

        private void Awake()
        {
            _sim = GetComponent<BilliardsSimulationManager>();
        }

        private void Update()
        {
            if (!_sim.IsAtRest) return;

            HandleAim();
            HandleForce();
            HandleEnglish();
            HandleShoot();
            RefreshAimLine();
        }

        // ─── Input ──────────────────────────────────────────────────────────

        private void HandleAim()
        {
            // Unify mouse and first touch
            bool   pressed  = false;
            bool   released = false;
            Vector2 pos     = Vector2.zero;

#if UNITY_EDITOR || UNITY_STANDALONE
            if (Input.GetMouseButtonDown(0)) { pressed = true;  _dragOrigin = Input.mousePosition; }
            if (Input.GetMouseButtonUp(0))   { released = true; }
            pos = Input.mousePosition;
#endif

#if UNITY_IOS || UNITY_ANDROID
            if (Input.touchCount > 0)
            {
                var touch = Input.GetTouch(0);
                if (touch.phase == TouchPhase.Began)  { pressed = true;  _dragOrigin = touch.position; }
                if (touch.phase == TouchPhase.Ended ||
                    touch.phase == TouchPhase.Canceled) released = true;
                pos = touch.position;
            }
#endif

            if (pressed)  _isDragging = true;
            if (released) _isDragging = false;

            if (_isDragging)
            {
                var delta = pos - _dragOrigin;
                if (delta.magnitude > 8f)
                    // Map 2-D screen drag to XZ world direction
                    _aimDir = new Vector3(-delta.x, 0f, -delta.y).normalized;
            }
        }

        private void HandleForce()
        {
            float scroll = Input.GetAxis("Mouse ScrollWheel");
            if (Mathf.Abs(scroll) > 0.001f)
                Force = Mathf.Clamp(Force + scroll * (ForceMax - ForceMin) * ScrollSensitivity,
                                    ForceMin, ForceMax);
        }

        private void HandleEnglish()
        {
            float R    = (float)BilliardsPhysics.Core.PhysicsConstants.BallRadius;
            float max  = R * MaxOffsetFraction;
            float step = max * 0.1f;

            if (Input.GetKeyDown(KeyCode.Q)) _tipRight = Mathf.Clamp(_tipRight - step, -max, max);
            if (Input.GetKeyDown(KeyCode.E)) _tipRight = Mathf.Clamp(_tipRight + step, -max, max);
            if (Input.GetKeyDown(KeyCode.W)) _tipUp    = Mathf.Clamp(_tipUp    + step, -max, max);
            if (Input.GetKeyDown(KeyCode.S)) _tipUp    = Mathf.Clamp(_tipUp    - step, -max, max);
            if (Input.GetKeyDown(KeyCode.R)) { _tipRight = 0f; _tipUp = 0f; }
        }

        private void HandleShoot()
        {
            bool shoot = false;

#if UNITY_EDITOR || UNITY_STANDALONE
            shoot = Input.GetMouseButtonDown(1);
#endif

#if UNITY_IOS || UNITY_ANDROID
            // Double-tap to shoot on mobile
            if (Input.touchCount > 0 && Input.GetTouch(0).tapCount == 2)
                shoot = true;
#endif

            if (!shoot) return;

            _sim.Strike(_aimDir, Force, _tipRight, _tipUp);
            _tipRight = 0f;
            _tipUp    = 0f;
        }

        // ─── Aim line ──────────────────────────────────────────────────────

        private void RefreshAimLine()
        {
            if (AimLine == null) return;

            var cueBallPos = _sim.CueBallWorldPosition;
            if (cueBallPos == null)
            {
                AimLine.enabled = false;
                return;
            }

            AimLine.enabled = true;
            // Raise slightly above cloth to avoid z-fighting
            var start = cueBallPos.Value + Vector3.up * 0.001f;
            AimLine.SetPosition(0, start);
            AimLine.SetPosition(1, start + _aimDir * AimLineLength);
        }

        // ─── Debug HUD ─────────────────────────────────────────────────────

#if UNITY_EDITOR
        private void OnGUI()
        {
            float R = (float)BilliardsPhysics.Core.PhysicsConstants.BallRadius;

            GUILayout.BeginArea(new Rect(10, 10, 280, 110));
            GUILayout.Label($"Force:   {Force:F0} N  (scroll to adjust)");
            GUILayout.Label($"English: R={_tipRight / R * 100f:+0;-0}%  Up={_tipUp / R * 100f:+0;-0}%");
            GUILayout.Label($"Aim:     {_aimDir:F2}");
            GUILayout.Label("Q/E = side spin   W/S = top/draw   R = reset");
            GUILayout.Label("Right-click = shoot");
            GUILayout.EndArea();
        }
#endif

        // Expose aim direction for external use (e.g. cue stick visual)
        public Vector3 AimDirection => _aimDir;
        public float   CurrentForce => Force;
        public float   TipRight     => _tipRight;
        public float   TipUp        => _tipUp;
    }
}
