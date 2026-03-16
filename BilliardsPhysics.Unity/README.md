# BilliardsPhysics — Unity 6 Integration Package

## Package contents

```
BilliardsPhysics.Unity/
├── Plugins/BilliardsPhysics/          ← Physics engine (no Unity dependency)
│   ├── BilliardsPhysics.asmdef        ← Isolated assembly, noEngineReferences: true
│   ├── PhysicsConstants.cs            ← All tunable values
│   ├── BallState.cs                   ← Rigid body state + MotionState enum
│   ├── Vector3Extensions.cs           ← Math helpers (project, reject, segment nearest)
│   ├── BallDynamics.cs                ← Slide→Roll→Stationary friction FSM (600 Hz)
│   ├── CueBallStrike.cs               ← Force + tip offset → velocity + squirt
│   ├── CCD.cs                         ← Swept-sphere continuous collision detection
│   ├── BallBallCollision.cs           ← Impulse solver with throw
│   ├── CushionCollision.cs            ← Rail bounce with height-profile restitution
│   ├── TableGeometry.cs               ← Blender-verified table geometry + gate logic
│   └── Simulation.cs                  ← 600 Hz event-driven main loop
│
└── Scripts/
    ├── BilliardsPhysics.Unity.asmdef  ← References engine assembly
    ├── Bridge/
    │   └── PhysicsVectorBridge.cs     ← Z-up ↔ Y-up axis conversion
    ├── BilliardsSimulationManager.cs  ← MonoBehaviour — drives the engine
    └── CueInputHandler.cs             ← Mouse + touch input handler
```

---

## Compatibility

| Unity version | Status |
|---|---|
| Unity 6 (2023.1+) | ✅ Primary target |
| Unity 2022 LTS | ✅ Compatible |
| Unity 2021 LTS | ⚠️ Replace `sealed record` with classes |

The `Plugins/` folder has **no Unity dependencies** (`noEngineReferences: true`).
It uses only `System.Numerics`, `System.Collections.Generic`, `System.Linq`, and `System.Math`.

---

## Setup

### 1. Copy into your project

Drop the `BilliardsPhysics.Unity` folder into `Assets/`:

```
Assets/
└── BilliardsPhysics.Unity/
    ├── Plugins/
    └── Scripts/
```

Unity compiles everything automatically via the `.asmdef` files. No `.dll` import needed.

### 2. Scene wiring

1. Create an empty `GameObject` named **BilliardsTable**.
2. Add `BilliardsSimulationManager`.
3. Add `CueInputHandler` (or write your own).
4. Create ball prefabs (sphere + material). Assign to **Ball Prefabs** in the Inspector
   (index 0 = cue ball, 1–9 = object balls).
5. Set **Table Surface Y** to match your table mesh cloth height in world space.
6. Wire **OnBallPocketed** and **OnAllBallsAtRest** UnityEvents in the Inspector.

---

## Coordinate system

The physics engine is **Z-up**. Unity is **Y-up**. `PhysicsVectorBridge.cs` handles the mapping:

```
Physics (Z-up)    →   Unity (Y-up)
    X                     x   (table long axis)
    Y                     z   (table short axis)
    Z                     y   (height above cloth)
```

```csharp
// Usage (extension methods on both types):
UnityEngine.Vector3 u = physicsVector.ToUnity();
System.Numerics.Vector3 p = unityVector.ToPhysics();

// Convenience properties on BallState:
transform.position = ball.UnityPosition();
```

### Table axis convention (Blender-verified)

```
X = long axis   foot rail (−1.27 m) → head rail (+1.27 m)
Y = short axis  left rail (−0.635 m) → right rail (+0.635 m)
Z = 0           cloth surface; ball centres rest at Z = BallRadius (0.028575 m)
```

---

## Striking the cue ball

```csharp
var manager = GetComponent<BilliardsSimulationManager>();

// Center hit, straight shot
manager.Strike(directionUnity: Vector3.forward, force: 200f);

// Draw shot (tip 40% below centre)
float R = (float)BilliardsPhysics.Core.PhysicsConstants.BallRadius;
manager.Strike(Vector3.forward, force: 180f, tipOffsetUp: -R * 0.4f);

// Right english + topspin
manager.Strike(Vector3.forward, force: 150f, tipOffsetRight: R * 0.3f, tipOffsetUp: R * 0.2f);
```

`Strike()` returns a `StrikeResult` containing the squirt angle and applied velocity,
useful for HUD display or cue stick animation.

---

## Cue-ball in hand (after scratch)

```csharp
// Place anywhere on the table surface — Y is ignored, ball is snapped to cloth
manager.PlaceCueBall(new Vector3(0f, 0f, 0f));
```

---

## Event handling

```csharp
// In Inspector: wire OnBallPocketed(int, Vector3) and OnAllBallsAtRest()
// OR subscribe in code:

manager.OnBallPocketed.AddListener((ballId, pocketWorldPos) =>
{
    Debug.Log($"Ball {ballId} sunk at {pocketWorldPos}");
    scoreSystem.Award(ballId);
    audio.PlayOneShot(pocketClip, pocketWorldPos);
});

manager.OnAllBallsAtRest.AddListener(() =>
{
    turnManager.EndTurn();
});
```

Subclassing is also supported:

```csharp
public class MyManager : BilliardsSimulationManager
{
    // Called once per Step — use for per-ball custom logic
    protected override void OnBallPocketed_Internal(PocketEvent evt) { }
}
```

---

## Re-racking

```csharp
// Full reset and re-rack (destroys old ball GameObjects, spawns new ones)
manager.SetupNineBallRack();
```

---

## Useful properties

```csharp
manager.IsAtRest           // true when all balls stationary
manager.CueBallActive      // false after scratch
manager.CueBallWorldPosition  // Vector3? in Unity world space — use for aim line origin

manager.SubStepLimitReached  // true if 2000-substep safety cap was hit this frame
                              // logs a warning automatically; check this in Debug builds
```

---

## Tuning

All physics values live in `Plugins/BilliardsPhysics/PhysicsConstants.cs`:

| Constant | Default | Effect |
|---|---|---|
| `MuSlide` | 0.20 | Cloth friction — lower = faster table |
| `MuRoll` | 0.016 | Rolling resistance — lower = balls roll further |
| `RestitutionBallBall` | 0.95 | Ball-ball liveliness |
| `RestitutionCushionNominal` | 0.75 | Rail kick strength |
| `CueTipMassRatio` | 0.025 | Squirt (deflection) severity |
| `HalfLong` | 1.27 m | Table half-length (Blender X axis) |
| `HalfShort` | 0.635 m | Table half-width (Blender Y axis) |
| `PocketRadius` | 0.06 m | Pocket capture radius |

---

## SubStepLimitReached

The simulation runs a maximum of 2000 substeps per `Step()` call. If this limit is hit
(which should not happen under normal play), `SubStepLimitReached` is set to `true` and
a warning is logged. In `UNITY_EDITOR || DEBUG` builds it throws an exception with a
diagnostic message to help identify the cause (usually overlapping balls at spawn time).

```csharp
// Check after each shot if you want to handle this explicitly
if (manager.SubStepLimitReached)
    Debug.LogError("Physics substep limit hit — check ball placement");
```

---

## CueInputHandler controls

| Input | Action |
|---|---|
| Left-drag (mouse/touch) | Aim direction |
| Scroll wheel | Adjust force |
| Q / E | Left / right english |
| W / S | Topspin / draw |
| R | Reset english to centre hit |
| Right-click / double-tap | Shoot |

The `AimDirection`, `CurrentForce`, `TipRight`, and `TipUp` properties are public
for driving cue stick visuals or a power meter UI.
