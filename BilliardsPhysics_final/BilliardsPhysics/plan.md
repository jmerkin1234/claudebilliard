# BilliardsPhysics Engine — Plan & Architecture Reference

## Overview

A professional-grade, renderer-agnostic billiard physics engine targeting **.NET 10**.
Designed for high-fidelity simulation, not casual games.

---

## Project Structure

```
BilliardsPhysics/
├── BilliardsPhysics.csproj
├── Simulation.cs                      # Main loop + event dispatch
├── Core/
│   ├── BallState.cs                   # Rigid body state + MotionState FSM enum
│   ├── PhysicsConstants.cs            # Single source of truth for all tunable values
│   └── Vector3Extensions.cs           # Math helpers (normalize, project, segment nearest)
├── Dynamics/
│   ├── BallDynamics.cs                # Slide→Roll→Stationary friction integration
│   └── CueBallStrike.cs               # Force + tip offset → V0 + ω0 + squirt angle
├── Collision/
│   ├── CCD.cs                         # Swept-sphere quadratic TOI solver
│   ├── BallBallCollision.cs           # Impulse solver: normal + throw (tangential)
│   └── CushionCollision.cs            # Rail proximity + height-based restitution
└── Table/
    └── TableGeometry.cs               # WPA 9-ft table: 6 cushions, 6 pockets
```

---

## Physics Foundations

### References
| Paper | Used For |
|---|---|
| Mathavan, Jackson, Parkin (2010) | Friction coefficients, slide→roll dynamics, throw |
| Marlow (1994) | Cushion height-profile restitution model |
| Leckie & Greenspan (2006) | CCD swept-sphere formulation |
| Alciatore, "Illustrated Principles" | Squirt / cue deflection angle |

---

## Module Breakdown

### `PhysicsConstants.cs`
- All physical parameters in one place; change here, affects everywhere
**Key values:**
  - `BallRadius = 0.028575 m` (2.25 in)
  - `BallMass = 0.15592 kg` (5.5 oz)
  - `MuSlide = 0.20`, `MuRoll = 0.016`, `MuBallBall = 0.06`
  - `RestitutionBallBall = 0.95`
  - `FixedTimeStep = 1/600 s` (600 Hz)
  - `HalfLong = 1.27`, `HalfShort = 0.635` (Blender half-extents)
  - `CornerGateX = 1.2124`, `CornerGateY = 0.5774`, `SideGateX = 0.058`
  - `PocketRadius = 0.06`

---

### `BallState.cs`
```
Position        Vector3   ball center, world space (meters)
Velocity        Vector3   linear velocity (m/s)
AngularVelocity Vector3   spin (rad/s), right-hand rule
State           enum      Stationary | Sliding | Rolling
IsActive        bool      false once pocketed
```
- `ContactPointVelocity` property: `V_cp = V + ω × (−R ẑ)` — drives friction FSM

---

### `BallDynamics.cs` — Slide-to-Roll FSM
```
|V_cp| > ε  →  SLIDING
    F_friction = −μ_s·m·g·(V_cp / |V_cp|)
    a = F/m  applied to V
    τ = (−R ẑ) × F  applied to ω

|V_cp| ≤ ε  →  ROLLING
    Snap ω = (1/R)(ẑ × V)  (no-slip)
    a = −μ_r·g·V̂  applied to V

|V| < ε     →  STATIONARY
    Zero all motion
```
- Integration: **forward Euler at 600 Hz**; sufficient for billiards timescales
- Overshoot guard: friction cannot reverse velocity direction

---

### `CueBallStrike.cs` — Strike Model
```
Input:  strikeDirection (unit vec), force (N), tipOffsetA (m), tipOffsetB (m)
Output: V0, ω0, squirt angle, actual travel direction
```

**Squirt angle:**
```
θ = arctan( a / (R × (1 + m_tip/m_ball)) )
```
The actual cue-ball direction is rotated by `−θ` (deflects away from offset side).

**Angular velocity from tip offset:**
```
r_contact = (0, −a, b)  in cue-local frame
L_local   = r × (J · x̂) = (0, b·J, a·J)
L_world   = rotate L_local to world frame
ω0 = L_world / I
```

---

### `CCD.cs` — Continuous Collision Detection
Swept-sphere quadratic:
```
|ΔP + t·ΔV|² = (2R)²
a·t² + b·t + c = 0

a = |ΔV|²
b = 2(ΔP · ΔV)
c = |ΔP|² − 4R²

t = (−b − √(b²−4ac)) / 2a   ← smaller root = first contact
```
- Only tests `b < 0` (approaching) to skip separating pairs
- Returns earliest `BallCollisionEvent{BallA, BallB, TOI}` across all pairs

---

### `BallBallCollision.cs` — Impulse Solver with Throw
**Normal impulse:**
```
J_n = −(1+e)·v_rel_n / (2/m + (r_a×n̂)²/I + (r_b×n̂)²/I)
```

**Tangential impulse (throw):**
```
V_rel_t = V_rel − (V_rel·n̂)·n̂
J_t = min( |V_rel_t|/denom_t,  μ·|J_n| )   ← Coulomb clamped
```

Applied via Newton's 3rd law: ball A gets `+J`, ball B gets `−J`.
Angular velocity updated: `Δω = (r × J) / I`.

---

### `CushionCollision.cs` — Rail Collision
- **Detection**: `dist(ball_center, segment) < R`
- **Depenetration**: push ball to exactly R from cushion face
- **Restitution profile** (Marlow 1994):

| Contact height h (fraction of 2R) | e_y |
|---|---|
| h ≤ 0.625 | 0.50 (low) |
| 0.625 → 0.700 | lerp 0.50→0.75 |
| 0.700 → 0.750 | lerp 0.75→0.60 |
| h > 0.750 | 0.60 (high) |

- Tangential restitution `e_x = 0.98` (low rail friction)
- Tangential friction impulse (Coulomb-clamped) affects spin

---

### `TableGeometry.cs` — Blender-Verified Table

Geometry is aligned to `customtable.blend` — all constants verified against the 3-D model.

```
X axis = LONG  (foot rail → head rail)   HalfLong  = 1.27 m
Y axis = SHORT (left rail → right rail)  HalfShort = 0.635 m
Z = 0  = cloth surface; ball centres at Z = BallRadius
```

**Gate constants (measured from Blender):**

| Constant | Value | Meaning |
|---|---|---|
| `CornerGateX` | 1.2124 | X threshold where short rail ends / corner pocket begins |
| `CornerGateY` | 0.5774 | Y threshold where long rail ends / corner pocket begins |
| `SideGateX`   | 0.058  | X half-width of side pocket throat |
| `PocketRadius`| 0.06   | Unified capture radius for all 6 pockets |

**`CheckCollision()` — static gate-logic method (mirrors Blender `TablePhysics`):**
```
Priority order (no dead zones):
1. POCKET:     InsideCircle(|x|,|y|, corner or side pocket) → Sunk
2. LONG RAIL:  |y|+R ≥ HalfShort AND SideGateX < |x| < CornerGateX → BounceY
               velY *= −RES; snapY = sign(y)*(HalfShort−R)
3. SHORT RAIL: |x|+R ≥ HalfLong  AND |y| < CornerGateY → BounceX
               velX *= −RES; snapX = sign(x)*(HalfLong−R)
```
Depenetration (snap) is applied on every bounce. `RES = RestitutionCushionNominal = 0.75`.

**6 cushions** — endpoints derived from gate constants (always in sync with gate logic):
- Long rail at Y = −HalfShort: two segments (foot half + head half, gap at side pocket)
- Long rail at Y = +HalfShort: two segments (same)
- Short (foot) rail at X = −HalfLong: one segment, Y ∈ [−CGY, +CGY]
- Short (head) rail at X = +HalfLong: one segment, Y ∈ [−CGY, +CGY]

**6 pockets** (unified radius `0.06 m`):
- 4 corner pockets at (±HalfLong, ±HalfShort)
- 2 side pockets at (0, ±HalfShort)

**Special positions:**
- `FootSpot`: `(−HalfLong/2, 0, R)` — rack position (Blender −X quarter)
- `HeadSpot`: `(+HalfLong/2, 0, R)` — cue-ball in-hand (Blender +X quarter)

---

### `Simulation.cs` — Main Loop

```
Step(frameDt):
  remaining = frameDt
  while remaining > ε:
    event = CCD.FindEarliest(balls, remaining)
    advanceTo = event?.TOI ?? min(remaining, 1/600)

    foreach ball: BallDynamics.Integrate(ball, advanceTo)

    if event: BallBallCollision.Resolve(event.A, event.B)

    foreach ball: CushionCollision.ResolveAll(ball, cushions)

    foreach ball: check pocket capture → deactivate

    remaining -= advanceTo
```

- **Safety cap**: 2000 sub-iterations max per frame
- **`IsAtRest`**: returns `true` when all active balls are `Stationary`
- **`PocketEvents`**: list of `{Ball, Pocket, TimeIntoFrame}` cleared each Step

---

## Integration Notes

### Godot 4.6
- Consume `Simulation.Step(delta)` in `_Process(double delta)`
- Read `ball.Position` / `ball.AngularVelocity` → apply to `Node3D` transforms
- `PhysicsConstants.BallRadius` matches the mesh scale (set mesh radius to 0.028575 m)
- Disable Godot's own physics for billiard ball nodes (`RigidBody3D` → `StaticBody3D` or custom)

### Threading
- Simulation is single-threaded by design
- Safe to run in a background `Task` and marshal results to main thread each frame

### Tuning
All coefficients live in `PhysicsConstants.cs`. Typical tuning targets:
- `MuSlide` / `MuRoll`: cloth speed feel
- `RestitutionBallBall`: liveliness of collisions
- `RestitutionCushionNominal`: rail "kick"
- `CueTipMassRatio`: squirt severity

---

## What Was Intentionally Excluded
| Feature | Reason |
|---|---|
| Airborne ball state | Not needed for regulation play; adds complexity |
| Unity/Godot coupling in engine | Renderer-agnostic by design |
| Thread safety / locks | Single-threaded simulation loop; caller manages |
| Runge-Kutta integration | Euler at 600 Hz is sufficient; RK4 buys nothing here |
| Ball–ball CCD for cushions | Discrete check post-integrate is standard practice |
