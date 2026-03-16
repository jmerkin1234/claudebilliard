/**
 * BilliardsPhysics — Usage Example
 * Demonstrates a full 9-ball break: rack setup, cue strike, simulation loop.
 *
 * Build & run (requires .NET 10 SDK):
 *   dotnet run --project BilliardsPhysics.Example
 */

using System.Numerics;
using BilliardsPhysics;
using BilliardsPhysics.Core;
using BilliardsPhysics.Dynamics;

// ─── 1. Create the simulation ─────────────────────────────────────────────────

var sim = new Simulation();
double R   = PhysicsConstants.BallRadius;
double Dia = 2.0 * R;

// ─── 2. Rack 9 balls in a diamond (standard 9-ball rack) ─────────────────────
//
// Diamond layout (1-ball at apex, 9-ball in center):
//
//          [1]
//        [2] [3]
//      [4] [9] [5]
//        [6] [7]
//          [8]
//
// Axis convention (Blender world space):
//   X = long axis  — foot rail (−HalfLong) → head rail (+HalfLong)
//   Y = short axis — left rail (−HalfShort) → right rail (+HalfShort)
//
// FootSpot is at (−HalfLong/2, 0) — quarter length from the foot rail on X.
// The diamond expands in +X (toward head) and spreads on Y.

float footX  = sim.Table.FootSpot.X;   // anchor: −HalfLong/2
float rowGap = (float)(Dia * Math.Sqrt(3.0) / 2.0);  // row spacing along X
float colGap = (float)Dia;                             // column spacing along Y

// MakeBall: dx = Y offset (columns), dy = X offset (rows toward head rail)
BallState MakeBall(int id, float dx, float dy) => new()
{
    Id       = id,
    IsActive = true,
    Position = new Vector3(footX + dy, dx, (float)R),
    State    = MotionState.Stationary,
};

// Diamond: apex (#1) at FootSpot, rows advance in +X, columns spread in Y
sim.AddBall(MakeBall(1,  0,               0));               // row 0 — apex
sim.AddBall(MakeBall(2, -colGap * 0.5f,   rowGap));          // row 1 left
sim.AddBall(MakeBall(3,  colGap * 0.5f,   rowGap));          // row 1 right
sim.AddBall(MakeBall(4, -colGap,          rowGap * 2));       // row 2 left
sim.AddBall(MakeBall(9,  0,               rowGap * 2));       // row 2 center (9-ball)
sim.AddBall(MakeBall(5,  colGap,          rowGap * 2));       // row 2 right
sim.AddBall(MakeBall(6, -colGap * 0.5f,   rowGap * 3));      // row 3 left
sim.AddBall(MakeBall(7,  colGap * 0.5f,   rowGap * 3));      // row 3 right
sim.AddBall(MakeBall(8,  0,               rowGap * 4));       // row 4 — back

// ─── 3. Place the cue ball at the head spot ──────────────────────────────────
// HeadSpot is at (+HalfLong/2, 0) — quarter length from the head rail on X.

var cueBall = new BallState
{
    Id       = 0,
    IsActive = true,
    Position = new Vector3(sim.Table.HeadSpot.X, 0f, (float)R),
    State    = MotionState.Stationary,
};
sim.AddBall(cueBall);

// ─── 4. Strike the cue ball ───────────────────────────────────────────────────
//
// Hard break shot:
//   - Direction: straight toward rack (−X)
//   - Force: 250 N (strong break)
//   - Tip offset: center hit with slight topspin (b = +R*0.2)
//   - No side spin (a = 0)

var strikeDir = new Vector3(-1f, 0f, 0f);  // toward rack (-X direction)

var strikeResult = CueBallStrike.Apply(
    cueBall,
    strikeDirection: strikeDir,
    force:           250.0,
    tipOffsetA:      0,               // no side spin
    tipOffsetB:      R * 0.2);        // slight topspin

Console.WriteLine("=== 9-Ball Break ===");
Console.WriteLine($"Initial cue ball speed : {cueBall.Velocity.Length():F2} m/s");
Console.WriteLine($"Squirt angle           : {strikeResult.SquirtAngleRadians * 180.0 / Math.PI:F3}°");
Console.WriteLine($"Initial spin (ω)       : {cueBall.AngularVelocity.Length():F1} rad/s");
Console.WriteLine();

// ─── 5. Run the simulation ────────────────────────────────────────────────────

const double frameDt  = 1.0 / 60.0;   // 60 fps display tick
const int    maxFrames = 600;           // 10 seconds max
int          frame     = 0;
var          pocketed  = new List<int>();

while (!sim.IsAtRest && frame < maxFrames)
{
    sim.Step(frameDt);
    frame++;

    // Collect pocketed ball events
    foreach (var evt in sim.PocketEvents)
    {
        pocketed.Add(evt.Ball.Id);
        Console.WriteLine($"[t={sim.ElapsedTime:F2}s] Ball {evt.Ball.Id} pocketed!");
    }
}

// ─── 6. Report results ────────────────────────────────────────────────────────

Console.WriteLine();
Console.WriteLine($"Simulation finished after {frame} frames ({sim.ElapsedTime:F2}s)");
Console.WriteLine($"Balls pocketed : {(pocketed.Count == 0 ? "none" : string.Join(", ", pocketed))}");
Console.WriteLine();
Console.WriteLine("Final ball positions:");

foreach (var ball in sim.Balls.OrderBy(b => b.Id))
{
    string status = ball.IsActive ? "active" : "pocketed";
    Console.WriteLine($"  Ball {ball.Id,2} [{status,-8}]: " +
                      $"pos=({ball.Position.X:+0.000;-0.000}, {ball.Position.Y:+0.000;-0.000})  " +
                      $"speed={ball.Velocity.Length():F3} m/s  " +
                      $"state={ball.State}");
}
