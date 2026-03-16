/*
 * BilliardsPhysics Performance Benchmarks
 *
 * Run with:
 *   dotnet run -c Release --project BilliardsPhysics.Benchmarks
 *
 * Key budget constraint: the simulation runs at 600 Hz fixed timestep.
 * One frame (1/600 s = 1.667 ms) must complete all physics work for a
 * full rack (16 balls, all moving worst-case) in well under budget on
 * a mid-range CPU. Target: < 100 µs per frame for a 16-ball scenario.
 *
 * BenchmarkDotNet reports Mean, Allocated, and Gen0/Gen1/Gen2 GC columns.
 * Zero allocations per hot-path call is the goal for all benchmarks below.
 */

BenchmarkRunner.Run(
[
    typeof(BallDynamicsBenchmarks),
    typeof(CCDBenchmarks),
    typeof(BallBallCollisionBenchmarks),
    typeof(CushionCollisionBenchmarks),
    typeof(CueBallStrikeBenchmarks),
    typeof(FullSimulationBenchmarks),
]);

// =============================================================================
// 1. BallDynamics — friction integration hot path
// =============================================================================

[MemoryDiagnoser]
[SimpleJob]
public class BallDynamicsBenchmarks
{
    private BallState _sliding  = null!;
    private BallState _rolling  = null!;
    private const double Dt = PhysicsConstants.FixedTimeStep;

    [GlobalSetup]
    public void Setup()
    {
        _sliding = new BallState
        {
            Id       = 0, IsActive = true,
            Position = new Vector3(0f, 0f, (float)PhysicsConstants.BallRadius),
            Velocity = new Vector3(2f, 0.5f, 0f),
            AngularVelocity = new Vector3(0f, 0f, 5f),
            State    = MotionState.Sliding
        };

        float R = (float)PhysicsConstants.BallRadius;
        _rolling = new BallState
        {
            Id       = 1, IsActive = true,
            Position = new Vector3(0f, 0f, R),
            Velocity = new Vector3(1.0f, 0f, 0f),
            AngularVelocity = new Vector3(0f, -1.0f / R, 0f),
            State    = MotionState.Rolling
        };
    }

    /// <summary>Single friction integration step for a sliding ball.</summary>
    [Benchmark]
    public void Integrate_Sliding() => BallDynamics.Integrate(_sliding, Dt);

    /// <summary>Single friction integration step for a rolling ball.</summary>
    [Benchmark]
    public void Integrate_Rolling() => BallDynamics.Integrate(_rolling, Dt);
}

// =============================================================================
// 2. CCD — swept-sphere pair test
// =============================================================================

[MemoryDiagnoser]
[SimpleJob]
public class CCDBenchmarks
{
    private BallState   _a = null!;
    private BallState   _b = null!;
    private BallState[] _rack = null!;
    private const double Dt = PhysicsConstants.FixedTimeStep;

    [GlobalSetup]
    public void Setup()
    {
        float R = (float)PhysicsConstants.BallRadius;

        _a = new BallState
        {
            Id = 0, IsActive = true,
            Position = new Vector3(-0.1f, 0f, R),
            Velocity = new Vector3(3f, 0f, 0f),
            State    = MotionState.Sliding
        };
        _b = new BallState
        {
            Id = 1, IsActive = true,
            Position = new Vector3(0.1f, 0f, R),
            Velocity = new Vector3(-3f, 0f, 0f),
            State    = MotionState.Sliding
        };

        // 16-ball rack (cue + 15 object balls), all sliding — worst-case O(n²) pairs
        _rack = new BallState[16];
        float dia = (float)(2 * PhysicsConstants.BallRadius);
        for (int i = 0; i < 16; i++)
        {
            _rack[i] = new BallState
            {
                Id = i, IsActive = true,
                Position = new Vector3(i * dia * 1.5f, 0f, R),
                Velocity = new Vector3(i % 2 == 0 ? 1f : -1f, 0f, 0f),
                State    = MotionState.Sliding
            };
        }
    }

    /// <summary>Single ball-pair CCD test.</summary>
    [Benchmark]
    public bool SinglePairTest()
    {
        CCD.BallBallTest(_a, _b, Dt, out _);
        return true;
    }

    /// <summary>Find earliest collision across all 16-ball pairs (120 tests).</summary>
    [Benchmark]
    public BallCollisionEvent? FindEarliest_16Balls() =>
        CCD.FindEarliestBallBallCollision(_rack, Dt);
}

// =============================================================================
// 3. BallBallCollision — impulse solver
// =============================================================================

[MemoryDiagnoser]
[SimpleJob]
public class BallBallCollisionBenchmarks
{
    private BallState _a = null!;
    private BallState _b = null!;

    [IterationSetup]
    public void IterationSetup()
    {
        // Reset each iteration — Resolve modifies state in place
        float R   = (float)PhysicsConstants.BallRadius;
        float Dia = 2f * R;

        _a = new BallState
        {
            Id = 0, IsActive = true,
            Position = new Vector3(0f, 0f, R),
            Velocity = new Vector3(2f, 0f, 0f),
            AngularVelocity = new Vector3(0f, 0f, 5f),
            State    = MotionState.Sliding
        };
        _b = new BallState
        {
            Id = 1, IsActive = true,
            Position = new Vector3(Dia, 0f, R),
            State    = MotionState.Stationary
        };
    }

    /// <summary>Full impulse resolution including throw calculation.</summary>
    [Benchmark]
    public void Resolve_WithThrow() => BallBallCollision.Resolve(_a, _b);
}

// =============================================================================
// 4. CushionCollision — proximity + resolution for all 6 rails
// =============================================================================

[MemoryDiagnoser]
[SimpleJob]
public class CushionCollisionBenchmarks
{
    private BallState      _ball  = null!;
    private TableGeometry  _table = null!;

    [GlobalSetup]
    public void Setup()
    {
        _table = new TableGeometry();
        float R = (float)PhysicsConstants.BallRadius;
        _ball = new BallState
        {
            Id = 0, IsActive = true,
            // Near the right long rail — cushion check will fire
            Position = new Vector3((float)PhysicsConstants.HalfShort - R * 0.99f, 0f, R),
            Velocity = new Vector3(2f, 0f, 0f),
            State    = MotionState.Sliding
        };
    }

    /// <summary>Resolve all 6 cushion segments (typical per-ball per-step cost).</summary>
    [Benchmark]
    public void ResolveAll_6Cushions() => CushionCollision.ResolveAll(_ball, _table.Cushions);
}

// =============================================================================
// 5. CueBallStrike — strike calculation including squirt
// =============================================================================

[MemoryDiagnoser]
[SimpleJob]
public class CueBallStrikeBenchmarks
{
    private BallState _cue = null!;
    private readonly double R = PhysicsConstants.BallRadius;

    [IterationSetup]
    public void IterationSetup()
    {
        _cue = new BallState
        {
            Id       = 0, IsActive = true,
            Position = new Vector3(0f, 0f, (float)PhysicsConstants.BallRadius),
            State    = MotionState.Stationary
        };
    }

    /// <summary>Full cue strike with side spin and squirt calculation.</summary>
    [Benchmark]
    public StrikeResult Strike_WithSquirt() =>
        CueBallStrike.Apply(_cue, Vector3.UnitX, force: 150.0,
            tipOffsetA: R * 0.3, tipOffsetB: R * 0.2);
}

// =============================================================================
// 6. Full Simulation — end-to-end frame step
// =============================================================================

[MemoryDiagnoser]
[SimpleJob]
public class FullSimulationBenchmarks
{
    private Simulation _simBusy = null!;   // all 16 balls moving
    private Simulation _simIdle = null!;   // all balls at rest

    [GlobalSetup]
    public void Setup()
    {
        _simBusy = BuildBusySim();
        _simIdle = BuildIdleSim();
    }

    [IterationSetup]
    public void IterationSetup()
    {
        // Rebuild busy sim each iteration so state is consistent
        _simBusy = BuildBusySim();
    }

    /// <summary>
    /// One 600Hz frame with 16 balls all in motion (worst-case scenario).
    /// Budget: must complete in &lt;&lt; 1.667ms to run in real time.
    /// </summary>
    [Benchmark(Description = "16 balls moving, 1 frame (1/600s)")]
    public void Step_16BallsBusy() => _simBusy.Step(PhysicsConstants.FixedTimeStep);

    /// <summary>
    /// One 600Hz frame with all balls at rest (common case post-shot).
    /// Should be near zero cost.
    /// </summary>
    [Benchmark(Description = "16 balls at rest, 1 frame")]
    public void Step_16BallsIdle() => _simIdle.Step(PhysicsConstants.FixedTimeStep);

    /// <summary>
    /// Full 60fps display frame (10 × 600Hz substeps) with 9 active balls.
    /// This is the real caller cadence from a game engine.
    /// </summary>
    [Benchmark(Description = "9-ball rack, 1 display frame (1/60s)")]
    public void Step_9BallRack_DisplayFrame()
    {
        var sim = Build9BallBreakSim();
        sim.Step(1.0 / 60.0);
    }

    // -------------------------------------------------------------------------
    // Helpers
    // -------------------------------------------------------------------------

    private static Simulation BuildBusySim()
    {
        var sim = new Simulation();
        float R   = (float)PhysicsConstants.BallRadius;
        float dia = 2f * R;

        for (int i = 0; i < 16; i++)
        {
            sim.AddBall(new BallState
            {
                Id       = i,
                IsActive = true,
                Position = new Vector3((i - 8) * dia * 2.0f, 0f, R),
                Velocity = new Vector3(i % 2 == 0 ? 0.5f : -0.5f, 0.2f, 0f),
                AngularVelocity = new Vector3(0f, -0.5f / R, 0f),
                State    = MotionState.Sliding
            });
        }
        return sim;
    }

    private static Simulation BuildIdleSim()
    {
        var sim = new Simulation();
        float R   = (float)PhysicsConstants.BallRadius;
        float dia = 2f * R;

        for (int i = 0; i < 16; i++)
        {
            sim.AddBall(new BallState
            {
                Id       = i,
                IsActive = true,
                Position = new Vector3((i - 8) * dia * 2.0f, 0f, R),
                State    = MotionState.Stationary
            });
        }
        return sim;
    }

    private static Simulation Build9BallBreakSim()
    {
        var sim = new Simulation();
        float R      = (float)PhysicsConstants.BallRadius;
        float dia    = 2f * R;
        float rowGap = (float)(dia * Math.Sqrt(3.0) / 2.0);
        float footX = sim.Table.FootSpot.X;

        // 9-ball diamond rack
        (int id, float dx, float dy)[] rack =
        [
            (1,  0,               0),
            (2, -dia * 0.5f,      rowGap),
            (3,  dia * 0.5f,      rowGap),
            (4, -dia,             rowGap * 2),
            (9,  0,               rowGap * 2),
            (5,  dia,             rowGap * 2),
            (6, -dia * 0.5f,      rowGap * 3),
            (7,  dia * 0.5f,      rowGap * 3),
            (8,  0,               rowGap * 4),
        ];

        foreach (var (id, dx, dy) in rack)
        {
            sim.AddBall(new BallState
            {
                Id = id, IsActive = true,
                Position = new Vector3(footX + dy, dx, R),
                State    = MotionState.Stationary
            });
        }

        // Cue ball with strong break velocity
        var cue = new BallState
        {
            Id = 0, IsActive = true,
            Position = new Vector3(sim.Table.HeadSpot.X, 0f, R),
            State    = MotionState.Stationary
        };
        sim.AddBall(cue);
        CueBallStrike.Apply(cue, new Vector3(-1f, 0f, 0f), force: 250.0,
            tipOffsetA: 0, tipOffsetB: R * 0.2);

        return sim;
    }
}
