using BilliardsPhysics.Table;
using BilliardsPhysics.Collision;
using BilliardsPhysics.Dynamics;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using BilliardsPhysics.Core;


namespace BilliardsPhysics;

/// <summary>
/// Represents the pocketing of a ball during the simulation.
/// </summary>
/// <param name="Ball">The ball that was pocketed.</param>
/// <param name="Pocket">The pocket it fell into.</param>
/// <param name="TimeIntoFrame">
///   Seconds elapsed within the current <see cref="Simulation.Step"/> call at the
///   moment of pocketing. Equal to <c>frameDt − remaining + advanceTo</c>.
/// </param>
public sealed record PocketEvent(BallState Ball, Pocket Pocket, double TimeIntoFrame);

/// <summary>
/// Top-level billiards physics simulation.
///
/// <para>
/// <b>Loop design:</b> Each call to <see cref="Step"/> advances the simulation by
/// <paramref name="frameDt"/> seconds using an event-driven substep strategy:
/// <list type="number">
///   <item>CCD sweeps all active ball pairs for the nearest collision.</item>
///   <item>All balls are advanced to that TOI.</item>
///   <item>The collision is resolved (impulse solver).</item>
///   <item>Cushion proximity is checked and resolved for all balls.</item>
///   <item>Pocket proximity is checked; pocketed balls are deactivated.</item>
///   <item>Repeat until remaining time &lt; ε.</item>
/// </list>
/// If no CCD event is found within the remaining interval, all balls are advanced
/// the full remainder and friction dynamics are integrated at the fixed 600 Hz rate.
/// </para>
/// </summary>
public sealed class Simulation
{
    // -------------------------------------------------------------------------
    // State
    // -------------------------------------------------------------------------

    /// <summary>All balls currently registered in the simulation.</summary>
    public IReadOnlyList<BallState> Balls => _balls;
    private readonly List<BallState> _balls = new List<BallState>();

    /// <summary>The table this simulation runs on.</summary>
    public TableGeometry Table { get; }

    /// <summary>Accumulated simulation time (seconds) since construction.</summary>
    public double ElapsedTime { get; private set; }

    /// <summary>
    /// Pocketed-ball events raised during the most recent <see cref="Step"/> call.
    /// Cleared at the start of each Step.
    /// </summary>
    public IReadOnlyList<PocketEvent> PocketEvents => _pocketEvents;
    private readonly List<PocketEvent> _pocketEvents = new List<PocketEvent>();

    // -------------------------------------------------------------------------
    // Configuration
    // -------------------------------------------------------------------------

    private readonly double _fixedDt = PhysicsConstants.FixedTimeStep;

    /// <summary>Maximum CCD sub-iterations per frame (guards against infinite loops).</summary>
    public const int MaxSubStepsPerFrame = 2000;

    // -------------------------------------------------------------------------
    // Construction
    // -------------------------------------------------------------------------

    /// <summary>Creates a simulation on <paramref name="table"/>.</summary>
    public Simulation(TableGeometry? table = null)
    {
        Table = table ?? new TableGeometry();
    }

    // -------------------------------------------------------------------------
    // Ball management
    // -------------------------------------------------------------------------

    /// <summary>Registers a ball with the simulation. Must be called before the first Step.</summary>
    public void AddBall(BallState ball) => _balls.Add(ball);

    /// <summary>Removes all balls and resets elapsed time.</summary>
    public void Reset()
    {
        _balls.Clear();
        _pocketEvents.Clear();
        ElapsedTime = 0.0;
        SubStepLimitReached = false;
    }

    // -------------------------------------------------------------------------
    // Main step
    // -------------------------------------------------------------------------

    /// <summary>
    /// Set to <see langword="true"/> when the last <see cref="Step"/> call hit
    /// <see cref="MaxSubStepsPerFrame"/> before exhausting the frame time budget.
    /// Indicates the simulation was unable to fully resolve all events in the frame —
    /// useful for debugging runaway collision scenarios.
    /// </summary>
    public bool SubStepLimitReached { get; private set; }

    /// <summary>
    /// Advances the simulation by <paramref name="frameDt"/> seconds.
    /// Caller should pass a consistent wall-clock delta (e.g. 1/60 for 60 fps display).
    /// </summary>
    /// <param name="frameDt">Frame duration in seconds.</param>
    public void Step(double frameDt)
    {
        _pocketEvents.Clear();
        SubStepLimitReached = false;

        var activeBalls = _balls.Where(b => b.IsActive).ToList();
        if (activeBalls.Count == 0)
        {
            ElapsedTime += frameDt;
            return;
        }

        double remaining = frameDt;
        int safetyCounter = 0;

        while (remaining > 1e-9)
        {
            if (safetyCounter++ >= MaxSubStepsPerFrame)
            {
                SubStepLimitReached = true;

#if UNITY_EDITOR || DEBUG
                throw new InvalidOperationException(
                    $"Simulation.Step exceeded {MaxSubStepsPerFrame} substeps with " +
                    $"{remaining:G4}s remaining. Likely cause: degenerate overlap or " +
                    $"extremely high ball speed. Check initial conditions.");
#else
                break;
#endif
            }

            // ----------------------------------------------------------------
            // 1. Find earliest CCD event within remaining time
            // ----------------------------------------------------------------
            var ccdEvent  = CCD.FindEarliestBallBallCollision(activeBalls, remaining);
            double advanceTo = ccdEvent?.TimeOfImpact ?? Math.Min(remaining, _fixedDt);

            // ----------------------------------------------------------------
            // 2. Integrate friction dynamics for all balls up to advanceTo
            // ----------------------------------------------------------------
            if (advanceTo > 1e-12)
            {
                foreach (var ball in activeBalls)
                    BallDynamics.Integrate(ball, advanceTo);
            }

            // ----------------------------------------------------------------
            // 3. Resolve ball–ball collision (if CCD found one)
            // ----------------------------------------------------------------
            if (ccdEvent is not null)
                BallBallCollision.Resolve(ccdEvent.BallA, ccdEvent.BallB);

            // ----------------------------------------------------------------
            // 4. Resolve cushion contacts for all balls
            // ----------------------------------------------------------------
            foreach (var ball in activeBalls)
                CushionCollision.ResolveAll(ball, Table.Cushions);

            // ----------------------------------------------------------------
            // 5. Check pocket capture
            //    TimeIntoFrame = time elapsed so far in this Step call
            //                  = frameDt - remaining + advanceTo
            // ----------------------------------------------------------------
            double timeIntoFrame = frameDt - remaining + advanceTo;

            foreach (var ball in activeBalls)
            {
                if (Table.IsPocketed(ball, out var pocket))
                {
                    ball.IsActive        = false;
                    ball.Velocity        = Vector3.Zero;
                    ball.AngularVelocity = Vector3.Zero;
                    ball.State           = MotionState.Stationary;

                    _pocketEvents.Add(new PocketEvent(ball, pocket!, timeIntoFrame));
                }
            }

            // ----------------------------------------------------------------
            // 6. Rebuild active list (balls may have been pocketed)
            // ----------------------------------------------------------------
            activeBalls = _balls.Where(b => b.IsActive).ToList();

            remaining -= advanceTo;
        }

        ElapsedTime += frameDt;
    }

    // -------------------------------------------------------------------------
    // Convenience queries
    // -------------------------------------------------------------------------

    /// <summary>
    /// Returns <see langword="true"/> if every active ball is stationary
    /// (no more physics work to do this rack).
    /// </summary>
    public bool IsAtRest =>
        _balls.Where(b => b.IsActive).All(b => b.State == MotionState.Stationary);

    /// <summary>
    /// Returns the cue ball (Id == 0), or <see langword="null"/> if not present.
    /// </summary>
    public BallState? CueBall =>
        _balls.FirstOrDefault(b => b.Id == 0 && b.IsActive);
}
