namespace BilliardsPhysics.Table;

public sealed record CushionSegment(Vector3 Start, Vector3 End, Vector3 OutwardNormal);
public sealed record Pocket(Vector3 Center, float Radius);

public enum CollisionResult
{
    None,
    Sunk,
    BounceY,
    BounceX,
    BounceCorner,
}

/// <summary>
/// Table geometry aligned to the verified Blender model.
///
/// Axis convention:
///   X = long axis    Rail_Foot (left, −X) → Rail_Head (right, +X)
///   Y = short axis   Rail_BL/BR (bottom, −Y) → Rail_TL/TR (top, +Y)
///   Z = 0            cloth surface
///
/// The table is NOT perfectly symmetric — left/right and top/bottom
/// inner face positions differ by ~12mm. All values are exact mesh measurements.
/// </summary>
public sealed class TableGeometry
{
    // Inner face positions (nose = physics boundary)
    private static readonly float s_LeftX   = (float)PhysicsConstants.LeftInnerX;    // -1.245875
    private static readonly float s_RightX  = (float)PhysicsConstants.RightInnerX;   //  1.233805
    private static readonly float s_BotY    = (float)PhysicsConstants.BottomInnerY;  // -0.603723
    private static readonly float s_TopY    = (float)PhysicsConstants.TopInnerY;     //  0.594021

    // Rail active X spans
    private static readonly float s_TL_XMin = (float)PhysicsConstants.Rail_TL_XMin;   // -1.218885
    private static readonly float s_TL_XMax = (float)PhysicsConstants.Rail_TL_XMax;   // -0.069535
    private static readonly float s_TR_XMin = (float)PhysicsConstants.Rail_TR_XMin;   //  0.057465
    private static readonly float s_TR_XMax = (float)PhysicsConstants.Rail_TR_XMax;   //  1.206815

    // End rail active Y spans
    private static readonly float s_EY_Min  = (float)PhysicsConstants.Rail_Foot_YMin; // -0.582701
    private static readonly float s_EY_Max  = (float)PhysicsConstants.Rail_Foot_YMax; //  0.572999

    // Pocket radii
    private static readonly float s_CR = (float)PhysicsConstants.CornerPocketRadius; // 0.05715
    private static readonly float s_SR = (float)PhysicsConstants.SidePocketRadius;   // 0.06350

    private static readonly float s_R  = (float)PhysicsConstants.BallRadius;

    // ─────────────────────────────────────────────────────────────────────────
    public IReadOnlyList<CushionSegment> Cushions { get; }
    public IReadOnlyList<Pocket>         Pockets  { get; }

    // Foot spot: ¼ length from foot rail on X axis
    public Vector3 FootSpot { get; } = new(s_LeftX  * 0.5f, 0f, s_R);
    public Vector3 HeadSpot { get; } = new(s_RightX * 0.5f, 0f, s_R);

    public TableGeometry()
    {
        Cushions = BuildCushions();
        Pockets  = BuildPockets();
    }

    // ─────────────────────────────────────────────────────────────────────────
    // CheckCollision
    // ─────────────────────────────────────────────────────────────────────────

    /// <summary>
    /// Tests ball position against all 6 pockets and all rail bounce zones.
    /// Uses per-rail exact boundaries — the table is not assumed symmetric.
    ///
    /// Priority: Pocket → Corner jaw → Long rail → Short rail.
    /// </summary>
    public static CollisionResult CheckCollision(
        double x, double y,
        ref double velX, ref double velY,
        out double snapX, out double snapY)
    {
        snapX = x; snapY = y;

        const double R   = PhysicsConstants.BallRadius;
        const double RES = PhysicsConstants.RestitutionCushionNominal;

        // Exact rail boundaries
        const double LEFT_X  = PhysicsConstants.LeftInnerX;    // -1.245875
        const double RIGHT_X = PhysicsConstants.RightInnerX;   //  1.233805
        const double BOT_Y   = PhysicsConstants.BottomInnerY;  // -0.603723
        const double TOP_Y   = PhysicsConstants.TopInnerY;     //  0.594021

        const double TL_XMIN = PhysicsConstants.Rail_TL_XMin;   // -1.218885
        const double TL_XMAX = PhysicsConstants.Rail_TL_XMax;   // -0.069535
        const double TR_XMIN = PhysicsConstants.Rail_TR_XMin;   //  0.057465
        const double TR_XMAX = PhysicsConstants.Rail_TR_XMax;   //  1.206815

        const double EY_MIN  = PhysicsConstants.Rail_Foot_YMin; // -0.582701
        const double EY_MAX  = PhysicsConstants.Rail_Foot_YMax; //  0.572999

        const double CR = PhysicsConstants.CornerPocketRadius;
        const double SR = PhysicsConstants.SidePocketRadius;

        // ── 1. POCKET CHECK ──────────────────────────────────────────────────
        // Corner pockets
        if (Dist2(x, y, PhysicsConstants.Pocket_TL_X, PhysicsConstants.Pocket_TL_Y) < CR * CR) return CollisionResult.Sunk;
        if (Dist2(x, y, PhysicsConstants.Pocket_TR_X, PhysicsConstants.Pocket_TR_Y) < CR * CR) return CollisionResult.Sunk;
        if (Dist2(x, y, PhysicsConstants.Pocket_BL_X, PhysicsConstants.Pocket_BL_Y) < CR * CR) return CollisionResult.Sunk;
        if (Dist2(x, y, PhysicsConstants.Pocket_BR_X, PhysicsConstants.Pocket_BR_Y) < CR * CR) return CollisionResult.Sunk;
        // Side pockets
        if (Dist2(x, y, PhysicsConstants.Pocket_TC_X, PhysicsConstants.Pocket_TC_Y) < SR * SR) return CollisionResult.Sunk;
        if (Dist2(x, y, PhysicsConstants.Pocket_BC_X, PhysicsConstants.Pocket_BC_Y) < SR * SR) return CollisionResult.Sunk;

        // ── 2. TOP LONG RAILS (Rail_TL and Rail_TR, nose at Y = TOP_Y) ───────
        if (y + R >= TOP_Y)
        {
            bool onTL = x >= TL_XMIN && x <= TL_XMAX;
            bool onTR = x >= TR_XMIN && x <= TR_XMAX;
            if (onTL || onTR)
            {
                if (velY > 0)
                {
                    velY  = -velY * RES;
                    snapY = TOP_Y - R;
                }
                return CollisionResult.BounceY;
            }
        }

        // ── 3. BOTTOM LONG RAILS (Rail_BL and Rail_BR, nose at Y = BOT_Y) ───
        if (y - R <= BOT_Y)
        {
            bool onBL = x >= TL_XMIN && x <= TL_XMAX;
            bool onBR = x >= TR_XMIN && x <= TR_XMAX;
            if (onBL || onBR)
            {
                if (velY < 0)
                {
                    velY  = -velY * RES;
                    snapY = BOT_Y + R;
                }
                return CollisionResult.BounceY;
            }
        }

        // ── 4. FOOT RAIL (Rail_Foot, nose at X = LEFT_X, left end) ──────────
        if (x - R <= LEFT_X)
        {
            if (y >= EY_MIN && y <= EY_MAX)
            {
                if (velX < 0)
                {
                    velX  = -velX * RES;
                    snapX = LEFT_X + R;
                }
                return CollisionResult.BounceX;
            }
        }

        // ── 5. HEAD RAIL (Rail_Head, nose at X = RIGHT_X, right end) ─────────
        if (x + R >= RIGHT_X)
        {
            if (y >= EY_MIN && y <= EY_MAX)
            {
                if (velX > 0)
                {
                    velX  = -velX * RES;
                    snapX = RIGHT_X - R;
                }
                return CollisionResult.BounceX;
            }
        }

        return CollisionResult.None;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // IsPocketed (used by Simulation loop)
    // ─────────────────────────────────────────────────────────────────────────

    public bool IsPocketed(BallState ball, out Pocket? pocket)
    {
        foreach (var p in Pockets)
        {
            float dx = ball.Position.X - p.Center.X;
            float dy = ball.Position.Y - p.Center.Y;
            if (dx * dx + dy * dy <= p.Radius * p.Radius)
            {
                pocket = p;
                return true;
            }
        }
        pocket = null;
        return false;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Geometry builders
    // ─────────────────────────────────────────────────────────────────────────

    private static IReadOnlyList<CushionSegment> BuildCushions()
    {
        float z = 0f;
        return new List<CushionSegment>
        {
            // Top long rails (Y = TopInnerY, normal → −Y toward centre)
            new CushionSegment(new(s_TL_XMin, s_TopY, z), new(s_TL_XMax, s_TopY, z), new(0f, -1f, 0f)),
            new CushionSegment(new(s_TR_XMin, s_TopY, z), new(s_TR_XMax, s_TopY, z), new(0f, -1f, 0f)),

            // Bottom long rails (Y = BottomInnerY, normal → +Y toward centre)
            new CushionSegment(new(s_TL_XMin, s_BotY, z), new(s_TL_XMax, s_BotY, z), new(0f, +1f, 0f)),
            new CushionSegment(new(s_TR_XMin, s_BotY, z), new(s_TR_XMax, s_BotY, z), new(0f, +1f, 0f)),

            // Foot rail (X = LeftInnerX, normal → +X toward centre)
            new CushionSegment(new(s_LeftX,  s_EY_Min, z), new(s_LeftX,  s_EY_Max, z), new(+1f, 0f, 0f)),

            // Head rail (X = RightInnerX, normal → −X toward centre)
            new CushionSegment(new(s_RightX, s_EY_Min, z), new(s_RightX, s_EY_Max, z), new(-1f, 0f, 0f)),
        };
    }

    private static IReadOnlyList<Pocket> BuildPockets()
    {
        float z = 0f;
        return new List<Pocket>
        {
            new Pocket(new((float)PhysicsConstants.Pocket_TL_X, (float)PhysicsConstants.Pocket_TL_Y, z), s_CR),
            new Pocket(new((float)PhysicsConstants.Pocket_TR_X, (float)PhysicsConstants.Pocket_TR_Y, z), s_CR),
            new Pocket(new((float)PhysicsConstants.Pocket_BL_X, (float)PhysicsConstants.Pocket_BL_Y, z), s_CR),
            new Pocket(new((float)PhysicsConstants.Pocket_BR_X, (float)PhysicsConstants.Pocket_BR_Y, z), s_CR),
            new Pocket(new((float)PhysicsConstants.Pocket_TC_X, (float)PhysicsConstants.Pocket_TC_Y, z), s_SR),
            new Pocket(new((float)PhysicsConstants.Pocket_BC_X, (float)PhysicsConstants.Pocket_BC_Y, z), s_SR),
        };
    }

    private static double Dist2(double x, double y, double cx, double cy)
        => (x - cx) * (x - cx) + (y - cy) * (y - cy);
}
