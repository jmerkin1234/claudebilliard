namespace BilliardsPhysics.Core;

/// <summary>
/// Single source of truth for all physical and geometric constants.
/// All values are based on WPA (World Pool-Billiard Association) specifications
/// and empirical data from Mathavan et al. (2010) and Marlow (1994).
/// </summary>
public static class PhysicsConstants
{
    // -------------------------------------------------------------------------
    // Ball geometry & mass
    // -------------------------------------------------------------------------

    /// <summary>Standard billiard ball radius in meters (2.25 inches).</summary>
    public const double BallRadius = 0.028575;

    /// <summary>Standard billiard ball mass in kilograms (5.5 oz).</summary>
    public const double BallMass = 0.15592;

    /// <summary>Moment of inertia factor for a uniform solid sphere: I = Factor * m * R².</summary>
    public const double InertiaSphereFactor = 2.0 / 5.0;

    /// <summary>Ball moment of inertia (kg·m²).</summary>
    public static readonly double BallInertia =
        InertiaSphereFactor * BallMass * BallRadius * BallRadius;

    // -------------------------------------------------------------------------
    // Friction coefficients (Mathavan 2010, Table 1)
    // -------------------------------------------------------------------------

    /// <summary>Sliding kinetic friction coefficient (ball on cloth).</summary>
    public const double MuSlide = 0.20;

    /// <summary>Rolling resistance coefficient (ball on cloth).</summary>
    public const double MuRoll = 0.016;

    /// <summary>Ball–ball tangential (throw) friction coefficient.</summary>
    public const double MuBallBall = 0.06;

    /// <summary>Ball–cushion tangential friction coefficient.</summary>
    public const double MuCushion = 0.08;

    // -------------------------------------------------------------------------
    // Restitution
    // -------------------------------------------------------------------------

    /// <summary>Ball–ball coefficient of restitution (normal direction).</summary>
    public const double RestitutionBallBall = 0.95;

    /// <summary>
    /// Cushion restitution along the rail axis (tangential).
    /// Energy loss along the rail is very low.
    /// </summary>
    public const double RestitutionCushionTangential = 0.98;

    // -------------------------------------------------------------------------
    // Cushion height profile (Marlow 1994)
    // Restitution in the normal-to-rail direction varies with contact height.
    // Contact height h is expressed as a fraction of ball diameter (2R).
    // -------------------------------------------------------------------------

    /// <summary>Low contact threshold (fraction of 2R). Below this: low restitution.</summary>
    public const double CushionHeightLow = 0.625;

    /// <summary>High contact threshold (fraction of 2R). Above this: reduced restitution.</summary>
    public const double CushionHeightHigh = 0.750;

    /// <summary>Restitution for low contact height (ball hits cushion low).</summary>
    public const double RestitutionCushionLow = 0.50;

    /// <summary>Restitution for nominal WPA contact height (~0.7 * 2R).</summary>
    public const double RestitutionCushionNominal = 0.75;

    /// <summary>Restitution for high contact height (ball hits cushion high).</summary>
    public const double RestitutionCushionHigh = 0.60;

    /// <summary>
    /// WPA nominal cushion contact height as a fraction of 2R.
    /// Used to interpolate restitution between profile points.
    /// </summary>
    public const double CushionHeightNominal = 0.700;

    // -------------------------------------------------------------------------
    // Gravity
    // -------------------------------------------------------------------------

    /// <summary>Gravitational acceleration (m/s²).</summary>
    public const double Gravity = 9.80665;

    // -------------------------------------------------------------------------
    // Simulation
    // -------------------------------------------------------------------------

    /// <summary>Fixed simulation timestep in seconds (600 Hz).</summary>
    public const double FixedTimeStep = 1.0 / 600.0;

    /// <summary>
    /// Velocity threshold below which a ball is considered stationary (m/s).
    /// Prevents perpetual micro-motion from floating-point accumulation.
    /// </summary>
    public const double VelocityEpsilon = 1e-5;

    /// <summary>
    /// Angular velocity threshold below which spin is zeroed (rad/s).
    /// </summary>
    public const double AngularEpsilon = 1e-5;

    /// <summary>
    /// Contact-point velocity threshold for slide→roll transition (m/s).
    /// </summary>
    public const double ContactVelocityEpsilon = 1e-4;

    // -------------------------------------------------------------------------
    // Table geometry — verified from Blender model (customtable.blend)
    //
    // Coordinate convention:
    //   X axis = LONG axis   Rail_Foot (left end) → Rail_Head (right end)
    //   Y axis = SHORT axis  Rail_BL/BR (bottom) → Rail_TL/TR (top)
    //   Z = 0  = cloth surface; ball centres rest at Z = BallRadius
    //
    // All values measured from the actual mesh, not approximated.
    // -------------------------------------------------------------------------

    // ── Felt (playing surface) bounds ─────────────────────────────────────────
    public const double FeltLeftX   = -1.276035;
    public const double FeltRightX  =  1.263965;
    public const double FeltBottomY = -0.639851;
    public const double FeltTopY    =  0.630149;
    public const double FeltTopZ    =  0.001001;   // cloth surface Z

    // ── Inner rail face positions (nose = physics bounce boundary) ────────────
    /// <summary>Rail_Foot inner face X (left end rail).</summary>
    public const double LeftInnerX   = -1.245875;

    /// <summary>Rail_Head inner face X (right end rail).</summary>
    public const double RightInnerX  =  1.233805;

    /// <summary>Rail_BL / Rail_BR inner face Y (bottom long rails).</summary>
    public const double BottomInnerY = -0.603723;

    /// <summary>Rail_TL / Rail_TR inner face Y (top long rails).</summary>
    public const double TopInnerY    =  0.594021;

    // ── Long rail (TL/TR/BL/BR) active X spans ────────────────────────────────
    public const double Rail_TL_XMin = -1.218885;
    public const double Rail_TL_XMax = -0.069535;
    public const double Rail_TR_XMin =  0.057465;
    public const double Rail_TR_XMax =  1.206815;
    public const double Rail_BL_XMin = -1.218885;
    public const double Rail_BL_XMax = -0.069535;
    public const double Rail_BR_XMin =  0.057465;
    public const double Rail_BR_XMax =  1.206815;

    // ── End rail (Foot/Head) active Y spans ───────────────────────────────────
    public const double Rail_Foot_YMin = -0.582701;
    public const double Rail_Foot_YMax =  0.572999;
    public const double Rail_Head_YMin = -0.582701;
    public const double Rail_Head_YMax =  0.572999;

    // ── Pocket capture radii ──────────────────────────────────────────────────
    public const double CornerPocketRadius = 0.05715;   // diameter 0.1143 m
    public const double SidePocketRadius   = 0.06350;   // diameter 0.1270 m

    // ── Pocket centre positions ───────────────────────────────────────────────
    public const double Pocket_TL_X = -1.276035;  public const double Pocket_TL_Y =  0.630149;
    public const double Pocket_TC_X = -0.006035;  public const double Pocket_TC_Y =  0.630149;
    public const double Pocket_TR_X =  1.263965;  public const double Pocket_TR_Y =  0.630149;
    public const double Pocket_BL_X = -1.276035;  public const double Pocket_BL_Y = -0.639851;
    public const double Pocket_BC_X = -0.006035;  public const double Pocket_BC_Y = -0.639851;
    public const double Pocket_BR_X =  1.263965;  public const double Pocket_BR_Y = -0.639851;

    // ── Rail mesh centres (for Godot/Unity node placement) ───────────────────
    public const double Rail_TL_X = -0.644210;  public const double Rail_TL_Y =  0.612085;  public const double Rail_TL_Z = 0.021001;
    public const double Rail_TR_X =  0.632140;  public const double Rail_TR_Y =  0.612085;  public const double Rail_TR_Z = 0.021001;
    public const double Rail_BL_X = -0.644210;  public const double Rail_BL_Y = -0.621787;  public const double Rail_BL_Z = 0.021001;
    public const double Rail_BR_X =  0.632140;  public const double Rail_BR_Y = -0.621787;  public const double Rail_BR_Z = 0.021001;
    public const double Rail_Foot_X = -1.260955; public const double Rail_Foot_Y = -0.004851; public const double Rail_Foot_Z = 0.021001;
    public const double Rail_Head_X =  1.248885; public const double Rail_Head_Y = -0.004851; public const double Rail_Head_Z = 0.021001;

    // ── Rail dimensions ───────────────────────────────────────────────────────
    public const double LongRailLength = 1.14935;
    public const double EndRailLength  = 1.15570;
    public const double LongRailWidth  = 0.036128;
    public const double EndRailWidth   = 0.030160;
    public const double RailHeight     = 0.040000;

    // ── Derived gate constants (for CheckCollision — from inner face positions) ─
    // These replace the old approximate CornerGateX/Y and SideGateX values.
    // Named to match the CheckCollision logic: active rail span endpoints.

    /// <summary>Long rail active X: outer end (corner pocket side). Same for TL/BL.</summary>
    public const double CornerGateX_Left  = -Rail_TL_XMin;   // = 1.218885 (|Rail_TL_XMin|)

    /// <summary>Long rail active X: outer end (corner pocket side). Same for TR/BR.</summary>
    public const double CornerGateX_Right =  Rail_TR_XMax;   // = 1.206815

    /// <summary>Long rail active X: inner end (side pocket side). Left half.</summary>
    public const double SideGateX_Left  = -Rail_TL_XMax;     // = 0.069535

    /// <summary>Long rail active X: inner end (side pocket side). Right half.</summary>
    public const double SideGateX_Right =  Rail_TR_XMin;     // = 0.057465

    /// <summary>End rail active Y: outer ends (corner pocket side).</summary>
    public const double CornerGateY = -Rail_Foot_YMin;        // = 0.582701

    // Unified approximations for CheckCollision (average of L/R asymmetry):
    public const double HalfLong  = (LeftInnerX  * -1 + RightInnerX)  / 2.0;  // ≈ 1.2399
    public const double HalfShort = (BottomInnerY * -1 + TopInnerY)   / 2.0;  // ≈ 0.5989
    public const double PocketRadius = CornerPocketRadius;
    public const double CornerGateX  = (CornerGateX_Left + CornerGateX_Right) / 2.0;  // ≈ 1.2129
    public const double SideGateX    = (SideGateX_Left   + SideGateX_Right)   / 2.0;  // ≈ 0.0635

    // Corner jaw face endpoints
    public const double CornerFaceInnerX = CornerGateX;
    public const double CornerFaceInnerY = HalfShort;
    public const double CornerFaceOuterX = HalfLong;
    public const double CornerFaceOuterY = CornerGateY;

    // -------------------------------------------------------------------------
    // Cue strike
    // -------------------------------------------------------------------------

    /// <summary>
    /// Effective contact duration for cue–ball impulse (seconds).
    /// Used only when converting force to impulse; not physically simulated.
    /// </summary>
    public const double CueContactDuration = 0.001;

    /// <summary>
    /// Cue tip mass ratio for squirt calculation (tip mass / ball mass).
    /// A typical leather tip is roughly 2–3% of ball mass.
    /// </summary>
    public const double CueTipMassRatio = 0.025;
}
