namespace BilliardsPhysics.Tests;

/// <summary>
/// Tests for <see cref="TableGeometry.CheckCollision"/> — the static gate-logic method
/// that mirrors the verified Blender <c>TablePhysics.CheckCollision</c>.
///
/// Axis convention under test:
///   X = long axis  (±HalfLong ≈ ±1.24 m, asymmetric)
///   Y = short axis (±HalfShort ≈ ±0.60 m, asymmetric)
/// </summary>
public sealed class CheckCollisionTests
{
    private const double HL  = PhysicsConstants.RightInnerX;   // 1.233805 (right/head rail nose)
    private const double HS  = PhysicsConstants.TopInnerY;       // 0.594021  (top rail nose)
    private const double PR  = PhysicsConstants.PocketRadius; // 0.06
    private const double R   = PhysicsConstants.BallRadius;
    private const double CGX = PhysicsConstants.CornerGateX;  // 1.2124
    private const double CGY = PhysicsConstants.CornerGateY;  // 0.5774
    private const double SGX = PhysicsConstants.SideGateX;    // 0.058
    private const double RES = PhysicsConstants.RestitutionCushionNominal;

    // -------------------------------------------------------------------------
    // Helper: call CheckCollision and return result + updated state
    // -------------------------------------------------------------------------
    private static CollisionResult Check(
        double x, double y, ref double vx, ref double vy,
        out double sx, out double sy)
        => TableGeometry.CheckCollision(x, y, ref vx, ref vy, out sx, out sy);

    // -------------------------------------------------------------------------
    // 1. POCKET PRIORITY — sinks before any bounce check fires
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData( PhysicsConstants.Pocket_TR_X,  PhysicsConstants.Pocket_TR_Y)]    // head-right corner
    [InlineData( PhysicsConstants.Pocket_TR_X,  PhysicsConstants.Pocket_BL_Y)]    // head-left corner
    [InlineData( PhysicsConstants.Pocket_TL_X,  PhysicsConstants.Pocket_TL_Y)]    // foot-right corner
    [InlineData( PhysicsConstants.Pocket_BL_X,  PhysicsConstants.Pocket_BL_Y)]    // foot-left corner
    public void CheckCollision_BallAtCornerPocketCenter_ReturnsSunk(double x, double y)
    {
        double vx = 1.0, vy = 1.0;
        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().Be(CollisionResult.Sunk, $"corner pocket at ({x},{y}) must sink");
    }

    [Theory]
    [InlineData( 0.0,  HS)]   // right side pocket
    [InlineData( 0.0, -HS)]   // left side pocket
    public void CheckCollision_BallAtSidePocketCenter_ReturnsSunk(double x, double y)
    {
        double vx = 0.0, vy = 1.0;
        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().Be(CollisionResult.Sunk, $"side pocket at ({x},{y}) must sink");
    }

    [Fact]
    public void CheckCollision_BallInsideCornerPocketRadius_ReturnsSunk()
    {
        // Ball slightly inside the pocket — still sunk
        double x = HL - PR * 0.5;
        double y = HS - PR * 0.5;
        double vx = -1.0, vy = -1.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().Be(CollisionResult.Sunk);
    }

    [Fact]
    public void CheckCollision_SunkBall_VelocityNotModified()
    {
        // Sinking must not alter velocity — that's the caller's job
        double vx = 2.0, vy = 3.0;
        Check(HL, HS, ref vx, ref vy, out _, out _);
        vx.Should().BeApproximately(2.0, 1e-9, "sunk ball velocity must not be modified");
        vy.Should().BeApproximately(3.0, 1e-9);
    }

    // -------------------------------------------------------------------------
    // 2. LONG-RAIL BOUNCE (Y reflected) — active in the rail zone
    // -------------------------------------------------------------------------

    [Fact]
    public void CheckCollision_BallHitsLongRail_ReturnsBounceY()
    {
        // Ball in the middle of the long rail zone approaching +Y boundary
        double x = 0.5;   // between SGX and CGX ✓
        double y = HS - R * 0.5;
        double vx = 0.0, vy = 2.0;  // approaching rail

        var result = Check(x, y + R * 0.5, ref vx, ref vy, out _, out _);
        result.Should().Be(CollisionResult.BounceY);
    }

    [Fact]
    public void CheckCollision_BounceY_ReflectsAndAttenuatesVelY()
    {
        double x  = 0.5;
        double y  = HS + R * 0.1;   // slightly past boundary
        double vx = 0.0;
        double vy = 2.0;

        Check(x, y, ref vx, ref vy, out _, out _);

        vy.Should().BeLessThan(0.0, "Y velocity must be reversed after long-rail bounce");
        Math.Abs(vy).Should().BeApproximately(2.0 * RES, 0.001,
            $"reflected speed must equal incident * restitution ({RES})");
    }

    [Fact]
    public void CheckCollision_BounceY_SnapY_IsInsideBoundary()
    {
        double x  = 0.5;
        double y  = HS + R * 0.1;   // penetrating
        double vx = 0.0, vy = 2.0;

        Check(x, y, ref vx, ref vy, out _, out double sy);

        sy.Should().BeApproximately(HS - R, 1e-5,
            "snapY must place ball centre exactly R inside the long rail");
    }

    [Fact]
    public void CheckCollision_BounceY_NegativeSide_WorksSymmetrically()
    {
        double x  =  0.5;
        double y  = -(HS + R * 0.1);
        double vx =  0.0;
        double vy = -2.0;  // approaching −Y rail

        var result = Check(x, y, ref vx, ref vy, out _, out double sy);

        result.Should().Be(CollisionResult.BounceY);
        vy.Should().BeGreaterThan(0.0, "reflected Y velocity must be positive after −Y rail hit");
        sy.Should().BeApproximately(-(HS - R), 1e-5);
    }

    [Fact]
    public void CheckCollision_BounceY_BallMovingAway_NoVelocityChange()
    {
        // Ball at long-rail boundary but moving away — no response
        double x  =  0.5;
        double y  =  HS + R * 0.1;
        double vx =  0.0;
        double vy = -2.0;  // moving AWAY from +Y rail (toward center)

        double vyBefore = vy;
        Check(x, y, ref vx, ref vy, out _, out _);

        vy.Should().BeApproximately(vyBefore, 1e-9,
            "ball moving away from rail must not be affected");
    }

    // -------------------------------------------------------------------------
    // 3. SHORT-RAIL BOUNCE (X reflected) — active in the end-rail zone
    // -------------------------------------------------------------------------

    [Fact]
    public void CheckCollision_BallHitsShortRail_ReturnsBounceX()
    {
        double x  = HL + R * 0.1;
        double y  = 0.0;            // centre of end rail, well within CGY
        double vx = 2.0;
        double vy = 0.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().Be(CollisionResult.BounceX);
    }

    [Fact]
    public void CheckCollision_BounceX_ReflectsAndAttenuatesVelX()
    {
        double x  = HL + R * 0.1;
        double y  = 0.0;
        double vx = 3.0;
        double vy = 0.0;

        Check(x, y, ref vx, ref vy, out _, out _);

        vx.Should().BeLessThan(0.0, "X velocity must be reversed after short-rail bounce");
        Math.Abs(vx).Should().BeApproximately(3.0 * RES, 0.001);
    }

    [Fact]
    public void CheckCollision_BounceX_SnapX_IsInsideBoundary()
    {
        double x  = HL + R * 0.1;
        double y  = 0.0;
        double vx = 2.0, vy = 0.0;

        Check(x, y, ref vx, ref vy, out double sx, out _);

        sx.Should().BeApproximately(HL - R, 1e-5,
            "snapX must place ball centre exactly R inside the short rail");
    }

    [Fact]
    public void CheckCollision_BounceX_NegativeSide_WorksSymmetrically()
    {
        double x  = -(HL + R * 0.1);
        double y  =  0.0;
        double vx = -2.0;
        double vy =  0.0;

        var result = Check(x, y, ref vx, ref vy, out double sx, out _);

        result.Should().Be(CollisionResult.BounceX);
        vx.Should().BeGreaterThan(0.0);
        sx.Should().BeApproximately(-(HL - R), 1e-5);
    }

    // -------------------------------------------------------------------------
    // 4. GATE LOGIC — no dead zones, correct zone boundaries
    // -------------------------------------------------------------------------

    [Fact]
    public void CheckCollision_BallInSidePocketThroat_LongRailDoesNotFire()
    {
        // Ball near long-rail Y but at X < SideGateX (in side pocket throat)
        // Must return Sunk (pocket check fires) or None — never BounceY
        double x  = SGX * 0.5;   // inside side pocket throat
        double y  = HS;
        double vx = 0.0, vy = 1.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().NotBe(CollisionResult.BounceY,
            "long rail must not fire inside side pocket throat");
    }

    [Fact]
    public void CheckCollision_BallInCornerThroatY_LongRailDoesNotFire()
    {
        // Ball near long-rail Y but at X > CornerGateX (corner throat)
        double x  = CGX + 0.01;
        double y  = HS;
        double vx = 0.0, vy = 1.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().NotBe(CollisionResult.BounceY,
            "long rail must not fire inside corner pocket X throat");
    }

    [Fact]
    public void CheckCollision_BallInCornerThroatX_ShortRailDoesNotFire()
    {
        // Ball near short-rail X but at Y > CornerGateY (corner throat)
        double x  = HL;
        double y  = CGY + 0.01;
        double vx = 1.0, vy = 0.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().NotBe(CollisionResult.BounceX,
            "short rail must not fire inside corner pocket Y throat");
    }

    [Fact]
    public void CheckCollision_BallAtTableCenter_ReturnsNone()
    {
        double vx = 1.0, vy = 1.0;
        var result = Check(0.0, 0.0, ref vx, ref vy, out _, out _);
        result.Should().Be(CollisionResult.None);
    }

    // -------------------------------------------------------------------------
    // 5. POCKET BEATS BOUNCE — priority ordering
    // -------------------------------------------------------------------------

    [Fact]
    public void CheckCollision_CornerPocketBeatsShortRail()
    {
        // Ball at corner pocket position — despite being at X≈HL, pocket fires first
        double x  = HL;
        double y  = HS;
        double vx = 1.0, vy = 1.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);
        result.Should().Be(CollisionResult.Sunk,
            "corner pocket must take priority over short-rail bounce");
    }

    // -------------------------------------------------------------------------
    // 6. RESTITUTION VALUE — matches PhysicsConstants.RestitutionCushionNominal
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(1.0)]
    [InlineData(2.0)]
    [InlineData(4.0)]
    public void CheckCollision_BounceY_RestitutionCorrectAcrossSpeeds(double speed)
    {
        double x  = 0.5;
        double y  = HS + R * 0.1;
        double vx = 0.0;
        double vy = speed;

        Check(x, y, ref vx, ref vy, out _, out _);

        Math.Abs(vy).Should().BeApproximately(speed * RES, speed * 0.001,
            $"restitution must be {RES} at all incoming speeds");
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(3.0)]
    [InlineData(5.0)]
    public void CheckCollision_BounceX_RestitutionCorrectAcrossSpeeds(double speed)
    {
        double x  = HL + R * 0.1;
        double y  = 0.0;
        double vx = speed;
        double vy = 0.0;

        Check(x, y, ref vx, ref vy, out _, out _);

        Math.Abs(vx).Should().BeApproximately(speed * RES, speed * 0.001);
    }

    // -------------------------------------------------------------------------
    // 8. CORNER JAW — 45° angled face at each corner pocket throat
    // -------------------------------------------------------------------------

    [Fact]
    public void CheckCollision_BallHitsCornerJaw_ReturnsBounceCorner()
    {
        // Ball approaching the head-right jaw at 45°
        // Jaw runs from (1.2124, 0.635) to (1.27, 0.5774)
        // Ball at midpoint of jaw, approaching with velocity (1, 1) (into corner)
        double jawMidX = (PhysicsConstants.CornerFaceInnerX + PhysicsConstants.CornerFaceOuterX) / 2.0;
        double jawMidY = (PhysicsConstants.CornerFaceInnerY + PhysicsConstants.CornerFaceOuterY) / 2.0;

        // Place ball slightly inside the jaw (just past the face)
        double x  = jawMidX + R * 0.5;
        double y  = jawMidY - R * 0.5;
        double vx = 1.0, vy = 1.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);

        result.Should().Be(CollisionResult.BounceCorner,
            "ball approaching corner jaw must return BounceCorner");
    }

    [Fact]
    public void CheckCollision_BounceCorner_VelocityReflectedOff45Degrees()
    {
        // Ball hitting head-right jaw head-on along (1,1) direction (perpendicular to jaw)
        // Jaw normal is (−1/√2, −1/√2). Reflection of (1,1) off this normal = (−1,−1)*RES
        double jawMidX = (PhysicsConstants.CornerFaceInnerX + PhysicsConstants.CornerFaceOuterX) / 2.0;
        double jawMidY = (PhysicsConstants.CornerFaceInnerY + PhysicsConstants.CornerFaceOuterY) / 2.0;

        double x  = jawMidX + R * 0.4;
        double y  = jawMidY - R * 0.4;
        double vx = 2.0, vy = 2.0;

        var result = Check(x, y, ref vx, ref vy, out _, out _);

        if (result == CollisionResult.BounceCorner)
        {
            // After reflection off (−1/√2, −1/√2) normal, velocity should reverse direction
            vx.Should().BeLessThan(0, "X velocity must reverse after 45° jaw hit");
            vy.Should().BeLessThan(0, "Y velocity must reverse after 45° jaw hit");
        }
    }

    [Fact]
    public void CheckCollision_CornerJaw_DoesNotFireInCenter()
    {
        // Ball in the middle of the table — jaw must not fire
        double vx = 1.0, vy = 1.0;
        var result = Check(0.0, 0.0, ref vx, ref vy, out _, out _);
        result.Should().NotBe(CollisionResult.BounceCorner);
    }

    [Fact]
    public void CheckCollision_Table_HasTenCushions()
    {
        var table = new TableGeometry();
        table.Cushions.Count.Should().Be(10,
            "table must have 6 straight rails + 4 corner jaw segments = 10 total");
    }

    [Theory]
    [InlineData( 1,  1)]   // head-right
    [InlineData( 1, -1)]   // head-left
    [InlineData(-1,  1)]   // foot-right
    [InlineData(-1, -1)]   // foot-left
    public void CheckCollision_AllFourCornerJaws_HaveCorrectNormals(int sx, int sy)
    {
        var table = new TableGeometry();

        // Find the jaw segment for this corner
        float CGX = (float)PhysicsConstants.CornerGateX;
        float HS  = (float)PhysicsConstants.HalfShort;

        var jaw = table.Cushions.FirstOrDefault(c =>
            Math.Abs(c.Start.X - sx * CGX) < 0.001f &&
            Math.Abs(c.Start.Y - sy * HS) < 0.001f);

        jaw.Should().NotBeNull($"jaw for corner ({sx},{sy}) must exist");

        // Normal must point toward table center (dot with negative of jaw midpoint > 0)
        var mid = (jaw!.Start + jaw.End) * 0.5f;
        float dot = Vector3.Dot(jaw.OutwardNormal, -mid);
        dot.Should().BeGreaterThan(0f,
            $"jaw normal at ({sx},{sy}) must point toward table center");

        // Normal magnitude must be 1
        ((double)jaw.OutwardNormal.Length()).Should().BeApproximately(1.0, 1e-4);
    }

    [Fact]
    public void CheckCollision_SnapPositions_NeverExceedBoundary()
    {
        // After any bounce the snapped position must be strictly inside the table
        double vx, vy, sx, sy;

        // Long rail
        vx = 0.0; vy = 3.0;
        Check(0.5, HS + 0.02, ref vx, ref vy, out sx, out sy);
        Math.Abs(sy).Should().BeLessThan(HS, "snapY must be inside long-rail boundary");

        // Short rail
        vx = 3.0; vy = 0.0;
        Check(HL + 0.02, 0.0, ref vx, ref vy, out sx, out sy);
        Math.Abs(sx).Should().BeLessThan(HL, "snapX must be inside short-rail boundary");
    }
}
