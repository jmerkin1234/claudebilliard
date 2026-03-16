
namespace BilliardsPhysics.Tests;

/// <summary>
/// Sanity checks that all constants are within physically meaningful ranges.
/// These are not "correct value" tests — they guard against accidental edits
/// (e.g. forgetting to convert inches to meters).
/// </summary>
public sealed class PhysicsConstantsTests
{
    [Fact]
    public void BallRadius_IsInMeters_WPASpec()
    {
        // WPA spec: 2.25 in = 0.028575 m exactly
        PhysicsConstants.BallRadius.Should().BeApproximately(0.028575, 1e-6);
    }

    [Fact]
    public void BallMass_IsInKilograms_WPASpec()
    {
        // WPA spec: 5.5 oz = 0.15592 kg
        PhysicsConstants.BallMass.Should().BeApproximately(0.15592, 1e-4);
    }

    [Fact]
    public void BallInertia_MatchesSolidSpherFormula()
    {
        double expected = (2.0 / 5.0) * PhysicsConstants.BallMass
                          * PhysicsConstants.BallRadius * PhysicsConstants.BallRadius;
        PhysicsConstants.BallInertia.Should().BeApproximately(expected, 1e-10);
    }

    [Fact]
    public void TableDimensions_AreInMeters_WPASpec()
    {
        // 9-ft table: 50 × 100 inches
        PhysicsConstants.HalfLong.Should().BeApproximately(1.27, 1e-3);
        PhysicsConstants.HalfShort.Should().BeApproximately(0.635, 1e-3);
    }

    [Fact]
    public void FixedTimeStep_Is600Hz()
    {
        PhysicsConstants.FixedTimeStep.Should().BeApproximately(1.0 / 600.0, 1e-10);
    }

    [Fact]
    public void FrictionCoefficients_AreInPhysicalRange()
    {
        PhysicsConstants.MuSlide.Should().BeInRange(0.10, 0.40);
        PhysicsConstants.MuRoll.Should().BeInRange(0.001, 0.05);
        PhysicsConstants.MuBallBall.Should().BeInRange(0.01, 0.20);
        PhysicsConstants.MuCushion.Should().BeInRange(0.01, 0.30);
    }

    [Fact]
    public void Restitution_BallBall_IsInPhysicalRange()
    {
        PhysicsConstants.RestitutionBallBall.Should().BeInRange(0.80, 0.99);
    }

    [Fact]
    public void CushionHeightThresholds_AreOrderedCorrectly()
    {
        PhysicsConstants.CushionHeightLow.Should().BeLessThan(PhysicsConstants.CushionHeightNominal);
        PhysicsConstants.CushionHeightNominal.Should().BeLessThan(PhysicsConstants.CushionHeightHigh);
    }
}
