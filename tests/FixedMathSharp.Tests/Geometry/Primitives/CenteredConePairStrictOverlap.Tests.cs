using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests;

public sealed class CenteredConePairStrictOverlapTests
{
    private static readonly Fixed64 QuarterComponent = Fixed64.FromRaw(3_037_000_500L);
    private static readonly FixedQuaternion AlongX = new(Fixed64.Zero, Fixed64.Zero, -QuarterComponent, QuarterComponent);
    private static readonly FixedQuaternion AlongNegativeY = new(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void Cones_ClassifySkewSideBoundaryInEitherOrder(long offset, bool expected)
    {
        // By convexity and x/y exchange symmetry any overlap has a point
        // x=y=-t and z=d/2. The available squared radial Z is
        // (3/8 + 3*t/5)^2-t^2, which peaks at t=45/128 and d=15/16.
        Vector3d second = new(Fixed64.Zero, Fixed64.Zero, (Fixed64)15 / 16 + Fixed64.FromRaw(offset));
        Fixed64 height = (Fixed64)5 / 4;
        Fixed64 radius = (Fixed64)3 / 4;
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, height, radius, second, AlongX, height, radius));
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, AlongX, height, radius, Vector3d.Zero, FixedQuaternion.Identity, height, radius));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void Cones_ClassifySkewSideBoundaryWithEqualSlopesAndDifferentHeights(long offset, bool expected)
    {
        // Doubling the perpendicular cone about the shared contact point
        // (-45/128, -45/128, 15/32) preserves the exact tangent plane.
        Fixed64 lateral = (Fixed64)45 / 128;
        Vector3d second = new(lateral, lateral, (Fixed64)45 / 32 + Fixed64.FromRaw(offset));
        Fixed64 height = (Fixed64)5 / 4;
        Fixed64 radius = (Fixed64)3 / 4;
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, height, radius, second, AlongX, 2 * height, 2 * radius));
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, AlongX, 2 * height, 2 * radius, Vector3d.Zero, FixedQuaternion.Identity, height, radius));
    }

    [Theory]
    [InlineData(0L, false)]
    [InlineData(1L, true)]
    public void Cones_ClassifyApexTouchWhenEqualSlopeSeparatingNormalsDoNotExist(long offset, bool expected)
    {
        // The tilted cone's apex is its highest point and touches the upright
        // base at its center. The cone openings are too wide for the facing
        // lateral planes used by the equal-slope certificate.
        Fixed64 q = Fixed64.FromRaw(1_358_187_913L);
        FixedQuaternion rotation = new(Fixed64.Zero, Fixed64.Zero, q, 3 * q);
        Vector3d second = new((Fixed64)3 / 4, (Fixed64)(-9) / 4 + Fixed64.FromRaw(offset), Fixed64.Zero);
        Fixed64 height = (Fixed64)5 / 2;
        Fixed64 radius = (Fixed64)5 / 4;
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, height, radius, second, rotation, height, radius));
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, rotation, height, radius, Vector3d.Zero, FixedQuaternion.Identity, height, radius));
    }

    [Theory]
    [InlineData(false, -1L, true)]
    [InlineData(false, 0L, false)]
    [InlineData(false, 1L, false)]
    [InlineData(true, -1L, true)]
    [InlineData(true, 0L, false)]
    [InlineData(true, 1L, false)]
    public void Cones_ClassifyParallelRadialBoundary(bool opposite, long offset, bool expected)
    {
        // Identical same-axis cones have the largest radius sum at the base.
        // Reversing one axis instead keeps the sum constant across the interval.
        Fixed64 radialDistance = (opposite ? Fixed64.One : Fixed64.Two) + Fixed64.FromRaw(offset);
        Vector3d second = new(radialDistance, Fixed64.Zero, Fixed64.Zero);
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One, second,
            opposite ? AlongNegativeY : FixedQuaternion.Identity, Fixed64.Two, Fixed64.One));
    }

    [Fact]
    public void Cones_ClassifyOverlappingOffsetParallelAxialIntervals()
    {
        // The second cone's base is at the first cone's center, so the two
        // open axial intervals share the half above that base.
        Vector3d second = new(Fixed64.Zero, Fixed64.One, Fixed64.Zero);
        Assert.True(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One, second,
            FixedQuaternion.Identity, Fixed64.Two, Fixed64.One));
    }

    [Theory]
    [InlineData(-1L, false)]
    [InlineData(0L, false)]
    [InlineData(1L, true)]
    public void Cones_ClassifyAntiparallelCapBoundary(long offset, bool expected)
    {
        Vector3d second = new(Fixed64.Zero, -Fixed64.Two + Fixed64.FromRaw(offset), Fixed64.Zero);
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One, second,
            AlongNegativeY, Fixed64.Two, Fixed64.One));
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, AlongNegativeY, Fixed64.Two, Fixed64.One, Vector3d.Zero,
            FixedQuaternion.Identity, Fixed64.Two, Fixed64.One));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void Cones_ClassifyAntiparallelDifferentSlopesInEitherOrder(long offset, bool expected)
    {
        // The maximum radius sum of 2 occurs at opposite interval endpoints
        // depending on the chosen frame and which cone has the larger base.
        Vector3d second = new(Fixed64.Two + Fixed64.FromRaw(offset), Fixed64.Zero, Fixed64.Zero);
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One, second,
            AlongNegativeY, Fixed64.Two, Fixed64.Two));
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, AlongNegativeY, Fixed64.Two, Fixed64.Two, Vector3d.Zero,
            FixedQuaternion.Identity, Fixed64.Two, Fixed64.One));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void Cones_ClassifyPerpendicularCapRimAtApex(long offset, bool expected)
    {
        // Both supports lie in Y=1 at zero offset. The first cone's apex
        // faces the perpendicular cone's base rim at X=0, Z=0.
        Vector3d second = new(Fixed64.One, Fixed64.Two + Fixed64.FromRaw(offset), Fixed64.Zero);
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One, second,
            AlongX, Fixed64.Two, Fixed64.One));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Cones_ClassifyApexOnBaseByInwardGenerator(bool inward)
    {
        // The two exact tilted axes are (-3/5, -4/5, 0) and (-3/5, 4/5, 0).
        // The source apex lies inside the target base disk in both cases.
        // Only the first axis gives a strict interior intersection there.
        Fixed64 q = Fixed64.FromRaw(1_358_187_913L);
        FixedQuaternion rotation = new(Fixed64.Zero, Fixed64.Zero, inward ? 3 * q : q, inward ? q : 3 * q);
        Vector3d source = new((Fixed64)5 / 4, inward ? (Fixed64)1 / 2 : (Fixed64)(-3) / 2, Fixed64.Zero);
        Fixed64 sourceHeight = (Fixed64)5 / 2;
        Fixed64 sourceRadius = (Fixed64)1 / 8;
        Fixed64 targetRadius = (Fixed64)3 / 4;
        Assert.Equal(inward, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.One, targetRadius,
            source, rotation, sourceHeight, sourceRadius));
        Assert.Equal(inward, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            source, rotation, sourceHeight, sourceRadius,
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.One, targetRadius));
    }

    [Fact]
    public void Cones_ClassifySkewContainment()
    {
        Vector3d second = new((Fixed64)1 / 4, -Fixed64.One, Fixed64.Zero);
        Assert.True(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, (Fixed64)4, (Fixed64)3, second,
            AlongX, (Fixed64)1 / 4, (Fixed64)1 / 8));
        Assert.True(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, AlongX, (Fixed64)1 / 4, (Fixed64)1 / 8, Vector3d.Zero,
            FixedQuaternion.Identity, (Fixed64)4, (Fixed64)3));
    }

    [Fact]
    public void Cones_ClassifySkewBaseDiskEntryInEitherOrder()
    {
        // The perpendicular cone's center lies on the upright base disk.
        // Neither center lies strictly inside the other cone.
        Vector3d second = new(Fixed64.Zero, -Fixed64.One, Fixed64.Zero);
        Fixed64 half = (Fixed64)1 / 2;
        Assert.True(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One, second, AlongX, Fixed64.Two, half));
        Assert.True(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, AlongX, Fixed64.Two, half, Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One));
    }

    [Fact]
    public void Cones_RejectNegativeRadialGapBeyondApex()
    {
        // The source apex is on the target's axis at Y=3/4. The target ends
        // at Y=1/2 and every source generator stays above Y=3/4.
        Fixed64 q = Fixed64.FromRaw(1_358_187_913L);
        FixedQuaternion sourceRotation = new(Fixed64.Zero, Fixed64.Zero, 3 * q, q);
        Vector3d source = new((Fixed64)3 / 4, (Fixed64)7 / 4, Fixed64.Zero);
        Assert.False(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.One, (Fixed64)3 / 4,
            source, sourceRotation, (Fixed64)5 / 2, (Fixed64)1 / 8));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Cones_RejectCoincidentApexesWithDisjointSkewSides(bool unequalSlopes)
    {
        // Both cones end at (0,1,0). Their perpendicular axes and narrow
        // openings diverge into disjoint volumes from that same apex.
        Vector3d second = new(-Fixed64.One, Fixed64.One, Fixed64.Zero);
        Fixed64 radius = (Fixed64)1 / 8;
        Assert.False(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, radius, second,
            AlongX, Fixed64.Two, unequalSlopes ? 2 * radius : radius));
    }

    [Fact]
    public void Cones_ClassifySkewPenetrationWithRolledAuthoringFrame()
    {
        // Same physical geometry as the skew lateral oracle. This frame rotates
        // the source's rim chart so the penetrating generator lies at its seam.
        Fixed64 q = Fixed64.FromRaw(960_383_883L);
        FixedQuaternion rolled = new(-q, -q, -3 * q, 3 * q);
        Fixed64 height = (Fixed64)5 / 4;
        Fixed64 radius = (Fixed64)3 / 4;
        Vector3d second = new(Fixed64.Zero, Fixed64.Zero, (Fixed64)15 / 16 - Fixed64.FromRaw(1));
        Assert.True(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, height, radius, second, rolled, height, radius));
    }

    [Fact]
    public void Cones_RejectSkewConesWithOnlyTouchingProjectionIntervals()
    {
        // The radii and perpendicular axes give disjoint open Z projections.
        // Here a generator vertex coincides with its source rim at the seam.
        Vector3d second = new((Fixed64)1 / 2, Fixed64.Zero, Fixed64.Two);
        Assert.False(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One, second,
            AlongX, Fixed64.Two, Fixed64.One));
    }

    [Fact]
    public void Cones_RejectSeparatedSkewConesWithCoprimeFrameCoordinates()
    {
        // Full rational frames and an odd raw height retain all coordinate
        // residues. Each cone is inside radius 3/4 of its own center.
        Fixed64 q = Fixed64.FromRaw(1_358_187_913L);
        Fixed64 p = 3 * q + Fixed64.FromRaw(1);
        FixedQuaternion firstRotation = new(Fixed64.Zero, Fixed64.Zero, p, q);
        FixedQuaternion secondRotation = new(q, Fixed64.Zero, Fixed64.Zero, p);
        Fixed64 oddHeight = Fixed64.One + Fixed64.FromRaw(1);
        Fixed64 radius = (Fixed64)1 / 8;
        Vector3d second = new(Fixed64.Two, Fixed64.Zero, Fixed64.Zero);
        Assert.False(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, firstRotation, Fixed64.One, radius, second, secondRotation, oddHeight, radius));
    }

    [Fact]
    public void Cones_RejectAnExtendedGeneratorTangencyOutsideFiniteCaps()
    {
        // The perpendicular cone reaches the target's base plane only at a
        // rim point beyond the disk. Its extended generator chart has a
        // double vertex-gap root between negative, unattainable candidates.
        Vector3d second = new((Fixed64)17 / 8, (Fixed64)(-5) / 4, Fixed64.Zero);
        Fixed64 quarter = (Fixed64)1 / 4;
        Assert.False(WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, (Fixed64)3 / 2,
            second, AlongX, quarter, quarter));
    }

    [Theory]
    [InlineData(-1L, false)]
    [InlineData(0L, false)]
    [InlineData(1L, true)]
    public void Cones_KeepConstantBernsteinSignsInsideTheGeneratorChart(long offset, bool expected)
    {
        // The tilted cone's highest point is its base rim at Y=-110, inside
        // the upright base disk. A root at the chart endpoint used to read
        // signs outside the chart and falsely accept an extended generator.
        Fixed64 q = Fixed64.FromRaw(960_383_883L);
        FixedQuaternion rotation = new(-q, -3 * q, -q, 3 * q);
        Vector3d second = new((Fixed64)219, (Fixed64)(-198) + Fixed64.FromRaw(offset), (Fixed64)55);
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            Vector3d.Zero, FixedQuaternion.Identity, (Fixed64)220, (Fixed64)110,
            second, rotation, (Fixed64)110, (Fixed64)220));
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            second, rotation, (Fixed64)110, (Fixed64)220,
            Vector3d.Zero, FixedQuaternion.Identity, (Fixed64)220, (Fixed64)110));
    }
}
