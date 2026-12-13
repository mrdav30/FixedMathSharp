using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests;

public sealed class CenteredConeTriangleStrictOverlapTests
{
    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void TriangleEdge_DistinguishesOneThirdRawSidePenetration(long rawShift, bool expected)
    {
        Fixed64 x = Fixed64.Half;
        var triangle = new FixedTriangle(new(x, Fixed64.Zero, -Fixed64.One), new(x, Fixed64.Zero, Fixed64.One),
            new(x, Fixed64.One, Fixed64.Zero));
        var origin = new Vector3d(Fixed64.Zero, Fixed64.FromRaw(rawShift), Fixed64.Zero);
        var frame = ScaledRigidFrame3d.Rigid(origin, FixedQuaternion.Identity);

        Assert.Equal(expected, Penetrates(triangle, frame, 3));
        Assert.Equal(expected, Penetrates(new FixedTriangle(triangle.B, triangle.A, triangle.C), frame, 3));

        // This affine source produces the same world triangle using twice the
        // authored X scale and half the authored X coordinate.
        Fixed64 quarter = Fixed64.FromFraction(1, 4);
        var affineTriangle = new FixedTriangle(new(quarter, Fixed64.Zero, -Fixed64.One),
            new(quarter, Fixed64.Zero, Fixed64.One), new(quarter, Fixed64.One, Fixed64.Zero));
        var affine = new ScaledRigidFrame3d(origin, FixedQuaternion.Identity, Vector3d.Zero, new Vector3d(2, 1, 1),
            FixedQuaternion.Identity, Vector3d.Zero, Vector3d.One);
        Assert.Equal(expected, Penetrates(affineTriangle, affine, 3));
    }

    [Theory]
    [InlineData(-1L, -1L, false)]
    [InlineData(-1L, 0L, false)]
    [InlineData(-1L, 1L, true)]
    [InlineData(1L, -1L, true)]
    [InlineData(1L, 0L, false)]
    [InlineData(1L, 1L, false)]
    public void HorizontalFace_ClassifiesAxialCapWithoutEdgeIntersections(long baseHeight, long shift, bool expected)
    {
        Fixed64 y = (Fixed64)baseHeight + Fixed64.FromRaw(shift);
        var triangle = new FixedTriangle(new((Fixed64)(-3), y, (Fixed64)(-3)), new((Fixed64)3, y, (Fixed64)(-3)),
            new(Fixed64.Zero, y, (Fixed64)3));
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);

        Assert.Equal(expected, Penetrates(triangle, frame, 2));
        Assert.Equal(expected, Penetrates(new FixedTriangle(triangle.B, triangle.A, triangle.C), frame, 2));
    }

    [Theory]
    [InlineData(0L, 0L, false)]
    [InlineData(-1L, 0L, true)]
    [InlineData(-1L, 10L, false)]
    public void SkewFace_ChecksFiniteInteriorForRimOnlyPlaneSection(long rawShift, long zOffset, bool expected)
    {
        // x = 1 + (y + 1)/2 is tangent at the base rim, with its axis
        // crossing beyond the base. Moving X inward by one raw unit creates
        // a narrow section wholly inside the unshifted authored triangle.
        var triangle = new FixedTriangle(new(Fixed64.Half, -Fixed64.Two, (Fixed64)(-3)),
            new(Fixed64.Half, -Fixed64.Two, (Fixed64)3), new(Fixed64.FromFraction(5, 2), Fixed64.Two, Fixed64.Zero));
        var origin = new Vector3d(Fixed64.FromRaw(rawShift), Fixed64.Zero, (Fixed64)zOffset);
        var frame = ScaledRigidFrame3d.Rigid(origin, FixedQuaternion.Identity);

        Assert.Equal(expected, Penetrates(triangle, frame, 2));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void SkewFace_ChecksBaseRimWhenTheAxisCrossingIsAboveTheApex(long rawShift, bool expected)
    {
        // x=(3-y)/4 meets the cone axis at y=3 and touches the base rim
        // at (1,-1,0). Every triangle edge stays outside the cone.
        var triangle = new FixedTriangle(new(Fixed64.FromFraction(5, 4), -Fixed64.Two, (Fixed64)(-3)),
            new(Fixed64.FromFraction(5, 4), -Fixed64.Two, (Fixed64)3),
            new(Fixed64.FromFraction(1, 4), Fixed64.Two, Fixed64.Zero));
        var frame = ScaledRigidFrame3d.Rigid(new Vector3d(Fixed64.FromRaw(rawShift), Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.Identity);

        Assert.Equal(expected, Penetrates(triangle, frame, 2));
    }

    [Fact]
    public void TriangleEdge_RejectsQuadraticMinimumBelowBase()
    {
        // The first edge's side quadratic minimizes at t=7/48. That lies
        // below the base, so the edge may only contribute on [1/2,1].
        var triangle = new FixedTriangle(new(-1, -2, 0), new(4, 0, 0), new(4, 0, 3));
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);

        Assert.False(Penetrates(triangle, frame, 2));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void CapContainedOnTriangleEdge_RequiresTrianglePointsOnConeSide(bool extendsInward)
    {
        var triangle = new FixedTriangle(new(0, -1, -2), new(0, -1, 2), new(0, extendsInward ? 2 : -2, 0));
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);

        Assert.Equal(extendsInward, Penetrates(triangle, frame, 2));
    }

    [Fact]
    public void RotatedVerticalFace_ContainsTheSectionInTheAuthoredFrame()
    {
        var triangle = new FixedTriangle(new(-3, -2, 0), new(3, -2, 0), new(0, 3, 0));
        Fixed64 component = Fixed64.FromRaw(3037000500L);
        var rotation = new FixedQuaternion(component, Fixed64.Zero, Fixed64.Zero, component);
        var center = new Vector3d(4, -5, 6);
        var frame = ScaledRigidFrame3d.Rigid(center, rotation);

        Assert.True(WideFiniteAxisIntersection.DoesCenteredFiniteConePenetrateTriangle(
            center, rotation, Fixed64.Two, Fixed64.One, triangle, frame));
    }

    [Fact]
    public void DegenerateConeOrTriangle_HasNoStrictTriangleOverlap()
    {
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        var triangle = new FixedTriangle(new(-1, 0, -1), new(1, 0, -1), new(0, 0, 1));

        Assert.False(Penetrates(triangle, frame, 0));
        Assert.False(WideFiniteAxisIntersection.DoesCenteredFiniteConePenetrateTriangle(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.Zero, triangle, frame));
        Assert.False(Penetrates(new FixedTriangle(new(-1, 0, 0), new(0, 0, 0), new(1, 0, 0)), frame, 2));
    }

    private static bool Penetrates(in FixedTriangle triangle, in ScaledRigidFrame3d frame, int height) =>
        WideFiniteAxisIntersection.DoesCenteredFiniteConePenetrateTriangle(
            Vector3d.Zero, FixedQuaternion.Identity, (Fixed64)height, Fixed64.One, triangle, frame);
}
