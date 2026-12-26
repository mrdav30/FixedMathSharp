using System;
using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Bounds;

public sealed class FixedSegmentRoundedBoxTests
{
    [Fact]
    public void RoundedBox_FaceEntry_ReturnsPhysicalDistance()
    {
        var query = new FixedSegment(
            new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero),
            Vector3d.Zero);
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.Half,
            Fixed64.Two,
            out Fixed64 distance);

        Assert.True(hit);
        Assert.Equal(Fixed64.One, distance);
    }

    [Theory]
    [InlineData(1, 0)]
    [InlineData(3, 2)]
    [InlineData(5, 2)]
    public void RoundedBox_ObliqueFaceEntry_RoundsHalfOfAuthoredLengthToEven(long length, long expected)
    {
        // The center crosses both transverse spans while it closes the axial gap.
        var query = new FixedSegment(
            new Vector3d(Fixed64.Zero, -Fixed64.Half, Fixed64.Zero),
            new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.One));
        var box = FixedBoundBox.FromMinMax(Vector3d.Zero, Vector3d.One);

        Assert.True(query.TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Quarter, Fixed64.FromRaw(length), out Fixed64 distance));
        Assert.Equal(Fixed64.FromRaw(expected), distance);
    }

    [Fact]
    public void RoundedBox_FaceEntry_UsesFullUnsignedTravelAndGap()
    {
        var first = new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.MaxValue);
        var last = new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.MinValue);
        var query = new FixedSegment(first, last);
        var box = FixedBoundBox.FromMinMax(last, last);

        // Removing one raw unit from 2^64 - 1 reduces the distance by less than half a unit.
        Assert.True(query.TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.FromRaw(1), Fixed64.MaxValue, out Fixed64 distance));
        Assert.Equal(Fixed64.MaxValue, distance);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RoundedBox_FaceContact_IncludesBoundaryButRejectsOneRawBeyondEdge(bool upper)
    {
        var box = FixedBoundBox.FromMinMax(Vector3d.Zero, Vector3d.One);
        var start = new Vector3d(Fixed64.Half, Fixed64.Half, -Fixed64.One);
        var end = new Vector3d(upper ? Fixed64.One : Fixed64.Zero, Fixed64.Zero, -Fixed64.Half);
        Assert.True(new FixedSegment(start, end).TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Half, Fixed64.One, out Fixed64 distance));
        Assert.Equal(Fixed64.One, distance);

        end.X += Fixed64.FromRaw(upper ? 1 : -1);
        Assert.False(new FixedSegment(start, end).TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Half, Fixed64.One, out distance));
        Assert.Equal(Fixed64.Zero, distance);
    }

    [Fact]
    public void RoundedBox_OutwardTravel_RequiresInitialContact()
    {
        var box = FixedBoundBox.FromMinMax(Vector3d.Zero, Vector3d.One);
        var end = new Vector3d(Fixed64.Two, Fixed64.Half, Fixed64.Half);
        var start = new Vector3d(Fixed64.One + Fixed64.Half, Fixed64.Half, Fixed64.Half);
        Assert.True(new FixedSegment(start, end).TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Half, Fixed64.One, out Fixed64 distance));
        Assert.Equal(Fixed64.Zero, distance);

        start.X += Fixed64.FromRaw(1);
        Assert.False(new FixedSegment(start, end).TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Half, Fixed64.One, out distance));
        Assert.Equal(Fixed64.Zero, distance);
    }

    [Fact]
    public void RoundedBox_DiagonalEdgeSeparation_RejectsSharpExpansionHit()
    {
        var query = new FixedSegment(
            new Vector3d((Fixed64)2, Fixed64.FromFraction(9, 10), Fixed64.Zero),
            new Vector3d(Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10), Fixed64.Zero));
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);
        Vector3d.TryGetDistance(query.Start, query.End, out Fixed64 totalDistance);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.Half,
            totalDistance,
            out Fixed64 distance);

        Assert.False(hit);
        Assert.Equal(Fixed64.Zero, distance);
    }

    [Fact]
    public void RoundedBox_EdgeTangentAtEndpoint_ReturnsTotalDistance()
    {
        var query = new FixedSegment(
            new Vector3d((Fixed64)2, Fixed64.One, Fixed64.Zero),
            new Vector3d(Fixed64.FromFraction(7, 8), Fixed64.One, Fixed64.Zero));
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);
        Vector3d.TryGetDistance(query.Start, query.End, out Fixed64 totalDistance);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.FromFraction(5, 8),
            totalDistance,
            out Fixed64 distance);

        Assert.True(hit);
        Assert.Equal(totalDistance, distance);
    }

    [Fact]
    public void RoundedBox_CornerTangentAtEndpoint_ReturnsTotalDistance()
    {
        var query = new FixedSegment(
            new Vector3d((Fixed64)2, Fixed64.FromFraction(7, 8), Fixed64.One),
            new Vector3d(Fixed64.Half, Fixed64.FromFraction(7, 8), Fixed64.One));
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.FromFraction(5, 8),
            Fixed64.FromFraction(3, 2),
            out Fixed64 distance);

        Assert.True(hit);
        Assert.Equal(Fixed64.FromFraction(3, 2), distance);
    }

    [Fact]
    public void RoundedBox_StartWithinRoundedEdge_ReturnsZero()
    {
        var query = new FixedSegment(
            new Vector3d(Fixed64.FromFraction(4, 5), Fixed64.FromFraction(4, 5), Fixed64.Zero),
            new Vector3d((Fixed64)2, (Fixed64)2, Fixed64.Zero));
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.Half,
            Fixed64.One,
            out Fixed64 distance);

        Assert.True(hit);
        Assert.Equal(Fixed64.Zero, distance);
    }

    [Fact]
    public void RoundedBox_PointOutsideDilation_ReturnsFalse()
    {
        var query = new FixedSegment(Vector3d.One, Vector3d.One);
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.Half,
            Fixed64.Zero,
            out Fixed64 distance);

        Assert.False(hit);
        Assert.Equal(Fixed64.Zero, distance);
    }

    [Fact]
    public void RoundedBox_StartOnFaceMovingOutward_DoesNotRetainFaceState()
    {
        var query = new FixedSegment(
            new Vector3d(Fixed64.Half, (Fixed64)2, Fixed64.Zero),
            new Vector3d(Fixed64.One, Fixed64.One, Fixed64.Zero));
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.Half,
            Fixed64.One,
            out Fixed64 distance);

        Assert.False(hit);
        Assert.Equal(Fixed64.Zero, distance);
    }

    [Theory]
    [InlineData(0, -1, 1, 0)]
    [InlineData(1, 2, 0, 1)]
    public void RoundedBox_LeavingOneBoundaryWhileEnteringAnother_MissesRoundedEdge(
        int startX, int endX, int startZ, int endZ)
    {
        // Z stays inside. The nearest center is half a unit outside both X
        // and Y at the midpoint, beyond the half-unit spherical expansion.
        var query = new FixedSegment(new Vector3d(startX, 2, startZ), new Vector3d(endX, 1, endZ));
        var box = FixedBoundBox.FromMinMax(Vector3d.Zero, Vector3d.One);

        Assert.False(query.TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Half, Fixed64.One, out Fixed64 distance));
        Assert.Equal(Fixed64.Zero, distance);
    }

    [Fact]
    public void RoundedBox_AfterCrossingFaceCore_ReturnsLaterTangent()
    {
        var query = new FixedSegment(
            new Vector3d((Fixed64)2, (Fixed64)2, Fixed64.Zero),
            new Vector3d(Fixed64.Zero, Fixed64.FromFraction(3, 4), Fixed64.Zero));
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.FromFraction(1, 4),
            Fixed64.One,
            out Fixed64 distance);

        Assert.True(hit);
        Assert.Equal(Fixed64.One, distance);
    }

    [Fact]
    public void RoundedBox_InterleavedAxisBreakpoints_ReturnsEarliestFeatureInterval()
    {
        var query = new FixedSegment(
            new Vector3d(Fixed64.FromFraction(3, 2), Fixed64.One, Fixed64.Zero),
            new Vector3d(-Fixed64.Half, -Fixed64.One, Fixed64.Zero));
        FixedBoundBox box = FixedBoundBox.FromCenterAndSize(Vector3d.Zero, Vector3d.One);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.Zero,
            Fixed64.One,
            out Fixed64 distance);

        Assert.True(hit);
        Assert.Equal(Fixed64.Half, distance);
    }

    [Fact]
    public void RoundedBox_FullDomainChord_PreservesFirstDistance()
    {
        var query = new FixedSegment(
            new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero),
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero));
        FixedBoundBox box = FixedBoundBox.FromMinMax(Vector3d.Zero, Vector3d.Zero);

        bool hit = query.TryGetSweptSphereBoxIntersectionDistance(
            box,
            Fixed64.One,
            Fixed64.One,
            out Fixed64 distance);

        Assert.True(hit);
        Assert.Equal(Fixed64.FromRaw(Fixed64.Half.m_rawValue - 1L), distance);
    }

    [Fact]
    public void RoundedBox_InvalidArguments_Throw()
    {
        var query = new FixedSegment(Vector3d.Zero, Vector3d.One);
        FixedBoundBox box = FixedBoundBox.FromMinMax(Vector3d.Zero, Vector3d.One);

        Assert.Throws<ArgumentOutOfRangeException>(() => query.TryGetSweptSphereBoxIntersectionDistance(
            box, -Fixed64.One, Fixed64.One, out _));
        Assert.Throws<ArgumentOutOfRangeException>(() => query.TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Zero, -Fixed64.One, out _));
        Assert.Throws<ArgumentException>(() => query.TryGetSweptSphereBoxIntersectionDistance(
            box, Fixed64.Zero, Fixed64.Zero, out _));
    }
}
