using System;
using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests;

public sealed class CapsuleSlabHullStrictOverlapTests
{
    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void EdgeCrossingCoreLineRequiresStrictEndClearance(int gap, bool expected)
    {
        // Every vertex misses the disk. The edge crosses the core line
        // off its midpoint, just inside or outside the tip at Z = -3.
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        Fixed64 z = -(Fixed64)3 - Fixed64.FromRaw(gap);
        ReadOnlySpan<Vector3d> face = stackalloc Vector3d[]
        {
            new(-Fixed64.One, -Fixed64.Half, z), new(Fixed64.Two, Fixed64.Half, z), new(2, 0, -4)
        };
        Assert.Equal(expected, WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame, face,
            stackalloc int[] { 0, 1, 2 }, false, Vector3d.Zero, Fixed64.Zero,
            (Fixed64)4, Fixed64.One, Fixed64.One));
    }

    [Theory]
    [InlineData(0, 4)]
    [InlineData(1, 2)]
    public void OppositeSidesAloneDoNotProvePenetration(int y, int z)
    {
        // The edge from (-2, 0, 2) to (1, 0, 4) crosses beyond the
        // rounded tip. The second triangle lies entirely on the upper cap.
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        ReadOnlySpan<Vector3d> face = stackalloc Vector3d[] { new(-2, y, 2), new(1, y, z), new(1, y, 5) };
        Assert.False(WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame, face,
            stackalloc int[] { 0, 1, 2 }, false, Vector3d.Zero, Fixed64.Zero,
            (Fixed64)4, Fixed64.One, Fixed64.One));
    }

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void EndDiskVertexRequiresCombinedAxialAndSideDistance(int gap, bool expected)
    {
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        // Beyond the core endpoint at Z = 2, neither the side nor the tip
        // plane separates this vertex. Its offsets of 3 and 4 give radius 5.
        var vertex = new Vector3d(Fixed64.Three + Fixed64.FromRaw(gap), Fixed64.Zero, (Fixed64)6);
        ReadOnlySpan<Vector3d> face = stackalloc Vector3d[] { vertex, new(4, 1, 6), new(3, 0, 7) };
        Assert.Equal(expected, WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame, face,
            stackalloc int[] { 0, 1, 2 }, false, Vector3d.Zero, Fixed64.Zero,
            (Fixed64)4, (Fixed64)5, Fixed64.One));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void TiltedBox_OnlyStraightSpanReachesSide(long offset, bool expected)
    {
        var frame = ScaledRigidFrame3d.Rigid(
            new Vector3d(Fixed64.Two + Fixed64.FromRaw(offset), Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.Half));
        Span<Vector3d> box = stackalloc Vector3d[8];
        WideOrientedBox.GetBoxHullVertices(Vector3d.One, box);
        Assert.Equal(expected, WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame,
            box, WideOrientedBox.BoxHullTriangles, true, Vector3d.Zero, Fixed64.Zero,
            (Fixed64)6, Fixed64.One, Fixed64.One));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Enclosure_RequiresFilledVolume(bool closed)
    {
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        Span<Vector3d> box = stackalloc Vector3d[8];
        WideOrientedBox.GetBoxHullVertices(new Vector3d(4, 4, 4), box);
        Assert.Equal(closed, WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame,
            box, WideOrientedBox.BoxHullTriangles, closed, Vector3d.Zero, Fixed64.Half,
            (Fixed64)4, Fixed64.One, Fixed64.One));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void RotatedCore_UsesNativePlanarSupport(long offset, bool expected)
    {
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        Fixed64 yaw = Fixed64.FromFraction(7, 10);
        Fixed64 z = Fixed64.One + Fixed64.Two * FixedMath.Cos(yaw) + Fixed64.FromRaw(offset);
        ReadOnlySpan<Vector3d> face = stackalloc Vector3d[]
        {
            new((Fixed64)(-4), -Fixed64.One, z), new(Fixed64.Two, -Fixed64.One, z),
            new(-Fixed64.One, Fixed64.Two, z)
        };
        Assert.Equal(expected, WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame, face,
            stackalloc int[] { 0, 1, 2 }, false, Vector3d.Zero, yaw, (Fixed64)4, Fixed64.One, Fixed64.One));
    }

    [Theory]
    [InlineData(-1L, false)]
    [InlineData(0L, false)]
    [InlineData(1L, true)]
    public void TiltedTriangle_MeetsEndDiskAtVerticalRim(long extraLength, bool expected)
    {
        // y + z = 4 touches the rim at (0,1,3). An odd length moves the
        // exact endpoint by half a raw unit, deciding the strict result.
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        ReadOnlySpan<Vector3d> face = stackalloc Vector3d[] { new(-1, 0, 4), new(1, 0, 4), new(0, 2, 2) };
        Assert.Equal(expected, WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame, face,
            stackalloc int[] { 0, 1, 2 }, false, Vector3d.Zero, Fixed64.Zero,
            (Fixed64)4 + Fixed64.FromRaw(extraLength), Fixed64.One, Fixed64.One));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void AffineTriangle_PreservesHalfRawVerticalOffset(long offset, bool expected)
    {
        var frame = new ScaledRigidFrame3d(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.Zero,
            new Vector3d(Fixed64.One, Fixed64.Half, Fixed64.One), FixedQuaternion.Identity,
            Vector3d.Zero, Vector3d.One);
        Fixed64 y = Fixed64.Two + Fixed64.FromRaw(offset);
        ReadOnlySpan<Vector3d> face = stackalloc Vector3d[]
        {
            new(-Fixed64.One, y, -Fixed64.One), new(Fixed64.One, y, -Fixed64.One),
            new(Fixed64.Zero, y, Fixed64.One)
        };
        Assert.Equal(expected, WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(frame, face,
            stackalloc int[] { 0, 1, 2 }, false, Vector3d.Zero, Fixed64.Half,
            (Fixed64)4, Fixed64.One, Fixed64.One));
    }
}
