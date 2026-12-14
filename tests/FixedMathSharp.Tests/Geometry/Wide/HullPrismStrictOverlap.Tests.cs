using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Geometry;

public sealed class HullPrismStrictOverlapTests
{
    private static readonly Vector2d[] Square = { new(-1, -1), new(1, -1), new(1, 1), new(-1, 1) };

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void ObliquePrismWallDistinguishesFiveThirteenthsOfARawUnit(int rawOffset, bool expected)
    {
        // The box corner is at x = rawOffset, z = 0. The prism ends
        // at 5x + 12z = 0. A one-raw x change rounds to zero depth.
        Vector2d[] offsets = { new(-12, 5), new(-12, -5), new(12, -5) };
        Vector3d origin = new(1_900_000_000, 5, -1_900_000_000);
        Vector3d center = origin + new Vector3d(Fixed64.One + Fixed64.FromRaw(rawOffset), Fixed64.Zero, Fixed64.One);
        bool touches = WideOrientedBox.TryGetConvexPrismPenetration(center,
            new WideRationalBasis3d(FixedQuaternion.Identity), Vector3d.One, origin, Fixed64.Zero,
            offsets, Fixed64.One, out WidePointSpanPenetration result);
        Assert.Equal(rawOffset <= 0, touches);
        Assert.Equal(touches, result.HasValue);
        if (touches)
        {
            Assert.Equal(expected, result.ExactOverlap.Sign > 0);
            Assert.Equal(Fixed64.Zero, result.GetRoundedDepth(out _));
        }
        var vertices = new Vector3d[8];
        WideOrientedBox.GetBoxHullVertices(Vector3d.One, vertices);
        Assert.Equal(expected, WideOrientedBox.DoesConvexHullPenetratePrism(
            ScaledRigidFrame3d.Rigid(center, FixedQuaternion.Identity), vertices,
            WideOrientedBox.BoxHullTriangles, WideOrientedBox.BoxHullEdges,
            new NativePrismYawFrame3d(origin, Fixed64.Zero), offsets, Fixed64.One));
    }

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void YawedPrismCapRetainsHalfRawTrianglePlacement(int rawOffset, bool expected)
    {
        Vector3d origin = new(-2_000_000_000, 1_900_000_000, 10);
        var frame = new ScaledRigidFrame3d(origin, FixedQuaternion.Identity, Vector3d.Zero,
            new Vector3d(Fixed64.One, Fixed64.Half, Fixed64.One), FixedQuaternion.Identity, Vector3d.Zero, Vector3d.One);
        var prism = new NativePrismYawFrame3d(origin, (Fixed64)31 * Fixed64.Deg2Rad);
        Fixed64 y = Fixed64.Two + Fixed64.FromRaw(rawOffset);
        Assert.Equal(expected, TrianglePenetrates(frame, prism,
            new(-Fixed64.One, y, -Fixed64.One), new(Fixed64.One, y, -Fixed64.One), new(Fixed64.Zero, y, Fixed64.One)));
    }

    [Fact]
    public void NativeYawKeepsTheExactWallAtItsScalarSinCosOffset()
    {
        Fixed64 yaw = (Fixed64)31 * Fixed64.Deg2Rad;
        Fixed64 x = FixedMath.Cos(yaw), z = FixedMath.Sin(yaw);
        var prism = new NativePrismYawFrame3d(Vector3d.Zero, yaw);
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        Vector3d mid = new(x, Fixed64.Zero, z);
        Assert.False(TrianglePenetrates(frame, prism, mid + Vector3d.Up, mid - Vector3d.Up, mid + Vector3d.Right));
        Assert.True(TrianglePenetrates(frame, prism, mid + Vector3d.Up, mid - Vector3d.Up,
            mid - Vector3d.Right * Fixed64.FromRaw(1)));
    }

    [Fact]
    public void FiniteTriangleRequiresFaceAndEdgeCrossAxes()
    {
        var frame = ScaledRigidFrame3d.Rigid(Vector3d.Zero, FixedQuaternion.Identity);
        var prism = new NativePrismYawFrame3d(Vector3d.Zero, Fixed64.Zero);
        // The triangle plane x + y + z = 3 only touches the top corner.
        Assert.False(TrianglePenetrates(frame, prism, new(3, 0, 0), new(0, 3, 0), new(0, 0, 3)));
        // The horizontal plane cuts the prism but the edge x + z = 2
        // only touches its vertical edge. Moving the edge inward admits it.
        Assert.False(TrianglePenetrates(frame, prism, new(-1, 0, 3), new(3, 0, -1), new(3, 0, 3)));
        Assert.True(TrianglePenetrates(frame, prism, new(-1, 0, 2), new(2, 0, -1), new(3, 0, 3)));
        // The same diagonal in XY touches a horizontal rim.
        Assert.False(TrianglePenetrates(frame, prism, new(-1, 3, 0), new(3, -1, 0), new(3, 3, 0)));
        Assert.True(TrianglePenetrates(frame, prism, new(-1, 2, 0), new(2, -1, 0), new(3, 3, 0)));
        // Here only the x wall separates. All other face projections overlap.
        Assert.False(TrianglePenetrates(frame, prism, new(2, -1, 0), new(3, 1, 0), new(2, 1, 0)));
    }

    private static bool TrianglePenetrates(in ScaledRigidFrame3d frame, in NativePrismYawFrame3d prism,
        Vector3d a, Vector3d b, Vector3d c) =>
        WideOrientedBox.DoesConvexHullPenetratePrism(frame, new[] { a, b, c }, new[] { 0, 1, 2 },
            new[] { 0, 1, 1, 2, 2, 0 }, prism, Square, Fixed64.One);
}
