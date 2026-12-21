using System.Numerics;
using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Geometry;

public sealed class CircularPrismStrictOverlapTests
{
    private static readonly Vector2d[] Rectangle = { new(-2, -1), new(2, -1), new(2, 1), new(-2, 1) };

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void TiltedBaseRimRetainsHalfRawHeight(int rawOffset, bool expected)
    {
        // Up maps to (24,7,0)/25, and Left to (-7,24,0)/25. At height
        // 50 the leftmost point of the base is (2,0,0) on the right wall.
        // Adding one raw unit of height moves that point in by 12/25 raw.
        const long fifth = (1L << 32) / 5;
        var rotation = new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, Fixed64.FromRaw(-3 * fifth),
            Fixed64.FromRaw(4 * fifth));
        Assert.True(rotation.IsNormalized());
        foreach (bool cone in new[] { false, true })
            Assert.Equal(expected, WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
                new Vector3d(33, -17, 0), rotation, (Fixed64)50 + Fixed64.FromRaw(rawOffset), (Fixed64)25,
                cone, Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void CornerAtBaseOfSlabUsesTheFiniteSection(int rawOffset, bool expected)
    {
        // The closest wall corner is 3/4/5 away. At the prism bottom the
        // cone is only half its base radius, and higher slices are smaller.
        foreach (bool cone in new[] { false, true })
            Assert.Equal(expected, WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
                new Vector3d(5, -2, 5), FixedQuaternion.Identity, (Fixed64)6,
                (Fixed64)(cone ? 10 : 5) + Fixed64.FromRaw(rawOffset), cone, Vector3d.Zero,
                Fixed64.Zero, Rectangle, Fixed64.Two));
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void CapInteriorAndApexRetainOddHeight(int rawOffset, bool expected)
    {
        Vector2d[] polygon = { new(-2, -1), new(0, -1), new(2, -1), new(2, 1), new(-2, 1) };
        foreach (bool cone in new[] { false, true })
            foreach (int y in new[] { -3, 3 })
                Assert.Equal(expected, WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
                    new Vector3d(1, y, 0), FixedQuaternion.Identity, Fixed64.Two + Fixed64.FromRaw(rawOffset),
                    Fixed64.Quarter, cone, Vector3d.Zero, Fixed64.Zero, polygon, Fixed64.Two));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void NativeYawRetainsScalarMetricAtLargeTranslation(bool cone)
    {
        Vector2d[] clockwise = { Rectangle[0], Rectangle[3], Rectangle[2], Rectangle[1] };
        var origin = new Vector3d(2_000_000_000, 0, -2_000_000_000);
        Fixed64 yaw = (Fixed64)31 * Fixed64.Deg2Rad;
        Fixed64 x = FixedMath.Cos(yaw), z = FixedMath.Sin(yaw);
        Vector3d center = origin + new Vector3d(x, Fixed64.Zero, z) * (Fixed64)3;
        // The distance to the midpoint of the yawed right wall is exactly
        // sqrt(cos²+sin²) in the scalar yaw chart, not necessarily one.
        BigInteger square = BigInteger.Pow(x.m_rawValue, 2) + BigInteger.Pow(z.m_rawValue, 2);
        Assert.NotEqual(BigInteger.Pow(Fixed64.One.m_rawValue, 2), square);
        foreach (var footprint in new[] { Rectangle, clockwise })
            foreach (int offset in new[] { -1, 0, 1 })
            {
                Fixed64 radius = Fixed64.One + Fixed64.FromRaw(offset);
                Assert.Equal(square < BigInteger.Pow(radius.m_rawValue, 2),
                    WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
                        center, FixedQuaternion.Identity, Fixed64.Two, radius, cone,
                        origin, yaw, footprint, Fixed64.Two));
            }
    }

    [Fact]
    public void TiltedDiskSupportStraddlesYawedWallAtAdjacentRawRadii()
    {
        // The positive-X wall has normal n = (cos,0,sin). The nearest
        // base center is 384 units left and 112 below the solid center.
        // Its projection gap is 608*n² - 384*cos. The support of the
        // tilted base disk on n is R*sqrt(49*cos² + 625*sin²)/25.
        Vector2d[] polygon = { new(-32, -1024), new(32, -1024), new(32, 1024), new(-32, 1024) };
        Fixed64 yaw = (Fixed64)31 * Fixed64.Deg2Rad;
        Fixed64 x = FixedMath.Cos(yaw), z = FixedMath.Sin(yaw);
        BigInteger xx = BigInteger.Pow(x.m_rawValue, 2), zz = BigInteger.Pow(z.m_rawValue, 2);
        BigInteger gap = 608 * (xx + zz) - (BigInteger)384 * x.m_rawValue * Fixed64.One.m_rawValue;
        BigInteger threshold = 625 * gap * gap / (49 * xx + 625 * zz);
        long clear = 0, blocked = ((Fixed64)768).m_rawValue;
        while (blocked - clear > 1)
        {
            long mid = (clear + blocked) / 2;
            if ((BigInteger)mid * mid > threshold) blocked = mid;
            else clear = mid;
        }

        const long fifth = (1L << 32) / 5;
        var rotation = new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, Fixed64.FromRaw(-3 * fifth),
            Fixed64.FromRaw(4 * fifth));
        Vector3d center = new Vector3d(x, Fixed64.Zero, z) * (Fixed64)640;
        foreach (bool cone in new[] { false, true })
            foreach (long raw in new[] { clear, blocked })
                Assert.Equal(raw == blocked, WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
                    center, rotation, (Fixed64)800, Fixed64.FromRaw(raw), cone,
                    Vector3d.Zero, yaw, polygon, (Fixed64)1024));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContainmentIncludesBothDirectionsAndCentersOnBoundary(bool cone)
    {
        foreach (Vector3d center in new[] { Vector3d.Zero, new Vector3d(2, 2, 1) })
            Assert.True(WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
                center, FixedQuaternion.Identity, Fixed64.Half, Fixed64.Quarter, cone,
                Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));

        Assert.True(WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
            new Vector3d(3, 0, 0), FixedQuaternion.Identity, (Fixed64)16, (Fixed64)16, cone,
            Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
    }
}
