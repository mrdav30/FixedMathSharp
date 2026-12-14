using System.Numerics;
using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Geometry;

public sealed class SpherePrismStrictOverlapTests
{
    private static readonly Vector2d[] Rectangle = { new(-2, -1), new(2, -1), new(2, 1), new(-2, 1) };

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void SideAndCapsRequirePositivePenetration(int rawOffset, bool expected)
    {
        Fixed64 units = Fixed64.Two + Fixed64.Half + Fixed64.FromRaw(rawOffset);
        foreach (Vector3d center in new[] { Vector3d.Right * units, Vector3d.Up * units, Vector3d.Down * units })
        {
            Assert.Equal(expected, WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
                center, Fixed64.Half, Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
        }
    }

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void RimUsesCombinedPlanarAndVerticalDistance(int rawOffset, bool expected)
    {
        // A 5/12/13 right triangle touches the rim exactly. Moving the
        // five-unit leg in by one raw unit penetrates by less than half a raw unit.
        Vector3d center = new((Fixed64)7 + Fixed64.FromRaw(rawOffset), (Fixed64)14, Fixed64.Zero);
        Assert.Equal(expected, WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
            center, (Fixed64)13, Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
    }

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void OutsideCornerUsesTheNearestFootprintVertex(int rawOffset, bool expected)
    {
        // The closest point lies beyond the finite spans of both incident edges.
        // Its coordinate separations of 3 and 4 give an exact distance of 5.
        Fixed64 x = (Fixed64)5 + Fixed64.FromRaw(rawOffset);
        foreach (Fixed64 z in new[] { (Fixed64)5, (Fixed64)(-5) })
        {
            Assert.Equal(expected, WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
                new Vector3d(x, Fixed64.Zero, z), (Fixed64)5, Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
        }
    }

    [Fact]
    public void RotatedFaceRetainsItsExactDistanceAtALargeTranslation()
    {
        Fixed64 yaw = (Fixed64)31 * Fixed64.Deg2Rad;
        Vector3d origin = new(1_900_000_000, 3, -1_900_000_000);
        Fixed64 distance = Fixed64.Two + Fixed64.Half;
        Fixed64 cosine = FixedMath.Cos(yaw);
        Fixed64 sine = FixedMath.Sin(yaw);
        BigInteger c = cosine.m_rawValue;
        BigInteger s = sine.m_rawValue;
        BigInteger scale = Fixed64.One.m_rawValue;
        BigInteger squaredNormal = c * c + s * s;
        BigInteger radius = Fixed64.Half.m_rawValue;

        bool sawGap = false;
        bool sawPenetration = false;
        for (int i = -16; i <= 16; i++)
        {
            Vector3d center = origin + new Vector3d(distance * cosine + Fixed64.FromRaw(i), Fixed64.Zero, distance * sine);
            // In the +X face's orthogonal projection domain, the exact
            // normal is proportional to (c,s) with its actual nonunit length.
            BigInteger dx = center.X.m_rawValue - origin.X.m_rawValue;
            BigInteger dz = center.Z.m_rawValue - origin.Z.m_rawValue;
            BigInteger gap = (c * dx + s * dz) * scale - Fixed64.Two.m_rawValue * squaredNormal;
            bool expected = gap * gap < radius * radius * squaredNormal * scale * scale;
            Assert.Equal(expected, WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
                center, Fixed64.Half, origin, yaw, Rectangle, Fixed64.Two));
            sawGap |= !expected;
            sawPenetration |= expected;
        }
        Assert.True(sawGap);
        Assert.True(sawPenetration);
    }

    [Fact]
    public void OppositeScalarLimitsStaySeparated()
    {
        Vector3d origin = new(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero);
        Assert.False(WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
            new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero), Fixed64.MaxValue, origin,
            Fixed64.Zero, Rectangle, Fixed64.Two));
        Assert.False(WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
            new Vector3d(Fixed64.MaxValue, Fixed64.MinValue, Fixed64.Zero), Fixed64.MaxValue,
            new Vector3d(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero), Fixed64.Zero, Rectangle, Fixed64.Two));
    }
}
