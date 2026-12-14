using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Geometry;

public sealed class CapsulePrismStrictOverlapTests
{
    private static readonly Vector2d[] Rectangle = { new(-2, -1), new(2, -1), new(2, 1), new(-2, 1) };

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void TiltedOddCorePreservesSubRawRimPenetration(int rawLengthOffset, bool expected)
    {
        // The exact quaternion ratio 3:4 rotates Up to (24/25, 7/25, 0).
        // At length 50 the nearer endpoint is (7, 14, 0). Its distance
        // to the rim at (2, 2, 0) is exactly 13 by the 5/12/13 triangle.
        const long fifth = (1L << 32) / 5;
        Fixed64 threeFifths = Fixed64.FromRaw(3 * fifth), fourFifths = Fixed64.FromRaw(4 * fifth);
        var cases = new[]
        {
            (new Vector3d(31, 21, 0),
                new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, -threeFifths, fourFifths)),
            (new Vector3d(0, 21, 30),
                new FixedQuaternion(threeFifths, Fixed64.Zero, Fixed64.Zero, fourFifths)),
        };
        foreach (var (center, rotation) in cases)
        {
            Assert.True(rotation.IsNormalized());
            Assert.Equal(expected, WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
                center, rotation, Vector3d.Up, (Fixed64)50 + Fixed64.FromRaw(rawLengthOffset),
                (Fixed64)13, Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
        }
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void UprightOddCorePreservesTheHalfRawEndpoint(int rawLengthOffset, bool expected)
    {
        FixedQuaternion rotation = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.Half);
        Fixed64 length = Fixed64.Two + Fixed64.FromRaw(rawLengthOffset);
        // The rim has horizontal gap 5 and vertical gap 12 at length 2.
        // Include a cap-interior case where the planar gap vanishes.
        foreach (var center in new[] { new Vector3d(7, 15, 0), new Vector3d(0, 16, 0) })
        {
            Assert.Equal(expected, WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
                center, rotation, Vector3d.Up, length, (Fixed64)13, Vector3d.Zero,
                Fixed64.Zero, Rectangle, Fixed64.Two));
        }
    }

    [Theory]
    [InlineData(0, true)]
    [InlineData(1, false)]
    [InlineData(2, false)]
    public void ExteriorCoreEndpointsCanCrossThePrism(int rawHeightOffset, bool expected)
    {
        // Equal quaternion components rotate Up exactly onto +X. The core
        // goes from x = -3 to x = 9, with its center and endpoints outside.
        Fixed64 diagonal = FixedMath.Sqrt(Fixed64.Half);
        var rotation = new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, -diagonal, diagonal);
        var center = new Vector3d((Fixed64)3, Fixed64.Two + Fixed64.FromRaw(rawHeightOffset), Fixed64.Zero);
        Assert.Equal(expected, WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            center, rotation, Vector3d.Up, (Fixed64)12, Fixed64.FromRaw(1),
            Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
    }

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void CollinearCapFanRetainsAFiniteFaceAtNonzeroYaw(int rawOffset, bool expected)
    {
        Vector2d[] footprint = { new(-2, -1), new(0, -1), new(2, -1), new(2, 1), new(-2, 1) };
        Fixed64 yaw = (Fixed64)31 * Fixed64.Deg2Rad;
        Vector3d origin = new(1_900_000_000, 3, -1_900_000_000);
        // The first fan triangle is degenerate. The short horizontal core
        // remains above the footprint center, inside a finite cap.
        Vector3d center = origin + Vector3d.Up * (Fixed64.Two + Fixed64.Half + Fixed64.FromRaw(rawOffset));
        Assert.Equal(expected, WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            center, FixedQuaternion.Identity, Vector3d.Right, Fixed64.One, Fixed64.Half,
            origin, yaw, footprint, Fixed64.Two));
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(1)]
    public void HorizontalCorePenetratesEitherHalfOfAWall(int height)
    {
        // On x = 2 these two short cores lie entirely on opposite sides
        // of the wall's diagonal. The cap and adjacent wall gaps exceed the radius.
        Vector3d center = new(Fixed64.Two + Fixed64.One / 8, (Fixed64)height, Fixed64.Zero);
        Assert.True(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            center, FixedQuaternion.Identity, Vector3d.Forward, Fixed64.Quarter, Fixed64.Quarter,
            Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
    }

    [Fact]
    public void YawedWallVisibilityPreservesBothWindingOrders()
    {
        Vector2d[] clockwise = { Rectangle[0], Rectangle[3], Rectangle[2], Rectangle[1] };
        Fixed64 yaw = (Fixed64)31 * Fixed64.Deg2Rad;
        Vector3d wallDirection = new(FixedMath.Cos(yaw), Fixed64.Zero, FixedMath.Sin(yaw));
        foreach (var footprint in new[] { Rectangle, clockwise })
        {
            Assert.True(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
                wallDirection * (Fixed64.Two + Fixed64.One / 8), FixedQuaternion.Identity, Vector3d.Forward,
                Fixed64.Quarter, Fixed64.Quarter, Vector3d.Zero, yaw, footprint, Fixed64.Two));
            Assert.False(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
                wallDirection * (Fixed64.Two + Fixed64.Half), FixedQuaternion.Identity, Vector3d.Forward,
                Fixed64.Quarter, Fixed64.Quarter, Vector3d.Zero, yaw, footprint, Fixed64.Two));
        }
    }

    [Fact]
    public void HorizontalCorePenetratesTheBottomCap()
    {
        Assert.True(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            Vector3d.Down * (Fixed64.Two + Fixed64.Quarter), FixedQuaternion.Identity, Vector3d.Right,
            Fixed64.One, Fixed64.Half, Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
    }

    [Fact]
    public void ContainedCoreAndZeroLengthUseTheStrictSolidContract()
    {
        Assert.True(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            Vector3d.Zero, FixedQuaternion.Identity, Vector3d.Up, Fixed64.One, Fixed64.FromRaw(1),
            Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
        Assert.True(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            Vector3d.Zero, FixedQuaternion.Identity, Vector3d.Right, Fixed64.One, Fixed64.FromRaw(1),
            Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
        Assert.False(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            Vector3d.Zero, FixedQuaternion.Identity, Vector3d.Up, Fixed64.One, Fixed64.Zero,
            Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
        Assert.True(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            Vector3d.Right * Fixed64.Two, FixedQuaternion.Identity, Vector3d.Up, Fixed64.Zero, Fixed64.Half,
            Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
        Assert.False(WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
            Vector3d.Right * (Fixed64.Two + Fixed64.Half), FixedQuaternion.Identity, Vector3d.Up, Fixed64.Zero,
            Fixed64.Half, Vector3d.Zero, Fixed64.Zero, Rectangle, Fixed64.Two));
    }
}
