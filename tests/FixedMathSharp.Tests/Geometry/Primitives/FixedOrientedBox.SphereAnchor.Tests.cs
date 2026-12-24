using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Bounds;

public sealed class FixedOrientedBoxSphereAnchorTests
{
    [Fact]
    public void ExteriorFace_ShouldRetainRadialNormalAtSubRawRoundingBoundary()
    {
        // The exact projection lies 12 raw units inside tangency after rounding.
        // Rounding the nearest face directly would lower the normal's Y by one.
        var rotation = new FixedQuaternion(
            Fixed64.FromRaw(174369722), Fixed64.FromRaw(3656165523),
            Fixed64.FromRaw(2180531629), Fixed64.FromRaw(-542286573));
        var box = new FixedOrientedBox(Vector3d.Zero, rotation, Vector3d.One);
        var center = new Vector3d(
            Fixed64.FromRaw(-1119312910), Fixed64.FromRaw(5634694542), Fixed64.FromRaw(-2915909814));

        Assert.True(box.TryGetSphereContact(center, FixedQuaternion.Identity, Fixed64.Half, out var hit));
        Assert.Equal(new Vector3d(
            Fixed64.FromRaw(-746208606), Fixed64.FromRaw(3756463033), Fixed64.FromRaw(-1943939885)),
            hit.Normal);
        Assert.Equal(Fixed64.FromRaw(12), hit.Depth);
        Assert.False(hit.DepthIsClamped);
    }

    [Fact]
    public void ExteriorFace_ShouldRetainSphereLocalResidualForOneRawUnitOfTilt()
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var tilt = new FixedQuaternion(Fixed64.MinIncrement, Fixed64.Zero, Fixed64.Zero, Fixed64.One);
        Fixed64 radius = Fixed64.Half + Fixed64.MinIncrement;
        Vector3d center = Vector3d.Up * (Fixed64.One + radius);

        Assert.True(box.TryGetSphereContact(center, tilt, radius, out var hit));
        Assert.Equal(Fixed64.Zero, hit.Depth);
        Assert.Equal(Vector3d.Up, hit.Normal);
        Assert.Equal(Vector3d.Up, hit.FirstAnchor.LocalPoint);
        Assert.Equal(tilt, hit.SecondAnchor.Rotation);
        Assert.Equal(new Vector3d(Fixed64.Zero, -radius, Fixed64.MinIncrement),
            hit.SecondAnchor.LocalDisplacement);
        var rounded = new FixedPointAnchor(center, tilt, Vector3d.Zero, hit.SecondAnchor.LocalDisplacement);
        Assert.NotEqual(0, hit.SecondAnchor.CompareLocalFeature(rounded));
    }

    [Fact]
    public void ExteriorFace_ShouldPreserveSignedOffsetsAcrossScalarRange()
    {
        var box = new FixedOrientedBox(
            new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.Identity, new Vector3d(Fixed64.MaxValue, Fixed64.One, Fixed64.One));
        var center = new Vector3d(Fixed64.MaxValue - Fixed64.MinIncrement, -Fixed64.One, Fixed64.Half);
        var spin = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.PiOver4);

        Assert.True(box.TryGetSphereContact(center, spin, Fixed64.MaxValue, out var hit));
        Assert.Equal(Vector3d.Right, hit.Normal);
        Assert.Equal(Fixed64.Zero, hit.Depth);
        Assert.Equal(new Vector3d(Fixed64.MaxValue, -Fixed64.One, Fixed64.Half), hit.FirstAnchor.LocalPoint);
        Assert.Equal(new FixedPointAnchor(center, spin, Vector3d.Zero, -Vector3d.Right * Fixed64.MaxValue),
            hit.SecondAnchor);
        Assert.False(box.TryGetSphereContact(center + Vector3d.Right * Fixed64.MinIncrement,
            spin, Fixed64.MaxValue, out _));
    }

    [Fact]
    public void EdgeContact_ShouldUseRadialDistanceForTangencyAndSeparation()
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        // Each supporting plane is closer than the radius. The closest point on
        // their shared edge is exactly five units from the sphere center.
        var center = new Vector3d(4, 5, 0);
        Fixed64 radius = (Fixed64)5;

        Assert.True(box.TryGetSphereContact(center, FixedQuaternion.Identity, radius, out var hit));
        Assert.Equal(Fixed64.Zero, hit.Depth);
        Assert.Equal(new Vector3d(1, 1, 0), hit.FirstAnchor.LocalPoint);
        Assert.False(box.TryGetSphereContact(center, FixedQuaternion.Identity,
            radius - Fixed64.MinIncrement, out var miss));
        Assert.Equal(default, miss);
    }

    [Fact]
    public void SphereContact_ShouldRetainObliqueSurfaceAsDeferredRadialFeature()
    {
        FixedQuaternion sphereRotation =
            FixedQuaternion.FromEulerAnglesInDegrees(
                (Fixed64)13,
                (Fixed64)(-27),
                (Fixed64)9);
        Vector3d sphereCenter = new(
            Fixed64.FromFraction(3, 2),
            Fixed64.Zero,
            Fixed64.FromFraction(3, 2));
        Fixed64 radius = Fixed64.One + Fixed64.MinIncrement;
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);
        Assert.True(box.TryGetSphereContact(
            sphereCenter,
            sphereRotation,
            radius,
            out FixedContactAnchors contact));

        FixedPointAnchor surface = contact.SecondAnchor;
        Assert.Equal(Vector3d.Zero, surface.LocalPoint);
        Assert.NotEqual(Vector3d.Zero, surface.LocalDisplacement);
        var roundedOnly = new FixedPointAnchor(
            surface.Origin,
            surface.Rotation,
            surface.LocalPoint,
            surface.LocalDisplacement);
        Assert.NotEqual(0, surface.CompareLocalFeature(roundedOnly));

        var centerAnchor = new FixedPointAnchor(
            sphereCenter,
            sphereRotation,
            Vector3d.Zero);
        Assert.True(surface.TryGetProjectedOffsetFrom(
            centerAnchor,
            contact.Normal,
            out Fixed64 radiusProjection));
        Assert.True((radiusProjection + radius).Abs()
            <= Fixed64.Epsilon);
    }
}
