using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Bounds;

/// <summary>Checks exact sphere contact anchors, face selection and depth limits.</summary>
public sealed class FixedOrientedBoxSphereAnchorTests
{
    [Fact]
    public void ContainedSphere_ShouldClampOnlyBeyondMaximumRepresentableDepth()
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        Fixed64 radius = Fixed64.MaxValue - Fixed64.One;

        Assert.True(box.TryGetSphereContact(Vector3d.Zero, FixedQuaternion.Identity, radius, out var exact));
        Assert.True(box.TryGetSphereContact(Vector3d.Zero, FixedQuaternion.Identity,
            radius + Fixed64.MinIncrement, out var beyond));

        Assert.Equal(Vector3d.Right, exact.Normal);
        Assert.Equal(Fixed64.MaxValue, exact.Depth);
        Assert.Equal(exact.Depth, beyond.Depth);
        Assert.False(exact.DepthIsClamped);
        Assert.True(beyond.DepthIsClamped);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void ExteriorFace_ShouldDistinguishTangencyFromOneRawUnitOfSeparationAcrossTheFullDomain(int axis)
    {
        var boxCenter = Vector3d.Zero;
        boxCenter[axis] = Fixed64.MaxValue - Fixed64.MinIncrement;
        var extents = Vector3d.One;
        extents[axis] = Fixed64.MaxValue;
        var box = new FixedOrientedBox(boxCenter, FixedQuaternion.Identity, extents);
        var sphereCenter = Vector3d.Zero;
        sphereCenter[axis] = Fixed64.MinValue;

        // Both faces meet at raw -1 despite a center distance of 2^64 - 2.
        Assert.True(box.TryGetSphereContact(sphereCenter, FixedQuaternion.Identity, Fixed64.MaxValue, out var hit));
        var normal = Vector3d.Zero;
        normal[axis] = -Fixed64.One;
        Assert.Equal(normal, hit.Normal);
        Assert.Equal(Fixed64.Zero, hit.Depth);
        Assert.False(hit.DepthIsClamped);
        Assert.True(hit.FirstAnchor.TryGetPoint(out var face));
        Assert.True(hit.SecondAnchor.TryGetPoint(out var sphere));
        Assert.Equal(normal * Fixed64.MinIncrement, face);
        Assert.Equal(face, sphere);

        boxCenter[axis] = Fixed64.MaxValue;
        var farther = new FixedOrientedBox(boxCenter, FixedQuaternion.Identity, extents);
        Assert.False(farther.TryGetSphereContact(sphereCenter, FixedQuaternion.Identity, Fixed64.MaxValue, out var miss));
        Assert.Equal(default, miss);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void ContainedSphere_ShouldKeepFaceTiesAndRotatedAnchorsAcrossEquivalentBoxFrames(int axis)
    {
        var identity = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var opposite = new FixedOrientedBox(Vector3d.Zero,
            new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, Fixed64.Zero, -Fixed64.One), Vector3d.One);
        var spin = new FixedQuaternion(Fixed64.Half, Fixed64.Half, Fixed64.Half, Fixed64.Half);
        var center = Vector3d.Zero;
        for (int i = axis; i < 3; i++)
            center[i] = -Fixed64.Half;
        var normal = Vector3d.Zero;
        normal[axis] = -Fixed64.One;

        // q and -q describe the same geometry. The first tied face wins
        // even when its clearance plus the radius exceeds MaxValue.
        Assert.True(identity.TryGetSphereContact(center, spin, Fixed64.MaxValue, out var first));
        Assert.True(opposite.TryGetSphereContact(center, spin, Fixed64.MaxValue, out var second));
        Assert.Equal(normal, first.Normal);
        Assert.Equal(normal, second.Normal);
        Assert.True(first.DepthIsClamped);
        Assert.True(second.DepthIsClamped);
        Assert.Equal(Fixed64.MaxValue, first.Depth);
        Assert.Equal(first.Depth, second.Depth);
        Assert.Equal(center + normal * Fixed64.Half, first.FirstAnchor.LocalPoint);
        Assert.Equal(first.FirstAnchor.LocalPoint, second.FirstAnchor.LocalPoint);
        Assert.Equal(first.SecondAnchor, second.SecondAnchor);
        Assert.False(opposite.TryGetSphereContact(normal * (Fixed64)2, spin,
            Fixed64.One - Fixed64.MinIncrement, out _));
    }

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
