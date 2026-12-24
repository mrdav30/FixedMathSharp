using System;
using BenchmarkDotNet.Attributes;
using FixedMathSharp.Geometry;

namespace FixedMathSharp.Benchmarks;

/// <summary>
/// Measures semantic-anchor contact reduction with and without compact
/// manifold reconstruction.
/// </summary>
[MemoryDiagnoser]
public class OrientedBoxAnchorBenchmarks
{
    private static readonly Vector3d[] HullPoints =
    {
        new(-1, -1, -1),
        new(1, -1, -1),
        new(1, 1, -1),
        new(-1, 1, -1),
        new(-1, -1, 1),
        new(1, -1, 1),
        new(1, 1, 1),
        new(-1, 1, 1)
    };

    private static readonly int[] HullTriangles =
    {
        0, 2, 1, 0, 3, 2,
        4, 5, 6, 4, 6, 7,
        0, 1, 5, 0, 5, 4,
        3, 7, 6, 3, 6, 2,
        0, 4, 7, 0, 7, 3,
        1, 2, 6, 1, 6, 5
    };

    private static readonly int[] HullEdges =
    {
        0, 1, 1, 2, 2, 3, 3, 0,
        4, 5, 5, 6, 6, 7, 7, 4,
        0, 4, 1, 5, 2, 6, 3, 7
    };

    private readonly FixedOrientedBox _box = new(
        Vector3d.Zero,
        FixedQuaternion.FromEulerAnglesInDegrees(
            (Fixed64)7,
            (Fixed64)19,
            (Fixed64)(-11)),
        new Vector3d(2, 1, 3));
    private readonly FixedOrientedBox _otherBox = new(
        new Vector3d(2, 0, 1),
        FixedQuaternion.FromEulerAnglesInDegrees(
            (Fixed64)(-10),
            (Fixed64)40,
            (Fixed64)20),
        new Vector3d(1, 2, 1));
    private readonly FixedOrientedBox _capClippedSeparatedBox = new(
        new Vector3d(Fixed64.FromFraction(126, 100),
            Fixed64.FromFraction(-165, 100), Fixed64.FromFraction(-92, 100)),
        new FixedQuaternion((Fixed64)(-1), (Fixed64)(-9), (Fixed64)7, Fixed64.Zero).Normalized,
        new Vector3d(Fixed64.FromFraction(83, 100),
            Fixed64.FromFraction(75, 100), Fixed64.FromFraction(52, 100)));
    private readonly FixedOrientedBox _halfUnitBox = new(
        Vector3d.Zero, FixedQuaternion.Identity,
        new Vector3d(Fixed64.Half, Fixed64.Half, Fixed64.Half));
    private readonly FixedTriangle _triangle = new(
        new Vector3d(-3, 0, -3),
        new Vector3d(3, 0, -3),
        new Vector3d(0, 0, 3));
    private readonly FixedTriangle _trianglePairFirst = new(
        new Vector3d(0, 0, 0),
        new Vector3d(4, 0, 0),
        new Vector3d(0, 4, 0));
    private readonly FixedTriangle _trianglePairSecond = new(
        new Vector3d(Fixed64.One, Fixed64.One, Fixed64.FromFraction(-1, 4)),
        new Vector3d(1, 1, 1),
        new Vector3d(3, 1, 1));
    private readonly FixedQuaternion _triangleRotation =
        FixedQuaternion.FromAxisAngle(Vector3d.Forward, Fixed64.PiOver4);
    private readonly FixedOrientedBox _thinCapsuleBox = new(Vector3d.Zero, FixedQuaternion.Identity,
        new Vector3d(Fixed64.One, Fixed64.One, Fixed64.FromFraction(1, 100)));
    private readonly Vector3d _thinCapsuleAxis = new Vector3d(1, -6, 0).Normalized;
    private readonly Vector3d _thinCapsuleCenter = new(Fixed64.FromFraction(3, 2), -Fixed64.FromFraction(21, 10), Fixed64.Zero);
    private readonly FixedOrientedBox _unitCapsuleBox = new(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
    private readonly Vector3d _cornerCapsuleAxis = new Vector3d(1, -2, 0).Normalized;
    private readonly Vector3d _cornerCapsuleCenter = new(Fixed64.FromFraction(3, 2), Fixed64.Two, Fixed64.FromFraction(5, 4));
    private readonly Vector3d _edgeCapsuleAxis = new Vector3d(1, -6, 1).Normalized;
    private readonly Vector3d _edgeCapsuleCenter = new(Fixed64.FromFraction(3, 2), -Fixed64.FromFraction(21, 10), Fixed64.FromFraction(3, 2));
    private readonly Signed576 _leftRadialRational = ToSigned576(-2L);
    private readonly Signed832 _leftRadialNumerator = ToSigned832(19L);
    private readonly Signed576 _leftRadialDenominator = ToSigned576(2L);
    private readonly Signed576 _leftRadialAxisSquared = ToSigned576(7L);
    private readonly Signed576 _rightRadialRational = ToSigned576(4L);
    private readonly Signed832 _rightRadialNumerator = ToSigned832(7L);
    private readonly Signed576 _rightRadialDenominator = ToSigned576(11L);
    private readonly Signed576 _rightRadialAxisSquared = ToSigned576(3L);
    private readonly Signed576 _trianglePairTinyOverlap = ToSigned576(long.MaxValue);
    private readonly Signed576 _trianglePairTinyAxisSquared = ToSigned576(2L);
    private readonly Signed320 _trianglePairTinyCommon =
        Signed320.ExtendValue(Signed192.Signed(1L));

    [GlobalSetup]
    public void ValidateStrictControls()
    {
        if (!CapsulePrimary() || !CapsuleStrict() || !CapsuleAlignedSide() || !CapsuleThinFace()
            || !CapsuleAsymmetricCorner() || !CapsuleClippedEdge() || !SpherePrimary() || !SphereStrict()
            || !SphereRotatedFace() || !SphereEdge()
            || !CylinderManifold() || !CylinderStrict()
            || !CylinderParallelManifold() || !CylinderObliquePrimary()
            || !CylinderZeroRadiusPrimary())
            throw new InvalidOperationException("Strict box controls must retain their intended positive overlap.");

        if (!SphereFloor() || SphereFaceMiss())
            throw new InvalidOperationException("Sphere tangency and one raw unit of separation must differ.");

        // Cap clipping independently certifies this miss; both contact shapes
        // must agree before any measured workload starts.
        if (WideOrientedBox.DoesCenteredCylinderPenetrateBox(
                Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One,
                _capClippedSeparatedBox.Center, _capClippedSeparatedBox.Orientation,
                _capClippedSeparatedBox.HalfExtents)
            || CylinderCapClippedSeparatedPrimary() || CylinderCapClippedSeparatedManifold())
            throw new InvalidOperationException("The cap-clipped fixture must remain separated.");
    }

    [Benchmark(Baseline = true)]
    public bool TrianglePrimary() =>
        _box.TryGetTriangleContact(
            new Vector3d(0, 1, 0),
            _triangleRotation,
            _triangle,
            out _);

    [Benchmark]
    public bool BoxPrimary() =>
        _box.TryGetContact(_otherBox, out _);

    [Benchmark]
    public bool CapsulePrimary() =>
        _box.TryGetCenteredCapsuleContact(
            new Vector3d(
                Fixed64.FromFraction(5, 4),
                Fixed64.Zero,
                Fixed64.Zero),
            _triangleRotation,
            Vector3d.Up,
            Fixed64.Two,
            Fixed64.Half,
            out _);

    [Benchmark]
    public bool CapsuleStrict() =>
        WideOrientedBox.DoesCenteredCapsulePenetrate(
            _box.Center, _box.Orientation, _box.HalfExtents,
            new Vector3d(Fixed64.FromFraction(5, 4), Fixed64.Zero, Fixed64.Zero),
            _triangleRotation, Vector3d.Up, Fixed64.Two, Fixed64.Half);

    [Benchmark]
    public bool CapsuleAlignedSide() =>
        _halfUnitBox.TryGetCenteredCapsuleContact(Vector3d.Right * Fixed64.FromFraction(3, 4),
            FixedQuaternion.Identity, Vector3d.Up, Fixed64.Two, Fixed64.Half, out _);

    [Benchmark]
    public bool CapsuleThinFace() =>
        _thinCapsuleBox.TryGetCenteredCapsuleContact(_thinCapsuleCenter,
            FixedQuaternion.Identity, _thinCapsuleAxis, (Fixed64)8, Fixed64.Quarter, out _);

    [Benchmark]
    public bool CapsuleAsymmetricCorner() =>
        _unitCapsuleBox.TryGetCenteredCapsuleContact(_cornerCapsuleCenter,
            FixedQuaternion.Identity, _cornerCapsuleAxis, (Fixed64)4, Fixed64.One, out _);

    [Benchmark]
    public bool CapsuleClippedEdge() =>
        _unitCapsuleBox.TryGetCenteredCapsuleContact(_edgeCapsuleCenter,
            FixedQuaternion.Identity, _edgeCapsuleAxis, (Fixed64)8, Fixed64.Quarter, out _);

    [Benchmark]
    public bool TriangleManifold()
    {
        Span<FixedContactLocalPoints> contacts =
            stackalloc FixedContactLocalPoints[4];
        return _box.TryGetTriangleContact(
            new Vector3d(0, 1, 0),
            _triangleRotation,
            _triangle,
            contacts,
            out _,
            out _);
    }

    [Benchmark]
    public bool CylinderManifold()
    {
        Span<FixedContactLocalPoints> contacts =
            stackalloc FixedContactLocalPoints[4];
        return _box.TryGetCenteredCylinderContact(
            new Vector3d(0, 1, 0),
            FixedQuaternion.Identity,
            Vector3d.Up,
            Fixed64.Two,
            Fixed64.One,
            contacts,
            out _,
            out _);
    }

    [Benchmark]
    public bool CylinderStrict() =>
        WideOrientedBox.DoesCenteredCylinderPenetrateBox(
            new Vector3d(0, 1, 0), FixedQuaternion.Identity, Fixed64.Two, Fixed64.One,
            _box.Center, _box.Orientation, _box.HalfExtents);

    [Benchmark]
    public bool CylinderCapClippedSeparatedPrimary() =>
        _capClippedSeparatedBox.TryGetCenteredCylinderContact(
            Vector3d.Zero, FixedQuaternion.Identity, Vector3d.Up,
            Fixed64.Two, Fixed64.One, out _);

    [Benchmark]
    public bool CylinderCapClippedSeparatedManifold()
    {
        Span<FixedContactLocalPoints> contacts = stackalloc FixedContactLocalPoints[4];
        return _capClippedSeparatedBox.TryGetCenteredCylinderContact(
            Vector3d.Zero, FixedQuaternion.Identity, Vector3d.Up,
            Fixed64.Two, Fixed64.One, contacts, out _, out _);
    }

    [Benchmark]
    public bool CylinderParallelManifold()
    {
        Span<FixedContactLocalPoints> contacts = stackalloc FixedContactLocalPoints[4];
        return _halfUnitBox.TryGetCenteredCylinderContact(
            new Vector3d(Fixed64.Zero, Fixed64.FromFraction(3, 4), Fixed64.Zero),
            FixedQuaternion.Identity, Vector3d.Up,
            Fixed64.One, Fixed64.Half, contacts, out _, out _);
    }

    [Benchmark]
    public bool CylinderObliquePrimary() =>
        _box.TryGetCenteredCylinderContact(
            new Vector3d(0, 1, 0), _triangleRotation, Vector3d.Up,
            Fixed64.Two, Fixed64.One, out _);

    [Benchmark]
    public bool CylinderZeroRadiusPrimary() =>
        _halfUnitBox.TryGetCenteredCylinderContact(
            new Vector3d(Fixed64.Zero, Fixed64.FromFraction(3, 4), Fixed64.Zero),
            FixedQuaternion.Identity, Vector3d.Up,
            Fixed64.One, Fixed64.Zero, out _);

    [Benchmark]
    public bool SpherePrimary() =>
        _box.TryGetSphereContact(
            new Vector3d(
                Fixed64.FromFraction(3, 2),
                Fixed64.Zero,
                Fixed64.FromFraction(3, 2)),
            _triangleRotation,
            Fixed64.One,
            out _);

    [Benchmark]
    public bool SphereFloor() =>
        _halfUnitBox.TryGetSphereContact(
            Vector3d.Up, FixedQuaternion.Identity, Fixed64.Half, out _);

    [Benchmark]
    public bool SphereRotatedFace() =>
        _box.TryGetSphereContact(
            new Vector3d(0, 2, 0), _triangleRotation, (Fixed64)2, out _);

    [Benchmark]
    public bool SphereEdge() =>
        _halfUnitBox.TryGetSphereContact(
            new Vector3d(1, 1, 0), _triangleRotation, Fixed64.One, out _);

    [Benchmark]
    public bool SphereFaceMiss() =>
        _halfUnitBox.TryGetSphereContact(
            Vector3d.Up, FixedQuaternion.Identity, Fixed64.Half - Fixed64.MinIncrement, out _);

    [Benchmark]
    public bool SphereStrict() =>
        WideOrientedBox.DoesSpherePenetrate(
            _box.Center, _box.Orientation, _box.HalfExtents,
            new Vector3d(Fixed64.FromFraction(3, 2), Fixed64.Zero, Fixed64.FromFraction(3, 2)),
            Fixed64.One);

    [Benchmark]
    public bool CircleSlabPrimary() =>
        _box.TryGetCircleSlabContact(
            new Vector3d(
                Fixed64.FromFraction(3, 2),
                Fixed64.Zero,
                Fixed64.FromFraction(3, 2)),
            Fixed64.PiOver4,
            Fixed64.One,
            Fixed64.One,
            out _);

    [Benchmark]
    public bool CapsuleSlabPrimary() =>
        _box.TryGetCenteredCapsuleSlabContact(
            new Vector3d(
                Fixed64.FromFraction(3, 2),
                Fixed64.Zero,
                Fixed64.Zero),
            Fixed64.PiOver4,
            Vector2d.Forward,
            Fixed64.Two,
            Fixed64.One,
            Fixed64.One,
            out _);

    [Benchmark]
    public int RadialProjectionWorstCaseComparison() =>
        WideArithmetic.CompareRadialProjectionDepths(
            _leftRadialRational,
            _leftRadialNumerator,
            _leftRadialDenominator,
            _leftRadialAxisSquared,
            _rightRadialRational,
            _rightRadialNumerator,
            _rightRadialDenominator,
            _rightRadialAxisSquared,
            Signed192.Signed(7L));

    [Benchmark]
    public bool ConvexHullPrimary() =>
        _box.TryGetConvexHullContact(
            new Vector3d(
                Fixed64.Half,
                Fixed64.Zero,
                Fixed64.Zero),
            FixedQuaternion.Identity,
            HullPoints,
            HullTriangles,
            HullEdges,
            out _);

    [Benchmark]
    public bool TrianglePairPrimary() =>
        _trianglePairFirst.TryGetContact(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.Zero,
            FixedQuaternion.Identity,
            _trianglePairSecond,
            out _);

    [Benchmark]
    public Fixed64 TrianglePairTinyAxisFallback() =>
        WideArithmetic.GetRoundedNonNegativeNormalizedDepth(
            _trianglePairTinyOverlap,
            _trianglePairTinyAxisSquared,
            _trianglePairTinyCommon,
            out _);

    private static Signed576 ToSigned576(long value) =>
        Signed576.ExtendValue(
            Signed320.ExtendValue(
                Signed192.Signed(value)));

    private static Signed832 ToSigned832(long value) =>
        Signed832.ExtendValue(ToSigned576(value));
}
