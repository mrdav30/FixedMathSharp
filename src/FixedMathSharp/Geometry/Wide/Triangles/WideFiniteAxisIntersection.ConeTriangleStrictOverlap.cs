//=======================================================================
// WideFiniteAxisIntersection.ConeTriangleStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using static FixedMathSharp.WideArithmetic;

namespace FixedMathSharp.Geometry;

/// <content>Exact strict intersection of a finite cone and an authored triangle.</content>
internal static partial class WideFiniteAxisIntersection
{
    /// <summary>
    /// Tests whether the finite triangle enters the open cone. The cone has its
    /// base at local -height/2 and its apex at +height/2. The affine triangle
    /// frame uses the admitted near-field domain of the circular triangle kernels.
    /// </summary>
    internal static bool DoesCenteredFiniteConePenetrateTriangle(Vector3d center,
        FixedQuaternion rotation, Fixed64 height, Fixed64 radius, in FixedTriangle triangle,
        in ScaledRigidFrame3d frame)
    {
        if (height <= Fixed64.Zero || radius <= Fixed64.Zero)
            return false;

        Signed192 rawHeight = Signed192.Raw(height);
        var geometry = frame.IsRigid
            ? new TriangleCircularGeometry(triangle, frame.RigidOrigin, frame.Rotation,
                center, rotation, rawHeight, radius)
            : new TriangleCircularGeometry(triangle, frame, center, rotation, rawHeight, radius);
        return DoesConeTrianglePenetrate(geometry, rawHeight, Signed192.Raw(radius));
    }

    internal static bool DoesConeTrianglePenetrate(in TriangleCircularGeometry geometry,
        Signed192 rawHeight, Signed192 rawRadius)
    {
        if (geometry.FaceNormal.IsZero || !TriangleCrossesOpenConeSlab(geometry))
            return false;

        for (int edge = 0; edge < 3; edge++)
        {
            if (DoesTriangleEdgeEnterCone(geometry.Vertex(edge), geometry.Vertex((edge + 1) % 3),
                    geometry.HalfHeight, rawHeight, rawRadius))
                return true;
        }

        // The plane/cone section is convex. If it intersects the triangle but
        // misses every edge, an interior probe of the section lies in the
        // triangle. The same argument applies to a probe in the base disk:
        // with strict radial clearance and an interior-slab triangle point,
        // points just off the base retain that clearance by continuity.
        return DoesConeSectionProbeEnterTriangle(geometry);
    }

    private static bool TriangleCrossesOpenConeSlab(in TriangleCircularGeometry geometry)
    {
        bool aboveBase = false, belowApex = false;
        for (int vertex = 0; vertex < 3; vertex++)
        {
            Signed576 y = geometry.Vertex(vertex).Y;
            aboveBase |= AddSigned576(y, geometry.HalfHeight).Sign > 0;
            belowApex |= SubtractSigned576(y, geometry.HalfHeight).Sign < 0;
        }
        return aboveBase && belowApex;
    }

    private static bool DoesTriangleEdgeEnterCone(WideDirection3d first, WideDirection3d second,
        Signed576 apex, Signed192 height, Signed192 radius)
    {
        if (SubtractSigned576(second.Y, first.Y).Sign < 0)
            (first, second) = (second, first);
        if (AddSigned576(second.Y, apex).Sign < 0 || SubtractSigned576(first.Y, apex).Sign > 0)
            return false;

        Signed320 dy = Signed320.NarrowValue(SubtractSigned576(second.Y, first.Y));
        Signed576 lower = SubtractSigned576(Negate(apex), first.Y);
        Signed576 upper = SubtractSigned576(apex, first.Y);
        Signed320 lowerN = default, lowerD = Signed320.One;
        Signed320 upperN = Signed320.One, upperD = Signed320.One;
        if (lower.Sign > 0)
            (lowerN, lowerD) = (Signed320.NarrowValue(lower), dy);
        if (SubtractSigned576(upper, Signed576.ExtendValue(dy)).Sign < 0)
            (upperN, upperD) = (Signed320.NarrowValue(upper), dy);

        // Use the raw height and radius to cancel the common chart scale.
        // Doubled coordinates are below 306 magnitude bits in the affine
        // near-field domain. Multiplying by either raw extent and summing
        // three signed coordinate products keeps the coefficients below 746 bits.
        var start = new WideDirection3d(MultiplySigned576(first.X, height),
            MultiplySigned576(SubtractSigned576(apex, first.Y), radius), MultiplySigned576(first.Z, height));
        var delta = new WideDirection3d(MultiplySigned576(SubtractSigned576(second.X, first.X), height),
            MultiplySigned576(Negate(Signed576.ExtendValue(dy)), radius),
            MultiplySigned576(SubtractSigned576(second.Z, first.Z), height));

        Signed832 a = ConeSideProduct(delta, delta);
        Signed832 b = ConeSideProduct(start, delta);
        Signed832 c = ConeSideProduct(start, start);
        return HasNegativeConeTriangleEdgeMinimum(a, b, c, lowerN, lowerD, upperN, upperD);
    }

    private static Signed832 ConeSideProduct(in WideDirection3d first, in WideDirection3d second) =>
        SubtractSigned832(AddSigned832(MultiplySigned576ToSigned832(first.X, second.X),
            MultiplySigned576ToSigned832(first.Z, second.Z)), MultiplySigned576ToSigned832(first.Y, second.Y));

    private static bool HasNegativeConeTriangleEdgeMinimum(Signed832 a, Signed832 b, Signed832 c,
        Signed320 lowerN, Signed320 lowerD, Signed320 upperN, Signed320 upperD)
    {
        // Include the axial endpoints in the quadratic minimum. For a strict
        // side hit there, interpolate toward an interior-slab triangle point.
        if (WideFiniteConeIntersection.GetPolynomialSignAtRationalParameter(a, b, c, lowerN, lowerD) < 0
            || WideFiniteConeIntersection.GetPolynomialSignAtRationalParameter(a, b, c, upperN, upperD) < 0)
            return true;
        if (a.Sign <= 0 || b.Sign >= 0)
            return false;

        // The only other minimum is at -b/a. Compare the complete rational
        // products and use a*c-b² for its value's sign. If the vertex is
        // inside the clip, c cannot be negative after the lower-endpoint test:
        // the quadratic is decreasing from t=0 to the vertex.
        Signed832 minimumN = SubtractSigned832(default, b);
        return CompareNonNegativeProducts(minimumN, Signed832.ExtendValue(lowerD),
                   a, Signed832.ExtendValue(lowerN)) > 0
            && CompareNonNegativeProducts(minimumN, Signed832.ExtendValue(upperD),
                   a, Signed832.ExtendValue(upperN)) < 0
            && CompareNonNegativeProducts(minimumN, minimumN, a, c) > 0;
    }

    private static bool DoesConeSectionProbeEnterTriangle(in TriangleCircularGeometry geometry)
    {
        WideDirection3d normal = geometry.FaceNormal;
        Signed832 plane = WideDirection3d.Dot(normal, geometry.A);
        Signed832 axis = Signed832.ExtendValue(normal.Y);
        Signed832 axisCap = MultiplySigned576ToSigned832(normal.Y, geometry.HalfHeight);
        Signed832 gap = AddSigned832(plane, axisCap);
        if (!axis.IsZero && gap.Sign == axis.Sign && SubtractSigned832(plane, axisCap).Sign == -axis.Sign)
        {
            if (axis.Sign < 0)
                (axis, plane) = (SubtractSigned832(default, axis), SubtractSigned832(default, plane));
            return ContainsConeTriangleProbe(geometry, new WideDirection3d(default, Signed576.One, default),
                default, plane, axis);
        }

        // If the plane does not meet the axis in the slab, radial distance to
        // the plane divided by distance from the apex is minimized at the base.
        // The nearest base point has radial coordinates proportional to n.XZ.
        // A horizontal plane passed the interior-axis test by slab admission.
        var radial = new WideDirection3d(normal.X, default, normal.Z);
        Signed832 radialSquared = radial.SquaredLength;
        Signed832 radiusSquared = MultiplySigned576ToSigned832(geometry.Radius, geometry.Radius);
        return CompareNonNegativeProducts(gap, gap, radialSquared, radiusSquared) < 0
            && ContainsConeTriangleProbe(geometry, radial, Negate(geometry.HalfHeight), gap, radialSquared);
    }

    private static bool ContainsConeTriangleProbe(in TriangleCircularGeometry geometry,
        in WideDirection3d direction, Signed576 baseY, Signed832 numerator, Signed832 denominator)
    {
        // Project onto any coordinate plane admitting a nonzero signed area.
        // The probe is (0,baseY,0) + direction*numerator/denominator. Test
        // its edge orientation after clearing the positive denominator.
        var normal = geometry.FaceNormal;
        int axis = !normal.Y.IsZero ? 1 : !normal.X.IsZero ? 0 : 2;
        int orientation = ConeTriangleCoordinate(normal, axis).Sign;
        int first = (axis + 1) % 3, second = (axis + 2) % 3;
        for (int edge = 0; edge < 3; edge++)
        {
            WideDirection3d start = geometry.Vertex(edge);
            start = new WideDirection3d(start.X, SubtractSigned576(start.Y, baseY), start.Z);
            WideDirection3d delta = geometry.Edge(edge);
            Signed832 slope = ConeTriangleProjectedCross(delta, direction, first, second);
            Signed832 offset = ConeTriangleProjectedCross(delta, start, first, second);
            if (CompareConeTriangleProducts(slope, numerator, offset, denominator) * orientation < 0)
                return false;
        }
        return true;
    }

    // Source-frame scaled normal products remain below 390 bits and local
    // point/edge values below 308. Each cross, dot or square above fits Signed832.
    // CompareNonNegativeProducts retains both complete double-width products.
    private static Signed832 ConeTriangleProjectedCross(in WideDirection3d first, in WideDirection3d second,
        int x, int y) => SubtractSigned832(
        MultiplySigned576ToSigned832(ConeTriangleCoordinate(first, x), ConeTriangleCoordinate(second, y)),
        MultiplySigned576ToSigned832(ConeTriangleCoordinate(first, y), ConeTriangleCoordinate(second, x)));

    private static Signed576 ConeTriangleCoordinate(in WideDirection3d vector, int axis) =>
        axis == 0 ? vector.X : axis == 1 ? vector.Y : vector.Z;

    private static int CompareConeTriangleProducts(Signed832 a, Signed832 b, Signed832 c, Signed832 d)
    {
        int firstSign = a.Sign * b.Sign, secondSign = c.Sign * d.Sign;
        if (firstSign != secondSign)
            return firstSign.CompareTo(secondSign);
        return firstSign * CompareNonNegativeProducts(a, b, c, d);
    }
}
