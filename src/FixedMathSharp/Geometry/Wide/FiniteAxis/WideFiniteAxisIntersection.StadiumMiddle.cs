//=======================================================================
// WideFiniteAxisIntersection.StadiumMiddle.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using static FixedMathSharp.WideArithmetic;

namespace FixedMathSharp.Geometry;

/// <content>
/// Strict intersection with the straight span of a vertically extruded
/// stadium. The end cylinders own the two transverse faces and their edges.
/// </content>
internal static partial class WideFiniteAxisIntersection
{
    private static bool DoesStadiumMiddlePenetrateSolid(Vector3d slabCenter, Vector2d direction,
        Fixed64 length, Fixed64 radius, Fixed64 halfThickness, Vector3d center, FixedQuaternion rotation,
        Fixed64 height, Fixed64 solidRadius, bool cone, out StadiumCoordinate along)
    {
        // A segment from the solid center to any common interior point
        // enters the prism through a visible face. The scalar yaw axis e
        // need not be unit. The three coordinates are 2Q e·p, n·p and p.Y
        // in raw units with n perpendicular to e and k=e·e.
        WideRationalBasis3d basis = new(rotation);
        Vector2d normal = new(direction.Y, -direction.X);
        Vector2d from = new(slabCenter.X, slabCenter.Z), to = new(center.X, center.Z);
        Signed192 k = GetDirectionDot(direction, direction);
        Signed192 span = Signed192.NarrowProven(MultiplySigned192(k, Signed192.Raw(length)));
        along = new(Double(ShiftLeftSigned192By32(GetDirectionDot(direction, to, from))),
            Double(ShiftLeftSigned192By32(StadiumDot(direction, basis.Yx, basis.Yz))), span, default, k);
        StadiumCoordinate side = new(GetDirectionDot(normal, to, from),
            StadiumDot(normal, basis.Yx, basis.Yz), default, Signed192.Raw(radius), k);
        StadiumCoordinate vertical = new(Difference(center.Y, slabCenter.Y), basis.Yy,
            Signed192.Raw(halfThickness), default, k);
        if (!side.Outside && !vertical.Outside)
            return !along.Outside;

        Signed192 h = Signed192.Raw(height), rr = StrictDiskRawSquare(solidRadius);
        if (side.Outside && DoesStadiumFaceEnterSolid(side, along, vertical, k, k, basis.Denominator, h, rr, cone))
            return true;
        if (vertical.Outside && DoesStadiumFaceEnterSolid(vertical, along, side, Signed192.Signed(1), k,
                basis.Denominator, h, rr, cone))
            return true;

        // If a disk cuts the rectangle but its orthogonal projection on
        // the plane misses it, the connecting segment crosses an edge.
        WideOrientedBox.GetRelativeLocalPointNumerators(slabCenter, center, basis,
            out Signed192 x, out Signed192 y, out Signed192 z);
        for (int s = -1; s <= 1; s += 2)
            for (int v = -1; v <= 1; v += 2)
            {
                if (s != side.VisibleSign && v != vertical.VisibleSign)
                    continue;
                if (DoesStadiumEdgeEnterSolid(basis, x, y, z, direction, normal, k, span,
                        s < 0 ? -radius : radius, v < 0 ? -halfThickness : halfThickness, h, rr, cone))
                    return true;
            }
        return false;
    }

    private static Signed192 StadiumDot(Vector2d direction, Signed192 x, Signed192 z) =>
        Signed192.NarrowProven(AddSigned320(MultiplySigned192(Signed192.Raw(direction.X), x),
            MultiplySigned192(Signed192.Raw(direction.Y), z)));

    private readonly struct StadiumCoordinate
    {
        internal readonly Signed192 Center, Axis, Extent, Radical;
        internal readonly int VisibleSign;
        internal bool Outside => VisibleSign != 0;

        internal StadiumCoordinate(Signed192 center, Signed192 axis, Signed192 extent,
            Signed192 radical, Signed192 k)
        {
            Center = center;
            Axis = axis;
            Extent = extent;
            Radical = radical;
            // Only n·p has a radical extent, and its rational extent is zero.
            bool outside = radical.IsZero
                ? SubtractSigned192(Absolute(center), extent).Sign > 0
                : SubtractSigned320(MultiplySigned192(center, center), MultiplySigned192(k,
                    Signed192.NarrowProven(MultiplySigned192(radical, radical)))).Sign > 0;
            VisibleSign = outside ? center.Sign : 0;
        }
    }

    private static bool DoesStadiumFaceEnterSolid(in StadiumCoordinate face, in StadiumCoordinate along,
        in StadiumCoordinate across, Signed192 normalSquared, Signed192 k, Signed192 d,
        Signed192 h, Signed192 rr, bool cone)
    {
        // Slice the solid by disks along its axis a/D, using t in [0,1]
        // from base to top. For face normal N, W = D²|N|² - (N·a)².
        // The nearest point on each disk plane's intersection with the
        // face plane is at squared distance (2D*offset - H(2t-1)N·a)²/(4W).
        Signed192 offset = SubtractSigned192(face.VisibleSign < 0 ? Negate(face.Extent) : face.Extent,
            face.Center);
        Signed192 radical = face.VisibleSign < 0 ? Negate(face.Radical) : face.Radical;
        Signed192 scale = Signed192.NarrowProven(MultiplySigned192(d, normalSquared));
        Signed320 w = SubtractSigned320(MultiplySigned192(scale, d), MultiplySigned192(face.Axis, face.Axis));
        Signed320 delta = MultiplySigned192(Double(d), offset);
        Signed320 shift = MultiplySigned192(Double(d), radical);
        Signed320 reach = MultiplySigned192(h, face.Axis);
        if (w.IsZero)
        {
            // The whole disk is parallel to the face. Its center is a
            // witness exactly when the face cuts the open axial interval.
            Signed320 distance = face.VisibleSign < 0 ? delta : Negate(delta);
            Signed320 limit = reach.Sign < 0 ? Negate(reach) : reach;
            return !along.Outside && !across.Outside && GetStrictCylinderConeFieldSign(
                Signed832.ExtendValue(SubtractSigned320(distance, limit)),
                Signed832.ExtendValue(Negate(MultiplySigned192(Double(d), face.Radical))),
                Signed832.ExtendValue(k)) < 0;
        }

        StrictFieldBound lower = new(default, default, StrictOne), upper = new(StrictOne, default, StrictOne);
        Signed320 travel = MultiplySigned192(scale, h);
        if (!ClipStadiumFace(along, w, face.Axis, offset, radical, travel, k, ref lower, ref upper)
            || !ClipStadiumFace(across, w, face.Axis, offset, radical, travel, k, ref lower, ref upper))
            return false;

        StadiumQuadratic q = default;
        q.AddSquare(AddSigned320(delta, reach), shift, Negate(AddSigned320(reach, reach)), k, Signed192.Signed(1));
        Signed832 bound = Signed832.ExtendValue(MultiplySigned320(w, Double(Double(rr))));
        q.SubtractRadiusBound(bound, cone);
        return q.IsNegative(k, lower, upper);
    }

    private static bool ClipStadiumFace(in StadiumCoordinate coordinate, Signed320 w, Signed192 axis,
        Signed192 offset, Signed192 radical, Signed320 travel, Signed192 k,
        ref StrictFieldBound lower, ref StrictFieldBound upper)
    {
        // For each tangent coordinate i the projected point satisfies
        // 2W(p_i - c_i) = a_i (D |N|² H (2t-1) - 2 (N·a) offset).
        if (coordinate.Axis.IsZero)
            return !coordinate.Outside;
        Signed576 slope = MultiplySigned320(travel, coordinate.Axis);
        Signed320 cross = MultiplySigned192(axis, coordinate.Axis);
        Signed576 start = AddSigned576(Double(SubtractSigned576(MultiplySigned320(cross, offset),
            MultiplySigned320(w, coordinate.Center))), slope);
        Signed576 shift = Double(MultiplySigned320(cross, radical));
        Signed576 bound = Double(MultiplySigned320(w, coordinate.Extent));
        Signed576 width = Double(MultiplySigned320(w, coordinate.Radical));
        Signed832 denominator = Signed832.ExtendValue(Double(slope));
        StrictFieldBound first = new(Signed832.ExtendValue(SubtractSigned576(start, bound)),
            Signed832.ExtendValue(SubtractSigned576(shift, width)), denominator);
        StrictFieldBound second = new(Signed832.ExtendValue(AddSigned576(start, bound)),
            Signed832.ExtendValue(AddSigned576(shift, width)), denominator);
        if (slope.Sign < 0)
            (first, second) = (second, first);
        Signed832 field = Signed832.ExtendValue(k);
        if (CompareStrictFieldBounds(first, lower, field) > 0)
            lower = first;
        if (CompareStrictFieldBounds(second, upper, field) < 0)
            upper = second;
        return CompareStrictFieldBounds(lower, upper, field) < 0;
    }

    private static bool DoesStadiumEdgeEnterSolid(in WideRationalBasis3d basis,
        Signed192 x, Signed192 y, Signed192 z, Vector2d direction, Vector2d normal,
        Signed192 k, Signed192 span, Fixed64 side, Fixed64 vertical, Signed192 h, Signed192 rr, bool cone)
    {
        // Multiply the edge by 2Q k D. Its only irrational term is the
        // perpendicular offset r n / sqrt(k). Clip local Y first, then
        // compare X²+Z² with the squared radius on this same interval.
        Signed192 scale = Double(ShiftLeftSigned192By32(k));
        Signed192 lateral = Double(Scale(side));
        Signed192 rise = Signed192.Raw(vertical);
        Signed320 halfHeight = MultiplySigned192(ShiftLeftSigned192By32(k),
            Signed192.NarrowProven(MultiplySigned192(h, basis.Denominator)));
        StadiumEdgeCoordinate localY = new(y, basis.Yx, basis.Yy, basis.Yz,
            direction, normal, scale, span, rise, lateral);
        Signed832 offset = Signed832.ExtendValue(MultiplySigned320(Negate(localY.Radical), k));
        if (!GetStrictChordBounds(localY.Start, localY.Slope, Negate(halfHeight), halfHeight,
                offset, k, out StrictFieldBound lower, out StrictFieldBound upper))
            return false;

        StadiumEdgeCoordinate localX = new(x, basis.Xx, basis.Xy, basis.Xz,
            direction, normal, scale, span, rise, lateral);
        StadiumEdgeCoordinate localZ = new(z, basis.Zx, basis.Zy, basis.Zz,
            direction, normal, scale, span, rise, lateral);
        Signed192 weight = cone ? Signed192.NarrowProven(MultiplySigned192(h, h)) : Signed192.Signed(1);
        StadiumQuadratic q = default;
        q.AddSquare(localX.Start, localX.Radical, localX.Slope, k, weight);
        q.AddSquare(localZ.Start, localZ.Radical, localZ.Slope, k, weight);
        if (cone)
            q.AddSquare(SubtractSigned320(localY.Start, halfHeight), localY.Radical, localY.Slope, k, Negate(rr));
        else
        {
            Signed320 denominator = MultiplySigned192(scale, basis.Denominator);
            q.SubtractRadiusBound(MultiplySigned832(Signed832.ExtendValue(
                MultiplySigned320(denominator, denominator)), rr), false);
        }
        return q.IsNegative(k, lower, upper);
    }

    private readonly struct StadiumEdgeCoordinate
    {
        internal readonly Signed320 Start, Radical, Slope;

        internal StadiumEdgeCoordinate(Signed192 origin, Signed192 x, Signed192 y, Signed192 z,
            Vector2d direction, Vector2d normal, Signed192 scale, Signed192 span, Signed192 rise, Signed192 lateral)
        {
            Signed192 basePoint = AddSigned192(origin, Signed192.NarrowProven(MultiplySigned192(y, rise)));
            Signed320 half = MultiplySigned192(span, StadiumDot(direction, x, z));
            Start = SubtractSigned320(MultiplySigned192(basePoint, scale), half);
            Slope = AddSigned320(half, half);
            Radical = MultiplySigned192(lateral, StadiumDot(normal, x, z));
        }
    }

    // For normalized frames D < 2^66, k < 2^66 and full-domain raw inputs,
    // the scaled edge coordinates are below 2^234, radical coefficients
    // below 2^197. Weighted squared sums stay below 2^600. Face clip
    // components stay below 2^336. Substitution at either endpoint or at
    // the quadratic vertex and the final sign squares fit StrictFieldWords.
    private struct StadiumQuadratic
    {
        private Signed832 _a0, _a1, _a2, _b0, _b1;

        internal void AddSquare(Signed320 start, Signed320 radical, Signed320 slope,
            Signed192 k, Signed192 weight)
        {
            Signed576 constant = AddSigned576(MultiplySigned320(start, start),
                MultiplySigned576(MultiplySigned320(radical, radical), k));
            _a0 = AddSigned832(_a0, MultiplySigned832(Signed832.ExtendValue(constant), weight));
            _a1 = AddSigned832(_a1, MultiplySigned832(Signed832.ExtendValue(
                MultiplySigned320(start, slope)), Double(weight)));
            _a2 = AddSigned832(_a2, MultiplySigned832(Signed832.ExtendValue(
                MultiplySigned320(slope, slope)), weight));
            _b0 = AddSigned832(_b0, MultiplySigned832(Signed832.ExtendValue(
                MultiplySigned320(start, radical)), Double(weight)));
            _b1 = AddSigned832(_b1, MultiplySigned832(Signed832.ExtendValue(
                MultiplySigned320(slope, radical)), Double(weight)));
        }

        internal void SubtractRadiusBound(Signed832 bound, bool cone)
        {
            _a0 = SubtractSigned832(_a0, bound);
            if (cone)
            {
                _a1 = AddSigned832(_a1, TwiceStrictDiskValue(bound));
                _a2 = SubtractSigned832(_a2, bound);
            }
        }

        internal readonly bool IsNegative(Signed192 k, StrictFieldBound lower, StrictFieldBound upper) =>
            HasNegativeStrictFieldQuadratic(_a0, _a1, _a2, _b0, _b1, k, lower, upper);
    }
}
