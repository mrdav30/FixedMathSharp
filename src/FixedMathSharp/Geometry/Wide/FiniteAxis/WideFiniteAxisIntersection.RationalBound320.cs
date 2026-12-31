//=======================================================================
// WideFiniteAxisIntersection.RationalBound320.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace FixedMathSharp.Geometry;

/// <content>
/// Carries a finite-axis parameter without rounding to a fixed-point fraction.
/// </content>
internal static partial class WideFiniteAxisIntersection
{
    /// <summary>A ratio of wide coefficients used for interval bounds and contact points.</summary>
    internal readonly struct RationalBound320
    {
        internal readonly Signed320 Numerator;
        internal readonly Signed320 Denominator;

        internal RationalBound320(Signed320 numerator, Signed320 denominator)
        {
            Numerator = numerator;
            Denominator = denominator;
        }
    }
}
