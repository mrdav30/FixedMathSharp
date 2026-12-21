using System;
using System.Reflection;
using Xunit;

namespace FixedMathSharp.Tests;

public sealed class StaticValueTests
{
    [Theory]
    [InlineData(typeof(Fixed3x3), nameof(Fixed3x3.Identity), nameof(Fixed3x3.Zero))]
    [InlineData(typeof(Fixed4x4), nameof(Fixed4x4.Identity), nameof(Fixed4x4.Zero))]
    [InlineData(typeof(FixedRange), nameof(FixedRange.MinRange), nameof(FixedRange.MaxRange))]
    public void StaticValues_AreReadOnlyPropertiesWithoutStaticStorage(Type type, string first, string second)
    {
        const BindingFlags flags = BindingFlags.Public | BindingFlags.Static;
        foreach (string name in new[] { first, second })
        {
            var property = type.GetProperty(name, flags);
            Assert.NotNull(property);
            Assert.Equal(type, property.PropertyType);
            Assert.False(property.CanWrite);
        }

        // A cached value, including an auto-property backing field, can pull
        // MemoryPack formatter registration into a Burst job (BC1021).
        Assert.DoesNotContain(type.GetFields(flags | BindingFlags.NonPublic), field => field.FieldType == type);
    }

    [Fact]
    public void Fixed3x3_ChangedCopiesLeaveIdentityAndZeroIntact()
    {
        var identity = Fixed3x3.Identity;
        var zero = Fixed3x3.Zero;
        identity.M12 = Fixed64.One;
        zero.M23 = Fixed64.One;

        Assert.Equal(new Fixed3x3 { M11 = Fixed64.One, M22 = Fixed64.One, M33 = Fixed64.One }, Fixed3x3.Identity);
        Assert.Equal(default(Fixed3x3), Fixed3x3.Zero);
        Assert.Equal(identity, Fixed3x3.Identity * identity);
        Assert.Equal(identity, identity * Fixed3x3.Identity);
        Assert.Equal(Fixed64.One, zero.M23);
    }

    [Fact]
    public void Fixed4x4_ChangedCopiesLeaveIdentityAndZeroIntact()
    {
        var identity = Fixed4x4.Identity;
        var zero = Fixed4x4.Zero;
        identity.M41 = Fixed64.One;
        zero.M34 = Fixed64.One;

        Assert.Equal(Fixed64.Zero, Fixed4x4.Identity.M41);
        Assert.Equal(default(Fixed4x4), Fixed4x4.Zero);
        Assert.Equal(identity, Fixed4x4.Identity * identity);
        Assert.Equal(identity, identity * Fixed4x4.Identity);
        Assert.Equal(Fixed64.One, zero.M34);
    }

    [Fact]
    public void FixedRange_ChangedCopiesLeaveBothExtremaIntact()
    {
        var min = FixedRange.MinRange;
        var max = FixedRange.MaxRange;
        min.Max = Fixed64.Zero;
        max.Min = Fixed64.Zero;

        Assert.True(min.Min < min.Max);
        Assert.True(max.Min < max.Max);
        Assert.Equal(long.MinValue, FixedRange.MinRange.Max.m_rawValue);
        Assert.Equal(long.MaxValue, FixedRange.MaxRange.Min.m_rawValue);
    }
}
