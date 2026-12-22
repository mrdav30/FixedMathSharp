using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text.Json;
using System.Text.Json.Serialization;
using Chronicler.Hashing;
using FixedMathSharp.Chronicler;

namespace FixedMathSharp.Tests.NativeAot;

internal static partial class Program
{
    public static void Main(string[] args)
    {
        if (RuntimeFeature.IsDynamicCodeSupported || JsonSerializer.IsReflectionEnabledByDefault)
            throw new InvalidOperationException("Publish the native consumer with JSON reflection disabled.");

        switch (args[0])
        {
            case "math":
                CheckMath();
                break;
            case "save":
            case "load":
                CheckTransform(args[0] == "save");
                break;
#if !FIXEDMATHSHARP_DISABLE_MEMORYPACK
            case "binary-save":
            case "binary-load":
                CheckMemoryPack(args[0] == "binary-save");
                break;
#endif
            default:
                throw new ArgumentException("Unknown operation.");
        }

        Console.WriteLine($"NativeAOT {args[0]} passed.");
    }

    private static void CheckMath()
    {
        const long one = 1L << 32;
        if (Vector3d.Dot(new(7, 5, 7), new(5, 0, 1)).m_rawValue != 42 * one)
            throw new InvalidOperationException("Q32.32 dot product changed.");

        CheckLayout(Fixed3x3.Identity, [one, 0, 0, 0, one, 0, 0, 0, one]);
        CheckLayout(Fixed3x3.Zero, new long[9]);
        CheckLayout(Fixed4x4.Identity, [one, 0, 0, 0, 0, one, 0, 0, 0, 0, one, 0, 0, 0, 0, one]);
        CheckLayout(Fixed4x4.Zero, new long[16]);
        CheckLayout(FixedRange.MinRange, [long.MinValue, long.MinValue]);
        CheckLayout(FixedRange.MaxRange, [long.MaxValue, long.MaxValue]);

        // Identity and zero alone cannot detect swapped fields.
        static Fixed64 Raw(long bits) => Fixed64.FromRaw(bits);
        CheckLayout(new Fixed3x3(Raw(1), Raw(2), Raw(3), Raw(4), Raw(5), Raw(6), Raw(7), Raw(8), Raw(9)),
            [1, 2, 3, 4, 5, 6, 7, 8, 9]);
        CheckLayout(new Fixed4x4(
            Raw(1), Raw(2), Raw(3), Raw(4), Raw(5), Raw(6), Raw(7), Raw(8),
            Raw(9), Raw(10), Raw(11), Raw(12), Raw(13), Raw(14), Raw(15), Raw(16)),
            [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);
        CheckLayout(new FixedRange(Fixed64.MinValue, Fixed64.MaxValue), [long.MinValue, long.MaxValue]);

        // The nearest Q32.32 step to 1/30 is just over it. Only 29 complete steps fit.
        if (FixedChronicleTime.GetFrameCountForDuration(Fixed64.One, Fixed64.FromRaw(143165577)) != 29)
            throw new InvalidOperationException("Complete step count changed.");
    }

    private static void CheckLayout<T>(T value, ReadOnlySpan<long> expected) where T : unmanaged
    {
        if (!MemoryMarshal.AsBytes(new ReadOnlySpan<T>(in value)).SequenceEqual(MemoryMarshal.AsBytes(expected)))
            throw new InvalidOperationException($"Unexpected raw components for {typeof(T)}.");
    }

    private static void CheckTransform(bool save)
    {
        const string position = """{"X":{"m_rawValue":12884901888},"Y":{"m_rawValue":-17179869184},"Z":{"m_rawValue":21474836480}}""";
        var metadata = HostJson.Default.Vector3d;
        if (save)
        {
            if (JsonSerializer.Serialize(new Vector3d(3, -4, 5), metadata) != position)
                throw new InvalidOperationException("Position JSON changed.");
            return;
        }

        var restored = JsonSerializer.Deserialize(position, metadata);
        var parent = new FixedTransform(new Vector3d(1, 2, 3), FixedQuaternion.Identity, Vector3d.One);
        var transform = new FixedTransform(restored, FixedQuaternion.Identity, new Vector3d(2, 1, 4), parent);
        var writer = new ChronicleHashWriter();
        writer.WriteTransform(transform);
        // Frozen from the local position, rotation and scale written as ten raw Int64 values.
        if (writer.ToHash().ToString() != "896d80e001fa30c75abc572a5039961c")
            throw new InvalidOperationException("Restored local transform hash changed.");

        var point = new Vector3d(7, 5, 2);
        var world = transform.TransformPoint(point);
        if (world != new Vector3d(18, 3, 16) || !transform.TryInverseTransformPoint(world, out var local) || local != point)
            throw new InvalidOperationException("Composed transform or inverse changed.");

        transform.LocalScale = new Vector3d(2, 0, 4);
        if (transform.TryGetWorldToLocalMatrix(out var inverse) || inverse != Fixed4x4.Identity ||
            transform.TryInverseTransformPoint(world, out local) || local != default ||
            !transform.TryInverseTransformPointXZ(new Vector2d(18, 16), out var planar) || planar != new Vector2d(7, 2))
            throw new InvalidOperationException("Singular 3D or invertible XZ behavior changed.");
    }

    [JsonSerializable(typeof(Vector3d))]
    private partial class HostJson : JsonSerializerContext { }
}
