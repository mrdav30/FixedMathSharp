#if !FIXEDMATHSHARP_DISABLE_MEMORYPACK
using System;
using System.Collections.Generic;
using System.Linq;
using Chronicler;
using Chronicler.Serialization;
using MemoryPack;
using MemoryPack.Formatters;

namespace FixedMathSharp.Tests.NativeAot;

internal static partial class Program
{
    private static void CheckMemoryPack(bool save)
    {
        // Frozen with MemoryPack 1.21.4 before the static fields became properties.
        const string curve = "AgADAAAAAAAAAPb///8AAAAAnP///wAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAKAAAAAAAAAGQAAAAAAAAAAAAAAAAAAAAAAAAA";
        const string matrix = "AAAAAAEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAEAAAA=";
        const string scalar = "AQAAAAAAAIA=";
        const string values = "AQEBAQAAAP7///8BAAAAdhwAAAADAAAAAAAAACoAAAD/////////f///////////";
        const string empty = "AQEBAQAAAP7///8BAAAAdgQAAAAAAAAA";

        MemoryPackFormatterProvider.Register<FixedCurve>();
        MemoryPackFormatterProvider.Register(new ArrayFormatter<FixedCurveKey>());
        MemoryPackFormatterProvider.Register(new ListFormatter<Fixed64>());
        MemoryPackFormatterProvider.Register(new ArrayFormatter<Fixed64>());

        static Fixed64[] Values() => [(Fixed64)42, Fixed64.MaxValue, Fixed64.FromRaw(-1)];
        if (save)
        {
            CheckBytes(MemoryPackSerializer.Serialize(CreateCurve()), curve, nameof(FixedCurve));
            CheckBytes(MemoryPackSerializer.Serialize(Fixed4x4.Identity), matrix, nameof(Fixed4x4));
            CheckBytes(MemoryPackSerializer.Serialize(Fixed64.FromRaw(long.MinValue + 1)), scalar, nameof(Fixed64));
            Save<List<Fixed64>>([.. Values()], values);
            Save<List<Fixed64>>([], empty);
            Save(Values(), values);
            return;
        }

        var restored = MemoryPackSerializer.Deserialize<FixedCurve>(Convert.FromBase64String(curve));
        if (restored != CreateCurve() || restored.Evaluate((Fixed64)5) != (Fixed64)50)
            throw new InvalidOperationException("Curve keys or interpolation changed.");
        if (MemoryPackSerializer.Deserialize<Fixed4x4>(Convert.FromBase64String(matrix)) != Fixed4x4.Identity ||
            MemoryPackSerializer.Deserialize<Fixed64>(Convert.FromBase64String(scalar)).m_rawValue != long.MinValue + 1)
            throw new InvalidOperationException("Matrix or scalar restore changed.");

        if (!Restore<Fixed64[]>(values).SequenceEqual(Values()) ||
            !Restore<List<Fixed64>>(values).SequenceEqual(Values()) ||
            Restore<List<Fixed64>>(empty).Count != 0)
            throw new InvalidOperationException("Chronicler collection restore changed.");
    }

    private static FixedCurve CreateCurve() =>
        new(new FixedCurveKey(-10, -100), new FixedCurveKey(0, 0), new FixedCurveKey(10, 100));

    private static void CheckBytes(byte[] bytes, string expected, string name)
    {
        if (Convert.ToBase64String(bytes) != expected)
            throw new InvalidOperationException($"MemoryPack bytes changed for {name}.");
    }

    private static void Save<T>(T value, string expected) =>
        CheckBytes(MemoryPackRecordSerializer.Serialize(new Record<T> { Value = value }), expected, typeof(T).Name);

    private static T Restore<T>(string fixture)
    {
        var record = new Record<T>();
        MemoryPackRecordSerializer.Populate(record, Convert.FromBase64String(fixture));
        return record.Value;
    }

    private sealed class Record<T> : IRecordable
    {
        public T Value = default!;

        public void RecordData(IChronicler chronicler) => chronicler.LookValue(ref Value, "v");
    }
}
#endif
