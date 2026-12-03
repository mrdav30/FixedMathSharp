# Fixed-point hashes and timing

Hash fixed-point state for replay and lockstep checks, or convert time intervals
between FixedMathSharp and Chronicler without rounding.

## Install

| Profile  | .NET CLI                                            |
| -------- | --------------------------------------------------- |
| Standard | `dotnet add package FixedMathSharp.Chronicler`      |
| Lean     | `dotnet add package FixedMathSharp.Chronicler.Lean` |

Match the companion profile to the core math package you use. Both variants
target .NET Standard 2.1 and .NET 10.

## Record hashes

```csharp
using Chronicler.Hashing;
using FixedMathSharp;
using FixedMathSharp.Chronicler;

var writer = new ChronicleHashWriter();
writer.WriteVector3d(new Vector3d(10, 2, -4));
ChronicleHash hash = writer.ToHash();
```

## Exact simulation-time conversions

Use `FixedChronicleTime` to widen fixed-point seconds, narrow a duration that
fits in `Fixed64`, or count complete fixed steps. Subtract timestamps before
narrowing the resulting duration.

- [Hashing and timing guide](https://mrdav30.github.io/FixedMathSharp/guides/chronicler.html)
- [Companion API reference](https://mrdav30.github.io/FixedMathSharp/api/FixedMathSharp.Chronicler.html)
- [Migration guide](https://github.com/mrdav30/FixedMathSharp/blob/main/docs/MIGRATION.md)
- [MIT License](https://github.com/mrdav30/FixedMathSharp/blob/main/LICENSE)
