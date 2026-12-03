# FixedMathSharp

FixedMathSharp is engine-agnostic Q32.32 math for .NET games, lockstep
simulations, and replays. Use its fixed-point scalars, vectors, rotations,
transforms, geometry, and seeded random streams for reproducible calculations.

## Install

| Profile  | .NET CLI                                 |
| -------- | ---------------------------------------- |
| Standard | `dotnet add package FixedMathSharp`      |
| Lean     | `dotnet add package FixedMathSharp.Lean` |

Lean provides the same math API without a direct MemoryPack dependency. Both
variants target .NET Standard 2.1 and .NET 10. For Unity, use
[FixedMathSharp-Unity](https://github.com/mrdav30/FixedMathSharp-Unity).

## Example

```csharp
using FixedMathSharp;

Fixed64 tick = Fixed64.One / 60;
Vector3d velocity = new(6, 0, 2);
Vector3d displacement = velocity * tick;
```

## Learn more

- [Getting started](https://mrdav30.github.io/FixedMathSharp/guides/getting-started.html)
- [Guides](https://mrdav30.github.io/FixedMathSharp/guides/index.html)
- [API reference](https://mrdav30.github.io/FixedMathSharp/api/FixedMathSharp.html)
- [Migration guide](https://github.com/mrdav30/FixedMathSharp/blob/main/docs/MIGRATION.md)
- [MIT License](https://github.com/mrdav30/FixedMathSharp/blob/main/LICENSE)
