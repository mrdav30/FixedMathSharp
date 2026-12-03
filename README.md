# FixedMathSharp

![FixedMathSharp icon](icon.png)

[![Build](https://github.com/mrdav30/FixedMathSharp/actions/workflows/build-and-test.yml/badge.svg)](https://github.com/mrdav30/FixedMathSharp/actions/workflows/build-and-test.yml)
[![Coverage](https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fmrdav30.github.io%2FFixedMathSharp%2Fcoverage%2FSummary.json&query=%24.summary.branchcoverage&suffix=%25&label=coverage&color=brightgreen)](https://mrdav30.github.io/FixedMathSharp/coverage/)
[![NuGet](https://img.shields.io/nuget/v/FixedMathSharp.svg)](https://www.nuget.org/packages/FixedMathSharp)
[![License](https://img.shields.io/github/license/mrdav30/FixedMathSharp.svg)](LICENSE)
[![API](https://img.shields.io/badge/docs-API-f4511e)](https://mrdav30.github.io/FixedMathSharp/)
[![Discord](https://img.shields.io/badge/discord-join%20community-5865F2?logo=discord&logoColor=white)](https://discord.gg/mhwK2QFNBA)

FixedMathSharp is an engine-agnostic Q32.32 math library for .NET games,
lockstep simulations, procedural generation, and replays. Use integer-backed
scalars, vectors, rotations, transforms, geometry, and seeded random streams
when the same inputs must produce the same result.

## Get started

```bash
dotnet add package FixedMathSharp
```

```csharp
using FixedMathSharp;

Fixed64 tick = Fixed64.One / 60;
Vector3d velocity = new(6, 0, 2);
Vector3d displacement = velocity * tick;
```

## Pick a package

| Package                                                                                                                                                                           | Use it for                                               |
| --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------- |
| [FixedMathSharp](https://www.nuget.org/packages/FixedMathSharp)                                                                                                                   | Core math with MemoryPack support                        |
| [FixedMathSharp.Lean](https://www.nuget.org/packages/FixedMathSharp.Lean)                                                                                                         | The same math API without a direct MemoryPack dependency |
| [FixedMathSharp.Chronicler](https://www.nuget.org/packages/FixedMathSharp.Chronicler) and [Lean](https://www.nuget.org/packages/FixedMathSharp.Chronicler.Lean)                   | Record hashes and exact simulation-time conversions      |
| [FixedMathSharp.FluentAssertions](https://www.nuget.org/packages/FixedMathSharp.FluentAssertions) and [Lean](https://www.nuget.org/packages/FixedMathSharp.FluentAssertions.Lean) | Assertions for fixed-point tests                         |

Packages target .NET Standard 2.1 and .NET 10. Unity users can install
[FixedMathSharp-Unity](https://github.com/mrdav30/FixedMathSharp-Unity).

## Learn more

- [Getting started](https://mrdav30.github.io/FixedMathSharp/guides/getting-started.html)
- [Guides](https://mrdav30.github.io/FixedMathSharp/guides/index.html)
- [API reference](https://mrdav30.github.io/FixedMathSharp/api/FixedMathSharp.html)
- [Migration guide](docs/MIGRATION.md)
- [Contributing](CONTRIBUTING.md) and
  [benchmarks](tests/FixedMathSharp.Benchmarks/README.md)

See [Support](.github/SUPPORT.md), [Security](SECURITY.md), and the
[Code of Conduct](CODE_OF_CONDUCT.md). FixedMathSharp uses the
[MIT License](LICENSE). See [NOTICE](NOTICE) for branding and redistribution
terms.
