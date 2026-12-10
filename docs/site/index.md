---
title: Home
description: Guides and API reference for deterministic Q32.32 math, transforms, random streams, and geometry.
---

<div class="fms-hero">
  <p class="fms-kicker">DETERMINISTIC Q32.32 MATH FOR .NET</p>
  <h1>Build simulations that agree.</h1>
  <p>FixedMathSharp brings scalar math, vectors, rotations, transforms, random
  streams, and computational geometry together under one explicit fixed-point
  model.</p>
  <div class="fms-actions">
    <a class="btn btn-primary" href="xref:FixedMathSharp">Browse the API</a>
    <a class="btn btn-outline-secondary" href="guides/getting-started.md">Get started</a>
  </div>
</div>

## Choose your path

<div class="fms-card-grid">
  <div class="fms-card">
    <h3><a href="xref:FixedMathSharp.Fixed64">Fixed-point math</a></h3>
    <p>Start with <code>Fixed64</code>, scalar algorithms, vectors, quaternions,
    matrices, and <code>FixedTransform</code>.</p>
  </div>
  <div class="fms-card">
    <h3><a href="xref:FixedMathSharp.Geometry">Geometry</a></h3>
    <p>Explore bounds, rays, segments, triangles, oriented boxes, anchors, and
    full-domain spatial queries.</p>
  </div>
  <div class="fms-card">
    <h3><a href="https://github.com/mrdav30/FixedMathSharp-Unity">Unity packages</a></h3>
    <p>Use the maintained Unity host for UPM packages, engine interop, samples,
    and the Burst-oriented Lean variant.</p>
  </div>
</div>

## Guides

- [Get started](guides/getting-started.md) with package choice and a first
  calculation.
- [Understand Fixed64](guides/fixed64-representation.md): range, precision,
  rounding, and conversions.
- [Keep full-domain arithmetic](guides/full-domain-wide-arithmetic.md) correct
  through wide intermediates.
- [Use coordinate conventions](guides/coordinate-conventions.md) across vectors,
  matrices, and host adapters.
- [Choose geometry queries](guides/bounds-and-geometry.md) and read the
  [finite-shape contact guarantees](guides/finite-shape-contacts.md).
- [Format diagnostic values](guides/diagnostics-formatting.md) separately from
  persisted state.

## Package family

FixedMathSharp packages target .NET Standard 2.1 and .NET 10. Match the
Chronicler and FluentAssertions companion packages to your core profile.

<div class="fms-package-table">

| Packages                                                                                                                                                                                                         | Use them for                             |
| ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------- |
| [FixedMathSharp](https://www.nuget.org/packages/FixedMathSharp)<br>[FixedMathSharp.Lean](https://www.nuget.org/packages/FixedMathSharp.Lean)                                                                     | Fixed-point math and geometry            |
| [FixedMathSharp.Chronicler](https://www.nuget.org/packages/FixedMathSharp.Chronicler)<br>[FixedMathSharp.Chronicler.Lean](https://www.nuget.org/packages/FixedMathSharp.Chronicler.Lean)                         | Record hashes and exact time conversions |
| [FixedMathSharp.FluentAssertions](https://www.nuget.org/packages/FixedMathSharp.FluentAssertions)<br>[FixedMathSharp.FluentAssertions.Lean](https://www.nuget.org/packages/FixedMathSharp.FluentAssertions.Lean) | Assertions for fixed-point tests         |

</div>

Standard includes MemoryPack support. Lean provides the same math API without a
direct MemoryPack dependency.

## Join the community

Ask questions, share what you’re building, and talk with other LSF developers.

<p class="mb-4">
  <a class="btn btn-outline-secondary fms-discord-button" href="https://discord.gg/mhwK2QFNBA"><i class="bi bi-discord me-2" aria-hidden="true"></i>Join us on Discord</a>
</p>

## Part of the LSF ecosystem

FixedMathSharp provides deterministic math for libraries, games, simulations,
and tools throughout the Lockstep Simulation Framework ecosystem:

- [Chronicler](https://github.com/mrdav30/Chronicler)
- [SwiftCollections](https://github.com/mrdav30/SwiftCollections)
- [GridForge](https://github.com/mrdav30/GridForge)
- [Gravitas](https://github.com/mrdav30/Gravitas)
- [Trailblazer](https://github.com/mrdav30/Trailblazer)

## Resources

- [Chronicler companion API](xref:FixedMathSharp.Chronicler) — exact time
  conversions and deterministic record-hash extensions.
- [Behavioral guides](guides/index.md)
- [Source, issues, and releases](https://github.com/mrdav30/FixedMathSharp)
- [Core test-suite coverage report](https://mrdav30.github.io/FixedMathSharp/coverage/)
- [Migration guide](https://github.com/mrdav30/FixedMathSharp/blob/main/docs/MIGRATION.md)
- [Chronicler companion: record hashes and exact time conversions](guides/chronicler.md)

The API reference is generated from the library's source XML documentation. The
guides explain cross-cutting behavior such as Q32.32 representation, overflow,
coordinate conventions, and full-domain arithmetic.
