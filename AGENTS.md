# FixedMathSharp Agent Instructions

## Purpose

FixedMathSharp is a high-performance, engine-agnostic, deterministic fixed-point
math library for .NET simulations, games, tooling, procedural generation,
replays, and lockstep-style systems. The library centers on `Fixed64`
([`src/FixedMathSharp/Numerics/Scalars/Fixed64.cs`](src/FixedMathSharp/Numerics/Scalars/Fixed64.cs))
with Q32.32 representation (`SHIFT_AMOUNT_I = 32` in
[`src/FixedMathSharp/Core/FixedMath.cs`](src/FixedMathSharp/Core/FixedMath.cs)).

FixedMathSharp is engine-neutral. Treat engine conventions as adapter concerns,
not as source of truth for the core package. When a convention, algorithm, data
layout, or API shape resembles Unity, XNA, MonoGame, or another engine, verify
that it is optimal for FixedMathSharp's goals before extending it.

Priorities:

1. Preserve deterministic behavior across supported platforms and target
   frameworks.
2. Prefer the fastest, lowest-allocation, lowest-complexity solution that is
   still correct and explainable.
3. Keep the core runtime engine-agnostic; engine-specific conversions belong in
   adapter packages or docs.
4. Use benchmarks to guide hot-path redesigns and to demonstrate why the library
   is worth using.
5. Avoid band-aid compatibility layers when a clean deterministic design is the
   right move.

## Start Here

Read these in order before making non-trivial changes:

1. [`README.md`](README.md) for package orientation and supported packages.
2. [`FixedMathSharp.slnx`](FixedMathSharp.slnx) and the project files for the
   area being changed. The solution includes the core, Chronicler, and
   FluentAssertions packages plus core tests, Chronicler tests, benchmarks and a
   NativeAOT consumer.
3. The relevant package under [`src`](src). Core math changes begin under
   [`src/FixedMathSharp`](src/FixedMathSharp).
4. The matching test file under
   [`tests/FixedMathSharp.Tests`](tests/FixedMathSharp.Tests) or
   [`tests/FixedMathSharp.Chronicler.Tests`](tests/FixedMathSharp.Chronicler.Tests).
5. [`docs/benchmarking.md`](docs/benchmarking.md) before changing measured hot
   paths or adding benchmark cases.
6. [`docs/complexity-exceptions.md`](docs/complexity-exceptions.md) before
   refactoring high-complexity deterministic hot paths only to satisfy a metric.
7. Feature plans under [`docs/feature-work`](docs/feature-work) when the task is
   part of an active design thread.

## Source Of Truth

When code, README text, generated docs, and benchmark scaffolding disagree,
prefer source, project files, tests, and workflows. Keep documentation aligned
with the implemented package behavior.

Keep these aligned whenever behavior, public API, package shape, performance
claims, serialization layout, or developer workflow changes:

- [`README.md`](README.md)
- [`AGENTS.md`](AGENTS.md)
- [`docs/site`](docs/site), with [`docs/site/guides`](docs/site/guides) as the
  source for conceptual documentation
- [`tests/FixedMathSharp.Tests`](tests/FixedMathSharp.Tests)
- [`tests/FixedMathSharp.Chronicler.Tests`](tests/FixedMathSharp.Chronicler.Tests)
- [`tests/FixedMathSharp.Benchmarks`](tests/FixedMathSharp.Benchmarks)
- [`.github/workflows`](.github/workflows)

Keep guide links relative with their `.md` extensions or use DocFX xrefs. The
GitHub Wiki is disabled; guides and the API reference publish together through
DocFX. Do not add wiki copies or synchronization workflows. Treat
`docs/site/index.md`, `docs/site/toc.yml`, DocFX configuration, templates, and
overwrite files as authored source. Never hand-edit or commit `docs/site/obj`;
DocFX regenerates that tree.

Keep guides and the complexity exception register evergreen. Put dated
validation summaries, capture paths and implementation history in feature-work
records. The complexity register must explain its rationale and invariants on
its own, without artifact references or links to feature-work or other
libraries' documentation.

## Repository Map

| Path                                                                             | Purpose                                                   | Notes                                                                                                                                                                                                                                             |
| -------------------------------------------------------------------------------- | --------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`src/FixedMathSharp`](src/FixedMathSharp)                                       | Main math library                                         | Multi-targets `netstandard2.1` and `net10.0`.                                                                                                                                                                                                     |
| [`src/FixedMathSharp/Numerics/Scalars`](src/FixedMathSharp/Numerics/Scalars)     | `Fixed64` and scalar helpers                              | Preserve guarded overflow and deterministic rounding.                                                                                                                                                                                             |
| [`src/FixedMathSharp/Core`](src/FixedMathSharp/Core)                             | Shared fixed math and trigonometry algorithms             | Hot deterministic backbone. Measure before redesigning.                                                                                                                                                                                           |
| [`src/FixedMathSharp/Numerics/Vectors`](src/FixedMathSharp/Numerics/Vectors)     | `Vector2d`, `Vector3d`, `Vector4d`, and vector extensions | Watch coordinate-convention assumptions.                                                                                                                                                                                                          |
| [`src/FixedMathSharp/Numerics/Rotations`](src/FixedMathSharp/Numerics/Rotations) | `FixedQuaternion` and rotation helpers                    | High-risk for convention, normalization, and determinism changes.                                                                                                                                                                                 |
| [`src/FixedMathSharp/Numerics/Matrices`](src/FixedMathSharp/Numerics/Matrices)   | `Fixed3x3`, `Fixed4x4`, and matrix extensions             | Keep transform storage and basis semantics explicit.                                                                                                                                                                                              |
| [`src/FixedMathSharp/Numerics/Wide`](src/FixedMathSharp/Numerics/Wide)           | Internal fixed-width arithmetic and normalization         | Own representation mechanics shared by exact numeric and geometry operations.                                                                                                                                                                     |
| [`src/FixedMathSharp/Geometry`](src/FixedMathSharp/Geometry)                     | Bounds and primitive geometry                             | Public anchors and bounds live in `Anchors` and `Bounds`; rays, relations, segments, and triangles are grouped under `Primitives`; exact internal algorithms are grouped under `Wide` by common, convex, finite-axis, and oriented-box ownership. |
| [`src/FixedMathSharp.FluentAssertions`](src/FixedMathSharp.FluentAssertions)     | Test assertion helpers package                            | Keep helpers aligned with core API semantics.                                                                                                                                                                                                     |
| [`src/FixedMathSharp.Chronicler`](src/FixedMathSharp.Chronicler)                 | Chronicler record-hash extensions                         | Field order is a replay/hash compatibility contract.                                                                                                                                                                                              |
| [`tests/FixedMathSharp.Tests`](tests/FixedMathSharp.Tests)                       | xUnit v3 test project                                     | Add focused deterministic, edge-case, serialization, and regression coverage.                                                                                                                                                                     |
| [`tests/FixedMathSharp.Chronicler.Tests`](tests/FixedMathSharp.Chronicler.Tests) | Chronicler extension tests                                | Keep standard and Lean package graphs aligned and verify explicit hash ordering.                                                                                                                                                                  |
| [`tests/FixedMathSharp.Benchmarks`](tests/FixedMathSharp.Benchmarks)             | BenchmarkDotNet project                                   | Experimental performance lab and showcase for hot-path wins.                                                                                                                                                                                      |
| [`docs/feature-work`](docs/feature-work)                                         | Active and completed implementation plans                 | Use for multi-step design and optimization efforts.                                                                                                                                                                                               |
| [`docs/site/guides`](docs/site/guides)                                           | Deeper package documentation                              | Add focused pages when README would become crowded.                                                                                                                                                                                               |

Ignore generated output when reviewing structure:

- `bin/`
- `obj/`
- `TestResults/`
- `artifacts/`
- `BenchmarkDotNet.Artifacts/`
- `.vs/`

## Determinism Rules

Any change that affects rounding, overflow, iteration order, equality,
normalization, transforms, serialization layout, random streams, or benchmarked
hot paths is high risk.

Always prefer:

- `Fixed64`, `Vector2d`, `Vector3d`, `Vector4d`, and `FixedQuaternion` over
  `float`, `double`, and `System.Numerics` in deterministic runtime logic.
- Explicit, stable ordering when iterating collections, bounds, query results,
  or generated data.
- Deterministic seeds and reproducible fixtures for random-dependent behavior.
- `Fixed64` constants (`Fixed64.Zero`, `Fixed64.One`, `Fixed64.Pi`) over
  primitive literals in math-heavy code.
- Source-level explanations and tests for numerical thresholds, saturation, and
  approximation behavior.

Avoid:

- Ambient time, ambient randomness, process-global conventions, hidden engine
  state, or platform-specific floating-point shortcuts in deterministic paths.
- Silent clamping that hides an algorithmic flaw without tests explaining the
  invariant.
- Using Unity, XNA, or MonoGame naming as proof that a convention is right for
  core FixedMathSharp.

## Wide Math And .NET 10 Integer Helpers

- Use the smallest integer width that preserves the exact intermediate result.
  When 64 bits are insufficient, consider `Int128` for signed values or
  `UInt128` for nonnegative values before choosing `Signed192` or a wider
  representation. On .NET 10, use `Math.BigMul` directly for full-width 64-bit
  products.
- Prove the width of the entire calculation, including products, sums, sign
  changes, shifts, and rounding terms. A representable final `Fixed64` does not
  guarantee the intermediates fit. Check any input-dependent width bound before
  entering the narrower path and use the existing wider arithmetic when the
  check fails.
- Guard .NET 10-specific code with `NET10_0_OR_GREATER` and retain an exact
  `netstandard2.1` implementation. Build both targets and check that equivalent
  inputs give the same raw results, rounding, and overflow behavior, including
  at the width cutoff. Benchmark hot paths with representative inputs.
- Keep operation-specific guards and helpers with their caller. Put reusable
  integer mechanics in the existing
  [`Numerics/Wide`](src/FixedMathSharp/Numerics/Wide) owners when multiple
  production callers share the width and failure contract. Keep the range check
  with any shared operation that depends on it.

[`Fixed64.Multiply64To128`](src/FixedMathSharp/Numerics/Scalars/Fixed64.Arithmetic.cs)
shows a .NET 10 product with a portable implementation.
[`FixedBoundSphere.Transform`](src/FixedMathSharp/Geometry/Bounds/FixedBoundSphere.cs)
shows a guarded `Int128` calculation with a `Signed192` fallback.

## Performance And Benchmarking Bar

`ScaledRigidFrame3d` retains exact diagonal scale and separately rotated
placement for implemented geometry consumers. Keep scale outside the orthogonal
`WideRationalBasis3d`; transpose-as-inverse relies on that invariant. Exact
classification, feature admission and ranking precede final physical witness
rounding. Retain compact rigid arithmetic where the same map is proven, and
prove complete intermediate widths before widening an existing operation.

FixedMathSharp should not do something merely because engines or common math
libraries do it that way. Optimizations, new algorithms, and unusual data
layouts are welcome when they are deterministic, measurable, and maintainable.

For hot-path changes:

- Establish or update a BenchmarkDotNet baseline in
  [`tests/FixedMathSharp.Benchmarks`](tests/FixedMathSharp.Benchmarks) before
  broad optimization work.
- Compare against the current implementation and, when useful, against a simple
  reference implementation that proves correctness.
- Capture allocation impact with `[MemoryDiagnoser]` unless there is a specific
  reason not to.
- Use deterministic fixtures and fixed seeds; benchmark setup must not depend on
  ambient randomness or previous benchmark cases.
- Prefer algorithmic wins, fewer branches, fewer allocations, better cache
  locality, and lower time complexity over micro-optimizations that make the
  code fragile.
- Do not accept a faster result that weakens determinism, public semantics, or
  serialization compatibility.

Canonical benchmark workflow and evidence rules live in
[`docs/benchmarking.md`](docs/benchmarking.md). The required build and
smoke-check shape is:

```bash
dotnet build tests/FixedMathSharp.Benchmarks/FixedMathSharp.Benchmarks.csproj -c Release -f net10.0
dotnet tests/FixedMathSharp.Benchmarks/bin/Release/net10.0/FixedMathSharp.Benchmarks.dll list
dotnet tests/FixedMathSharp.Benchmarks/bin/Release/net10.0/FixedMathSharp.Benchmarks.dll all -j Short
```

Use short out-of-process runs for broad smoke checks. Reserve `-i` in-process
runs for narrow filtered diagnostics, because broad in-process benchmark batches
can surface BenchmarkDotNet harness instability that is not a runtime defect.
Treat full `Release` benchmark runs and exported BenchmarkDotNet artifacts as
the evidence for performance claims.

## Experimental Design And Evidence Bar

FixedMathSharp does not copy another library or engine merely because its
approach is familiar. Investigate engine-shaped code against this package's
determinism, performance, maintainability, and correctness goals before
preserving or extending it.

Accept novel approaches when they:

- preserve deterministic replay for the same inputs.
- have clear invariants, units, ordering rules, and failure modes.
- improve or preserve time complexity and allocation behavior.
- are covered by focused tests and benchmarked when they touch hot paths.
- keep engine-specific assumptions outside the core package.

Reject clever changes that cannot be explained, tested, benchmarked, or made
deterministic.

## Code Conventions Specific To This Repo

C# 14 is the default language version; runtime projects override it to C# 11 for
`netstandard2.1`. Tests and benchmarks use C# 14.

- Preserve public API shape unless the task explicitly requests API changes.
- Match existing style: regions, XML docs, explicit namespaces, no implicit
  usings in project files.
- Shared runtime code must remain compatible with both `netstandard2.1` and
  `net10.0`. Do not use APIs that are unavailable to `netstandard2.1` unless
  they are guarded, isolated to a compatible target, or intentionally placed in
  tooling/benchmark code.
- Keep operations allocation-light; many hot methods use `m_rawValue` and
  `[MethodImpl(MethodImplOptions.AggressiveInlining)]`.
- Put the type-level XML `<summary>` on the main declaration file. Secondary
  partial declaration files use `<content>` to describe that file's
  responsibility; do not repeat a `<summary>` that the SDK will ignore.
- Treat roughly 1,200 lines as a hard review warning, not a target or automatic
  split point. Keep one cohesive owner together when extraction would add
  forwarding or duplicate shared invariants; otherwise split by an independent
  reason to change. Avoid one-method or two-method partials that make navigation
  worse.
- `FixedMath` and fixed trigonometry code are shared algorithm backbones.
  Extension classes are thin forwarding wrappers, not alternate implementations.
- Public API ownership should stay intentional: `FixedMath` owns deterministic
  scalar algorithms, `Fixed64` owns Q32.32 representation/conversion/operators,
  vectors/quaternions/matrices own their domain operations, and extensions
  expose only curated receiver-shaped conveniences.
- Prefer return-by-value statics/operators plus explicit `*InPlace` methods for
  mutation. Do not reintroduce vector-result `out` helper shapes unless a
  measured design proves they are clearer and faster.
- Keep factories and convention-heavy APIs, such as Euler, look-at, projection,
  and transform construction, on the owning type rather than extension classes.
- Treat public `Fast*` helpers as expert APIs. Their XML docs must state the
  skipped checks or precision caveats, and runtime call sites should use them
  only after local benchmarks prove the invariant and speed win.
- Preserve saturating and guarded semantics in operators and math helpers.
- When touching bounds logic, maintain the explicit cross-type `Contains` and
  `Intersects` overloads among boxes, areas, spheres, frustums, planes, and
  rays; do not replace them with a generic abstraction unless a measured design
  proves it is faster and clearer.
- The core coordinate convention uses `+Z` forward. Engine-specific forward/back
  naming belongs at adapter boundaries.

### Gravitas Internal Friendship Boundary

FixedMathSharp intentionally grants `InternalsVisibleTo("Gravitas")`. This is a
one-way, release-coupled internal ABI, not a public extension mechanism or a
precedent for SwiftCollections, GridForge, Trailblazer, tests outside this
repository, or host adapters.

- FixedMathSharp owns reusable deterministic arithmetic, fixed-width wide
  mechanics, rounding, vectors, matrices, quaternions, and computational
  geometry whose contracts are meaningful without a physics engine.
- Gravitas owns rigid-body semantics and policy: contacts, mass and inertia
  interpretation, mobility, impulses, restitution, friction, solver
  accumulation, warm starts, and CCD response.
- Promote a private FixedMathSharp member to internal only for an existing
  Gravitas production use when the operation remains policy-neutral and its
  width, sign, rounding, overflow, and failure contract is tested here.
- Keep FixedMathSharp internals out of Gravitas public/protected signatures,
  serialization metadata, XML documentation, tests, benchmarks, and host APIs.

Changes to internals consumed by Gravitas are coordinated compatibility events
even when neither public surface changes. Validate both repositories through
their standard and Lean configurations at 100% reachable coverage, release
FixedMathSharp first, and then validate Gravitas against the exact released
package before releasing Gravitas.

## Serialization And Package Variants

Serialization compatibility is intentional.

- MemoryPack attributes on serializable structs, such as `[MemoryPackable]` and
  `[MemoryPackOrder]`, are the source of truth for MemoryPack layout.
- Tests should use MemoryPack-based roundtrips and `System.Text.Json` where
  appropriate.
- `Release` builds the standard package with MemoryPack support.
- `ReleaseLean` sets `FIXEDMATHSHARP_DISABLE_MEMORYPACK` and excludes
  `*.MemoryPack.cs` files to build `FixedMathSharp.Lean`.
- Do not add direct MemoryPack dependencies to code that must compile in Lean
  mode.

## Build, Test, And Coverage Workflows

[`global.json`](global.json) selects the .NET 10 SDK for
[`FixedMathSharp.slnx`](FixedMathSharp.slnx). Install the .NET 10 runtime as
well to execute the `net10.0` tests and benchmarks; the runtime packages target
`netstandard2.1` and `net10.0`.

Typical local workflow:

```bash
dotnet restore
dotnet build FixedMathSharp.slnx --configuration Debug --no-restore
dotnet test FixedMathSharp.slnx --configuration Debug
```

Release validation:

```bash
dotnet restore FixedMathSharp.slnx --property:Configuration=Release
dotnet test FixedMathSharp.slnx --configuration Release --no-restore
dotnet restore FixedMathSharp.slnx --property:Configuration=ReleaseLean
dotnet test FixedMathSharp.slnx --configuration ReleaseLean --no-restore
```

Coverage uses `tests/FixedMathSharp.Tests/coverlet.runsettings` and runs only
the core test project, measuring `FixedMathSharp` and
`FixedMathSharp.FluentAssertions`; the separate Chronicler test project still
runs but its assembly is outside this coverage scope. Require 100% reported
line, branch and executable-method coverage in Release and ReleaseLean. The
complexity exception register justifies complexity only and cannot waive a
coverage gap. Prove and remove unreachable branches rather than accepting
uncovered guards or adding exclusions. Run
`.assets/scripts/assert-full-coverage.ps1` against fresh results for each
configuration. Every Linux/Windows build/test lane enforces it through
[`.github/workflows/build-and-test.yml`](.github/workflows/build-and-test.yml).
After a successful `main` push, the coverage workflow enforces the same gate
before publishing the DocFX API site, conceptual guides, and coverage report as
one GitHub Pages artifact. The coverage workflow depends on the `build-and-test`
workflow name. DocFX builds with warnings treated as errors and validates
generated pages, local links, and assets before deployment.

Run the [NativeAOT checks](CONTRIBUTING.md#nativeaot-checks) in both profiles
for changes to math layout, serialization, the Chronicler bridge or
dependencies. Keep frozen loads separate from saves and review dependency
warnings separately from warnings owned by FixedMathSharp.

Runtime version selection is centralized in `Directory.Build.props`. Package
mode consumes GitVersion values when present and otherwise falls back to
`0.0.0`. Source mode uses `0.0.0-fms-local-lsf` with assembly/file version
`0.0.0.0`; it does not select a release version.

Build CI selects pinned sibling sources on develop pushes and PRs targeting
develop; main and other branches validate released packages. A develop -> main
PR uses package mode. Preserve explicit `UseLocalLsfStack` selection through
restore/build/test, serial source builds, source/package cache separation and
GitVersion's owning checkout path. Pass
`-p:DisableTransitiveProjectReferences=true` globally on every source-mode
restore/build/test command so inferred sibling references cannot lose explicit
assembly identities; CI sets it to false in package mode. See
[branch-specific CI dependencies](docs/releasing.md#branch-specific-ci-dependencies).

## Testing Patterns To Mirror

`FixedMathSharp.Chronicler.FixedChronicleTime` owns the exact bridge to
`Chronicler.Timing`, not the math core. Keep raw fractional bits, explicit
out-of-range rejection, and raw integer floor division for complete-step counts.
Subtract timestamps before narrowing durations. Coordinated development uses
`UseLocalLsfStack=true` with the Chronicler sibling checkout; see
[`CONTRIBUTING.md`](CONTRIBUTING.md#coordinated-source-development). The local
`0.0.0-chronicler-local-lsf` Chronicler/shim/diagnostics identities must agree
across core, companion, and test references. Reuse the centralized values in
`Directory.Build.props`; they coordinate source builds, not release decisions.
Hash extensions target `Chronicler.Hashing`; their own namespace and field order
stay unchanged. The core Lean build also selects the sibling shim in local mode.

- Tests are xUnit v3 under
  [`tests/FixedMathSharp.Tests`](tests/FixedMathSharp.Tests) and
  [`tests/FixedMathSharp.Chronicler.Tests`](tests/FixedMathSharp.Chronicler.Tests).
- Keep one feature area per test file, such as `Vector3d.Tests.cs` or
  `Geometry/Bounds/FixedBoundBox.Tests.cs`.
- Use helper assertions from
  [`tests/FixedMathSharp.Tests/Support/FixedMathTestHelper.cs`](tests/FixedMathSharp.Tests/Support/FixedMathTestHelper.cs)
  for tolerance and range checks instead of ad-hoc epsilon logic.
- Use `FixedMathTestHelper.MeasureWarmedAllocations(...)` for zero-allocation
  assertions. Direct allocation counters inside optimized test methods are not a
  reliable JIT boundary.
- Keep blocking GC enabled in the core and Chronicler test projects. Background
  GC can count discarded allocation-context space as allocated bytes on .NET 8;
  the setting makes exact allocation guards reliable without changing library or
  benchmark GC behavior. See
  [`FMS-Issue-019 RCA`](docs/feature-work/done/2026-09-21-allocation-counter-accounting.md).
- For deterministic RNG changes, validate same-seed reproducibility and
  bounds/argument exceptions like `DeterministicRandom.Tests.cs`.
- For serialization changes, update MemoryPack and JSON roundtrip tests.
- For performance-sensitive changes, pair correctness tests with benchmark
  coverage rather than relying on benchmark output alone.
  - For geometry changes, compare equivalent representations where supported
    (for example, a sphere and a zero-core capsule or a hull and an oriented
    box). Check classification, normals, depths and all retained anchors,
    including reversed inputs and transformed frames.
  - Verify that a reported minimum exit clears the complete shape, with touching
    at the boundary and separation beyond the documented rounding bound.
    Anchor-distance agreement alone does not prove clearance. Include
    containment, finite edges and corners, degenerate geometry and full-domain
    coordinates; execution coverage complements these geometric invariants.
- Cyclomatic complexity exceptions are documented in
  [`docs/complexity-exceptions.md`](docs/complexity-exceptions.md); update that
  register when touching methods above the review threshold instead of
  refactoring hot deterministic paths only to lower a metric.

## File layout and cleanup

- Give each namespace-level type or delegate its own file. Public/internal
  nested types belong in separate companion files while preserving containing
  types, serialized shapes, and CLR identities. Private nested helpers may stay
  with their owner.
- Authored C# files under `src` carry the existing filename/MIT license header.
  Test and benchmark files under `tests` do not carry license headers.
- Run the formatter and check commands in [CONTRIBUTING.md](CONTRIBUTING.md),
  excluding generated output. Do not stage, commit, push, publish, or update the
  live wiki unless explicitly authorized; preserve the user's review boundary.

## Agent Editing Guidance

- Make focused edits in the relevant numeric, geometry, serialization, test, or
  benchmark area.
- Prefer optimized, low time-complexity code. No band-aid solutions.
- Read the matching tests and benchmarks before changing hot-path behavior.
- If a docs or benchmark scaffold looks copied from another library, adapt it to
  FixedMathSharp instead of preserving irrelevant examples.
- Do not revert unrelated dirty files. Work with user changes and keep your diff
  scoped to the request.
- Use an independent subagent before every code-change handoff to the owner,
  including new files and coordinated sibling changes. Verify duplication,
  speculative code and retirement findings against actual callers before
  simplifying.

## Shared Diagnostics Ownership

Use the independent `Chronicler.Diagnostics` package for diagnostic channels,
lazy logging handlers, and `ChronicleGuard` guards. It does not depend on
`Chronicler.Core`. Keep library-specific channels, formatters, and logger
facades in their owning library. `UseLocalLsfStack=true` selects the sibling
diagnostics project; standard and Lean builds use the same diagnostics package.
