# Coordinate Convention Battle Plan

**2027-01-01 · Core and Unity work recorded through Phase 5.**
FixedMathSharp owns the outstanding Phase 7 review of the implemented
scope. Reuse the next [core validation](../releasing.md) for overlapping
checks and record the remaining convention, API and serialization results
here. Phase 6 stays deferred until a MonoGame consumer needs a concrete
conversion or package. That adapter work can proceed independently of
the next core release.

**Goal:** Make FixedMathSharp's coordinate and axis conventions explicit,
tested, and adapter-friendly without binding the core library to Unity,
MonoGame, Unreal, or any other engine.

**Architecture:** Keep the core math package canonical and engine-agnostic: `+X`
is right, `+Y` is up, and `+Z` is the library's default forward direction. Add
named convention helpers only where they remove ambiguity, and push
engine-specific transforms, storage rules, and package APIs into integration
packages and docs.

**Tech Stack:** `netstandard2.1` and `net10.0` runtime targets, xUnit,
`Fixed64`, `Vector2d`, `Vector3d`, `Vector4d`, `FixedQuaternion`, `Fixed3x3`,
`Fixed4x4`, FixedMathSharp-Unity adapter extensions.

---

## Context

`Vector3d.Forward` returns `(0, 0, 1)` and `Vector3d.Backward` returns
`(0, 0, -1)`. This orientation underpins `Vector3d.Direction`,
`FixedQuaternion.FromDirection`, `FixedQuaternion.LookRotation`,
`Fixed4x4.CreateLookAt`, `Fixed4x4.CreateWorld`, matrix axis extraction,
rays, planes and frustum tests. Convert between engine semantics and
the canonical basis at the adapter boundary.

## Risks To Avoid

- Do not flip `Vector3d.Forward` or `Vector3d.Backward` in core as a
  compatibility shortcut. That would silently change rotations, look matrices,
  rays, planes, bounds tests, and serialized intent.
- Do not add Unity, MonoGame, Unreal, or legacy XNA conditionals to the core
  package.
- Do not add a global mutable convention setting. Deterministic simulation
  should not depend on process-wide runtime state.
- Do not solve this only with comments. The convention needs tests and
  conversion APIs where ambiguity can affect behavior.
- Do not introduce allocations or high-complexity adapter paths in hot vector,
  quaternion, or matrix operations.

## Phase 1: Convention Inventory And Guardrail Tests

**Files:**

- Modify: `tests/FixedMathSharp.Tests/Numerics/Vectors/Vector3d.Tests.cs`
- Modify: `tests/FixedMathSharp.Tests/Numerics/Vectors/Vector2d.Tests.cs`
- Modify: `tests/FixedMathSharp.Tests/Numerics/Vectors/Vector4d.Tests.cs`
- Modify:
  `tests/FixedMathSharp.Tests/Numerics/Rotations/FixedQuaternion.Tests.cs`
- Modify: `tests/FixedMathSharp.Tests/Numerics/Matrices/Fixed4x4.Tests.cs`
- Review: `docs/feature-work/issue-tracker.md`

- [x] Add explicit tests that document the core 3D basis:
      `Vector3d.Right == (1, 0, 0)`, `Vector3d.Up == (0, 1, 0)`,
      `Vector3d.Forward == (0, 0, 1)`, and `Vector3d.Backward == (0, 0, -1)`.
- [x] Add cross-product orientation tests that state
      `Vector3d.Cross(Vector3d.Right, Vector3d.Up) == Vector3d.Forward`.
- [x] Add matrix basis tests that prove
      `Fixed4x4.Identity.Forward == Vector3d.Forward` and
      `Fixed4x4.CreateWorld(position, Vector3d.Forward, Vector3d.Up)` preserves
      the canonical axes.
- [x] Add quaternion tests that prove
      `FixedQuaternion.LookRotation(Vector3d.Forward)` is identity and
      `FixedQuaternion.FromDirection(Vector3d.Forward)` is identity.
- [x] Track direction-helper fixes separately. Phase 7 records their
      dispositions and the remaining validation.
- [x] Add 2D convention tests that distinguish `Vector2d.Forward == (0, 1)` from
      `Vector2d.ForwardDirection(Fixed64.Zero) == Vector2d.Right`.
- [x] Add `Vector4d` tests only for component-preserving conversion behavior,
      not forward/back semantics.

Verification:

```bash
dotnet test tests/FixedMathSharp.Tests/FixedMathSharp.Tests.csproj --configuration Debug --filter "FullyQualifiedName~Vector3dTests|FullyQualifiedName~Vector2dTests|FullyQualifiedName~Vector4dTests|FullyQualifiedName~FixedQuaternionTests|FullyQualifiedName~Fixed4x4Tests"
```

## Phase 2: Add Engine-Agnostic Convention Types

**Historical implementation.** Commit `6302ebf` introduced the two-value
`ForwardAxis` enum (`PositiveZ`, `NegativeZ`) and a stateless
`CoordinateConvention3d`. The presets provided canonical identity and Z
inversion, all six directions and conversions in both directions. Phase 4
replaced the enum. Use the current signed axes for new work.

The [convention tests](../../tests/FixedMathSharp.Tests/Numerics/CoordinateConventions/CoordinateConvention3d.Tests.cs)
retain the preset and round-trip cases.

Verification:

```bash
dotnet test tests/FixedMathSharp.Tests/FixedMathSharp.Tests.csproj --configuration Debug --filter "FullyQualifiedName~CoordinateConvention3dTests"
```

## Phase 3: Clarify Core Documentation And XML Comments

**Current documentation.** The [README](../../README.md) links to the
[guides index](../site/guides/index.md), which leads to the
[coordinate guide](../site/guides/coordinate-conventions.md). Use these
DocFX sources when reviewing API comments on vectors, quaternions and
matrices. The earlier wiki link in this phase has been retired.

- The 3D basis is `+X` right, `+Y` up and `+Z` forward.
- `Vector2d.Forward` is `+Y`. The polar helper `ForwardDirection(0)`
  returns `+X`. `Vector4d` carries components and homogeneous coordinates.
- Unity names `+Z` forward and MonoGame names `−Z` forward. The guide
  covers mapping directions and lists adapter checks for transforms,
  matrices, origins and units. Phase 5 records Unity verification.

Verification:

```bash
dotnet build FixedMathSharp.slnx --configuration Debug
```

## Phase 4: Generalize 3D Coordinate Convention Helpers

**Current implementation.** Commit `d3117d8` replaced the original enum
with [`Axis3d`](../../src/FixedMathSharp/Numerics/CoordinateConventions/Axis3d.cs).
[`CoordinateConvention3d`](../../src/FixedMathSharp/Numerics/CoordinateConventions/CoordinateConvention3d.cs)
takes three explicit signed axes. Its `ForwardAxis` property has type
`Axis3d`. Specifying the right axis preserves orientation choices that
forward and up alone cannot express.

| Preset | Right | Up | Forward |
| --- | --- | --- | --- |
| `Canonical` and `PositiveZForward` | +X | +Y | +Z |
| `NegativeZForward` | +X | +Y | −Z |
| `XForwardZUp` | +Y | +Z | +X |

The tests cover invalid and repeated axes, inversion, permutation,
round trips, equality and hashing. Conversion remains stateless and
limited to direction components. See the [adapter checklist](../site/guides/coordinate-conventions.md#adapter-checklist)
for the responsibilities of a consuming engine.

Verification:

```bash
dotnet test tests/FixedMathSharp.Tests/FixedMathSharp.Tests.csproj --configuration Debug --filter "FullyQualifiedName~CoordinateConvention3dTests"
dotnet build FixedMathSharp.slnx --configuration Debug
```

## Phase 5: Update Unity Adapter Semantics

**Historical Unity adapter files.** Paths below refer to the separate
FixedMathSharp-Unity project at the time of the recorded verification.

- Modify: `Build/Base/Runtime/Extensions/Vector3d.Extensions.cs`
- Modify: `Build/Base/Runtime/Extensions/Vector2d.Extensions.cs`
- Modify: `Build/Base/Runtime/Extensions/FixedQuaternion.Extensions.cs`
- Modify: `Build/Base/Runtime/Extensions/Fixed4x4.Extensions.cs`
- Sync via: `Build/Editor/FixedMathSharpPackageSync.cs`
- Synced package outputs: `com.mrdav30.fixedmathsharp/Runtime/Extensions/`
- Synced package outputs: `com.mrdav30.fixedmathsharp.lean/Runtime/Extensions/`
- Modify: `com.mrdav30.fixedmathsharp/README.md`
- Modify: `com.mrdav30.fixedmathsharp.lean/README.md`
- Test: `Tests/EditMode/UnityAdapterCoordinateConventionTests.cs`
- Test: `Tests/EditMode/Fixed4x4UnityExtensionsTests.cs`

- [x] Add XML comments that these Unity conversions use FixedMathSharp's
      canonical `+Z` forward convention.
- [x] Keep Unity vector conversions as direct component mappings unless tests
      prove a semantic mismatch.
- [x] Review quaternion conversions against basis tests. Direct component
      mapping is acceptable only if Unity-facing tests prove equivalent
      forward/up/right behavior.
- [x] Review matrix conversion helpers separately from vector direction
      conventions. Matrix storage remapping is already semantic and should stay
      explicit.
- [x] Add Unity package tests or sample assertions where available for
      `Vector3.forward`, `Quaternion.LookRotation(Vector3.forward)`, and
      `Matrix4x4.TRS` round-trip behavior.
- [x] Add Unity `Transform -> Fixed4x4 -> Transform` local/world round-trip
      coverage.
- [x] Fix the Unity adapter call site for the v5 `Fixed4x4.Decompose` output
      order so transform decomposition reads translation, rotation, and scale
      correctly.

Verification:

```bash
"/mnt/c/Program Files/Unity/Hub/Editor/6000.3.9f1/Editor/Unity.exe" \
  -batchmode \
  -projectPath "$(wslpath -w /mnt/f/gamedevrepos/FixedMathSharp-Unity)" \
  -runTests \
  -testPlatform EditMode \
  -assemblyNames FixedMathSharp.Unity.Tests.EditMode \
  -runSynchronously \
  -testResults "$(wslpath -w /mnt/f/gamedevrepos/FixedMathSharp-Unity/Assets/Packages/TestResults-EditMode.xml)" \
  -logFile -
```

Result on 2026-06-10: `total="11" passed="11" failed="0"`.

Also verified `Build/Base` runtime extension changes were synced to both package
variants through `FixedMathSharpPackageSync.SyncPackagesBatchMode`, and the
Base/package runtime extension directories had no post-sync drift.

## Phase 6: Add MonoGame Adapter Guidance Or Package

**Deferred to a concrete MonoGame consumer.** The [existing example](../site/guides/coordinate-conventions.md#mapping-external-direction-conventions)
already uses `NegativeZForward` to convert a direction. The original
discussion of XNA compatibility is historical context. The remaining
decision is whether a working sample meets the consumer's needs or a
separate adapter should own these conversions.

- [ ] Identify the consumer, supported MonoGame version and adapter owner.
      Keep engine references outside the core runtime.
- [ ] Build and run the sample or adapter against that consumer. Verify that
      MonoGame `Vector3.Forward` and `Backward` map to the corresponding
      `Vector3d` directions. Round-trip positions with explicit units and
      origins and verify matrix and quaternion orientation on basis vectors.
- [ ] If a package is warranted, cover the required vectors, rotations,
      matrices, boxes, spheres, rays and planes with adapter tests.
      Record the tested types, revisions, commands and results.

A core build alone cannot verify an engine boundary. Repeat the affected
Phase 7 checks when this work resumes.

## Phase 7: Full Regression Pass

**Files:**

- Review: `src/FixedMathSharp/**/*.cs`
- Review: `tests/FixedMathSharp.Tests/**/*.cs`
- Review: `README.md`
- Review: `docs/site/guides/coordinate-conventions.md`
- Review the Unity extensions against the selected DLLs and record the
  adapter revision separately from the historical Phase 5 run.

- [ ] Run the Debug workflow.
- [ ] Restore and test Release and ReleaseLean independently.
- [ ] Search for stale `TODO`, `XNA`, `MonoGame`, `Unreal`, `Unity`, `Forward`,
      `Backward`, `Direction`, and `convention` text that contradicts the
      canonical convention.
- [x] Verified the [recorded dispositions](issue-tracker.md#resolved-issues)
      on 2027-01-01. FMS-Issue-001 fixed backward quaternion construction
      in `c02069e`. FMS-Issue-002 corrected `Vector3d.Direction` documentation
      and added signed-angle tests in `9c288c8`. The profile runs above
      still need to verify these regressions on the selected revisions.
- [ ] Confirm no released public API breaking change was introduced unless a
      release note and migration note are prepared.
- [ ] Compare serialization layouts on the selected revisions. Record
      any intentional compatibility changes and their migration guidance.

Verification:

```bash
dotnet restore FixedMathSharp.slnx --property:Configuration=Debug
dotnet build FixedMathSharp.slnx --configuration Debug --no-restore
dotnet test FixedMathSharp.slnx --configuration Debug
dotnet restore FixedMathSharp.slnx --property:Configuration=Release
dotnet test FixedMathSharp.slnx --configuration Release --no-restore
dotnet restore FixedMathSharp.slnx --property:Configuration=ReleaseLean
dotnet test FixedMathSharp.slnx --configuration ReleaseLean --no-restore
rg -n "TODO|Forward|Backward|Direction|convention|XNA|MonoGame|Unreal|Unity" src tests README.md docs
```

<a id="recommended-first-implementation-slice"></a>

## Handoff

FixedMathSharp can finish Phase 7 for the existing scope independently
of Phase 6. Write semantic tests first for any new adapter and follow
the [repository guidance](../../AGENTS.md) for the affected checks.
