# Feature Work Issue Tracker

Track correctness, determinism, API, documentation, and tooling issues outside
active plans. File measured performance and allocation signals in the
[benchmark backlog](benchmark-signal-hardening-backlog.md).

## Intake rules

- Assign the next issue ID. Order active issues by priority (Critical, High,
  Medium, Low), then oldest first. Preserve IDs through closure.
- Record the affected contract and impact, revision and environment, and a
  minimal failing test, input, or portable reproduction command. Use tracked
  evidence so a future reader can continue without ignored artifacts.
- Name the smallest next action and link any active implementation plan.
- On closure, retain the ID, date, outcome, and verification or reopening
  criteria. Distinguish fixes, mitigations, and unreproduced investigations.
  Verify release status separately before recording it.

<a id="active-issues"></a>

## Active queue

**Next issue ID:** `FMS-Issue-050`

No open issues.

<a id="resolved-issues"></a>

## Resolved

Dates and linked evidence reflect each investigation at closure.

<a id="fms-issue-046--strict-convexity-admits-multiply-wound-boundaries"></a>
<a id="fms-issue-045--debug-whole-hull-assertion-conflicts-with-incomplete-topology-rejection-test"></a>
<a id="fms-issue-041-fixed-point-rounding-and-vector-or-quaternion-edge-behavior"></a>
<a id="fms-issue-041-decimal-rounding-introduces-raw-bias-and-can-reverse-sign"></a>
<a id="fms-issue-042-vector3dangle-loses-scale-invariance-under-saturation"></a>
<a id="fms-issue-043-vector4d-interpolation-misses-representable-endpoints"></a>
<a id="fms-issue-044-epsilon-predicate-changes-meaning-across-vector-dimensions"></a>

| Issue                                                                                                      | Resolved/closed | Outcome                                                                                                                                                                                                   | Evidence                                                                                             |
| ---------------------------------------------------------------------------------------------------------- | --------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| FMS-Issue-049                                                                                              | 2026-12-30      | Swept circles and capsules keep the polygon contact at the winning edge or vertex. Extending a ramp no longer changes how far it carries a rider.                                                         | [Resolution](#fms-issue-049)                                                                         |
| FMS-Issue-048                                                                                              | 2026-12-28      | Fixed the rejection of representable anchor offsets at the negative limit in the shared raw ratio divider.                                                                                                | [Resolution](#fms-issue-048)                                                                         |
| FMS-Issue-047                                                                                              | 2026-12-14      | Release archives use verified package builds and stage both profiles before copying ZIPs.                                                                                                                 | [Resolution](#fms-issue-047-resolution)                                                              |
| FMS-Issue-046                                                                                              | 2026-12-14      | Strict convexity now requires a single traversal of the boundary in either direction.                                                                                                                     | [Resolution](#fms-issue-046-resolution)                                                              |
| FMS-Issue-045                                                                                              | 2026-11-22      | Aligned raw finite-witness rejection in Debug with Release, preserved the validated whole-hull assertion, and removed repeated box-topology allocation.                                                   | [Resolution](#fms-issue-045-resolution)                                                              |
| FMS-Issue-044                                                                                              | 2026-11-16      | Made the epsilon predicate use the same strict component magnitude test in 2D, 3D, and 4D.                                                                                                                | [Record](done/2026-11-16-vector-epsilon-parity.md)                                                   |
| FMS-Issue-043                                                                                              | 2026-11-16      | Fixed full-range 4D clamped interpolation and made the unclamped endpoint at one exact.                                                                                                                   | [Record](done/2026-11-16-vector4d-interpolation.md)                                                  |
| FMS-Issue-042                                                                                              | 2026-11-16      | Corrected saturated 3D angle inputs with scale-safe normalization and preserved the small-length-product behavior.                                                                                        | [Record](done/2026-11-16-vector3d-angle-saturation.md)                                               |
| FMS-Issue-041                                                                                              | 2026-11-16      | Fixed decimal rounding bias and sign wrap with exact scaling and final saturation.                                                                                                                        | [Record](done/2026-11-16-decimal-rounding.md)                                                        |
| FMS-Issue-039                                                                                              | 2026-11-15      | Verified caller requirements and preserved normalization and comparison contracts with characterization tests and guidance.                                                                               | [Record](done/2026-11-15-matrix-normalization-and-comparison.md)                                     |
| FMS-Issue-040                                                                                              | 2026-11-15      | Fixed nearest box faces, saturated ray slabs, affine sphere underbounds and plane normalization. Preserved the conservative frustum query and box corner scan.                                            | [Record](done/2026-11-15-geometry-query-reliability.md)                                              |
| FMS-Issue-038                                                                                              | 2026-11-15      | Corrected rotated camera view mapping, perspective coefficients, and rounded half-angle validation.                                                                                                       | [Record](done/2026-11-15-camera-view-and-perspective.md)                                             |
| FMS-Issue-037                                                                                              | 2026-10-31      | Aligned Chronicler and shim source/package identities to 1.0.0; reproduced the companion load failure and passed source/package Release and Lean validation.                                              | [Record](done/2026-10-31-chronicler-v1-dependency-alignment.md)                                      |
| <a id="fms-issue-036-spherecapsule-prism-witnesses-can-miss-the-opposing-finite-support"></a>FMS-Issue-036 | 2026-10-25      | Matched finite sphere/capsule prism supports, completed missing rim/vertex contacts and retained exact radial scaling; downstream torque/replay and coordinated coverage pass.                            | [Record](done/2026-10-25-prism-capsule-finite-witnesses.md)                                          |
| FMS-Issue-035                                                                                              | 2026-10-20      | Corrected contained sphere/capsule prism exit orientation and paired support signs; whole-shape clearance and downstream host response/replay pass, with separate finite witness matching tracked as 036. | [Record](done/2026-10-20-contained-prism-exit-orientation.md)                                        |
| FMS-Issue-034                                                                                              | 2026-10-20      | Completed exact cone/cylinder-prism minimum depth, normal and finite witnesses; bounded throughput refinements are committed, with residual penetrating oblique cost tracked in the benchmark backlog.    | [Record](done/2026-10-19-curved-prism-contact-depth.md)                                              |
| FMS-Issue-033                                                                                              | 2026-10-19      | Completed closed cylinder/cone-prism admission; the separate contact depth/normal defect was resolved under FMS-Issue-034.                                                                                | [Record](done/2026-10-19-curved-prism-admission.md)                                                  |
| FMS-Issue-031                                                                                              | 2026-10-14      | Preserved finite point/segment polygon extents and rejected false containment and initial sweep overlap.                                                                                                  | [Record](done/2026-10-14-degenerate-convex-relations.md)                                             |
| FMS-Issue-030                                                                                              | 2026-10-14      | Preserved convex sweep normals and exact witnesses independently of polygon-origin placement.                                                                                                             | [Record](done/2026-10-14-convex-sweep-normal-witness.md)                                             |
| FMS-Issue-029                                                                                              | 2026-10-14      | Made strict scaled-rotation decomposition scale-aware while retaining shear, perspective and representability rejection.                                                                                  | [Record](done/2026-10-14-scaled-rotation-decomposition.md)                                           |
| FMS-Issue-028                                                                                              | 2026-10-11      | Rematched finite hull/capsule and box/capsule support witnesses to remove tangential disagreement.                                                                                                        | [7ca6c70](https://github.com/mrdav30/FixedMathSharp/commit/7ca6c707173eabe50582c6d660a77600e5002f5c) |
| FMS-Issue-027                                                                                              | 2026-09-28      | Completed triangle/capsule-slab finite cap/rim/edge contacts, retaining positive-core and zero-core geometry.                                                                                             | [3f7a606](https://github.com/mrdav30/FixedMathSharp/commit/3f7a606c000b032d22e42022051ea1a44b0cd9ea) |
| FMS-Issue-026                                                                                              | 2026-09-24      | Bounded exact cylinder-pair depth rounding with a midpoint-proven binary-search fallback; geometric completeness was separate issue 024.                                                                  | [Record](done/2026-09-24-cylinder-pair-depth-rounding.md)                                            |
| FMS-Issue-025                                                                                              | 2026-09-27      | Completed exact box/cylinder contacts, including cap-clipped radial separation.                                                                                                                           | [fd1cb8f](https://github.com/mrdav30/FixedMathSharp/commit/fd1cb8ff014c64af2863f6c0b5a6d4fa80c9a2ce) |
| FMS-Issue-024                                                                                              | 2026-09-26      | Completed finite-cylinder pair cap/rim contact classification, depth ranking and witnesses.                                                                                                               | [Record](done/2026-09-25-cylinder-pair-contact-design.md)                                            |
| FMS-Issue-023                                                                                              | 2026-09-25      | Completed cylinder/capsule cap-rim classification, minimum depth and finite witness selection.                                                                                                            | [Record](done/2026-09-24-cylinder-capsule-contact-design.md)                                         |
| FMS-Issue-022                                                                                              | 2026-09-21      | Rematched capsule-side witnesses to opposing polygon features, eliminating tangential anchor offsets.                                                                                                     | [Record](done/2026-09-21-capsule-side-contact-witness.md)                                            |
| FMS-Issue-021                                                                                              | 2026-09-21      | Closed an unreproduced capsule benchmark crash investigation; no runtime fix or native-cause claim.                                                                                                       | [Record](done/2026-09-21-capsule-benchmark-crash.md)                                                 |
| FMS-Issue-020                                                                                              | 2026-09-21      | Retained exact capsule/convex projection axes through closed admission before final contact rounding.                                                                                                     | [Record](done/2026-09-21-exact-capsule-convex-contacts.md)                                           |
| FMS-Issue-019                                                                                              | 2026-09-21      | Mitigated .NET 8 background-GC allocation-counter artifacts in the test host while preserving strict zero-byte guards.                                                                                    | [Record](done/2026-09-21-allocation-counter-accounting.md)                                           |
| FMS-Issue-018                                                                                              | 2026-09-21      | Closed unreproduced containment benchmark crashes and fixed launcher failure reporting; original native/NRE cause remains unattributed.                                                                   | [Record](done/2026-09-11-convex-point-containment-performance.md#2026-09-21-fms-issue-018-closure)   |
| FMS-Issue-017                                                                                              | 2026-07-21      | Completed exact finite-cone segment intervals, point containment and conservative bounds.                                                                                                                 | [aa2ad5a](https://github.com/mrdav30/FixedMathSharp/commit/aa2ad5a0c9efa366045ba9592b6d276ef3aafd8a) |
| FMS-Issue-016                                                                                              | 2026-07-20      | Hardened area/box centers, sizes and extents, atomic failures and explicit domain-clipped factories.                                                                                                      | [a5a406c](https://github.com/mrdav30/FixedMathSharp/commit/a5a406cccf4b966fbd2ba4d6f37c344e0808587d) |
| FMS-Issue-015                                                                                              | 2026-07-20      | Made sphere construction/merge containment-conservative across the full domain, with explicit overflow rejection.                                                                                         | [390b0d2](https://github.com/mrdav30/FixedMathSharp/commit/390b0d217e9e73c1725caba8aca5e414f5274cbc) |
| FMS-Issue-014                                                                                              | 2026-07-19      | Added exact finite-axis capsule/cylinder intervals with wide clipping before final rounding; committed 2026-07-20.                                                                                        | [8effdb1](https://github.com/mrdav30/FixedMathSharp/commit/8effdb12b4147034ea2290f08afa9d708bd5f450) |
| FMS-Issue-013                                                                                              | 2026-07-18      | Completed full-domain radial predicates, bounded ray intervals and sphere/slab cross-section queries.                                                                                                     | [Record](done/2026-07-18-full-domain-radial-query-plan.md)                                           |
| FMS-Issue-012                                                                                              | 2026-06-30      | Closed broad in-process benchmark crash investigation; adopted out-of-process smoke checks without claiming a runtime fix or proven native cause.                                                         | [9ce101e](https://github.com/mrdav30/FixedMathSharp/commit/9ce101e16b2f01181300341359a7a6516eb3460d) |
| FMS-Issue-011                                                                                              | 2026-06-08      | Guarded floating-point conversion range/rounding and retired obsolete floating-point APIs.                                                                                                                | [e7ca0bc](https://github.com/mrdav30/FixedMathSharp/commit/e7ca0bc767bfa426bd747bb671c15235c10613bd) |
| FMS-Issue-010                                                                                              | 2026-06-06      | Removed ambiguous long arithmetic overloads and bounded explicit integer conversion.                                                                                                                      | [5b62303](https://github.com/mrdav30/FixedMathSharp/commit/5b623032a4ff70d8c4a9fd560e0e38d807cebc29) |
| FMS-Issue-009                                                                                              | 2026-06-05      | Aligned matrix point transforms, quaternion conversion and composition with the row-vector affine convention.                                                                                             | [7877e01](https://github.com/mrdav30/FixedMathSharp/commit/7877e01df5804b25d9deaf7bec2337d9923365ea) |
| FMS-Issue-008                                                                                              | 2026-06-04      | Isolated restore/intermediate outputs by host and configuration, retaining the benchmark-generated-project exception.                                                                                     | [Record](2026-06-04-benchmark-regression-followups.md)                                               |
| FMS-Issue-007                                                                                              | 2026-06-03      | Retired FixedThrowHelper in favor of direct guarded throws that defer message construction.                                                                                                               | [Record](done/2026-06-03-benchmark-hot-path-followups.md)                                            |
| FMS-Issue-006                                                                                              | 2026-06-04      | Resolved Lean MemoryPack shim warnings caused by stale conditional assets, using matching restore and output isolation.                                                                                   | [Record](2026-06-04-benchmark-regression-followups.md)                                               |
| FMS-Issue-005                                                                                              | 2026-06-04      | Mitigated Coverlet restoration failures by making local coverage opt-in; no upstream-engine fix claimed.                                                                                                  | [Record](2026-06-04-benchmark-regression-followups.md)                                               |
| FMS-Issue-004                                                                                              | 2026-06-03      | Reused static Pow10Lookup backing storage behind the existing span API.                                                                                                                                   | [Record](done/2026-06-03-benchmark-hot-path-followups.md)                                            |
| FMS-Issue-003                                                                                              | 2026-06-03      | Removed eager diagnostic-message allocations from valid scalar/trigonometry paths.                                                                                                                        | [Record](done/2026-06-03-benchmark-hot-path-followups.md)                                            |
| FMS-Issue-002                                                                                              | 2026-06-03      | Corrected Vector3d.Direction pitch/yaw documentation and signed-direction regressions.                                                                                                                    | [9c288c8](https://github.com/mrdav30/FixedMathSharp/commit/9c288c8245be6e8b7d8d80afbb45261762f64460) |
| FMS-Issue-001                                                                                              | 2026-06-03      | Fixed backward-direction quaternion construction with deterministic antiparallel handling.                                                                                                                | [c02069e](https://github.com/mrdav30/FixedMathSharp/commit/c02069eae77ba2eca190f520978f59c9166bb9b6) |

**Reserved historical ID:** `FMS-Issue-032`.
[Commit 9145a7a](https://github.com/mrdav30/FixedMathSharp/commit/9145a7a20fcaae500eaf8c568ebfc2351d6bfacc)
advances the counter from 032 to 033, but no committed numbered entry or
verified identity survives. Keep this slot reserved; do not infer a fix or
assign it to an unrelated closed diagnostic.

<a id="fms-issue-049"></a>

### FMS-Issue-049 resolution

**High · Fixed locally 2026-12-30.** On `f038d79` and `142a0dd` (Windows x64,
.NET 10 Release), sweep a circle of radius 1/2 from (0, 7/8) down by 1/2
against (−3, −4), (3, −4), (−3, 4) scaled by 1, 2 or 3 about the origin.
`FixedConvex2dRelations.TryGetSweptCircleFirstDistance` and the zero-length
centered capsule both returned the upper tip. The rounded normal separated
the face endpoints by two raw dot units per scale factor.

The [sweep](../../src/FixedMathSharp/Geometry/Primitives/Relations/FixedConvex2dRelations.cs)
now retains the winning edge fraction or vertex. Distance 178956971 and
normal (3435973837, 2576980378) are unchanged in raw Q32.32. Projecting at
that reported distance gives (−1717986918, 2290649224), one raw Y unit
below the rounded analytic tangent (−2/5, 8/15).
[Regression tests](../../tests/FixedMathSharp.Tests/Geometry/Primitives/FixedConvex2dSweepContracts.Tests.cs)
cover both windings, rotated and translated frames, tips, capsule sides
and travel specified by displacement.

In the [Gravitas Phase 12A replay](https://github.com/mrdav30/Gravitas/blob/develop/docs/feature-work/2026-12-19-dimensional-physics-parity-and-hardening-plan.md#ramp-anchor),
a 1/128-radian rotation previously moved the rider by (134609573, 100137986)
raw units on the smallest ramp and three times that on the largest.
All three now produce (17947943, 13351731). Reopen if extending the same
face moves its witness or changes that carry.

**Verification.** Both profiles passed the raw coverage gate. A separate
integer projection check matched 552 circle hits at the reported distance
(−170° through 170° by 5°, both windings, scales 1, 3, 1,000 and 100,000,000).
Rotate the start and direction with the ramp around (100, −40).

**Cost check.** Against `142a0dd`, eight alternating Release pairs on .NET 10
x64 (tiering off, 300 warmups then 1,700 calls per case) allocated 0 B in
warm sweeps. Median thread cycles fell 2.7% on the unit-scale ramp for
both the circle and the upright length-one capsule. Sweeping the circle
away from the ramp initially measured 0.7% higher. In 12 repeats of
4,400 misses between unchanged builds the difference was −0.3% with
tiering off and −1.1% with tiering on, within control variation. Recheck
misses if a caller shows a repeatable cost under load.

<a id="fms-issue-048"></a>

### FMS-Issue-048 resolution

**Medium · Fixed locally 2026-12-28.** Reported 2026-12-27 on `520905f9`,
Windows x64, .NET 10 Release, while tracing Gravitas GRV-Benchmark-055. The
public `FixedPointAnchor.TryGetOffsetFrom` contract accepts representable final
rounded coordinates. Rotating a frame whose local point was zero changed whether
the very same geometric offset succeeded.

Use `Fixed64.FromRaw` for every component below. Quaternions are in X, Y, Z, W
order. Both rotations pass `IsNormalized()`.

| Anchor | Origin                  | Rotation                       | Local point |
| ------ | ----------------------- | ------------------------------ | ----------- |
| A      | `(long.MinValue, 0, 0)` | `(0, 0, 5, 4294967296)`        | `(0, 1, 0)` |
| B      | `(0, 0, 0)`             | `(92681, 34, 407, 4294967295)` | `(0, 0, 0)` |

`A.TryGetOffsetFrom(B, out var offset)` returned false with a zero result. It
should return true with raw `(long.MinValue, 1, 0)`, as it does with B's
rotation replaced by identity. A's rotation subtracts only
`10 × 2^32 / (2^64 + 25)` of a raw unit from X.

**Cause and fix.** The squared rotation norms multiply to `2^128 − 625`. The
numerator is 64 bits longer than the denominator, yet the quotient fits after
rounding. The bit-length difference can overestimate the leading quotient bit by
one. At a gap of 64, only a negative result can fit.
`Fixed64.TryGetSignedRawRatioCore` compares the numerator shifted right by one
word with the denominator. If the former is smaller, division starts at bit 63.
The existing rounding step accounts for the translated origin's parity at a tie
and checks the signed range after rounding.

On `b0bc6db5` with the workflow pin, the
[anchor regression](../../tests/FixedMathSharp.Tests/Geometry/Primitives/FixedPointAnchor.Tests.cs)
and the
[raw ratios](../../tests/FixedMathSharp.Tests/Numerics/Scalars/Fixed64.RawRatio.Tests.cs)
just below and at the even tie failed. Both rotations now yield the same offset.
The reversed offset, the odd translated tie, a value just beyond the tie and
true quotient overflow still fail with a zero result. Recheck these cases when
changing division width, rounding or frame conversion.

A separate exact-integer check varied the divisor width from 1 to 832 bits,
tested both signs and origin parities, and repeated each ratio with a common
64-bit shift. For each magnitude, divide with `BigInteger.DivRem`, compare twice
the remainder with the divisor and round a tie to an even translated coordinate.
Apply the sign and check the signed range last. The baseline disagreed on 322 of
39,480 inputs. Both `net10.0` and `netstandard2.1` matched every result.

**Verification.** Windows x64 passed 7,753 Release and 7,731 ReleaseLean core
tests, plus 49 Chronicler tests in each profile. Gravitas `9d0098dd` with this
source change passed 10,262 and 10,123 tests respectively. Both suites reported
full line, branch and executable method coverage. Linux x64 under WSL passed 195
focused math tests per profile and repeated the exact-integer check. All 14
Gravitas replay fixtures agreed across both profiles on Windows and Linux x64.

Six alternating Windows Release process pairs with tiering disabled ran the
existing anchor and raw ratio workloads. Median warm scaled and projected offset
times went from 3.151 to 3.135 µs and 1.976 to 1.966 µs. Single-word, multiword
and rejected positive ratios went from 38.62 to 38.93 ns, 55.89 to 54.48 ns and
24.00 to 24.47 ns. The small increases varied in sign across pairs. All five
workloads allocated zero warm managed bytes. These controls cover existing
paths. The corrected negative limit now completes division and rounding where
the old code returned early.

### FMS-Issue-047 resolution

At `aa6b616`, six Standard ZIPs named for v9.2.0 contained
`FixedMathSharp/0.0.0-fms-local-lsf` and source-built Chronicler dependencies.
The Lean core package was generated after those ZIPs, but neither Lean companion
package was refreshed and no Lean ZIPs appeared. The original build log was
unavailable.

The reproduction ran on Windows x64 with .NET SDK 10.0.405 and GitVersion 6.4.0.
To repeat it, use disposable copies of FixedMathSharp `aa6b616` and Chronicler
`9ee09d2`, with the v9.1.2 tag in FixedMathSharp history. Set
`$env:UseLocalLsfStack = 'true'` and run
`./.assets/scripts/set-version-and-build.ps1` from FixedMathSharp. The
reproduction used the same GitVersion JSON from `main` for the exported sources.
The filename used `MajorMinorPatch` (9.2.0), while the inherited source setting
selected development identities in `Directory.Build.props`.

The old script wrote the Standard ZIPs immediately. Source references passed
additional version properties to projects also built by the solution. Parallel
builds wrote the same intermediate DLLs. The reproduction logged duplicate core
builds, an MSB3026 retry and then CS2012 on the Lean `netstandard2.1`
FixedMathSharp DLL. The script exited before creating Lean ZIPs. The file race
is timing dependent. The original Lean error remains unknown.

The [archive script](../../.assets/scripts/set-version-and-build.ps1) now forces
package mode, serializes builds and isolates each profile. With source and
MemoryPack overrides set, all 12 ZIPs had the expected assembly and dependency
identities. Their compiled method bodies matched a separate package build. A
controlled compile failure in ReleaseLean preserved the previous archive hashes
and removed the temporary outputs. Reopen if either profile contains local
identities or a build failure replaces prior archives.

### FMS-Issue-046 resolution

`FixedConvex2dRelations.IsStrictlyConvex` accepted two invalid boundaries on
`de203cd` and `72fa5b8`. Gravitas `58dd2914` accepted both as colliders. On
`4d0e7174`, construction accepted the repeated triangle and
`Query2D.OverlapPolygon` accepted the star.

- Repeated triangle `[(0,0),(2,0),(0,2),(0,0),(2,0),(0,2)]`.
- Crossing star `[(0,3),(2,-3),(-3,1),(3,1),(-2,-3)]`.

Every corner turns the same way in both examples. With nonzero, consistent
turns, each edge direction advances by less than half a revolution. Every
revolution therefore crosses twice between rising and non-rising edges. Count
those transitions around the entire cycle and require exactly two. The linear
scan uses `Vector2d.OrientationSign` for exact full-range turns and constant
storage. Closed containment and contact queries retain their separate support
for repeated offsets and collinear edges.

The regression checks both windings and every starting vertex. An independent
check enumerated all 597,780 ordered sequences of three through six points from
`{0,1,2}²`, allowing repeats. It required every other vertex to lie strictly on
the same side of every oriented edge. Exactly 1,240 sequences qualified. The
previous predicate accepted 22,056 extra sequences. The corrected predicate
agreed on every input.

On Windows x64, .NET 10.0.16 Release, three single-core launches with tiering
disabled measured valid `(i, i²)` chains starting at zero. Across 51 batches of
2,048 checks after 12 warmup batches, the four-vertex median fell from 135–142
ns to 32 ns and the 64-vertex median from 1.91–2.03 µs to 435–439 ns. A 60 Hz
Gravitas square overlap with one kinematic circle and a complete step measured
16.7–16.8 µs versus 16.8–18.5 µs previously in batches of 16. All warmed paths
allocated 0 B and the host replay hash matched. These timings apply to valid
inputs.

Local Release and ReleaseLean validation passed 7,639 and 7,617 core tests, 49
Chronicler companion tests per configuration, and 9,073 and 8,965 Gravitas tests
against the sibling source. Both repositories passed the full line, branch and
executable-method coverage gates. All 63 Gravitas replay frames matched the
flat-prism baseline in each configuration. Both `netstandard2.1` builds and the
FixedMathSharp DocFX build passed. The Gravitas regressions require the
corrected provider in CI.

### FMS-Issue-045 resolution

- **Cause and fix:** At `0a81be7b59920d367692eff35e19d4dda1bb2b4b`, Debug
  reproduced the incomplete-topology assertion failure first recorded at
  `b501340558c6132484be2f40957233c1b3d29cab`. The raw
  `ConvexHullCylinderContact.TryGetContact` correctly declines a missing finite
  witness, but a misplaced `Debug.Fail` interrupted its false/default return.
  Removed that failure assertion and documented the raw rejection contract. The
  validated closed-hull wrapper's `Debug.Assert(found)` remains. Both Gravitas
  production callers require closed convex topology before using it.
- **Regression:**
  `IncompleteTopology_DeclinesMissingFiniteWitnessWithoutFabricatingContact`
  verifies a complete-hull contact first, then requires incomplete topology to
  return false and clear the previous contact.
- **Related allocation fix:** The existing cylinder-polytope guard's 576 B came
  from eight box queries at 72 B each. Debug constant-span initialization
  materialized fresh runtime field-handle objects. Caching the existing
  canonical topology behind its read-only span removes that repeated cost; the
  retained 36-integer array costs 168 B under the x64 object layout.
  `CylinderPolytope_AllocatesNothingAfterWarmup` remains unchanged and passes at
  0 B in Debug, Release and ReleaseLean.
- **Validation:** Windows x64, SDK 10.0.302 / runtime 10.0.10. FixedMathSharp
  passes 7,461 Debug / 7,461 Release / 7,439 Lean core tests plus 49 companion
  tests per configuration. Frozen sibling-source Gravitas passes 8,572 Release /
  8,495 Lean tests. Both libraries retain 100% reported Release/Lean line,
  branch and executable-method coverage. All 184 `Debug.Assert` sites executed
  in the baseline; partial predicate coverage did not identify unhit assertions.
  CI and coverage acceptance remain Release/ReleaseLean.
- **Reopen when:** The raw incomplete-topology query asserts, reports a contact,
  or leaves stale output, or the warmed box query allocates again.

## Issue template

```markdown
### FMS-Issue-### — Concise title

- **Priority and status:** Critical | High | Medium | Low, with current state
- **Impact:** Affected API or workflow and observable effect
- **Evidence and reproduction:** Revision, environment, inputs, and command
- **Next action:** Smallest useful investigation or fix
```
