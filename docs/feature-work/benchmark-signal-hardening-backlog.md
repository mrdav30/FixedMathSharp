# Benchmark Signal Hardening Backlog

Track measured throughput, allocation, scaling, and harness signals outside
active plans. File correctness defects in the [issue tracker](issue-tracker.md).

## Intake rules

- Order active signals by priority (Critical, High, Medium, Low), then oldest
  first. Include exploratory signals when they have concrete measurements.
- Record the workload and impact, revision, exact command, OS, CPU, SDK/runtime,
  and benchmark configuration. Report expected and observed values with units,
  variance, and allocation counters where available.
- Keep steps portable and reproducible. Name the smallest isolation step and
  link any active plan. Use the [benchmarking guide](../benchmarking.md) for
  baseline commands and child-result checks.
- On closure, capture the decision, verified results, and what would reopen the
  signal. Link the evidence and retain enough detail to resume the
  investigation.

<a id="active-signals"></a> <a id="experimental-signals"></a>

## Active queue

No active benchmark signals.

<a id="archived-signals"></a>

## Resolved

### Projected sphere distance during synchronized targeting

2026-12-31 · Gravitas GRV-Benchmark-058. A sphere projects to a circle.
After exact rejection and containment, use the rounded distance between
centers and subtract the raw radius. An integer squared distance cannot
have a half-integer square root. Keep the wide capsule calculation when
the center distance exceeds scalar range. A rounded zero gap alone
cannot establish containment.

Compare `13911fc0` with this change using the same Gravitas `05ce8445`
build with the overlap call boundaries from the
[melee targeting comparison](https://github.com/mrdav30/Gravitas/blob/develop/docs/feature-work/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-targeting).
Only swap FixedMathSharp in that pair. On Windows x64 i7-9700K, SDK
10.0.405, runtime 10.0.16, Release, default JIT, run
`dotnet Gravitas.Benchmarks.dll sustain measure melee-3d 1024`
and repeat at 512. Set `GRAVITAS_STRATEGY_FRAME_CSV=1`,
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520` and
`GRAVITAS_STRATEGY_SOAK_CYCLES=16` at 1,024 or `32` at 512.

In two reversed comparisons, median scenario time outside physics
on strike ticks fell from 11.50 to 8.26 ms at 1,024 and 4.29 to
3.03 ms at 512. Full-scenario p99 fell from 26.61 to 22.44 ms and
11.05 to 9.71 ms respectively. Both builds matched ordered work and
allocated zero recurring bytes after the first encounter. These are
consumer timings including commands.

In a separate Windows x64 Release probe, call `TryGetSphereRelation`
with the projected target centered at the origin, radius 0.5, and
query radius 2 at (1 + i raw units, 0.25). Vary i from 0 to 79,999.
Warm eight blocks and time seven more per launch. Across four reversed
pairs, the median of launch medians fell from 1,348 to 336 ns per call.
Distance checksums matched and both measured zero recurring bytes.
Reopen if representative targeting
loses that gain or extreme coordinate spans make the fallback frequent.
Local captures are under `artifacts/targets-05ce8445/`.

### Box bounds in aligned and identical frames

2026-12-26 · Gravitas GRV-Benchmark-059. The 128 moving-target tests in a
512-shot impact spent more time preparing and restoring box poses than sweeping
them. After validation, a quaternion with a zero vector part leaves half-extents
in world axes. Clip each endpoint in the same way as an axis-aligned box. Equal
source and target frames cancel exactly even for oblique orientations at the
coordinate limits. Sort the local corners directly. Keep the wide projection for
other frames.

On Windows x64 i7-9700K, SDK 10.0.405, runtime 10.0.16, Release,
`UseLocalLsfStack=true`, Chronicler `66e67060`, tiering off, run
`dotnet tests/FixedMathSharp.Benchmarks/bin/Release/net10.0/FixedMathSharp.Benchmarks.dll all -j Short --filter "*BoundsBenchmarks.OrientedBoxBounds" "*BoundsBenchmarks.AlignedBoxBounds"`.
Measure the same-frame row separately with
`--filter "*BoundsBenchmarks.SameFrameBoxBounds"`. Set `BuildInParallel=false`
for the generated build. Compare `736ae411` plus the corresponding fixtures
first. Means ± BenchmarkDotNet error in ns, three measured iterations per child,
zero raw allocated bytes.

| Bounds          |         Baseline |          Updated |
| --------------- | ---------------: | ---------------: |
| Aligned         |    933.6 ± 36.27 |    9.648 ± 0.020 |
| Same frame      |     4,078 ± 95.7 |     33.10 ± 1.80 |
| Rotated control | 1,835.8 ± 110.92 | 1,834.1 ± 101.76 |

The rotated control shows no resolved change. Reopen if projection between
distinct frames dominates a measured workload. The Gravitas game-scale plan
records tick costs. Captures are in that checkout under
`artifacts/impact-6f1374de/math-*.log`.

### Swept sphere entry through an axis-aligned box face

2026-12-26 · Gravitas GRV-Benchmark-059. All 640 cuboid tests in a
512-shot spatial impact kept both transverse coordinates inside the
original box spans for the whole segment. Solve that case as a single
axial gap divided by directed travel. Multiply by the supplied physical
length before rounding. Keep the general intervals for rounded edges
and corners. The projected oriented-box path is unchanged.

Compare `b2cf420` plus the face fixture with the same build and the
shortcut. Windows x64, i7-9700K, SDK 10.0.405, .NET 10.0.16, Release,
`DOTNET_TieredCompilation=0`, `UseLocalLsfStack=true`,
`DisableTransitiveProjectReferences=true`, Chronicler `66e67060`.
Run the [benchmark DLL](../benchmarking.md) with
`all --filter '*FiniteAxisIntersectionBenchmarks.SweptSphereBox*' --warmupCount 4 --iterationCount 14 --iterationTime 160 --launchCount 1 --keepFiles`.
Mean ns ± BenchmarkDotNet error, candidate launched first.

| Path | Scale | Before | After |
| --- | ---: | ---: | ---: |
| Face | 1 | 1,765 ± 3.9 | 41.30 ± 0.15 |
| Face | 100,000 | 2,019 ± 27.6 | 40.65 ± 0.03 |
| Edge | 1 | 1,835 ± 2.3 | 1,836.84 ± 13.45 |
| Edge | 100,000 | 2,020 ± 13.3 | 2,029.32 ± 14.36 |

With HEAD first and ten iterations, face means went from 1,765 to
41.48 ns and 1,977 to 40.79 ns. Edge means rose 0.7–0.8% in that
comparison. The reverse run above did not resolve a difference on
edges. All 16 measured children reported zero raw allocated bytes.
Reopen if a workload dominated by edge or corner transitions shows a
repeatable regression. The Gravitas game-scale plan records whole
steps. Captures are under `artifacts/box-b933784d/` in that checkout.

### Unrotated planar anchor offsets

2026-12-24 · Gravitas GRV-Benchmark-059. In a 1,024-shot planar impact, all
1,536 contact levers shared their origin with the corresponding motion anchor.
Both rotations were zero and neither anchor had a hidden exact term. Half the
levers included a separate local displacement. Cancel the shared origin and use
`Vector2d.TrySubtractSums` on the four local terms, retaining the wide
difference even if a local sum overflows. Keep the original paths for rotation,
different origins and exact residuals. Reopen if another measured anchor
distribution makes those paths a bottleneck.

Compare `7aa5c594` with the added fixture against the same build with the
shortcut. Use Windows x64, i7-9700K, SDK 10.0.405, .NET 10.0.16, Release,
`DOTNET_TieredCompilation=0`, `UseLocalLsfStack=true`, `BuildInParallel=false`
and `DisableTransitiveProjectReferences=true` in the parent and children. Use
Chronicler `66e67060` from Gravitas `d1b6cea6`. Run the
[benchmark DLL](../benchmarking.md) with
`--filter '*PointAnchorBenchmarks.*Offset2d' --warmupCount 4 --iterationCount 12 --iterationTime 150 --launchCount 2`.
Mean ns ± half the 99.9% confidence interval per operation, before → after. All
eight measured child processes exited successfully with zero raw bytes.

| Operation                          |       Before |          After |
| ---------------------------------- | -----------: | -------------: |
| SameOriginIdentityOffset2d         | 466.1 ± 4.06 |  18.84 ± 0.270 |
| RelativeOffset2d (rotated control) | 800.0 ± 7.48 | 786.29 ± 2.863 |

The Gravitas game-scale plan records full steps and controls. Captures are under
`artifacts/offset-059-d1b6cea6/` in that checkout.

### Exact squared lengths in diagonal steering

2026-12-23 · Trailblazer TRB-Benchmark-040. Keep
`Fixed64.CompareMagnitudeSquared` shared. Request inlining only on
`GetMagnitudeSquaredWords` so the comparison can accumulate both sums locally.
The non-tiered x64 JIT previously called the helper for one operand. The
scalar-limit caller stayed at 84 bytes. Forcing both layers inline expanded it
to 563 bytes and more than doubled the cost of a general 3D comparison in a
mixed 2D/3D/4D loop. Discarded that version.

Mean µs ± half the 99.9% confidence interval per 256 comparisons, before →
after. All 16 child launches completed with 0 raw bytes.

| Tiering |                Two 3D vectors |         Against an axis limit |
| ------- | ----------------------------: | ----------------------------: |
| Default | 2.481 ± 0.018 → 2.552 ± 0.017 | 2.236 ± 0.018 → 2.273 ± 0.014 |
| Off     | 4.358 ± 0.020 → 3.146 ± 0.004 | 4.244 ± 0.008 → 3.107 ± 0.010 |

Default-tiering timings were mixed. Eight balanced pairs calling the same warmed
benchmarks directly gave 2.533 → 2.456 and 2.538 → 2.498 µs (medians).
Disassembled Tier 1 instructions matched for both benchmark methods and the
comparison. With tiering off, 64 Trailblazer motors reversing every frame used
3–4% fewer cycles in diagonal walking and capped flight. Reopen if the gain
disappears or general vector comparisons slow down consistently.

Use Windows x64, i7-9700K, SDK 10.0.405 and .NET 10.0.16. Compare `64b1aba` with
the same benchmark additions in both builds and Chronicler `9cf9296`. Set
`UseLocalLsfStack=true`, `DisableTransitiveProjectReferences=true`,
`BuildInParallel=false` and `DOTNET_PROCESSOR_COUNT=2`. Follow the
[Release build](../../tests/FixedMathSharp.Benchmarks/README.md) with `-m:1`.
Run the compiled DLL with
`vector3d --filter '*CompareMagnitudeSquared*' --iterationCount 12 --iterationTime 180 --exporters json --warmupCount 5 --launchCount 2`.
Repeat in reverse build order with `DOTNET_TieredCompilation=0`.

### Scaled roots for sphere and circle distance intervals

2026-12-23 · Gravitas GRV-Benchmark-060. Each synchronized volley
in the 128-player objective arena needed 64 sphere intervals. All scaled
discriminants in the sampled impacts occupied 195 bits. Use the
existing five-word square root through 319 bits and retain the
eleven-word calculation for larger values. Keep the coefficient
at five words when dividing each crossing numerator. This selects
normalized division with the same nearest-even result. Preserve
midpoint correction and clipping.

Mean ns per interval ± half the 99.9% confidence interval.
All 32 child launches succeeded with zero raw allocated bytes.
The moving-away controls reject before the root calculation.

| Query | Scale | HEAD | Changed |
| --- | ---: | ---: | ---: |
| Circle hit | 1 | 3,302.8 ± 5.87 | 1,270.9 ± 5.03 |
| Sphere hit | 1 | 3,342.9 ± 9.53 | 1,286.6 ± 14.67 |
| Circle moving away | 1 | 110.7 ± 0.20 | 110.7 ± 0.38 |
| Sphere moving away | 1 | 120.6 ± 0.10 | 120.5 ± 0.30 |
| Circle hit | 100,000 | 5,005.2 ± 37.55 | 1,470.6 ± 10.62 |
| Sphere hit | 100,000 | 4,999.3 ± 5.51 | 1,481.4 ± 6.17 |
| Circle moving away | 100,000 | 111.5 ± 0.18 | 111.5 ± 1.11 |
| Sphere moving away | 100,000 | 120.6 ± 0.13 | 119.9 ± 0.36 |

Compare `fb5f164` with the working change using the Release runner
on Windows x64 (i7-9700K, SDK 10.0.405, .NET 10.0.16).
Use sibling Chronicler `9cf9296`, `UseLocalLsfStack=true`,
`DisableTransitiveProjectReferences=true`, `BuildInParallel=false`,
`DOTNET_PROCESSOR_COUNT=2` and `DOTNET_TieredCompilation=0`.
Build serially and run the compiled benchmark DLL with
`finite-axis-intersection --filter '*Circle2DDistanceInterval*' '*Sphere3DDistanceInterval*' '*MovingAwayDistanceInterval*' --launchCount 2 --warmupCount 4 --iterationCount 12 --iterationTime 150 --exporters json`.

Use the repeat with the changed build first. A concurrent
performance run overlapped the initial comparison. The confirmed
gain is in interval solving. Gravitas still missed its 5 ms
physics allowance on 73 of 220 sustained impacts versus 71 on
HEAD. Reopen if representative profiles again show that roots
or rounding dominate the impact cost, or if wider inputs regress.

### Sphere contacts on a box face

2026-12-23 · Gravitas GRV-Benchmark-060. All 128 floor contacts per sampled
objective impact had one outside coordinate. Share signed clearance with
contained contacts and keep exterior normal rounding. A sphere spinning around
an unrotated box's face normal retains its cardinal support exactly. Edges and
corners still use radial distance.

Mean ns per call ± half the 99.9% confidence interval. Compare `64b1aba` with
the working change using the same benchmark bodies in both builds.

| Sphere query       |            HEAD |         Changed |
| ------------------ | --------------: | --------------: |
| Floor tangency     | 2,157.4 ± 47.26 |    617.3 ± 4.04 |
| Rotated face       | 6,420.8 ± 93.41 | 1,984.3 ± 11.26 |
| One raw unit clear |   946.4 ± 27.05 |    442.2 ± 1.32 |
| Edge               | 2,602.8 ± 58.37 | 2,523.8 ± 66.95 |
| Primary contact    | 1,850.5 ± 15.55 | 1,856.3 ± 24.32 |
| Strict overlap     |    458.9 ± 1.61 |    449.7 ± 2.70 |

Run the compiled Release runner on Windows x64 (i7-9700K, SDK 10.0.405, .NET
10.0.16) with Chronicler `9cf9296`, `UseLocalLsfStack=true`,
`DisableTransitiveProjectReferences=true`, `BuildInParallel=false`,
`DOTNET_PROCESSOR_COUNT=2` and `DOTNET_TieredCompilation=0`. Build serially and
run
`oriented-box-anchor --filter '*Sphere*' --launchCount 2 --warmupCount 4 --iterationCount 12 --iterationTime 150 --exporters json`.

All 24 launches succeeded with zero raw allocated bytes. The edge and primary
contact intervals overlap. The strict overlap implementation is unchanged. In
Gravitas at `dad8d791`, the 128 floor contacts per objective impact fell from
332–339 to 101–102 µs at the median in two pairs. Reopen if full-step profiles
again identify face contacts as a bottleneck or if edge or corner workloads show
a repeatable regression.

### Debug cylinder-polytope topology allocation

Resolved 2026-11-22. Debug materialized a field handle for each box query (72
B/call). Reusing the topology array restored the existing 0 B warmed guard in
Debug, Release, and ReleaseLean. Reopen if that guard records allocation.
[Attribution and validation](issue-tracker.md#fms-issue-045-resolution).

### Penetrating oblique cone/cylinder-prism contact throughput

Closed 2026-11-03 after accepting the measured query target. Matched means
against `87f18d2` reached 2.041× for cone and 2.030× for cylinder (717.613 and
720.433 µs/query). Exact admission reduced cylinder quartic preparations from 10
to 3, preserving ties and complete witnesses. Both libraries passed Release/Lean
coverage and the 479-case smoke passed. Reopen with a reproduced regression or a
representative workload and profile showing a budget shortfall.
[Matched comparisons and controls](done/2026-10-19-curved-prism-contact-depth.md#physical-cylinder-arcs-before-stationary-preparation-2026-11-03).

### Capsule interval process-wide allocation observations

Closed 2026-10-14 with no runtime change. The scale-100,000 fixture reproduced
336 process-wide bytes while all 32 calling-thread samples stayed at zero.
Native captures identified finalizer-thread array-pool trimming, and the real
allocation control detected the workload bytes. The two original events remain
unattributed. Reopen for calling-thread allocation, a different stack, or growth
with workload.
[Native captures and controls](done/2026-10-14-capsule-interval-allocation-diagnostic.md).

### Finite-slab projected circle/triangle sweep throughput

Completed 2026-10-14. Exact point and edge admission now bounds the entering
root and rounds it once. Matched 128/512/2,048-triangle batches fell from
13.88/55.12/220.13 ms to 3.04/11.75/46.14 ms, with zero raw allocations across
28 final children. Release/Lean coverage and the 479-case smoke passed. Reopen
with a representative profile of the remaining linear cost or a reproducible
regression.
[Captures, proofs, and reproduction](done/2026-10-14-projected-triangle-sweep-throughput.md).

### Centered forward-scaled planar transforms repeat zero-offset wide arithmetic

- **Status:** Committed as `5447b34` on 2026-10-04; coordinated with Gravitas
  GRV-Benchmark-023. Local source-stack validation is complete; released-package
  validation remains a future release gate.
- **Change:** The existing `WideVector2dTransform.TryTransformScaledPoint` owner
  returns the origin when both the local point and unscaled local displacement
  are exactly zero. Both rotated numerators are then zero regardless of scale,
  and the final ratio is the origin's exact raw coordinate. This retains the
  forward-transform contract for zero, mirrored and extreme scales, all yaw
  values, and scalar-boundary origins. Nonzero inputs retain the fused wide
  arithmetic, one final half-even rounding per coordinate and atomic failure.
  Caller-owned transform/scale admission and physics snapshot publication are
  unchanged; no transform cache, public API or friendship was added.
- **Matched controls:** `TryTransformScaledPointCentered` changes from
  1196.941993 +/- 12.673961 ns to 16.279771 +/- 0.228879 ns, a 98.64% reduction.
  The nonzero `TryTransformScaledPointOffset` control changes from 1536.411243
  +/- 15.455714 ns to 1500.423388 +/- 18.672809 ns, with no observed regression.
  Error is half the 99.9% confidence interval. Both rows use the existing
  deterministic origin/angle arrays and unit scale, with 256 operations per
  invocation. All eight child launches report exactly zero raw allocated bytes
  and GC collections, as well as 0 B/op summaries.
- **Reproduce:** Compare the historical .NET 8 baseline `6789c09` with
  `5447b34`. Use the same command on both checkouts and change the capture path
  to `refinement4-transform-after` for the second run. Captures use Windows 11,
  i7-9700K, SDK 10.0.302, runtime 8.0.29 and BenchmarkDotNet 0.15.8.

  ```powershell
  $env:UseLocalLsfStack = 'true'
  $env:DOTNET_PROCESSOR_COUNT = '2'
  (Get-Process -Id $PID).PriorityClass = 'BelowNormal'
  dotnet build tests/FixedMathSharp.Benchmarks/FixedMathSharp.Benchmarks.csproj -c Release -f net8.0 -p:UseLocalLsfStack=true
  dotnet tests/FixedMathSharp.Benchmarks/bin/Release/net8.0/FixedMathSharp.Benchmarks.dll vector2d --filter '*TryTransformScaledPointCentered*' '*TryTransformScaledPointOffset*' --launchCount 2 --warmupCount 5 --iterationCount 15 --iterationTime 500 --affinity 3 --exporters json --artifacts artifacts/benchmarks/refinement4-transform-before
  ```

  Before/after logs and exported statistics are retained in the sibling Gravitas
  repository under
  `artifacts/grv-benchmark-023/refinement4-transform-{before,after}`.

- **Integrated limit:** The initial math-only Gravitas consumer comparison
  measures the complete 1024-pair circle step at 36.543975 +/- 0.468481 ms
  before and 34.223361 +/- 0.549934 ms after. The automatic-grounding control,
  which does not perform this centered transform work, instead changes from
  9.478350 +/- 0.121474 ms to 9.963933 +/- 0.202656 ms. Both report 0 B/op. A
  second matched pair measures 39.031101 +/- 0.605361 ms before and 33.779813
  +/- 0.583872 ms after, with the grounding control at 9.926890 +/- 0.167635 /
  9.767688 +/- 0.210000 ms (overlapping intervals). All summaries report 0 B/op.
  The initial after grounding capture has one raw child record with 24,624
  allocated bytes over 53 operations, despite the final-launch zero summary.
  Both repeat captures have exact zero raw allocated bytes and collections in
  every child; the initial exception is retained. Both full-step pairs improve,
  but baseline variation makes a single precise percentage inappropriate.
  Preserve both captures; no simulation-budget threshold has been accepted.
  Repetition uses the same protocol and `refinement4-math-repeat-{before,after}`
  artifact directories.
- **Validation:** All 16 focused `ScaledCompositeTransformTests` pass in Release
  before the change and in Release/ReleaseLean afterward with
  `-p:UseLocalLsfStack=true`. New characterization covers both public overloads,
  full-domain origins/scales/yaw, and nonzero-displacement rotation and atomic
  overflow controls. Both benchmark captures exit successfully. Full local-stack
  solution builds and all 4140/4119 core tests plus 49 Chronicler tests per
  configuration pass without skips. The owning core/FluentAssertions raw
  captures cover 52678/52678 sequence points, 12142/12142 branches and 3935/3935
  methods in Release, and 52771/52771, 12142/12142 and 3931/3931 in ReleaseLean.
  Captures use `refinement4-FixedMathSharp-<configuration>-*` in the sibling
  Gravitas artifact directory. Rendered owning core/FluentAssertions reports
  confirm 100% lines, branches and fully covered methods with the same counts;
  independently filtered Chronicler reports cover 85/85 lines, 12/12 branches
  and 18/18 methods in each configuration. The raw partial math dependency
  capture from the Chronicler suite is not merged over the owning core report.
  DocFX passes with warnings as errors, and API resources, repository actions
  and local links are verified in `refinement4-FixedMathSharp-docfx.log`. No
  coverage or allocation gate changed.
- **Compatibility:** Release FixedMathSharp first, then validate Gravitas
  against that released package. The current evidence uses sibling source.

### Unit-interval radial distance endpoint evaluation

- **Status:** Complete for review, 2026-10-02; coordinated with Gravitas
  GRV-Benchmark-023's automatic grounding experiment.
- **Change:** The existing bounded distance solver uses widened sums for the
  signs of `C`, `A + 2B + C`, `B`, and `A + B` on `[0, 1]`. These have the same
  signs as its general rational endpoint polynomial/derivative evaluations.
  Other intervals, discriminants, roots, rounding and caller-supplied distance
  mapping are unchanged. Circle, sphere, capsule-cap and rounded-cylinder-cap
  consumers share the existing owner; there is no new public API or friendship.
- **Matched controls:** At scales 1/100000, circle intervals change from 3828.9
  +/- 18.00 / 5455.9 +/- 27.68 ns to 3304.82 +/- 17.454 / 4921.34 +/- 24.061 ns.
  Sphere intervals change from 3866.7 +/- 30.14 / 5514.1 +/- 69.26 ns to 3302.94
  +/- 26.690 / 4980.02 +/- 53.401 ns. Moving-away circle misses change from
  539.1 +/- 3.72 / 554.3 +/- 17.01 ns to 87.88 +/- 1.661 / 89.89 +/- 0.490 ns;
  sphere misses change from 576.6 +/- 7.16 / 569.5 +/- 5.26 ns to 120.68 +/-
  1.388 / 122.01 +/- 0.208 ns. All eight rows report 0 B/op. Error is half the
  99.9% confidence interval.
- **Integrated limit:** Gravitas's corrected-pose 1024-pair automatic probes
  improve 7.0% with this math change alone. Its math-only full-step confidence
  intervals overlap; do not infer an isolated full-step speedup.
- **Reproduce:** Compare the historical .NET 8 baseline `00a38bd` with
  `6789c09`. Set `UseLocalLsfStack=true` and `DOTNET_PROCESSOR_COUNT=2` in the
  environment, build the Release benchmark project with
  `-p:UseLocalLsfStack=true -m:1 -p:BuildInParallel=false`, then run
  `finite-axis-intersection --filter '*Circle2DDistanceInterval*' '*Sphere3DDistanceInterval*' '*MovingAwayDistanceInterval*' --launchCount 2 --warmupCount 5 --iterationCount 15 --iterationTime 250 --affinity 3 --exporters json`
  through the compiled DLL. Captures use Windows 11, i7-9700K, SDK 10.0.302,
  runtime 8.0.29 and BenchmarkDotNet 0.15.8. The source baseline is `00a38bd`;
  results are retained in the sibling Gravitas repository under
  `artifacts/grv-benchmark-023/refinement-math-before-verified` and
  `refinement-math-after`. Keep the raw moving-away multimodality warnings.
- **Compatibility:** Release FixedMathSharp first, then validate Gravitas
  against that released package. The current evidence uses sibling source.
- **Validation:** Local-stack Release/ReleaseLean solution builds cover both
  target frameworks with no warnings/errors. All 4138/4117 core tests and 49
  Chronicler tests per configuration pass with no failures/skips. Exact covered
  sequence points/branches/methods are 52675/12138/3935 in Release and
  52768/12138/3931 in Lean, each equal to its total. Gravitas also passes both
  suites with 100% reachable coverage. No exclusion or allocation gate changes
  were made; independent review finds no actionable issue. Logs, TRX and raw
  coverage are retained under the sibling Gravitas repository's
  `artifacts/grv-benchmark-023/refinement-<repository>-<configuration>-*`.
  Rendered reports use core/FluentAssertions from the core suite and Chronicler
  from its owning suite (85/85 lines, 12/12 branches, 18/18 fully covered
  methods). A merged partial dependency capture lost three covered lines in
  Lean's rendered aggregation; the complete raw and core-only rendered reports
  remain 100%. Raw captures and the failed merged-format control are preserved.
  All 463 Short smoke cases complete with successful child exits and populated
  statistics (one launch, three warmups, three 10-ms iterations); all 62
  finite-axis controls report zero allocation. Short timings are smoke evidence
  only. Both repositories' DocFX, API resources and local-link checks pass.

### General triangle/capsule-slab rim contacts need throughput work

Completed 2026-10-02. Exact affine admission skips unnecessary charts and
retains classification, ranking, and ties. Matched complete-solver means
improved from 1,674.863 to 804.258 µs. Both libraries passed Release/Lean
coverage and 459 benchmark children completed. Reopen with a shared root-proof
improvement, a representative simulation profile, or a reproduced regression.
[Completed comparisons and controls](done/2026-10-02-triangle-capsule-slab-contact-throughput.md).

### General rotated manifold and oblique primary box/cylinder contacts need throughput work

Completed 2026-10-01. Matched second-pass means improved from 1.194/1.759 ms to
1.137/1.394 ms with exact contacts and ties intact. Both libraries passed
Release/Lean coverage and 459 benchmark children completed. Edge and root proofs
still dominate. Reopen with a cheaper exact proof, a representative simulation
profile showing a shortfall, or a reproducible regression.
[Refinement evidence and rejected experiments](done/2026-10-01-box-cylinder-contact-throughput.md).

### Finite-shape benchmark native failures and allocation-counter discrepancies

Closed 2026-10-01 after hardening the launcher to show positive raw counters
behind a zero summary. A fresh 336-byte increase came from finalizer-thread
array-pool cleanup. No AV recurred in 487 captured children. The original fault
and historical 12,336-byte count remain unattributed. Reopen with a new dump and
matching binaries/PDBs or a reproducible workload allocation.
[Diagnostic record and capture procedure](done/2026-09-25-cylinder-pair-contact-design.md#benchmark-diagnostic-hardening-2026-10-01).

## Signal template

```markdown
### Signal title

- **Priority and status:** Critical | High | Medium | Low, with current state
- **Impact:** Affected workload and budget
- **Reproduction:** Revision, environment, configuration, fixture, and command
- **Measurement:** Expected and observed values, variance, and allocation data
- **Next action:** Smallest useful isolation step
```
