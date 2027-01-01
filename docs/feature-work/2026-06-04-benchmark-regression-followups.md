# Benchmark Regression Follow-Up Plan

**2027-01-01 · Baseline and triage complete. Publishing deferred.**
FixedMathSharp owns Phase 3 if the stack adopts public performance
snapshots. First confirm the intended audience, trusted runner, publication
budget and current workflow requirements. The proposal below is historical
and adds no gate to the next [release](../releasing.md). Continue routine
comparisons through the [benchmark guide](../benchmarking.md) and route
measured costs to the [benchmark backlog](benchmark-signal-hardening-backlog.md).

Follow the [repository evidence rules](../../AGENTS.md#experimental-design-and-evidence-bar).
Reproduce and isolate defects, add regression tests before changing the
runtime and verify each phase before closing it.

**Goal:** Convert the completed benchmark scaffold into repeatable performance
regression practice without adding noisy CI gates or unsupported optimization
claims.

**Architecture:** Keep `tests/FixedMathSharp.Benchmarks` as the evidence lab,
keep `docs/feature-work/issue-tracker.md` as the tooling/correctness issue
queue, and use full `Release` BenchmarkDotNet artifacts for performance claims.
Short in-process runs remain smoke checks only.

**Tech Stack:** `netstandard2.1` and `net10.0` runtime targets, .NET 10
BenchmarkDotNet runner, xUnit, MemoryPack, System.Text.Json, `Release`, and
`ReleaseLean`.

---

## Phase 1: Capture A Fresh Full Baseline

**Files:**

- Review: `tests/FixedMathSharp.Benchmarks/README.md`
- Review: `BenchmarkDotNet.Artifacts/results/`

- [x] Run a full `Release` benchmark export after the Phase 1-6 scaffold changes
      are committed.
- [x] Preserve the JSON artifacts under a dated local archive or agreed docs
      location.
- [x] Record the SDK/runtime, OS, CPU, power mode, and command used.
- [x] Do not compare against short in-process smoke numbers.

Phase 1 result on 2026-06-04: completed. The full `Release` run executed 136
benchmarks in 00:52:05 and exited successfully.

Historical verification (.NET 8):

```bash
dotnet build tests/FixedMathSharp.Benchmarks/FixedMathSharp.Benchmarks.csproj -c Release -f net8.0
dotnet tests/FixedMathSharp.Benchmarks/bin/Release/net8.0/FixedMathSharp.Benchmarks.dll all --exporters json
```

For a new baseline on the current .NET 10 targets, use the
[current benchmark guide](../../tests/FixedMathSharp.Benchmarks/README.md).

## Phase 2: Compare And Prioritize Real Hot Spots

**Files:**

- Review: `BenchmarkDotNet.Artifacts/results/*-report-github.md`
- Review: `docs/feature-work/issue-tracker.md`

- [x] Compare speed, allocation, GC counts, branch/data movement, and
      algorithmic complexity by subsystem.
- [x] Separate intentional serialization payload allocation from accidental
      hot-path allocation.
- [x] Promote confirmed defects or tooling failures to
      `docs/feature-work/issue-tracker.md`.
- [x] Create focused optimization plans only for measured bottlenecks with a
      clear correctness test strategy.

Phase 2 result on 2026-06-04: completed. The full baseline confirmed that most
runtime hot paths are allocation-free; the only non-serialization allocation was
`BoundsBenchmarks.FrustumCreateFromMatrix` at 165,888 B per benchmark operation,
which comes from `FixedBoundFrustum` being a sealed reference type with internal
arrays. Serialization allocation was classified separately as payload/serializer
cost. Measured optimization follow-up work was extracted to
[the hotspot plan](done/2026-06-04-benchmark-hotspot-optimization-plan.md).
`FMS-Issue-008` was updated for the BenchmarkDotNet generated-project restore
case discovered while capturing the baseline.

## Phase 3: Publish A Bencher Release Snapshot

**Deferred.** The [original proposal](https://github.com/mrdav30/FixedMathSharp/blob/d35a8113e6813c0150aa8c41587e5d1b0104cf9e/docs/feature-work/2026-06-04-benchmark-regression-followups.md#phase-3-publish-a-bencher-release-snapshot)
preserves the sample workflow, image and runner design, candidate
selections and historical 240-second target within a 300-second job.

If public snapshots are requested, recheck the provider, time limit,
credentials policy and current .NET toolchain first. Publish only after
the trusted `main` build succeeds. Identify the exact tested commit,
build dependencies into the image and validate a representative subset
against the full local suite. Record the machine, selection, exclusions,
runtime, measured duration and exported report before publicizing it.
Keep pull requests on the existing build and test checks. Snapshot
timings remain informational.

## Related Issue Tracker Items

- Resolved on 2026-06-04: `FMS-Issue-005`, `FMS-Issue-006`, and `FMS-Issue-008`
  were closed by making coverage opt-in for local test runs and isolating
  intermediate/NuGet assets by host platform and configuration, with a
  generated-project exception for BenchmarkDotNet boilerplate projects.
