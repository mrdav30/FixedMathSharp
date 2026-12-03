# FixedMathSharp Benchmarks

Use these BenchmarkDotNet workloads to measure FixedMathSharp math, geometry,
formatting, and serialization with deterministic fixtures. Use the .NET 10 SDK
selected by `global.json` and run from the repository root.

```bash
dotnet build tests/FixedMathSharp.Benchmarks/FixedMathSharp.Benchmarks.csproj -c Release -f net10.0
dotnet tests/FixedMathSharp.Benchmarks/bin/Release/net10.0/FixedMathSharp.Benchmarks.dll list
dotnet tests/FixedMathSharp.Benchmarks/bin/Release/net10.0/FixedMathSharp.Benchmarks.dll vector3d -j Short
```

Replace `vector3d` with an alias from `list`, or use `all -j Short` for a full
smoke run. For throughput or allocation claims, compare matched full Release
runs and inspect each expected child result.

- [Benchmarking guide](../../docs/benchmarking.md) for captures, fixture
  selection, and diagnostics
- [Benchmark backlog](../../docs/feature-work/benchmark-signal-hardening-backlog.md)
  for measured signals
- [Published guides](https://mrdav30.github.io/FixedMathSharp/guides/index.html)
  and
  [API reference](https://mrdav30.github.io/FixedMathSharp/api/FixedMathSharp.html)
  for behavior and contracts
