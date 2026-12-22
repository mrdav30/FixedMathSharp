# Contributing to FixedMathSharp

Check [existing issues](https://github.com/mrdav30/FixedMathSharp/issues) before
opening a report. Include the package version and variant, platform and .NET
version, expected and actual behavior, and a minimal reproduction. Use raw
`Fixed64` values when rounding, overflow, or determinism matters. Discuss large
API, architecture, or serialization changes before implementing them.

See [Support](.github/SUPPORT.md) for help and [Security](SECURITY.md) for
private reports. Follow the [Code of Conduct](CODE_OF_CONDUCT.md).

## Build and test

Clone the repository and use the .NET 10 SDK selected by
[global.json](global.json). From the repository root, build and test with
published dependencies.

```bash
dotnet build FixedMathSharp.slnx --configuration Release
dotnet test FixedMathSharp.slnx --configuration Release --no-build
```

Repeat with `ReleaseLean` for changes to runtime APIs, serialization, project
references, or packaging. Add regression tests for defects and cover affected
rounding, overflow, ordering, and serialization contracts. The core and
Chronicler test projects use blocking GC to keep allocation checks reliable. See
the [benchmark quick start](tests/FixedMathSharp.Benchmarks/README.md) when
changing a measured hot path.

### Coordinated source development

For changes that span FixedMathSharp and Chronicler, place the checkouts side by
side and run the following command. Repeat it with `ReleaseLean`. Pass the same
properties to separate restore and build commands, and keep builds serial.

```powershell
dotnet test FixedMathSharp.slnx -c Release -p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true -m:1
```

The source graph includes Chronicler Core, Diagnostics, and the Lean shim as
needed. Keep `DisableTransitiveProjectReferences=true` when setting source mode
through the environment so explicit sibling assembly identities are preserved.
See
[branch-specific CI dependencies](docs/releasing.md#branch-specific-ci-dependencies).

### NativeAOT checks

The [native consumer](tests/Consumers/NativeAot) checks raw fixed-point layout
and complete step counts. It restores a local position with source-generated
JSON metadata, builds a parented transform, and verifies its local Chronicler
hash, world-space composition, and inverse behavior. Standard also checks frozen
MemoryPack bytes for a scalar, matrix, curve, and Chronicler collections with
explicit formatter registration.

Run each operation in a fresh process so a save cannot prime a load. For
example, on Windows with published dependencies, run the following commands.

```powershell
dotnet publish tests/Consumers/NativeAot/NativeAot.csproj -c Release -r win-x64 -p:GeneratePackageOnBuild=false -o artifacts/native
if ($LASTEXITCODE) { throw "NativeAOT publish failed" }
foreach ($case in 'math', 'load', 'save', 'binary-load', 'binary-save') {
    ./artifacts/native/NativeAot.exe $case
    if ($LASTEXITCODE) { throw "NativeAOT $case failed" }
}
```

Repeat with `ReleaseLean` and only `math`, `load`, and `save`. For Linux use
`linux-x64` and `./artifacts/native/NativeAot`. For sibling sources, pass both
source properties and `-m:1` as above. The
[build workflow](.github/workflows/build-and-test.yml) fails on trimming and
NativeAOT warnings from FixedMathSharp and its Chronicler companion. Inspect
dependency warnings separately.

## Coverage gate

CI requires 100% reported line, branch, and executable-method coverage for
`FixedMathSharp` and `FixedMathSharp.FluentAssertions` in Release and
ReleaseLean. The Chronicler companion tests run separately. Use fresh coverage
results for each configuration.

```powershell
dotnet test tests/FixedMathSharp.Tests/FixedMathSharp.Tests.csproj -c Release --collect:"XPlat Code Coverage" --settings tests/FixedMathSharp.Tests/coverlet.runsettings --results-directory artifacts/coverage/Release
./.assets/scripts/assert-full-coverage.ps1 -CoverageDirectory artifacts/coverage/Release
```

Repeat with `ReleaseLean` in the configuration and both result paths. Cover
reachable behavior or prove a branch unreachable and remove it. See the
[complexity policy](docs/complexity-exceptions.md#policy).

## Documentation and formatting

Update XML comments and the relevant guides in
[docs/site/guides](docs/site/guides) when changing a public contract. Put
upgrade steps in [Migration](docs/MIGRATION.md). After a Release build, generate
and open `docs/site/obj/_site/index.html`.

```bash
dotnet tool restore
dotnet tool run docfx docs/site/docfx.json --warningsAsErrors
```

DocFX uses Release `net10.0` assemblies and their XML documentation. Check
rendered overloads, examples, and links. Check the emitted XML for any
target-specific API. See the [Pages workflow](.github/workflows/coverage.yml)
for the assembled-site checks.

Run formatting checks with the selected SDK and Node.js/npm.

```bash
dotnet format FixedMathSharp.slnx --severity error --verify-no-changes
npx --yes prettier@3.9.5 --check .
```

To apply fixes, remove `--verify-no-changes` or use the same pinned Prettier
command with `--write <paths>`. In source mode, set both source properties in
the formatter's environment. Follow
[AGENTS.md](AGENTS.md#file-layout-and-cleanup) for source layout and license
headers.

## Pull requests

Use the [pull request template](.github/PULL_REQUEST_TEMPLATE.md). Keep the diff
focused, link related issues, and report the checks and results. Call out
changes to APIs, replay results, package compatibility, and persisted data. Keep
generated build, test, coverage, package, and benchmark output out of the PR.

See [Releasing FixedMathSharp](docs/releasing.md) for versioning and publishing.
