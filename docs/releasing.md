# Releasing FixedMathSharp

## Choose and verify the version

GitVersion derives the version from the release history. In
[`GitVersion.yml`](../GitVersion.yml), `feat:` requests a minor increment,
`fix:` and `perf:` request a patch, and a breaking header such as `feat(api)!:`
or a `BREAKING CHANGE:` or `BREAKING-CHANGE:` footer requests a major increment.
Optional scopes and existing `+semver:` directives are supported. GitVersion
evaluates changes since the version source. The default increment on `main` is
Patch.

Preview the version with the global `GitVersion.Tool` from the repository root.

```powershell
dotnet-gitversion -output json -nofetch
```

Use `MajorMinorPatch` for stable packages and the release tag. `FullSemVer` can
include a prerelease suffix. Let GitVersion set the package version.

## Branch-specific CI dependencies

Develop pushes and PRs targeting `develop` use a pinned Chronicler checkout in
the [build-and-test workflow](../.github/workflows/build-and-test.yml). Main and
other branches use published dependencies. A PR from `develop` into `main`
validates the package graph. Source builds run serially with
`DisableTransitiveProjectReferences=true` to retain explicit assembly
identities. CI separates source and package NuGet caches and checks Release and
ReleaseLean on Windows and Linux.

Before promotion, verify the intended upstream releases on NuGet, update package
references and the relevant source revision, and validate both configurations
with published dependencies. Confirm the restored versions for core,
diagnostics, and the Lean shim and inspect the generated package dependencies
for both target frameworks. Source builds use `0.0.0-fms-local-lsf` and
`0.0.0-chronicler-local-lsf` package identities with `0.0.0.0` assembly/file
versions for source coordination.

Record upgrade steps in [Migration](MIGRATION.md). For coordinated Gravitas
internal ABI changes, release FixedMathSharp first and revalidate Gravitas
against that exact published package before releasing it.

## Publish packages and documentation

Promote the reviewed changes, verify the release commit, and create the matching
`v<MajorMinorPatch>` tag. Publishing its GitHub release starts the
[NuGet workflow](../.github/workflows/publish-nuget.yml). It checks the tag
against GitVersion, validates all six standard and Lean package and symbol
package pairs, and pushes through NuGet trusted publishing. To retry, dispatch
the workflow with the existing tag.

After NuGet succeeds, the
[Discord workflow](../.github/workflows/github-release-to-discord.yml) announces
the published GitHub release. Configure the channel webhook as the `WEBHOOK_URL`
repository Actions secret. A successful retry can post another announcement.

A successful `main` push runs the
[Pages workflow](../.github/workflows/coverage.yml) after build and test. It
publishes the DocFX site with the coverage report. Check the
[published documentation](https://mrdav30.github.io/FixedMathSharp/) and the
package pages after the workflows finish.

## Build local release archives

Run the archive script from the repository root with the pinned SDK and
`GitVersion.Tool` on `PATH`. Check the local branch, commit and tags first.
The script uses the local GitVersion history without fetching.

```powershell
./.assets/scripts/set-version-and-build.ps1
```

The script builds Release and ReleaseLean serially against published
dependencies, even from a shell configured for local LSF development. Each
profile has its own temporary restore and build outputs. The script checks
assembly and dependency versions, rejects local LSF identities and verifies
the MemoryPack or Lean shim dependency before archiving.

Expect 12 ZIPs for three libraries, two frameworks and two profiles. Both
builds and all archive checks must succeed before copying any ZIPs into
`artifacts/releases/`. A successful run replaces matching filenames. To
review a candidate separately, pass `-OutputDirectory artifacts/candidate`.
Relative paths start at the solution root. The final copy replaces files
individually. If it fails, rerun into an empty directory and verify the
complete set before attaching archives to the release.
