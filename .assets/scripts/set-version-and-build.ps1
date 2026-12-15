param([string]$OutputDirectory = 'artifacts/releases')

$ErrorActionPreference = 'Stop'
$solutionRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path

function Assert-ReleaseOutput {
    param($Directory, $Project, $Version, [bool]$Lean)

    $assembly = [Reflection.AssemblyName]::GetAssemblyName((Join-Path $Directory "$Project.dll"))
    if ($assembly.Name -ne $Project -or $assembly.Version.ToString() -ne $Version.AssemblySemVer) {
        throw "Unexpected assembly in $Directory. Found $($assembly.FullName)."
    }

    $deps = Get-Content -LiteralPath (Join-Path $Directory "$Project.deps.json") -Raw | ConvertFrom-Json
    $libraries = $deps.libraries.PSObject.Properties.Name
    if ($libraries -notcontains "$Project/$($Version.MajorMinorPatch)" -or $libraries -match 'local-lsf') {
        throw "Expected $Project $($Version.MajorMinorPatch) and published dependencies in $Directory."
    }

    $hasShim = [bool]($libraries -like 'Chronicler.MemoryPackShim/*')
    $hasMemoryPack = [bool]($libraries -like 'MemoryPack.Core/*')
    if ($hasShim -ne $Lean -or $hasMemoryPack -eq $Lean) {
        throw "Unexpected MemoryPack dependencies in $Directory."
    }
}

Push-Location -LiteralPath $solutionRoot
try {
    $json = dotnet-gitversion -output json -nofetch
    if ($LASTEXITCODE -ne 0) { throw 'GitVersion failed.' }
    $version = $json | ConvertFrom-Json
    if ($version.MajorMinorPatch -notmatch '^\d+\.\d+\.\d+$' -or !$version.AssemblySemVer -or
        !$version.AssemblySemFileVer -or !$version.InformationalVersion) {
        throw 'GitVersion returned incomplete release metadata.'
    }

    # Command-line properties override any source-development settings inherited from the shell.
    $buildArgs = @(
        '-p:UseLocalLsfStack=false'
        '-p:DisableTransitiveProjectReferences=false'
        '-m:1'
        '-p:BuildInParallel=false'
        "-p:GitVersion_FullSemVer=$($version.MajorMinorPatch)"
        "-p:GitVersion_AssemblySemVer=$($version.AssemblySemVer)"
        "-p:GitVersion_AssemblySemFileVer=$($version.AssemblySemFileVer)"
        "-p:GitVersion_InformationalVersion=$($version.InformationalVersion)"
    )

    $projects = 'FixedMathSharp', 'FixedMathSharp.Chronicler', 'FixedMathSharp.FluentAssertions'
    $artifacts = New-Item -ItemType Directory -Path (Join-Path $solutionRoot 'artifacts') -Force
    $stage = New-Item -ItemType Directory -Path (Join-Path $artifacts.FullName ".release-$([guid]::NewGuid())")
    try {
        foreach ($config in 'Release', 'ReleaseLean') {
            $lean = $config -eq 'ReleaseLean'
            $build = Join-Path $stage.FullName $config
            dotnet build FixedMathSharp.slnx -c $config --artifacts-path $build "-p:DisableMemoryPack=$lean" @buildArgs
            if ($LASTEXITCODE -ne 0) { throw "$config build failed." }

            $label = $config.ToLowerInvariant()
            foreach ($project in $projects) {
                foreach ($framework in 'netstandard2.1', 'net10.0') {
                    $directory = Join-Path $build "bin/$project/${label}_$framework"
                    Assert-ReleaseOutput $directory $project $version $lean
                    $name = "$project-v$($version.MajorMinorPatch)-$framework-$label.zip"
                    Compress-Archive -Path "$directory/*" -DestinationPath (Join-Path $stage.FullName $name)
                }
            }
        }

        # A failed build, validation or compression must leave previous release files alone.
        $archives = @(Get-ChildItem -LiteralPath $stage.FullName -File -Filter '*.zip')
        if ($archives.Count -ne 12) { throw "Expected 12 archives, found $($archives.Count)." }
        $output = New-Item -ItemType Directory -Path $OutputDirectory -Force
        Copy-Item -LiteralPath $archives.FullName -Destination $output.FullName -Force
        Write-Host "Created 12 archives for v$($version.MajorMinorPatch) in $($output.FullName)"
    }
    finally {
        if ($stage.Parent.FullName -eq $artifacts.FullName -and $stage.Name.StartsWith('.release-')) {
            Remove-Item -LiteralPath $stage.FullName -Recurse -Force
        }
    }
}
finally {
    Pop-Location
}
