#Requires -Version 5.1

[CmdletBinding()]
param(
    [Parameter(Mandatory)]
    [string]$EngineRoot,

    [Parameter(Mandatory)]
    [string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'

$versionPath = Join-Path $EngineRoot 'Engine\Build\Build.version'
$uatPath = Join-Path $EngineRoot 'Engine\Build\BatchFiles\RunUAT.bat'
$engineVersion = Get-Content -LiteralPath $versionPath -Raw | ConvertFrom-Json
$engineMinor = '{0}.{1}' -f $engineVersion.MajorVersion, $engineVersion.MinorVersion
$packageEngineVersion = "$engineMinor.0"
$archiveName = "RealtimeDestruction_UE$engineMinor.zip"

$repoRoot = Split-Path -Parent $PSScriptRoot
$pluginPath = Join-Path $repoRoot 'RealtimeDestruction\RealtimeDestruction.uplugin'
if (-not (Test-Path -LiteralPath $uatPath -PathType Leaf)) {
    throw "RunUAT.bat was not found at $uatPath."
}

$archivePath = Join-Path $OutputDirectory $archiveName
if (Test-Path -LiteralPath $archivePath) {
    throw "Archive already exists at $archivePath. Choose another output directory."
}

$tempRoot = (Get-Item -LiteralPath ([System.IO.Path]::GetTempPath())).FullName
$stagingName = 'RDM-' + [guid]::NewGuid().ToString('N').Substring(0, 8)
$stagingDirectory = Join-Path $tempRoot $stagingName
$packageDirectory = Join-Path $stagingDirectory 'Package'
New-Item -ItemType Directory -Path $stagingDirectory | Out-Null

try {
    & $uatPath BuildPlugin "-Plugin=$pluginPath" "-Package=$packageDirectory" -TargetPlatforms=Win64 -Unattended
    if ($LASTEXITCODE -ne 0) {
        throw "BuildPlugin failed with exit code $LASTEXITCODE."
    }

    $descriptorPath = Join-Path $packageDirectory 'RealtimeDestruction.uplugin'
    $descriptor = Get-Content -LiteralPath $descriptorPath -Raw | ConvertFrom-Json
    if ($descriptor.EngineVersion -ne $packageEngineVersion) {
        throw "Expected package engine version $packageEngineVersion, found $($descriptor.EngineVersion)."
    }

    $packageItems = Get-ChildItem -LiteralPath $packageDirectory |
        Where-Object { $_.Name -notin @('Binary', 'Binaries', 'Intermediate') }
    $stagedArchive = Join-Path $stagingDirectory $archiveName
    Compress-Archive -LiteralPath $packageItems.FullName -DestinationPath $stagedArchive

    New-Item -ItemType Directory -Path $OutputDirectory -Force | Out-Null
    Move-Item -LiteralPath $stagedArchive -Destination $archivePath
    Write-Output (Get-Item -LiteralPath $archivePath).FullName
}
finally {
    $resolvedStagingDirectory = (Resolve-Path -LiteralPath $stagingDirectory).ProviderPath
    if ($resolvedStagingDirectory -eq $stagingDirectory) {
        Remove-Item -LiteralPath $resolvedStagingDirectory -Recurse -Force
    }
}
