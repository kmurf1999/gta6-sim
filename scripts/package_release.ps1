param(
    [string]$Version = "1.0.0",
    [string]$BuildDir = "build/windows-msvc-release",
    [string]$OutDir = "dist"
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
Push-Location $RepoRoot

try {
    $AsiPath = Join-Path $BuildDir "gta6_sim.asi"
    if (-not (Test-Path $AsiPath)) {
        throw "Missing release binary '$AsiPath'. Run 'cmake --build $BuildDir --parallel' first."
    }

    $StageDir = Join-Path $OutDir "stage-v$Version"
    $ZipPath = Join-Path $OutDir "gta6-sim-v$Version.zip"
    if (Test-Path $StageDir) { Remove-Item -Recurse -Force $StageDir }
    if (Test-Path $ZipPath) { Remove-Item -Force $ZipPath }

    $PluginsDir = Join-Path $StageDir "plugins"
    $CfgDst = Join-Path $PluginsDir "configs"
    New-Item -ItemType Directory -Force -Path $PluginsDir, $CfgDst | Out-Null

    # 1. Copy compiled plugin binary
    Copy-Item -Force $AsiPath (Join-Path $PluginsDir "gta6_sim.asi")

    # 2. Copy TOML configs (global_defaults, classes, cars, hardware) — omit optional WAV audio
    #    files so the release archive stays lightweight and 100% self-contained.
    Copy-Item -Force "configs/global_defaults.toml" $CfgDst
    Copy-Item -Recurse -Force "configs/classes" (Join-Path $CfgDst "classes")
    Copy-Item -Recurse -Force "configs/cars" (Join-Path $CfgDst "cars")
    New-Item -ItemType Directory -Force -Path (Join-Path $CfgDst "hardware") | Out-Null
    Copy-Item -Force "configs/hardware/g920_default.toml" (Join-Path $CfgDst "hardware/g920_default.toml")

    # 3. Copy user docs & license
    Copy-Item -Force "README.md" (Join-Path $StageDir "README.txt")
    if (Test-Path "LICENSE") {
        Copy-Item -Force "LICENSE" (Join-Path $StageDir "LICENSE")
    }

    New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
    Compress-Archive -Path (Join-Path $StageDir "*") -DestinationPath $ZipPath -CompressionLevel Optimal
    Remove-Item -Recurse -Force $StageDir

    $Hash = (Get-FileHash -Algorithm SHA256 $ZipPath).Hash
    $AsiHash = (Get-FileHash -Algorithm SHA256 $AsiPath).Hash
    $SizeKb = [Math]::Round((Get-Item $ZipPath).Length / 1KB, 1)

    Write-Host "Release package created: $ZipPath ($SizeKb KB)"
    Write-Host "ZIP SHA-256 : $Hash"
    Write-Host "ASI SHA-256 : $AsiHash"
} finally {
    Pop-Location
}
