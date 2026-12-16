# Build YHorizon-JM firmware on Windows (CLion cmake/ninja, CubeIDE ARM GCC).
# Usage: .\tools\build.ps1 [-Preset YH_JM]
# Run .\tools\setup-env.ps1 first on a new machine.

[CmdletBinding()]
param(
    [ValidateSet(
        'YH_JM', 'YH_JM-debug', 'YH_JM-factory',
        'YH-JM-6006', 'YH-JM-6012', 'YH-JM-4310',
        'YH_JM2', 'YH_JM2-debug', 'YH_JM2-factory'
    )]
    [string]$Preset = 'YH_JM'
)

$ErrorActionPreference = 'Stop'
. "$PSScriptRoot\yhjm-env.ps1"
Import-YhjmToolsEnv

$Firmware = $script:FirmwareRoot

function Find-Cmake {
    $exe = Find-YhjmCmake
    if ($exe) { return $exe }
    throw "cmake not found. Run .\tools\setup-env.ps1 (or install CLion / CMake)."
}

$cmake = Find-Cmake
Write-Host "cmake: $cmake"

Push-Location $Firmware
try {
    & $cmake --preset $Preset
    if ($LASTEXITCODE -ne 0) { throw "cmake configure failed ($LASTEXITCODE)" }
    & $cmake --build --preset $Preset
    if ($LASTEXITCODE -ne 0) { throw "cmake build failed ($LASTEXITCODE)" }
    Write-Host "OK: $Firmware\build\$Preset\YHorizon-JM.elf"
}
finally {
    Pop-Location
}
