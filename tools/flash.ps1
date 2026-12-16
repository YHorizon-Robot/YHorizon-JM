# Flash YHorizon-JM onto GD32F303 with OpenOCD (CMSIS-DAP / SWD).
# Prefer GigaDevice OpenOCD (`gd32f30x`). xPack/stock OpenOCD uses
# tools/openocd-gd32f303-stm32f1x.cfg (256 KB, no mass_erase).
# Usage:
#   .\tools\flash.ps1
#   .\tools\flash.ps1 -BuildBeforeFlash
#   .\tools\flash.ps1 -Preset YH_JM-debug
#   .\tools\flash.ps1 -Preset YH-JM-6012 -Erase
#
# -Erase wipes the whole 256 KB main flash (including the last four 2 KB pages:
# calibration, node id, mechanical zero) by address, then programs.
# stm32f1x turns one erase of every sector into mass_erase and waits 100 ms.
# GD32F303 chip erase outlives that. Split the range so it stays page erase.

param(
    [ValidateSet(
        'YH_JM', 'YH_JM-debug', 'YH_JM-factory',
        'YH-JM-6006', 'YH-JM-6012', 'YH-JM-4310',
        'YH_JM2', 'YH_JM2-debug', 'YH_JM2-factory'
    )]
    [string]$Preset = 'YH_JM',

    [string]$ElfFile = '',
    [string]$OpenOcdExe = '',
    [string]$OpenOcdScripts = '',
    [string]$ConfigFile = '',

    [Alias('Build')]
    [switch]$BuildBeforeFlash,
    [switch]$NoResetRun,
    [switch]$Erase
)

$ErrorActionPreference = 'Stop'
. "$PSScriptRoot\yhjm-env.ps1"
Import-YhjmToolsEnv

$Firmware = $script:FirmwareRoot

function Invoke-Native {
    param(
        [string]$Exe,
        [string[]]$Arguments
    )
    & $Exe @Arguments
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

$ocd = Find-YhjmOpenOcd
if ($OpenOcdExe -eq '') {
    if ($ocd) { $OpenOcdExe = $ocd.Exe }
}
if ($OpenOcdScripts -eq '') {
    if ($ocd) { $OpenOcdScripts = $ocd.Scripts }
}

$hasGd32 = $false
if ($ocd) { $hasGd32 = [bool]$ocd.HasGd32 }
if ($OpenOcdScripts) {
    $hasGd32 = Test-YhjmOpenOcdHasGd32 $OpenOcdScripts
}

if ($ConfigFile -eq '') {
    if ($hasGd32) {
        $ConfigFile = Join-Path $PSScriptRoot 'openocd-gd32f303.cfg'
    }
    else {
        $ConfigFile = Join-Path $PSScriptRoot 'openocd-gd32f303-stm32f1x.cfg'
    }
}

if ($ElfFile -eq '') {
    $ElfFile = Join-Path $Firmware "build\$Preset\YHorizon-JM.elf"
}

if ($BuildBeforeFlash) {
    $buildScript = Join-Path $PSScriptRoot 'build.ps1'
    if (-not (Test-Path -LiteralPath $buildScript)) {
        throw "Build script not found: $buildScript"
    }
    & $buildScript -Preset $Preset
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

if (-not $OpenOcdExe -or -not (Test-Path -LiteralPath $OpenOcdExe)) {
    throw "OpenOCD executable not found. Run .\tools\setup-env.ps1 or pass -OpenOcdExe."
}
if (-not $OpenOcdScripts -or -not (Test-Path -LiteralPath $OpenOcdScripts)) {
    throw "OpenOCD scripts directory not found. Run .\tools\setup-env.ps1 or pass -OpenOcdScripts."
}
if (-not (Test-Path -LiteralPath $ConfigFile)) {
    throw "OpenOCD config not found: $ConfigFile"
}
if (-not (Test-Path -LiteralPath $ElfFile)) {
    throw "ELF file not found: $ElfFile. Run .\tools\build.ps1 -Preset $Preset first."
}

$resolvedElf = (Resolve-Path -LiteralPath $ElfFile).Path
$elfForOpenOcd = $resolvedElf.Replace('\', '/')

# GD32F303CCT6 is 256 KB. The image linker region stops before the last four
# 2 KB pages, so plain "program" leaves them untouched.
$flashLength = '0x40000'

$commands = @(
    'tcl port disabled',
    'gdb port disabled'
)
# The sequence is a cfg file, not -c. xPack/MinGW OpenOCD splits -c on
# embedded quotes, so the space in "ERASE FAILED:" becomes argv "FAILED:".
$eraseCfg = $null
if ($Erase) {
    $eraseCfg = Join-Path ([System.IO.Path]::GetTempPath()) ("yhjm-flash-" + [guid]::NewGuid().ToString('n') + '.cfg')
    $flashBytes = [Convert]::ToInt32($flashLength, 16)
    $eraseSpans = @(@{ Addr = 0x08000000; Len = $flashBytes })
    if (-not $hasGd32) {
        $half = [int]($flashBytes / 2)
        $half -= ($half % 2048)
        $eraseSpans = @(
            @{ Addr = 0x08000000; Len = $half },
            @{ Addr = (0x08000000 + $half); Len = ($flashBytes - $half) }
        )
    }
    $eraseLines = @(
        'init',
        'reset init'
    )
    foreach ($span in $eraseSpans) {
        $spanAddr = '0x{0:X8}' -f $span.Addr
        $spanLen = '0x{0:X}' -f $span.Len
        $eraseLines += @(
            "if {[catch {flash erase_address $spanAddr $spanLen} msg]} {",
            '    echo "ERASE FAILED: $msg"',
            '    shutdown error',
            '}'
        )
    }
    $eraseLines += @(
        "if {[catch {flash write_image erase `"$elfForOpenOcd`"} msg]} {",
        '    echo "WRITE FAILED: $msg"',
        '    shutdown error',
        '}',
        "if {[catch {verify_image `"$elfForOpenOcd`"} msg]} {",
        '    echo "VERIFY FAILED: $msg"',
        '    shutdown error',
        '}'
    )
    if (-not $NoResetRun) {
        $eraseLines += 'reset run'
    }
    $eraseLines += 'shutdown'
    Set-Content -LiteralPath $eraseCfg -Value $eraseLines -Encoding Ascii
} elseif ($NoResetRun) {
    $commands += "program `"$elfForOpenOcd`" verify exit"
} else {
    $commands += "program `"$elfForOpenOcd`" verify reset exit"
}

$ocdArgs = @(
    '-s', $OpenOcdScripts,
    '-f', $ConfigFile
)
foreach ($command in $commands) {
    $ocdArgs += @('-c', $command)
}
if ($eraseCfg) {
    $ocdArgs += @('-f', $eraseCfg)
}

Write-Host "Preset: $Preset"
Write-Host "ELF: $resolvedElf"
Write-Host "OpenOCD: $OpenOcdExe"
if ($Erase) {
    Write-Host "Flash: erase 0x08000000+$flashLength (calibration pages included), then program+verify"
} elseif ($hasGd32) {
    Write-Host "Flash: gd32f30x program+verify (image pages only)"
} else {
    Write-Host "Flash: stm32f1x fallback program+verify (image pages only)"
}

try {
    Invoke-Native -Exe $OpenOcdExe -Arguments $ocdArgs
    Write-Host "OK: flashed $resolvedElf"
} finally {
    if ($eraseCfg -and (Test-Path -LiteralPath $eraseCfg)) {
        Remove-Item -LiteralPath $eraseCfg -Force
    }
}
