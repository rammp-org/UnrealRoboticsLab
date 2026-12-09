# Master Build Script for URLab Third-Party Dependencies (Windows)
#
# Builds CoACD, MuJoCo, MjShim and libzmq into third_party/install/ by running
# each one's build.ps1, next to this script. Run it as a script file, from any
# folder, e.g. from the project's:
#
#   .\Plugins\UnrealRoboticsLab\third_party\build_all.ps1
#
# or, where PowerShell's execution policy blocks scripts:
#
#   powershell -ExecutionPolicy Bypass -File <URLab>\third_party\build_all.ps1
#
# Each dep's build.ps1 will sync its submodule (third_party/<dep>/src) to the
# SHA URLab expects before building. Pass -NoSubmoduleSync to skip the sync
# across all deps, e.g. when iterating on a submodule locally.
param(
    [switch]$NoSubmoduleSync
)

# Order matters: MjShim is URLab's own and links against the MuJoCo installed
# before it.
$Deps = @("CoACD", "MuJoCo", "MjShim", "libzmq")

function Get-BuildAllUsage([string] $ScriptPath) {
    if (-not $ScriptPath) { $ScriptPath = "<URLab>\third_party\build_all.ps1" }
    return @"

How to run it: as a script file, from a complete URLab checkout, in any folder:
    & "$ScriptPath"
or, where PowerShell's execution policy blocks scripts:
    powershell -ExecutionPolicy Bypass -File "$ScriptPath"
<URLab> is the plugin's folder (Plugins\UnrealRoboticsLab, or wherever the
project keeps it), cloned with its submodules.
"@
}

# Everything is found from this script's own folder. $PSScriptRoot is empty
# when the script's text was pasted into a console or run from a string, and
# then there is nothing to find the build scripts from.
if (-not $PSScriptRoot) {
    throw ("build_all.ps1 has to run as a script file, so that it can find the dependency build scripts next to it; " +
        "it was not (pasted into a console, or run from a string)." + (Get-BuildAllUsage ""))
}

# Check every dependency's script before building anything, so that a copy of
# this script outside a URLab checkout stops here instead of reporting success
# for builds that never ran.
$Missing = @($Deps | Where-Object { -not (Test-Path (Join-Path $PSScriptRoot "$_\build.ps1")) })
if ($Missing.Count -gt 0) {
    $Paths = ($Missing | ForEach-Object { "    " + (Join-Path $PSScriptRoot "$_\build.ps1") }) -join "`n"
    throw ("build_all.ps1 cannot find the build script of $($Missing -join ', '), which it expects next to it:`n$Paths`n" +
        "This copy of build_all.ps1 is not in the third_party folder of a complete URLab checkout. " +
        "Run the one in your URLab checkout instead, or restore the missing files there (git checkout -- third_party)." +
        (Get-BuildAllUsage ""))
}

$InstallDir = Join-Path $PSScriptRoot "install"
$BuildType = "Release"

if (-not (Test-Path $InstallDir)) { New-Item -ItemType Directory -Path $InstallDir | Out-Null }

Write-Host "Starting Unified Build Process..." -ForegroundColor Cyan
Write-Host "Building into $InstallDir" -ForegroundColor Gray

$SharedArgs = @{ InstallDir = $InstallDir; BuildType = $BuildType }
if ($NoSubmoduleSync) { $SharedArgs["NoSubmoduleSync"] = $true }

# Each script runs from its own folder. A failure stops the run (the scripts
# throw), and the caller's folder is restored either way.
$CallerLocation = Get-Location
try {
    foreach ($Dep in $Deps) {
        Write-Host "`n--- Building $Dep ---" -ForegroundColor Yellow
        Set-Location (Join-Path $PSScriptRoot $Dep)
        & (Join-Path $PSScriptRoot "$Dep\build.ps1") @SharedArgs
    }
} finally {
    Set-Location $CallerLocation
}

Write-Host "`nAll builds completed! check the 'install' folder: $InstallDir" -ForegroundColor Green
