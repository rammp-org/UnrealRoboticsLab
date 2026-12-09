# MSVC environment for URLab's native Windows builds. Dot-source it from a
# build script, call Enter-UnrealMsvcEnvironment, clear a stale build folder
# with Reset-StaleBuildTree, then configure with -G Ninja.
#
# The libraries are built with Ninja in the environment (vcvars64) of the MSVC
# toolset Unreal builds the plugin with, rather than with the Visual Studio
# generator:
# - The Visual Studio generator is named for one Visual Studio ("Visual Studio
#   17 2022"), so a machine with only another one (Visual Studio 2026, which
#   UE 5.8 builds with) cannot configure at all.
# - It builds with that installation's newest toolset, which can be newer than
#   the one UnrealBuildTool picks (14.51 next to the 14.50 UE 5.8 prefers). A
#   static library built with a newer toolset does not link into the module:
#   LNK2019 on __std_* helpers. ProtoSpec's archives are static.
# - It finds the Windows SDK through MSBuild's own registry lookup, which a
#   stray "Installed Roots" entry breaks (LNK1104 ucrtd.lib in the compiler
#   check); vcvars finds it as Visual Studio's prompts do.
#
# The toolset is the one UnrealBuildTool picks for the engine, read from its
# Engine/Config/Windows/Windows_SDK.json. The engine is $env:UE_ROOT, else the
# one the .uproject URLab is a plugin of names (EngineAssociation). With no
# engine found, the newest toolset is used, with a warning.
# $env:URLAB_VC_TOOLS_VERSION names a toolset folder (under VC\Tools\MSVC) to
# use instead. In a Developer prompt, the prompt's toolset is used as it is,
# with a warning when it is not Unreal's.
#
# The environment stays in the PowerShell session that ran the script, as a
# Developer prompt's does; build_all.ps1 sets it up once for every dependency.

$UrlabThirdPartyDir = $PSScriptRoot

function Get-VsWherePath {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio/Installer/vswhere.exe"
    if (-not (Test-Path $vswhere)) { throw "vswhere.exe not found: install Visual Studio 2022 or 2026 with C++" }
    return $vswhere
}

# The engine URLab builds for: $env:UE_ROOT, or the EngineAssociation of the
# .uproject above this plugin, looked up as the launcher and
# UnrealVersionSelector register engines. $null when there is none.
function Find-UnrealEngineDir {
    if ($env:UE_ROOT) {
        if (-not (Test-Path $env:UE_ROOT)) { throw "UE_ROOT=$env:UE_ROOT does not exist" }
        return (Resolve-Path $env:UE_ROOT).Path
    }
    $dir = Split-Path -Parent $UrlabThirdPartyDir  # third_party -> the plugin
    $uproject = $null
    for ($i = 0; $i -lt 4 -and $dir -and -not $uproject; $i++) {
        $dir = Split-Path -Parent $dir
        if ($dir) { $uproject = Get-ChildItem -Path $dir -Filter *.uproject -File -ErrorAction SilentlyContinue | Select-Object -First 1 }
    }
    if (-not $uproject) { return $null }
    $association = (Get-Content $uproject.FullName -Raw | ConvertFrom-Json).EngineAssociation
    if (-not $association) { return $null }
    $installed = Get-ItemProperty "HKLM:\SOFTWARE\EpicGames\Unreal Engine\$association" -ErrorAction SilentlyContinue
    if ($installed -and $installed.InstalledDirectory) { return $installed.InstalledDirectory }
    $builds = Get-ItemProperty "HKCU:\Software\Epic Games\Unreal Engine\Builds" -ErrorAction SilentlyContinue
    if ($builds -and $builds.$association) { return $builds.$association }
    $default = Join-Path $env:ProgramFiles "Epic Games\UE_$association"
    if (Test-Path $default) { return $default }
    return $null
}

# Does "14.50.35717-14.50.99999" hold $v?
function Test-VersionInRange([version] $v, [string] $range) {
    $lo, $hi = $range.Split("-")
    return ($v -ge [version]$lo) -and ($v -le [version]$hi)
}

# The toolset UnrealBuildTool picks: it goes by the compiler's own version
# (cl.exe's, as 14.<minor>.<build>; the folder name can be older), takes the
# first of the engine's preferred ranges that an installed, unbanned toolset is
# in, and the newest toolset in it; with none preferred, the newest unbanned
# one.
function Select-UnrealVcTools {
    $roots = & (Get-VsWherePath) -all -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    $toolsets = @()
    foreach ($root in $roots) {
        foreach ($folder in Get-ChildItem -Path (Join-Path $root "VC/Tools/MSVC") -Directory -ErrorAction SilentlyContinue) {
            $cl = Join-Path $folder.FullName "bin/Hostx64/x64/cl.exe"
            if (-not (Test-Path $cl)) { continue }
            # The numeric parts, not FileVersion's text, which can carry a suffix.
            $info = (Get-Item $cl).VersionInfo
            $toolsets += [pscustomobject]@{ Root = $root; Folder = $folder.Name; Version = [version]"14.$($info.FileMinorPart).$($info.FileBuildPart)" }
        }
    }
    if (-not $toolsets) { throw "No MSVC toolset found: install Visual Studio's C++ x64 tools (Desktop development with C++)" }
    if ($env:URLAB_VC_TOOLS_VERSION) {
        $pick = $toolsets | Where-Object { $_.Folder -eq $env:URLAB_VC_TOOLS_VERSION } | Select-Object -First 1
        if (-not $pick) { throw "URLAB_VC_TOOLS_VERSION=$($env:URLAB_VC_TOOLS_VERSION) is not installed (have $(($toolsets.Folder | Sort-Object -Unique) -join ', '))" }
        return $pick
    }
    $engine = Find-UnrealEngineDir
    $sdkJson = if ($engine) { Join-Path $engine "Engine/Config/Windows/Windows_SDK.json" } else { $null }
    if (-not $sdkJson -or -not (Test-Path $sdkJson)) {
        $pick = $toolsets | Sort-Object Version -Descending | Select-Object -First 1
        Write-Warning ("No Unreal Engine found (set UE_ROOT): building with the newest MSVC toolset, $($pick.Folder). " +
            "If Unreal builds with an older one, static libraries will not link (LNK2019 __std_*): set UE_ROOT or URLAB_VC_TOOLS_VERSION.")
        return $pick
    }
    $sdk = Get-Content $sdkJson -Raw | ConvertFrom-Json
    $allowed = $toolsets | Where-Object {
        $v = $_.Version
        (-not $sdk.MinimumVisualCppVersion -or $v -ge [version]$sdk.MinimumVisualCppVersion) -and
        -not ($sdk.BannedVisualCppVersions | Where-Object { Test-VersionInRange $v $_ })
    }
    foreach ($range in $sdk.PreferredVisualCppVersions) {
        $pick = $allowed | Where-Object { Test-VersionInRange $_.Version $range } | Sort-Object Version -Descending | Select-Object -First 1
        if ($pick) { return $pick }
    }
    $pick = $allowed | Sort-Object Version -Descending | Select-Object -First 1
    if (-not $pick) { throw "No installed MSVC toolset is one Unreal ($engine) allows: see its Engine/Config/Windows/Windows_SDK.json" }
    return $pick
}

# Puts the chosen toolset's environment (vcvars64) into this PowerShell
# session. A session it already set up (an earlier dependency's script under
# build_all.ps1) is kept as it is.
function Enter-UnrealMsvcEnvironment {
    $current = if ($env:VCToolsInstallDir) { Split-Path -Leaf $env:VCToolsInstallDir.TrimEnd('\', '/') } else { $null }
    if ($current -and $current -eq $env:URLAB_MSVC_TOOLSET) {
        # Set up by an earlier call in this session.
    } elseif ($current) {
        # A Developer prompt: used as it is.
        $tools = Select-UnrealVcTools
        if ($current -ne $tools.Folder) {
            Write-Warning "This shell's MSVC toolset is $current; Unreal builds with $($tools.Folder). Run from a plain PowerShell (or set URLAB_VC_TOOLS_VERSION=$current to mean it)."
        }
        $env:URLAB_MSVC_TOOLSET = $current
    } else {
        $tools = Select-UnrealVcTools
        $vcvars = Join-Path $tools.Root "VC/Auxiliary/Build/vcvars64.bat"
        if (-not (Test-Path $vcvars)) { throw "vcvars64.bat not found under $($tools.Root)" }
        Write-Host "MSVC toolset $($tools.Folder) (cl $($tools.Version)), as Unreal builds with" -ForegroundColor Gray
        # 2>nul: vcvars looks for vswhere on PATH first and says so on stderr.
        cmd /c "`"$vcvars`" -vcvars_ver=$($tools.Folder) >nul 2>nul && set" | ForEach-Object {
            if ($_ -match '^([^=]+)=(.*)$') { Set-Item -Path "env:$($Matches[1])" -Value $Matches[2] }
        }
        if (-not $env:VCToolsInstallDir) { throw "vcvars64.bat -vcvars_ver=$($tools.Folder) set up no MSVC environment" }
        $env:URLAB_MSVC_TOOLSET = $tools.Folder
    }
    # vcvars puts Visual Studio's own CMake and Ninja on PATH when its "C++
    # CMake tools for Windows" component is installed.
    foreach ($tool in "cmake", "ninja") {
        if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) {
            throw "$tool not found: install Visual Studio's 'C++ CMake tools for Windows' component, or put $tool on PATH"
        }
    }
}

# Removes a build folder that an earlier configure set up for another
# generator or another compiler: CMake does not switch generators in place, and
# a cached compiler would keep the old toolset.
function Reset-StaleBuildTree([string] $BuildDir) {
    $cache = Join-Path $BuildDir "CMakeCache.txt"
    if (-not (Test-Path $cache)) { return }
    $generator = $null
    $compiler = $null
    foreach ($line in Get-Content $cache) {
        if ($line -match '^CMAKE_GENERATOR:INTERNAL=(.*)$') { $generator = $Matches[1] }
        elseif ($line -match '^CMAKE_CXX_COMPILER:[A-Z]+=(.*)$') { $compiler = $Matches[1] }
    }
    $toolsDir = $env:VCToolsInstallDir.TrimEnd('\', '/').Replace('\', '/')
    $sameCompiler = $compiler -and $compiler.Replace('\', '/').StartsWith($toolsDir, [System.StringComparison]::OrdinalIgnoreCase)
    if ($generator -eq "Ninja" -and $sameCompiler) { return }
    $with = if ($compiler) { " with $compiler" } else { "" }
    Write-Host "Clearing $BuildDir, configured for '$generator'$with" -ForegroundColor Gray
    Remove-Item -Recurse -Force $BuildDir
}
