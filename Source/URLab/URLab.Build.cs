// Copyright (c) 2026 Jonathan Embley-Riches. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// --- LEGAL DISCLAIMER ---
// UnrealRoboticsLab is an independent software plugin. It is NOT affiliated with,
// endorsed by, or sponsored by Epic Games, Inc. "Unreal" and "Unreal Engine" are
// trademarks or registered trademarks of Epic Games, Inc. in the US and elsewhere.
//
// This plugin incorporates third-party software: MuJoCo (Apache 2.0),
// CoACD (MIT), and libzmq (MPL 2.0). See ThirdPartyNotices.txt for details.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using UnrealBuildTool;
using System.IO;
using System.Text.RegularExpressions;

public class URLab : ModuleRules
{
	public URLab(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;

		// rpclib's msgpack-cxx headers throw on parse errors; enable so the
		// try/catch in MjMsgpackHelpers.cpp compiles. C4530 was already
		// the only warning that would have surfaced; it's harmless under
		// /EHsc which UBT injects when bEnableExceptions is set.
		bEnableExceptions = true;

		// zmq.h includes windows.h transitively, whose
		// `GetObject` macro pollutes any TU that also includes Chaos
		// engine headers (`FImplicitObject::GetObject` becomes
		// `GetObjectW` and the lookup fails). Wrapping `#include "zmq.h"`
		// in `Windows/AllowWindowsPlatformTypes` /
		// `HideWindowsPlatformTypes` guards is necessary but not
		// sufficient under unity batching — UBT puts ZMQ/SHM .cpp files
		// in the same unity TU as Chaos-using neighbours, so the macro
		// leak crosses .cpp boundaries. Disabling unity for this module
		// keeps every .cpp in its own TU; Live Coding (the per-file
		// path) is unaffected, full rebuild is ~2x slower.
		bUseUnity = false;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"InputCore",
			"PhysicsCore",
			"HTTP",
			"Json",
			"JsonUtilities",
			"Slate",
			"SlateCore",
			"Projects",
			"ApplicationCore",
			"RenderCore",
			"RHI",
			"UMG",
			"AssetRegistry",
			"ProceduralMeshComponent",
			"GeometryFramework",
			"GeometryCore"
		});

		// Editor-only dependencies for DecomposeMesh and other #if WITH_EDITOR code
		if (Target.bBuildEditor)
		{
			PrivateDependencyModuleNames.AddRange(new string[]
			{
				"UnrealEd",
				"AssetTools"
			});
		}

		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"CinematicCamera",
			"ImageWrapper",
			"EnhancedInput",
			"Chaos",
			"Landscape",
			"Eigen"
		});

		// The replay manager's Load and Save dialogs. DesktopPlatform is a
		// developer module, and an installed engine has no Shipping build of
		// it, so a Shipping package goes without the dialogs rather than
		// failing to link (LoadFromCSV still takes a path).
		if (Target.Configuration != UnrealTargetConfiguration.Shipping)
		{
			PrivateDependencyModuleNames.Add("DesktopPlatform");
			PrivateDefinitions.Add("URLAB_WITH_DESKTOP_PLATFORM=1");
		}
		else
		{
			PrivateDefinitions.Add("URLAB_WITH_DESKTOP_PLATFORM=0");
		}

		// rpclib: only its bundled msgpack-cxx headers (clmdep_msgpack
		// namespace), which are header-only. Used by MsgpackHelpers for the
		// step server's binary wire format; JSON fallback is kept for
		// debugging via the hello "encoding" flag. Nothing calls rpc:: itself,
		// so the headers are taken without linking the engine's prebuilt
		// librpc, which ships for Win64, Mac and x86_64 Linux but not
		// LinuxArm64.
		PrivateIncludePathModuleNames.Add("RPCLib");

		DynamicallyLoadedModuleNames.AddRange(new string[]
		{
			// Add dynamically loaded modules here
		});

		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			PublicSystemLibraries.AddRange(new string[]
			{
				"kernel32.lib",
				"user32.lib"
			});
		}
		else if (Target.Platform.IsInGroup(UnrealPlatformGroup.Linux))
		{
			PublicSystemLibraries.AddRange(new string[]
			{
				"pthread", "dl", "rt"
			});
		}

		// Don't define _WIN32 on Linux: `#if defined _WIN32` is true even
		// when _WIN32 is 0, which sends MuJoCo's mjexport.h down the
		// __declspec(dllimport) branch and breaks clang on Linux.

		VerifyThirdPartyInstalls();

		AddMuj(Target);
		AddMjShim(Target);
		AddProtospec(Target);
		AddCoACD(Target);
		AddZeroMQ(Target);
	}

	// MjShim: MuJoCo entry points that take a C++ container by void* and take
	// ownership of it, restated to cross only C strings. Unreal replaces global
	// operator new per module, so a container built here and freed by MuJoCo is
	// two allocators on one allocation. See third_party/MjShim/include for the
	// whole argument.
	protected void AddMjShim(ReadOnlyTargetRules Target)
	{
		AddThirdPartyLibrary("MjShim", Target);
	}

	// ProtoSpec: the schema-driven MJCF object model, reader and writer that the
	// generated MuJoCo document profile (Source/URLab/*/MuJoCo/Gen) and its hand
	// seams (MuJoCo/Doc) compile against. It is built from the plugin's protospec/
	// directory and staged by protospec/build.ps1 (Windows) or protospec/build.sh
	// (Linux), so it is present exactly when that staging has been run. When it is
	// absent the Gen/ and Doc/ trees compile out and the module builds without them.
	protected void AddProtospec(ReadOnlyTargetRules Target)
	{
		// The staged header tree mirrors ProtoSpec's lib/ layout, because its
		// umbrella headers reach the generated tables through relative paths. These
		// are the same directories ProtoSpec's own CMake targets export. The
		// fixture-only halves (the plain profile's reader/writer instantiation and
		// the SDK authoring verbs) are not staged, so they never reach this list.
		string[] IncludeDirs = { "include", "sdk", "generated", "core", "io", "harness",
			Path.Combine("third_party", "tinyxml2") };

		string Root = Path.Combine(ThirdPartyPath, "protospec");
		string IncludePath = Path.Combine(Root, "include");
		string LibPath = Path.Combine(Root, "lib");

		// UBT caches the makefile and only re-evaluates this Build.cs when a
		// registered dependency changes. Staging ProtoSpec creates files but
		// touches nothing UBT already watches (the drift checks watch the git
		// index and each dep's INSTALLED_SHA.txt, none of which move), so without
		// these the next build silently reuses the URLAB_PROTOSPEC=0 makefile and
		// fails in Gen/ with 'Cannot open include file' exactly as it did before
		// the install existed. Registered unconditionally and by header rather
		// than by library: the absent -> present transition is the one that must
		// invalidate, and these two headers are precisely what Gen/ cannot find
		// when the staging has not been run.
		ExternalDependencies.Add(Path.Combine(Root, "sdk", "protospec", "profile.h"));
		ExternalDependencies.Add(Path.Combine(Root, "generated", "types.h"));
		if (!Directory.Exists(IncludePath) || !Directory.Exists(LibPath))
		{
			Console.WriteLine(
				"URLab: ProtoSpec is not installed under " + Root + " - " +
				"building without the generated MuJoCo spec profile. Run " +
				"protospec/build.ps1 (Windows) or protospec/build.sh (Linux) to enable it.");
			PublicDefinitions.Add("URLAB_PROTOSPEC=0");
			return;
		}

		foreach (string Dir in IncludeDirs)
		{
			string Full = Path.Combine(Root, Dir);
			if (Directory.Exists(Full))
			{
				PublicIncludePaths.Add(Full);
			}
		}

		// Named, not globbed: the link line is the staging script's contract, so a
		// library that stops being staged fails here by name instead of silently
		// disappearing, and a stale archive left in the install cannot creep back on.
		string[] LibNames = { "protospec", "protospec_core", "protospec_mjcf", "tinyxml2", "protospec_harness" };
		bool Win64 = Target.Platform == UnrealTargetPlatform.Win64;
		foreach (string Name in LibNames)
		{
			string Lib = Path.Combine(LibPath, Win64 ? Name + ".lib" : "lib" + Name + ".a");
			if (!File.Exists(Lib))
			{
				throw new BuildException(
					"ProtoSpec install at {0} is missing '{1}'. " +
					"Re-run protospec/build.ps1 (Windows) or protospec/build.sh (Linux).", Root, Lib);
			}
			PublicAdditionalLibraries.Add(Lib);
		}

		// ProtoSpec is header-template-heavy and uses C++20 concepts throughout;
		// UE 5.7 already compiles at C++20, so this only pins the intent.
		CppStandard = CppStandardVersion.Cpp20;
		PublicDefinitions.Add("URLAB_PROTOSPEC=1");
	}

	private string ThirdPartyPath
	{
		get
		{
			// Windows->Linux cross-compilation reads Linux-built third-party
			// artifacts from install-linux/ (x86_64) or install-linuxarm64/
			// (aarch64), produced by the host project's
			// Scripts/build_all_linux_cross.ps1. A separate root per target is
			// required because each dep build wipes its own install dir, so
			// artifacts for different targets sharing one root would clobber
			// each other.
			if (BuildHostPlatform.Current.Platform == UnrealTargetPlatform.Win64)
			{
				if (Target.Platform == UnrealTargetPlatform.Linux)
				{
					return Path.Combine(PluginDirectory, "third_party", "install-linux");
				}
				if (Target.Platform == UnrealTargetPlatform.LinuxArm64)
				{
					return Path.Combine(PluginDirectory, "third_party", "install-linuxarm64");
				}
			}
			return Path.Combine(PluginDirectory, "third_party", "install");
		}
	}

	private void AddThirdPartyLibrary(string LibraryName, ReadOnlyTargetRules Target)
	{
		string FullPath = Path.Combine(ThirdPartyPath, LibraryName);
		
		// Add include directory if it exists
		string IncludePath = Path.Combine(FullPath, "include");
		if (Directory.Exists(IncludePath))
		{
			PublicIncludePaths.Add(IncludePath);
		}

		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			// Link all libraries in the lib directory
			string LibPath = Path.Combine(FullPath, "lib");
			if (Directory.Exists(LibPath))
			{
				string[] LibFiles = Directory.GetFiles(LibPath, "*.lib", SearchOption.AllDirectories);
				foreach (string LibFile in LibFiles)
				{
					PublicAdditionalLibraries.Add(LibFile);
				}
			}

			// Stage DLLs next to executable for packaged builds
			// Skip MSVC runtime DLLs (handled by redistributable installer)
			string BinPath = Path.Combine(FullPath, "bin");
			if (Directory.Exists(BinPath))
			{
				string[] DllFiles = Directory.GetFiles(BinPath, "*.dll", SearchOption.AllDirectories);
				foreach (string DllFile in DllFiles)
				{
					string DllName = Path.GetFileName(DllFile);
					if (DllName.StartsWith("vcruntime") || DllName.StartsWith("msvcp") || DllName.StartsWith("concrt"))
						continue;

					// MuJoCo's plugin libraries keep their own directory and are
					// NOT delay-loaded: mj_loadAllPluginLibraries opens them by
					// path at startup, and flattening them next to the runtime
					// would both lose the directory it scans and register them
					// as imports nothing ever calls.
					if (DllFile.Replace('\\', '/').Contains("/mujoco_plugin/"))
					{
						RuntimeDependencies.Add("$(BinaryOutputDir)/mujoco_plugin/" + DllName, DllFile, StagedFileType.NonUFS);
						continue;
					}

					RuntimeDependencies.Add("$(BinaryOutputDir)/" + DllName, DllFile, StagedFileType.NonUFS);
					PublicDelayLoadDLLs.Add(DllName);
				}
			}
		}
		else if (Target.Platform.IsInGroup(UnrealPlatformGroup.Linux))
		{
			// On Linux the URLab plugin .so already gets `${ORIGIN}` added to
			// its RPATH by UBT, so the runtime loader resolves third-party
			// shared libs (libmujoco / lib_coacd / libzmq) from the plugin's
			// own Binaries/Linux/ directory. The `setup_rpath_linux.sh`
			// helper symlinks third_party/install/<pkg>/lib/*.so* into
			// Binaries/Linux/ after the plugin builds, so no LD_LIBRARY_PATH
			// is needed at editor / packaging time.
			//
			// (UBT's auto-computed relative RPATH from absolute lib paths
			// resolves incorrectly when the plugin lives outside the host
			// project — the ${ORIGIN}/../../../../UnrealEngine/.. chain it
			// emits assumes engine and project share a common ancestor.
			// Staging via $ORIGIN sidesteps that entirely.)
			string LibPath = Path.Combine(FullPath, "lib");
			if (Directory.Exists(LibPath))
			{
				foreach (string LibFile in Directory.GetFiles(LibPath, "*.a", SearchOption.AllDirectories))
				{
					PublicAdditionalLibraries.Add(LibFile);
				}
				// Link against the unversioned .so (symlink) so the linker
				// records the SONAME, not an absolute versioned path.
				foreach (string LibFile in Directory.GetFiles(LibPath, "*.so", SearchOption.AllDirectories))
				{
					PublicAdditionalLibraries.Add(LibFile);
				}
				// Stage every *.so* (including version-suffixed real files)
				// next to the plugin .so so the SONAME chain resolves at
				// runtime under ${ORIGIN}.
				foreach (string LibFile in Directory.GetFiles(LibPath, "*.so*", SearchOption.AllDirectories))
				{
					RuntimeDependencies.Add("$(BinaryOutputDir)/" + Path.GetFileName(LibFile), LibFile, StagedFileType.NonUFS);
				}
			}

			string BinPath = Path.Combine(FullPath, "bin");
			if (Directory.Exists(BinPath))
			{
				foreach (string BinFile in Directory.GetFiles(BinPath, "*.so*", SearchOption.AllDirectories))
				{
					RuntimeDependencies.Add(BinFile);
					PublicDelayLoadDLLs.Add(Path.GetFileName(BinFile));
					PublicAdditionalLibraries.Add(BinFile);
				}
			}
		}
		else if (Target.Platform == UnrealTargetPlatform.Mac)
		{
			// The third-party dylibs carry @rpath install names
			// (@rpath/libzmq.5.dylib etc), and UBT's Mac toolchain adds a
			// @loader_path-relative RPATH entry for every linked dylib that
			// lives outside the engine tree, so linking straight from
			// third_party/install/<pkg>/lib resolves at editor runtime with
			// no extra staging step. Skip symlinks (libzmq.dylib ->
			// libzmq.5.2.6.dylib) so each library is linked exactly once.
			string LibPath = Path.Combine(FullPath, "lib");
			if (Directory.Exists(LibPath))
			{
				foreach (string LibFile in Directory.GetFiles(LibPath, "*.dylib", SearchOption.AllDirectories))
				{
					if (File.GetAttributes(LibFile).HasFlag(FileAttributes.ReparsePoint))
					{
						continue;
					}
					PublicAdditionalLibraries.Add(LibFile);
					RuntimeDependencies.Add("$(BinaryOutputDir)/" + Path.GetFileName(LibFile), LibFile, StagedFileType.NonUFS);
				}
			}
		}
	}

	// Set to true to skip the submodule/install SHA drift checks. The default
	// (false) catches two common failure modes before any code compiles:
	//   A) "I git-pulled URLab but forgot `git submodule update`" - the pinned
	//      submodule SHA has moved but the working tree still points at the old
	//      one, so we'd build against stale MuJoCo/CoACD/libzmq source.
	//   B) "I updated submodules but forgot to re-run third_party/*/build.ps1" -
	//      the source is fresh but third_party/install/<dep>/ was built from an
	//      older SHA, so UE links against a mismatched binary.
	// Flip this to true if you are intentionally iterating on a submodule
	// locally. The per-dep build scripts accept -NoSubmoduleSync / --no-submodule-sync
	// for the same purpose at build-script time.
	// Static readonly (not const) so toggling to `true` doesn't produce
	// CS0162 "unreachable code" warnings in the active branch.
	private static readonly bool SkipThirdPartyDriftChecks = false;

	// Names match the directories under third_party/ and third_party/install/.
	private static readonly string[] ThirdPartyPackages = new[] { "MuJoCo", "CoACD", "libzmq" };

	protected void AddMuj(ReadOnlyTargetRules Target)
	{
		AddThirdPartyLibrary("MuJoCo", Target);
	}

	// Checks each third-party dep for submodule drift (Layer A) and install
	// drift (Layer B). Runs once up front so any failure message is clearly
	// attributable before UBT tries to resolve libs/includes. If URLab itself
	// isn't a git checkout (release zip), the checks self-disable with a note.
	private void VerifyThirdPartyInstalls()
	{
		if (SkipThirdPartyDriftChecks)
		{
			Console.WriteLine("URLab: SkipThirdPartyDriftChecks=true - skipping submodule/install SHA checks.");
			return;
		}

		string PluginRoot = PluginDirectory;
		bool IsGitCheckout = Directory.Exists(Path.Combine(PluginRoot, ".git"))
			|| File.Exists(Path.Combine(PluginRoot, ".git"));
		if (!IsGitCheckout)
		{
			Console.WriteLine("URLab: plugin root is not a git checkout - skipping submodule/install SHA checks.");
			return;
		}

		RegisterDriftCheckDependencies(PluginRoot);

		foreach (string Package in ThirdPartyPackages)
		{
			VerifyPackageInstall(PluginRoot, Package);
		}
	}

	// Tell UBT to re-evaluate this module when any of these files change so
	// the Layer A/B drift checks fire on the next build. Without this, UBT's
	// makefile cache short-circuits with "Target is up to date" and Build.cs
	// never runs, letting a stale install slip through.
	private void RegisterDriftCheckDependencies(string PluginRoot)
	{
		// URLab's own index - covers `git pull` / `git reset` on the plugin,
		// which is how an out-of-sync submodule pointer typically appears.
		string PluginGitIndex = Path.Combine(PluginRoot, ".git", "index");
		if (File.Exists(PluginGitIndex))
		{
			ExternalDependencies.Add(PluginGitIndex);
		}

		foreach (string Package in ThirdPartyPackages)
		{
			// Submodule HEAD file - Git rewrites this on checkout/reset/update,
			// so it's the right signal for "submodule HEAD moved" (Layer A).
			string SubmoduleGitHead = Path.Combine(PluginRoot, ".git", "modules",
				"third_party", Package, "src", "HEAD");
			if (File.Exists(SubmoduleGitHead))
			{
				ExternalDependencies.Add(SubmoduleGitHead);
			}

			// INSTALLED_SHA.txt - changes whenever build.ps1 re-installs, or
			// (as in our tests) when edited by hand. Covers Layer B.
			string ShaFile = Path.Combine(ThirdPartyPath, Package, "INSTALLED_SHA.txt");
			if (File.Exists(ShaFile))
			{
				ExternalDependencies.Add(ShaFile);
			}
		}
	}

	private void VerifyPackageInstall(string PluginRoot, string Package)
	{
		string SubmoduleRelPath = "third_party/" + Package + "/src";
		string SubmoduleAbsPath = Path.Combine(PluginRoot, "third_party", Package, "src");
		string InstallDir = Path.Combine(ThirdPartyPath, Package);
		string ShaFile = Path.Combine(InstallDir, "INSTALLED_SHA.txt");

		// Submodule not initialised yet: directory missing, or present but empty.
		bool SubmoduleMissing = !Directory.Exists(SubmoduleAbsPath)
			|| Directory.GetFileSystemEntries(SubmoduleAbsPath).Length == 0;
		if (SubmoduleMissing)
		{
			throw new BuildException(
				"{0} submodule not initialised at '{1}'. From the plugin root run:\n" +
				"  git submodule update --init --recursive --force\n" +
				"then re-run third_party/{0}/build.ps1 (Windows) or build.sh (Linux/macOS). " +
				"To bypass this check, set SkipThirdPartyDriftChecks=true in URLab.Build.cs.",
				Package, SubmoduleAbsPath);
		}

		// LAYER A: submodule HEAD vs URLab's committed pointer.
		// Catches "pulled URLab but forgot `git submodule update`".
		string ExpectedSha;
		try
		{
			string Pointer = RunGit(PluginRoot, "ls-tree HEAD " + SubmoduleRelPath);
			ExpectedSha = ParseSubmodulePointerSha(Pointer, Package);
		}
		catch (Exception Ex)
		{
			// Shallow clones or repos without a HEAD pointing at the submodule
			// (edge cases) can't run Layer A. Warn and continue to Layer B.
			Console.WriteLine("URLab: could not read URLab pointer for {0} ({1}) - skipping Layer A check.",
				Package, Ex.Message);
			ExpectedSha = null;
		}

		string ActualSha;
		try
		{
			ActualSha = RunGit(SubmoduleAbsPath, "rev-parse HEAD");
		}
		catch (Exception Ex)
		{
			throw new BuildException(
				"{0} submodule at '{1}' is not a valid git checkout ({2}). From the plugin root run:\n" +
				"  git submodule update --init --recursive --force\n" +
				"then re-run third_party/{0}/build.ps1.",
				Package, SubmoduleAbsPath, Ex.Message);
		}

		if (ExpectedSha != null && !string.Equals(ExpectedSha, ActualSha, StringComparison.OrdinalIgnoreCase))
		{
			throw new BuildException(
				"{0} submodule drift: URLab expects SHA {1} but third_party/{0}/src/ is at {2}. " +
				"From the plugin root run:\n" +
				"  git submodule update --init --recursive --force\n" +
				"then re-run third_party/{0}/build.ps1 (Windows) or build.sh (Linux/macOS). " +
				"To bypass this check, set SkipThirdPartyDriftChecks=true in URLab.Build.cs.",
				Package, ExpectedSha, ActualSha);
		}

		// LAYER B: install SHA (what build.ps1 recorded) vs submodule HEAD.
		// Catches "updated submodules but forgot to re-run build.ps1".
		if (!File.Exists(ShaFile))
		{
			throw new BuildException(
				"{0} install is missing '{1}'. Run third_party/{0}/build.ps1 (Windows) or " +
				"third_party/{0}/build.sh (Linux/macOS). " +
				"To bypass this check, set SkipThirdPartyDriftChecks=true in URLab.Build.cs.",
				Package, ShaFile);
		}

		string InstalledSha = File.ReadAllText(ShaFile).Trim();
		if (!string.Equals(InstalledSha, ActualSha, StringComparison.OrdinalIgnoreCase))
		{
			throw new BuildException(
				"{0} install is stale: built from SHA {1} but third_party/{0}/src/ is now at {2}. " +
				"Re-run third_party/{0}/build.ps1 (Windows) or third_party/{0}/build.sh (Linux/macOS). " +
				"To bypass this check, set SkipThirdPartyDriftChecks=true in URLab.Build.cs.",
				Package, InstalledSha, ActualSha);
		}
	}

	private static string RunGit(string WorkingDir, string Arguments)
	{
		ProcessStartInfo PSI = new ProcessStartInfo("git", Arguments)
		{
			WorkingDirectory = WorkingDir,
			RedirectStandardOutput = true,
			RedirectStandardError = true,
			UseShellExecute = false,
			CreateNoWindow = true,
		};
		using (Process Proc = Process.Start(PSI))
		{
			string Stdout = Proc.StandardOutput.ReadToEnd();
			string Stderr = Proc.StandardError.ReadToEnd();
			Proc.WaitForExit();
			if (Proc.ExitCode != 0)
			{
				throw new Exception(string.Format("git {0} exited {1}: {2}",
					Arguments, Proc.ExitCode, Stderr.Trim()));
			}
			return Stdout.Trim();
		}
	}

	private static string ParseSubmodulePointerSha(string Output, string Package)
	{
		// `git ls-tree HEAD <path>` output: "160000 commit <SHA>\t<path>"
		Match M = Regex.Match(Output, @"160000\s+commit\s+([0-9a-f]{40})");
		if (!M.Success)
		{
			throw new Exception(string.Format(
				"could not parse submodule pointer for {0}: '{1}'",
				Package, Output));
		}
		return M.Groups[1].Value;
	}

	protected void AddCoACD(ReadOnlyTargetRules Target)
	{
		AddThirdPartyLibrary("CoACD", Target);
		PublicDefinitions.Add("COACD_EXPORTS=1");
	}

	protected void AddZeroMQ(ReadOnlyTargetRules Target)
	{
		AddThirdPartyLibrary("libzmq", Target);
	}

}
