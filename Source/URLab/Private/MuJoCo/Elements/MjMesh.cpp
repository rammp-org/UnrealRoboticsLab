// Copyright (c) 2026 Jonathan Embley-Riches. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

#include "MuJoCo/Elements/MjMesh.h"

#include "Chaos/TriangleMeshImplicitObject.h"
#include "Engine/StaticMesh.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "Misc/Crc.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "PhysicsEngine/BodySetup.h"

#include "MuJoCo/Spec/MjAssetFiles.h"
#include "MuJoCo/Spec/MjAssetResolve.h"
#include "MuJoCo/Spec/MjAssetSink.h"
#include "Utils/MeshUtils.h"
#include "Utils/URLabLogging.h"

namespace
{
/**
 * `Asset`'s cooked collision triangles as an OBJ at `Path`; the triangle count,
 * or 0 when it has none to write or the write failed.
 *
 * The triangles Chaos cooked are the only vertex-and-index form a UStaticMesh
 * offers outside the editor's own mesh description API, and they are in a
 * package too. SaveMeshAsOBJSimple is the export the convex-decomposition path
 * already uses: centimetres to metres, Unreal's left-handed Y flipped, and the
 * winding reversed to match.
 */
int32 WriteCookedCollisionObj(UStaticMesh& Asset, const FString& Path)
{
	UBodySetup* BodySetup = Asset.GetBodySetup();
	if (BodySetup == nullptr || BodySetup->TriMeshGeometries.Num() == 0)
	{
		return 0;
	}
	auto& TriGeom = BodySetup->TriMeshGeometries[0];
	auto& Vertices = TriGeom.GetReference()->Particles().X();
	return TriGeom.GetReference()->Elements().RequiresLargeIndices()
			 ? MeshUtils::SaveMeshAsOBJSimple(Path, Vertices, TriGeom.GetReference()->Elements().GetLargeIndexBuffer())
			 : MeshUtils::SaveMeshAsOBJSimple(Path, Vertices, TriGeom.GetReference()->Elements().GetSmallIndexBuffer());
}

/** Whether two files hold the same bytes. */
bool SameContents(const FString& PathA, const FString& PathB)
{
	TArray<uint8> A, B;
	return FFileHelper::LoadFileToArray(A, *PathA, FILEREAD_Silent) && FFileHelper::LoadFileToArray(B, *PathB, FILEREAD_Silent)
		&& A == B;
}
} // namespace

bool UMjMesh::IsFileStale() const
{
	return MeshAsset != nullptr && FSoftObjectPath(MeshAsset.Get()) != FileAsset;
}

bool UMjMesh::DumpAssetToFile(const FString& BaseDirectory)
{
	if (MeshAsset == nullptr)
	{
		return false;
	}

	// A mesh with no cooked collision has no triangles to write.
	UBodySetup* BodySetup = MeshAsset->GetBodySetup();
	if (BodySetup == nullptr || BodySetup->TriMeshGeometries.Num() == 0)
	{
		UE_LOG(LogURLab, Warning, TEXT("[MjMesh] '%s' has no collision geometry to export from '%s'"),
			*MjAssetElementName(*this), *MeshAsset->GetName());
		return false;
	}

	const FString Name = MjSanitizeAssetName(MjAssetElementName(*this));
	if (Name.IsEmpty())
	{
		return false;
	}
	const FMjDumpTarget Target = MjDumpTargetFor(BaseDirectory, Name, TEXT(".obj"));

	const int32 Written = WriteCookedCollisionObj(*MeshAsset, Target.FullPath);
	if (Written == 0)
	{
		UE_LOG(LogURLab, Error, TEXT("[MjMesh] could not write '%s'"), *Target.FullPath);
		return false;
	}

	// MJCF admits a file or inline vertices, never both, and the file is now the
	// geometry. An element that authored its own triangles and then had an asset
	// dropped on it would otherwise fail to compile.
	Vertex.Reset();
	Normal.Reset();
	Texcoord.Reset();
	Face.Reset();

	File = Target.FileAttribute;
	FileAsset = FSoftObjectPath(MeshAsset.Get());
	return true;
}

bool UMjMesh::WriteAssetForCompile(FString& OutPath) const
{
	if (MeshAsset == nullptr)
	{
		return false;
	}

	// Named after the asset rather than the element: two elements standing for
	// one asset share one file, and an element renamed between runs does not
	// leave the old one to be read by mistake. The asset's short name keeps the
	// file recognisable and a hash of its full path keeps two assets of that
	// name apart, without a path long enough to pass MAX_PATH in a deep package
	// folder on Windows.
	const FString AssetPath = FSoftObjectPath(MeshAsset.Get()).ToString();
	const FString Stem = FString::Printf(
		TEXT("%s_%08x"), *MjSanitizeAssetName(MeshAsset->GetName()), FCrc::StrCrc32(*AssetPath));
	const FString Folder =
		FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir() / TEXT("URLab") / TEXT("RecoveredMeshes"));
	OutPath = Folder / Stem + TEXT(".obj");
	IFileManager::Get().MakeDirectory(*Folder, /*Tree=*/true);

	// Written beside the target and moved over it, so a reader never sees a
	// file that is still being written -- parallel instances that were given
	// no Saved folder of their own share this one. Windows refuses the move
	// while another instance has the target open, which is no failure when that
	// one wrote the same mesh.
	const FString Temporary = FString::Printf(TEXT("%s.%u.tmp"), *OutPath, FPlatformProcess::GetCurrentProcessId());
	if (WriteCookedCollisionObj(*MeshAsset, Temporary) == 0)
	{
		IFileManager::Get().Delete(*Temporary, /*RequireExists=*/false, /*EvenReadOnly=*/true, /*Quiet=*/true);
		UE_LOG(LogURLab, Warning, TEXT("[MjMesh] '%s': '%s' is not on this machine, and its asset '%s' has no cooked ")
			TEXT("collision to compile from"), *MjAssetElementName(*this), *GetFile(), *MeshAsset->GetPathName());
		return false;
	}
	if (!IFileManager::Get().Move(*OutPath, *Temporary, /*Replace=*/true, /*EvenIfReadOnly=*/true))
	{
		const bool bThereAlready = SameContents(OutPath, Temporary);
		IFileManager::Get().Delete(*Temporary, false, true, true);
		if (!bThereAlready)
		{
			UE_LOG(LogURLab, Warning, TEXT("[MjMesh] '%s': could not write '%s'"), *MjAssetElementName(*this), *OutPath);
			return false;
		}
	}

	UE_LOG(LogURLab, Verbose, TEXT("[MjMesh] '%s': '%s' is not on this machine; compiling it from its asset '%s' (%s)"),
		*MjAssetElementName(*this), *GetFile(), *MeshAsset->GetPathName(), *OutPath);
	return true;
}
