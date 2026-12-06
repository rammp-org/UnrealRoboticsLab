// Copyright (c) 2026 Jonathan Embley-Riches. All rights reserved.
// Licensed under the Apache License, Version 2.0.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "Components/ChildActorComponent.h"
#include "Engine/Blueprint.h"
#include "Engine/Engine.h"
#include "Engine/SCS_Node.h"
#include "Engine/SimpleConstructionScript.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Kismet2/KismetEditorUtilities.h"
#include "Misc/Guid.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "UObject/Package.h"

#include "MuJoCo/Core/MjArticulation.h"
#include "MuJoCo/Elements/MjGeom.h"
#include "MuJoCo/Spec/MjSpecRef.h"

// ============================================================================
// URLab.Articulation.NoConstructionRerunInPlay
//   An edit made while playing (a Details-panel change, a Python
//   set_editor_property that changes a value) re-registers the edited
//   component and reruns its owner's construction script. In play that would
//   replace every component the running model was bound to with unbound
//   copies, so the articulation refuses it there and keeps its components;
//   outside play the rerun still rebuilds them. A child articulation refuses
//   before the redirect to its parent, which would respawn it.
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMjNoConstructionRerunInPlayTest, "URLab.Articulation.NoConstructionRerunInPlay",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

namespace MjPlayRerunTests
{

const TCHAR* const Model = TEXT(R"(<mujoco model="play_rerun">
  <worldbody>
    <body name="b">
      <geom name="g" type="sphere" size="0.05"/>
    </body>
  </worldbody>
</mujoco>
)");

const TCHAR* const Refusal = TEXT("not re-running the construction script while playing");

UPackage* ScratchPackage(const TCHAR* Stem)
{
	return CreatePackage(*FString::Printf(TEXT("/Temp/%s_%s"), Stem, *FGuid::NewGuid().ToString(EGuidFormats::Digits)));
}

/** A compiled articulation Blueprint whose construction script makes one geom, `g`. */
UBlueprint* MakeArticulation(FAutomationTestBase& Test)
{
	UPackage* Package = ScratchPackage(TEXT("MjPlayRerunArt"));
	UBlueprint* Blueprint = FKismetEditorUtilities::CreateBlueprint(AMjArticulation::StaticClass(), Package,
		FName(*FPaths::GetBaseFilename(Package->GetName())), BPTYPE_Normal, UBlueprint::StaticClass(),
		UBlueprintGeneratedClass::StaticClass());
	if (Blueprint == nullptr || !MjParseIntoBlueprint(*Blueprint, Model, TEXT("<inline>")).IsOk())
	{
		Test.AddError(TEXT("could not build the scratch articulation"));
		return nullptr;
	}
	FKismetEditorUtilities::CompileBlueprint(Blueprint);
	return Blueprint;
}

/** A compiled actor Blueprint carrying `ChildClass` in a child actor component. */
UBlueprint* MakeCarrier(FAutomationTestBase& Test, UClass* ChildClass)
{
	UPackage* Package = ScratchPackage(TEXT("MjPlayRerunCarrier"));
	UBlueprint* Blueprint = FKismetEditorUtilities::CreateBlueprint(AActor::StaticClass(), Package,
		FName(*FPaths::GetBaseFilename(Package->GetName())), BPTYPE_Normal, UBlueprint::StaticClass(),
		UBlueprintGeneratedClass::StaticClass());
	if (Blueprint == nullptr || Blueprint->SimpleConstructionScript == nullptr)
	{
		Test.AddError(TEXT("could not build the scratch carrier"));
		return nullptr;
	}
	USCS_Node* Node = Blueprint->SimpleConstructionScript->CreateNode(UChildActorComponent::StaticClass(), TEXT("Arm"));
	Blueprint->SimpleConstructionScript->AddNode(Node);
	CastChecked<UChildActorComponent>(Node->ComponentTemplate)->SetChildActorClass(ChildClass);
	FKismetEditorUtilities::CompileBlueprint(Blueprint);
	return Blueprint;
}

UMjGeom* GeomOf(const AActor& Actor)
{
	TArray<UMjGeom*> Geoms;
	Actor.GetComponents(Geoms);
	for (UMjGeom* Geom : Geoms)
	{
		if (Geom != nullptr && Geom->MjName.IsSet() && Geom->MjName.GetValue() == TEXT("g"))
		{
			return Geom;
		}
	}
	return nullptr;
}

/** A world of `Type`, with a context like the one play gives it; destroyed with the returned guard's scope. */
UWorld* ScratchWorld(EWorldType::Type Type)
{
	UWorld* World = UWorld::CreateWorld(Type, /*bInformEngineOfWorld=*/false,
		FName(*FString::Printf(TEXT("MjPlayRerunWorld_%s"), *FGuid::NewGuid().ToString(EGuidFormats::Digits))));
	if (World != nullptr && Type == EWorldType::Game)
	{
		GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
	}
	return World;
}

void DestroyScratchWorld(UWorld* World)
{
	if (World == nullptr)
	{
		return;
	}
	const bool bGame = World->WorldType == EWorldType::Game;
	World->DestroyWorld(false);
	if (bGame)
	{
		GEngine->DestroyWorldContext(World);
	}
}

/** Spawns the articulation in a world of `Type`, reruns its construction, and says whether its geom survived. */
bool GeomSurvivesRerun(FAutomationTestBase& Test, UClass* Class, EWorldType::Type Type, bool& bOutSurvived)
{
	UWorld* World = ScratchWorld(Type);
	if (!Test.TestNotNull(TEXT("scratch world"), World))
	{
		return false;
	}
	ON_SCOPE_EXIT
	{
		DestroyScratchWorld(World);
	};
	AActor* Actor = World->SpawnActor<AActor>(Class);
	UMjGeom* Before = Actor != nullptr ? GeomOf(*Actor) : nullptr;
	if (!Test.TestNotNull(TEXT("the spawned articulation's geom"), Before))
	{
		return false;
	}
	Actor->RerunConstructionScripts();
	UMjGeom* After = GeomOf(*Actor);
	bOutSurvived = After == Before && IsValid(Before);
	return Test.TestNotNull(TEXT("a geom after the rerun"), After);
}

} // namespace MjPlayRerunTests

bool FMjNoConstructionRerunInPlayTest::RunTest(const FString& Parameters)
{
	using namespace MjPlayRerunTests;

	UBlueprint* Articulation = MakeArticulation(*this);
	if (Articulation == nullptr)
	{
		return false;
	}
	UClass* Class = Articulation->GeneratedClass;

	// Outside play the rerun still rebuilds: the editor's own path is untouched,
	// and it shows a rerun would have replaced the component.
	bool bSurvived = true;
	if (!GeomSurvivesRerun(*this, Class, EWorldType::Editor, bSurvived))
	{
		return false;
	}
	TestFalse(TEXT("outside play, the rerun rebuilds the construction script's components"), bSurvived);

	// In play it is refused, and says so.
	AddExpectedMessage(Refusal, ELogVerbosity::Warning, EAutomationExpectedMessageFlags::Contains, 2);
	bSurvived = false;
	if (!GeomSurvivesRerun(*this, Class, EWorldType::Game, bSurvived))
	{
		return false;
	}
	TestTrue(TEXT("in play, the articulation keeps the components it was bound to"), bSurvived);

	// A child articulation: Unreal would send the rerun to the carrier, which
	// destroys the child actor and spawns another.
	UBlueprint* Carrier = MakeCarrier(*this, Class);
	if (Carrier == nullptr)
	{
		return false;
	}
	UWorld* World = ScratchWorld(EWorldType::Game);
	if (!TestNotNull(TEXT("scratch world"), World))
	{
		return false;
	}
	ON_SCOPE_EXIT
	{
		DestroyScratchWorld(World);
	};
	AActor* Outer = World->SpawnActor<AActor>(Carrier->GeneratedClass);
	UChildActorComponent* Slot = Outer != nullptr ? Outer->FindComponentByClass<UChildActorComponent>() : nullptr;
	AActor* Child = Slot != nullptr ? Slot->GetChildActor() : nullptr;
	UMjGeom* ChildGeom = Child != nullptr ? GeomOf(*Child) : nullptr;
	if (!TestNotNull(TEXT("the carried articulation's geom"), ChildGeom))
	{
		return false;
	}
	Child->RerunConstructionScripts();
	TestTrue(TEXT("in play, a carried articulation is not respawned through its carrier"),
		Slot->GetChildActor() == Child && IsValid(Child));
	TestTrue(TEXT("and keeps its components"), GeomOf(*Child) == ChildGeom && IsValid(ChildGeom));
	return true;
}
