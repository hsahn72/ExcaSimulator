#include "ExcaGameMode.h"

#include "BrickWall.h"
#include "DigTerrain.h"
#include "EngineUtils.h"
#include "ExcaAssets.h"
#include "ExcaHUD.h"
#include "ExcavatorPawn.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/SkyLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"

AExcaGameMode::AExcaGameMode()
{
	DefaultPawnClass = AExcavatorPawn::StaticClass();
	HUDClass = AExcaHUD::StaticClass();
}

void AExcaGameMode::StartPlay()
{
	Super::StartPlay();

	UWorld* World = GetWorld();
	if (bSpawnEnvironmentIfMissing && !TActorIterator<ADirectionalLight>(World))
	{
		SpawnEnvironment(World);
	}
	if (!TActorIterator<ADigTerrain>(World))
	{
		World->SpawnActor<ADigTerrain>(TerrainLocation, FRotator::ZeroRotator);
	}
	if (!TActorIterator<ABrickWall>(World))
	{
		World->SpawnActor<ABrickWall>(WallLocation, FRotator::ZeroRotator);
	}
}

void AExcaGameMode::SpawnEnvironment(UWorld* World)
{
	// Everything is movable: an empty map has no baked lighting.
	if (ADirectionalLight* Sun = World->SpawnActor<ADirectionalLight>(FVector(0.f, 0.f, 2000.f), SunRotation))
	{
		UDirectionalLightComponent* Light = CastChecked<UDirectionalLightComponent>(Sun->GetLightComponent());
		Light->SetMobility(EComponentMobility::Movable);
		Light->SetIntensity(8.f);
		Light->SetAtmosphereSunLight(true);
		Light->SetDynamicShadowDistanceMovableLight(12000.f);
	}

	World->SpawnActor<ASkyAtmosphere>(FVector::ZeroVector, FRotator::ZeroRotator);

	if (ASkyLight* Sky = World->SpawnActor<ASkyLight>(FVector(0.f, 0.f, 500.f), FRotator::ZeroRotator))
	{
		USkyLightComponent* Light = Sky->GetLightComponent();
		Light->SetMobility(EComponentMobility::Movable);
		Light->bRealTimeCapture = true;
		Light->SetIntensity(1.f);
		Light->RecaptureSky();
	}

	if (AExponentialHeightFog* Fog = World->SpawnActor<AExponentialHeightFog>(FVector(0.f, 0.f, -500.f), FRotator::ZeroRotator))
	{
		Fog->GetComponent()->SetFogDensity(0.01f);
		Fog->GetComponent()->SetFogHeightFalloff(0.2f);
	}

	// Firm ground around the dig terrain, a little below it so the terrain
	// edge does not flicker. 1 km square.
	UStaticMesh* Plane = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Plane.Plane"));
	UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, ExcaAssets::BaseMaterialPath);
	if (AStaticMeshActor* Ground = World->SpawnActor<AStaticMeshActor>(FVector(0.f, 0.f, -2.f), FRotator::ZeroRotator))
	{
		UStaticMeshComponent* Mesh = Ground->GetStaticMeshComponent();
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetStaticMesh(Plane);
		Mesh->SetWorldScale3D(FVector(1000.f, 1000.f, 1.f));
		Mesh->SetMaterial(0, ExcaAssets::MakeColor(Base, Ground, FLinearColor(0.16f, 0.13f, 0.09f)));
	}
}
