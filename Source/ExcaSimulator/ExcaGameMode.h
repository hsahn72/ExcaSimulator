#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "ExcaGameMode.generated.h"

// Prototype game mode: spawns the dig terrain and the brick wall if the level
// does not already contain them, and gives the player an excavator and the
// desktop HUD. In a level with no sun it also adds sun, sky, fog and a wide
// ground plane, so the simulator runs even from an empty map.
UCLASS()
class EXCASIMULATOR_API AExcaGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	AExcaGameMode();

	virtual void StartPlay() override;

	UPROPERTY(EditAnywhere, Category = "Prototype")
	bool bSpawnEnvironmentIfMissing = true;

	// Sun direction for the spawned environment (pitch down, yaw).
	UPROPERTY(EditAnywhere, Category = "Prototype")
	FRotator SunRotation = FRotator(-38.f, -125.f, 0.f);

	UPROPERTY(EditAnywhere, Category = "Prototype")
	FVector TerrainLocation = FVector::ZeroVector;

	// On the excavator's right when it spawns at the origin facing +X.
	UPROPERTY(EditAnywhere, Category = "Prototype")
	FVector WallLocation = FVector(0.f, 1000.f, 0.f);

private:
	void SpawnEnvironment(UWorld* World);
};
