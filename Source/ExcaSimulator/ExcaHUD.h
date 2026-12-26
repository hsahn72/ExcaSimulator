#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "ExcaHUD.generated.h"

class AExcavatorPawn;
class UFont;

// Desktop gauges drawn on the canvas, so the simulator needs no UMG assets:
// joint angles with limit warnings, bucket load, tip height, travel speed,
// the two virtual sticks and a key help panel (H). Hidden in VR.
UCLASS()
class EXCASIMULATOR_API AExcaHUD : public AHUD
{
	GENERATED_BODY()

public:
	virtual void DrawHUD() override;

private:
	void DrawStatus(const AExcavatorPawn& Pawn, float X, float Y);
	void DrawStick(const FVector2D& Stick, const FString& Label, const FString& AxisX, const FString& AxisY, float X, float Y, float Size);
	void DrawHelp(float X, float Y);
	void DrawPanel(float X, float Y, float W, float H);
	void Text(const FString& Line, float X, float Y, const FLinearColor& Color = FLinearColor::White, float Scale = 1.f);

	UPROPERTY(Transient)
	TObjectPtr<UFont> Font;

	float UIScale = 1.f;
};
