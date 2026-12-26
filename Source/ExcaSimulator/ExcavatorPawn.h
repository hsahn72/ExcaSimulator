#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "ExcavatorPhysics.h"
#include "ExcavatorPawn.generated.h"

class ADigTerrain;
class UBoxComponent;
class UCameraComponent;
class UInputAction;
class UInputMappingContext;
class UMaterialInterface;
class USpringArmComponent;
class UStaticMesh;
class UStaticMeshComponent;
class FKinematicExcavatorPhysics;

// Excavator built from basic shapes. The pawn handles input, VR, terrain
// contact and visuals; joint motion comes from an IExcavatorPhysics backend
// (see ExcavatorPhysics.h), currently the kinematic stage 1 model.
// The joints are driven by the two thumbsticks using the ISO control pattern:
//   Left stick  X: swing          Y: arm out (push) / in (pull)
//   Right stick X: bucket curl (left) / dump (right)   Y: boom down (push) / up (pull)
// Holding the left grip switches the sticks to the tracks (left Y / right Y).
//
// Without a headset the pawn runs in desktop mode: the mouse looks around the
// cab, C switches to an orbit camera outside the machine, and AExcaHUD draws
// the gauges. Keyboard and gamepad use the same ISO pattern as the sticks.
UENUM()
enum class EExcaView : uint8
{
	Cab,
	Orbit,
};

UCLASS()
class EXCASIMULATOR_API AExcavatorPawn : public APawn
{
	GENERATED_BODY()

public:
	AExcavatorPawn();

	virtual void Tick(float DeltaSeconds) override;
	virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;
	virtual void PawnClientRestart() override;

	// Joint speeds at full stick, deg/s.
	UPROPERTY(EditAnywhere, Category = "Excavator|Speed")
	float SwingSpeed = 30.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Speed")
	float BoomSpeed = 22.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Speed")
	float ArmSpeed = 30.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Speed")
	float BucketSpeed = 50.f;

	// Track speed at full stick, cm/s (150 = 5.4 km/h).
	UPROPERTY(EditAnywhere, Category = "Excavator|Speed")
	float TravelSpeed = 150.f;

	// How quickly joints reach the commanded speed; lower feels heavier.
	UPROPERTY(EditAnywhere, Category = "Excavator|Speed")
	float HydraulicResponse = 5.f;

	// Joint limits in degrees, relative to the parent link.
	UPROPERTY(EditAnywhere, Category = "Excavator|Limits")
	FVector2D BoomLimits = FVector2D(-46.f, 62.f);

	UPROPERTY(EditAnywhere, Category = "Excavator|Limits")
	FVector2D ArmLimits = FVector2D(-156.f, -30.f);

	UPROPERTY(EditAnywhere, Category = "Excavator|Limits")
	FVector2D BucketLimits = FVector2D(-160.f, 30.f);

	// Fixed internal step of the physics model, Hz.
	UPROPERTY(EditAnywhere, Category = "Excavator|Physics", meta = (ClampMin = "30.0", ClampMax = "2000.0"))
	float PhysicsStepRate = 240.f;

	// 0.9 m^3 heaped bucket, in cm^3.
	UPROPERTY(EditAnywhere, Category = "Excavator|Digging")
	float BucketCapacity = 900000.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Digging")
	float DigRadius = 45.f;

	// Volume of each soil lump spilled when dumping, cm^3.
	UPROPERTY(EditAnywhere, Category = "Excavator|Digging")
	float ClumpVolume = 30000.f;

	// Spill rate with the bucket opening straight down, cm^3/s.
	UPROPERTY(EditAnywhere, Category = "Excavator|Digging")
	float SpillRate = 1200000.f;

	// Where the operator's eyes should be, relative to the upper structure.
	// Defaults to the eye point of the generated cab (CabLayout.h).
	UPROPERTY(EditAnywhere, Category = "Excavator|VR")
	FVector SeatEyeLocation;

	// The cab windows. Off by default: the FBX glass imports as an opaque or
	// lightly translucent material, and the frame alone reads well in VR.
	UPROPERTY(EditAnywhere, Category = "Excavator|Cab")
	bool bShowCabGlass = false;

	// Cab joystick and travel lever tilt at full stick, degrees.
	UPROPERTY(EditAnywhere, Category = "Excavator|Cab")
	float JoystickMaxTilt = 20.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Cab")
	float TravelLeverMaxTilt = 15.f;

	// Desktop (no headset) mode.
	UPROPERTY(EditAnywhere, Category = "Excavator|Desktop")
	float MouseSensitivity = 0.12f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Desktop")
	float CabFieldOfView = 95.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Desktop")
	float OrbitFieldOfView = 70.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Desktop")
	float OrbitDistance = 1700.f;

	UPROPERTY(EditAnywhere, Category = "Excavator|Desktop")
	FVector2D OrbitDistanceLimits = FVector2D(500.f, 5000.f);

	// Joint speed while the fine-control key (Ctrl / right bumper) is held.
	UPROPERTY(EditAnywhere, Category = "Excavator|Desktop", meta = (ClampMin = "0.05", ClampMax = "1.0"))
	float FineControlScale = 0.35f;

	float GetBucketFill() const { return BucketCapacity > 0.f ? BucketLoad / BucketCapacity : 0.f; }

	// Latest result of the physics model (joints, travel, bucket force).
	FExcavatorPhysicsState GetPhysicsState() const;

	// For the HUD.
	bool IsDesktopMode() const { return bDesktopMode; }
	EExcaView GetViewMode() const { return ViewMode; }
	bool IsTravelMode() const { return bTravelMode; }
	bool IsFineControl() const { return bFineControl; }
	bool IsHelpVisible() const { return bShowHelp; }
	FVector2D GetLeftStick() const { return LeftStick; }
	FVector2D GetRightStick() const { return RightStick; }
	// Cutting edge height above (+) or below (-) the soil under it, cm.
	float GetTipHeightAboveGround() const { return TipHeightAboveGround; }

protected:
	virtual void BeginPlay() override;

private:
	UStaticMeshComponent* AddPart(FName Name, USceneComponent* Parent, const FVector& Center, const FVector& SizeCm, const FLinearColor& Color);
	void CreateInputAssets();
	float ReadAxis(const UInputAction* Action) const;
	void SyncPhysicsParams();
	void ApplyPose(const FExcavatorJointState& Joints);
	void UpdateTravel(float DeltaSeconds, const FExcavatorPhysicsState& PhysicsState);
	void UpdateDigging(float DeltaSeconds);
	void SendSoilProbe(float DeltaSeconds, const ADigTerrain* T);
	void UpdateButtons();
	void UpdateCabControls(float DeltaSeconds, float LX, float LY, float RX, float RY, bool bTravel);
	UStaticMeshComponent* AddCabMesh(FName Name, const TCHAR* AssetPath, const FVector& CabLocation);
	UStaticMeshComponent* AddMachineMesh(FName Name, const TCHAR* AssetPath, USceneComponent* Parent);
	USceneComponent* GetLink(uint8 Link) const;
	FVector UpdateBucketLinkage();
	void UpdateCylinders();
	void RecenterSeat();
	void UpdateDesktopCamera(float DeltaSeconds);
	void SetViewMode(EExcaView NewView);
	FVector2D ReadAxis2D(const UInputAction* Action) const;
	bool WasPressed(const UInputAction* Action, bool& bWasDown) const;
	ADigTerrain* GetTerrain();

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UBoxComponent> Undercarriage;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> SwingPivot;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> BoomPivot;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> ArmPivot;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> BucketPivot;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> BucketTip;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> BucketCavity;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> BucketSoil;

	// Generated cab (Art/Cab, imported to /Game/Excavator/Cab). When the
	// meshes are missing, the box cab in CabBoxParts is shown instead.
	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> CabRoot;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> CabInterior;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> CabGlass;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> JoystickLeft;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> JoystickRight;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> TravelLeverLeft;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> TravelLeverRight;

	UPROPERTY()
	TArray<TObjectPtr<UStaticMeshComponent>> CabBoxParts;

	// Generated body meshes (Art/Machine, imported to /Game/Excavator/Machine).
	// When they are missing, the box parts in MachineBoxParts are shown
	// instead; the boxes stay as invisible collision either way.
	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> UndercarriageMesh;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> UpperMesh;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> BoomMesh;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> ArmMesh;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> BucketMesh;

	// Bucket linkage, placed every frame by UpdateBucketLinkage().
	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> GuideLinkMesh;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UStaticMeshComponent> PushLinkMesh;

	// Hydraulic cylinders, one barrel and one rod per entry of
	// ExcaMachine::Cylinders, re-aimed between their pins every frame.
	UPROPERTY(VisibleAnywhere)
	TArray<TObjectPtr<UStaticMeshComponent>> CylinderBarrels;

	UPROPERTY(VisibleAnywhere)
	TArray<TObjectPtr<UStaticMeshComponent>> CylinderRods;

	UPROPERTY()
	TArray<TObjectPtr<UStaticMeshComponent>> MachineBoxParts;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> VROrigin;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UCameraComponent> Camera;

	// Desktop orbit camera, centred on the machine and turning with the upper.
	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USpringArmComponent> OrbitArm;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UCameraComponent> OrbitCamera;

	UPROPERTY()
	TObjectPtr<UStaticMesh> CubeMesh;

	UPROPERTY()
	TObjectPtr<UMaterialInterface> BaseMaterial;

	UPROPERTY()
	TArray<TObjectPtr<UStaticMeshComponent>> Parts;

	UPROPERTY()
	TArray<FLinearColor> PartColors;

	UPROPERTY(Transient)
	TObjectPtr<UInputMappingContext> Mapping;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> LeftX;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> LeftY;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> RightX;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> RightY;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> TravelHold;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> Recenter;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> ResetLevel;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> FineControl;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> Look;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> Zoom;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> ToggleView;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> ToggleHelp;

	UPROPERTY(Transient)
	TObjectPtr<UInputAction> Quit;

	TWeakObjectPtr<ADigTerrain> Terrain;
	FVector BucketSoilScale = FVector::OneVector;

	TUniquePtr<IExcavatorPhysics> Physics;
	FKinematicExcavatorPhysics* Kinematic = nullptr;  // Physics, when it is the kinematic model.
	FExcavatorJointState InitialPose;
	FVector PrevTipLocation = FVector::ZeroVector;
	bool bHasPrevTip = false;

	float BucketLoad = 0.f;
	float PendingSpill = 0.f;

	float RecenterTimer = 1.f;
	bool bApplySeatOffset = false;
	bool bRecenterWasDown = false;
	bool bResetWasDown = false;
	bool bToggleViewWasDown = false;
	bool bToggleHelpWasDown = false;
	bool bQuitWasDown = false;

	bool bDesktopMode = true;
	EExcaView ViewMode = EExcaView::Cab;
	bool bTravelMode = false;
	bool bFineControl = false;
	bool bShowHelp = true;
	FVector2D LeftStick = FVector2D::ZeroVector;
	FVector2D RightStick = FVector2D::ZeroVector;
	float TipHeightAboveGround = 0.f;
	float CabLookYaw = 0.f;
	float CabLookPitch = -12.f;
	float OrbitYaw = 35.f;
	float OrbitPitch = -18.f;
};
