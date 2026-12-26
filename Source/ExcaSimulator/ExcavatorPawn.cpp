#include "ExcavatorPawn.h"

#include "CabLayout.h"
#include "DigTerrain.h"
#include "EngineUtils.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "ExcaAssets.h"
#include "HeadMountedDisplayFunctionLibrary.h"
#include "InputAction.h"
#include "InputCoreTypes.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "KinematicExcavatorPhysics.h"
#include "MachineLayout.h"
#include "SoilClump.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/LocalPlayer.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "Kismet/GameplayStatics.h"
#include "Kismet/KismetSystemLibrary.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	constexpr float GroundOffset = 45.f;     // Undercarriage half height.
	constexpr float TrackGauge = 239.f;      // Also passed to the physics model.
	constexpr float TrackHalfLength = 200.f;
	constexpr float BoomLength = 570.f;
	constexpr float ArmLength = 290.f;
	constexpr float StickDeadZone = 0.15f;

	const FLinearColor Yellow(0.80f, 0.45f, 0.02f);
	const FLinearColor DarkGrey(0.04f, 0.04f, 0.04f);
	const FLinearColor MidGrey(0.15f, 0.15f, 0.15f);
	const FLinearColor Steel(0.25f, 0.25f, 0.27f);
}

AExcavatorPawn::AExcavatorPawn()
{
	PrimaryActorTick.bCanEverTick = true;

	TUniquePtr<FKinematicExcavatorPhysics> KinematicModel = MakeUnique<FKinematicExcavatorPhysics>();
	Kinematic = KinematicModel.Get();
	Physics = MoveTemp(KinematicModel);

	static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeFinder(ExcaAssets::CubePath);
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> MaterialFinder(ExcaAssets::BaseMaterialPath);
	CubeMesh = CubeFinder.Object;
	BaseMaterial = MaterialFinder.Object;

	Undercarriage = CreateDefaultSubobject<UBoxComponent>(TEXT("Undercarriage"));
	Undercarriage->SetBoxExtent(FVector(225.f, 140.f, GroundOffset));
	Undercarriage->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	RootComponent = Undercarriage;

	MachineBoxParts.Add(AddPart(TEXT("TrackLeft"), Undercarriage, FVector(0.f, -TrackGauge * 0.5f, 0.f), FVector(445.f, 60.f, 90.f), DarkGrey));
	MachineBoxParts.Add(AddPart(TEXT("TrackRight"), Undercarriage, FVector(0.f, TrackGauge * 0.5f, 0.f), FVector(445.f, 60.f, 90.f), DarkGrey));
	MachineBoxParts.Add(AddPart(TEXT("Frame"), Undercarriage, FVector(0.f, 0.f, 10.f), FVector(300.f, 160.f, 50.f), MidGrey));

	// Upper structure. Pivot sits 1 m above the ground.
	SwingPivot = CreateDefaultSubobject<USceneComponent>(TEXT("SwingPivot"));
	SwingPivot->SetupAttachment(Undercarriage);
	SwingPivot->SetRelativeLocation(FVector(0.f, 0.f, 55.f));

	MachineBoxParts.Add(AddPart(TEXT("Deck"), SwingPivot, FVector(-20.f, 0.f, 10.f), FVector(300.f, 250.f, 20.f), Yellow));
	// Starts behind the cab (cab rear is at X -57, see CabLayout.h).
	MachineBoxParts.Add(AddPart(TEXT("EngineHouse"), SwingPivot, FVector(-115.f, 0.f, 70.f), FVector(110.f, 250.f, 100.f), Yellow));
	MachineBoxParts.Add(AddPart(TEXT("Counterweight"), SwingPivot, FVector(-185.f, 0.f, 60.f), FVector(50.f, 260.f, 100.f), MidGrey));
	MachineBoxParts.Add(AddPart(TEXT("ToolBox"), SwingPivot, FVector(60.f, 85.f, 55.f), FVector(140.f, 80.f, 70.f), Yellow));

	// Cab on the left. The generated meshes are used when they have been
	// imported; otherwise the open box cab below stands in (see BeginPlay).
	CabRoot = CreateDefaultSubobject<USceneComponent>(TEXT("CabRoot"));
	CabRoot->SetupAttachment(SwingPivot);
	CabRoot->SetRelativeLocation(ExcaCab::OriginInSwing);
	CabInterior = AddCabMesh(TEXT("CabInterior"), ExcaCab::InteriorPath, FVector::ZeroVector);
	CabInterior->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	CabGlass = AddCabMesh(TEXT("CabGlass"), ExcaCab::GlassPath, FVector::ZeroVector);
	JoystickLeft = AddCabMesh(TEXT("JoystickLeft"), ExcaCab::JoystickLeftPath, ExcaCab::JoystickLeftPivot);
	JoystickRight = AddCabMesh(TEXT("JoystickRight"), ExcaCab::JoystickRightPath, ExcaCab::JoystickRightPivot);
	TravelLeverLeft = AddCabMesh(TEXT("TravelLeverLeft"), ExcaCab::TravelLeverLeftPath, ExcaCab::TravelLeverLeftPivot);
	TravelLeverRight = AddCabMesh(TEXT("TravelLeverRight"), ExcaCab::TravelLeverRightPath, ExcaCab::TravelLeverRightPivot);

	CabBoxParts.Add(AddPart(TEXT("CabRoof"), SwingPivot, FVector(55.f, -92.f, 200.f), FVector(150.f, 95.f, 8.f), Yellow));
	CabBoxParts.Add(AddPart(TEXT("CabBack"), SwingPivot, FVector(-20.f, -92.f, 110.f), FVector(6.f, 95.f, 180.f), Yellow));
	CabBoxParts.Add(AddPart(TEXT("CabPostLeft"), SwingPivot, FVector(128.f, -137.f, 110.f), FVector(5.f, 5.f, 180.f), DarkGrey));
	CabBoxParts.Add(AddPart(TEXT("CabPostRight"), SwingPivot, FVector(128.f, -47.f, 110.f), FVector(5.f, 5.f, 180.f), DarkGrey));
	CabBoxParts.Add(AddPart(TEXT("Seat"), SwingPivot, FVector(-5.f, -92.f, 45.f), FVector(45.f, 50.f, 50.f), DarkGrey));

	SeatEyeLocation = ExcaCab::OriginInSwing + ExcaCab::EyeLocation;
	VROrigin = CreateDefaultSubobject<USceneComponent>(TEXT("VROrigin"));
	VROrigin->SetupAttachment(SwingPivot);
	VROrigin->SetRelativeLocation(SeatEyeLocation);

	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(VROrigin);
	Camera->bLockToHmd = true;

	// Desktop orbit view. Its rotation is set in world space every frame
	// (UpdateDesktopCamera), so it follows the upper without rolling.
	OrbitArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("OrbitArm"));
	OrbitArm->SetupAttachment(Undercarriage);
	OrbitArm->SetRelativeLocation(FVector(0.f, 0.f, 250.f));
	OrbitArm->SetUsingAbsoluteRotation(true);
	OrbitArm->TargetArmLength = OrbitDistance;
	OrbitArm->bDoCollisionTest = true;
	OrbitArm->ProbeSize = 20.f;
	OrbitArm->bEnableCameraLag = true;
	OrbitArm->CameraLagSpeed = 12.f;

	OrbitCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("OrbitCamera"));
	OrbitCamera->SetupAttachment(OrbitArm, USpringArmComponent::SocketName);
	OrbitCamera->SetAutoActivate(false);

	// Front attachment: boom -> arm -> bucket, each pitching about its pivot.
	BoomPivot = CreateDefaultSubobject<USceneComponent>(TEXT("BoomPivot"));
	BoomPivot->SetupAttachment(SwingPivot);
	BoomPivot->SetRelativeLocation(FVector(10.9f, 0.f, 84.6f));   // On the centre line (DX225LC side view).
	MachineBoxParts.Add(AddPart(TEXT("Boom"), BoomPivot, FVector(BoomLength * 0.5f, 0.f, 0.f), FVector(BoomLength, 50.f, 60.f), Yellow));

	ArmPivot = CreateDefaultSubobject<USceneComponent>(TEXT("ArmPivot"));
	ArmPivot->SetupAttachment(BoomPivot);
	ArmPivot->SetRelativeLocation(FVector(BoomLength, 0.f, 0.f));
	MachineBoxParts.Add(AddPart(TEXT("Arm"), ArmPivot, FVector(ArmLength * 0.5f, 0.f, 0.f), FVector(ArmLength, 40.f, 40.f), Yellow));

	// Bucket frame: X runs from the pin to the cutting edge, the opening faces -Z.
	BucketPivot = CreateDefaultSubobject<USceneComponent>(TEXT("BucketPivot"));
	BucketPivot->SetupAttachment(ArmPivot);
	BucketPivot->SetRelativeLocation(FVector(ArmLength, 0.f, 0.f));
	MachineBoxParts.Add(AddPart(TEXT("BucketBack"), BucketPivot, FVector(48.f, 0.f, 90.f), FVector(60.f, 105.f, 8.f), Steel));
	MachineBoxParts.Add(AddPart(TEXT("BucketTop"), BucketPivot, FVector(4.f, 0.f, 42.f), FVector(8.f, 105.f, 64.f), Steel));
	MachineBoxParts.Add(AddPart(TEXT("BucketSideLeft"), BucketPivot, FVector(70.f, -54.f, 45.f), FVector(140.f, 4.f, 90.f), Steel));
	MachineBoxParts.Add(AddPart(TEXT("BucketSideRight"), BucketPivot, FVector(70.f, 54.f, 45.f), FVector(140.f, 4.f, 90.f), Steel));
	for (int32 Tooth = 0; Tooth < 4; ++Tooth)
	{
		MachineBoxParts.Add(AddPart(*FString::Printf(TEXT("BucketTooth%d"), Tooth), BucketPivot,
			FVector(142.f, -36.f + Tooth * 24.f, 4.f), FVector(12.f, 8.f, 8.f), DarkGrey));
	}

	BucketTip = CreateDefaultSubobject<USceneComponent>(TEXT("BucketTip"));
	BucketTip->SetupAttachment(BucketPivot);
	BucketTip->SetRelativeLocation(FVector(149.f, 0.f, 1.f));

	BucketCavity = CreateDefaultSubobject<USceneComponent>(TEXT("BucketCavity"));
	BucketCavity->SetupAttachment(BucketPivot);
	BucketCavity->SetRelativeLocation(FVector(62.f, 0.f, 45.f));

	// Generated body meshes; each mesh's origin is the component it hangs on.
	UndercarriageMesh = AddMachineMesh(TEXT("UndercarriageMesh"), ExcaMachine::UndercarriagePath, Undercarriage);
	UpperMesh = AddMachineMesh(TEXT("UpperMesh"), ExcaMachine::UpperPath, SwingPivot);
	BoomMesh = AddMachineMesh(TEXT("BoomMesh"), ExcaMachine::BoomPath, BoomPivot);
	ArmMesh = AddMachineMesh(TEXT("ArmMesh"), ExcaMachine::ArmPath, ArmPivot);
	BucketMesh = AddMachineMesh(TEXT("BucketMesh"), ExcaMachine::BucketPath, BucketPivot);
	GuideLinkMesh = AddMachineMesh(TEXT("GuideLinkMesh"), ExcaMachine::GuideLinkPath, ArmPivot);
	PushLinkMesh = AddMachineMesh(TEXT("PushLinkMesh"), ExcaMachine::PushLinkPath, ArmPivot);
	for (const ExcaMachine::FCylinder& Cyl : ExcaMachine::Cylinders)
	{
		CylinderBarrels.Add(AddMachineMesh(*FString::Printf(TEXT("%sBarrel"), Cyl.Name), Cyl.BarrelPath, SwingPivot));
		CylinderRods.Add(AddMachineMesh(*FString::Printf(TEXT("%sRod"), Cyl.Name), Cyl.RodPath, SwingPivot));
	}

	BucketSoil = AddPart(TEXT("BucketSoil"), BucketCavity, FVector::ZeroVector, FVector(100.f, 88.f, 50.f), ExcaAssets::SoilColor);
	BucketSoil->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	BucketSoil->SetVisibility(false);
	BucketSoilScale = BucketSoil->GetRelativeScale3D();
}

UStaticMeshComponent* AExcavatorPawn::AddPart(FName Name, USceneComponent* Parent, const FVector& Center, const FVector& SizeCm, const FLinearColor& Color)
{
	// The engine cube is 100 cm on each side, centred on its origin.
	UStaticMeshComponent* Part = CreateDefaultSubobject<UStaticMeshComponent>(Name);
	Part->SetupAttachment(Parent);
	Part->SetStaticMesh(CubeMesh);
	Part->SetRelativeLocation(Center);
	Part->SetRelativeScale3D(SizeCm / 100.f);
	Part->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	Parts.Add(Part);
	PartColors.Add(Color);
	return Part;
}

UStaticMeshComponent* AExcavatorPawn::AddCabMesh(FName Name, const TCHAR* AssetPath, const FVector& CabLocation)
{
	// The meshes are optional, so look them up quietly instead of through
	// ConstructorHelpers, which logs an error when an asset is missing.
	UStaticMeshComponent* Part = CreateDefaultSubobject<UStaticMeshComponent>(Name);
	Part->SetupAttachment(CabRoot);
	Part->SetRelativeLocation(CabLocation);
	Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Part->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, AssetPath, nullptr, LOAD_NoWarn | LOAD_Quiet));
	return Part;
}

UStaticMeshComponent* AExcavatorPawn::AddMachineMesh(FName Name, const TCHAR* AssetPath, USceneComponent* Parent)
{
	UStaticMeshComponent* Part = CreateDefaultSubobject<UStaticMeshComponent>(Name);
	Part->SetupAttachment(Parent);
	Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Part->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, AssetPath, nullptr, LOAD_NoWarn | LOAD_Quiet));
	return Part;
}

USceneComponent* AExcavatorPawn::GetLink(uint8 Link) const
{
	switch (static_cast<ExcaMachine::ELink>(Link))
	{
	case ExcaMachine::ELink::Boom: return BoomPivot;
	case ExcaMachine::ELink::Arm: return ArmPivot;
	case ExcaMachine::ELink::Bucket: return BucketPivot;
	default: return SwingPivot;
	}
}

FVector AExcavatorPawn::UpdateBucketLinkage()
{
	// Four-bar in the arm's X-Z plane: the guide link turns on the arm, the
	// push link on the bucket, and they meet at the bucket cylinder's rod eye.
	// Same solution as linkage_joint() in Tools/Blender/build_machine.py.
	const FVector Guide = ExcaMachine::GuidePin;
	const FVector Link = ArmPivot->GetComponentTransform().InverseTransformPosition(
		BucketPivot->GetComponentTransform().TransformPosition(ExcaMachine::LinkPin));
	const float Dx = Link.X - Guide.X;
	const float Dz = Link.Z - Guide.Z;
	const float D = FMath::Max(FMath::Sqrt(Dx * Dx + Dz * Dz), KINDA_SMALL_NUMBER);
	const float G = ExcaMachine::GuideLinkLength;
	const float P = ExcaMachine::PushLinkLength;
	const float A = (G * G - P * P + D * D) / (2.f * D);
	const float H = FMath::Sqrt(FMath::Max(G * G - A * A, 0.f));   // 0 if out of reach: links in line
	const FVector Joint(Guide.X + (A * Dx - H * Dz) / D, 0.f, Guide.Z + (A * Dz + H * Dx) / D);

	auto PitchTo = [](const FVector& From, const FVector& To)
	{
		return FRotator(FMath::RadiansToDegrees(FMath::Atan2(To.Z - From.Z, To.X - From.X)), 0.f, 0.f);
	};
	GuideLinkMesh->SetRelativeLocationAndRotation(Guide, PitchTo(Guide, Joint));
	PushLinkMesh->SetRelativeLocationAndRotation(FVector(Link.X, 0.f, Link.Z), PitchTo(Link, Joint));
	return Joint;
}

void AExcavatorPawn::UpdateCylinders()
{
	const FVector LinkageJoint = ArmPivot->GetComponentTransform().TransformPosition(UpdateBucketLinkage());

	// Every pin axis is parallel to the swing frame's Y, so each cylinder
	// lies in a plane of constant Y there: aim X from pin to pin, keep Y.
	const FTransform& Swing = SwingPivot->GetComponentTransform();
	for (int32 i = 0; i < CylinderBarrels.Num(); ++i)
	{
		const ExcaMachine::FCylinder& Cyl = ExcaMachine::Cylinders[i];
		const FVector Base = Swing.InverseTransformPosition(
			GetLink(static_cast<uint8>(Cyl.BaseLink))->GetComponentTransform().TransformPosition(Cyl.BasePin));
		const FVector RodEnd = Swing.InverseTransformPosition(Cyl.RodLink == ExcaMachine::ELink::Linkage
			? LinkageJoint
			: GetLink(static_cast<uint8>(Cyl.RodLink))->GetComponentTransform().TransformPosition(Cyl.RodPin));
		const FRotator Aim = FRotationMatrix::MakeFromXY(RodEnd - Base, FVector::YAxisVector).Rotator();
		CylinderBarrels[i]->SetRelativeLocationAndRotation(Base, Aim);
		CylinderRods[i]->SetRelativeLocationAndRotation(RodEnd, Aim);
	}
}

void AExcavatorPawn::BeginPlay()
{
	Super::BeginPlay();

	const bool bHasCab = CabInterior->GetStaticMesh() != nullptr;
	for (UStaticMeshComponent* Box : CabBoxParts)
	{
		Box->SetVisibility(!bHasCab);
		Box->SetCollisionEnabled(bHasCab ? ECollisionEnabled::NoCollision : ECollisionEnabled::QueryAndPhysics);
	}
	CabRoot->SetVisibility(bHasCab, true);
	CabGlass->SetVisibility(bHasCab && bShowCabGlass);
	if (!bHasCab)
	{
		CabInterior->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		UE_LOG(LogTemp, Log, TEXT("Cab meshes not imported; using the box cab. Run Tools/UE/import_cab.py."));
	}

	const bool bHasMachine = UpperMesh->GetStaticMesh() != nullptr;
	for (UStaticMeshComponent* Box : MachineBoxParts)
	{
		Box->SetVisibility(!bHasMachine);
	}
	if (!bHasMachine)
	{
		UE_LOG(LogTemp, Log, TEXT("Machine meshes not imported; using the box machine. Run Tools/UE/import_cab.py."));
	}

	for (int32 i = 0; i < Parts.Num(); ++i)
	{
		Parts[i]->SetMaterial(0, ExcaAssets::MakeColor(BaseMaterial, this, PartColors[i]));
	}
	SyncPhysicsParams();
	Physics->Reset(InitialPose);
	ApplyPose(InitialPose);
	UpdateCylinders();
	bHasPrevTip = false;

	// VR Preview / -vr turns the headset on before play starts; otherwise run
	// on the monitor with mouse look and the HUD.
	bDesktopMode = !UHeadMountedDisplayFunctionLibrary::IsHeadMountedDisplayEnabled();
	if (bDesktopMode)
	{
		RecenterTimer = 0.f;
		Camera->bLockToHmd = false;
		Camera->SetFieldOfView(CabFieldOfView);
		OrbitCamera->SetFieldOfView(OrbitFieldOfView);
		OrbitArm->TargetArmLength = OrbitDistance;
	}
	SetViewMode(EExcaView::Cab);
	UpdateDesktopCamera(0.f);
}

void AExcavatorPawn::SetViewMode(EExcaView NewView)
{
	ViewMode = bDesktopMode ? NewView : EExcaView::Cab;
	// The view target uses the first active camera component it finds.
	Camera->SetActive(ViewMode == EExcaView::Cab);
	OrbitCamera->SetActive(ViewMode == EExcaView::Orbit);
	if (APlayerController* PC = Cast<APlayerController>(GetController()))
	{
		PC->SetViewTarget(this);
	}
}

void AExcavatorPawn::UpdateDesktopCamera(float DeltaSeconds)
{
	if (!bDesktopMode)
	{
		return;
	}
	const FVector2D Delta = ReadAxis2D(Look) * MouseSensitivity;
	if (ViewMode == EExcaView::Cab)
	{
		// Head turn relative to the seat, so the view swings with the upper.
		CabLookYaw = FMath::Clamp(CabLookYaw + Delta.X, -160.f, 160.f);
		CabLookPitch = FMath::Clamp(CabLookPitch + Delta.Y, -70.f, 45.f);
		Camera->SetRelativeRotation(FRotator(CabLookPitch, CabLookYaw, 0.f));
	}
	else
	{
		OrbitYaw = FMath::UnwindDegrees(OrbitYaw + Delta.X);
		OrbitPitch = FMath::Clamp(OrbitPitch + Delta.Y, -80.f, 5.f);
		const float ZoomIn = ReadAxis(Zoom);
		if (!FMath::IsNearlyZero(ZoomIn))
		{
			OrbitDistance = FMath::Clamp(OrbitDistance * FMath::Pow(0.9f, ZoomIn), OrbitDistanceLimits.X, OrbitDistanceLimits.Y);
			OrbitArm->TargetArmLength = OrbitDistance;
		}
		OrbitArm->SetWorldRotation(FRotator(OrbitPitch, SwingPivot->GetComponentRotation().Yaw + OrbitYaw, 0.f));
	}
}

FExcavatorPhysicsState AExcavatorPawn::GetPhysicsState() const
{
	return Physics ? Physics->GetState() : FExcavatorPhysicsState();
}

void AExcavatorPawn::SyncPhysicsParams()
{
	if (!Kinematic)
	{
		return;
	}
	FKinematicExcavatorParams& P = Kinematic->Params;
	P.SwingSpeed = SwingSpeed;
	P.BoomSpeed = BoomSpeed;
	P.ArmSpeed = ArmSpeed;
	P.BucketSpeed = BucketSpeed;
	P.TravelSpeed = TravelSpeed;
	P.TrackGauge = TrackGauge;
	P.HydraulicResponse = HydraulicResponse;
	P.BoomLimits = BoomLimits;
	P.ArmLimits = ArmLimits;
	P.BucketLimits = BucketLimits;
	P.StepSeconds = 1.f / FMath::Max(PhysicsStepRate, 1.f);
}

void AExcavatorPawn::CreateInputAssets()
{
	if (Mapping)
	{
		return;
	}

	// Actions are built in code so the prototype needs no editor assets.
	Mapping = NewObject<UInputMappingContext>(this, TEXT("ExcavatorMapping"));

	auto MakeAction = [this](const TCHAR* Name)
	{
		UInputAction* Action = NewObject<UInputAction>(this, Name);
		Action->ValueType = EInputActionValueType::Axis1D;
		return Action;
	};
	LeftX = MakeAction(TEXT("LeftX"));
	LeftY = MakeAction(TEXT("LeftY"));
	RightX = MakeAction(TEXT("RightX"));
	RightY = MakeAction(TEXT("RightY"));
	TravelHold = MakeAction(TEXT("TravelHold"));
	Recenter = MakeAction(TEXT("Recenter"));
	ResetLevel = MakeAction(TEXT("ResetLevel"));
	FineControl = MakeAction(TEXT("FineControl"));
	Zoom = MakeAction(TEXT("Zoom"));
	ToggleView = MakeAction(TEXT("ToggleView"));
	ToggleHelp = MakeAction(TEXT("ToggleHelp"));
	Quit = MakeAction(TEXT("Quit"));
	Look = NewObject<UInputAction>(this, TEXT("Look"));
	Look->ValueType = EInputActionValueType::Axis2D;

	auto Stick = [this](UInputAction* Action, const FKey& Key)
	{
		UInputModifierDeadZone* DeadZone = NewObject<UInputModifierDeadZone>(Mapping);
		DeadZone->LowerThreshold = StickDeadZone;
		DeadZone->Type = EDeadZoneType::Axial;
		Mapping->MapKey(Action, Key).Modifiers.Add(DeadZone);
	};
	auto Button = [this](UInputAction* Action, const FKey& Key, bool bNegate = false)
	{
		FEnhancedActionKeyMapping& KeyMapping = Mapping->MapKey(Action, Key);
		if (bNegate)
		{
			KeyMapping.Modifiers.Add(NewObject<UInputModifierNegate>(Mapping));
		}
	};

	// Quest Touch controllers, then gamepad and keyboard for desktop testing.
	Stick(LeftX, EKeys::OculusTouch_Left_Thumbstick_X);
	Stick(LeftY, EKeys::OculusTouch_Left_Thumbstick_Y);
	Stick(RightX, EKeys::OculusTouch_Right_Thumbstick_X);
	Stick(RightY, EKeys::OculusTouch_Right_Thumbstick_Y);
	Stick(LeftX, EKeys::Gamepad_LeftX);
	Stick(LeftY, EKeys::Gamepad_LeftY);
	Stick(RightX, EKeys::Gamepad_RightX);
	Stick(RightY, EKeys::Gamepad_RightY);

	Button(LeftX, EKeys::D);
	Button(LeftX, EKeys::A, true);
	Button(LeftY, EKeys::W);
	Button(LeftY, EKeys::S, true);
	Button(RightX, EKeys::Right);
	Button(RightX, EKeys::Left, true);
	Button(RightY, EKeys::Up);
	Button(RightY, EKeys::Down, true);

	Button(TravelHold, EKeys::OculusTouch_Left_Grip_Click);
	Button(TravelHold, EKeys::Gamepad_LeftShoulder);
	Button(TravelHold, EKeys::LeftShift);

	Button(Recenter, EKeys::OculusTouch_Right_A_Click);
	Button(Recenter, EKeys::Gamepad_FaceButton_Top);
	Button(Recenter, EKeys::R);

	Button(ResetLevel, EKeys::OculusTouch_Right_B_Click);
	Button(ResetLevel, EKeys::Gamepad_Special_Left);
	Button(ResetLevel, EKeys::BackSpace);

	// Desktop: mouse look, camera switch, fine control, HUD help.
	Mapping->MapKey(Look, EKeys::Mouse2D);
	Button(Zoom, EKeys::MouseWheelAxis);
	Button(Zoom, EKeys::PageUp);
	Button(Zoom, EKeys::PageDown, true);

	Button(FineControl, EKeys::LeftControl);
	Button(FineControl, EKeys::Gamepad_RightShoulder);

	Button(ToggleView, EKeys::C);
	Button(ToggleView, EKeys::Gamepad_FaceButton_Right);
	Button(Recenter, EKeys::MiddleMouseButton);

	Button(ToggleHelp, EKeys::H);
	Button(ToggleHelp, EKeys::Gamepad_Special_Right);

	Button(Quit, EKeys::Escape);
}

void AExcavatorPawn::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);
	CreateInputAssets();

	UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(PlayerInputComponent);
	if (!Input)
	{
		UE_LOG(LogTemp, Error, TEXT("ExcavatorPawn needs EnhancedInputComponent as the default input component class."));
		return;
	}
	for (UInputAction* Action : { LeftX.Get(), LeftY.Get(), RightX.Get(), RightY.Get(), TravelHold.Get(), Recenter.Get(), ResetLevel.Get(),
		FineControl.Get(), Look.Get(), Zoom.Get(), ToggleView.Get(), ToggleHelp.Get(), Quit.Get() })
	{
		Input->BindActionValue(Action);
	}
}

void AExcavatorPawn::PawnClientRestart()
{
	Super::PawnClientRestart();
	CreateInputAssets();

	if (APlayerController* PC = Cast<APlayerController>(GetController()))
	{
		if (UEnhancedInputLocalPlayerSubsystem* Subsystem = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			Subsystem->AddMappingContext(Mapping, 0);
		}
	}
}

float AExcavatorPawn::ReadAxis(const UInputAction* Action) const
{
	const UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(InputComponent);
	return Input && Action ? Input->GetBoundActionValue(Action).Get<float>() : 0.f;
}

FVector2D AExcavatorPawn::ReadAxis2D(const UInputAction* Action) const
{
	const UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(InputComponent);
	return Input && Action ? Input->GetBoundActionValue(Action).Get<FVector2D>() : FVector2D::ZeroVector;
}

bool AExcavatorPawn::WasPressed(const UInputAction* Action, bool& bWasDown) const
{
	const bool bDown = ReadAxis(Action) > 0.5f;
	const bool bPressed = bDown && !bWasDown;
	bWasDown = bDown;
	return bPressed;
}

void AExcavatorPawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);

	const float LX = FMath::Clamp(ReadAxis(LeftX), -1.f, 1.f);
	const float LY = FMath::Clamp(ReadAxis(LeftY), -1.f, 1.f);
	const float RX = FMath::Clamp(ReadAxis(RightX), -1.f, 1.f);
	const float RY = FMath::Clamp(ReadAxis(RightY), -1.f, 1.f);

	LeftStick = FVector2D(LX, LY);
	RightStick = FVector2D(RX, RY);
	bTravelMode = ReadAxis(TravelHold) > 0.5f;
	bFineControl = ReadAxis(FineControl) > 0.5f;
	const float Scale = bFineControl ? FineControlScale : 1.f;

	FExcavatorCommand Command;
	if (bTravelMode)
	{
		Command.LeftTrack = LY * Scale;
		Command.RightTrack = RY * Scale;
	}
	else
	{
		Command.Swing = LX * Scale;
		Command.Boom = -RY * Scale;
		Command.Arm = LY * Scale;
		Command.Bucket = RX * Scale;
	}

	// The model still holds the soil probe measured at the end of last frame.
	SyncPhysicsParams();
	Physics->SetCommand(Command);
	Physics->Advance(DeltaSeconds);
	const FExcavatorPhysicsState PhysicsState = Physics->GetState();

	ApplyPose(PhysicsState.Joints);
	UpdateCylinders();
	UpdateCabControls(DeltaSeconds, LX, LY, RX, RY, bTravelMode);
	UpdateTravel(DeltaSeconds, PhysicsState);
	UpdateDigging(DeltaSeconds);
	UpdateButtons();
	UpdateDesktopCamera(DeltaSeconds);

	if (bApplySeatOffset)
	{
		// The HMD pose after the reset is now in the camera's relative
		// location; shift the origin so the eyes land on the seat.
		bApplySeatOffset = false;
		VROrigin->SetRelativeLocation(SeatEyeLocation - Camera->GetRelativeLocation());
	}
	if (RecenterTimer > 0.f)
	{
		RecenterTimer -= DeltaSeconds;
		if (RecenterTimer <= 0.f)
		{
			RecenterSeat();
		}
	}
}

void AExcavatorPawn::ApplyPose(const FExcavatorJointState& Joints)
{
	SwingPivot->SetRelativeRotation(FRotator(0.f, Joints.SwingDeg, 0.f));
	BoomPivot->SetRelativeRotation(FRotator(Joints.BoomDeg, 0.f, 0.f));
	ArmPivot->SetRelativeRotation(FRotator(Joints.ArmDeg, 0.f, 0.f));
	BucketPivot->SetRelativeRotation(FRotator(Joints.BucketDeg, 0.f, 0.f));
}

void AExcavatorPawn::UpdateCabControls(float DeltaSeconds, float LX, float LY, float RX, float RY, bool bTravel)
{
	// The cab controls follow the operator's hands: pushing a stick forward
	// tips the top forward (negative pitch), pushing it right rolls it right.
	auto Tilt = [DeltaSeconds](UStaticMeshComponent* Part, float Forward, float Right, float MaxDeg)
	{
		const FRotator Target(-Forward * MaxDeg, 0.f, Right * MaxDeg);
		Part->SetRelativeRotation(FMath::RInterpTo(Part->GetRelativeRotation(), Target, DeltaSeconds, 15.f));
	};
	const float J = bTravel ? 0.f : 1.f;
	const float T = bTravel ? 1.f : 0.f;
	Tilt(JoystickLeft, LY * J, LX * J, JoystickMaxTilt);
	Tilt(JoystickRight, RY * J, RX * J, JoystickMaxTilt);
	Tilt(TravelLeverLeft, LY * T, 0.f, TravelLeverMaxTilt);
	Tilt(TravelLeverRight, RY * T, 0.f, TravelLeverMaxTilt);
}

void AExcavatorPawn::UpdateTravel(float DeltaSeconds, const FExcavatorPhysicsState& PhysicsState)
{
	const float Speed = PhysicsState.ForwardSpeed;
	const float YawRateDeg = PhysicsState.YawRate;

	FRotator Rotation = GetActorRotation();
	Rotation.Yaw += YawRateDeg * DeltaSeconds;
	FVector Location = GetActorLocation() + Rotation.Vector() * Speed * DeltaSeconds;

	// Sit on the highest ground under the four track ends.
	if (ADigTerrain* T = GetTerrain())
	{
		const FVector Forward = Rotation.Vector() * TrackHalfLength;
		const FVector Right = FRotationMatrix(Rotation).GetUnitAxis(EAxis::Y) * (TrackGauge * 0.5f);
		float GroundZ = -UE_BIG_NUMBER;
		for (const FVector& Corner : { Forward + Right, Forward - Right, -Forward + Right, -Forward - Right })
		{
			GroundZ = FMath::Max(GroundZ, T->GetHeightAt(FVector2D(Location + Corner)));
		}
		Location.Z = FMath::FInterpTo(Location.Z, GroundZ + GroundOffset, DeltaSeconds, 8.f);
	}

	SetActorLocationAndRotation(Location, Rotation);
}

void AExcavatorPawn::UpdateDigging(float DeltaSeconds)
{
	ADigTerrain* T = GetTerrain();
	if (!T)
	{
		SendSoilProbe(DeltaSeconds, nullptr);
		return;
	}

	// The mouth faces the bucket's -Z (the shell bulges toward +Z), so a positive up.Z means it is
	// tipped toward the ground and the load pours out.
	const float Tilt = BucketPivot->GetUpVector().Z - 0.15f;
	if (Tilt > 0.f && (BucketLoad > 0.f || PendingSpill > 0.f))
	{
		const float Out = FMath::Min(BucketLoad, SpillRate * Tilt * DeltaSeconds);
		BucketLoad -= Out;
		PendingSpill += Out;

		const bool bEmpty = BucketLoad <= UE_KINDA_SMALL_NUMBER;
		while (PendingSpill >= ClumpVolume || (bEmpty && PendingSpill > 0.f))
		{
			const float Volume = FMath::Min(PendingSpill, ClumpVolume);
			PendingSpill -= Volume;

			FActorSpawnParameters Params;
			Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
			const FVector Jitter = FMath::VRand() * 10.f;
			if (ASoilClump* Clump = GetWorld()->SpawnActor<ASoilClump>(BucketCavity->GetComponentLocation() + Jitter, FRotator::ZeroRotator, Params))
			{
				Clump->Init(Volume, T);
			}
		}
	}
	else
	{
		const FVector Tip = BucketTip->GetComponentLocation();
		if (Tip.Z < T->GetHeightAt(FVector2D(Tip)))
		{
			BucketLoad += T->Dig(Tip, DigRadius, BucketCapacity - BucketLoad);
		}
	}

	const float Fill = GetBucketFill();
	BucketSoil->SetVisibility(Fill > 0.02f);
	BucketSoil->SetRelativeScale3D(BucketSoilScale * FMath::Pow(FMath::Clamp(Fill, 0.f, 1.f), 1.f / 3.f));

	SendSoilProbe(DeltaSeconds, T);
}

void AExcavatorPawn::SendSoilProbe(float DeltaSeconds, const ADigTerrain* T)
{
	// Tells the physics model what the bucket is touching. The model may turn
	// this into digging resistance; the terrain itself is only edited here.
	FBucketSoilProbe Probe;
	Probe.TipLocation = BucketTip->GetComponentLocation();
	Probe.TipVelocity = bHasPrevTip && DeltaSeconds > UE_KINDA_SMALL_NUMBER
		? (Probe.TipLocation - PrevTipLocation) / DeltaSeconds
		: FVector::ZeroVector;
	Probe.CutDirection = BucketPivot->GetForwardVector();
	Probe.SoilSurfaceZ = T ? T->GetHeightAt(FVector2D(Probe.TipLocation)) : GetActorLocation().Z - GroundOffset;
	Probe.CutDepth = FMath::Max(0.f, Probe.SoilSurfaceZ - Probe.TipLocation.Z);
	Probe.BucketLoadCm3 = BucketLoad;
	Probe.bInSoil = T && Probe.CutDepth > 0.f && T->IsInside(FVector2D(Probe.TipLocation));
	TipHeightAboveGround = Probe.TipLocation.Z - Probe.SoilSurfaceZ;
	Physics->SetSoilProbe(Probe);

	PrevTipLocation = Probe.TipLocation;
	bHasPrevTip = true;
}

void AExcavatorPawn::UpdateButtons()
{
	const bool bRecenterDown = ReadAxis(Recenter) > 0.5f;
	if (bRecenterDown && !bRecenterWasDown)
	{
		RecenterSeat();
	}
	bRecenterWasDown = bRecenterDown;

	const bool bResetDown = ReadAxis(ResetLevel) > 0.5f;
	if (bResetDown && !bResetWasDown)
	{
		UGameplayStatics::OpenLevel(this, FName(*UGameplayStatics::GetCurrentLevelName(this, true)));
	}
	bResetWasDown = bResetDown;

	if (WasPressed(ToggleView, bToggleViewWasDown))
	{
		SetViewMode(ViewMode == EExcaView::Cab ? EExcaView::Orbit : EExcaView::Cab);
	}
	if (WasPressed(ToggleHelp, bToggleHelpWasDown))
	{
		bShowHelp = !bShowHelp;
	}
	// Esc ends a standalone or packaged run; in the editor it already stops PIE.
	if (WasPressed(Quit, bQuitWasDown) && GetWorld()->WorldType == EWorldType::Game)
	{
		UKismetSystemLibrary::QuitGame(this, Cast<APlayerController>(GetController()), EQuitPreference::Quit, false);
	}
}

void AExcavatorPawn::RecenterSeat()
{
	if (UHeadMountedDisplayFunctionLibrary::IsHeadMountedDisplayEnabled())
	{
		UHeadMountedDisplayFunctionLibrary::ResetOrientationAndPosition(0.f, EOrientPositionSelector::Orientation);
		bApplySeatOffset = true;
	}
	else
	{
		VROrigin->SetRelativeLocation(SeatEyeLocation);
		CabLookYaw = 0.f;
		CabLookPitch = -12.f;
		OrbitYaw = 35.f;
		OrbitPitch = -18.f;
	}
}

ADigTerrain* AExcavatorPawn::GetTerrain()
{
	if (!Terrain.IsValid())
	{
		TActorIterator<ADigTerrain> It(GetWorld());
		Terrain = It ? *It : nullptr;
	}
	return Terrain.Get();
}
