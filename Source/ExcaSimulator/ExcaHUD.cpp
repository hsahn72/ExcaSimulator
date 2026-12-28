#include "ExcaHUD.h"

#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "ExcavatorPawn.h"

namespace
{
	const FLinearColor PanelColor(0.f, 0.f, 0.f, 0.55f);
	const FLinearColor Dim(0.65f, 0.65f, 0.65f);
	const FLinearColor Accent(1.f, 0.62f, 0.1f);
	const FLinearColor Warn(1.f, 0.25f, 0.2f);
	const FLinearColor Good(0.35f, 0.85f, 0.4f);
	constexpr float LineHeight = 20.f;
}

void AExcaHUD::DrawHUD()
{
	Super::DrawHUD();

	const AExcavatorPawn* Pawn = Cast<AExcavatorPawn>(GetOwningPawn());
	if (!Canvas || !Pawn || !Pawn->IsDesktopMode())
	{
		return;
	}
	// Laid out for 1080p and scaled with the window height.
	UIScale = FMath::Clamp(Canvas->ClipY / 1080.f, 0.6f, 2.f);

	DrawStatus(*Pawn, 20.f * UIScale, 20.f * UIScale);

	const float StickSize = 110.f * UIScale;
	const float StickY = Canvas->ClipY - StickSize - 50.f * UIScale;
	if (Pawn->IsTravelMode())
	{
		DrawStick(Pawn->GetLeftStick(), TEXT("LEFT TRACK"), TEXT(""), TEXT("fwd / rev"), 30.f * UIScale, StickY, StickSize);
		DrawStick(Pawn->GetRightStick(), TEXT("RIGHT TRACK"), TEXT(""), TEXT("fwd / rev"), 60.f * UIScale + StickSize, StickY, StickSize);
	}
	else
	{
		DrawStick(Pawn->GetLeftStick(), TEXT("LEFT"), TEXT("swing"), TEXT("arm out / in"), 30.f * UIScale, StickY, StickSize);
		DrawStick(Pawn->GetRightStick(), TEXT("RIGHT"), TEXT("bucket curl / dump"), TEXT("boom down / up"), 60.f * UIScale + StickSize, StickY, StickSize);
	}

	if (Pawn->IsHelpVisible())
	{
		DrawHelp(Canvas->ClipX - 380.f * UIScale, 20.f * UIScale);
	}
	else
	{
		Text(TEXT("H: controls"), Canvas->ClipX - 130.f * UIScale, 20.f * UIScale, Dim);
	}
}

void AExcaHUD::DrawStatus(const AExcavatorPawn& Pawn, float X, float Y)
{
	const FExcavatorPhysicsState State = Pawn.GetPhysicsState();
	const FExcavatorJointState& J = State.Joints;

	DrawPanel(X, Y, 330.f * UIScale, 262.f * UIScale);
	X += 14.f * UIScale;
	Y += 10.f * UIScale;
	const float L = LineHeight * UIScale;

	Text(TEXT("EXCAVATOR SIMULATOR"), X, Y, Accent, 1.1f);
	Y += L * 1.3f;

	const TCHAR* View = Pawn.GetViewMode() == EExcaView::Cab ? TEXT("CAB") : TEXT("ORBIT");
	Text(FString::Printf(TEXT("View  %s    [C] switch"), View), X, Y);
	Y += L;
	FString Mode = Pawn.IsTravelMode() ? TEXT("TRAVEL") : TEXT("WORK");
	if (Pawn.IsFineControl())
	{
		Mode += TEXT("  (fine)");
	}
	Text(FString::Printf(TEXT("Mode  %s"), *Mode), X, Y, Pawn.IsTravelMode() ? Accent : FLinearColor::White);
	Y += L * 1.3f;

	// Joint angles, red when within a degree of a limit.
	auto Joint = [&](const TCHAR* Name, float Deg, const FVector2D& Limits)
	{
		const bool bAtLimit = Limits.X < Limits.Y && (Deg <= Limits.X + 1.f || Deg >= Limits.Y - 1.f);
		const FLinearColor Color = bAtLimit ? Warn : FLinearColor::White;
		Text(Name, X, Y, Color);
		Text(FString::Printf(TEXT("%.1f deg"), Deg), X + 90.f * UIScale, Y, Color);
		if (bAtLimit)
		{
			Text(TEXT("LIMIT"), X + 220.f * UIScale, Y, Warn);
		}
		Y += L;
	};
	Joint(TEXT("Swing"), FMath::UnwindDegrees(J.SwingDeg), FVector2D::ZeroVector);
	Joint(TEXT("Boom"), J.BoomDeg, Pawn.BoomLimits);
	Joint(TEXT("Arm"), J.ArmDeg, Pawn.ArmLimits);
	Joint(TEXT("Bucket"), J.BucketDeg, Pawn.BucketLimits);
	Y += L * 0.3f;

	const float Tip = Pawn.GetTipHeightAboveGround() / 100.f;
	Text(FString::Printf(TEXT("Tip   %+.2f m %s"), Tip, Tip < 0.f ? TEXT("(in soil)") : TEXT("")), X, Y, Tip < 0.f ? Accent : FLinearColor::White);
	Y += L;
	Text(FString::Printf(TEXT("Speed %.1f km/h"), FMath::Abs(State.ForwardSpeed) * 0.036f), X, Y);
	Y += L * 1.2f;

	// Bucket load bar.
	const float Fill = FMath::Clamp(Pawn.GetBucketFill(), 0.f, 1.f);
	Text(FString::Printf(TEXT("Load  %3.0f%%  (%.2f m3)"), Fill * 100.f, Fill * Pawn.BucketCapacity / 1.0e6f), X, Y);
	Y += L;
	const float BarW = 300.f * UIScale;
	const float BarH = 10.f * UIScale;
	DrawRect(FLinearColor(0.2f, 0.2f, 0.2f, 0.9f), X, Y, BarW, BarH);
	DrawRect(Fill > 0.95f ? Good : Accent, X, Y, BarW * Fill, BarH);
}

void AExcaHUD::DrawStick(const FVector2D& Stick, const FString& Label, const FString& AxisX, const FString& AxisY, float X, float Y, float Size)
{
	DrawPanel(X, Y, Size, Size);
	const float C = Size * 0.5f;
	DrawLine(X + C, Y + 6.f, X + C, Y + Size - 6.f, Dim, 1.f);
	DrawLine(X + 6.f, Y + C, X + Size - 6.f, Y + C, Dim, 1.f);
	// Stick forward (+Y) is up on screen.
	const float Dot = 12.f * UIScale;
	const float PX = X + C + Stick.X * (C - Dot);
	const float PY = Y + C - Stick.Y * (C - Dot);
	DrawRect(Accent, PX - Dot * 0.5f, PY - Dot * 0.5f, Dot, Dot);

	Text(Label, X, Y - LineHeight * UIScale, Accent, 0.9f);
	Text(AxisY, X, Y + Size + 4.f * UIScale, Dim, 0.8f);
	if (!AxisX.IsEmpty())
	{
		Text(TEXT("<> ") + AxisX, X, Y + Size + 4.f * UIScale + LineHeight * 0.8f * UIScale, Dim, 0.8f);
	}
}

void AExcaHUD::DrawHelp(float X, float Y)
{
	struct FLine { const TCHAR* Action; const TCHAR* Keys; };
	static const FLine Lines[] = {
		{ TEXT("CONTROLS (ISO)"), TEXT("keyboard / gamepad") },
		{ TEXT("Swing left / right"), TEXT("A  D  /  L stick") },
		{ TEXT("Arm out / in"), TEXT("W  S  /  L stick") },
		{ TEXT("Boom down / up"), TEXT("Up  Down  /  R stick") },
		{ TEXT("Bucket curl / dump"), TEXT("Left  Right  /  R stick") },
		{ TEXT("Travel (hold)"), TEXT("Shift  /  LB") },
		{ TEXT("   left / right track"), TEXT("W S  ,  Up Down") },
		{ TEXT("Fine control (hold)"), TEXT("Ctrl  /  RB") },
		{ TEXT(""), TEXT("") },
		{ TEXT("Look around"), TEXT("mouse") },
		{ TEXT("Cab / orbit camera"), TEXT("C  /  B") },
		{ TEXT("Orbit zoom"), TEXT("wheel, PgUp PgDn") },
		{ TEXT("Reset view"), TEXT("R, middle click") },
		{ TEXT("Restart"), TEXT("Backspace  /  View") },
		{ TEXT("Hide this panel"), TEXT("H  /  Menu") },
		{ TEXT("Quit (packaged game)"), TEXT("Esc") },
	};
	const float L = LineHeight * UIScale * 0.95f;
	DrawPanel(X, Y, 360.f * UIScale, (UE_ARRAY_COUNT(Lines) + 0.8f) * L);
	X += 12.f * UIScale;
	Y += 8.f * UIScale;
	for (int32 i = 0; i < UE_ARRAY_COUNT(Lines); ++i)
	{
		const FLinearColor Color = i == 0 ? Accent : FLinearColor::White;
		Text(Lines[i].Action, X, Y, Color, 0.9f);
		Text(Lines[i].Keys, X + 170.f * UIScale, Y, i == 0 ? Accent : Dim, 0.9f);
		Y += L;
	}
}

void AExcaHUD::DrawPanel(float X, float Y, float W, float H)
{
	DrawRect(PanelColor, X, Y, W, H);
}

void AExcaHUD::Text(const FString& Line, float X, float Y, const FLinearColor& Color, float Scale)
{
	if (!Font)
	{
		Font = GEngine->GetMediumFont();
	}
	DrawText(Line, Color, X, Y, Font, Scale * UIScale);
}
