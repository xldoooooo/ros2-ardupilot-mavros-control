// Station-only camera and world. Viewing never advances simulation time.
#include "FarmTwin.h"
#include "FarmWalk.h"
#include "LabBuilder.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

void FFarmTwin::BindPart(const FString& Name, UStaticMeshComponent* Part)
{
    Room += Part->Bounds.GetBox();
    if (Name == TEXT("roof")) Roof = Part;
}

// Box-only SITL scenes do not have a crop mesh. Draw the actual extents and
// a metre grid, without adding a stock factory, collisions or a physics actor.
bool FFarmTwin::BuildSketch(const FSample& First)
{
    auto* Paint = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_LabPaint.M_LabPaint"));
    if (!Paint) return false;
    FLabBuilder Builder;
    Room = FBox(FVector(-200,-200,First.Ground), FVector(200,200,First.Ground + 350));
    for (const auto& P : First.Route) Room += P;
    for (const auto& P : First.Tags) Room += FVector(P.X, P.Y, P.Z);
    for (const auto& Box : First.Boxes)
    {
        Room += Box;
        const FVector Size = Box.GetSize();
        const bool Wall = FMath::Min(Size.X, Size.Y) < 30.;
        Builder.Box(Box.GetCenter(), Size, Wall ? 0xAEC3CB : 0x407573);
        if (!Wall && Size.X > Size.Y && Size.Z > 100.)
        {
            // Thin surface bands indicate scale on the simplified aisle walls.
            for (int32 N = 1; N < 8; ++N)
                Builder.Box(FVector(Box.GetCenter().X, Box.GetCenter().Y, Box.Min.Z + Size.Z * N / 8.),
                            FVector(Size.X, Size.Y + .2, 2.), 0x8BB4B2);
        }
    }
    Room = Room.ExpandBy(FVector(160,160,0));
    const FVector Span = Room.GetSize();
    const FVector Floor(Room.GetCenter().X, Room.GetCenter().Y, First.Ground - 2.);
    Builder.Box(Floor, FVector(Span.X, Span.Y, 4), 0x536672);
    // Bound work for very large imported coordinates while preserving metric spacing.
    const double Step = 100. * FMath::Max(1., FMath::CeilToDouble(Span.GetMax() / 12800.));
    for (int Axis = 0; Axis < 2; ++Axis)
    {
        const double Begin = Step * FMath::CeilToDouble(Room.Min[Axis] / Step);
        FVector Width(Span.X, Span.Y, .1);
        Width[Axis] = 1.;
        for (int32 I = 0; I <= 128 && Begin + I * Step < Room.Max[Axis]; ++I)
        {
            FVector Mark(Floor.X, Floor.Y, First.Ground + .06);
            Mark[Axis] = Begin + I * Step;
            Builder.Box(Mark, Width, Mark[Axis] == 0 ? 0xBCD2D7 : 0x738793);
        }
    }
    auto* Part = NewObject<UProceduralMeshComponent>(&Farm);
    Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Part->SetMobility(EComponentMobility::Static);
    Part->SetProcMeshSection(0, Builder.Sections[int32(ELabMat::Paint)]);
    Part->SetMaterial(0, Paint);
    Part->RegisterComponent();
    // Neutral indoor work light. Keep the directional fill unshadowed so
    // the sketch remains legible when the observer looks down the aisle.
    for (int I = 0; I < 2; ++I)
    {
        auto* Light = NewObject<UDirectionalLightComponent>(&Farm);
        Light->SetMobility(EComponentMobility::Movable);
        Light->SetWorldRotation(I ? FRotator(-25,145,0) : FRotator(-67,-35,0));
        Light->SetIntensity(I ? 630.f : 1660.f);
        Light->SetLightColor(I ? FLinearColor(.75f,.86f,1.f) : FLinearColor(1.f,.95f,.88f));
        Light->SetCastShadows(!I);
        Light->RegisterComponent();
    }
    return true;
}

// F2 is a local override until the station requests another view. Missing
// lens feedback never reuses the camera transform of an earlier packet.
void FFarmTwin::Observe(float Dt)
{
    const auto& Frame = Sample.Frame;
    if (Controller->WasInputKeyJustPressed(EKeys::F1)) bHud = !bHud;
    FString Next = View.IsEmpty() ? Sample.View : View;
    const bool Cycle = Controller->WasInputKeyJustPressed(EKeys::F2);
    if (Cycle || View.IsEmpty() || (!Sample.Lenses.Contains(Next) && Next != TEXT("follow") &&
        Next != TEXT("top") && Next != TEXT("free") && Next != TEXT("nose")))
    {
        TArray<FString> Choices{TEXT("follow"), TEXT("top"), TEXT("nose"), TEXT("free")};
        for (const auto& Id : Frame.CameraIds) if (Sample.Lenses.Contains(Id)) Choices.Add(Id);
        if (Cycle) Next = Choices[(Choices.IndexOfByKey(Next) + 1) % Choices.Num()];
        else if (!Choices.Contains(Next)) Next = TEXT("follow");
    }
    const bool Changed = View != Next;
    if (Changed)
    {
        Motion = FVector::ZeroVector;
        if (Roof.IsValid()) Roof->SetHiddenInGame(Next == TEXT("top"));
        if (Next == TEXT("free") && (View.IsEmpty() || View == TEXT("top")))
        {
            Eye = Frame.Position + FVector(-145., 0., 72.);
            Look = (Frame.Position - Eye).Rotation();
        }
        View = Next;
        Controller->bShowMouseCursor = true;
        FInputModeGameAndUI InputMode;
        InputMode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
        Controller->SetInputMode(InputMode);
        Farm.ResetViewHistory();
    }
    const FLens* Lens = Sample.Lenses.Find(View);
    const bool Hidden = !Visible() || Lens || View == TEXT("nose");
    for (auto& Part : Farm.Body) Part.Value->SetHiddenInGame(Hidden);
    if (View == TEXT("free"))
    {
        auto Down = [&](FKey Key) -> int32 { return Controller->IsInputKeyDown(Key); };
        const FVector Axis(Down(EKeys::W)-Down(EKeys::S), Down(EKeys::D)-Down(EKeys::A),
                           Down(EKeys::E)-Down(EKeys::Q));
        FVector2D Mouse = FVector2D::ZeroVector;
        if (!Changed && Down(EKeys::RightMouseButton) && Controller->PlayerInput)
        {
            Mouse.X = Controller->PlayerInput->GetRawKeyValue(EKeys::MouseX);
            Mouse.Y = Controller->PlayerInput->GetRawKeyValue(EKeys::MouseY);
        }
        if (Controller->WasInputKeyJustPressed(EKeys::MouseScrollUp)) Speed = FMath::Min(6.f, Speed * 1.25f);
        if (Controller->WasInputKeyJustPressed(EKeys::MouseScrollDown)) Speed = FMath::Max(.1f, Speed * .8f);
        Eye = FFarmWalk::FreeMove(Eye, Look, Motion, Speed, Dt, Axis, Mouse, Down(EKeys::LeftShift) || Down(EKeys::RightShift));
        Fov = 78;
    }
    else if (View == TEXT("top") && Room.IsValid)
    {
        int32 Width = 0, Height = 0;
        Controller->GetViewportSize(Width, Height);
        const double Aspect = Width && Height ? double(Width) / Height : 16. / 9.;
        const FVector Span = Room.GetSize();
        Fov = 52;
        const double HeightCm = .63 * FMath::Max(Span.X, Span.Y * Aspect) /
            FMath::Tan(FMath::DegreesToRadians(Fov * .5));
        Eye = FVector(Room.GetCenter().X, Room.GetCenter().Y, Room.Max.Z + HeightCm);
        Look = FRotator(-90, -90, 0); // ENU east to the right, north up.
    }
    else if (Visible())
    {
        if (Lens)
        {
            Eye = Lens->Eye;
            // Preserve near-nadir tilt as in the local research lens preview.
            Look = FQuatRotationMatrix(Lens->Rotation).Rotator();
            Fov = Lens->Fov;
        }
        else if (View == TEXT("nose"))
        {
            Eye = Frame.Position + Frame.Rotation.GetAxisX() * 16.;
            Look = Frame.Rotation.Rotator();
            Fov = 90;
        }
        else
        {
            const FVector Heading = Frame.Rotation.GetAxisX().GetSafeNormal2D();
            Eye = Frame.Position - 145. * Heading + FVector(0,0,62);
            if (Room.IsValid && Room.IsInsideOrOn(Frame.Position))
                Eye = Eye.BoundToBox(Room.Min + FVector(18), Room.Max - FVector(24));
            // Keep the vehicle below centre so the route ahead remains visible.
            Look = (Frame.Position + FVector(0,0,12) - Eye).Rotation();
            Fov = 78;
        }
    }
    Farm.Observer->SetActorLocationAndRotation(Eye, Look);
    auto* Camera = Farm.Observer->GetCameraComponent();
    Camera->bOverrideAspectRatioAxisConstraint = true;
    Camera->SetAspectRatioAxisConstraint(AspectRatio_MaintainXFOV);
    Camera->SetFieldOfView(Fov);
}
