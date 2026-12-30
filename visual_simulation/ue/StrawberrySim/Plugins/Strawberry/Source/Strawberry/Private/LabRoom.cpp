#include "LabRoom.h"
#include "LabBuilder.h"
#include "FarmMode.h"
#include "Components/RectLightComponent.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialInstanceDynamic.h"

void LabBuilding(FLabBuilder& B);
void LabExterior(FLabBuilder& B);
void LabCaptureRig(FLabBuilder& B);
void LabNets(FLabBuilder& B);
void LabPool(FLabBuilder& B);
void LabCase(FLabBuilder& B);
void LabShelf(FLabBuilder& B, int32 Index);
void LabDesks(FLabBuilder& B);
void LabPC(FLabBuilder& B);
void LabWorkshop(FLabBuilder& B);
void LabConsole(FLabBuilder& B);

namespace LabScene
{
// Local presentation track only. The working area stays between the racks and the pool.
void Flight(TArray<FFarmFrame>& Route)
{
    auto Ease = [](double U)
    {
        U = FMath::Clamp(U,0.,1.);
        return U*U*(3-2*U);
    };
    double Phase = 0;
    for (int I=0; I<=30*60; ++I)
    {
        auto& P = Route.AddDefaulted_GetRef();
        P.Index = I;
        P.SourceKind = TEXT("lab-demo");
        const double T = P.Time = P.Source = I/60.;
        const double Turn = Ease((T-12)/5);
        const double Out = Ease((T-3)/10), Return = Ease((T-16)/10);
        const double Up = Ease((T-.7)/3) - Ease((T-26)/3);
        P.Position = FVector(632+712*(Out-Return),279+99*Turn,10.45+124.55*Up+18*Out-18*Return);
        P.Rotation = FRotator(-3.2*(FMath::Sin(2*PI*Out)+FMath::Sin(2*PI*Return)),
                               180*Turn,4*FMath::Sin(PI*Turn)).Quaternion();
        const double Rpm = 4850*(Ease(T)-Ease(T-29));
        Phase = FMath::Fmod(Phase+Rpm*2*PI/3600.,2*PI);
        P.RPM = FVector4d(Rpm,Rpm,-Rpm,-Rpm);
        P.Phase = FVector4d(Phase,Phase,-Phase,-Phase);
    }
}

void Lamp(AFarmMode& Owner, FVector At, FRotator Rotation, float Width, float Height,
          FLinearColor Color, float Cd, bool Shadows)
{
    auto* Light = NewObject<URectLightComponent>(&Owner);
    Light->SetMobility(EComponentMobility::Movable);
    Light->SetWorldLocationAndRotation(At, Rotation);
    Light->SetIntensityUnits(ELightUnits::Candelas);
    Light->SetSourceWidth(Width);
    Light->SetSourceHeight(Height);
    Light->SetAttenuationRadius(Shadows ? 645 : 478);
    Light->SetLightColor(Color);
    Light->SetIntensity(Cd);
    Light->SetSpecularScale(.52f);
    Light->SetCastShadows(Shadows);
    Light->RegisterComponent();
}
}

FLabRoom::~FLabRoom()
{
    if (PreviousHistory)
        if (auto* C = IConsoleManager::Get().FindConsoleVariable(TEXT("r.TSR.History.ScreenPercentage")))
            C->Set(PreviousHistory, ECVF_SetByCode);
}

bool FLabRoom::Build(AFarmMode& Owner, TArray<FFarmFrame>& Route, int32 Hidden)
{
    static const TCHAR* Names[] = {TEXT("Paint"),TEXT("Metal"),TEXT("Glass"),TEXT("Glow"),
        TEXT("Breathe"),TEXT("Screen"),TEXT("Rubber"),TEXT("Water"),TEXT("Foam"),TEXT("Tile"),
        TEXT("Sky"),TEXT("Net"),TEXT("Wood"),TEXT("Ceiling"),TEXT("City"),TEXT("Facade")};
    static_assert(UE_ARRAY_COUNT(Names) == int32(ELabMat::Count));
    UMaterialInterface* Surfaces[UE_ARRAY_COUNT(Names)];
    for (int32 M=0; M<int32(ELabMat::Count); ++M)
    {
        FString Asset = FString::Printf(TEXT("/Game/Farm/M_Lab%s.M_Lab%s"), Names[M], Names[M]);
        Surfaces[M] = LoadObject<UMaterialInterface>(nullptr,*Asset);
        if (!Surfaces[M]) { UE_LOG(LogFarm, Error, TEXT("Missing %s"), *Asset); return false; }
    }
    auto*& Floor = Surfaces[int32(ELabMat::Foam)];
    auto* Dynamic = UMaterialInstanceDynamic::Create(Floor,&Owner);
    Mats = Dynamic;
    Floor = Dynamic;
    for (int32 I=-2; I<12; ++I)
    {
        FLabBuilder B;
        switch (I)
        {
        case -2: LabExterior(B); break;
        case -1: LabBuilding(B); break;
        case 0: LabPool(B); break;
        case 1: LabCase(B); break;
        case 2: case 3: case 4: case 5: LabShelf(B,I-2); break;
        case 6: LabDesks(B); break;
        case 7: LabPC(B); break;
        case 8: LabWorkshop(B); break;
        case 9: LabConsole(B); break;
        case 10: LabCaptureRig(B); break;
        case 11: LabNets(B); break;
        }
        auto* Part = NewObject<UProceduralMeshComponent>(&Owner);
        Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        // The ceiling rails are just below the diffusers. Projecting their silhouette
        // from the light centre produces a hard, room-wide stripe in raster mode.
        Part->SetCastShadow(I!=-2 && I!=10 && I!=11);
        Part->SetMobility(EComponentMobility::Static);
        if (I==-2 || I==11) Part->SetVisibleInRayTracing(false);
        int32 Slot = 0;
        int32 Triangles = 0;
        for (int32 M=0; M<int32(ELabMat::Count); ++M)
        {
            auto& Section = B.Sections[M];
            if (Section.ProcIndexBuffer.IsEmpty()) continue;
            Triangles += Section.ProcIndexBuffer.Num()/3;
            Part->SetProcMeshSection(Slot, Section);
            Part->SetMaterial(Slot++,Surfaces[M]);
        }
        UE_LOG(LogFarm, Display, TEXT("Lab part %d triangles=%d"),I,Triangles);
        Part->RegisterComponent();
        if (I>=0) Parts[I] = Part;
    }
    Apply(Hidden);
    // Keep native output resolution. Avoid accumulating four history texels per
    // pixel for the indoor view, including windows resized after launch.
    if (auto* C = IConsoleManager::Get().FindConsoleVariable(TEXT("r.TSR.History.ScreenPercentage")))
    {
        if (C->GetInt() > 100)
        {
            PreviousHistory = C->GetInt();
            C->Set(100,ECVF_SetByCode);
        }
    }
    // One shadow-casting emitter for each pair of adjacent ceiling bands.
    for (double X : {270.,870.,1470.})
        LabScene::Lamp(Owner,{X,400,284},{-90,0,0},510,178,{1,.945f,.881f},3390,true);
    for (double X : {340.,862.,1350.})
        LabScene::Lamp(Owner,{X,793,172},{-8,-90,0},270,142,{.69f,.825f,1},970,false);
    LabScene::Lamp(Owner,{1794,385,170},{-9,180,0},255,134,{.73f,.87f,1},1100,false);
    LabScene::Flight(Route);
    return true;
}

void FLabRoom::Apply(int32 Hidden)
{
    if (Mats.IsValid()) Mats->SetScalarParameterValue(TEXT("LabHidden"), Hidden);
    for (int32 I=0; I<12; ++I)
        if (Parts[I].IsValid()) Parts[I]->SetVisibility(!(Hidden & (1 << I)));
}

bool FLabRoom::Visible(int32 Index) const
{
    return Parts[Index].IsValid() && Parts[Index]->IsVisible();
}