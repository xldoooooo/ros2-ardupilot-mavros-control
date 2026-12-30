// Whole-site presentation only. Diffusers stay lit independently of the observer.
// Shadowed area lights approximate a whole crossbar beyond the inspection zone.
#include "FarmSiteLights.h"
#include "FarmLightingJob.h"
#include "FarmRaster.h"
#include "Algo/BinarySearch.h"
#include "Misc/ScopeExit.h"
#include "Serialization/JsonSerializer.h"
#include "FarmMap.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "FarmSitePlan.h"
#include "Camera/CameraComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/RectLightComponent.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace FarmSiteLight
{
struct FSettings
{
    // FarmProfile Service. The old sample's WorkBay is an absolute X position
    // in that six-metre sample, so site circuits drive the full row uniformly.
    float RackCd = 88, TopCd = 575, Opal = .25f, Shoulder = .021f, RedMix = .68f, Haze = .1f;
    float Throw = 4.2f, InnerThrow = 2.4f, RayLamp = .48f, CardLamp = 1;
    float NearM = .9f, FarM = 1.8f;
    // L1-L6, R1-R6, ceiling. Explicit Levels or Only take precedence.
    float Levels[13] = {1,1,1,1,1,1, 1,1,1,1,1,1, .4f};
    bool DarkLens = false;

    FLinearColor Colour(bool Top) const
    {
        // The white work lights are independent of the red grow-light mix.
        return Top ? FLinearColor(1, .95f, .90f)
                   : FLinearColor(1, .925f - .142f * RedMix, .98f - .08f * RedMix);
    }

    bool Read(const TCHAR* Cmd)
    {
        if (!Cmd) return false;
        FParse::Value(Cmd,TEXT("RackCd="),RackCd);
        FParse::Value(Cmd,TEXT("TopCd="),TopCd);
        FParse::Value(Cmd,TEXT("Opal="),Opal);
        FParse::Value(Cmd,TEXT("Shoulder="),Shoulder);
        FParse::Value(Cmd,TEXT("RedMix="),RedMix);
        FParse::Value(Cmd,TEXT("Haze="),Haze);
        FParse::Value(Cmd,TEXT("Throw="),Throw);
        FParse::Value(Cmd,TEXT("InnerThrow="),InnerThrow);
        FParse::Value(Cmd,TEXT("CardLamp="),CardLamp);
        FParse::Value(Cmd,TEXT("SiteTubeNear="),NearM);
        FParse::Value(Cmd,TEXT("SiteTubeFar="),FarM);
        DarkLens = FParse::Param(Cmd,TEXT("DarkLens"));
        FString Profile, Text;
        if (FParse::Value(Cmd,TEXT("FarmProfile="),Profile) && !Profile.Equals(TEXT("Service"),ESearchCase::IgnoreCase))
        {
            RayLamp = 0;
            for (float& V : Levels) V = 1;
        }
        FParse::Value(Cmd,TEXT("RayLamp="),RayLamp);
        for (float V : {Opal, Shoulder, RedMix, RayLamp, CardLamp})
            if (!FMath::IsFinite(V) || V < 0 || V > 1) return false;
        if (!FMath::IsFinite(RackCd + TopCd + Throw + InnerThrow + Haze + NearM + FarM) ||
            RackCd < 0 || TopCd < 0 || Throw <= 0 || InnerThrow <= 0 || Haze < 0 || NearM < 0 || FarM <= NearM)
            return false;
        if (FParse::Value(Cmd,TEXT("Levels="),Text,false))
        {
            TArray<FString> Values;
            Text.ParseIntoArray(Values,TEXT("+"),false);
            if (Values.Num() != 13) return false;
            for (int32 I = 0; I < 13; ++I)
            {
                Levels[I] = FCString::Atof(*Values[I]);
                if (!Values[I].IsNumeric() || !(Levels[I] >= 0 && Levels[I] <= 1)) return false;
            }
        }
        if (FParse::Value(Cmd,TEXT("Only="),Text))
        {
            if (Text.Equals(TEXT("All"),ESearchCase::IgnoreCase))
            {
                for (float& V : Levels) V = 1;
                return true;
            }
            for (float& V : Levels) V = 0;
            if (Text.Equals(TEXT("Top"),ESearchCase::IgnoreCase)) Levels[12] = 1;
            else if (!Text.Equals(TEXT("None"),ESearchCase::IgnoreCase))
            {
                Text.ToUpperInline();
                if (Text.Len() != 2 || (Text[0] != 'L' && Text[0] != 'R') || Text[1] < '1' || Text[1] > '6')
                    return false;
                Levels[(Text[0] == 'R' ? 6 : 0) + Text[1] - '1'] = 1;
            }
        }
        return true;
    }
};

struct FAisle
{
    double West = 0, East = 0, Y = 0, Width = 0;
    int32 South = 0, North = 0, First = 0;
    int32 Top() const { return South + North; }
};

enum class EBeam : uint8 { Tube, Bank, Shoulder, Ceiling };
struct FBeam
{
    EBeam Type;
    FVector Center;
    float Width, Height, Radius, Cd;
    float Weight = 0;
    TWeakObjectPtr<URectLightComponent> Light;
};

struct FBank
{
    FVector Center = FVector::ZeroVector, Axis = FVector::ForwardVector;
    FQuat Down = FQuat::Identity, Up = FQuat::Identity;
    float Width = 0, Rated = 0, Coverage = 0;
    TArray<FBeam,TInlineAllocator<5>> Beams;
};

struct FCircuit
{
    int32 Index = INDEX_NONE;
    float Value = 0, Initial = 0, Luminance = 0;
    TArray<TWeakObjectPtr<UMaterialInstanceDynamic>> Faces;
    TArray<FBank> Banks;
};

// Convert site-art-v1 ENU metres exactly once. Area and candela both follow
// the length of a shortened end bay. The diameter stays independent of length.
bool ReadBank(const FJsonObject& Part, const FTransform& Placement, bool Top, const FSettings& Settings,
              FBank& Bank, float& Luminance)
{
    const TArray<TSharedPtr<FJsonValue>>* Fixtures = nullptr;
    if (!Part.TryGetArrayField(TEXT("fixtures"),Fixtures) || Fixtures->Num() != (Top ? 1 : 3) ||
        !Placement.IsValid() || Placement.GetScale3D().GetMin() <= 0) return false;
    const FVector Scale = Placement.GetScale3D();
    Bank.Axis = Placement.GetUnitAxis(EAxis::X);
    const FVector Up = Placement.GetUnitAxis(EAxis::Z);
    Bank.Down = FRotationMatrix::MakeFromXY(-Up,Bank.Axis).ToQuat();
    Bank.Up = FRotationMatrix::MakeFromXY(Up,Bank.Axis).ToQuat();
    double SumY = 0, SumY2 = 0;
    float Span = 0;
    for (const auto& Item : *Fixtures)
    {
        const TSharedPtr<FJsonObject>* Fixture = nullptr;
        const TArray<TSharedPtr<FJsonValue>>* XYZ = nullptr;
        double X, Y, Z, W, H;
        if (!Item.IsValid() || !Item->TryGetObject(Fixture) || !Fixture->IsValid() ||
            !(*Fixture)->TryGetArrayField(TEXT("center"),XYZ) || XYZ->Num() != 3 ||
            !(*XYZ)[0]->TryGetNumber(X) || !(*XYZ)[1]->TryGetNumber(Y) || !(*XYZ)[2]->TryGetNumber(Z) ||
            !(*Fixture)->TryGetNumberField(TEXT("width"),W) || !(*Fixture)->TryGetNumberField(TEXT("height"),H) ||
            !FMath::IsFinite(X + Y + Z + W + H) || W <= 0 || H <= 0) return false;
        const float Width = float(100 * W * Scale.X), Height = float(100 * H * Scale.Y);
        const float Cd = .01f * Width * (Top ? Settings.TopCd : Settings.RackCd);
        const FVector Center = Placement.TransformPosition(FVector(100*X,-100*Y,100*Z));
        if (Center.ContainsNaN() || !FMath::IsFinite(Cd + Width + Height) || Height <= 0 || Width <= 0) return false;
        if (!Bank.Beams.IsEmpty() && (!FMath::IsNearlyEqual(Bank.Width,Width) ||
            !FMath::IsNearlyEqual(Bank.Beams[0].Height,Height))) return false;
        Bank.Width = Width;
        Bank.Rated += Cd;
        Bank.Center += Center;
        const double Across = 100*Y*Scale.Y;
        SumY += Across;
        SumY2 += Across*Across;
        bool Outer = FMath::Abs(Y) < .14;
        (*Fixture)->TryGetBoolField(TEXT("outer"),Outer);
        const float Radius = Top ? 600.f : 100.f * (Outer ? Settings.Throw : Settings.InnerThrow);
        Bank.Beams.Add({Top ? EBeam::Ceiling : EBeam::Tube, Center - .2*Up, Width, Height, Radius, Cd, 0, {}});
        if (!Top && (*Fixture)->HasField(TEXT("shoulder_span")))
        {
            if (!(*Fixture)->TryGetNumberField(TEXT("shoulder_span"),Span) || !FMath::IsFinite(Span) || Span <= 0)
                return false;
        }
    }
    Bank.Center /= Fixtures->Num();
    const float LensHeight = Bank.Beams[0].Height;
    const float FaceCd = Top ? Settings.TopCd * TopCover : Settings.RackCd * Settings.Opal;
    Luminance = Settings.DarkLens ? 0 : 100 * FaceCd / LensHeight;
    if (!Top)
    {
        // A uniform strip of width H has variance H²/12. Match the second
        // moment as well as candela and centre to preserve the irradiance
        // profile across a bed when three equal tubes merge into one source.
        const double Variance = FMath::Max(0., SumY2/Fixtures->Num() - FMath::Square(SumY/Fixtures->Num()));
        const float SpanCm = float(FMath::Sqrt(12.*Variance + LensHeight*LensHeight));
        const float Radius = FMath::Max(.5f * Bank.Width + 30, 100.f * Settings.InnerThrow);
        Bank.Beams.Add({EBeam::Bank, Bank.Center - .2*Up, Bank.Width, SpanCm, Radius, Bank.Rated, 0, {}});
        if (Span > 0 && Settings.Shoulder > 0)
        {
            const double Depth = LensHeight * Scale.Z / Scale.Y;
            Bank.Beams.Add({EBeam::Shoulder, Bank.Center + (Depth + .1)*Up, Bank.Width, float(100*Span*Scale.Y),
                            .5f * Bank.Width + 20, Bank.Rated * Settings.Shoulder, 0, {}});
        }
    }
    return FMath::IsFinite(Luminance + Bank.Rated);
}

struct FView
{
    FVector Eye;
    double Offset, Inside, WestGate, EastGate;

    FView(const FVector& P, const FAisle& Lane) : Eye(P)
    {
        // Outside a row, the line through the nearest corner bounds how far
        // into the gap a viewer can see. Feather both ends before a turn.
        Offset = FMath::Max(0., FMath::Abs(P.Y-Lane.Y) - .5*Lane.Width);
        Inside = 1. - FMath::SmoothStep(0.,55.,Offset);
        WestGate = 1. - FMath::SmoothStep(0.,220.,P.X-Lane.West);
        EastGate = 1. - FMath::SmoothStep(0.,220.,Lane.East-P.X);
    }

    double Visible(const FAisle& Lane, double X) const
    {
        if (Inside == 1 || (WestGate == 0 && EastGate == 0)) return Inside;
        // Blend over a fixed distance travelled by the viewer. Blending along
        // the row instead would switch distant bays in just a few millimetres.
        auto End = [&](double Outside, double Depth)
        {
            const double Span = Lane.Width + 20;
            const double Along = FMath::Max(0.,Depth-130.);
            const double Distance = (Offset*Along - Span*FMath::Max(0.,Outside)) /
                                    FMath::Sqrt(Along*Along + Span*Span);
            return 1. - FMath::Min(FMath::SmoothStep(130.,340.,Depth),FMath::SmoothStep(0.,55.,Distance));
        };
        const double West = WestGate * End(Lane.West-Eye.X,X-Lane.West);
        const double East = EastGate * End(Eye.X-Lane.East,Lane.East-X);
        return FMath::Max3(Inside,West,East);
    }
};

struct FWeights
{
    float Detail = 0, Coverage = 0, Shoulder = 0;

    FWeights(const FAisle& Lane, const FBank& Bank, TConstArrayView<FView> Views, const FSettings& Settings)
    {
        if (Bank.Beams[0].Type == EBeam::Ceiling)
        {
            Coverage = 1;
            return;
        }
        for (const FView& View : Views)
        {
            const FVector D = View.Eye - Bank.Center;
            const double X = FVector::DotProduct(D,Bank.Axis);
            const double Along = FMath::Max(0., FMath::Abs(X) - .25*Bank.Width);
            const double Distance = FMath::Sqrt((D - X*Bank.Axis).SizeSquared() + Along*Along);
            const double Visible = View.Visible(Lane,Bank.Center.X);
            // Always retain some through-rack illumination immediately around
            // the lens, including when it passes the back of a shared rack.
            const double Local = 1. - FMath::SmoothStep(100.,225.,Distance);
            const double Full = 1. - FMath::SmoothStep(100.*Settings.NearM,100.*Settings.FarM,Distance);
            const double Back = 1. - FMath::SmoothStep(150.*Settings.NearM,150.*Settings.FarM,Distance);
            Coverage = FMath::Max(Coverage, float(FMath::Max(Local,Visible)));
            Detail = FMath::Max(Detail, float(Visible * Full));
            Shoulder = FMath::Max(Shoulder, float(Visible * Back));
        }
    }

    float Weight(EBeam Type) const
    {
        switch (Type)
        {
        case EBeam::Tube: return Detail;
        case EBeam::Bank: return Coverage - Detail;
        case EBeam::Shoulder: return Shoulder;
        case EBeam::Ceiling: return 1;
        }
        return 0;
    }
};

UExponentialHeightFogComponent* AddHaze(AActor& Owner, float Density)
{
    if (Density <= 0 || Owner.FindComponentByClass<UExponentialHeightFogComponent>()) return nullptr;
    const auto* Mode = Owner.GetWorld()->GetAuthGameMode();
    if (Mode && Mode->FindComponentByClass<UExponentialHeightFogComponent>()) return nullptr;
    auto* Fog = NewObject<UExponentialHeightFogComponent>(&Owner,NAME_None,RF_Transient);
    Fog->SetMobility(EComponentMobility::Movable);
    Fog->SetFogDensity(Density);
    Fog->SetFogHeightFalloff(.01f);
    Fog->SetFogInscatteringColor(FLinearColor::Black);
    Fog->SetDirectionalInscatteringColor(FLinearColor::Black);
    Fog->SetVolumetricFog(true);
    Fog->SetVolumetricFogAlbedo(FColor(241,241,241));
    Fog->SetVolumetricFogEmissive(FLinearColor::Black);
    Fog->SetVolumetricFogScatteringDistribution(.48f);
    Fog->SetVolumetricFogDistance(4200.f);
    Fog->RegisterComponent();
    return Fog;
}

// Keep the pools separate so a recycled light never inherits the wrong
// spectrum, shadow parameters or indirect response. Zero cd removes its proxy.
struct FPool
{
    TSharedPtr<FFarmRaster> Raster;
    bool bCachedDirect = false;
    IConsoleVariable* SampleGrid = nullptr;
    IConsoleVariable* SampleCount = nullptr;
    IConsoleVariable* ProbeBudget = nullptr;
    IConsoleVariable* OcclusionGrid = nullptr;
    int32 StableGrid = 0;
    int32 StableBudget = 0;
    int32 RecoveryFrames = 8;
    uint64 FullRateUntil = 0;
    bool bTurning = false;
    bool bRecoverAO = false;
    bool bGuardAO = false;
    TOptional<FQuat> PreviousLook;
    uint64 GuardUntil = 0;
    bool bViewerBudget = false;
    int32 PreviousBudget = 0, PreviousAO = 0;

    void SetSampling(bool Recovering)
    {
        // Return only the participating stages to their native benchmark
        // settings. The renderer's independent histories stay enabled.
        if (SampleGrid) SampleGrid->Set(Recovering ? 0 : StableGrid, ECVF_SetByCode);
        if (SampleCount) SampleCount->Set(Recovering ? 4 : 2, ECVF_SetByCode);
        if (ProbeBudget) ProbeBudget->Set(Recovering ? FMath::Max(150, StableBudget) : StableBudget, ECVF_SetByCode);
        if (OcclusionGrid) OcclusionGrid->Set(Recovering || bTurning ? 1 : 2, ECVF_SetByCode);
        UE_LOG(LogFarm, Display, TEXT("FarmLightRecovery frame=%llu grid=%d probes=%d ao=%d spp=%d"), uint64(GFrameCounter),
               SampleGrid ? SampleGrid->GetInt() : -1, ProbeBudget ? ProbeBudget->GetInt() : -1,
               OcclusionGrid ? OcclusionGrid->GetInt() : -1, SampleCount ? SampleCount->GetInt() : -1);
        if (!Recovering) FullRateUntil = 0;
    }
    TWeakObjectPtr<AActor> Owner;
    TWeakObjectPtr<UExponentialHeightFogComponent> Fog;
    TArray<TWeakObjectPtr<URectLightComponent>> All, Idle[4];
    FSettings Settings;

    void Power(const FBank& Bank, FBeam& Beam, float Level)
    {
        const float Cd = Level * Beam.Cd * Beam.Weight;
        auto* Light = Beam.Light.Get();
        auto& Free = Idle[uint8(Beam.Type)];
        if (Cd <= 0)
        {
            if (Light)
            {
                Light->SetIntensity(0);
                Free.Add(Light);
                Beam.Light.Reset();
            }
            return;
        }
        if (!Light)
        {
            while (!Light && !Free.IsEmpty()) Light = Free.Pop(EAllowShrinking::No).Get();
            const bool Up = Beam.Type == EBeam::Shoulder;
            if (!Light)
            {
                Light = NewObject<URectLightComponent>(Owner.Get(),NAME_None,RF_Transient);
                All.Add(Light);
                Light->SetMobility(EComponentMobility::Movable);
                Light->SetIntensityUnits(ELightUnits::Candelas);
                Light->SetCastShadows(true);
                Light->SetLightColor(Settings.Colour(Beam.Type == EBeam::Ceiling),true);
                if (Up)
                {
                    Light->SetSpecularScale(0);
                    Light->SetIndirectLightingIntensity(0);
                    Light->SetVolumetricScatteringIntensity(0);
                }
                else
                {
                    if (Beam.Type == EBeam::Ceiling)
                    {
                        // Keep spill off the upper tiers. The shaded side
                        // receives light from the aisle through Lumen.
                        Light->SetBarnDoorAngle(HoodAngle);
                        Light->SetBarnDoorLength(HoodLengthCm);
                        Light->SetIndirectLightingIntensity(1.55f);
                        Light->SetVolumetricScatteringIntensity(.28f);
                    }
                    Light->SetShadowBias(.24f);
                    Light->SetShadowSlopeBias(.38f);
                    Light->ContactShadowLengthInWS = true;
                    Light->ContactShadowLength = 2.8f;
                    Light->SetCastVolumetricShadow(Settings.Haze > 0);
                }
            }
            Light->SetWorldLocationAndRotation(Beam.Center,Up ? Bank.Up : Bank.Down);
            Light->SetSourceWidth(Beam.Width);
            Light->SetSourceHeight(Beam.Height);
            Light->SetAttenuationRadius(Beam.Radius);
            Beam.Light = Light;
        }
        Light->SetIntensity(Cd);
        if (!Light->IsRegistered()) Light->RegisterComponent();
    }

    void Drive(FCircuit& Circuit, float Value)
    {
        // A new dimmer value makes the previous visibility history unreliable.
        // Use native sampling during the first accumulation cycle.
        if ((SampleGrid || SampleCount || ProbeBudget || bRecoverAO) && Circuit.Value != Value)
        {
            if (!FullRateUntil) SetSampling(true);
            FullRateUntil = GFrameCounter + RecoveryFrames;
        }
        Circuit.Value = Value;
        for (auto& Face : Circuit.Faces)
            if (auto* Lens = Face.Get()) Lens->SetScalarParameterValue(TEXT("Drive"),Value * Circuit.Luminance);
        if (Raster) Raster->Set(Circuit.Index, Value);
        if (bCachedDirect) return;
        for (auto& Bank : Circuit.Banks)
            for (auto& Beam : Bank.Beams) Power(Bank, Beam, Value);
    }
};
} // namespace FarmSiteLight

// This runs before removing the current room. Use the same placement plan and
// tube conversion as the mesh assembly below. Do not touch UObjects here.
bool FFarmLightingJob::Run(const FFarmMap& Map, const FString& Root)
{
    using namespace FarmSiteLight;
    const double Started = FPlatformTime::Seconds();
    ON_SCOPE_EXIT { Milliseconds = (FPlatformTime::Seconds() - Started) * 1000.; };
    auto Cancelled = [&]{ return Cancel.Load() || IsEngineExitRequested(); };
    Error = TEXT("无法读取照明模块，请检查场景文件");
    FString Json;
    TSharedPtr<FJsonObject> Library;
    if (Cancelled() || !FFileHelper::LoadFileToString(Json, *(Root / TEXT("site/scene.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Library) || !Library ||
        Library->GetStringField(TEXT("library")) != TEXT("site-art-v1")) return false;
    TMap<FString, TSharedPtr<FJsonObject>> Modules;
    const TArray<TSharedPtr<FJsonValue>>* Parts = nullptr;
    if (!Library->TryGetArrayField(TEXT("parts"), Parts) || !Parts) return false;
    for (const auto& Value : *Parts)
    {
        FString Name;
        const auto Part = Value->AsObject();
        if (!Part || !Part->TryGetStringField(TEXT("name"), Name) || Name.IsEmpty() ||
            Modules.Contains(Name)) return false;
        Modules.Add(Name, Part);
    }
    const bool FullKit = Modules.Contains(TEXT("fy-rail")) && Modules.Contains(TEXT("fy-rail-1")) &&
                         Modules.Contains(TEXT("fy-rail-2")) && Modules.Contains(TEXT("fy-anchor"));
    TArray<FFarmSiteInstance> Plan;
    if (!MakeFarmSitePlan(Map, Plan, Error, Modules.Contains(TEXT("lamp-45")), FullKit, true, Cancelled)) return false;
    TSet<int32> FanRacks;
    for (const auto& Part : Plan)
        if (Part.Name == TEXT("fan")) FanRacks.Add(Part.Rack);
    Error = TEXT("灯路与场景结构不一致，请检查布局后重试");
    auto Grid = MakeShared<FFarmTransfer>();
    for (const auto& A : Map.Aisles)
    {
        const int32 S = Map.RackIndex(A.SouthRack), N = Map.RackIndex(A.NorthRack);
        if (!Map.Racks.IsValidIndex(S) || !Map.Racks.IsValidIndex(N)) return false;
        const int32 Count = Map.Racks[S].Levels + Map.Racks[N].Levels + 1;
        Grid->Lanes.Add({float(-100 * A.Y), Grid->Strips.Num(), Count});
        for (int32 R : {S, N})
        {
            const auto& Rack = Map.Racks[R];
            for (int32 L = 0; L < Rack.Levels; ++L)
            {
                FFarmStrip& Row = Grid->Strips.AddDefaulted_GetRef();
                Row.Side = R == S ? 1.f : -1.f;
                Row.Lip = 100.f * (Rack.FirstLip + L * Rack.Pitch);
                Row.Depth = 100.f * Rack.Depth;
                Row.BayLength = 100.f * Rack.BayLength;
                Row.bWestFan = FanRacks.Contains(R);
                Row.Face = -100.f * A.Y + Row.Side * 50.f * A.Width;
            }
        }
        Grid->Strips.AddDefaulted();
    }
    FSettings Defaults;
    Defaults.Throw = ThrowMetres.X;
    Defaults.InnerThrow = ThrowMetres.Y;
    for (const auto& I : Plan)
    {
        if (!Modules.Contains(I.Name)) return false;
        const bool Top = I.Name == TEXT("ceiling");
        if (!Top && !I.Name.StartsWith(TEXT("lamp"))) continue;
        if (Cancelled() || !Grid->Lanes.IsValidIndex(I.Aisle)) return false;
        const auto& A = Map.Aisles[I.Aisle];
        const auto& L = Grid->Lanes[I.Aisle];
        const int32 Index = Top ? L.Count-1 : I.Level + (I.bNorth ? Map.Racks[Map.RackIndex(A.SouthRack)].Levels : 0);
        const auto Part = Modules.FindRef(I.Name);
        FBank Bank;
        float Unused;
        if (!Part || Index < 0 || Index >= L.Count ||
            !ReadBank(*Part, I.Placement, Top, Defaults, Bank, Unused)) return false;
        for (const auto& B : Bank.Beams)
        {
            if (B.Type != EBeam::Tube && B.Type != EBeam::Ceiling) continue;
            if (!Grid->Strips[L.First + Index].Add(B.Center + FVector(0,0,.2), B.Width, B.Height, 0)) return false;
        }
    }
    for (auto& S : Grid->Strips)
    {
        if (S.Bays.IsEmpty()) return false;
        S.Finish();
    }
    Plan.Empty();
    return Compute(Grid, Root, &Map);
}

bool FFarmLightingJob::Compute(TSharedRef<FFarmTransfer> Grid, const FString& Root, const FFarmMap* Map)
{
    const TCHAR* Cmd = FCommandLine::Get();
    FString StopAt;
    if (FParse::Param(Cmd, TEXT("ExploreCheck")) && FParse::Param(Cmd, TEXT("SiteCheck")) &&
        FParse::Param(Cmd, TEXT("LightingCheck"))) FParse::Value(Cmd, TEXT("LightingCheckCancel="), StopAt);
    int32 Checks = 0;
    auto Cancelled = [&]
    {
        if (StopAt == TEXT("hash") && ++Checks == 3) Cancel.Store(true);
        return Cancel.Load() || IsEngineExitRequested();
    };
    Grid->ThrowCm = ThrowMetres * 100.f;
    for (const float Radius : {Grid->ThrowCm.X, Grid->ThrowCm.Y})
    {
        // Both attenuation paths divide by the squared radius in centimetres.
        const float Squared = Radius * Radius;
        if (!(Radius > 0 && Squared >= FLT_MIN && FMath::IsFinite(Squared)))
        {
            Error = TEXT("灯光半径超出有效范围，请检查 Throw 和 InnerThrow");
            return false;
        }
    }
    Error.Reset();
    Percentage.Store(10);
    Stage.Store(EStage::Hash);
    FFarmLightCache Cache;
    FString Algorithm = Grid->Version();
    const bool TrialMesh = FParse::Param(Cmd, TEXT("FarmMeshTransport")) && FParse::Param(Cmd, TEXT("FarmHardware")) &&
        FParse::Param(Cmd, TEXT("ExploreTiming")) && !FParse::Param(Cmd, TEXT("Research")) &&
        (FParse::Param(Cmd, TEXT("FarmBounceCache")) || FParse::Param(Cmd, TEXT("FarmCircuitCache")));
    if (Map && (bFast || TrialMesh))
    {
        Grid->bPlantMesh = true;
        Grid->bFlux = !bFast && FParse::Param(Cmd, TEXT("FarmFluxTransport"));
        Grid->bAllCircuits = Grid->bFlux && FParse::Param(Cmd, TEXT("FarmAllCircuits"));
        if (Grid->bAllCircuits) Algorithm += TEXT("/sparse1");
        Grid->bDirectField = Grid->bFlux && FParse::Param(Cmd, TEXT("FarmCircuitCache")) &&
                             FParse::Param(Cmd, TEXT("FarmSurfaceDirect"));
        FParse::Value(Cmd, TEXT("FarmBounces="), Grid->Bounces);
        FParse::Value(Cmd, TEXT("FarmPathScale="), Grid->PathScale);
        Grid->Bounces = FMath::Clamp(Grid->Bounces, 1, 4);
        Grid->PathScale = FMath::Clamp(Grid->PathScale, 1, 8);
        const auto& D = Map->Display;
        Algorithm += FString::Printf(TEXT("/leaf1-%d-%d-%d-%d/%.17g/%.17g/%.17g/%.17g"),
            int32(Grid->bFlux), int32(Grid->bDirectField), Grid->Bounces, Grid->PathScale,
            D.FruitSet, D.BloomRate, D.Ripeness, D.LeafAge);
    }
    const bool Opened = Map ? Cache.Open(*Map, Root, Algorithm, Cancelled, Error) :
                              Cache.OpenSample(Root, Grid->Version(), Cancelled, Error);
    if (!Opened) return false;
    Percentage.Store(30);
    Stage.Store(EStage::Transfer);
    auto Updated = [&](float Fraction)
    {
        Percentage.Store(30 + FMath::RoundToInt(Fraction * 60));
        // Exercise cancellation after at least one solve batch has merged.
        if (StopAt == TEXT("transfer") && Fraction > .25f) Cancel.Store(true);
        if (Fraction >= 1.f) Stage.Store(EStage::Publish);
    };
    const bool Solved = Grid->Solve(Cache, Root, Map, Cancelled, Updated, Error);
    if (Cache.CheckCancelled) Cancel.Store(true);
    if (!Solved || Cancelled()) return false;
    Output = Grid;
    Percentage.Store(100);
    Stage.Store(EStage::Done);
    return true;
}

struct FFarmSiteLights::FState
{
    FarmSiteLight::FPool Pool;
    TArray<FarmSiteLight::FAisle> Aisles;
    FarmSiteLight::FAisle Global;
    TArray<FarmSiteLight::FCircuit> Circuits;
    TArray<FVector,TInlineAllocator<5>> Eyes;
    bool Good = true, FirstFrame = true, Test = false;

    const FarmSiteLight::FAisle* Layout(int32 Aisle) const
    {
        if (Aisle == INDEX_NONE && !Aisles.IsEmpty()) return &Global;
        return Aisles.IsValidIndex(Aisle) ? &Aisles[Aisle] : nullptr;
    }

    template<typename F>
    void Each(int32 Aisle, int32 Circuit, F Visit)
    {
        const auto* L = Layout(Aisle);
        if (!L || Circuit < INDEX_NONE || Circuit > L->Top()) return;
        const int32 Start = Aisle == INDEX_NONE ? 0 : Aisle;
        const int32 End = Aisle == INDEX_NONE ? Aisles.Num() : Aisle+1;
        for (int32 I = Start; I < End; ++I)
        {
            const auto& Lane = Aisles[I];
            if (Circuit == INDEX_NONE)
            {
                for (int32 J = 0; J <= Lane.Top(); ++J) Visit(Circuits[Lane.First+J]);
            }
            else if (Circuit == L->Top()) Visit(Circuits[Lane.First+Lane.Top()]);
            else if (Circuit < L->South)
            {
                if (Circuit < Lane.South) Visit(Circuits[Lane.First+Circuit]);
            }
            else if (Circuit - L->South < Lane.North)
                Visit(Circuits[Lane.First+Lane.South+Circuit-L->South]);
        }
    }

    bool Add(const FFarmSiteInstance& Instance, UMaterialInstanceDynamic* Material, const FJsonObject& Part)
    {
        using namespace FarmSiteLight;
        if (!FirstFrame || !Aisles.IsValidIndex(Instance.Aisle) || !IsValid(Material)) return false;
        const auto& Lane = Aisles[Instance.Aisle];
        const bool Top = Instance.Name == TEXT("ceiling");
        const int32 L = Instance.Level;
        const bool Rack = Instance.Name == TEXT("lamp") || Instance.Name.StartsWith(TEXT("lamp-"));
        if (!Top && (!Rack || L < 0 || L >= (Instance.bNorth ? Lane.North : Lane.South)))
            return false;
        const int32 Group = Top ? Lane.Top() : L + (Instance.bNorth ? Lane.South : 0);
        auto& Circuit = Circuits[Lane.First+Group];
        FBank Bank;
        float Luminance;
        const auto& Settings = Pool.Settings;
        if (!ReadBank(Part,Instance.Placement,Top,Settings,Bank,Luminance)) return false;
        if (!Circuit.Banks.IsEmpty() && !FMath::IsNearlyEqual(Circuit.Luminance,Luminance,.01f)) return false;
        Circuit.Luminance = Luminance;
        if (!Circuit.Faces.Contains(Material))
        {
            // Reusing a diffuser on a different circuit would couple its dimmer.
            for (const auto& Other : Circuits)
                if (Other.Faces.Contains(Material)) return false;
            Material->SetVectorParameterValue(TEXT("Spectrum"),Settings.Colour(Top));
            Material->SetScalarParameterValue(TEXT("RayLamp"),Settings.RayLamp);
            Material->SetScalarParameterValue(TEXT("CardLamp"),Settings.CardLamp);
            Material->SetScalarParameterValue(TEXT("BayLoss"),0);
            Material->SetScalarParameterValue(TEXT("Drive"),Circuit.Value * Luminance);
            Circuit.Faces.Add(Material);
        }
        Circuit.Banks.Add(MoveTemp(Bank));
        return true;
    }

    void Refresh()
    {
        using namespace FarmSiteLight;
        // First recycle every departing light, then allocate arrivals. Even a
        // teleport between opposite ends of the hall reuses the same objects.
        struct FPending { FBank* Bank; FBeam* Beam; float Level; };
        TArray<FPending,TInlineAllocator<128>> Pending;
        TArray<FView,TInlineAllocator<5>> Views;
        for (const auto& Lane : Aisles)
        {
            Views.Reset();
            for (const auto& P : Eyes) Views.Emplace(P,Lane);
            for (int32 I = 0; I <= Lane.Top(); ++I)
            {
                if (I == Lane.Top() && !FirstFrame) continue;
                auto& Circuit = Circuits[Lane.First+I];
                for (auto& Bank : Circuit.Banks)
                {
                    const FWeights W(Lane,Bank,Views,Pool.Settings);
                    Bank.Coverage = W.Coverage;
                    for (auto& Beam : Bank.Beams)
                    {
                        const float Weight = W.Weight(Beam.Type);
                        if (Weight == Beam.Weight) continue;
                        Beam.Weight = Weight;
                        if (Weight > 0 && Circuit.Value > 0) Pending.Add({&Bank,&Beam,Circuit.Value});
                        else if (Beam.Light.IsValid()) Pool.Power(Bank,Beam,0);
                    }
                }
            }
        }
        for (auto& Job : Pending) Pool.Power(*Job.Bank,*Job.Beam,Job.Level);
    }

    bool Verify(FFarmSiteLights& Site);
    void Stats() const;
};

FFarmSiteLights::FFarmSiteLights() = default;
FFarmSiteLights::~FFarmSiteLights() { Close(); }

bool FFarmSiteLights::Open(AActor& Owner, const FFarmMap& Map)
{
    Close();
    if (!IsValid(&Owner) || !Owner.GetWorld() || FParse::Param(FCommandLine::Get(),TEXT("Research"))) return false;
    auto S = MakeUnique<FState>();
    S->Pool.Owner = &Owner;
    if (FarmTraceTrial(TEXT("FarmLightRecovery")) && !FarmTraceTrial(TEXT("FarmCircuitCache")))
    {
        auto& Pool = S->Pool;
        auto& Console = IConsoleManager::Get();
        FParse::Value(FCommandLine::Get(), TEXT("FarmRecoveryFrames="), Pool.RecoveryFrames);
        Pool.RecoveryFrames = FMath::Clamp(Pool.RecoveryFrames, 1, 8);
        if (FParse::Value(FCommandLine::Get(), TEXT("LightDownsample="), Pool.StableGrid) &&
            Pool.StableGrid >= 1 && Pool.StableGrid <= 2)
            Pool.SampleGrid = Console.FindConsoleVariable(TEXT("r.MegaLights.DownsampleMode"));
        if (FarmTraceTrial(TEXT("FarmHalfSamples")))
            Pool.SampleCount = Console.FindConsoleVariable(TEXT("r.MegaLights.NumSamplesPerPixel"));
        if (!FarmTransferTrial())
        {
            Pool.bRecoverAO = FarmTraceTrial(TEXT("FarmAOReuse"));
            // Isolate the cost of rebuilding near-field occlusion on a dimmer
            // change. The radiance cache can keep its steady update budget.
            const bool bKeepBudget = Pool.bRecoverAO && FarmTraceTrial(TEXT("FarmKeepProbeBudget"));
            if (!bKeepBudget && FParse::Value(FCommandLine::Get(), TEXT("ExploreProbeUpdates="), Pool.StableBudget) &&
                Pool.StableBudget >= 8 && Pool.StableBudget < 150)
                Pool.ProbeBudget = Console.FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.RadianceCache.NumProbesToTraceBudget"));
        }
    }
    S->Pool.bGuardAO = FarmTraceTrial(TEXT("FarmGuardAO")) &&
        FarmTraceTrial(TEXT("FarmAOReuse")) && !FarmTransferTrial();
    if (S->Pool.bRecoverAO || S->Pool.bGuardAO)
    {
        S->Pool.OcclusionGrid = IConsoleManager::Get().FindConsoleVariable(
            TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.DownsampleFactor"));
        if (!S->Pool.OcclusionGrid) return false;
    }
    const TCHAR* Cmd = FarmArguments();
    S->Test = Cmd && FParse::Param(Cmd,TEXT("SiteLightCheck"));
    if (Map.Lights)
    {
        auto& Settings = S->Pool.Settings;
        if (!Settings.Read(Cmd) || Map.Aisles.IsEmpty())
        {
            UE_LOG(LogFarm,Error,TEXT("Invalid site lighting settings or no aisles"));
            return false;
        }
        for (const auto& A : Map.Aisles)
        {
            const int32 South = Map.RackIndex(A.SouthRack), North = Map.RackIndex(A.NorthRack);
            if (!Map.Racks.IsValidIndex(South) || !Map.Racks.IsValidIndex(North) ||
                !(A.East > A.West && A.Width > 0) || !FMath::IsFinite(A.West + A.East + A.Y + A.Width))
                return false;
            auto& Lane = S->Aisles.AddDefaulted_GetRef();
            Lane.West = 100*A.West;
            Lane.East = 100*A.East;
            Lane.Y = -100*A.Y;
            Lane.Width = 100*A.Width;
            Lane.South = Map.Racks[South].Levels;
            Lane.North = Map.Racks[North].Levels;
            if (Lane.South < 1 || Lane.North < 1) return false;
            Lane.First = S->Circuits.Num();
            S->Global.South = FMath::Max(S->Global.South,Lane.South);
            S->Global.North = FMath::Max(S->Global.North,Lane.North);
            // Existing Levels= values describe the north (L) face first,
            // whereas the map UI lists south then north. Extend the last
            // calibrated value for levels above the original six.
            for (int32 I = 0; I <= Lane.Top(); ++I)
            {
                auto& Circuit = S->Circuits.AddDefaulted_GetRef();
                Circuit.Index = S->Circuits.Num() - 1;
                const int32 Original = I == Lane.Top() ? 12 :
                    I < Lane.South ? 6 + FMath::Min(I,5) : FMath::Min(I-Lane.South,5);
                Circuit.Initial = Circuit.Value = Settings.Levels[Original];
            }
        }
        // The transfer pass integrates the fixture haze itself.
        if (!FarmRaster() && !FarmFastSite() && !FarmTraceTrial(TEXT("FarmCircuitCache")))
            S->Pool.Fog = FarmSiteLight::AddHaze(Owner,Settings.Haze);
    }
    State = MoveTemp(S);
    return true;
}

void FFarmSiteLights::VisitEmitters(TFunctionRef<void(FVector, float, float)> Visit) const
{
    if (!State) return;
    for (const auto& Circuit : State->Circuits)
        for (const auto& Bank : Circuit.Banks)
            for (const auto& Beam : Bank.Beams)
                if (Beam.Type != FarmSiteLight::EBeam::Shoulder)
                    Visit(Beam.Center, Beam.Width, Beam.Height);
}

void FFarmSiteLights::Add(const FFarmSiteInstance& Instance, UMaterialInstanceDynamic* Material, const FJsonObject& Part)
{
    if (State && State->Good && !State->Add(Instance,Material,Part))
    {
        State->Good = false;
        UE_LOG(LogFarm,Error,TEXT("Invalid site fixture or shared circuit material: %s aisle=%d north=%d level=%d bay=%d"),
               *Instance.Name,Instance.Aisle,Instance.bNorth,Instance.Level,Instance.Bay);
    }
}

int32 FFarmSiteLights::Index(const FFarmSiteInstance& Instance) const
{
    if (!State || !State->Aisles.IsValidIndex(Instance.Aisle)) return INDEX_NONE;
    const auto& Lane = State->Aisles[Instance.Aisle];
    return Lane.First + (Instance.bNorth ? Lane.South : 0) + Instance.Level;
}

bool FFarmSiteLights::Attach(TSharedRef<FFarmRaster> Renderer, TSharedRef<FFarmTransfer> Grid)
{
    if (!State || !Valid() || State->Circuits.Num() != Grid->Strips.Num()) return false;
    // Refuse a stale precomputation even if the number of circuits is unchanged.
    for (const auto& Circuit : State->Circuits)
    {
        const auto& Row = Grid->Strips[Circuit.Index];
        if (Row.Bays.Num() != Circuit.Banks.Num()) return false;
        for (const auto& Bank : Circuit.Banks)
        {
            const int32 I = Algo::LowerBoundBy(Row.Bays, Bank.Center.X - .01, &FFarmBallast::X);
            if (FMath::Abs(Bank.Center.Y - Row.Y) > .01 || FMath::Abs(Bank.Center.Z - Row.Z) > .01 ||
                !Row.Bays.IsValidIndex(I) || FMath::Abs(Bank.Center.X - Row.Bays[I].X) >= .01 ||
                FMath::Abs(Bank.Width - Row.Bays[I].Width) >= .01) return false;
        }
    }
    auto& P = State->Pool;
    const auto& S = P.Settings;
    if (Grid->ThrowCm != FVector2f(S.Throw, S.InnerThrow) * 100.f) return false;
    P.Raster = Renderer;
    P.bCachedDirect = FarmRaster() || FarmFastSite() || FarmTraceTrial(TEXT("FarmCircuitCache"));
    Renderer->Install(Grid, S.Colour(false) * S.RackCd, S.Colour(true) * S.TopCd, S.Shoulder,
                      P.bCachedDirect ? S.Haze : 0.f, S.Throw, S.InnerThrow, S.Opal);
    for (auto& Circuit : State->Circuits) P.Drive(Circuit, Circuit.Value);
    return true;
}

bool FFarmSiteLights::Valid() const
{
    if (!State || !State->Good || !State->Pool.Owner.IsValid()) return false;
    for (const auto& C : State->Circuits)
    {
        if (C.Banks.IsEmpty() || C.Faces.IsEmpty()) return false;
        for (const auto& Face : C.Faces) if (!Face.IsValid()) return false;
    }
    return true;
}

int32 FFarmSiteLights::Count(int32 Aisle) const
{
    const auto* Lane = State ? State->Layout(Aisle) : nullptr;
    return Lane ? Lane->Top() + 1 : 0;
}

int32 FFarmSiteLights::SouthCount(int32 Aisle) const
{
    const auto* Lane = State ? State->Layout(Aisle) : nullptr;
    return Lane ? Lane->South : 0;
}

float FFarmSiteLights::Level(int32 Aisle, int32 Circuit) const
{
    double Sum = 0;
    int32 N = 0;
    if (State) State->Each(Aisle,Circuit,[&](const auto& C) { Sum += C.Value; ++N; });
    return N ? float(Sum / N) : 0.f;
}

void FFarmSiteLights::Set(int32 Aisle, int32 Circuit, float Value)
{
    if (!State || !State->Pool.Owner.IsValid() || !FMath::IsFinite(Value) || Value < 0 || Value > 1) return;
    State->Each(Aisle,Circuit,[&](auto& C)
    {
        if (C.Value != Value) State->Pool.Drive(C,Value);
    });
}

void FFarmSiteLights::Reset()
{
    if (State && State->Pool.Owner.IsValid())
        for (auto& C : State->Circuits)
            if (C.Value != C.Initial) State->Pool.Drive(C,C.Initial);
}

void FFarmSiteLights::EnableAdaptiveSampling()
{
    // Only the local Fuyang viewer with fully loaded Nanite plants calls this.
    const TCHAR* Launch = FCommandLine::Get();
    if (!State || !FParse::Param(Launch, TEXT("FarmAdaptiveLighting")) ||
        FParse::Param(Launch, TEXT("NoFarmAdaptiveLighting")) || !FParse::Param(Launch, TEXT("FarmHardware")) ||
        FarmFastSite() || FarmTransferTrial() || FarmTraceTrial(TEXT("FarmLightRecovery")) || FarmTraceTrial(TEXT("FarmAOReuse"))) return;
    auto& Console = IConsoleManager::Get();
    auto* Budget = Console.FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.RadianceCache.NumProbesToTraceBudget"));
    auto* AO = Console.FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.DownsampleFactor"));
    if (!Budget || !AO) return;
    auto& Pool = State->Pool;
    Pool.bViewerBudget = true;
    Pool.ProbeBudget = Budget;
    Pool.OcclusionGrid = AO;
    Pool.PreviousBudget = Budget->GetInt();
    Pool.PreviousAO = AO->GetInt();
    Pool.bGuardAO = Pool.bRecoverAO = true;
    Pool.RecoveryFrames = 4;
    int32 Requested;
    Pool.StableBudget = FParse::Value(Launch, TEXT("ExploreProbeUpdates="), Requested) &&
        Requested >= 8 && Requested <= 350 ? Requested : 32;
    Pool.SetSampling(false);
}

bool FFarmSiteLights::GuardsTurns() const
{
    return State && State->Pool.bGuardAO;
}

void FFarmSiteLights::ResetTurnHistory()
{
    if (!State) return;
    State->Pool.PreviousLook.Reset();
    State->Pool.GuardUntil = 0;
}

void FFarmSiteLights::SetTurnGuard(bool Turning)
{
    if (!State || !State->Pool.OcclusionGrid || State->Pool.bTurning == Turning) return;
    auto& Pool = State->Pool;
    Pool.bTurning = Turning;
    // Never end a dimmer's native sampling window on a camera transition.
    if (!Pool.FullRateUntil) Pool.OcclusionGrid->Set(Turning ? 1 : 2, ECVF_SetByCode);
}

void FFarmSiteLights::Close()
{
    if (!State) return;
    SetTurnGuard(false);
    if (State->Pool.FullRateUntil) State->Pool.SetSampling(false);
    if (State->Pool.bViewerBudget)
    {
        State->Pool.ProbeBudget->Set(State->Pool.PreviousBudget, ECVF_SetByCode);
        State->Pool.OcclusionGrid->Set(State->Pool.PreviousAO, ECVF_SetByCode);
    }
    if (State->Pool.Raster) State->Pool.Raster->Close();
    for (auto& Weak : State->Pool.All) if (auto* Light = Weak.Get()) Light->DestroyComponent();
    if (auto* Fog = State->Pool.Fog.Get()) Fog->DestroyComponent();
    State.Reset();
}

void FFarmSiteLights::FState::Stats() const
{
    int32 Counts[4] = {}, Total = 0;
    for (const auto& C : Circuits)
        for (const auto& Bank : C.Banks)
        {
            Total += Bank.Beams[0].Type == FarmSiteLight::EBeam::Ceiling ? 1 : 3;
            for (const auto& Beam : Bank.Beams)
                if (Beam.Light.IsValid()) ++Counts[uint8(Beam.Type)];
        }
    UE_LOG(LogFarm,Display,TEXT("Site lights aisles=%d circuits=%d fixtures=%d views=%d active=%d pooled=%d ")
           TEXT("tubes=%d banks=%d shoulders=%d ceiling=%d"),
           Aisles.Num(),Circuits.Num(),Total,Eyes.Num(),Counts[0]+Counts[1]+Counts[2]+Counts[3],Pool.All.Num(),
           Counts[0],Counts[1],Counts[2],Counts[3]);
}

// Exercises the public dimmers and reads back their actual components and
// materials. Restore overrides made before the first frame, even on failure.
bool FFarmSiteLights::FState::Verify(FFarmSiteLights& Site)
{
    if (!Site.Valid()) return false;
    if (Aisles.IsEmpty()) return Site.Count(-1) == 0 && Pool.All.IsEmpty();
    TArray<float> Restore;
    for (const auto& C : Circuits) Restore.Add(C.Value);
    auto Outputs = [&]()
    {
        int32 Active = 0;
        for (const auto& C : Circuits)
        {
            for (const auto& Face : C.Faces)
            {
                const float Actual = Face->K2_GetScalarParameterValue(TEXT("Drive"));
                if (!FMath::IsNearlyEqual(Actual,C.Value*C.Luminance,.001f)) return false;
            }
            if (Pool.Raster && Pool.Raster->Power(C.Index) != C.Value) return false;
            for (const auto& Bank : C.Banks)
            {
                double Direct = 0;
                for (const auto& Beam : Bank.Beams)
                {
                    const auto* Light = Beam.Light.Get();
                    if (Pool.bCachedDirect)
                    {
                        if (Light) return false;
                        if (Beam.Type == FarmSiteLight::EBeam::Ceiling || Beam.Type == FarmSiteLight::EBeam::Tube)
                            Direct += Pool.Raster->Power(C.Index) * Beam.Cd;
                        continue;
                    }
                    const float Cd = C.Value*Beam.Cd*Beam.Weight;
                    if ((Cd > 0) != (Light != nullptr)) return false;
                    if (!Light) continue;
                    ++Active;
                    if (!Light->IsRegistered() || !FMath::IsNearlyEqual(Light->Intensity,Cd,.001f) ||
                        !Light->GetComponentLocation().Equals(Beam.Center,.001) ||
                        !FMath::IsNearlyEqual(Light->SourceWidth,Beam.Width,.001f) ||
                        !FMath::IsNearlyEqual(Light->SourceHeight,Beam.Height,.001f)) return false;
                    if (Beam.Type != FarmSiteLight::EBeam::Shoulder) Direct += Light->Intensity;
                }
                const double Expected = double(C.Value) * Bank.Rated * (Pool.bCachedDirect ? 1 : Bank.Coverage);
                if (FMath::Abs(Direct - Expected) > .001 + Expected*1.e-5) return false;
            }
        }
        for (const auto& Free : Pool.Idle)
        {
            for (const auto& Light : Free) if (!Light.IsValid() || Light->Intensity != 0) return false;
            Active += Free.Num();
        }
        return Active == Pool.All.Num();
    };
    bool Pass = Outputs();
    Site.Set(-1,-1,0);
    Pass &= Site.Level(-1,-1) == 0 && Outputs();
    Site.Set(-1,-1,1);
    Pass &= Site.Level(-1,-1) == 1 && Outputs();
    Site.Set(0,0,.25f);
    Site.Set(-1,Site.Count(-1)-1,.75f);
    Site.Set(-1,Site.SouthCount(-1),.5f);
    for (int32 I = 0; I < Aisles.Num(); ++I)
    {
        const auto& Lane = Aisles[I];
        for (int32 J = 0; J <= Lane.Top(); ++J)
        {
            const float Expected = J == Lane.Top() ? .75f : J == Lane.South ? .5f :
                                   I == 0 && J == 0 ? .25f : 1.f;
            Pass &= Site.Level(I,J) == Expected && Circuits[Lane.First+J].Value == Expected;
        }
    }
    Pass &= Outputs();
    Site.Reset();
    for (int32 I = 0; I < Circuits.Num(); ++I)
    {
        auto& C = Circuits[I];
        Pass &= C.Value == C.Initial;
        if (Restore[I] != C.Value) Pool.Drive(C,Restore[I]);
    }
    return Pass && Outputs();
}

void FFarmSiteLights::UpdateSampling(const UCameraComponent& Lens)
{
    if (!State) return;
    auto& S = *State;
    // Residual indirect light remains visible on dark shelves if the cache
    // falls back to its steady update budget during a blackout. The next
    // dimmer change starts a fresh recovery window in Drive.
    if (S.Pool.FullRateUntil && GFrameCounter >= S.Pool.FullRateUntil &&
        (!S.Pool.bViewerBudget || Level(INDEX_NONE, INDEX_NONE) > 0.f))
        S.Pool.SetSampling(false);
    if (S.Pool.bGuardAO)
    {
        // A turn in place exposes pixels even if the eye position is unchanged.
        const FQuat Now = Lens.GetComponentQuat();
        if (S.Pool.PreviousLook.IsSet() &&
            S.Pool.PreviousLook->AngularDistance(Now) > FMath::DegreesToRadians(.01 * Lens.FieldOfView))
            S.Pool.GuardUntil = GFrameCounter + 5; // current frame and four stable frames
        S.Pool.PreviousLook = Now;
        SetTurnGuard(GFrameCounter < S.Pool.GuardUntil);
    }
}

void FFarmSiteLights::Update(const FVector& Eye, TConstArrayView<FVector> Others)
{
    if (!State || !State->Good || !State->Pool.Owner.IsValid() || Eye.ContainsNaN()) return;
    auto& S = *State;
    bool Same = S.Eyes.Num() == Others.Num()+1 && S.Eyes[0] == Eye;
    for (int32 I = 0; Same && I < Others.Num(); ++I) Same = S.Eyes[I+1] == Others[I];
    if (Same) return;
    S.Eyes.Reset();
    S.Eyes.Add(Eye);
    for (const auto& P : Others) if (!P.ContainsNaN()) S.Eyes.Add(P);
    if (!S.Pool.bCachedDirect) S.Refresh();
    if (S.FirstFrame)
    {
        S.FirstFrame = false;
        if (S.Test)
        {
            S.Good = S.Verify(*this);
            if (S.Good && S.Circuits.IsEmpty())
            {
                UE_LOG(LogFarm,Display,TEXT("SiteLightCheck passed: fixtures disabled, no active circuits"));
            }
            else if (S.Good)
            {
                UE_LOG(LogFarm,Display,TEXT("SiteLightCheck passed: MID, direct power, isolation, mapping, pool, reset"));
            }
            else
            {
                UE_LOG(LogFarm,Error,TEXT("SiteLightCheck failed"));
            }
        }
        S.Stats();
    }
}
