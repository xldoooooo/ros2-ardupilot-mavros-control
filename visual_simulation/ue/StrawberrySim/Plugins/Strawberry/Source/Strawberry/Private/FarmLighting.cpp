// Each diffuser has a downward source. A bank of round tubes also illuminates
// its mounting surface. Optional baked reflectors use the same circuit levels.
#include "FarmLighting.h"
#include "FarmRaster.h"
#include "FarmLightingJob.h"
#include "Misc/ScopeExit.h"
#include "FarmProfile.h"
#include "FarmMode.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/RectLightComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Serialization/JsonSerializer.h"

namespace
{
FVector VectorFrom(const FJsonObject& Object, const TCHAR* Key)
{
    const auto& V = Object.GetArrayField(Key);
    return FVector(V[0]->AsNumber(), -V[1]->AsNumber(), V[2]->AsNumber());
}

FLinearColor Spectrum(bool Ceiling, float Mix)
{
    // Relative RGB at the light source. More red supplement below the cool ceiling.
    return Ceiling ? FLinearColor(.88f - .13f * Mix, .94f - .052f * Mix, 1)
                   : FLinearColor(1, .925f - .142f * Mix, .98f - .08f * Mix);
}

// The opal arc wraps above horizontal. Combine the three upward lobes into
// one shadowed area source just above the spines, clear of their opaque backs.
URectLightComponent* ShoulderLight(AFarmMode* Owner, const FVector& P, float Width,
                                   float Height, float Span, FLinearColor Colour)
{
    auto* Light = NewObject<URectLightComponent>(Owner);
    Light->SetMobility(EComponentMobility::Movable);
    const auto Rotation = FRotationMatrix::MakeFromXY(FVector::UpVector, FVector::ForwardVector);
    Light->SetWorldLocationAndRotation(100 * P + FVector(0, 0, 100 * Height + .1), Rotation.Rotator());
    Light->SetIntensityUnits(ELightUnits::Candelas);
    Light->SetSourceWidth(100 * Width);
    Light->SetSourceHeight(100 * Span);
    Light->SetAttenuationRadius(50 * Width + 20);
    Light->SetLightColor(Colour, true);
    Light->SetSpecularScale(0);
    Light->SetIndirectLightingIntensity(0);
    Light->SetVolumetricScatteringIntensity(0);
    Light->SetCastShadows(true);
    Light->SetIntensity(0);
    Light->RegisterComponent();
    return Light;
}

// Only the actual fixtures scatter into the air. A blackout must also extinguish the volume.
void AddScattering(AFarmMode* Owner, float Density)
{
    auto* Fog = NewObject<UExponentialHeightFogComponent>(Owner);
    Fog->SetMobility(EComponentMobility::Movable);
    Fog->SetFogDensity(Density);
    Fog->SetFogHeightFalloff(.01f);
    Fog->SetFogInscatteringColor(FLinearColor::Black);
    Fog->SetDirectionalInscatteringColor(FLinearColor::Black);
    Fog->SetVolumetricFog(true);
    Fog->SetVolumetricFogAlbedo(FColor(241, 241, 241));
    Fog->SetVolumetricFogEmissive(FLinearColor::Black);
    Fog->SetVolumetricFogScatteringDistribution(.48f);
    Fog->SetVolumetricFogDistance(4200.f);
    Fog->RegisterComponent();
}

// A live change is applied before rendering the next frame, including while paused.
FAutoConsoleCommandWithWorldAndArgs FarmDimmer(
    TEXT("Farm.Light"), TEXT("Farm.Light L1|L2|...|R6|Top|All 0..1  (bottom to top)"),
    FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
    {
        AFarmMode* Mode = World ? World->GetAuthGameMode<AFarmMode>() : nullptr;
        if (!Mode || Args.Num() != 2 || !Args[1].IsNumeric() ||
            !Mode->Lighting.Set(Args[0], FCString::Atod(*Args[1])))
        {
            UE_LOG(LogFarm, Warning, TEXT("Usage: Farm.Light L1|...|R6|Top|All 0..1"));
            return;
        }
        Mode->ResetViewHistory();
    }));
}

FString FFarmLighting::Name(int32 Group)
{
    if (Group == Roof) return TEXT("Top");
    return FString::Printf(TEXT("%c%d"), Group < 6 ? 'L' : 'R', Group % 6 + 1);
}

// A service lighting preset leaves adjacent bays on standby. Drive() blends
// out this loss near full power, for both direct lights and visible diffusers.
void FFarmLighting::WorkLights(const FJsonObject& Scene)
{
    const TCHAR* Cmd = FarmArguments();
    double Centre = 0;
    if (!FParse::Value(Cmd, TEXT("WorkBay="), Centre)) return;
    if ((!Raster && FParse::Param(Cmd, TEXT("Bounce"))) || !FMath::IsFinite(Centre))
    {
        // The transport table groups all drivers on a circuit into one coefficient.
        UE_LOG(LogFarm, Warning, TEXT("WorkBay needs a finite position and unbaked lighting. Using uniform circuits."));
        return;
    }
    if (!Scene.HasField(TEXT("fixtures"))) return;
    for (const auto& Value : Scene.GetArrayField(TEXT("fixtures")))
    {
        const FJsonObject& Fixture = *Value->AsObject();
        const int32 Group = Fixture.GetIntegerField(TEXT("group"));
        if (Group < 0 || Group > Roof) continue;
        const double X = VectorFrom(Fixture, TEXT("center")).X;
        const double Half = .5 * Fixture.GetNumberField(TEXT("width")) + .001;
        // The three strips mounted to the same rail use the same ballast setting.
        auto& Bays = Groups[Group].Bays;
        if (Bays.ContainsByPredicate([X](const auto& B) { return X >= B.Min && X <= B.Max; })) continue;
        const float Loss = .955f * (1.f - FMath::Exp(-.62f * FMath::Square(float(X - Centre))));
        Bays.Add(FCircuit::FBay{X - Half, X + Half, Loss});
        UE_LOG(LogFarm, Display, TEXT("Bay driver %s X=%.3f standby=%.5f"), *Name(Group), X, 1.f - Loss);
    }
}

float FFarmLighting::Reduction(int32 Group, double X) const
{
    for (const auto& Bay : Groups[Group].Bays)
        if (X >= Bay.Min && X <= Bay.Max) return Bay.Reduction;
    return 0.f;
}

void FFarmLighting::Lens(int32 Group, UMaterialInstanceDynamic* Material)
{
    Groups[Group].Lenses.AddUnique(Material);
}

void FFarmLighting::Drive(int32 Group, float Value)
{
    auto& Circuit = Groups[Group];
    Circuit.Value = Value;
    if (Raster) Raster->Set(Group, Value);
    // Keep the inspection distribution at working levels. At 100% every bay
    // reaches rated power, including the short runs at the ends of the aisle.
    const float Loss = 1.f - FMath::SmoothStep(.38f, 1.f, Value);
    for (const auto& Item : Circuit.Sources)
    {
        const float Cd = Value * Item.RatedCd * (1.f - Loss * Item.Reduction);
        if (Item.Light) Item.Light->SetIntensity(Cd);
        if (Item.Shoulder) Item.Shoulder->SetIntensity(Cd * ShoulderScale);
    }
    for (auto* LensMaterial : Circuit.Lenses)
    {
        LensMaterial->SetScalarParameterValue(TEXT("BayLoss"), Loss);
        LensMaterial->SetScalarParameterValue(TEXT("Drive"), Value * Circuit.Luminance);
    }
}

// Combine the transport coefficients in linear units, never the exposed pixel values.
void FFarmLighting::Reflect()
{
    for (const FReflector& Patch : Reflectors)
    {
        FLinearColor Sum(0, 0, 0, 0);
        for (const auto& Input : Patch.Inputs)
            Sum += Input.Value * Groups[Input.Key].Value;
        const float Cd = FMath::Max3(Sum.R, Sum.G, Sum.B);
        // UE stores a packed sRGB FColor and linearizes it again in GetColoredLightBrightness.
        if (Cd > 0)
            Patch.Light->SetLightColor(FLinearColor(Sum.R / Cd, Sum.G / Cd, Sum.B / Cd), true);
        Patch.Light->SetIntensity(Cd);
    }
}

bool FFarmLighting::Set(const FString& Group, double Value)
{
    if (!FMath::IsFinite(Value) || Value < 0 || Value > 1) return false;
    bool Found = false;
    for (int32 I = 0; I <= Roof; ++I)
    {
        if (Group.Equals(TEXT("All"), ESearchCase::IgnoreCase) || Group.Equals(Name(I), ESearchCase::IgnoreCase))
        {
            Drive(I, Value);
            Found = true;
        }
    }
    if (Found)
    {
        Reflect();
        UE_LOG(LogFarm, Display, TEXT("Dimmer %s %.4f"), *Group, Value);
    }
    return Found;
}

// Compare the same exposure at 0/50/100 %, each group alone, then blackout.
void FFarmLighting::Test(int32 Index)
{
    for (int32 I = 0; I <= Roof; ++I)
    {
        float Value = Index < 39 ? (I == Index / 3 ? .5f * (Index % 3) : 1.f) : float(I == Index - 39);
        Drive(I, Value);
    }
    Reflect();
}

void FFarmLighting::Save(const FString& Path) const
{
    FString Report = TEXT("group,level,cd_m2,sources,diffusers,actual_cd,lens_cd_m2\n");
    for (int32 I = 0; I <= Roof; ++I)
    {
        const auto& C = Groups[I];
        double Candela = 0;
        for (const auto& Item : C.Sources)
            Candela += Item.Light ? Item.Light->Intensity : Item.RatedCd * Raster->Power(I) *
                (1.f - Item.Reduction * (1.f - FMath::SmoothStep(.38f, 1.f, C.Value)));
        const double Drive = C.Lenses.IsEmpty() ? 0 : C.Lenses[0]->K2_GetScalarParameterValue(TEXT("Drive"));
        Report += FString::Printf(TEXT("%s,%.5f,%.4f,%d,%d,%.4f,%.4f\n"), *Name(I), C.Value,
                                  C.Value * C.Luminance, C.Sources.Num(), C.Lenses.Num(), Candela, Drive);
    }
    FFileHelper::SaveStringToFile(Report, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

void FFarmLighting::Close()
{
    if (Raster) Raster->Close();
    Raster.Reset();
    Prepared.Reset();
}

bool FFarmLightingJob::Sample(const FString& Folder)
{
    const double Started = FPlatformTime::Seconds();
    ON_SCOPE_EXIT { Milliseconds = 1000. * (FPlatformTime::Seconds() - Started); };
    Error = TEXT("无法读取六米样板灯具，请检查场景文件");
    FString Json;
    TSharedPtr<FJsonObject> Scene;
    const TArray<TSharedPtr<FJsonValue>>* Fixtures = nullptr;
    double Half = 0, Lip = 0, Pitch = 0;
    if (Cancel.Load() || !FFileHelper::LoadFileToString(Json, *(Folder / TEXT("scene.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Scene) || !Scene ||
        !Scene->TryGetNumberField(TEXT("half_width"), Half) || !Scene->TryGetNumberField(TEXT("first_lip"), Lip) ||
        !Scene->TryGetNumberField(TEXT("pitch"), Pitch) || Half <= 0 || Pitch <= 0 ||
        !Scene->TryGetArrayField(TEXT("fixtures"), Fixtures) || !Fixtures) return false;
    auto Grid = MakeShared<FFarmTransfer>();
    constexpr int32 Roof = FFarmLighting::Roof;
    Grid->Strips.SetNum(Roof + 1);
    Grid->Lanes.Add({0.f, 0, Roof + 1});
    for (int32 I = 0; I < Roof; ++I)
    {
        FFarmStrip& Row = Grid->Strips[I];
        Row.Side = I < 6 ? -1.f : 1.f;
        Row.Face = Row.Side * Half * 100.f;
        Row.Lip = 100.f * (Lip + (I % 6) * Pitch);
    }
    for (const auto& Value : *Fixtures)
    {
        const auto Info = Value->AsObject();
        if (!Info) return false;
        const int32 Group = Info->GetIntegerField(TEXT("group"));
        if (!Grid->Strips.IsValidIndex(Group) || Info->GetArrayField(TEXT("center")).Num() != 3 ||
            !Grid->Strips[Group].Add(VectorFrom(*Info, TEXT("center")) * 100.,
                100 * Info->GetNumberField(TEXT("width")), 100 * Info->GetNumberField(TEXT("height")), 0)) return false;
    }
    for (auto& S : Grid->Strips)
    {
        if (S.Bays.IsEmpty()) return false;
        S.Finish();
    }
    return Compute(Grid, Folder, nullptr);
}

bool FFarmLighting::Load(AFarmMode* Owner, const FJsonObject& Scene, const FString& GeometryPath)
{
    const TCHAR* Cmd = FarmArguments();
    // Peak candela per metre. Keep the same calibration for every lens and view.
    const bool Showcase = FParse::Param(Cmd, TEXT("Detail")) || FParse::Param(Cmd, TEXT("Sample")) ||
                          FParse::Param(Cmd, TEXT("Slice"));
    float RackCd = 125.f, TopCd = Showcase ? 780.f : 360.f;
    FParse::Value(Cmd, TEXT("RackCd="), RackCd);
    FParse::Value(Cmd, TEXT("TopCd="), TopCd);
    // The rect is the photometric source. Meter the visible opal cover
    // separately so the camera can resolve its chips without reducing crop lux.
    const bool Tubes = Showcase && Scene.HasField(TEXT("fixtures")) &&
        Scene.GetArrayField(TEXT("fixtures")).ContainsByPredicate([](const auto& Value)
        {
            return Value->AsObject()->HasField(TEXT("shoulder_span"));
        });
    float Cover = 1.f;
    if (Tubes) FParse::Value(Cmd, TEXT("Opal="), Cover);
    if (!FMath::IsFinite(Cover) || Cover < 0 || Cover > 1) return false;
    float Factor = Showcase ? 1.12f : 1.f, Throw = 3.2f, InnerThrow = 1.35f;
    FString Json;
    TSharedPtr<FJsonObject> Bake;
    const bool UseBounce = !Raster && FParse::Param(Cmd, TEXT("Bounce"));
    float Shoulder = 0;
    if (Tubes && !UseBounce) FParse::Value(Cmd, TEXT("Shoulder="), Shoulder);
    if (!FMath::IsFinite(Shoulder) || Shoulder < 0 || Shoulder > 1) return false;
    ShoulderScale = 3 * Shoulder; // One lobe for all three tubes on a crossbar.
    if (UseBounce && FFileHelper::LoadFileToString(Json, *(GeometryPath / TEXT("bounce.json"))) &&
        FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Bake) && Bake.IsValid())
    {
        Bake->TryGetNumberField(TEXT("throw"), Throw);
        Bake->TryGetNumberField(TEXT("inner_throw"), InnerThrow);
        if (Throw <= 0 || InnerThrow <= 0)
        {
            // Zero throw describes an unbounded offline solve, not a renderable local light.
            Bake.Reset();
            Throw = 3.2f;
            InnerThrow = 1.35f;
        }
    }
    const float BakedOuter = Throw, BakedInner = InnerThrow;
    FParse::Value(Cmd, TEXT("Indirect="), Factor);
    FParse::Value(Cmd, TEXT("Throw="), Throw);
    FParse::Value(Cmd, TEXT("InnerThrow="), InnerThrow);
    float Density = 0;
    if (Showcase) FParse::Value(Cmd, TEXT("Haze="), Density);
    // All views of a native rig must illuminate the same scene. Starting an
    // observer or changing the shadow renderer cannot add extra occluders.
    FString Rig;
    const bool Sensors = !Showcase && (FParse::Param(Cmd, TEXT("Research")) ||
                                      FParse::Value(Cmd, TEXT("CameraRig="), Rig));
    const bool Fast = FParse::Param(Cmd, TEXT("Realtime")) || Sensors;
    const bool AllShadows = !Fast || (!Sensors && FParse::Param(Cmd, TEXT("Mega")));
    UE_LOG(LogFarm, Display, TEXT("Fixture shadows: native=%d inner=%d outer=1 roof=1"), Sensors, AllShadows);
    // Diagnostic isolation of emissive hits. The actual rectangular lights keep their power.
    const bool DarkLens = Showcase && FParse::Param(Cmd, TEXT("DarkLens"));
    const float Half = Scene.GetNumberField(TEXT("half_width"));
    if (!FMath::IsFinite(Throw + InnerThrow + Factor + RackCd + TopCd + Density) ||
        Throw <= 0 || InnerThrow <= 0 || Factor < 0 || RackCd < 0 || TopCd < 0 || Density < 0) return false;
    if (Density > 0 && !Raster) AddScattering(Owner, Density);
    float Mix = 0;
    if (Showcase) FParse::Value(Cmd, TEXT("RedMix="), Mix);
    if (Mix < 0 || Mix > 1 || !FMath::IsFinite(Mix)) return false;
    float RayLamp = Showcase ? 0.f : 1.f, CardLamp = 1.f;
    FParse::Value(Cmd, TEXT("RayLamp="), RayLamp);
    FParse::Value(Cmd, TEXT("CardLamp="), CardLamp);
    if (!FMath::IsFinite(RayLamp + CardLamp) || RayLamp < 0 || RayLamp > 1 || CardLamp < 0 || CardLamp > 1)
        return false;
    UE_LOG(LogFarm, Display, TEXT("Emitter visibility in ray hits=%.3f and surface cache=%.3f"), RayLamp, CardLamp);
    // Apply the same setting to all three representations, including visible LED edges.
    for (int32 I = 0; I <= Roof; ++I)
        for (auto* Face : Groups[I].Lenses)
        {
            Face->SetVectorParameterValue(TEXT("Spectrum"), Spectrum(I == Roof, Mix));
            Face->SetScalarParameterValue(TEXT("RayLamp"), RayLamp);
            Face->SetScalarParameterValue(TEXT("CardLamp"), CardLamp);
        }
    UE_LOG(LogFarm, Display, TEXT("Light colour rack=%s top=%s"), *Spectrum(false, Mix).ToString(),
           *Spectrum(true, Mix).ToString());
    UE_LOG(LogFarm, Display, TEXT("Outer, inner radius=%.2f, %.2f m  indirect=%.3f  haze=%.4f"),
           Throw, InnerThrow, Factor, Density);
    auto Populate = [&](const TArray<TSharedPtr<FJsonValue>>& Fixtures, bool Bounce)
    {
        for (const auto& Value : Fixtures)
        {
            const FJsonObject& Info = *Value->AsObject();
            const float Width = Info.GetNumberField(TEXT("width"));
            const float Height = Info.GetNumberField(TEXT("height"));
            if (Width <= 0 || Height <= 0) return false;
            const FVector P = VectorFrom(Info, TEXT("center"));
            if (Raster)
            {
                const int32 Group = Info.GetIntegerField(TEXT("group"));
                if (Group < 0 || Group > Roof) return false;
                const bool Top = Group == Roof;
                const float Power = Top ? TopCd : RackCd;
                const float Loss = Reduction(Group, P.X);
                Groups[Group].Luminance = DarkLens ? 0.f : Power / Height * (Top ? 1.f : Cover);
                Groups[Group].Sources.Add({nullptr, Power * Width, Loss});
                continue;
            }
            const FVector N = Bounce ? VectorFrom(Info, TEXT("normal")).GetSafeNormal() : FVector::DownVector;
            const FVector Axis = FMath::Abs(N.X) > .95 ? FVector::RightVector : FVector::ForwardVector;
            const FRotator Rotation = FRotationMatrix::MakeFromXY(N, Axis).Rotator();
            auto* Light = NewObject<URectLightComponent>(Owner);
            Light->SetMobility(EComponentMobility::Movable);
            Light->SetWorldLocationAndRotation(100 * P + N * (Bounce ? 0 : .2), Rotation);
            Light->SetIntensityUnits(ELightUnits::Candelas);
            Light->SetSourceWidth(100 * Width);
            Light->SetSourceHeight(100 * Height);
            if (Bounce)
            {
                const TArray<TSharedPtr<FJsonValue>>* Inputs;
                if (!Info.TryGetArrayField(TEXT("contributors"), Inputs)) return false;
                FReflector Patch;
                Patch.Light = Light;
                for (const auto& V : *Inputs)
                {
                    const FJsonObject& Input = *V->AsObject();
                    const int32 Group = Input.GetIntegerField(TEXT("group"));
                    const auto& RGB = Input.GetArrayField(TEXT("rgb"));
                    if (Group < 0 || Group > Roof || RGB.Num() != 3) return false;
                    const FLinearColor Transfer(RGB[0]->AsNumber(), RGB[1]->AsNumber(), RGB[2]->AsNumber());
                    const float Power = Group == Roof ? TopCd : RackCd;
                    Patch.Inputs.Emplace(Group, Transfer * Spectrum(Group == Roof, Mix) * (Power * Factor));
                }
                Reflectors.Add(MoveTemp(Patch));
                const FString Surface = Info.GetStringField(TEXT("surface"));
                const bool Canopy = Surface == TEXT("canopy");
                Light->SetSpecularScale(Canopy ? 0.f : .18f);
                Light->SetIndirectLightingIntensity(0);
                Light->SetVolumetricScatteringIntensity(0);
                Light->SetAttenuationRadius(100 * Info.GetNumberField(TEXT("radius")));
                const bool Large = Surface == TEXT("floor") || Surface == TEXT("ceiling");
                const bool Tray = Canopy || Surface == TEXT("bed") || Surface == TEXT("underside");
                Light->SetCastShadows((Large && FParse::Param(Cmd, TEXT("FloorOcclusion"))) ||
                                      (Tray && FParse::Param(Cmd, TEXT("BedOcclusion"))));
                Light->SetIntensity(0);
            }
            else
            {
                const int32 Group = Info.GetIntegerField(TEXT("group"));
                if (Group < 0 || Group > Roof) return false;
                const bool Top = Group == Roof;
                const float Power = Top ? TopCd : RackCd;
                Groups[Group].Luminance = DarkLens ? 0.f : Power / Height * (Top ? 1.f : Cover);
                // Match the two illumination radii used in the transport solve.
                bool Outer = FMath::Abs(P.Y) - Half < .14;
                Info.TryGetBoolField(TEXT("outer"), Outer); // Multi-aisle fixtures carry the local side.
                Light->SetAttenuationRadius(Top ? 600 : 100 * (Outer ? Throw : InnerThrow));
                Light->SetShadowBias(.24f);
                Light->SetShadowSlopeBias(.38f);
                Light->ContactShadowLengthInWS = true;
                Light->ContactShadowLength = 2.8f;
                Light->SetCastShadows(AllShadows || Outer || Top);
                Light->SetCastVolumetricShadow(Density > 0);
                // Keep the sensor calibration. Presentation lighting uses linear RGB at the source.
                Light->SetLightColor(Spectrum(Top, Mix), Showcase);
                Light->SetIntensity(0);
                FCircuit::FSource Source{Light, Power * Width, Reduction(Group, P.X)};
                float Span = 0;
                if (!Top && ShoulderScale > 0 && Info.TryGetNumberField(TEXT("shoulder_span"), Span) && Span > 0)
                    Source.Shoulder = ShoulderLight(Owner, P, Width, Height, Span, Spectrum(false, Mix));
                Groups[Group].Sources.Add(Source);
            }
            Light->RegisterComponent();
        }
        UE_LOG(LogFarm, Display, TEXT("%s: count=%d indirect=%d rack=%.2f top=%.2f cd/m"),
               Raster ? TEXT("Deferred strips") : TEXT("Rect lights"), Fixtures.Num(), Bounce, RackCd, TopCd);
        return true;
    };
    if (!Scene.HasField(TEXT("fixtures")) || !Populate(Scene.GetArrayField(TEXT("fixtures")), false))
    {
        UE_LOG(LogFarm, Error, TEXT("Missing fixture table. Regenerate the farm with ue.export."));
        return false;
    }
    if (Raster)
    {
        if (!Prepared)
        {
            FFarmLightingJob Job;
            Job.ThrowMetres = FVector2f(Throw, InnerThrow);
            if (!Job.Sample(GeometryPath))
            {
                UE_LOG(LogFarm, Error, TEXT("Sample lighting: %s"), *Job.Error);
                return false;
            }
            Prepared = MoveTemp(Job.Output);
        }
        if (Prepared->ThrowCm != FVector2f(Throw, InnerThrow) * 100.f) return false;
        for (int32 I = 0; I <= Roof; ++I)
            for (auto& Bay : Prepared->Strips[I].Bays) Bay.Loss = Reduction(I, .01 * Bay.X);
        Raster->Install(Prepared.ToSharedRef(), Spectrum(false, Mix)*RackCd, Spectrum(true, Mix)*TopCd,
                          Shoulder, Density, Throw, InnerThrow, Cover);
    }
    if (UseBounce)
    {
        if (!Bake || !FMath::IsNearlyEqual(Throw, BakedOuter) || !FMath::IsNearlyEqual(InnerThrow, BakedInner) ||
            !Populate(Bake->GetArrayField(TEXT("lights")), true))
        {
            Reflectors.Reset();
            UE_LOG(LogFarm, Warning, TEXT("Bounce data unavailable or radii changed. Using direct light only. Regenerate bounce.json."));
        }
    }
    FString Only, Levels;
    Set(TEXT("All"), 1);
    if (FParse::Value(Cmd, TEXT("Levels="), Levels, false))
    {
        TArray<FString> Values;
        Levels.ParseIntoArray(Values, TEXT("+"), false);
        if (Values.Num() != Roof + 1) return false;
        for (int32 I = 0; I <= Roof; ++I)
            if (!Values[I].IsNumeric() || !Set(Name(I), FCString::Atod(*Values[I]))) return false;
    }
    if (FParse::Value(Cmd, TEXT("Only="), Only))
    {
        Set(TEXT("All"), 0);
        if (!Only.Equals(TEXT("None"), ESearchCase::IgnoreCase) && !Set(Only, 1)) return false;
    }
    return true;
}
