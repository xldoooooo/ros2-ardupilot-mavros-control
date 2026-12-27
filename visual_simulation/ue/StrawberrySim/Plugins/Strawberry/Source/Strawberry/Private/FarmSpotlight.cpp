// A single light attached to the actual display mesh follows both source
// poses and local preview articulation, without integrating another clock.
#include "FarmSpotlight.h"
#include "FarmExplore.h"
#include "FarmState.h"
#include "Components/SpotLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Scene.h"
#include "HAL/FileManager.h"
#include "UnrealClient.h"

namespace
{
bool SpotNumber(const TCHAR* Cmd, const TCHAR* Key, float& Value)
{
    FString Text;
    if (!FParse::Value(Cmd, Key, Text, false)) return true;
    if (!Text.IsNumeric()) return false;
    Value = FCString::Atof(*Text);
    return FMath::IsFinite(Value);
}

bool SpotTriple(const TCHAR* Cmd, const TCHAR* Key, FVector& Value)
{
    FString Text;
    if (!FParse::Value(Cmd, Key, Text, false)) return true;
    TArray<FString> Fields;
    if (Text.ParseIntoArray(Fields, TEXT("+"), false) != 3) return false;
    for (int32 I = 0; I < 3; ++I)
    {
        if (!Fields[I].IsNumeric()) return false;
        Value[I] = FCString::Atod(*Fields[I]);
        if (!FMath::IsFinite(Value[I])) return false;
    }
    return true;
}
}

bool FFarmSpotlight::Open(const TCHAR* Cmd)
{
    const bool Test = FParse::Param(Cmd, TEXT("SpotCheck"));
    if (Test)
    {
        if (!FParse::Param(Cmd, TEXT("ExploreCheck")) || !FParse::Param(Cmd, TEXT("RenderOffscreen")) ||
            !FParse::Param(Cmd, TEXT("SiteCheck")) || !FParse::Param(Cmd, TEXT("DensityLegacy")) ||
            FParse::Param(Cmd, TEXT("Observe")) || FParse::Param(Cmd, TEXT("ObserveCheck"))) return false;
        Parent = TEXT("gimbal2");
    }
    FParse::Value(Cmd, TEXT("SpotParent="), Parent);
    const bool Body = Parent == TEXT("body");
    const int32 Side = Parent == TEXT("gimbal2") ? 1 : -1;
    // FLU millimetres and degrees like the local assembly screen. The lens
    // looks along +X. Clear the longer 01 nose and the 04 lens barrels.
    FVector Mm = Body ? FVector(105, 0, 58) : FVector(0, 24 * Side, 10);
    FVector Rpy = Body ? FVector::ZeroVector : FVector(0, 0, 90 * Side);
    FVector Rgb(1, .96, .90);
    FString Unit = TEXT("cd");
    FParse::Value(Cmd, TEXT("SpotUnit="), Unit);
    if ((!Body && Parent != TEXT("gimbal") && Parent != TEXT("gimbal2")) ||
        (Unit != TEXT("cd") && Unit != TEXT("lm")) ||
        !SpotTriple(Cmd, TEXT("SpotMM="), Mm) || Mm.GetAbsMax() > 1000 ||
        !SpotTriple(Cmd, TEXT("SpotRPY="), Rpy) || Rpy.GetAbsMax() > 360 ||
        !SpotTriple(Cmd, TEXT("SpotRGB="), Rgb) || Rgb.GetMin() < 0 || Rgb.GetMax() > 1 || Rgb.IsZero() ||
        !SpotNumber(Cmd, TEXT("SpotIntensity="), Intensity) || Intensity <= 0 || Intensity > 100000 ||
        !SpotNumber(Cmd, TEXT("SpotRangeM="), RangeM) || RangeM < .1f || RangeM > 50 ||
        !SpotNumber(Cmd, TEXT("SpotInner="), Inner) || !SpotNumber(Cmd, TEXT("SpotOuter="), Outer) ||
        Inner < 0 || Outer < Inner + .1f || Outer > 88)
    {
        UE_LOG(LogFarm, Error, TEXT("Invalid SpotParent, mount, photometry, half-cone or range"));
        return false;
    }
    bLumens = Unit == TEXT("lm");
    bOn = FParse::Param(Cmd, TEXT("FarmSpot"));
    Colour = FLinearColor(Rgb.X, Rgb.Y, Rgb.Z);
    Local = FTransform(FarmAttitude(FMath::DegreesToRadians(Rpy.X), FMath::DegreesToRadians(Rpy.Y),
                                   FMath::DegreesToRadians(Rpy.Z)), FVector(Mm.X, -Mm.Y, Mm.Z) * .1);

    if (!Test && !FParse::Param(Cmd, TEXT("SpotTrace"))) return true;
    FString Folder;
    if (!FParse::Value(Cmd, TEXT("FarmOutput="), Folder) || Folder.IsEmpty()) return false;
    Trace.Reset(IFileManager::Get().CreateFileWriter(*(Folder / TEXT("spotlight.csv")), FILEWRITE_NoReplaceExisting));
    return Trace && Write(TEXT("qpc,event,frame,t_s,plant_source_s,organs,rpm0,phase0,aircraft,parent,enabled,shadows,mega,ray,")
        TEXT("x_cm,y_cm,z_cm,dx,dy,dz,intensity,unit,inner_deg,outer_deg,range_m,r,g,b\n"));
}

bool FFarmSpotlight::Eye(FVector& Out) const
{
    if (!bOn || !Light.IsValid()) return false;
    Out = Light->GetComponentLocation();
    return true;
}

void FFarmSpotlight::Apply(const FParts& Body, const FString& Aircraft, const FFarmFrame& Frame)
{
    // Older single-camera models use a different gimbal convention. Never
    // silently remap a selected 04 joint to that housing or to the fuselage.
    const bool Fixed = Parent == TEXT("body");
    auto* Mount = Fixed ? Body.FindRef(TEXT("airframe")).Get() :
        Aircraft == TEXT("04") ? Body.FindRef(Parent).Get() : nullptr;
    auto* Beam = Light.Get();
    if (Beam && (!IsValid(Mount) || Beam->GetAttachParent() != Mount))
    {
        Beam->DestroyComponent();
        Light.Reset();
        Beam = nullptr;
    }
    if (IsValid(Mount) && !Beam)
    {
        Beam = NewObject<USpotLightComponent>(Mount->GetOwner());
        Beam->SetMobility(EComponentMobility::Movable);
        Beam->SetupAttachment(Mount);
        Beam->SetRelativeTransform(Local);
        Beam->bUseInverseSquaredFalloff = true;
        Beam->bAllowMegaLights = false;
        Beam->bTransmission = true;
        // Rigid receivers may be cached, but never drop the moving leaf pass.
        Beam->bForceCachedShadowsForMovablePrimitives = true;
        Beam->SetCastShadows(true);
        Beam->SetCastRaytracedShadows(ECastRayTracedShadow::Disabled);
        // The default shadow offset lifts the shadow of the narrow drip line
        // off the tray at close range. Keep a slope term for grazing leaves.
        Beam->SetShadowBias(.2f);
        Beam->SetShadowSlopeBias(.35f);
        Beam->SetAffectGlobalIllumination(false);
        Beam->SetIndirectLightingIntensity(0);
        Beam->SetIntensityUnits(bLumens ? ELightUnits::Lumens : ELightUnits::Candelas);
        Beam->SetIntensity(Intensity);
        Beam->SetLightColor(Colour, true);
        Beam->SetInnerConeAngle(Inner);
        Beam->SetOuterConeAngle(Outer);
        Beam->SetAttenuationRadius(RangeM * 100);
        Beam->SetSourceRadius(.45f);
        // Register with the aircraft during scene setup. The first visible
        // shadow must already sample the moving canopy on an L-key press.
        Beam->SetVisibility(bOn);
        Beam->RegisterComponent();
        Light = Beam;
        UE_LOG(LogFarm, Display, TEXT("Exhibition spotlight on %s/%s: %.2f %s half-angles %.1f/%.1f range %.2f m bias %.2f/%.2f enabled=%d"),
            *Aircraft, *Parent, Intensity, bLumens ? TEXT("lm") : TEXT("cd"), Inner, Outer, RangeM,
            Beam->ShadowBias, Beam->ShadowSlopeBias, int32(bOn));
    }
    if (Beam && Beam->IsVisible() != bOn) Beam->SetVisibility(bOn);
    if (Trace && !Sample(Frame, Aircraft, TEXT("pose")))
        UE_LOG(LogFarm, Error, TEXT("Could not write spotlight trace"));
}

bool FFarmSpotlight::WarmShadow(int32 Remaining)
{
    auto* Beam = Light.Get();
    if (bOn || !Beam) return false;
    // A hidden component submits no shadow pass. Prime the perspective
    // depth shaders during loading, with no diffuse, specular or fog output.
    // Keep the normal shutter settle frames for the final, unlit view.
    if (Remaining == 19)
    {
        Beam->SetDiffuseScale(0);
        Beam->SetSpecularScale(0);
        Beam->SetVolumetricScatteringIntensity(0);
        Beam->SetVisibility(true);
    }
    if (Remaining > 16 || !Beam->IsVisible()) return false;
    Beam->SetVisibility(false);
    Beam->SetDiffuseScale(1);
    Beam->SetSpecularScale(1);
    Beam->SetVolumetricScatteringIntensity(1);
    return true;
}

FString FFarmSpotlight::Toggle(const FParts& Body, const FString& Aircraft, const FFarmFrame& Frame)
{
    bOn = !bOn;
    Apply(Body, Aircraft, Frame);
    if (!Light.IsValid())
    {
        bOn = false;
        return TEXT("该机型不支持所选云台");
    }
    return bOn ? TEXT("L  机载灯已开启") : TEXT("L  机载灯已关闭");
}

bool FFarmSpotlight::Write(const FString& Line)
{
    FTCHARToUTF8 Bytes(*Line);
    Trace->Serialize((void*)Bytes.Get(), Bytes.Length());
    return !Trace->IsError();
}

bool FFarmSpotlight::Sample(const FFarmFrame& Frame, const FString& Aircraft, const TCHAR* Event)
{
    const auto* Beam = Light.Get();
    const bool On = Beam && Beam->IsRegistered() && Beam->IsVisible();
    const FVector P = Beam ? Beam->GetComponentLocation() : FVector::ZeroVector;
    const FVector D = Beam ? Beam->GetDirection() : FVector::ZeroVector;
    return Write(FString::Printf(TEXT("%llu,%s,%d,%.9f,%.9f,%d,%.6f,%.9f,%s,%s,%d,%d,%d,%d,")
        TEXT("%.8f,%.8f,%.8f,%.10f,%.10f,%.10f,%.5f,%s,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f\n"),
        FPlatformTime::Cycles64(), Event, Frame.Index, Frame.Time, Frame.Source, Frame.Count, Frame.RPM.X,
        Frame.Phase.X, *Aircraft, *Parent, int32(On), int32(On && Beam->CastShadows && Beam->CastDynamicShadows),
        int32(On && Beam->bAllowMegaLights), int32(On && Beam->GetCastRaytracedShadow() != ECastRayTracedShadow::Disabled),
        P.X, P.Y, P.Z, D.X, D.Y, D.Z, Intensity, bLumens ? TEXT("lm") : TEXT("cd"), Inner, Outer, RangeM,
        Colour.R, Colour.G, Colour.B));
}

void FFarmSpotlight::Close()
{
    if (auto* Beam = Light.Get()) Beam->DestroyComponent();
    Light.Reset();
    if (Trace && !Trace->Close()) UE_LOG(LogFarm, Error, TEXT("Spotlight trace was not completely saved"));
    Trace.Reset();
}

// Explicit six-metre, offscreen test only. All blade phases, translations
// and canopy samples come from demo. Only the rows marked "joint" or "move"
// pose a display housing independently. No recorded state is ever written.
void FFarmExplore::CheckSpotlight()
{
    if (!bLoaded || Page != EFarmPage::World || Site || Farm.bResearch || Farm.AirframeId != TEXT("04") ||
        Farm.Replay.Num() != 661 || !Spotlight.Trace) return Farm.Stop(false);
    if (FScreenshotRequest::IsScreenshotRequested()) return;
    enum class E { Dark, On, NoShadow, Hold, Full, Mixed, Side };
    struct FShot
    {
        const TCHAR* Label;
        int32 Index;
        E Lighting;
        TOptional<int32> JointDeg = {};
    };
    static const FShot Shots[] = {
        {TEXT("dark"), 0, E::Dark}, {TEXT("lit"), 0, E::On}, {TEXT("no-shadow"), 0, E::NoShadow},
        {TEXT("joint-up"), 0, E::On, 22}, {TEXT("joint-down"), 0, E::On, -22},
        {TEXT("move-a"), 240, E::On, 0}, {TEXT("move-b"), 254, E::On, 0}, {TEXT("move-c"), 267, E::On, 0},
        {TEXT("seek-lit"), 0, E::On}, {TEXT("wind-lit"), 150, E::On}, {TEXT("hold"), 150, E::Hold},
        {TEXT("wind-no-shadow"), 150, E::NoShadow}, {TEXT("wind-dark"), 150, E::Dark},
        {TEXT("full"), 150, E::Full}, {TEXT("mixed"), 150, E::Mixed}, {TEXT("restore-full"), 150, E::Full},
        {TEXT("restore-dark"), 0, E::Dark},
        {TEXT("side-idle"), 0, E::Side}, {TEXT("side-start"), 90, E::Side}, {TEXT("side-bent"), 150, E::Side},
        {TEXT("side-pass"), 267, E::Side}, {TEXT("side-exit"), 290, E::Side}, {TEXT("side-far"), 360, E::Side},
        {TEXT("side-stop"), 480, E::Side}, {TEXT("side-return"), 660, E::Side}, {TEXT("side-seek"), 150, E::Side}
    };
    const bool Fixed = Spotlight.Parent == TEXT("body");
    // Optional moving-canopy comparison. Run the same 60 real source states
    // four times: dark control, dark pulse, all-on control and all-on pulse.
    // Settle only the start of each pass. Use the normal L-key camera cut.
    const bool Pulse = FParse::Param(FCommandLine::Get(), TEXT("SpotPulse"));
    const bool SidePass = FParse::Param(FCommandLine::Get(), TEXT("SpotPass"));
    if (SidePass && Pulse) return Farm.Stop(false);
    constexpr int32 FramesPerPass = 60;
    // Keep both approaches on the same fixed tray camera. Repeat each source
    // pose twice for slow playback, without cutting the intervening history.
    constexpr int32 Fly = 3, Length = 300 - 230 + 1, Slow = Fly + Length + 4;
    const int32 Count = SidePass ? Slow + 2*Length + 1 :
                        Pulse ? 4 * FramesPerPass : int32(UE_ARRAY_COUNT(Shots));
    auto ShotAt = [Pulse, SidePass](int32 I) -> FShot
    {
        if (SidePass)
        {
            static constexpr int32 Before[] = {0, 90, 150};
            static constexpr int32 After[] = {360, 480, 660, 150};
            if (I < Fly) return {TEXT("side-before"), Before[I], E::Side};
            if (I < Fly + Length) return {TEXT("side-fly"), 230 + I - Fly, E::Side};
            if (I < Slow) return {TEXT("side-after"), After[I - Fly - Length], E::Side};
            if (I < Slow + 2*Length) return {TEXT("side-slow"), 230 + (I-Slow)/2, E::Side};
            return {TEXT("side-seek"), 150, E::Side};
        }
        if (!Pulse) return Shots[I];
        const int32 Pass = I / FramesPerPass, Offset = I % FramesPerPass;
        const bool BeamOn = (Pass % 2 == 1) && Offset >= 15 && Offset < 45;
        if (Pass >= 2) return {BeamOn ? TEXT("full-on") : TEXT("full-off"), 120 + Offset, BeamOn ? E::Mixed : E::Full};
        return {BeamOn ? TEXT("dark-on") : TEXT("dark-off"), 120 + Offset, BeamOn ? E::On : E::Dark};
    };
    while (Fixed && CheckStep < Count && ShotAt(CheckStep).JointDeg.IsSet()) ++CheckStep;
    if (CheckStep >= Count)
    {
        for (int32 I = 0; I < Count; ++I)
        {
            if (Fixed && ShotAt(I).JointDeg.IsSet()) continue;
            const FString Name = FString::Printf(TEXT("spot-%02d-%s.png"), I, ShotAt(I).Label);
            if (IFileManager::Get().FileSize(*(Farm.Output / Name)) <= 0) return Farm.Stop(false);
        }
        Spotlight.Trace->Flush();
        if (Spotlight.Trace->IsError()) return Farm.Stop(false);
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, spotlight %s"), *Spotlight.Parent);
        return FinishCheck();
    }
    const FShot Shot = ShotAt(CheckStep);
    const bool SettleView = SidePass ? (CheckStep <= Fly || (CheckStep >= Fly+Length && CheckStep <= Slow) ||
                                        CheckStep == Count-1) : !Pulse || CheckStep % FramesPerPass == 0;
    const int32 Side = Spotlight.Parent == TEXT("gimbal") ? -1 : 1;
    const E Mode = Shot.Lighting;
    const bool On = Mode == E::On || Mode == E::Hold || Mode == E::NoShadow || Mode == E::Mixed;
    auto* Mount = Farm.Body.FindRef(Fixed ? TEXT("airframe") : Spotlight.Parent).Get();
    const auto& Frame = Farm.Replay[Shot.Index];
    if (!Mount) return Farm.Stop(false);
    if (!CheckWait && Mode != E::Hold)
    {
        bPaused = true;
        bHUD = false;
        Farm.Step = Shot.Index;
        ApplyPose();
        if (Farm.bFinished) return;
        if (Shot.JointDeg.IsSet())
        {
            const double Roll = FMath::DegreesToRadians(double(Side * Shot.JointDeg.GetValue()));
            Mount->SetWorldRotation(Frame.Rotation * FarmAttitude(Roll, 0, 0));
        }
        if (Spotlight.bOn != On) Key(EKeys::L);
        if (auto* Beam = Spotlight.Light.Get()) Beam->SetCastShadows(Mode != E::NoShadow);
        const bool All = Mode == E::Full || Mode == E::Mixed;
        if (CheckStep == 0 || Level(0) != float(All)) Act(EFarmAction::LightAll, int32(All));
        if (Mode == E::Side) SetLevel(Side > 0 ? 2 : 8, 1);
        MessageTime = 0;
        Camera = EFarmCamera::Free;
        Farm.View = TEXT("free");
        if (SettleView) Farm.SetLens();
        if (SidePass)
            for (int32 I = 0; I <= FFarmLighting::Roof; ++I)
                if (Level(I) != float(I == (Side > 0 ? 2 : 8))) return Farm.Stop(false);
        if (Pulse)
            for (int32 I = 0; I <= FFarmLighting::Roof; ++I)
                if (Level(I) != float(All)) return Farm.Stop(false);
        // Keep the camera fixed across both the articulated and the flight shots.
        Eye = FVector(585, -26 * Side, 159);
        Look = (FVector(642, -51 * Side, 155) - Eye).Rotation();
        // -SpotTray looks at the rigid third tray, below the flying body.
        // Paired no-shadow captures then isolate the shadow on that receiver.
        if (Mode == E::Side || FParse::Param(FCommandLine::Get(), TEXT("SpotTray")))
        {
            Eye = FVector(636, -24 * Side, 117.5);
            Look = (FVector(636, -56 * Side, 122) - Eye).Rotation();
        }
    }
    if (bHoldVelocity && CheckWait) { Farm.SettleMotion(); bHoldVelocity = false; }
    Observe(0);
    if (Events) Record(TEXT("frame"));
    if (++CheckWait < (SettleView ? 24 : 1)) return;

    const auto* Beam = Spotlight.Light.Get();
    if (Farm.Step != Shot.Index || On != (Beam && Beam->IsVisible()) ||
        (On && (!Beam->IsRegistered() || Beam->GetAttachParent() != Mount || Beam->bAllowMegaLights ||
            Beam->GetCastRaytracedShadow() != ECastRayTracedShadow::Disabled ||
            bool(Beam->CastShadows && Beam->CastDynamicShadows) != (Mode != E::NoShadow) ||
            !Beam->GetComponentTransform().Equals(Spotlight.Local * Mount->GetComponentTransform(), .00001))) ||
        !Spotlight.Sample(Frame, Farm.AirframeId, Shot.Label)) return Farm.Stop(false);
    const FString Name = FString::Printf(TEXT("spot-%02d-%s.png"), CheckStep, Shot.Label);
    FScreenshotRequest::RequestScreenshot(Farm.Output / Name, false, false);
    ++CheckStep;
    CheckWait = 0;
}
