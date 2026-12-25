// A product view rendered only while the camera changes. Stand lights have
// a short throw and the scene capture sees only the detached aircraft.
#include "FarmTurntable.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Materials/Material.h"

namespace
{
const FVector StandCenter(0, 5000, 200); // Outside the sample; no light reaches the bay.
}

bool FFarmTurntable::Open(UWorld& World, const FString& Folder, const FString& Model)
{
    auto* Actor = World.SpawnActor<AActor>();
    if (!Actor) return false;
    Stand = Actor;
    if (!LoadModel(*Actor, Folder, Model, StandCenter))
    {
        Close();
        return false;
    }
    auto Source = [&](FVector Pos, float Power, FLinearColor Color)
    {
        auto* Lamp = NewObject<URectLightComponent>(Actor);
        Lamp->SetWorldLocationAndRotation(StandCenter+Pos, (-Pos).Rotation());
        Lamp->SetIntensityUnits(ELightUnits::Candelas);
        Lamp->SetIntensity(Power);
        Lamp->SetSourceWidth(98);
        Lamp->SetSourceHeight(50);
        Lamp->SetAttenuationRadius(290);
        Lamp->SetLightColor(Color);
        Lamp->SetCastShadows(false);
        Lamp->RegisterComponent();
    };
    Source({118,-65,90}, 940, {1,.93f,.85f});
    Source({-25,105,47}, 435, {.78f,.88f,1});
    Source({-117,-61,32}, 880, {.72f,.83f,1});
    Source({8,-10,-107}, 175, {.88f,.90f,1});
    // A low strip light is reflected by the vertical sensor windows.
    Source({117,-108,-55}, 43, {.82f,.91f,1});

    Capture = NewObject<USceneCaptureComponent2D>(Actor);
    Capture->bCaptureEveryFrame = false;
    Capture->bCaptureOnMovement = false;
    // A view state is needed for manual exposure on on-demand scene captures.
    Capture->bAlwaysPersistRenderingState = true;
    Capture->bUseRayTracingIfEnabled = false;
    Capture->CaptureSource = SCS_FinalColorLDR;
    Capture->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList;
    Capture->ShowOnlyActorComponents(Actor);
    Capture->FOVAngle = 42;
    Capture->MaxViewDistanceOverride = 300;
    Capture->SetShowFlagSettings({
        {TEXT("Translucency"),true}, {TEXT("SeparateTranslucency"),true},
        {TEXT("MotionBlur"),false}, {TEXT("DepthOfField"),false}, {TEXT("TemporalAA"),false},
        {TEXT("Fog"),false}, {TEXT("Bloom"),false}, {TEXT("SkyAtmosphere"),false}
    });
    auto& Post = Capture->PostProcessSettings;
    Post.bOverride_AutoExposureMethod = true;
    Post.AutoExposureMethod = AEM_Manual;
    Post.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
    Post.AutoExposureApplyPhysicalCameraExposure = false;
    Post.bOverride_AutoExposureBias = true;
    Post.AutoExposureBias = -9.f;
    Post.bOverride_bMegaLights = true;
    Post.bMegaLights = false;
    Post.bOverride_DynamicGlobalIlluminationMethod = true;
    Post.DynamicGlobalIlluminationMethod = EDynamicGlobalIlluminationMethod::None;
    Post.bOverride_ReflectionMethod = true;
    Post.ReflectionMethod = EReflectionMethod::None;
    Capture->PostProcessBlendWeight = 1;
    auto* Image = NewObject<UTextureRenderTarget2D>(Capture);
    Image->InitCustomFormat(1680, 990, PF_B8G8R8A8, false);
    Image->UpdateResourceImmediate(true);
    Capture->TextureTarget = Image;
    Capture->RegisterComponent();
    Brush.DrawAs = ESlateBrushDrawType::Image;
    Brush.SetResourceObject(Image);
    Brush.SetImageSize(FVector2f(1680,990));
    Reset();
    return true;
}

void FFarmTurntable::Close()
{
    Brush.SetResourceObject(nullptr);
    if (Stand.IsValid()) Stand->Destroy();
    Stand.Reset();
    Capture = nullptr;
    Backdrop = nullptr;
}

void FFarmTurntable::Reset()
{
    Azimuth = 32;
    Elevation = 31;
    Distance = 139;
    bAuto = false;
    Dirty = 10;
}

void FFarmTurntable::Update(float Delta)
{
    if (!Stand.IsValid()) return;
    if (bAuto)
    {
        Azimuth = FRotator::NormalizeAxis(Azimuth + Delta * 16);
        Dirty = FMath::Max(Dirty,1);
    }
    if (!Dirty) return;
    // Keep the last redraw pending while first-use shaders or PSOs compile.
    // Otherwise a missing translucent section can persist until the next drag.
    if (Dirty == 1 && !bAuto)
    {
        TInlineComponentArray<UStaticMeshComponent*> Parts(Stand.Get());
        for (const auto* Part : Parts)
        {
            if (Part->IsPSOPrecaching()) return;
#if WITH_EDITOR
            for (auto* Material : Part->GetMaterials())
                if (Material && Material->GetMaterial()->IsCompiling()) return;
#endif
        }
    }
    --Dirty;
    const FVector Ray = FRotator(Elevation, Azimuth, 0).Vector();
    Backdrop->SetWorldLocationAndRotation(StandCenter - Ray * 66, Ray.Rotation());
    Capture->SetWorldLocationAndRotation(StandCenter + Ray * Distance, (-Ray).Rotation());
    Capture->CaptureScene();
}

void FFarmTurntable::Rotate(float DX, float DY)
{
    bAuto = false;
    Azimuth = FRotator::NormalizeAxis(Azimuth - DX * .35f);
    Elevation = FMath::Clamp(Elevation + DY * .35f,-86.f,86.f);
    Dirty = FMath::Max(Dirty,1);
}

void FFarmTurntable::Zoom(float Ticks)
{
    Distance = FMath::Clamp(Distance * FMath::Pow(.9f,Ticks),52.f,210.f);
    Dirty = FMath::Max(Dirty,1);
}
