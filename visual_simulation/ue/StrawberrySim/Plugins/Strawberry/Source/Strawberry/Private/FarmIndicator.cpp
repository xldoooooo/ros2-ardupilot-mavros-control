#include "FarmIndicator.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"

void UFarmIndicator::Mount(UStaticMeshComponent& Body, const FVector& Position, bool Blink, bool Studio)
{
    bBlink = Blink;
    SetupAttachment(&Body);
    SetRelativeLocation(Position);
    SetMobility(EComponentMobility::Movable);
    SetIntensityUnits(ELightUnits::Candelas);
    SetIntensity(Blink ? .14f : .38f);
    SetLightColor(Blink ? FLinearColor(.01f, 1, .04f) : FLinearColor(.008f, .055f, 1));
    SetSourceRadius(.10f);
    SetAttenuationRadius(3.5f); // cm, limited to the adjacent vents, posts and deck
    SetCastShadows(false);
    SetIndirectLightingIntensity(0);
    SetVolumetricScatteringIntensity(0);
    bAllowMegaLights = false;
    // The catalogue calls Refresh before its on-demand capture.
    PrimaryComponentTick.bCanEverTick = !Studio;
    PrimaryComponentTick.bStartWithTickEnabled = !Studio;
    PrimaryComponentTick.TickGroup = TG_PostUpdateWork;
    RegisterComponent();
    Refresh();
}

bool UFarmIndicator::Refresh()
{
    // Same world clock and duty cycle as the lens in Light.ush.
    const auto* Body = GetAttachParent();
    const bool Lit = Body && Body->IsVisible() && !Body->bHiddenInGame &&
        (!bBlink || FMath::Frac(float(GetWorld()->GetRealTimeSeconds())) < .20f);
    if (GetVisibleFlag() == Lit) return false;
    SetVisibility(Lit);
    return true;
}

void UFarmIndicator::TickComponent(float Delta, ELevelTick Type, FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Delta, Type, Tick);
    Refresh();
}
