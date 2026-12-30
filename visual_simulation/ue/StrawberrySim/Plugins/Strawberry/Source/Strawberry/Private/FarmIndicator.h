#pragma once

#include "CoreMinimal.h"
#include "Components/PointLightComponent.h"
#include "FarmIndicator.generated.h"

class UStaticMeshComponent;

// A short-range light attached to a status lens on the display airframe.
UCLASS(Transient)
class UFarmIndicator : public UPointLightComponent
{
    GENERATED_BODY()
public:
    void Mount(UStaticMeshComponent& Body, const FVector& Position, bool Blink, bool Studio);
    bool Refresh();

private:
    virtual void TickComponent(float Delta, ELevelTick Type, FActorComponentTickFunction* Tick) override;
    bool bBlink = false;
};
