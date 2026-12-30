// Presentation-only site lighting. Open, add all diffusers, then update before drawing.
#pragma once

#include "CoreMinimal.h"

class AActor;
class FJsonObject;
class UCameraComponent;
class UMaterialInstanceDynamic;
struct FFarmMap;
struct FFarmSiteInstance;

// Short edges of the aisle light. Both renderers use the same diffuser
// and opening, independent of the spectrum of the plant lights.
namespace FarmSiteLight
{
constexpr float TopCover = .25f;
constexpr float HoodAngle = 17.f;
constexpr float HoodLengthCm = 15.f;
}

class FFarmSiteLights
{
public:
    FFarmSiteLights();
    ~FFarmSiteLights();

    bool Open(AActor& Owner, const FFarmMap& Map);
    void EnableAdaptiveSampling();
    void Add(const FFarmSiteInstance& Instance, UMaterialInstanceDynamic* Material, const FJsonObject& Part);
    int32 Index(const FFarmSiteInstance& Instance) const;
    bool Attach(TSharedRef<class FFarmRaster> Renderer, TSharedRef<struct FFarmTransfer> Grid);
    bool Valid() const;
    // All downward sources, including the unpowered alternatives of the light pool.
    void VisitEmitters(TFunctionRef<void(FVector, float, float)> Visit) const;
    // World centimetres. Include each active preview so it receives the same lighting as the observer.
    void Update(const FVector& Eye, TConstArrayView<FVector> Others = {});
    void UpdateSampling(const UCameraComponent& Lens);
    bool GuardsTurns() const;
    void ResetTurnHistory();
    void Close();

    // Local circuits: south bottom to top, north bottom to top, then ceiling.
    // Aisle -1 uses maximum heights and skips missing layers. Circuit -1 selects all.
    int32 Count(int32 Aisle) const;
    int32 SouthCount(int32 Aisle) const;
    float Level(int32 Aisle, int32 Circuit) const; // Mean for a multi-circuit selection.
    void Set(int32 Aisle, int32 Circuit, float Value);
    void Reset();

private:
    void SetTurnGuard(bool Turning);
    struct FState;
    TUniquePtr<FState> State;
};
