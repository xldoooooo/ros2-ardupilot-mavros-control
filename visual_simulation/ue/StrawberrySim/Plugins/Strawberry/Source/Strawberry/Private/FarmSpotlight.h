// Local exhibition light. No camera, exposure or source protocol state.
#pragma once

#include "CoreMinimal.h"

class USpotLightComponent;
class UStaticMeshComponent;
struct FFarmFrame;

class FFarmSpotlight
{
    using FParts = TMap<FString, TObjectPtr<UStaticMeshComponent>>;
public:
    bool Open(const TCHAR* Cmd);
    bool Active() const { return bOn || Trace.IsValid(); }
    bool Eye(FVector& Out) const;
    void Apply(const FParts& Body, const FString& Aircraft, const FFarmFrame& Frame);
    bool WarmShadow(int32 Remaining);
    FString Toggle(const FParts& Body, const FString& Aircraft, const FFarmFrame& Frame);
    void Close();

private:
    friend class FFarmExplore;
    FString Parent = TEXT("body");
    FTransform Local;
    FLinearColor Colour;
    float Intensity = 130, Inner = 11, Outer = 27, RangeM = 2;
    bool bLumens = false, bOn = false;
    TWeakObjectPtr<USpotLightComponent> Light;
    TUniquePtr<FArchive> Trace;

    bool Write(const FString& Line);
    bool Sample(const FFarmFrame& Frame, const FString& Aircraft, const TCHAR* Event);
};
