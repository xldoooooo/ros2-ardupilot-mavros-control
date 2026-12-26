// Resolve editable camera_rig.json for local viewing only. Recorded exposures take
// the separate FarmState path, whose supplied camera poses are already final.
#pragma once

#include "CoreMinimal.h"

class FJsonObject;
struct FFarmFrame;
struct FFarmCapture;

class FFarmLocalRig
{
public:
    // A failed import leaves the last valid assembly intact.
    // A reference marks which supports the editor explicitly changed. Other
    // supports continue to prefer the recorded, final body-relative attitude.
    bool Load(const TSharedPtr<FJsonObject>& Root, FString& Error, const FFarmLocalRig* Reference = nullptr);
    // Optional replay cache. Compute preview joint response once in source order.
    bool Prepare(TConstArrayView<FFarmFrame> Replay, FString& Error);
    // An observer holds a rolling, possibly sparse window. Its array indices
    // are not source frame numbers and never drive the lens histories.
    enum class ESample { Hold, Next, Cut, NewSource };
    static ESample Classify(const FFarmFrame* Last, const FFarmFrame& Frame, bool bObserver);
    bool Observe(const FFarmFrame& Frame, bool bCut, FString& Error);
    // Anchors and optional mount poses are UE world transforms, in centimetres.
    bool Resolve(const FFarmFrame& Frame, const TMap<FString, FTransform>& Anchors,
                 TArray<FFarmCapture>& Captures, FString& Error,
                 TMap<FString, FTransform>* Mounts = nullptr) const;
    bool GetTiming(const FString& Id, double& Fps, int64& PhaseNs) const;
    bool WantsPreview(const FString& Id) const;
    static bool Decode(const TSharedPtr<FJsonObject>& Owner, const FString& Key,
                       bool bOptical, FTransform& Out);
    static bool Check(const FString& PresetFolder, FString& Error);

private:
    struct FAssembly;
    TSharedPtr<const FAssembly> Data;
    TMap<FString,FVector2D> Observed;
    int32 ObservedIndex = INDEX_NONE;
    double ObservedTime = -1;
};
