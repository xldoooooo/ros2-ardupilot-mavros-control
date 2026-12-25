// Each physical lens owns its own view state and native render target.
#pragma once

#include "FarmState.h"

class USceneCaptureComponent2D;
struct FReadout;

class FOptics
{
public:
    FOptics(AFarmMode* Owner, const FString& Output);
    void Add(bool Down, const TMap<FString, TObjectPtr<UProceduralMeshComponent>>& Body);
    bool Expose(const FFarmFrame& Frame, bool Warm, bool Save, TSharedPtr<FReceiver> Peer);
    bool Pump();
    bool Pending() const { return !Jobs.IsEmpty(); }
    bool Backlogged() const { return Jobs.Num() + Lenses.Num() > Capacity; }
    void Finish();

private:
    // Each staging texture holds ~9 MB. Reserve all requested lenses together.
    static constexpr int32 Capacity = 24;
    AFarmMode* Owner;
    FString Folder, Results;
    TMap<FString, USceneCaptureComponent2D*> Lenses;
    TArray<TSharedPtr<FReadout>> Jobs;
    TMap<FString, double> Previous;
    bool Temporal;
    int32 Dropped = 0;
};
