// Each physical lens owns its own view state and native render target.
#pragma once

#include "FarmState.h"

class USceneCaptureComponent2D;
struct FReadout;

class FOptics
{
public:
    FOptics(AFarmMode* Owner, const FString& Output);
    void Add(bool Down, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body);
    void SaveViewport(FViewport* Viewport, int32 Index, double Time);
    bool Expose(const FFarmFrame& Frame, bool Warm, bool Save, TSharedPtr<FReceiver> Peer);
    bool Pump();
    bool Pending() const { return !Jobs.IsEmpty(); }
    bool Backlogged() const { return Lenses.IsEmpty() ? Jobs.Num() >= ScreenCapacity : Jobs.Num() + Lenses.Num() > Capacity; }
    void Finish();

private:
    // Separate rings for physical cameras and lossless observer exports.
    static constexpr int32 Capacity = 24;
    int32 ScreenCapacity = 8;
    AFarmMode* Owner;
    FString Folder, Results;
    TMap<FString, USceneCaptureComponent2D*> Lenses;
    TArray<TSharedPtr<FReadout>> Jobs;
    TMap<FString, double> Previous;
    bool Temporal;
    int32 Dropped = 0;
};
