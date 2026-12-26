// Each physical lens owns its own view history and native output.
#pragma once

#include "FarmState.h"
#include "Async/Future.h"

class USceneCaptureComponent2D;
class UTextureRenderTarget2D;
struct FReadout;
struct FFarmLens;

class FOptics
{
public:
    FOptics(AFarmMode* Owner, const FString& Output);
    void Add(bool Down, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body);
    bool Add(const FFarmCamera& Camera, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body);
    void SaveViewport(FViewport* Viewport, int32 Index, double Time);
    bool Expose(const FFarmFrame& Frame, bool Warm, bool Save, TSharedPtr<FReceiver> Peer);
    // Local observation reuses exactly the same projection; it needs no CPU copy until a snapshot.
    UTextureRenderTarget2D* Preview(const FFarmCapture& Capture, bool bCut);
    bool Pump();
    bool Pending() const { return !Jobs.IsEmpty(); }
    bool Backlogged() const;
    void Finish();
    void Release();

private:
    bool Register(const FFarmCamera& Camera, const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body,
                  bool Legacy, bool Down);
    bool Request(const FFarmCapture& Capture, double Time, bool Warm, bool Save,
                 const TSharedPtr<FReceiver>& Peer);
    int32 Capacity() const { return FMath::Max(24, Lenses.Num() * 2); }
    int32 ScreenCapacity = 8;
    AFarmMode* Owner;
    FString Folder;
    struct FDeliveryLog
    {
        FString Rows;
        TFuture<bool> Writing;
        bool Staged = false;
        bool Failed = false;
        bool Flush(const FString& Directory, const TCHAR* Name, bool Final);
    };
    FDeliveryLog Results, CaptureResults;
    bool FlushLogs(bool Final);
    TMap<FString, TSharedPtr<FFarmLens>> Lenses;
    TArray<TSharedPtr<FReadout>> Jobs;
    bool Temporal;
    int32 Dropped = 0;
};
