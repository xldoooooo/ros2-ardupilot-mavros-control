// Data-driven visual observer. Interactive viewing never controls a vehicle.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "FarmLighting.h"
#include "FarmTiming.h"
#include "RHIResources.h"
#include "FarmMode.generated.h"

class UMaterialInstanceDynamic;
class UMaterialInterface;
class UStaticMesh;
class UStaticMeshComponent;
class ACameraActor;
class FReceiver;
struct FFarmRig;
class FOptics;
class FFarmLodTrace;
class FFarmExplore;
class FFarmTwin;

// Frozen physical output. Intrinsics refer to OpenCV pixel centres at the output size.
struct FFarmCamera
{
    FString Id, OutputMode;
    int32 Width = 0, Height = 0, Quality = 92;
    double Fx = 0, Fy = 0, Cx = 0, Cy = 0;
    TArray<double> D;
    // Nominal 1/120 s, unity gain, daylight. Zero aperture disables depth of field.
    double ExposureUs = 8333.333, Gain = 1, WhiteBalanceK = 6500, Aperture = 0, FocusM = 1;
    double ReferenceEV = -8.65; // Native manual exposure bias at nominal shutter and gain.
    // Frozen encoder settings. A zero rate leaves the original JPEG path unchanged.
    int32 VideoFps = 0, VideoBitrate = 0;
    bool bNavigation = false;
};

// A readback job owns this identity and pose even after the next state arrives.
struct FFarmCapture
{
    FFarmCamera Camera;
    FString SessionId, RigHash;
    int64 Seq = 0, ExposureNs = 0;
    int32 Frame = 0;
    FVector Position = FVector::ZeroVector; // UE world centimetres, optical centre.
    FQuat Rotation = FQuat::Identity; // UE forward X, up Z. All joints already applied.
    bool bGpuVideo = false, bRecord = false, bFirst = false, bGray = false, bJpeg = true;
};

struct FFarmFrame
{
    int32 Index = 0;
    double Time = 0, Source = 0;
    FVector Position = FVector(634, -8.3, 163.5);
    FQuat Rotation = FQuat::Identity;
    FQuat Gimbal = FQuat::Identity;
    FVector4d RPM = FVector4d(0, 0, 0, 0);
    FVector4d Phase = FVector4d(0, 0, 0, 0);
    int32 Offset = 0, Count = 0;
    FString Sensor;
    FString LayoutHash, SessionId, SourceKind, LayoutId, RigHash;
    int32 LayoutRevision = 0;
    TArray<FString> CameraIds;
    TMap<FString, FQuat> Gimbals;
    bool bPaused = false;
    double PlaybackSpeed = 1;
    bool bMulti = false;
    TArray<FFarmCapture> Captures;
};

UCLASS()
class AFarmMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    AFarmMode();
    FFarmLighting Lighting;
    void ResetViewHistory();
    virtual void StartPlay() override;
    virtual void Tick(float Delta) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
    friend class FFarmExplore;
    friend class FFarmTwin;
    friend class FFarmTour;
    friend class FFarmSite;
    friend class FFarmRigPreview;
    TSharedPtr<FFarmExplore> Explore;
    TSharedPtr<FFarmTwin> Twin;
    void InitializeScene();
    void WarmupStep();
    void PositionObserver(const FFarmFrame& Frame);
    void SubmitSampleShadows(TConstArrayView<FVector> Cameras = {});
    bool bSampleShadowsReady = false;
    void SettleMotion();
    TOptional<int32> SavedBuildBudget;
    bool Import(const FString& Folder);
    bool InstallAirframe(const FString& Folder, UMaterialInterface* Skin, const FString& Model = TEXT("01"));
    bool SelectAirframe(const FString& Model);
    FString AircraftFolder;
    FString AirframeId = TEXT("01");
    bool OpenReplay(const FString& Stem);
    bool Apply(const FFarmFrame& Frame, TArrayView<const uint8> Records);
    bool ApplyBody(const FFarmFrame& Frame);
    void Shutter(const FFarmFrame& Frame);
    void SetLens();
    FFarmTiming Timing;
    void Record(const FFarmFrame& Frame);
    void Stop(bool Success);

    UPROPERTY()
    TObjectPtr<UTexture2D> Table;
    UPROPERTY()
    TObjectPtr<UTexture2D> Previous;
    UPROPERTY()
    TMap<FString, TObjectPtr<UStaticMesh>> Discs;
    UPROPERTY()
    TMap<FString, TObjectPtr<UStaticMesh>> Blades;
    UPROPERTY()
    TObjectPtr<ACameraActor> Observer;
    UPROPERTY()
    TMap<FString, TObjectPtr<UStaticMeshComponent>> Body;

    TMap<FString, FVector> Pivots;
    FString LayoutHash;
    TSharedPtr<FFarmRig> CameraRig;
    TSharedPtr<FReceiver> Receiver;
    TSharedPtr<FOptics> Optics;
    TSharedPtr<FOptics> ViewportWriter;
    FGPUFenceRHIRef PreviousViewport;
    bool bQueuePair = false;
    bool bRepeatPose = false;
    int32 StaticWarmup = 0;
    int32 PendingShot = INDEX_NONE;
    double PendingTime = 0;
    bool bVerifyReadback = false;
    void CaptureObserver(FViewport* Viewport);
    TSharedPtr<FFarmLodTrace, ESPMode::ThreadSafe> LodTrace;
    TArray<FFarmFrame> Replay;
    TArray<uint8> Sparse;
    TArray<FVector4f> Motion;
    // Every joint belongs to one small canopy patch. At zero displacement its
    // original triangle acceleration structure is exact and can be shared.
    struct FWindPatch
    {
        UStaticMeshComponent* Mesh;
        int32 ActiveThrough = -1;
        bool Deformed = false;
    };
    TArray<FWindPatch> WindPatches;
    TArray<int32> OrganPatch;
    FString Farm, Output, View, Metrics;
    TArray<FString> Shots;
    int32 Settle = 0, Hold = 0;
    bool bSample = false, bShowcase = false, bLightTest = false;
    int32 Rewarm = 0;
    bool bPriming = false;
    float ShutterSeconds = 1.f / 120.f; // Half of a 60 Hz frame.
    double Exposure = -8.65;
    int32 LastIndex = INDEX_NONE;
    FString LastCaptureSession;
    double LastCaptureTime = 0; // Source time, independent of the renderer's wall clock.
    TArray<int32> Sequence;
    int32 ReadbackWaitTicks = 0;
    int32 Port = 0, Organs = 0, Warmup = 0, Step = 0, Frames = 0, Start = 0, Stride = 1, Still = 0;
    bool bPaced = false, bFinished = false, bStopping = false, bResearch = false;
    double LastTime = 0, PlaybackStart = 0, CpuMs = 0;
};

DECLARE_LOG_CATEGORY_EXTERN(LogFarm, Log, All);
