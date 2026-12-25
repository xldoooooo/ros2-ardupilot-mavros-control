// Data-driven visual observer. No flight, input or production service code.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "FarmMode.generated.h"

class UProceduralMeshComponent;
class ACameraActor;
class FReceiver;
class FOptics;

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
};

UCLASS()
class AFarmMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    AFarmMode();
    virtual void StartPlay() override;
    virtual void Tick(float Delta) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
    bool Import(const FString& Folder);
    bool OpenReplay(const FString& Stem);
    bool Apply(const FFarmFrame& Frame, TArrayView<const uint8> Records);
    void Lighting(float AisleWidth);
    void Record(const FFarmFrame& Frame);
    void Stop(bool Success);

    UPROPERTY()
    TObjectPtr<UTexture2D> Table;
    UPROPERTY()
    TObjectPtr<ACameraActor> Observer;
    UPROPERTY()
    TMap<FString, TObjectPtr<UProceduralMeshComponent>> Body;

    TMap<FString, FVector> Pivots;
    TSharedPtr<FReceiver> Receiver;
    TSharedPtr<FOptics> Optics;
    TArray<FFarmFrame> Replay;
    TArray<uint8> Sparse;
    TArray<FVector4f> Motion;
    FString Farm, Output, View, Metrics;
    TArray<int32> Sequence;
    int32 ReadbackWaitTicks = 0;
    int32 Port = 0, Organs = 0, Warmup = 0, Step = 0, Frames = 0, Start = 0, Stride = 1, Still = 0;
    bool bPaced = false, bFinished = false, bStopping = false, bResearch = false;
    double LastTime = 0, PlaybackStart = 0, CpuMs = 0;
};

DECLARE_LOG_CATEGORY_EXTERN(LogFarm, Log, All);
