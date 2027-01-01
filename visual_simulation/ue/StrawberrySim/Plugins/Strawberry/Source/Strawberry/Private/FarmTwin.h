// Read-only station viewer. Every packet describes a complete display state.
// Scene, vehicle and camera identities are bound before changing the view.
#pragma once

#include "FarmMode.h"
#include "Async/Future.h"

class FJsonObject;
class SWidget;

class FFarmTwin
{
public:
    explicit FFarmTwin(AFarmMode& Owner) : Farm(Owner) {}
    bool Configure(const TCHAR* Cmd);
    bool IsSketch() const { return !Sketch.IsEmpty(); }
    int32 ViewportRate() const { return Rate; }
    bool BindScene(const FString& Folder, const TSharedPtr<FJsonObject>& Scene, const TArray64<uint8>& Data);
    static bool VerifyAircraft(const FJsonObject& Scene, FArchive& File, bool Original);
    void BindPart(const FString& Name, UStaticMeshComponent* Part);
    bool Open(APlayerController* Player);
    void Tick(float Delta);
    void Rendered(FIntPoint Size);
    void Close();

private:
    friend class SFarmTwinOverlay;
    struct FLens
    {
        FVector Eye;
        FQuat Rotation;
        float Fov;
    };
    struct FCylinder
    {
        FVector Center;
        double Radius, Height;
    };
    struct FSample
    {
        FFarmFrame Frame;
        bool bValid = false, bCaptureBusy = false;
        FString Mode, Status, View, Segment, Aircraft, Autopilot;
        TOptional<bool> Armed;
        int64 ViewRequest = 0;
        double Age = -1, Ground = 0;
        int64 SentNs = 0, ArrivalNs = 0, SourceFrame = -1;
        TOptional<FVector> Velocity;
        FIntPoint Progress = FIntPoint::ZeroValue;
        TArray<FString> Layers;
        TArray<FVector> Route, Trace, Reference, Path, Targets, Cloud;
        TArray<FVector4d> Tags;
        TArray<FBox> Boxes, Moving;
        TArray<FCylinder> Obstacles;
        TMap<FString, FLens> Lenses;
        bool Read(const FJsonObject& Object);
    };

    AFarmMode& Farm;
    APlayerController* Controller = nullptr;
    FString Sketch, Model, BodyRoot, LegacyHash, Error;
    TSharedPtr<FJsonObject> Geometry;
    TWeakObjectPtr<UStaticMeshComponent> Roof;
    FBox Room = FBox(ForceInit);
    TSharedPtr<SWidget> Overlay;
    TSharedPtr<FReceiver> Link;
    TFuture<TSharedPtr<FReceiver>> Pending;
    FSample Sample;
    bool bRemote = false, bStale = true, bSettle = false, bCheck = false, bShots = false, bCounter = false;
    bool bShared = false;
    int32 Rate = 35, NormalRate = 35; // Local viewport cap. No effect on research exposures.
    double LostAt = 0;
    double LastArrival = 0, Retry = 0, LastReport = 0, LastRate = 0, Fps = 0, Delay = -1;
    int32 Received = 0, RenderCount = 0, LastCount = 0;
    FIntPoint Viewport = FIntPoint::ZeroValue;
    FString Rows;
    TSet<FString> Pictures;
    FString ShotKey;
    double ShotStart = 0;

    FString View;
    FVector Eye = FVector::ZeroVector, Motion = FVector::ZeroVector;
    FRotator Look = FRotator::ZeroRotator;
    float Speed = 1.2f, Fov = 78;
    bool bHud = true;
    bool Valid() const { return !bStale && Sample.bValid; }
    bool Visible() const { return !bStale && (Sample.bValid || Sample.Frame.SourceKind == TEXT("edit")); }
    const FString& SiteName() const { return Farm.Farm; }
    const TCHAR* Validate(const FJsonObject& Header, FSample& Next, const TArray<uint8>& Data);
    void Disconnect(const FString& Reason);
    void Poll(double Now);
    void Report(double Now);
    bool BuildSketch(const FSample& First);
    void AttachOverlay();
    void Observe(float Dt);
};
