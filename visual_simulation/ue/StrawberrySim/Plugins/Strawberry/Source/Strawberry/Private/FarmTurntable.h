// A transient, independently lit preview of the selected aircraft.
// No preview actor or capture remains registered once the page closes.
#pragma once

#include "CoreMinimal.h"
#include "Styling/SlateBrush.h"

class AActor;
class USceneCaptureComponent2D;
class UStaticMeshComponent;
class UMaterialInterface;
class UFarmIndicator;
struct FProcMeshSection;

class FFarmTurntable
{
public:
    bool Open(UWorld& World, const FString& Folder, const FString& Model, UMaterialInterface* LoadedSkin = nullptr);
    void Close();
    void Update(float Delta);
    void Rotate(float DX, float DY);
    void Zoom(float Ticks);
    void Reset();
    const FSlateBrush* Image() const { return Stand.IsValid() ? &Brush : nullptr; }
    bool Pending() const { return Dirty > 0; }

    // The editor works in aircraft-local UE centimetres. Keep its rays in
    // agreement with the very same view and parts used to draw the stand.
    bool Project(const FVector& Point, FVector2f& UV) const;
    bool Unproject(const FVector2f& UV, FVector& Eye, FVector& Direction) const;
    void CacheTriangles(const FString& Part, const FProcMeshSection& Section);
    void PosePart(const FString& Part, const FTransform& Pose);
    bool Trace(const FVector& From, const FVector& To, FVector& Hit, FString& Name,
               const FString& Ignore = FString()) const;
    bool Intersects(const FVector& Centre, double Radius, FString& Name, const FString& Ignore) const;

    float Azimuth = 0, Elevation = 0, Distance = 0;
    bool bAuto = false;

private:
    bool LoadModel(AActor& Owner, const FString& Folder, const FString& Model, const FVector& Center,
                   UMaterialInterface* Skin);
    TWeakObjectPtr<AActor> Stand;
    USceneCaptureComponent2D* Capture = nullptr;
    UStaticMeshComponent* Backdrop = nullptr;
    FSlateBrush Brush;
    struct FStudioMesh
    {
        static constexpr int32 Chunk = 3 * 96;
        TArray<FVector3f> Vertices;
        TArray<uint32> Indices;
        TArray<FBox> Bounds;
    };
    TMap<FString, UStaticMeshComponent*> PartMap;
    TMap<FString, FStudioMesh> Shapes;
    TWeakObjectPtr<UFarmIndicator> Beacon;
    int32 Dirty = 0;
};
