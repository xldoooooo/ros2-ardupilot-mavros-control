// The local viewer owns the lifetime of a single configurable farm.
#pragma once

#include "FarmAmbient.h"
#include "FarmMap.h"
#include "FarmSiteLights.h"
#include "FarmWalk.h"

class FFarmRecording;
class AFarmMode;
class AActor;
class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;

class FFarmSite
{
public:
    bool Prepare(const FString& Data, const FString& File, FString& Error);
    bool Import(AFarmMode& Owner);
    void Close();
    void Configure(int32 Lod);
    void ResetCropHistory() { CropEyes.Reset(); CropStep = INDEX_NONE; }
    void Update(AFarmMode& Owner, const FVector& Eye, TConstArrayView<FVector> Cameras);
    TMap<FString,FTransform> Anchors() const;
    FFarmMap Map;
    FFarmWalk Walk;
    FFarmSiteLights Lights;
    TSharedPtr<struct FFarmTransfer> LightingData;
    double Time = 0;
    bool bRecorded = false, bExternal = false;
    FString Aisle, Field, Path, DataRoot, Status;
    TSharedPtr<FJsonObject> Scene;
    TSharedPtr<FFarmRecording> Recording;

private:
    bool Airframe(AFarmMode& Owner, UMaterialInterface* Skin);
    bool Build(AFarmMode& Owner, FString& Error);
    FFarmAmbient Ambient;
    TSharedPtr<class FFarmRaster> Raster;
    TSharedPtr<class FFarmOcclusion> Occlusion;
    TSharedPtr<class FFarmPlateGrid> PlateGrid;
    TWeakObjectPtr<AActor> StaticRoot;
    // A ray tracing instance selects one mesh LOD for an entire ISM. Keep
    // each patch in exactly one single-LOD batch for every camera.
    struct FCrop
    {
        struct FPatch
        {
            FTransform Placement;
            FVector Center;
            float Radius, Base;
            FVector2f Tone;
            int32 Circuit = INDEX_NONE;
            int32 Level = INDEX_NONE, Slot = INDEX_NONE, Batch = INDEX_NONE;
            bool bDeformed = false, bTraceMotion = false;
            uint8 MovingFrames = 0;
        };
        struct FBatch
        {
            TWeakObjectPtr<UInstancedStaticMeshComponent> Component;
            // Optional RT-only copy of the resting far batch. Same slots and fruit data.
            TWeakObjectPtr<UInstancedStaticMeshComponent> RayProxy;
            TArray<int32> Members, Arriving;
            int32 Model = INDEX_NONE;
            bool bTraceMotion = false;
        };
        TArray<FPatch> Patches;
        // Cooked meshes have no per-site motion textures of their own.
        TStrongObjectPtr<UMaterialInterface> MovingLeaves, MovingFruit;
        TStrongObjectPtr<UStaticMesh> ShadowMesh;
        bool bStrawberry = false;
        int32 JointCount = 0;
        TArray<FVector2f> JointLimits;
        TArray<FBatch> Levels; // Four model slots, then independent raster-only and RT motion pages.
        void AddLevel(int32 Level, AActor& Owner, UStaticMesh* Mesh, UMaterialInterface* Skin,
                      UMaterialInterface* Fruit, bool Rest, bool Recorded,
                      UStaticMesh* RayMesh = nullptr, bool TraceShadows = false);
        int32 MotionBatch(int32 Level, int32 Capacity, bool RayTracing);
    };
    struct FDeferredCrops;
    TSharedPtr<FDeferredCrops> DeferredCrops;
    FString CropAuditPath, CropAudit;
    struct FMotionPass;
    TSharedPtr<FMotionPass> TraceMotion;
    bool UpdateCrops(const FVector& Eye, TConstArrayView<FVector> Cameras, float Projection, bool Cut,
                     TConstArrayView<FVector4f> Motion, bool NewFrame);
    TArray<FCrop> Crops;
    TArray<float> CropJoints;
    bool IsDeformed(float Base, int32 Count, TConstArrayView<FVector4f> Motion) const;
    bool bRestBatches = false, bFullCasters = false, bFarDetail = false, bHardwareCrops = false;
    TArray<FVector,TInlineAllocator<5>> CropEyes;
    int32 ForcedCropLevel = 0, CropStep = INDEX_NONE;
    float CropProjection = 0;
};
