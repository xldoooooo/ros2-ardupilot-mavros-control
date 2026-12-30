// Runtime meshes retain all four UV sets. Cameras select the plant LOD independently.
#pragma once

#include "CoreMinimal.h"
#include "SceneViewExtension.h"

class UStaticMesh;
class UStaticMeshComponent;
class UMaterialInterface;
struct FProcMeshSection;
struct FMeshDescription;

constexpr float FarmBoundsScale = 1.20f; // Include the swept leaf tips in culling and LOD calculations.

void DescribeFarmMesh(const FProcMeshSection& Section, FMeshDescription& Mesh, int32 SecondKind = INDEX_NONE);
UStaticMesh* BuildFarmMesh(const TArray<const FProcMeshSection*>& Levels, UMaterialInterface* Surface,
                           int32 SecondKind = INDEX_NONE, UMaterialInterface* Layer = nullptr);
int32 BuildFarmCards(UStaticMesh* Mesh, bool FillEmpty = false);

// Optional view diagnostics. Query the engine's screen-size selector before culling.
class FFarmLodTrace : public FSceneViewExtensionBase
{
public:
    explicit FFarmLodTrace(const FAutoRegister& Token) : FSceneViewExtensionBase(Token) {}
    void Add(const FString& Name, UStaticMeshComponent* Component);
    virtual void SetupView(FSceneViewFamily& Family, FSceneView& View) override;
    int32 Frame = INDEX_NONE;
    FString Rows = TEXT("frame,view,eye_x_cm,eye_y_cm,eye_z_cm,m00,m11,lod_factor");

private:
    TArray<TWeakObjectPtr<UStaticMeshComponent>> Patches;
};
