// Editor-only builds. Keep all four UV channels on the fallback mesh.
#include "FarmNanite.h"
#if WITH_EDITOR
#include "Engine/StaticMesh.h"
#include "MeshDescription.h"
#include "ProceduralMeshComponent.h"
#include "FarmMesh.h"
#include "StaticMeshCompiler.h"

UStaticMesh* BuildFarmNanite(const FProcMeshSection& Section, UMaterialInterface* Material,
                             UMaterialInterface* Fruit)
{
    FMeshDescription Desc;
    DescribeFarmMesh(Section, Desc, Fruit ? 4 : INDEX_NONE);
    UStaticMesh* Mesh = NewObject<UStaticMesh>(GetTransientPackage(), NAME_None, RF_Transient);
    Mesh->GetStaticMaterials().Add(FStaticMaterial(Material, TEXT("Surface"), TEXT("Surface")));
    if (Fruit) Mesh->GetStaticMaterials().Add(FStaticMaterial(Fruit, TEXT("Layer"), TEXT("Layer")));
    auto& Settings = Mesh->GetNaniteSettings();
    Settings.bEnabled = true;
    // UV1 and UV3 contain circuit and surface indices. Blending them changes the material.
    Settings.bLerpUVs = false;
    Settings.PositionPrecision = 6; // 0.156 mm steps preserve the rolled rack edges.
    // Ray-traced shadows must see the same cables and pipe couplings as the raster pass.
    Settings.FallbackTarget = ENaniteFallbackTarget::PercentTriangles;
    Settings.FallbackPercentTriangles = 1.f;
    UStaticMesh::FBuildMeshDescriptionsParams Params;
    Params.bMarkPackageDirty = false;
    Params.bUseHashAsGuid = true;
    Params.PerLODOverrides.AddDefaulted_GetRef().bUseFullPrecisionUVs = true;
    if (!Mesh->BuildFromMeshDescriptions({&Desc}, Params)) return nullptr;
    FStaticMeshCompilingManager::Get().FinishCompilation({Mesh});
    return Mesh->HasValidNaniteData() ? Mesh : nullptr;
}
#endif
