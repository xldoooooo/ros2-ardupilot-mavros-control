// Build only the rigid structures in the editor. Plants keep their UV1/lever binding.
#include "FarmNanite.h"
#if WITH_EDITOR
#include "Engine/StaticMesh.h"
#include "MeshDescription.h"
#include "ProceduralMeshComponent.h"
#include "FarmMesh.h"
#include "StaticMeshCompiler.h"

UStaticMesh* BuildRackMesh(const FProcMeshSection& Section, UMaterialInterface* Material)
{
    FMeshDescription Desc;
    DescribeFarmMesh(Section, Desc);
    UStaticMesh* Mesh = NewObject<UStaticMesh>(GetTransientPackage(), NAME_None, RF_Transient);
    Mesh->GetStaticMaterials().Add(FStaticMaterial(Material, TEXT("Surface"), TEXT("Surface")));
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
    if (!Mesh->BuildFromMeshDescriptions({&Desc}, Params)) return nullptr;
    FStaticMeshCompilingManager::Get().FinishCompilation({Mesh});
    return Mesh->HasValidNaniteData() ? Mesh : nullptr;
}
#endif
