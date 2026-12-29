// Exhibition-only meshes. Keep all four UV channels on the moving fallback.
#include "FarmNanite.h"
#include "Engine/StaticMesh.h"
#include "FarmProfile.h"
#include "Hash/Blake3.h"
#include "Materials/MaterialInterface.h"
#include "Misc/PackageName.h"
#include "ProceduralMeshComponent.h"
#if WITH_EDITOR
#include "FarmMesh.h"
#include "MeshDescription.h"
#include "StaticMeshCompiler.h"
#include "UObject/SavePackage.h"

static UStaticMesh* BuildNaniteMesh(const FProcMeshSection& Section, UMaterialInterface* Material,
                                     UMaterialInterface* Fruit, bool Plant, const FString& Asset = {})
{
    FMeshDescription Desc;
    DescribeFarmMesh(Section, Desc, Fruit ? 4 : INDEX_NONE);
    UPackage* Package = Asset.IsEmpty() ? nullptr : CreatePackage(*(TEXT("/Game/Farm/PlantCache/") + Asset));
    UStaticMesh* Mesh = Package ? NewObject<UStaticMesh>(Package, *Asset, RF_Public | RF_Standalone)
                                : NewObject<UStaticMesh>(GetTransientPackage(), NAME_None, RF_Transient);
    if (Plant)
    {
        // UV1.x addresses the joint table. The editor's generated lightmap
        // would overwrite it. Preserve the authored shell normals as well.
        Mesh->SetNumSourceModels(1);
        auto& Build = Mesh->GetSourceModel(0).BuildSettings;
        Build.bGenerateLightmapUVs = false;
        Build.bRecomputeNormals = false;
        Build.bRecomputeTangents = false;
        // Like the runtime crop meshes, these instances use full hit geometry.
        // Extra surface cache cards are recaptured as plants change batches
        // under downwash. Keep the original cards on the rigid hall only.
        Build.MaxLumenMeshCards = 0;
        if (Package)
        {
            // Never serialize the live scene's MIDs or motion textures.
            Material = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_PlantStill.M_PlantStill"));
            if (Fruit)
            {
                Fruit = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_BerryStill.M_BerryStill"));
                if (!Fruit) return nullptr;
            }
            if (!Material) return nullptr;
        }
    }
    Mesh->GetStaticMaterials().Add(FStaticMaterial(Material, TEXT("Surface"), TEXT("Surface")));
    if (Fruit) Mesh->GetStaticMaterials().Add(FStaticMaterial(Fruit, TEXT("Layer"), TEXT("Layer")));
    auto& Settings = Mesh->GetNaniteSettings();
    Settings.bEnabled = true;
    Settings.bLerpUVs = false;
    Settings.PositionPrecision = Plant ? 9 : 6;
    if (Plant)
    {
        Settings.NormalPrecision = 11;
        // Small shared templates can enter the view at arm's length.
        // Keep their detail pages available on the first visible frame.
        Settings.TargetMinimumResidencyInKB = MAX_uint32;
    }
    // Deformation, shadows and ray tracing require the complete fallback.
    Settings.FallbackTarget = ENaniteFallbackTarget::PercentTriangles;
    Settings.FallbackPercentTriangles = 1.f;
    UStaticMesh::FBuildMeshDescriptionsParams Params;
    Params.bMarkPackageDirty = false;
    Params.bUseHashAsGuid = true;
    Params.PerLODOverrides.AddDefaulted_GetRef().bUseFullPrecisionUVs = true;
    if (!Mesh->BuildFromMeshDescriptions({&Desc}, Params)) return nullptr;
    FStaticMeshCompilingManager::Get().FinishCompilation({Mesh});
    if (!Mesh->HasValidNaniteData()) return nullptr;
    if (Package)
    {
        const FString File = FPackageName::LongPackageNameToFilename(Package->GetName(), FPackageName::GetAssetPackageExtension());
        FSavePackageArgs Args;
        Args.TopLevelFlags = RF_Public | RF_Standalone;
        if (!UPackage::SavePackage(Package, Mesh, *File, Args)) return nullptr;
    }
    return Mesh;
}

UStaticMesh* BuildFarmNanite(const FProcMeshSection& Section, UMaterialInterface* Material, UMaterialInterface* Fruit)
{
    return BuildNaniteMesh(Section, Material, Fruit, false);
}
#endif

UStaticMesh* FarmNanitePlant(const FProcMeshSection& Section, UMaterialInterface* Material, UMaterialInterface* Fruit)
{
#if WITH_EDITOR
    if (!FParse::Param(FarmArguments(), TEXT("FarmBakePlants")))
        return BuildNaniteMesh(Section, Material, Fruit, true);
#endif
    // Hash the actual inputs to DescribeFarmMesh after seasonal selection.
    // The editor and game have different struct layouts, so exclude padding.
    struct FVertex
    {
        FVector3f P, N, T;
        FVector2f U, Joint, Lever, Kind;
        FColor Tag;
    };
    static_assert(sizeof(FVertex) == 18 * sizeof(uint32));
    TArray<FVertex> Vertices;
    Vertices.Reserve(Section.ProcVertexBuffer.Num());
    for (const auto& V : Section.ProcVertexBuffer)
        Vertices.Add(FVertex{FVector3f(V.Position), FVector3f(V.Normal), FVector3f(V.Tangent.TangentX),
            FVector2f(V.UV0), FVector2f(V.UV1), FVector2f(V.UV2), FVector2f(V.UV3), V.Color});
    FBlake3 Key;
    const int32 Header[] = {Vertices.Num(), Fruit ? 4 : INDEX_NONE};
    Key.Update(Header, sizeof(Header));
    Key.Update(Vertices.GetData(), Vertices.Num() * sizeof(FVertex));
    Key.Update(Section.ProcIndexBuffer.GetData(), Section.ProcIndexBuffer.Num() * sizeof(uint32));
    const FString Asset = TEXT("Plant_v3_") + LexToString(Key.Finalize());
    const FString Path = TEXT("/Game/Farm/PlantCache/") + Asset;
    if (!FPackageName::DoesPackageExist(Path))
    {
#if WITH_EDITOR
        return BuildNaniteMesh(Section, Material, Fruit, true, Asset);
#else
        return nullptr;
#endif
    }
    auto* Mesh = LoadObject<UStaticMesh>(nullptr, *(Path + TEXT(".") + Asset));
    return Mesh && Mesh->HasValidNaniteData() ? Mesh : nullptr;
}
