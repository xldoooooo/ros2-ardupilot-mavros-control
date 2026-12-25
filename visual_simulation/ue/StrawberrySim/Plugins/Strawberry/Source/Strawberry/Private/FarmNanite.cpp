// Build only the rigid structures in the editor. Plants keep their UV1/lever binding.
#include "FarmNanite.h"
#if WITH_EDITOR
#include "Engine/StaticMesh.h"
#include "MeshDescription.h"
#include "ProceduralMeshComponent.h"
#include "StaticMeshAttributes.h"
#include "StaticMeshCompiler.h"

UStaticMesh* BuildRackMesh(const FProcMeshSection& Section, UMaterialInterface* Material)
{
    FMeshDescription Desc;
    FStaticMeshAttributes Attributes(Desc);
    Attributes.Register();
    auto UV = Attributes.GetVertexInstanceUVs();
    auto Normals = Attributes.GetVertexInstanceNormals();
    auto Tangents = Attributes.GetVertexInstanceTangents();
    auto Signs = Attributes.GetVertexInstanceBinormalSigns();
    auto Colors = Attributes.GetVertexInstanceColors();
    auto Points = Attributes.GetVertexPositions();
    UV.SetNumChannels(4);
    const FPolygonGroupID Group = Desc.CreatePolygonGroup();
    Attributes.GetPolygonGroupMaterialSlotNames()[Group] = TEXT("Rack");
    for (const FProcMeshVertex& V : Section.ProcVertexBuffer)
    {
        const FVertexID Id = Desc.CreateVertex();
        Points[Id] = FVector3f(V.Position);
        const FVertexInstanceID Corner = Desc.CreateVertexInstance(Id);
        Normals[Corner] = FVector3f(V.Normal);
        Tangents[Corner] = FVector3f(V.Tangent.TangentX);
        Signs[Corner] = 1;
        Colors[Corner] = FVector4f(V.Color.R, V.Color.G, V.Color.B, V.Color.A) / 255.f;
        UV.Set(Corner, 0, FVector2f(V.UV0));
        UV.Set(Corner, 1, FVector2f(V.UV1));
        UV.Set(Corner, 2, FVector2f(V.UV2));
        UV.Set(Corner, 3, FVector2f(V.UV3));
    }
    const auto& Indices = Section.ProcIndexBuffer;
    for (int32 I = 0; I < Indices.Num(); I += 3)
    {
        FVertexInstanceID Triangle[] = {
            FVertexInstanceID(Indices[I]), FVertexInstanceID(Indices[I+1]), FVertexInstanceID(Indices[I+2])};
        Desc.CreateTriangle(Group, Triangle);
    }
    UStaticMesh* Mesh = NewObject<UStaticMesh>(GetTransientPackage(), NAME_None, RF_Transient);
    Mesh->GetStaticMaterials().Add(FStaticMaterial(Material, TEXT("Rack"), TEXT("Rack")));
    Mesh->GetNaniteSettings().bEnabled = true;
    UStaticMesh::FBuildMeshDescriptionsParams Params;
    Params.bMarkPackageDirty = false;
    Params.bUseHashAsGuid = true;
    if (!Mesh->BuildFromMeshDescriptions({&Desc}, Params)) return nullptr;
    FStaticMeshCompilingManager::Get().FinishCompilation({Mesh});
    return Mesh->HasValidNaniteData() ? Mesh : nullptr;
}
#endif
