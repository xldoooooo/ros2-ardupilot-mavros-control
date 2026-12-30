// Convert the indexed prototypes once. SceneCapture and the primary view
// use ordinary UE screen-size selection, including during simultaneous exposure.
#include "FarmMesh.h"
#include "FarmProfile.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "MeshCardBuild.h"
#include "MeshDescription.h"
#include "ProceduralMeshComponent.h"
#include "SceneManagement.h"
#include "StaticMeshAttributes.h"
#include "StaticMeshResources.h"

namespace
{
const FName PrimarySlot(TEXT("Surface"));
const FName SecondSlot(TEXT("Layer"));
}

// Keep UV1 and the rest-pose twist lever intact across every LOD.
void DescribeFarmMesh(const FProcMeshSection& Section, FMeshDescription& Mesh, int32 SecondKind)
{
    FStaticMeshAttributes Attributes(Mesh);
    Attributes.Register();
    auto UV = Attributes.GetVertexInstanceUVs();
    auto Normals = Attributes.GetVertexInstanceNormals();
    auto Tangents = Attributes.GetVertexInstanceTangents();
    auto Signs = Attributes.GetVertexInstanceBinormalSigns();
    auto Colors = Attributes.GetVertexInstanceColors();
    auto Points = Attributes.GetVertexPositions();
    UV.SetNumChannels(4);
    const auto& Vertices = Section.ProcVertexBuffer;
    const auto& Indices = Section.ProcIndexBuffer;
    Mesh.ReserveNewVertices(Vertices.Num());
    Mesh.ReserveNewVertexInstances(Vertices.Num());
    Mesh.ReserveNewTriangles(Indices.Num() / 3);
    Mesh.ReserveNewPolygons(Indices.Num() / 3);
    Mesh.ReserveNewEdges(Indices.Num() / 2);
    const FPolygonGroupID Surface = Mesh.CreatePolygonGroup();
    Attributes.GetPolygonGroupMaterialSlotNames()[Surface] = PrimarySlot;
    FPolygonGroupID Layer = Surface;
    if (SecondKind != INDEX_NONE)
    {
        Layer = Mesh.CreatePolygonGroup();
        Attributes.GetPolygonGroupMaterialSlotNames()[Layer] = SecondSlot;
    }
    for (const FProcMeshVertex& V : Vertices)
    {
        const FVertexID Id = Mesh.CreateVertex();
        Points[Id] = FVector3f(V.Position);
        const FVertexInstanceID Corner = Mesh.CreateVertexInstance(Id);
        Normals[Corner] = FVector3f(V.Normal);
        Tangents[Corner] = FVector3f(V.Tangent.TangentX);
        Signs[Corner] = 1;
        Colors[Corner] = FVector4f(V.Color.R, V.Color.G, V.Color.B, V.Color.A) / 255.f;
        UV.Set(Corner, 0, FVector2f(V.UV0));
        UV.Set(Corner, 1, FVector2f(V.UV1));
        UV.Set(Corner, 2, FVector2f(V.UV2));
        UV.Set(Corner, 3, FVector2f(V.UV3));
    }
    for (int32 I = 0; I < Indices.Num(); I += 3)
    {
        FVertexInstanceID Triangle[] = {
            FVertexInstanceID(Indices[I]), FVertexInstanceID(Indices[I+1]), FVertexInstanceID(Indices[I+2])};
        Mesh.CreateTriangle(Vertices[Indices[I]].UV3.Y == SecondKind ? Layer : Surface, Triangle);
    }
}

// Using UE static mesh proxies also keeps ray geometry registered through changes of view.
UStaticMesh* BuildFarmMesh(const TArray<const FProcMeshSection*>& Levels, UMaterialInterface* Surface,
                           int32 SecondKind, UMaterialInterface* Layer)
{
    UStaticMesh* Mesh = NewObject<UStaticMesh>(GetTransientPackage(), NAME_None, RF_Transient);
    // The editor derives the imported name. In a game the third argument is an overlay.
    Mesh->GetStaticMaterials().Emplace(Surface, PrimarySlot);
    if (Layer) Mesh->GetStaticMaterials().Emplace(Layer, SecondSlot);
#if !WITH_EDITORONLY_DATA
    // The editor computes this during mesh build. In a cooked game use the
    // same default as UStaticMesh::AddMaterial for our resident runtime atlases.
    for (auto& Material : Mesh->GetStaticMaterials())
        Material.UVChannelData = FMeshUVChannelInfo(1.f);
#endif
    UStaticMesh::FBuildMeshDescriptionsParams Params;
    Params.bMarkPackageDirty = false;
    Params.bFastBuild = true;
    Params.bCommitMeshDescription = false;
    TArray<FMeshDescription> Data;
    Data.SetNum(Levels.Num());
    TArray<const FMeshDescription*> Sources;
    for (int32 I = 0; I < Levels.Num(); ++I)
    {
        DescribeFarmMesh(*Levels[I], Data[I], SecondKind);
        Params.PerLODOverrides.AddDefaulted_GetRef().bUseFullPrecisionUVs = true;
        Sources.Add(&Data[I]);
    }
    if (!Mesh->BuildFromMeshDescriptions(Sources, Params)) return nullptr;
    if (Levels.Num() == 4)
    {
        auto* DataLod = Mesh->GetRenderData();
        DataLod->ScreenSize[1].Default = .62f;
        DataLod->ScreenSize[2].Default = .22f;
        DataLod->ScreenSize[3].Default = .085f;
    }
    else if (Levels.Num() == 3 || Levels.Num() == 2)
    {
        // UE compares projected patch diameter with image height. Derive the cutoff
        // from a 32 mm fruit, independent of extra rear shoots widening the patch.
        const TCHAR* Cmd = FarmArguments();
        const bool Fast = FParse::Param(Cmd, TEXT("Realtime"));
        const float Ratio = 2 * Mesh->GetBounds().SphereRadius * FarmBoundsScale / 3.2f;
        float Close = Ratio * (Fast ? 36.f / 1080.f : 54.f / 2160.f);
        float Mid = Ratio * (Fast ? 8.f / 1080.f : 11.f / 2160.f);
        FParse::Value(Cmd, TEXT("CloseLOD="), Close);
        FParse::Value(Cmd, TEXT("MidLOD="), Mid);
        if (!(Close > Mid && Mid > 0)) return nullptr;
        auto* RenderData = Mesh->GetRenderData();
        if (Levels.Num() == 3) RenderData->ScreenSize[1].Default = Close;
        RenderData->ScreenSize[Levels.Num() - 1].Default = Mid;
    }
    return Mesh;
}

// A fast runtime mesh lacks the offline Lumen cards. Our room and tray modules
// expose six axis-aligned surfaces, which UE can capture and relight at runtime.
int32 BuildFarmCards(UStaticMesh* Mesh, bool FillEmpty)
{
#if WITH_EDITOR
    // A loaded plant may still have a pending editor build with a zero
    // card budget. Complete it before populating its empty representation.
    if (FillEmpty && GCardRepresentationAsyncQueue)
        GCardRepresentationAsyncQueue->BlockUntilBuildComplete(Mesh, false);
#endif
    auto& LOD = Mesh->GetRenderData()->LODResources[0];
    auto* Data = LOD.CardRepresentationData;
    if (Data && (!FillEmpty || !Data->MeshCardsBuildData.CardBuildData.IsEmpty())) return 0;
    const FBox Bounds = Mesh->GetBoundingBox();
    const FVector Size = Bounds.GetSize();
    // A narrow pipe or thin line cannot fill even a small lighting tile.
    if ((Size.X >= 12) + (Size.Y >= 12) + (Size.Z >= 12) < 2) return 0;
    const FVector Pad = Bounds.GetExtent().ComponentMax(FVector(1)) - Bounds.GetExtent();
    if (!Data) Data = new FCardRepresentationData();
    Data->MeshCardsBuildData.Bounds = Bounds.ExpandBy(Pad);
    MeshCardRepresentation::SetCardsFromBounds(Data->MeshCardsBuildData);
    // Ownership transfers to LOD0 before the first scene proxy is created.
    LOD.CardRepresentationData = Data;
    return Data->MeshCardsBuildData.CardBuildData.Num();
}

void FFarmLodTrace::Add(const FString& Name, UStaticMeshComponent* Component)
{
    Patches.Add(Component);
    Rows += TEXT(",") + Name;
}

// This uses the actual per-camera projection and LOD factor, including the two custom lenses.
void FFarmLodTrace::SetupView(FSceneViewFamily& Family, FSceneView& View)
{
    if (!IsInGameThread() || Frame < 0 || Patches.IsEmpty()) return;
    const auto& Matrix = View.ViewMatrices.GetViewToClip();
    const auto& P = View.ViewMatrices.GetViewOrigin();
    const TCHAR* Lens = View.bIsSceneCapture ? (View.UnscaledViewRect.Height() == 1200 ? TEXT("down")
                                              : TEXT("gimbal")) : TEXT("main");
    Rows += FString::Printf(TEXT("\n%d,%s,%.6f,%.6f,%.6f,%.7f,%.7f,%.6f"),
                            Frame, Lens, P.X, -P.Y, P.Z, Matrix.M[0][0], Matrix.M[1][1], View.LODDistanceFactor);
    for (const auto& Handle : Patches)
    {
        auto* Component = Handle.Get();
        if (!Component) { Rows += TEXT(",-1"); continue; }
        const auto& B = Component->Bounds;
        const auto* Data = Component->GetStaticMesh()->GetRenderData();
        const int32 Level = ComputeStaticMeshLOD(Data, B.Origin, B.SphereRadius, View, 0);
        // Trace original source levels even when the macro geometry was omitted.
        Rows += FString::Printf(TEXT(",%d"), Level + (Data->LODResources.Num() == 2 ? 1 : 0));
    }
}
