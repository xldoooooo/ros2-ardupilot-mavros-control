// The forward light grid is ready before the base pass. Refine its screen
// lists before MegaLights sampling, without modifying the world light grid.
#include "FarmPlateGrid.h"
#include "FarmSitePlan.h"
#include "FarmSiteLights.h"
#include "FarmProfile.h"
#include "FarmMode.h"
#include "GlobalShader.h"
#include "ProfilingDebugging/RealtimeGPUProfiler.h"
#include "RenderGraphBuilder.h"
#include "RenderGraphUtils.h"
#include "RHIGPUReadback.h"
#include "SceneRendering.h"
#include "ProceduralMeshComponent.h"

DECLARE_GPU_STAT(FarmPlateGrid);

class FFarmPlateSetupCS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmPlateSetupCS);
    SHADER_USE_PARAMETER_STRUCT(FFarmPlateSetupCS, FGlobalShader);
public:
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmPlates)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmLineLights)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmEmitters)
        SHADER_PARAMETER(uint32, FarmEmitterCount)
        SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<float4>, FarmOccluders)
        SHADER_PARAMETER(uint32, FarmLightCount)
        SHADER_PARAMETER(uint32, FarmPlateCount)
        SHADER_PARAMETER(FVector3f, FarmTranslate)
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& P)
    {
        return IsFeatureLevelSupported(P.Platform, ERHIFeatureLevel::SM6) && RHISupportsBufferLoadTypeConversion(P.Platform);
    }
};

// A separate diagnostic pass. Count the actual depth samples using each
// cluster, not just the number of times a light occurs in the grid.
class FFarmPlatePixelsCS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmPlatePixelsCS);
    SHADER_USE_PARAMETER_STRUCT(FFarmPlatePixelsCS, FGlobalShader);
public:
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D, FarmPlateDepth)
        SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<uint>, FarmPixelCounts)
        SHADER_PARAMETER(uint32, FarmTilePixels)
        SHADER_PARAMETER(FIntVector, FarmGridSize)
        SHADER_PARAMETER(FVector3f, FarmZGrid)
    END_SHADER_PARAMETER_STRUCT()
    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& P)
    {
        return FFarmPlateSetupCS::ShouldCompilePermutation(P);
    }
};

class FFarmPlateGridCS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmPlateGridCS);
    SHADER_USE_PARAMETER_STRUCT(FFarmPlateGridCS, FGlobalShader);
public:
    class FCount : SHADER_PERMUTATION_BOOL("FARM_PLATE_COUNTS");
    class FReceiver : SHADER_PERMUTATION_BOOL("FARM_RECEIVER_PLATE");
    using FPermutationDomain = TShaderPermutationDomain<FCount, FReceiver>;
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmPlates)
        SHADER_PARAMETER(uint32, FarmPlateCount)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmShields)
        SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<uint>, FarmHeaders)
        SHADER_PARAMETER_RDG_BUFFER_UAV(RWBuffer<uint>, FarmIndices)
        SHADER_PARAMETER_RDG_BUFFER_UAV(RWStructuredBuffer<uint>, FarmCounts)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<uint>, FarmPixelWeights)
        SHADER_PARAMETER(uint32, FarmMeasureOnly)
        SHADER_PARAMETER(FVector4f, FarmSpanXY)
        SHADER_PARAMETER(FVector4f, FarmSpanYZ)
        SHADER_PARAMETER(uint32, FarmSpanLayers)
        SHADER_PARAMETER(uint32, FarmLightCount)
        SHADER_PARAMETER(uint32, FarmCapacity)
        SHADER_PARAMETER(uint32, FarmMaxPerCell)
        SHADER_PARAMETER(uint32, FarmTilePixels)
        SHADER_PARAMETER(FIntVector, FarmGridSize)
        SHADER_PARAMETER(FVector3f, FarmZGrid)
        SHADER_PARAMETER(FVector3f, FarmTranslate)
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& P)
    {
        return FFarmPlateSetupCS::ShouldCompilePermutation(P);
    }

    static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& P, FShaderCompilerEnvironment& Env)
    {
        FGlobalShader::ModifyCompilationEnvironment(P, Env);
        Env.CompilerFlags.Add(CFLAG_AllowTypedUAVLoads);
    }
};

IMPLEMENT_GLOBAL_SHADER(FFarmPlateSetupCS, "/Plugin/Strawberry/Private/FarmPlateGrid.usf", "FarmPlateSetupCS", SF_Compute);
IMPLEMENT_GLOBAL_SHADER(FFarmPlatePixelsCS, "/Plugin/Strawberry/Private/FarmPlateGrid.usf", "FarmPlatePixelsCS", SF_Compute);
IMPLEMENT_GLOBAL_SHADER(FFarmPlateGridCS, "/Plugin/Strawberry/Private/FarmPlateGrid.usf", "FarmPlateGridCS", SF_Compute);

// Require the actual two triangles on each face of the shipped sole plate.
// A different mesh, a seam or a cutout disables the experiment.
bool FFarmPlateGrid::Matches(const FProcMeshSection& Deck)
{
    uint32 Faces[2] = {};
    for (int32 I = 0; I+2 < Deck.ProcIndexBuffer.Num(); I+=3)
    {
        uint32 Mask = 0;
        int32 Side = INDEX_NONE;
        for (int32 J = I; J<I+3; ++J)
        {
            const auto& P = Deck.ProcVertexBuffer[Deck.ProcIndexBuffer[J]].Position;
            if (FMath::Abs(FMath::Abs(P.X)-100.) > .001 || FMath::Abs(FMath::Abs(P.Y)-33.3) > .001) break;
            const int32 Face = P.Z > -12.25 ? 0 : 1;
            if (FMath::Abs(P.Z + (Face == 0 ? 12.05 : 12.45)) > .001 ||
                (Side != INDEX_NONE && Side != Face)) break;
            Side = Face;
            Mask |= 1u << ((P.X > 0 ? 1 : 0) + (P.Y > 0 ? 2 : 0));
        }
        if (Side != INDEX_NONE) Faces[Side] |= 1u << Mask;
    }
    // Triangles sharing either rectangle diagonal cover all four corners.
    for (const auto Set : Faces)
    {
        if (!((Set & (1u<<7)) && (Set & (1u<<14))) &&
            !((Set & (1u<<11)) && (Set & (1u<<13)))) return false;
    }
    return true;
}

// The light components and the forward light indices are pooled. Store one
// cone per physical emitting rectangle, never its current intensity or slot.
// The four edge planes bound the umbra for the *whole* rectangle.
void FFarmPlateGrid::BuildEmitters(const FFarmSiteLights& Lights)
{
    struct FSource { FVector3f Center; float X, Y; };
    TArray<FSource> Sources;
    Lights.VisitEmitters([&](FVector P, float Width, float Height)
    {
        Sources.Add({FVector3f(P), Width*.5f, Height*.5f});
    });
    Sources.Sort([](const FSource& A, const FSource& B){return A.Center.X < B.Center.X;});
    for (const auto& Source : Sources)
    {
        const auto& P = Source.Center;
        const FVector4f Lens(P.X-Source.X-1, P.Y-Source.Y-1, -P.X-Source.X-1, -P.Y-Source.Y-1);
        float Gap = MAX_flt;
        FVector4f Edges(0,0,0,0);
        for (int32 I = 0; I < Plates.Num(); I += 2)
        {
            const auto& B = Plates[I];
            const float H = P.Z-Plates[I+1].X;
            if (H > 5 && H < Gap && P.X > B.X && -P.X > B.Z && P.Y > B.Y && -P.Y > B.W)
            {
                Gap = H;
                Edges = B;
            }
        }
        const bool Found = Gap < MAX_flt;
        Emitters.Emplace(P.X, P.Y, P.Z, Source.X);
        Emitters.Add(Edges);
        Emitters.Add(Found ? (Edges-Lens)/Gap : FVector4f(0,0,0,0));
        Emitters.Emplace(Found ? P.Z-Gap : 0.f, Found ? 1.f : 0.f, P.Z, Source.Y);
        Emitters.Add(Lens);
    }
}

// Compress the static cross-section only when all the expected faces exist.
// Irregular installations and incomplete tiers retain the individual tests.
void FFarmPlateGrid::FindArray()
{
    TArray<float> Centers, Heights;
    for (int32 I = 0; I < Plates.Num(); I += 2)
    {
        const auto& B = Plates[I];
        if (B.X != Plates[0].X || B.Z != Plates[0].Z) return;
        Centers.AddUnique((B.Y-B.W)*.5f);
        Heights.AddUnique(Plates[I+1].X);
    }
    if (Centers.Num() < 2 || Heights.Num() < 2 || Heights.Num() > 12 ||
        Centers.Num()*Heights.Num()*2 != Plates.Num()) return;
    Centers.Sort();
    Heights.Sort();
    const float Across = Centers[1]-Centers[0], Rise = Heights[1]-Heights[0];
    if (Across < 5 || Rise < 5) return;
    const float Half = -(Plates[0].Y+Plates[0].W)*.5f;
    TSet<FIntPoint> Filled;
    for (int32 I = 0; I < Plates.Num(); I += 2)
    {
        const auto& B = Plates[I];
        const int32 Y = Centers.IndexOfByKey((B.Y-B.W)*.5f);
        const int32 Z = Heights.IndexOfByKey(Plates[I+1].X);
        if (FMath::Abs(Centers[Y]-Centers[0]-Across*Y) > .001f ||
            FMath::Abs(Heights[Z]-Heights[0]-Rise*Z) > .001f ||
            FMath::Abs((B.Y+B.W)*.5f+Half) > .001f) return;
        Filled.Add(FIntPoint(Y,Z));
    }
    if (Filled.Num()*2 != Plates.Num()) return;
    SpanXY = FVector4f(Plates[0].X+.1f, -Plates[0].Z-.1f, Centers[0], Half-.1f);
    SpanYZ = FVector4f(Across, float(Centers.Num()-1), Heights[0], Rise);
    SpanLayers = Heights.Num();
}

FFarmPlateGrid::FFarmPlateGrid(const FAutoRegister& Auto, UWorld* World, TConstArrayView<FFarmSiteInstance> Plan,
                               const FFarmSiteLights& Lights)
    : FWorldSceneViewExtension(Auto, World)
{
    // site_racks._shelf builds a continuous 4 mm plate below each pair of
    // gutters. Never bridge a seam or infer a closed tray from foliage.
    const bool Rows = FarmTraceTrial(TEXT("FarmSpanGrid"));
    // Join exact, touching, unrotated two-metre spans of one rack and tier.
    // Do not round over gaps, intrude into another row or bridge a missing bay.
    TMap<FIntPoint, int32> Last;
    for (const auto& Part : Plan)
    {
        if (Part.Name != TEXT("deck") || !Part.Placement.GetRotation().IsIdentity()) continue;
        const auto& M = Part.Placement;
        const auto C = M.TransformPosition(FVector(0, 0, -12.25));
        const auto E = M.GetScale3D() * FVector(100., 33.3, 0.);
        if (E.X < 5. || E.Y < 5.) continue;
        if (Rows && E.X == 100. && E.Y > 0. && M.GetRotation().IsIdentity(0.) &&
            C.X == double(float(C.X)) &&
            Part.Rack >= 0 && Part.Level >= 0)
        {
            const FIntPoint Key(Part.Rack, Part.Level);
            if (const int32* Previous = Last.Find(Key))
            {
                auto& Span = Plates[*Previous];
                if (-Span.Z + 1.5 == C.X-E.X && Span.Y == float(C.Y-E.Y+1.5) &&
                    Span.W == float(-C.Y-E.Y+1.5) && Plates[*Previous+1].X == float(C.Z))
                {
                    Span.Z = float(-C.X-E.X+1.5);
                    continue;
                }
            }
            Last.Add(Key, Plates.Num());
        }
        // Use only the interior, 1.5 cm away from the four edges.
        Plates.Emplace(C.X-E.X+1.5, C.Y-E.Y+1.5, -C.X-E.X+1.5, -C.Y-E.Y+1.5);
        Plates.Emplace(C.Z, 0, 0, 0);
    }
    if (Rows) BuildEmitters(Lights);
    if (Rows && FarmTraceTrial(TEXT("FarmCrossGrid"))) FindArray();
    bCheckReceiver = FarmTraceTrial(TEXT("FarmReceiverPlate"));
    // Contiguous groups with equal spans are safe to skip together. No
    // assumption about regular spacing, filled bays or equal tier heights.
    for (int32 I = Plates.Num()-2; bCheckReceiver && I >= 0; I-=2)
    {
        auto& Jump = Plates[I+1];
        Jump.Y = Jump.Z = float(I/2+1);
        if (I+2 >= Plates.Num()) continue;
        const auto& This = Plates[I];
        const auto& Next = Plates[I+2];
        if (This.Y == Next.Y && This.W == Next.W)
        {
            Jump.Z = Plates[I+3].Z;
            if (This.X == Next.X && This.Z == Next.Z) Jump.Y = Plates[I+3].Y;
        }
    }
    bMeasureOnly = FarmTraceTrial(TEXT("FarmSpanAudit"));
    if (bMeasureOnly || FarmTraceTrial(TEXT("FarmPlateAudit")))
        Audit = MakeShared<FRHIGPUBufferReadback, ESPMode::ThreadSafe>(FName(TEXT("FarmPlateCounts")));
    UE_LOG(LogFarm, Display, TEXT("FarmPlateGrid decks=%d audit=%d receiver=%d emitters=%d measureOnly=%d levels=%u"),
           Plates.Num()/2, Audit.IsValid(), bCheckReceiver, Emitters.Num()/5, bMeasureOnly, SpanLayers);
}

void FFarmPlateGrid::PostRenderBasePassDeferred_RenderThread(FRDGBuilder& Graph, FSceneView& View,
    const FRenderTargetBindingSlots& Targets, TRDGUniformBufferRef<FSceneTextureUniformParameters>)
{
    if (Plates.IsEmpty() || !View.bIsViewInfo || View.bIsSceneCapture || !View.IsPerspectiveProjection() ||
        !View.Family || View.Family->Views.Num() != 1 || View.GetFeatureLevel() < ERHIFeatureLevel::SM6 ||
        !RHISupportsBufferLoadTypeConversion(View.GetShaderPlatform())) return;
    const auto& Grid = static_cast<const FViewInfo&>(View).ForwardLightingResources;
    const auto* Data = Grid.ForwardLightUniformParameters;
    if (!Data || !Data->NumLocalLights || !Data->ForwardLightBuffer || !Grid.NumCulledLightsGridUAV ||
        !Grid.CulledLightDataGridUAV || Grid.CulledLightDataGridUAV->Desc.Format != PF_R16_UINT ||
        Data->NumCulledLightsGrid != Grid.NumCulledLightsGridSRV ||
        Data->CulledLightDataGrid16Bit != Grid.CulledLightDataGridSRV) return;
    const FIntVector Size = Data->CulledGridSize;
    const uint32 Words = Data->ForwardLightBuffer->GetParent()->Desc.NumElements;
    if (Words % 6 || Words / 6 < Data->NumLocalLights || Words / 6 > 65535 ||
        Size.GetMin() < 1 || uint32(Size.X * Size.Y * Size.Z) != Data->NumGridCells ||
        Grid.NumCulledLightsGridUAV->GetParent()->Desc.NumElements < 2 * Data->NumGridCells) return;
    constexpr uint32 Bytes = 8 * sizeof(uint32);
    if (Audit && bPending && Audit->IsReady())
    {
        const auto* Counts = static_cast<uint32*>(Audit->Lock(Bytes));
        UE_LOG(LogFarm, Display, TEXT("FarmPlateCounts frame=%u candidates=%u rejected=%u cells=%u reduced=%u"),
               AuditFrame, Counts[0], Counts[1], Counts[2], Counts[3]);
        UE_LOG(LogFarm, Display, TEXT("FarmPixelCounts frame=%u candidates=%u rejected=%u pixels=%u matched=%u"),
               AuditFrame, Counts[4], Counts[5], Counts[6], Counts[7]);
        Audit->Unlock();
        bPending = false;
    }

    if (bMeasureOnly && bPending) return;
    RDG_EVENT_SCOPE_STAT(Graph, FarmPlateGrid, "FarmPlateGrid");
    const auto* Map = GetGlobalShaderMap(View.GetShaderPlatform());
    const uint32 N = Words / 6;
    auto* Info = Graph.CreateBuffer(FRDGBufferDesc::CreateStructuredDesc(sizeof(FVector4f), N * 4), TEXT("Farm.Occluders"));
    auto* Setup = Graph.AllocParameters<FFarmPlateSetupCS::FParameters>();
    Setup->FarmLightCount = N;
    Setup->FarmTranslate = FVector3f(View.ViewMatrices.GetPreViewTranslation());
    Setup->FarmPlateCount = Plates.Num()/2;
    Setup->FarmPlates = Graph.CreateSRV(CreateStructuredBuffer(Graph, TEXT("Farm.Plates"), TConstArrayView<FVector4f>(Plates)));
    Setup->FarmLineLights = Data->ForwardLightBuffer;
    if (!Emitters.IsEmpty() && !StaticEmitters)
        StaticEmitters = Graph.ConvertToExternalBuffer(CreateStructuredBuffer(Graph, TEXT("Farm.Emitters"),
                                                                             MakeConstArrayView(Emitters)));
    Setup->FarmEmitterCount = Emitters.Num()/5;
    Setup->FarmEmitters = StaticEmitters ? Graph.CreateSRV(Graph.RegisterExternalBuffer(StaticEmitters)) : Setup->FarmPlates;
    Setup->FarmOccluders = Graph.CreateUAV(Info);
    TShaderMapRef<FFarmPlateSetupCS> Prepare(Map);
    FComputeShaderUtils::AddPass(Graph, RDG_EVENT_NAME("Farm plate bounds"), Prepare, Setup, FIntVector((N+63)/64, 1, 1));

    auto* Cull = Graph.AllocParameters<FFarmPlateGridCS::FParameters>();
    Cull->View = View.ViewUniformBuffer;
    Cull->FarmPlates = bCheckReceiver ? Setup->FarmPlates : nullptr;
    Cull->FarmPlateCount = Setup->FarmPlateCount;
    Cull->FarmShields = Graph.CreateSRV(Info);
    Cull->FarmHeaders = Grid.NumCulledLightsGridUAV;
    Cull->FarmIndices = Grid.CulledLightDataGridUAV;
    Cull->FarmCapacity = Grid.CulledLightDataGridUAV->GetParent()->Desc.NumElements;
    Cull->FarmMaxPerCell = Data->MaxCulledLightsPerCell;
    Cull->FarmGridSize = Size;
    Cull->FarmTilePixels = 1u << Data->LightGridPixelSizeShift;
    Cull->FarmZGrid = Data->LightGridZParams;
    Cull->FarmLightCount = N;
    Cull->FarmTranslate = Setup->FarmTranslate;
    Cull->FarmMeasureOnly = bMeasureOnly;
    Cull->FarmSpanXY = SpanXY;
    Cull->FarmSpanYZ = SpanYZ;
    Cull->FarmSpanLayers = SpanLayers;
    FRDGBufferRef Stats = nullptr;
    auto* Depth = Targets.DepthStencil.GetTexture();
    if (Audit && !bPending && Depth && Depth->Desc.NumSamples == 1)
    {
        Stats = Graph.CreateBuffer(FRDGBufferDesc::CreateStructuredDesc(sizeof(uint32), 8), TEXT("Farm.PlateCounts"));
        Cull->FarmCounts = Graph.CreateUAV(Stats);
        AddClearUAVPass(Graph, Cull->FarmCounts, 0u);
        auto* Pixels = Graph.CreateBuffer(FRDGBufferDesc::CreateStructuredDesc(sizeof(uint32), Data->NumGridCells),
                                          TEXT("Farm.PlatePixels"));
        auto* Measure = Graph.AllocParameters<FFarmPlatePixelsCS::FParameters>();
        Measure->View = Cull->View;
        Measure->FarmPlateDepth = Depth;
        Measure->FarmPixelCounts = Graph.CreateUAV(Pixels);
        Measure->FarmTilePixels = Cull->FarmTilePixels;
        Measure->FarmGridSize = Size;
        Measure->FarmZGrid = Cull->FarmZGrid;
        AddClearUAVPass(Graph, Measure->FarmPixelCounts, 0u);
        TShaderMapRef<FFarmPlatePixelsCS> PixelShader(Map);
        FComputeShaderUtils::AddPass(Graph, RDG_EVENT_NAME("Farm plate depth counts"), PixelShader, Measure,
            FComputeShaderUtils::GetGroupCount(static_cast<const FViewInfo&>(View).ViewRect.Size(), FIntPoint(8,8)));
        Cull->FarmPixelWeights = Graph.CreateSRV(Pixels);
    }
    FFarmPlateGridCS::FPermutationDomain Permutation;
    Permutation.Set<FFarmPlateGridCS::FCount>(Stats != nullptr);
    Permutation.Set<FFarmPlateGridCS::FReceiver>(bCheckReceiver);
    TShaderMapRef<FFarmPlateGridCS> Filter(Map, Permutation);
    FComputeShaderUtils::AddPass(Graph, RDG_EVENT_NAME("Farm plate exclusion"), Filter, Cull,
                                 FIntVector::DivideAndRoundUp(Size, FIntVector(8,4,1)));
    if (Stats)
    {
        Graph.AllocObject<TSharedPtr<FRHIGPUBufferReadback, ESPMode::ThreadSafe>>(Audit);
        AddEnqueueCopyPass(Graph, Audit.Get(), Stats, Bytes);
        AuditFrame = GFrameNumberRenderThread;
        bPending = true;
    }
}
