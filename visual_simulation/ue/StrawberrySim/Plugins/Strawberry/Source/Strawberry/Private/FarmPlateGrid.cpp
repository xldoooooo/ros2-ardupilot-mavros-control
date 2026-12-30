// The forward light grid is ready before the base pass. Refine its screen
// lists before MegaLights sampling, without modifying the world light grid.
#include "FarmPlateGrid.h"
#include "FarmSitePlan.h"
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

FFarmPlateGrid::FFarmPlateGrid(const FAutoRegister& Auto, UWorld* World, TConstArrayView<FFarmSiteInstance> Plan)
    : FWorldSceneViewExtension(Auto, World)
{
    // site_racks._shelf builds a continuous 4 mm plate below each pair of
    // gutters. Never bridge a seam or infer a closed tray from foliage.
    for (const auto& Part : Plan)
    {
        if (Part.Name != TEXT("deck") || !Part.Placement.GetRotation().IsIdentity()) continue;
        const auto& M = Part.Placement;
        const auto C = M.TransformPosition(FVector(0, 0, -12.25));
        const auto E = M.GetScale3D() * FVector(100., 33.3, 0.);
        if (E.X < 5. || E.Y < 5.) continue;
        // Use only the interior, 1.5 cm away from the four edges.
        Plates.Emplace(C.X-E.X+1.5, C.Y-E.Y+1.5, -C.X-E.X+1.5, -C.Y-E.Y+1.5);
        Plates.Emplace(C.Z, 0, 0, 0);
    }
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
    if (FarmTraceTrial(TEXT("FarmPlateAudit")))
        Audit = MakeShared<FRHIGPUBufferReadback, ESPMode::ThreadSafe>(FName(TEXT("FarmPlateCounts")));
    UE_LOG(LogFarm, Display, TEXT("FarmPlateGrid decks=%d audit=%d receiver=%d"), Plates.Num()/2, Audit.IsValid(), bCheckReceiver);
}

void FFarmPlateGrid::PostRenderBasePassDeferred_RenderThread(FRDGBuilder& Graph, FSceneView& View,
    const FRenderTargetBindingSlots&, TRDGUniformBufferRef<FSceneTextureUniformParameters>)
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
    constexpr uint32 Bytes = 4 * sizeof(uint32);
    if (Audit && bPending && Audit->IsReady())
    {
        const auto* Counts = static_cast<uint32*>(Audit->Lock(Bytes));
        UE_LOG(LogFarm, Display, TEXT("FarmPlateCounts frame=%u candidates=%u rejected=%u cells=%u reduced=%u"),
               AuditFrame, Counts[0], Counts[1], Counts[2], Counts[3]);
        Audit->Unlock();
        bPending = false;
    }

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
    FRDGBufferRef Stats = nullptr;
    if (Audit && !bPending)
    {
        Stats = Graph.CreateBuffer(FRDGBufferDesc::CreateStructuredDesc(sizeof(uint32), 4), TEXT("Farm.PlateCounts"));
        Cull->FarmCounts = Graph.CreateUAV(Stats);
        AddClearUAVPass(Graph, Cull->FarmCounts, 0u);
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
