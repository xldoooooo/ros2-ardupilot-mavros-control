// FSceneViewState layout is renderer-private in 5.9. Keep this dependency
// local to the previous-frame HZB, before the renderer captures it for culling.
#include "FarmOcclusion.h"
#include "FarmProfile.h"
#include "HAL/IConsoleManager.h"
#include "GlobalShader.h"
#include "RenderGraphUtils.h"
#include "SceneView.h"
#include "SceneViewState.h"

class FFarmGuardCS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmGuardCS);
    SHADER_USE_PARAMETER_STRUCT(FFarmGuardCS, FGlobalShader);
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_RDG_TEXTURE_UAV(RWTexture2D<float>, FarmHistory)
        SHADER_PARAMETER(FIntVector4, FarmEdges)
    END_SHADER_PARAMETER_STRUCT()
};

IMPLEMENT_GLOBAL_SHADER(FFarmGuardCS, "/Plugin/Strawberry/Private/FarmGuard.usf", "FarmGuardCS", SF_Compute);

// A plant component spans several aisles. UE can reject its hidden instances
// individually, but uses the PREVIOUS view's depth pyramid. Allow continuous
// yaw only with a conservative edge on that pyramid. Keep the displacement,
// roll, camera-cut, lens and multi-view guards independent of yaw.
struct FFarmOcclusion::FInstanceOcclusion
{
    IConsoleVariable* Mode = IConsoleManager::Get().FindConsoleVariable(TEXT("r.InstanceCulling.OcclusionCull"));
    const FName Tag{TEXT("StrawberrySiteOcclusion")};
    int32 Applied = INDEX_NONE;
    int32 QueryMode = INDEX_NONE;
    const bool bTurn = !FParse::Param(FarmArguments(), TEXT("FarmLegacyTurn"));
    IConsoleVariable* Queries = bTurn && !FParse::Param(FarmArguments(), TEXT("NoFarmQueries"))
        ? IConsoleManager::Get().FindConsoleVariable(TEXT("r.InstanceCulling.OcclusionQueries")) : nullptr;
    bool bGuard = false;
    int32 Stable = 0;
    const FSceneViewStateInterface* History = nullptr;
    FVector Eye = FVector::ZeroVector, Forward = FVector::ZeroVector, Up = FVector::ZeroVector;
    FMatrix Projection = FMatrix::Identity;

    void Update(const FSceneViewFamily& Family, TSharedRef<bool, ESPMode::ThreadSafe> Render)
    {
        if (!Mode) return;
        bool Guard = false;
        const FSceneView* View = Family.Views.Num() == 1 ? Family.Views[0] : nullptr;
        if (!View || View->bIsSceneCapture || !View->State || !View->IsPerspectiveProjection())
        {
            History = nullptr;
            Stable = 0;
        }
        else
        {
            const FVector P = View->ViewMatrices.GetViewOrigin();
            const FVector D = View->GetViewDirection(), U = View->GetViewUp();
            const FMatrix& Lens = View->ViewMatrices.GetViewToClipNoAA();
            const FVector Step = P - Eye;
            const double Advance = Step.Dot(D);
            const FVector Lateral = Step - D * Advance;
            // Limit centre motion to ~3.4% of image width, at most 3 degrees.
            constexpr double CosLimit = 0.9999904807; // cos(0.25 degrees)
            const double Limit = FMath::Min(0.05235, 0.068 / FMath::Max(1., Lens.M[0][0]));
            const double Facing = Forward.Dot(D);
            Guard = bTurn && Facing < CosLimit;
            const bool Similar = History == View->State && !View->bCameraCut &&
                (Facing >= CosLimit || (Guard && Facing >= FMath::Cos(Limit))) && Up.Dot(U) >= CosLimit &&
                Advance >= -.2 && Lateral.SizeSquared() <= 1. && Step.SizeSquared() <= 225. &&
                Projection.Equals(Lens, 1.e-5);
            Stable = Similar ? FMath::Min(Stable + 1, 2) : 0;
            History = View->State;
            Eye = P;
            Forward = D;
            Up = U;
            Projection = Lens;
        }
        const int32 Enable = Stable >= 2;
        Guard &= Enable != 0;
        if (Guard != bGuard)
        {
            bGuard = Guard;
            ENQUEUE_RENDER_COMMAND(FarmTurnEdges)([Render, Guard](FRHICommandListImmediate&)
            {
                *Render = Guard;
            });
        }
        constexpr auto Flags = EConsoleVariableFlags(ECVF_SetByTemp | ECVF_Set_ReplaceExistingTag);
        if (Applied != Enable)
        {
            Applied = Enable;
            Mode->Set(Enable, Flags, Tag);
        }
        // A per-pixel box query is less conservative than the pyramid. Only
        // spend that work on stable views. Discard the last pre-turn result
        // on the render thread, before it can veto a guarded HZB result.
        const int32 TestBoxes = Enable && !Guard;
        if (Queries && QueryMode != TestBoxes)
        {
            QueryMode = TestBoxes;
            Queries->Set(TestBoxes, Flags, Tag);
        }
    }

    ~FInstanceOcclusion()
    {
        if (Mode && Applied != INDEX_NONE) Mode->Unset(ECVF_SetByTemp, Tag);
        if (Queries && QueryMode != INDEX_NONE) Queries->Unset(ECVF_SetByTemp, Tag);
    }
};

FFarmOcclusion::FFarmOcclusion(const FAutoRegister& Auto, UWorld* World)
    : FWorldSceneViewExtension(Auto, World), InstanceOcclusion(MakeShared<FInstanceOcclusion>()),
      GuardEdges(MakeShared<bool, ESPMode::ThreadSafe>(false))
{
}

void FFarmOcclusion::BeginRenderViewFamily(FSceneViewFamily& Family)
{
    if (InstanceOcclusion) InstanceOcclusion->Update(Family, GuardEdges);
}

void FFarmOcclusion::Close()
{
    // Restore the temporary CVars on the game thread, even if a render
    // command still holds a reference to the extension.
    InstanceOcclusion.Reset();
    ENQUEUE_RENDER_COMMAND(FarmCloseOcclusion)([Render = GuardEdges](FRHICommandListImmediate&)
    {
        *Render = false;
    });
}

void FFarmOcclusion::PreRenderView_RenderThread(FRDGBuilder& Graph, FSceneView& View)
{
    if (!*GuardEdges || !View.State || View.bCameraCut || View.bIsSceneCapture ||
        !View.Family || View.Family->Views.Num() != 1 || View.Family->Views[0] != &View) return;
    auto* State = View.State->GetConcreteViewState();
    if (!State || !State->PrevFrameViewInfo.HZB) return;
    auto& Prev = State->PrevFrameViewInfo;
    Prev.InstanceOcclusionQueryMask = 0;
    auto* Pyramid = Graph.RegisterExternalTexture(Prev.HZB);
    const auto& Desc = Pyramid->Desc;
    const FIntPoint Last = Prev.ViewRect.Max - FIntPoint(1, 1);
    if (!EnumHasAnyFlags(Desc.Flags, TexCreate_UAV) || (Desc.Format != PF_R16F && Desc.Format != PF_R32_FLOAT) ||
        Prev.ViewRect.IsEmpty() || Prev.ViewRect.Min.GetMin() < 0 ||
        Last.X / 2 >= Desc.Extent.X || Last.Y / 2 >= Desc.Extent.Y)
    {
        // Unknown buffer layout: draw conservatively for this view.
        Prev.HZB.SafeRelease();
        return;
    }
    TShaderMapRef<FFarmGuardCS> Shader(GetGlobalShaderMap(View.GetFeatureLevel()));
    // GetScreenRect clamps a partly visible box to the old viewport. A single
    // far-depth texel at each boundary prevents that truncated footprint from
    // rejecting an object entering the image. Mip zero is half resolution.
    for (int Mip = 0; Mip < Desc.NumMips; ++Mip)
    {
        const int Shift = Mip + 1;
        const FIntPoint Min = Prev.ViewRect.Min / (1 << Shift);
        const FIntPoint Max = Last / (1 << Shift);
        auto* P = Graph.AllocParameters<FFarmGuardCS::FParameters>();
        P->FarmHistory = Graph.CreateUAV(FRDGTextureUAVDesc(Pyramid, Mip));
        P->FarmEdges = FIntVector4(Min.X, Min.Y, Max.X, Max.Y);
        FComputeShaderUtils::AddPass(Graph, RDG_EVENT_NAME("FarmGuard(%d)", Mip), Shader, P,
            FIntVector(FMath::DivideAndRoundUp(1 + (Max - Min).GetMax(), 64), 1, 1));
    }
}
