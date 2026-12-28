// FSceneViewState layout is renderer-private in 5.9. Keep this dependency
// local to the previous-frame HZB, before the renderer captures it for culling.
#include "FarmRaster.h"
#include "GlobalShader.h"
#include "RenderGraphUtils.h"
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

void FFarmRaster::GuardFarmHZB(FRDGBuilder& Graph, FSceneView& View)
{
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
