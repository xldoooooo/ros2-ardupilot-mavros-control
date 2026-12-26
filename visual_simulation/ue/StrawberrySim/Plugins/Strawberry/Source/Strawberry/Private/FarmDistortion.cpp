#include "FarmDistortion.h"
#include "FarmMode.h"
#include "GlobalShader.h"
#include "PixelShaderUtils.h"
#include "RenderGraphBuilder.h"
#include "RenderGraphUtils.h"
#include "TextureResource.h"

class FFarmRawPS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmRawPS);
    SHADER_USE_PARAMETER_STRUCT(FFarmRawPS, FGlobalShader);
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D, Ideal)
        SHADER_PARAMETER_SAMPLER(SamplerState, IdealSampler)
        SHADER_PARAMETER(FVector4f, Intrinsics)
        SHADER_PARAMETER(FVector4f, Coefficients)
        SHADER_PARAMETER(FVector4f, Padded)
        SHADER_PARAMETER(float, K3)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()
};

IMPLEMENT_GLOBAL_SHADER(FFarmRawPS, "/Project/Private/FarmRaw.usf", "RawPS", SF_Pixel);

// Invert near the optical axis. Reject a folding or non-convergent field before allocating targets.
bool FFarmDistortion::Unproject(const FFarmCamera& C, const FVector2D& Pixel, FVector2D& P)
{
    const FVector2D D((Pixel.X - C.Cx) / C.Fx, (Pixel.Y - C.Cy) / C.Fy);
    P = D;
    if (C.OutputMode == TEXT("rectified")) return !P.ContainsNaN();
    if (C.OutputMode != TEXT("raw") || C.D.Num() != 5) return false;
    for (int32 Iteration = 0; Iteration < 10; ++Iteration)
    {
        const double X = P.X, Y = P.Y, R = P.SizeSquared();
        const double S = 1 + R * (C.D[0] + R * (C.D[1] + R * C.D[4]));
        const double K = 2 * (C.D[0] + R * (2 * C.D[1] + 3 * R * C.D[4]));
        const double A = C.D[2], B = C.D[3];
        const FVector2D Error = S * P + FVector2D(2 * A * X * Y + B * (R + 2 * X * X),
                                                   2 * B * X * Y + A * (R + 2 * Y * Y)) - D;
        const double XX = S + K * X * X + 2 * A * Y + 6 * B * X;
        const double XY = K * X * Y + 2 * A * X + 2 * B * Y;
        const double YY = S + K * Y * Y + 6 * A * Y + 2 * B * X;
        const double Det = XX * YY - XY * XY;
        if (!FMath::IsFinite(Det) || XX <= 0 || Det <= 1.e-6) return false;
        if (Error.SizeSquared() < 1.e-18) break;
        if (Iteration == 9) return false;
        P -= FVector2D(YY * Error.X - XY * Error.Y, XX * Error.Y - XY * Error.X) / Det;
    }
    return true;
}

bool FFarmDistortion::Init(const FFarmCamera& C)
{
    Size = FIntPoint(C.Width, C.Height);
    if (C.OutputMode == TEXT("rectified")) return true;
    if (C.OutputMode != TEXT("raw") || C.D.Num() != 5) return false;
    bool Identity = true;
    for (double Value : C.D)
    {
        if (!FMath::IsFinite(Value)) return false;
        Identity &= Value == 0;
    }
    if (Identity) return true;
    Intrinsics = FVector4f(C.Fx, C.Fy, C.Cx, C.Cy);
    Coefficients = FVector4f(C.D[0], C.D[1], C.D[2], C.D[3]);
    K3 = C.D[4];
    // Include the extrema between corners in tangentially distorted images.
    FVector2D Margin(0, 0);
    for (int32 I = 0; I <= 64; ++I)
    for (int32 J = 0; J <= 64; ++J)
    {
        const FVector2D Pixel(I * (C.Width - 1.) / 64., J * (C.Height - 1.) / 64.);
        FVector2D P;
        if (!Unproject(C, Pixel, P)) return false;
        const double U = P.X * C.Fx + C.Cx, V = P.Y * C.Fy + C.Cy;
        Margin.X = FMath::Max3(Margin.X, -U, U - (C.Width - 1));
        Margin.Y = FMath::Max3(Margin.Y, -V, V - (C.Height - 1));
    }
    if (Margin.X > C.Width * .5 || Margin.Y > C.Height * .5) return false;
    Padding = FIntPoint(FMath::CeilToInt(Margin.X) + 2, FMath::CeilToInt(Margin.Y) + 2);
    return true;
}

void FFarmDistortion::Render(FTextureRenderTargetResource* Source, FTextureRenderTargetResource* Destination) const
{
    ENQUEUE_RENDER_COMMAND(FarmRawImage)([Source, Destination, Lens = *this](FRHICommandListImmediate& Cmd)
    {
        FRDGBuilder Graph(Cmd);
        auto* Input = RegisterExternalTexture(Graph, Source->GetRenderTargetTexture(), TEXT("Farm.Ideal"), ERDGTextureFlags::None);
        auto* Output = RegisterExternalTexture(Graph, Destination->GetRenderTargetTexture(), TEXT("Farm.Raw"), ERDGTextureFlags::None);
        const auto* Map = GetGlobalShaderMap(GMaxRHIFeatureLevel);
        TShaderMapRef<FFarmRawPS> Shader(Map);
        auto* P = Graph.AllocParameters<FFarmRawPS::FParameters>();
        P->Ideal = Input;
        P->IdealSampler = TStaticSamplerState<SF_Bilinear, AM_Clamp, AM_Clamp>::GetRHI();
        P->Intrinsics = Lens.Intrinsics;
        P->Coefficients = Lens.Coefficients;
        P->K3 = Lens.K3;
        P->Padded = FVector4f(Lens.Padding.X, Lens.Padding.Y, 1.f / Input->Desc.Extent.X, 1.f / Input->Desc.Extent.Y);
        P->RenderTargets[0] = FRenderTargetBinding(Output, ERenderTargetLoadAction::ENoAction);
        FPixelShaderUtils::AddFullscreenPass(Graph, Map, RDG_EVENT_NAME("FarmRaw"), Shader, P,
                                              FIntRect(FIntPoint::ZeroValue, Lens.Size));
        Graph.Execute();
    });
}
