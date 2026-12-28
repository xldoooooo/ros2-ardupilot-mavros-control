// HZ display pass. Frozen scene data and live dimmers are sent separately.
#include "FarmRaster.h"
#include "FarmMode.h"
#include "FarmProfile.h"
#include "FarmSiteLights.h"
#include "Components/StaticMeshComponent.h"
#include "FXRenderingUtils.h"
#include "GlobalShader.h"
#include "HAL/IConsoleManager.h"
#include "PixelShaderUtils.h"
#include "ProfilingDebugging/RealtimeGPUProfiler.h"
#include "RenderGraphBuilder.h"
#include "RenderGraphUtils.h"
#include "RHIStaticStates.h"
#include "SceneRenderTargetParameters.h"
#include "SceneView.h"

DECLARE_GPU_STAT(FarmLighting);
DECLARE_GPU_STAT(FarmBounce);

static TAutoConsoleVariable<int32> CVarFarmProbes(TEXT("r.Farm.Probes"), 0,
    TEXT("Aisle reflections: 0 off, 1 local, 2 filtered."), ECVF_RenderThreadSafe);

class FFarmTransferCS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmTransferCS);
    SHADER_USE_PARAMETER_STRUCT(FFarmTransferCS, FGlobalShader);
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<uint>, FarmCoefficients)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmPower)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmLayout)
        SHADER_PARAMETER(int32, FarmLanes)
        SHADER_PARAMETER_RDG_TEXTURE_UAV(RWTexture3D<float4>, FarmBounceOut)
        SHADER_PARAMETER(FIntVector, FarmSize)
        SHADER_PARAMETER(FVector2f, FarmAbscissa)
    END_SHADER_PARAMETER_STRUCT()

    static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& Params,
                                             FShaderCompilerEnvironment& Env)
    {
        FGlobalShader::ModifyCompilationEnvironment(Params, Env);
        Env.SetDefine(TEXT("FARM_INPUTS"), FFarmTransfer::Inputs);
    }
};

class FFarmLightingPS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmLightingPS);
    SHADER_USE_PARAMETER_STRUCT(FFarmLightingPS, FGlobalShader);
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_UNIFORM_BUFFER(FSceneTextureUniformParameters, SceneTextures)
        SHADER_PARAMETER_STRUCT_INCLUDE(FFarmShadowParameters, Shadows)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmPower)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmLayout)
        SHADER_PARAMETER_RDG_TEXTURE(Texture3D, FarmIndirect)
        SHADER_PARAMETER_SAMPLER(SamplerState, FarmFilter)
        SHADER_PARAMETER(FVector3f, FarmOrigin)
        SHADER_PARAMETER(FVector3f, FarmInverse)
        SHADER_PARAMETER(FVector3f, FarmCeilingTint)
        SHADER_PARAMETER(FVector4f, FarmOptics)
        SHADER_PARAMETER(FVector4f, FarmFactors)
        SHADER_PARAMETER(int32, FarmProbes)
        SHADER_PARAMETER(int32, FarmWholeSite)
        SHADER_PARAMETER(FVector2f, FarmHood)
        SHADER_PARAMETER(int32, FarmLanes)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()
};

IMPLEMENT_GLOBAL_SHADER(FFarmTransferCS, "/Plugin/Strawberry/Private/FarmTransfer.usf", "FarmTransferCS", SF_Compute);
IMPLEMENT_GLOBAL_SHADER(FFarmLightingPS, "/Plugin/Strawberry/Private/FarmLighting.usf", "FarmLightingPS", SF_Pixel);

struct FFarmRaster::FRenderState
{
    TArray<FVector4f> Description, Power;
    TArray<uint32> Upload;
    FIntVector Size;
    FVector3f Origin, Step;
    FVector3f CeilingTint;
    FVector4f Optics, Factors;
    int32 Lanes = 0;
    bool bWholeSite = false;
    bool bGuardEdges = false;
    FVector2f Hood = FVector2f::ZeroVector;
    TRefCountPtr<FRDGPooledBuffer> Coefficients, Geometry, Gain;
    TRefCountPtr<IPooledRenderTarget> Bounce;
};

// A plant component spans several aisles. UE can reject its hidden instances
// individually, but uses the PREVIOUS view's depth pyramid. Allow continuous
// yaw only with a conservative edge on that pyramid. Keep the displacement,
// roll, camera-cut, lens and multi-view guards independent of yaw.
struct FFarmRaster::FInstanceOcclusion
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

    void Update(const FSceneViewFamily& Family, TSharedRef<FRenderState, ESPMode::ThreadSafe> Render)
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
                Render->bGuardEdges = Guard;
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

FFarmRaster::FFarmRaster(const FAutoRegister& Auto, UWorld* World, UTexture2D* Table, UTexture2D* Indices)
    : FWorldSceneViewExtension(Auto, World), State(MakeShared<FRenderState, ESPMode::ThreadSafe>())
{
    Shadow.Open(Table, Indices);
    State->bWholeSite = Indices != nullptr;
    if (Indices && !FParse::Param(FarmArguments(), TEXT("NoFarmOcclusion")))
        InstanceOcclusion = MakeShared<FInstanceOcclusion>();
}

void FFarmRaster::Install(TSharedRef<FFarmTransfer> Data, FLinearColor Rack, FLinearColor Top,
                         float Shoulder, float Haze, float Throw, float InnerThrow, float Opal)
{
    Layout = Data;
    State->Upload = MoveTemp(Data->Weights);
    State->Size = Data->Size;
    State->Origin = Data->Origin;
    State->Step = Data->Step;
    State->Optics = FVector4f(Shoulder, Haze, 100 * Throw, 100 * InnerThrow);
    const TCHAR* Cmd = FarmArguments();
    State->Factors = FVector4f(!FParse::Param(Cmd, TEXT("NoFarmDirect")),
                              !FParse::Param(Cmd, TEXT("NoFarmBounce")),
                              !FParse::Param(Cmd, TEXT("NoFarmContact")),
                              !FParse::Param(Cmd, TEXT("NoFarmGlints")));
    State->Lanes = Data->Lanes.Num();
    Rated[0] = FVector3f(Rack.R, Rack.G, Rack.B);
    Rated[1] = FVector3f(Top.R, Top.G, Top.B);
    State->CeilingTint = Rated[1] * FVector3f(.93f, .95f, .99f) / FMath::Max(Top.B, UE_SMALL_NUMBER);
    // The full hall has a stronger direct beam. Keep the broad ceiling
    // return separate from it, including in the local reflection probes.
    if (State->bWholeSite)
    {
        State->CeilingTint *= .21f;
        const float Angle = FMath::DegreesToRadians(FarmSiteLight::HoodAngle);
        State->Hood = FVector2f(FMath::Tan(Angle), FarmSiteLight::HoodLengthCm * FMath::Cos(Angle));
    }
    const float TopCover = State->bWholeSite ? FarmSiteLight::TopCover : 1.f;
    auto& List = State->Description;
    for (const FFarmLane& Lane : Data->Lanes)
        List.Emplace(Lane.CenterY, float(Lane.First), float(Lane.Count),
                     FMath::Abs(Data->Strips[Lane.First].Face - Lane.CenterY));
    const int32 Stride = 3;
    int32 Offset = List.Num() + Data->Strips.Num() * Stride;
    Drivers.SetNumZeroed(Data->Strips.Num() * 2);
    const bool Reflected = State->Factors.W > 0 && !FParse::Param(Cmd, TEXT("DarkLens"));
    for (int32 I = 0; I < Data->Strips.Num(); ++I)
    {
        const FFarmStrip& S = Data->Strips[I];
        const float Pitch = S.Bays.Num() > 1 ? (S.Bays.Last().X - S.Bays[0].X) / (S.Bays.Num() - 1) : 0.f;
        List.Emplace(S.Y, S.Z, S.HalfSpan, S.Side);
        List.Emplace(S.Face, S.Lip, S.MinX, S.MaxX);
        List.Emplace(float(Offset), float(S.Bays.Num()), Pitch, S.Height);
        Offset += S.Bays.Num();
        const float Coverage = 100.f * S.RatedLength() / (S.MaxX - S.MinX);
        // The opal face and its reflection have the same radiance (cd/m²).
        const float Cover = Reflected ? 100.f * (S.Side ? Opal : TopCover) / S.Height : 0.f;
        Drivers[2*I + 1] = FVector4f(Coverage, 0, S.Depth, Cover);
    }
    // A custom aisle need not have the same number or pitch of shelves
    // on each side. The ceiling has no lip, so its two free coordinates
    // store the top of the negative and positive Y bank respectively.
    for (const FFarmLane& Lane : Data->Lanes)
    {
        const int32 CeilingIndex = Lane.First + Lane.Count - 1;
        const auto& Ceiling = Data->Strips[CeilingIndex];
        auto& Bounds = List[State->Lanes + CeilingIndex * Stride + 1];
        for (int32 G = Lane.First; G < CeilingIndex; ++G)
        {
            const auto& S = Data->Strips[G];
            float& Side = S.Side < 0 ? Bounds.X : Bounds.Y;
            Side = FMath::Max(Side, S.Z);
            Shadow.Group(G, FVector(.5 * (S.MinX + S.MaxX), S.Y, S.Z), 105, FVector(-S.Side, 0, 0),
                         S.HalfSpan, .5f * (S.MaxX - S.MinX),
                         FVector2f(FMath::Abs(S.Y - S.Face) - 5.75f, S.Z - S.Lip + 12.05f),
                         FVector2f((S.Y - Ceiling.Y) * S.Side, Ceiling.Z - S.Z));
        }
    }
    for (const auto& S : Data->Strips)
        for (const auto& B : S.Bays)
        {
            // Signed setback from the physical end plate to the lens.
            // Positive marks a fan on the west end, zero the sample kit.
            const float Inset = FMath::Max(0.f, .5f * (S.BayLength - B.Width));
            List.Emplace(B.X, B.Width * .5f, B.Loss, S.bWestFan ? Inset : -Inset);
        }
    UE_LOG(LogFarm, Display, TEXT("Raster deferred lanes=%d circuits=%d buffers=%d direct/bounce/contact/glints=%s"),
           State->Lanes, Data->Strips.Num(), List.Num(), *State->Factors.ToString());
}

void FFarmRaster::Set(int32 Index, float Value)
{
    const auto& S = Layout->Strips[Index];
    const FVector4f Driver(Rated[S.Side == 0] * Value, 1.f - FMath::SmoothStep(.38f, 1.f, Value));
    if (Driver != Drivers[2*Index])
    {
        Drivers[2*Index] = Driver;
        Drivers[2*Index+1].Y = Value;
        bDirty = true;
    }
}

float FFarmRaster::Power(int32 Index) const
{
    return Drivers.IsValidIndex(2*Index+1) ? Drivers[2*Index+1].Y : -1.f;
}

// The forward translucent pass cannot read our deferred GBuffer contribution.
// Integrate the same strip endpoints at the four moving shaft centres, then
// shade the actual surface normals in M_Optics and M_Shutter. Only game-thread
// layout, immutable installation parameters and current dimmers are read here.
void FFarmRaster::Aircraft(const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body,
                           const TMap<FString, TObjectPtr<UStaticMesh>>& Blades)
{
    Shadow.Aircraft(Body, Blades);
    if (!Layout || Layout->Lanes.IsEmpty() || State->Factors.X == 0.f) return;
    for (const auto& Blade : Blades)
    {
        auto* Part = Body.FindRef(Blade.Key).Get();
        if (!Part || !Part->IsVisible()) continue;
        const FVector3f P(Part->GetComponentLocation());
        const FFarmLane* First = nullptr;
        const FFarmLane* Other = nullptr;
        float Nearest = 1.e10f, Second = 1.e10f;
        for (const auto& Lane : Layout->Lanes)
        {
            const float Dist = FMath::Abs(P.Y - Lane.CenterY) -
                               FMath::Abs(Layout->Strips[Lane.First].Face - Lane.CenterY);
            if (Dist < Nearest)
            {
                Second = Nearest;
                Other = First;
                Nearest = Dist;
                First = &Lane;
            }
            else if (Dist < Second)
            {
                Second = Dist;
                Other = &Lane;
            }
        }
        if (!First) continue;
        const FFarmStrip& Face = Layout->Strips[First->First];
        const float Ends = FMath::SmoothStep(-60.f, 110.f, FMath::Max(Face.MinX - P.X, P.X - Face.MaxX));
        const float Shelter = FMath::SmoothStep(-22.f, 4.f, Nearest) * (1.f - Ends);
        const float Blend = .5f * (1.f - FMath::SmoothStep(0.f, FMath::Lerp(14.f, 93.f, Ends), Second - Nearest));
        const FVector3f Zero = FVector3f::ZeroVector;
        FVector3f RGB[3] = {Zero, Zero, Zero}, Dir[3] = {Zero, Zero, Zero};
        auto Gather = [&](const FFarmLane& Lane, float Weight)
        {
            for (int32 G = Lane.First; G < Lane.First + Lane.Count; ++G)
            {
                const FFarmStrip& S = Layout->Strips[G];
                const FVector4f W = Drivers[2*G];
                const float H = S.Z - P.Z;
                if (H <= 0.f || W.Y <= 0.f || S.Bays.IsEmpty()) continue;
                const bool Top = S.Side == 0.f;
                const float DX = FMath::Clamp(P.X, S.MinX, S.MaxX) - P.X;
                const float Into = (P.Y - S.Face) * S.Side;
                const float Reach = FMath::Max(S.MinX - P.X, P.X - S.MaxX);
                const float Edge = FMath::SmoothStep(0.f, 12.f, Reach);
                const float Gap = FMath::Max(0.f, -Into);
                const float LipHeight = P.Z - S.Lip;
                float Through = FMath::SmoothStep(-3.f, 1.f, LipHeight + .43f * Gap);
                if (State->bWholeSite && !Top && LipHeight < -6.f)
                {
                    const float Inset = FMath::Abs(S.Y - S.Face) + S.HalfSpan;
                    const float Clearance = LipHeight + H * Gap / FMath::Max(1.f, Gap + Inset);
                    Through = FMath::Lerp(Through, FMath::SmoothStep(3.f, 15.f, Clearance),
                                          FMath::SmoothStep(6.f, 18.f, -LipHeight));
                }
                const float Rear = FMath::SmoothStep(.53f * S.Depth, .85f * S.Depth, Into);
                float V = Top ? 1.f - .85f * Shelter : FMath::Lerp(Through, 1.f, Edge) * (1.f - Rear);
                if (Top && State->bWholeSite)
                {
                    const auto& Row = Layout->Strips[Lane.First];
                    const float Width = FMath::Abs(Row.Face - Lane.CenterY);
                    const float Depth = FMath::Min3(FMath::Abs(P.Y - Lane.CenterY) - Width,
                                                   P.X - Row.MinX, Row.MaxX - P.X);
                    const int32 Roof = State->Lanes + G * 3 + 1;
                    const float Deck = P.Y < Lane.CenterY ? State->Description[Roof].X : State->Description[Roof].Y;
                    const float Cut = FMath::Max(0.f, FMath::Abs(S.Y - P.Y) / H - State->Hood.X);
                    const float Below = 1.f - FMath::SmoothStep(Deck - 2.f, Deck + 3.f, P.Z);
                    V = (1.f - FMath::SmoothStep(-1.f, 11.f, Depth) * Below) *
                        FMath::Max(0.f, 1.f - Cut * State->Hood.Y / S.Height);
                }
                if (V <= 0.f) continue;
                const int32 Last = S.Bays.Num() - 1;
                const float Pitch = Last ? (S.Bays.Last().X - S.Bays[0].X) / Last : 1.f;
                // The translucent rotor pass uses the same end plate and
                // projected line limit as FarmStripLight on opaque parts.
                float Visible = 1.e10f;
                if (!Top && Reach > 0.f && S.Lip - P.Z > .01f && Through < 1.f)
                {
                    const float Inset = FMath::Max(0.f, .5f * (S.BayLength - S.Bays[0].Width));
                    const float Limit = FMath::Max(0.f, Reach - Inset) * H / (S.Lip - P.Z);
                    const float Extent = Reach + 2.f * FMath::Max(S.Bays[0].Width, Pitch);
                    const float Access = FMath::Max(.001f, FMath::Lerp(Through, 1.f, Edge));
                    Visible = FMath::Lerp(Limit, FMath::Max(Limit, Extent), Through / Access);
                }
                const int32 K = FMath::Clamp(FMath::RoundToInt((P.X - S.Bays[0].X) / FMath::Max(1.f, Pitch)), 0, Last);
                const int32 Slot = Top ? 2 : int32(S.Side > 0.f);
                for (int32 J = Top ? 0 : -1; J <= (Top ? 0 : 1); ++J)
                {
                    const float DY = S.Y + J * S.HalfSpan - P.Y;
                    const float D2 = DY*DY + H*H + .25f * S.Height*S.Height;
                    const float Range = Top ? 600.f : (J * S.Side < 0.f ? State->Optics.Z : State->Optics.W);
                    if (DX*DX + D2 >= Range*Range) continue;
                    const float Mask = FMath::Square(1.f - FMath::Square((DX*DX + D2) / (Range*Range)));
                    const float D = FMath::Sqrt(D2);
                    auto End = [D, Visible](float X)
                    {
                        const float U = FMath::Clamp(X, -Visible, Visible) / D;
                        return U / (1.f + U*U) + FMath::Atan(U);
                    };
                    float Span = 0.f;
                    for (int32 I = FMath::Max(0, K-1); I <= FMath::Min(Last, K+1); ++I)
                    {
                        const auto& B = S.Bays[I];
                        Span += .5f * (End(B.X-P.X + B.Width*.5f) - End(B.X-P.X - B.Width*.5f)) * (1.f - W.W * B.Loss);
                    }
                    const float E = Weight * V * (Top ? 200.f : 180.f) * H * Mask * FMath::Max(0.f, Span) / D2;
                    RGB[Slot] += FVector3f(W.X,W.Y,W.Z) * E;
                    Dir[Slot] += FVector3f(DX,DY,H).GetSafeNormal() * (E * W.Y);
                }
            }
        };
        Gather(*First, 1.f - Blend);
        if (Other && Blend > 0.f) Gather(*Other, Blend);

        // VectorParameter uses four slots even though only RGB is connected.
        float Data[25] = {};
        for (int32 I = 0; I < 3; ++I)
        {
            const FVector3f L = Dir[I].GetSafeNormal();
            for (int32 A = 0; A < 3; ++A)
            {
                Data[8*I+A] = RGB[I][A];
                Data[8*I+4+A] = L[A];
            }
            if (RGB[I].Y > 0.f) Data[24] = State->Factors.W;
        }
        Part->SetCustomPrimitiveDataFloatArray(0, TConstArrayView<float>(Data, UE_ARRAY_COUNT(Data)));
    }
}

void FFarmRaster::SetupView(FSceneViewFamily& Family, FSceneView& View)
{
    if (!Layout || (View.bIsSceneCapture && View.ShowOnlyPrimitives.IsSet())) return;
    // The base pass already contains projected shadows and contact lighting.
    // UE's static AO multiplies that whole result, even the direct light.
    // Only retain a small residual for unresolved creases.
    View.FinalPostProcessSettings.AmbientOcclusionStaticFraction *= .12f;
}

void FFarmRaster::BeginRenderViewFamily(FSceneViewFamily& Family)
{
    if (Layout && InstanceOcclusion) InstanceOcclusion->Update(Family, State);
    if (!Layout || !bDirty) return;
    bDirty = false;
    ENQUEUE_RENDER_COMMAND(FarmUpdateDrivers)([Render = State, Values = Drivers](FRHICommandListImmediate&) mutable
    {
        Render->Power = MoveTemp(Values);
        Render->Gain.SafeRelease();
        Render->Bounce.SafeRelease();
    });
}

void FFarmRaster::PreRenderView_RenderThread(FRDGBuilder& Graph, FSceneView& View)
{
    if (State->bGuardEdges && View.State && !View.bCameraCut && !View.bIsSceneCapture &&
        View.Family && View.Family->Views.Num() == 1 && View.Family->Views[0] == &View)
        GuardFarmHZB(Graph, View);
}

void FFarmRaster::Close()
{
    InstanceOcclusion.Reset();
    Shadow.Close();
    Layout.Reset();
    ENQUEUE_RENDER_COMMAND(FarmReleaseLights)([Render = State](FRHICommandListImmediate&)
    {
        Render->Power.Reset();
        Render->bGuardEdges = false;
        Render->Gain.SafeRelease();
        Render->Bounce.SafeRelease();
        Render->Coefficients.SafeRelease();
        Render->Geometry.SafeRelease();
    });
}

void FFarmRaster::PostRenderBasePassDeferred_RenderThread(FRDGBuilder& Graph, FSceneView& View,
    const FRenderTargetBindingSlots& Targets, TRDGUniformBufferRef<FSceneTextureUniformParameters>)
{
    FRenderState& R = *State;
    if (R.Power.IsEmpty() || !Targets[0].GetTexture() || !View.Family->EngineShowFlags.Lighting) return;
    // The rig editor stand shares the world, but lights its isolated model
    // with studio lights. In-scene lenses use a hidden list instead.
    if (View.bIsSceneCapture && View.ShowOnlyPrimitives.IsSet()) return;
    const auto* ShaderMap = GetGlobalShaderMap(View.GetShaderPlatform());
    if (!R.Geometry)
    {
        R.Geometry = Graph.ConvertToExternalBuffer(CreateStructuredBuffer(Graph, TEXT("Farm.Layout"),
            MakeConstArrayView(R.Description)));
        R.Coefficients = Graph.ConvertToExternalBuffer(CreateStructuredBuffer(Graph, TEXT("Farm.Coefficients"),
            MoveTemp(R.Upload)));
    }
    if (!R.Gain)
        R.Gain = Graph.ConvertToExternalBuffer(CreateStructuredBuffer(Graph, TEXT("Farm.Gain"),
            MakeConstArrayView(R.Power)));
    auto* Power = Graph.CreateSRV(Graph.RegisterExternalBuffer(R.Gain));
    auto* Geometry = Graph.CreateSRV(Graph.RegisterExternalBuffer(R.Geometry));
    if (!R.Bounce)
    {
        RDG_EVENT_SCOPE_STAT(Graph, FarmBounce, "FarmBounce");
        auto* Out = Graph.CreateTexture(FRDGTextureDesc::Create3D(R.Size, PF_FloatRGBA, FClearValueBinding::None,
            TexCreate_ShaderResource | TexCreate_UAV), TEXT("Farm.Bounce"));
        auto* CS = Graph.AllocParameters<FFarmTransferCS::FParameters>();
        CS->FarmSize = R.Size;
        CS->FarmAbscissa = FVector2f(R.Origin.X, R.Step.X);
        CS->FarmPower = Power;
        CS->FarmLayout = Geometry;
        CS->FarmLanes = R.Lanes;
        CS->FarmCoefficients = Graph.CreateSRV(Graph.RegisterExternalBuffer(R.Coefficients));
        CS->FarmBounceOut = Graph.CreateUAV(Out);
        TShaderMapRef<FFarmTransferCS> Shader(ShaderMap);
        FComputeShaderUtils::AddPass(Graph, RDG_EVENT_NAME("Mix farm circuits"), Shader, CS,
            FComputeShaderUtils::GetGroupCount(R.Size, FIntVector(4,4,4)));
        R.Bounce = Graph.ConvertToExternalTexture(Out);
    }
    auto* PS = Graph.AllocParameters<FFarmLightingPS::FParameters>();
    Shadow.Render(Graph, View, PS->Shadows, R.Power, R.Factors.X > 0);
    RDG_EVENT_SCOPE_STAT(Graph, FarmLighting, "FarmLighting");
    PS->View = View.ViewUniformBuffer;
    PS->SceneTextures = CreateSceneTextureUniformBuffer(Graph, View,
        ESceneTextureSetupMode::SceneDepth | ESceneTextureSetupMode::GBuffers);
    PS->FarmPower = Power;
    PS->FarmLayout = Geometry;
    PS->FarmIndirect = Graph.RegisterExternalTexture(R.Bounce);
    PS->FarmFilter = TStaticSamplerState<SF_Trilinear, AM_Clamp, AM_Clamp, AM_Clamp>::GetRHI();
    PS->FarmOrigin = R.Origin - R.Step * .5f;
    PS->FarmInverse = FVector3f(1.f) / (R.Step * FVector3f(R.Size));
    PS->FarmCeilingTint = R.CeilingTint;
    PS->FarmOptics = R.Optics;
    // VolumetricFog is a render-thread-safe FAutoConsoleVariableRef, with no typed console data.
    static const auto* Fog = IConsoleManager::Get().FindConsoleVariable(TEXT("r.VolumetricFog"));
    if (!View.Family->EngineShowFlags.Fog || (Fog && !Fog->GetInt())) PS->FarmOptics.Y = 0;
    PS->FarmFactors = R.Factors;
    PS->FarmProbes = R.Factors.W > 0 ? CVarFarmProbes.GetValueOnRenderThread() : 0;
    PS->FarmLanes = R.Lanes;
    PS->FarmWholeSite = R.bWholeSite;
    PS->FarmHood = R.Hood;
    PS->RenderTargets[0] = FRenderTargetBinding(Targets[0].GetTexture(), ERenderTargetLoadAction::ELoad);
    TShaderMapRef<FFarmLightingPS> Shader(ShaderMap);
    FPixelShaderUtils::AddFullscreenPass(Graph, ShaderMap, RDG_EVENT_NAME("Farm aisle lighting"), Shader, PS,
        UE::FXRenderingUtils::GetRawViewRectUnsafe(View),
        TStaticBlendState<CW_RGB, BO_Add, BF_One, BF_One>::GetRHI());
}
