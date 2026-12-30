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
public:
    class FAngular : SHADER_PERMUTATION_BOOL("FARM_ANGULAR");
    using FPermutationDomain = TShaderPermutationDomain<FAngular>;
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<uint>, FarmCoefficients)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmPower)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmLayout)
        SHADER_PARAMETER(int32, FarmLanes)
        SHADER_PARAMETER_RDG_TEXTURE_UAV(RWTexture3D<float4>, FarmBounceOut)
        SHADER_PARAMETER(FIntVector, FarmSize)
        SHADER_PARAMETER(uint32, FarmSparse)
        SHADER_PARAMETER(FVector2f, FarmAbscissa)
    END_SHADER_PARAMETER_STRUCT()

    static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& Params,
                                             FShaderCompilerEnvironment& Env)
    {
        FGlobalShader::ModifyCompilationEnvironment(Params, Env);
        Env.SetDefine(TEXT("FARM_INPUTS"), FFarmTransfer::Inputs);
    }
};

class FFarmBoundaryCS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmBoundaryCS);
    SHADER_USE_PARAMETER_STRUCT(FFarmBoundaryCS, FGlobalShader);
public:
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<uint>, FarmCoefficients)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmPower)
        SHADER_PARAMETER_RDG_TEXTURE_UAV(RWTexture2D<float4>, FarmBoundaryOut)
        SHADER_PARAMETER(FIntPoint, FarmBoundarySize)
        SHADER_PARAMETER(uint32, FarmBoundaryOffset)
        SHADER_PARAMETER(uint32, FarmSparse)
    END_SHADER_PARAMETER_STRUCT()

    static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& Params,
                                             FShaderCompilerEnvironment& Env)
    {
        FGlobalShader::ModifyCompilationEnvironment(Params, Env);
        Env.SetDefine(TEXT("FARM_INPUTS"), FFarmTransfer::Inputs);
        Env.SetDefine(TEXT("FARM_BOUNDARY"), 1);
    }
};
IMPLEMENT_GLOBAL_SHADER(FFarmBoundaryCS, "/Plugin/Strawberry/Private/FarmTransfer.usf", "FarmBoundaryCS", SF_Compute);

class FFarmLightingPS : public FGlobalShader
{
    DECLARE_GLOBAL_SHADER(FFarmLightingPS);
    SHADER_USE_PARAMETER_STRUCT(FFarmLightingPS, FGlobalShader);
public:
    class FLightPath : SHADER_PERMUTATION_INT("FARM_LIGHT_PATH", 8);
    using FPermutationDomain = TShaderPermutationDomain<FLightPath>;
    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_UNIFORM_BUFFER(FSceneTextureUniformParameters, SceneTextures)
        SHADER_PARAMETER_STRUCT_INCLUDE(FFarmShadowParameters, Shadows)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmPower)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<float4>, FarmLayout)
        SHADER_PARAMETER_RDG_TEXTURE(Texture3D, FarmIndirect)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D, FarmBoundary)
        SHADER_PARAMETER(FVector4f, FarmRoom)
        SHADER_PARAMETER(FVector4f, FarmSurfaceSize)
        SHADER_PARAMETER(FVector4f, FarmMovingXY)
        SHADER_PARAMETER(float, FarmMaxPath)
        SHADER_PARAMETER_SAMPLER(SamplerState, FarmFilter)
        SHADER_PARAMETER(FVector3f, FarmOrigin)
        SHADER_PARAMETER(FVector3f, FarmInverse)
        SHADER_PARAMETER(FVector3f, FarmCeilingTint)
        SHADER_PARAMETER(FVector4f, FarmOptics)
        SHADER_PARAMETER(FVector4f, FarmFactors)
        SHADER_PARAMETER(int32, FarmFloorReturn)
        SHADER_PARAMETER(int32, FarmLineEnergy)
        SHADER_PARAMETER(int32, FarmAreaShadow)
        SHADER_PARAMETER(int32, FarmSoftFloor)
        SHADER_PARAMETER(int32, FarmLeafBeam)
        SHADER_PARAMETER(int32, FarmExitCanopy)
        SHADER_PARAMETER(float, FarmUpChroma)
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
    bool bAngular = false;
    bool bSparse = false;
    bool bCanopyReturn = false;
    bool bAircraftOnly = false;
    bool bKeepStaticAO = false;
    bool bFloorReturn = false;
    bool bLineEnergy = false;
    bool bAreaShadow = false;
    bool bSoftFloor = false;
    bool bLeafBeam = false;
    bool bExitCanopy = false;
    float UpChroma = 1.f;
    FVector2f Hood = FVector2f::ZeroVector;
    TRefCountPtr<FRDGPooledBuffer> Coefficients, Geometry, Gain;
    FIntVector Surfaces = FIntVector::ZeroValue;
    FVector4f Room = FVector4f(0,0,0,0);
    float Height = 0, MaxPath = 0;
    uint32 VolumeWords = 0;
    TRefCountPtr<IPooledRenderTarget> Bounce, Boundary;
};

FFarmRaster::FFarmRaster(const FAutoRegister& Auto, UWorld* World, UTexture2D* Table, UTexture2D* Indices)
    : FWorldSceneViewExtension(Auto, World), State(MakeShared<FRenderState, ESPMode::ThreadSafe>())
{
    Shadow.Open(Table, Indices);
    State->bWholeSite = Indices != nullptr;
}

void FFarmRaster::Install(TSharedRef<FFarmTransfer> Data, FLinearColor Rack, FLinearColor Top,
                         float Shoulder, float Haze, float Throw, float InnerThrow, float Opal)
{
    Layout = Data;
    State->Upload = MoveTemp(Data->Weights);
    State->Size = Data->Size;
    State->bAngular = Data->bFlux;
    State->bSparse = Data->bAllCircuits;
    State->Surfaces = Data->Surfaces;
    State->Room = Data->Room;
    State->Height = Data->Height;
    State->VolumeWords = Data->VolumeWords();
    if (Data->bDirectField)
        for (const auto& S : Data->Strips)
            for (const auto& Bay : S.Bays)
            {
                const float Radius = S.Side ? FMath::Max(Data->ThrowCm.X, Data->ThrowCm.Y) : 600.f;
                // Radius is relative to the centre, not the endpoints of a tube.
                State->MaxPath = FMath::Max(State->MaxPath, Radius + .5f * (Bay.Width + S.Height) + 12.f);
            }
    State->Origin = Data->Origin;
    State->Step = Data->Step;
    State->Optics = FVector4f(Shoulder, Haze, 100 * Throw, 100 * InnerThrow);
    const TCHAR* Cmd = FarmArguments();
    const bool Fast = FarmFastSite();
    const bool BounceOnly = !Fast && FarmTraceTrial(TEXT("FarmBounceCache")) && !FarmTraceTrial(TEXT("FarmCircuitCache"));
    State->Factors = FVector4f(!BounceOnly && !FParse::Param(Cmd, TEXT("NoFarmDirect")),
                              !FParse::Param(Cmd, TEXT("NoFarmBounce")),
                              !FParse::Param(Cmd, TEXT("NoFarmContact")),
                              !FParse::Param(Cmd, TEXT("NoFarmGlints")));
    State->bCanopyReturn = BounceOnly && State->Factors.Y > 0 && FarmTraceTrial(TEXT("FarmCanopyReturn"));
    // Path 6 samples the directional field directly. The legacy canopy
    // aperture is unused, but the moving airframe still occludes the return.
    State->bAircraftOnly = State->bAngular && State->bCanopyReturn && FarmTraceTrial(TEXT("FarmFlightShadow"));
    State->bKeepStaticAO = Fast || (FarmTransferTrial() && FarmTraceTrial(TEXT("FarmStaticAO")));
    State->bFloorReturn = Fast || (FarmTransferTrial() && FarmTraceTrial(TEXT("FarmFloorReturn")));
    State->bLineEnergy = Fast || (FarmTraceTrial(TEXT("FarmCircuitCache")) && FarmTraceTrial(TEXT("FarmLineEnergy")));
    State->bAreaShadow = Fast && !FarmTraceTrial(TEXT("FarmFastHard"));
    State->bSoftFloor = Fast && !FarmTraceTrial(TEXT("FarmFastRawFloor"));
    State->bLeafBeam = Fast || (State->bLineEnergy && FarmTraceTrial(TEXT("FarmLeafBeam")));
    State->bExitCanopy = FarmTraceTrial(TEXT("FarmCircuitCache")) && FarmTraceTrial(TEXT("FarmExitCanopy"));
    if (Fast || (FarmTransferTrial() && FarmTraceTrial(TEXT("FarmUpChroma"))))
    {
        State->UpChroma = .12f;
        FParse::Value(Cmd, TEXT("LeafReturnChroma="), State->UpChroma);
        State->UpChroma = FMath::Clamp(State->UpChroma, 0.f, 1.f);
    }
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
    if (!State->bKeepStaticAO) View.FinalPostProcessSettings.AmbientOcclusionStaticFraction *= .12f;
}

void FFarmRaster::BeginRenderViewFamily(FSceneViewFamily& Family)
{
    if (!Layout || !bDirty) return;
    bDirty = false;
    ENQUEUE_RENDER_COMMAND(FarmUpdateDrivers)([Render = State, Values = Drivers](FRHICommandListImmediate&) mutable
    {
        Render->Power = MoveTemp(Values);
        Render->Gain.SafeRelease();
        Render->Bounce.SafeRelease();
        Render->Boundary.SafeRelease();
    });
}

void FFarmRaster::Close()
{
    Shadow.Close();
    Layout.Reset();
    ENQUEUE_RENDER_COMMAND(FarmReleaseLights)([Render = State](FRHICommandListImmediate&)
    {
        Render->Power.Reset();
        Render->Gain.SafeRelease();
        Render->Bounce.SafeRelease();
        Render->Boundary.SafeRelease();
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
        FIntVector Size = R.Size;
        if (R.bAngular) Size.Z *= 6;
        auto* Out = Graph.CreateTexture(FRDGTextureDesc::Create3D(Size, PF_FloatRGBA, FClearValueBinding::None,
            TexCreate_ShaderResource | TexCreate_UAV), TEXT("Farm.Bounce"));
        auto* CS = Graph.AllocParameters<FFarmTransferCS::FParameters>();
        CS->FarmSize = R.Size;
        CS->FarmSparse = R.bSparse;
        CS->FarmAbscissa = FVector2f(R.Origin.X, R.Step.X);
        CS->FarmPower = Power;
        CS->FarmLayout = Geometry;
        CS->FarmLanes = R.Lanes;
        CS->FarmCoefficients = Graph.CreateSRV(Graph.RegisterExternalBuffer(R.Coefficients));
        CS->FarmBounceOut = Graph.CreateUAV(Out);
        FFarmTransferCS::FPermutationDomain Mode;
        Mode.Set<FFarmTransferCS::FAngular>(R.bAngular);
        TShaderMapRef<FFarmTransferCS> Shader(ShaderMap, Mode);
        FComputeShaderUtils::AddPass(Graph, RDG_EVENT_NAME("Mix farm circuits"), Shader, CS,
            FComputeShaderUtils::GetGroupCount(R.Size, FIntVector(4,4,4)));
        R.Bounce = Graph.ConvertToExternalTexture(Out);
    }
    if (R.Surfaces.X && !R.Boundary)
    {
        RDG_EVENT_SCOPE_STAT(Graph, FarmBounce, "FarmBoundary");
        const FIntPoint Size(R.Surfaces.X, R.Surfaces.Y + 4 * R.Surfaces.Z);
        auto* Out = Graph.CreateTexture(FRDGTextureDesc::Create2D(Size, PF_FloatRGBA, FClearValueBinding::None,
            TexCreate_ShaderResource | TexCreate_UAV), TEXT("Farm.Boundary"));
        auto* CS = Graph.AllocParameters<FFarmBoundaryCS::FParameters>();
        CS->FarmBoundarySize = Size;
        CS->FarmBoundaryOffset = R.VolumeWords;
        CS->FarmSparse = R.bSparse;
        CS->FarmPower = Power;
        CS->FarmCoefficients = Graph.CreateSRV(Graph.RegisterExternalBuffer(R.Coefficients));
        CS->FarmBoundaryOut = Graph.CreateUAV(Out);
        TShaderMapRef<FFarmBoundaryCS> Shader(ShaderMap);
        FComputeShaderUtils::AddPass(Graph, RDG_EVENT_NAME("Mix farm boundary irradiance"), Shader, CS,
            FComputeShaderUtils::GetGroupCount(Size, FIntPoint(8,8)));
        R.Boundary = Graph.ConvertToExternalTexture(Out);
    }
    auto* PS = Graph.AllocParameters<FFarmLightingPS::FParameters>();
    if (R.Boundary)
    {
        PS->FarmBoundary = Graph.RegisterExternalTexture(R.Boundary);
        PS->FarmRoom = R.Room;
        PS->FarmSurfaceSize = FVector4f(R.Surfaces.X, R.Surfaces.Y, R.Surfaces.Z, R.Height);
        PS->FarmMovingXY = Shadow.MovingBounds_RenderThread();
        PS->FarmMaxPath = R.MaxPath;
    }
    Shadow.Render(Graph, View, PS->Shadows, R.Power, R.Factors.X > 0 || R.bCanopyReturn, R.bAircraftOnly);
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
    PS->FarmFloorReturn = R.bFloorReturn;
    PS->FarmLineEnergy = R.bLineEnergy;
    PS->FarmAreaShadow = R.bAreaShadow;
    PS->FarmSoftFloor = R.bSoftFloor;
    PS->FarmLeafBeam = R.bLeafBeam;
    PS->FarmExitCanopy = R.bExitCanopy;
    PS->FarmUpChroma = R.UpChroma;
    PS->FarmProbes = R.Factors.W > 0 ? CVarFarmProbes.GetValueOnRenderThread() : 0;
    PS->FarmLanes = R.Lanes;
    PS->FarmWholeSite = R.bWholeSite;
    PS->FarmHood = R.Hood;
    PS->RenderTargets[0] = FRenderTargetBinding(Targets[0].GetTexture(), ERenderTargetLoadAction::ELoad);
    // Keep the ordinary raster path free of experimental register pressure.
    // Compile a smaller leaf-aperture shader for the GI-only experiment.
    int32 Path = 0;
    if (R.bCanopyReturn || R.bFloorReturn || R.bLineEnergy || R.bExitCanopy || R.UpChroma < 1.f)
        Path = (R.bCanopyReturn ? 2 : 1) + (R.UpChroma < 1.f ? 2 : 0);
    if (R.bAngular) Path = R.Factors.X > 0 ? (R.Boundary ? 7 : 5) : 6;
    FFarmLightingPS::FPermutationDomain Permutation;
    Permutation.Set<FFarmLightingPS::FLightPath>(Path);
    TShaderMapRef<FFarmLightingPS> Shader(ShaderMap, Permutation);
    FPixelShaderUtils::AddFullscreenPass(Graph, ShaderMap, RDG_EVENT_NAME("Farm aisle lighting"), Shader, PS,
        UE::FXRenderingUtils::GetRawViewRectUnsafe(View),
        TStaticBlendState<CW_RGB, BO_Add, BF_One, BF_One>::GetRHI());
}
