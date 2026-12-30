// A product view rendered on demand. Stand lights have
// a short throw and the scene capture sees only the detached aircraft.
#include "FarmTurntable.h"
#include "FarmIndicator.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Materials/Material.h"
#include "ProceduralMeshComponent.h"

namespace
{
const FVector StandCenter(0, 5000, 200); // Outside the sample; no light reaches the bay.
}

bool FFarmTurntable::Open(UWorld& World, const FString& Folder, const FString& Model, UMaterialInterface* LoadedSkin)
{
    auto* Actor = World.SpawnActor<AActor>();
    if (!Actor) return false;
    Stand = Actor;
    if (!LoadModel(*Actor, Folder, Model, StandCenter, LoadedSkin))
    {
        Close();
        return false;
    }
    auto Source = [&](FVector Pos, float Power, FLinearColor Color)
    {
        auto* Lamp = NewObject<URectLightComponent>(Actor);
        Lamp->SetWorldLocationAndRotation(StandCenter+Pos, (-Pos).Rotation());
        Lamp->SetIntensityUnits(ELightUnits::Candelas);
        Lamp->SetIntensity(Power);
        Lamp->SetSourceWidth(98);
        Lamp->SetSourceHeight(50);
        Lamp->SetAttenuationRadius(290);
        Lamp->SetLightColor(Color);
        Lamp->SetCastShadows(false);
        Lamp->RegisterComponent();
    };
    Source({118,-65,90}, 940, {1,.93f,.85f});
    Source({-25,105,47}, 435, {.78f,.88f,1});
    Source({-117,-61,32}, 880, {.72f,.83f,1});
    Source({8,-10,-107}, 175, {.88f,.90f,1});
    // A low strip light is reflected by the vertical sensor windows.
    Source({117,-108,-55}, 43, {.82f,.91f,1});

    Capture = NewObject<USceneCaptureComponent2D>(Actor);
    Capture->bCaptureEveryFrame = false;
    Capture->bCaptureOnMovement = false;
    // A view state is needed for manual exposure on on-demand scene captures.
    Capture->bAlwaysPersistRenderingState = true;
    Capture->bUseRayTracingIfEnabled = false;
    Capture->CaptureSource = SCS_FinalColorLDR;
    Capture->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList;
    Capture->ShowOnlyActorComponents(Actor);
    Capture->FOVAngle = 42;
    Capture->MaxViewDistanceOverride = 300;
    Capture->SetShowFlagSettings({
        {TEXT("Translucency"),true}, {TEXT("SeparateTranslucency"),true},
        {TEXT("MotionBlur"),false}, {TEXT("DepthOfField"),false}, {TEXT("TemporalAA"),false},
        {TEXT("Fog"),false}, {TEXT("Bloom"),false}, {TEXT("SkyAtmosphere"),false}
    });
    auto& Post = Capture->PostProcessSettings;
    Post.bOverride_AutoExposureMethod = true;
    Post.AutoExposureMethod = AEM_Manual;
    Post.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
    Post.AutoExposureApplyPhysicalCameraExposure = false;
    Post.bOverride_AutoExposureBias = true;
    Post.AutoExposureBias = -9.f;
    Post.bOverride_bMegaLights = true;
    Post.bMegaLights = false;
    Post.bOverride_DynamicGlobalIlluminationMethod = true;
    Post.DynamicGlobalIlluminationMethod = EDynamicGlobalIlluminationMethod::None;
    Post.bOverride_ReflectionMethod = true;
    Post.ReflectionMethod = EReflectionMethod::None;
    Capture->PostProcessBlendWeight = 1;
    auto* Image = NewObject<UTextureRenderTarget2D>(Capture);
    Image->InitCustomFormat(1680, 990, PF_B8G8R8A8, false);
    Image->UpdateResourceImmediate(true);
    Capture->TextureTarget = Image;
    Capture->RegisterComponent();
    Brush.DrawAs = ESlateBrushDrawType::Image;
    Brush.SetResourceObject(Image);
    Brush.SetImageSize(FVector2f(1680,990));
    Reset();
    return true;
}

void FFarmTurntable::Close()
{
    PartMap.Reset();
    Shapes.Reset();
    Brush.SetResourceObject(nullptr);
    if (Stand.IsValid()) Stand->Destroy();
    Stand.Reset();
    Capture = nullptr;
    Backdrop = nullptr;
    Beacon.Reset();
}

void FFarmTurntable::Reset()
{
    Azimuth = 32;
    Elevation = 31;
    Distance = 139;
    bAuto = false;
    Dirty = 10;
}

void FFarmTurntable::Update(float Delta)
{
    if (!Stand.IsValid()) return;
    if (bAuto)
    {
        Azimuth = FRotator::NormalizeAxis(Azimuth + Delta * 16);
        Dirty = FMath::Max(Dirty,1);
    }
    if (Beacon.IsValid() && Beacon->Refresh()) Dirty = FMath::Max(Dirty,1);
    if (!Dirty) return;
    // Keep the last redraw pending while first-use shaders or PSOs compile.
    // Otherwise a missing translucent section can persist until the next drag.
    if (Dirty == 1 && !bAuto)
    {
        TInlineComponentArray<UStaticMeshComponent*> Parts(Stand.Get());
        for (const auto* Part : Parts)
        {
            if (Part->IsPSOPrecaching()) return;
#if WITH_EDITOR
            for (auto* Material : Part->GetMaterials())
                if (Material && Material->GetMaterial()->IsCompiling()) return;
#endif
        }
    }
    --Dirty;
    const FVector Ray = FRotator(Elevation, Azimuth, 0).Vector();
    Backdrop->SetWorldLocationAndRotation(StandCenter - Ray * 66, Ray.Rotation());
    Capture->SetWorldLocationAndRotation(StandCenter + Ray * Distance, (-Ray).Rotation());
    Capture->CaptureScene();
}

void FFarmTurntable::Rotate(float DX, float DY)
{
    bAuto = false;
    Azimuth = FRotator::NormalizeAxis(Azimuth - DX * .35f);
    Elevation = FMath::Clamp(Elevation + DY * .35f,-86.f,86.f);
    Dirty = FMath::Max(Dirty,1);
}

void FFarmTurntable::Zoom(float Ticks)
{
    Distance = FMath::Clamp(Distance * FMath::Pow(.9f,Ticks),52.f,210.f);
    Dirty = FMath::Max(Dirty,1);
}

bool FFarmTurntable::Project(const FVector& Point, FVector2f& UV) const
{
    if (!Stand.IsValid() || !Capture || !Capture->TextureTarget) return false;
    const FVector Local = Capture->GetComponentTransform().InverseTransformPosition(StandCenter + Point);
    if (Local.X < 1) return false;
    const double Aspect = double(Capture->TextureTarget->SizeX) / Capture->TextureTarget->SizeY;
    const double Scale = .5 / (Local.X * FMath::Tan(FMath::DegreesToRadians(.5 * Capture->FOVAngle)));
    UV = FVector2f(.5 + Scale * Local.Y, .5 - Scale * Aspect * Local.Z);
    return !UV.ContainsNaN();
}

bool FFarmTurntable::Unproject(const FVector2f& UV, FVector& Eye, FVector& Direction) const
{
    if (!Stand.IsValid() || !Capture || !Capture->TextureTarget) return false;
    const double Aspect = double(Capture->TextureTarget->SizeX) / Capture->TextureTarget->SizeY;
    const double Span = 2 * FMath::Tan(FMath::DegreesToRadians(.5 * Capture->FOVAngle));
    Eye = Capture->GetComponentLocation() - StandCenter;
    Direction = Capture->GetComponentQuat().RotateVector(
        FVector(1, Span * (UV.X - .5), Span * (.5 - UV.Y) / Aspect)).GetSafeNormal();
    return true;
}

// A runtime static mesh can discard its CPU indices in a cooked build. Keep
// only opaque studio triangles, grouped in small bounds, for the lifetime of
// the hangar. This never enables collision in the simulator.
void FFarmTurntable::CacheTriangles(const FString& Part, const FProcMeshSection& Section)
{
    auto& Mesh = Shapes.Add(Part);
    Mesh.Vertices.Reserve(Section.ProcVertexBuffer.Num());
    for (const auto& V : Section.ProcVertexBuffer) Mesh.Vertices.Add(FVector3f(V.Position));
    const auto& Index = Section.ProcIndexBuffer;
    for (int32 I = 0; I + 2 < Index.Num(); I += 3)
    {
        if (Section.ProcVertexBuffer[Index[I]].UV3.Y == 7) continue;
        if (Mesh.Indices.Num() % FStudioMesh::Chunk == 0) Mesh.Bounds.Emplace(ForceInit);
        Mesh.Indices.Append(Index.GetData() + I, 3);
        for (int32 J = I; J < I + 3; ++J) Mesh.Bounds.Last() += FVector(Mesh.Vertices[Index[J]]);
    }
}

void FFarmTurntable::PosePart(const FString& Part, const FTransform& Pose)
{
    UStaticMeshComponent* Component = PartMap.FindRef(Part);
    if (!Stand.IsValid() || !Component) return;
    const FVector Centre = StandCenter + Pose.GetTranslation();
    if (Component->GetComponentLocation().Equals(Centre, .0001) &&
        Component->GetComponentQuat().Equals(Pose.GetRotation(), .00001)) return;
    Component->SetWorldLocationAndRotation(Centre, Pose.GetRotation());
    Dirty = FMath::Max(Dirty, 1);
}

bool FFarmTurntable::Trace(const FVector& From, const FVector& To, FVector& Hit, FString& Name,
                           const FString& Ignore) const
{
    if (!Stand.IsValid()) return false;
    double Best = FVector::DistSquared(From, To);
    bool Found = false;
    for (const auto& Pair : Shapes)
    {
        const auto* Part = PartMap.FindRef(Pair.Key);
        if (!Part || Pair.Key == Ignore) continue;
        const auto& Pose = Part->GetComponentTransform();
        const FVector Start = Pose.InverseTransformPosition(StandCenter + From);
        const FVector End = Pose.InverseTransformPosition(StandCenter + To);
        const auto& Mesh = Pair.Value;
        const auto& V = Mesh.Vertices;
        const auto& Indices = Mesh.Indices;
        for (int32 I = 0; I < Mesh.Bounds.Num(); ++I)
        {
            if (!FMath::LineBoxIntersection(Mesh.Bounds[I], Start, End, End - Start)) continue;
            const int32 Limit = FMath::Min((I + 1) * FStudioMesh::Chunk, Indices.Num());
            for (int32 J = I * FStudioMesh::Chunk; J < Limit; J += 3)
            {
                FVector Point, Normal;
                if (!FMath::SegmentTriangleIntersection(Start, End, FVector(V[Indices[J]]),
                    FVector(V[Indices[J+1]]), FVector(V[Indices[J+2]]), Point, Normal)) continue;
                const double D = FVector::DistSquared(Start, Point);
                if (D >= Best) continue;
                Best = D;
                Hit = Pose.TransformPosition(Point) - StandCenter;
                Name = Pair.Key;
                Found = true;
            }
        }
    }
    return Found;
}

bool FFarmTurntable::Intersects(const FVector& Centre, double Radius, FString& Name, const FString& Ignore) const
{
    if (!Stand.IsValid()) return false;
    for (const auto& Pair : Shapes)
    {
        const auto* Part = PartMap.FindRef(Pair.Key);
        if (!Part || Pair.Key == Ignore) continue;
        const FVector P = Part->GetComponentTransform().InverseTransformPosition(StandCenter + Centre);
        const auto& Mesh = Pair.Value;
        const auto& V = Mesh.Vertices;
        const auto& Indices = Mesh.Indices;
        for (int32 I = 0; I < Mesh.Bounds.Num(); ++I)
        {
            if (Mesh.Bounds[I].ComputeSquaredDistanceToPoint(P) > Radius * Radius) continue;
            const int32 Limit = FMath::Min((I + 1) * FStudioMesh::Chunk, Indices.Num());
            for (int32 J = I * FStudioMesh::Chunk; J < Limit; J += 3)
            {
                const FVector A(V[Indices[J]]), B(V[Indices[J+1]]), C(V[Indices[J+2]]);
                if (FVector::CrossProduct(B-A, C-A).IsNearlyZero()) continue;
                const FVector Q = FMath::ClosestPointOnTriangleToPoint(P, A, B, C);
                if (FVector::DistSquared(P, Q) > Radius * Radius) continue;
                Name = Pair.Key;
                return true;
            }
        }
    }
    return false;
}
