// Decode the shared metre-scale Rig prototypes. Preserve UV1 for every instance.
#include "FarmMode.h"
#include "FarmNanite.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Components/PointLightComponent.h"
#include "Components/RectLightComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Texture2D.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonSerializer.h"

namespace
{
constexpr int32 TableWidth = 256; // Matches Canopy.ush and Rig.LUT_WIDTH.
constexpr int32 Columns = 14; // Position, normal, UV0, UV1, lever and surface ID.

FVector FromENU(const float* V)
{
    return FVector(V[0], -V[1], V[2]);
}

// The GLB winding maps to UE's clockwise winding after the Y reflection.
bool DecodeMesh(const FJsonObject& Info, const TArray<uint8>& Data, FProcMeshSection& Section)
{
    const int32 Offset = Info.GetIntegerField(TEXT("offset"));
    const int32 Vertices = Info.GetIntegerField(TEXT("vertices"));
    const int32 Indices = Info.GetIntegerField(TEXT("indices"));
    if (Offset < 0 || Offset % 4 || Vertices <= 0 || Indices <= 0 || Indices % 3 ||
        Offset + int64(Vertices) * Columns * 4 + int64(Indices) * 4 > Data.Num()) return false;
    const float* V = reinterpret_cast<const float*>(Data.GetData() + Offset);
    Section.ProcVertexBuffer.SetNum(Vertices);
    for (FProcMeshVertex& Vertex : Section.ProcVertexBuffer)
    {
        Vertex.Position = 100 * FromENU(V);
        Vertex.Normal = FromENU(V + 3);
        FVector Tangent, Other;
        Vertex.Normal.FindBestAxisVectors(Tangent, Other);
        Vertex.Tangent = FProcMeshTangent(Tangent, false);
        Vertex.UV0 = FVector2D(V[6], V[7]);
        Vertex.UV1 = FVector2D(V[8], V[9]);
        Vertex.UV2 = FVector2D(V[10], V[11]);
        Vertex.UV3 = FVector2D(V[12], V[13]);
        Section.SectionLocalBox += Vertex.Position;
        V += Columns;
    }
    Section.ProcIndexBuffer.Append(reinterpret_cast<const uint32*>(V), Indices);
    for (uint32 Index : Section.ProcIndexBuffer)
        if (Index >= uint32(Vertices)) return false;
    return true;
}
}

// Load only local simulation assets. All distances are converted once at this boundary.
bool AFarmMode::Import(const FString& Folder)
{
    FString Json;
    TArray<uint8> Data;
    TSharedPtr<FJsonObject> Scene;
    const FString Geometry = FParse::Param(FCommandLine::Get(), TEXT("Detail")) ? Folder / TEXT("detail") : Folder;
    if (!FFileHelper::LoadFileToString(Json, *(Geometry / TEXT("scene.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Scene) ||
        !FFileHelper::LoadFileToArray(Data, *(Geometry / TEXT("geometry.bin")))) return false;
    UMaterialInterface* Solid = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Farm.M_Farm"));
    UMaterialInterface* Plant = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Plant.M_Plant"));
    if (!Solid || !Plant) return false;
    const float Half = Scene->GetNumberField(TEXT("half_width"));
    Organs = Scene->GetIntegerField(TEXT("organ_count"));
    if (Organs <= 0 || Organs > 1000000) return false;
    const int32 Rows = FMath::DivideAndRoundUp(Organs, TableWidth);
    Motion.SetNumZeroed(TableWidth * Rows);
    Table = UTexture2D::CreateTransient(TableWidth, Rows, PF_A32B32G32R32F);
    Table->SRGB = false;
    Table->Filter = TF_Nearest;
    Table->UpdateResource();

    TArray<FProcMeshSection> Meshes;
    for (const auto& Value : Scene->GetArrayField(TEXT("meshes")))
    {
        if (!DecodeMesh(*Value->AsObject(), Data, Meshes.AddDefaulted_GetRef())) return false;
    }
    const bool Slice = FParse::Param(FCommandLine::Get(), TEXT("Slice"));
    const bool LeafShadows = !FParse::Param(FCommandLine::Get(), TEXT("NoLeafShadows"));
    TMap<FString, UTexture2D*> Textures;
    TMap<FString, UMaterialInstanceDynamic*> Rigid;
    TArray<uint8> Baked;
    int32 ShadeIndex = 0;
    if (FParse::Param(FCommandLine::Get(), TEXT("Baked")) &&
        !FFileHelper::LoadFileToArray(Baked, *(Folder / TEXT("static.bin")))) return false;
#if WITH_EDITOR
    TMap<int32, UStaticMesh*> Racks;
    const bool Nanite = FParse::Param(FCommandLine::Get(), TEXT("RackNanite"));
#endif
    int32 Total = 0, Blocks = 0;
    for (const auto& Value : Scene->GetArrayField(TEXT("parts")))
    {
        const FJsonObject& Part = *Value->AsObject();
        const FString Id = Part.GetStringField(TEXT("name"));
        const auto& C = Part.GetArrayField(TEXT("center"));
        const FVector Center(C[0]->AsNumber(), -C[1]->AsNumber(), C[2]->AsNumber());
        const bool Aircraft = Part.GetBoolField(TEXT("body"));
        const int32 Begin = Part.GetIntegerField(TEXT("begin"));
        const int32 Count = Part.GetIntegerField(TEXT("count"));
        const int32 Mesh = Part.GetIntegerField(TEXT("mesh"));
        if (!Meshes.IsValidIndex(Mesh) || Begin < 0 || Count < 0 || int64(Begin) + Count > Organs) return false;
        // Rigid beds span the entire hall. Keep their structure in the short prototype.
        if (Count && Slice && (Center.X < 4 || Center.X > 10)) continue;
        const FString Image = Part.GetStringField(TEXT("texture"));
        if (Image != FPaths::GetCleanFilename(Image)) return false;
        UMaterialInstanceDynamic* Material = Count ? nullptr : Rigid.FindRef(Image);
        if (!Material)
        {
            const FString Base = FPaths::GetBaseFilename(Image);
            const FString Fine = Base + TEXT("-fine.png");
            const FString Relief = Base + TEXT("-relief.png");
            const bool Detailed = FPaths::FileExists(Folder / Fine);
            auto Load = [&](const FString& Key, bool SRGB) -> UTexture2D*
            {
                UTexture2D*& Tex = Textures.FindOrAdd(Key);
                if (!Tex)
                {
                    Tex = FImageUtils::ImportFileAsTexture2D(Folder / Key);
                    if (Tex)
                    {
                        Tex->SRGB = SRGB;
                        Tex->AddressX = Tex->AddressY = TA_Clamp;
                        Tex->UpdateResource();
                    }
                }
                return Tex;
            };
            UTexture2D* Color = Load(Detailed ? Fine : Image, true);
            if (!Color) return false;
            Material = UMaterialInstanceDynamic::Create(Count ? Plant : Solid, this);
            Material->SetTextureParameterValue(TEXT("Atlas"), Color);
            if (Detailed)
            {
                UTexture2D* Layer = Load(Relief, false);
                if (!Layer) return false;
                Material->SetTextureParameterValue(TEXT("Relief"), Layer);
            }
            else
            {
                static constexpr uint8 Pixel[] = {0, 145, 128, 255};
                UTexture2D* Flat = UTexture2D::CreateTransient(1, 1, PF_B8G8R8A8, NAME_None, Pixel);
                Flat->SRGB = false;
                Flat->UpdateResource();
                Material->SetTextureParameterValue(TEXT("Relief"), Flat);
            }
            Material->SetScalarParameterValue(TEXT("Aisle"), Half);
            Material->SetScalarParameterValue(TEXT("Pitch"), Scene->GetNumberField(TEXT("pitch")));
            Material->SetScalarParameterValue(TEXT("Lip"), Scene->GetNumberField(TEXT("first_lip")));
            if (Count)
            {
                Material->SetTextureParameterValue(TEXT("Motion"), Table);
                Material->SetScalarParameterValue(TEXT("First"), Begin);
                ++Blocks;
            }
            else Rigid.Add(Image, Material);
        }
        FProcMeshSection& Section = Meshes[Mesh];
        if (!Baked.IsEmpty() && !Aircraft && !Count)
        {
            // Static irradiance is per instance. A shared prototype is copied at registration.
            if (Section.ProcVertexBuffer.Num() > Baked.Num() - ShadeIndex) return false;
            for (auto& V : Section.ProcVertexBuffer)
            {
                const uint8 AO = Baked[ShadeIndex++];
                V.Color = FColor(AO, AO, AO, 255);
            }
        }
#if WITH_EDITOR
        if (Nanite && !Aircraft && !Count && Image == TEXT("hall.jpg"))
        {
            UStaticMesh*& Rack = Racks.FindOrAdd(Mesh);
            if (!Rack || !Baked.IsEmpty()) Rack = BuildRackMesh(Section, Material->GetMaterial());
            if (!Rack) return false;
            auto* Static = NewObject<UStaticMeshComponent>(this);
            Static->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Static->SetStaticMesh(Rack);
            Static->SetMaterial(0, Material);
            Static->SetWorldLocation(100 * Center);
            Static->RegisterComponent();
            Total += Section.ProcIndexBuffer.Num() / 3;
            continue;
        }
#endif
        auto* Component = NewObject<UProceduralMeshComponent>(this);
        Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Component->SetCastShadow(!Count || LeafShadows);
        Component->SetProcMeshSection(0, Meshes[Mesh]);
        Component->SetMaterial(0, Material);
        Component->SetWorldLocation(100 * Center);
        if (Count) Component->SetBoundsScale(1.2f);
        Component->RegisterComponent();
        if (Aircraft)
        {
            Body.Add(Id, Component);
            Pivots.Add(Id, 100 * Center);
        }
        Total += Meshes[Mesh].ProcIndexBuffer.Num() / 3;
    }
    if (ShadeIndex != Baked.Num()) return false;
    UE_LOG(LogFarm, Display, TEXT("Baked rigid vertices=%d"), ShadeIndex);
#if WITH_EDITOR
    UE_LOG(LogFarm, Display, TEXT("Nanite rigid prototypes=%d"), Racks.Num());
#endif
    Lighting(Half);
    UE_LOG(LogFarm, Display, TEXT("Imported %d triangles, %d organs, %d blocks, %d aircraft nodes, %d textures"),
           Total, Organs, Blocks, Body.Num(), Textures.Num());
    return Body.Num() == 6;
}

// Local lights complement the strip field. Do not bake moving objects into a lightmap.
void AFarmMode::Lighting(float Half)
{
    for (int32 X = -1; X <= 31; X += 2)
    {
        auto* Light = NewObject<UPointLightComponent>(this);
        Light->SetWorldLocation(FVector(100 * X, 0, 324));
        Light->SetMobility(EComponentMobility::Movable);
        Light->SetIntensityUnits(ELightUnits::Candelas);
        Light->SetIntensity(4.8f);
        Light->SetAttenuationRadius(420);
        Light->SetSourceRadius(6);
        Light->SetSourceLength(130);
        Light->SetCastShadows(false);
        Light->SetLightColor(FLinearColor(.84f,.90f,1.0f));
        Light->RegisterComponent();
    }
    // Cool spill from the two stacks lifts the motor housings and carbon guards.
    for (int32 X = 0; X < 32; X += 2)
    {
        auto* Fill = NewObject<UPointLightComponent>(this);
        Fill->SetWorldLocation(FVector(X * 100, (X % 4 ? -1 : 1) * (100 * Half - 9), 183));
        Fill->SetMobility(EComponentMobility::Movable);
        Fill->SetIntensityUnits(ELightUnits::Candelas);
        Fill->SetIntensity(.86f);
        Fill->SetSourceLength(129);
        Fill->SetSourceRadius(12);
        Fill->SetAttenuationRadius(215);
        Fill->SetCastShadows(false);
        Fill->SetLightColor(FLinearColor(.86f,.95f,1.f));
        Fill->RegisterComponent();
    }
    // Extend the two close-up fixtures along the aisle in the highest quality
    // preset. Fade distant shadow maps independently for each observer.
    const bool AisleShadows = FParse::Param(FCommandLine::Get(), TEXT("AisleShadows"));
    for (int32 X = AisleShadows ? 225 : 625; X <= (AisleShadows ? 3025 : 625); X += 400)
    {
        for (int32 Side : {-1, 1})
        {
            auto* Key = NewObject<URectLightComponent>(this);
            Key->SetWorldLocationAndRotation(FVector(X, Side * (100 * Half - 17), 275), FRotator(-78, Side * 90, 0));
            Key->SetMobility(EComponentMobility::Movable);
            Key->SetIntensityUnits(ELightUnits::Candelas);
            Key->SetIntensity(3.8f);
            Key->SetSourceWidth(154);
            Key->SetSourceHeight(7);
            Key->SetAttenuationRadius(335);
            if (AisleShadows)
            {
                Key->SetMaxDrawDistance(800);
                Key->SetMaxDistanceFadeRange(200);
            }
            Key->SetCastShadows(true);
            Key->SetLightColor(FLinearColor(1.f, .94f, .97f));
            Key->RegisterComponent();
        }
    }
}
