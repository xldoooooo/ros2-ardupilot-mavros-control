// Decode the shared metre-scale Rig prototypes. Preserve UV1 for every instance.
#include "FarmMode.h"
#include "LabRoom.h"
#include "FarmRaster.h"
#include "FarmExplore.h"
#include "FarmTwin.h"
#include "FarmLibrary.h"
#include "FarmSite.h"
#include "FarmProfile.h"
#include "FarmNanite.h"
#include "FarmMesh.h"
#include "FarmTurntable.h"
#include "FarmIndicator.h"
#include "ImageCore.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "StaticMeshResources.h"
#include "Dom/JsonObject.h"
#include "Engine/Texture2D.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonSerializer.h"

namespace FarmLibrary
{
constexpr int32 TableWidth = 256; // Matches Canopy.ush and Rig.LUT_WIDTH.
constexpr int32 Columns = 14; // Position, normal, UV0, UV1, lever and surface ID.

bool IsFruitLens(const FString& Lens)
{
    return Lens == TEXT("berries") || Lens == TEXT("calyx") || Lens == TEXT("seeds") ||
           Lens == TEXT("skin") || Lens == TEXT("truss") || Lens == TEXT("portrait") ||
           Lens == TEXT("harvest");
}

FVector FromENU(const float* V)
{
    return FVector(V[0], -V[1], V[2]);
}

// The GLB winding maps to UE's clockwise winding after the Y reflection.
bool DecodeMesh(const FJsonObject& Info, const TArray64<uint8>& Data, FProcMeshSection& Section, int64 Base)
{
    // Individual patches use 32-bit indices. Their combined archive can exceed 2 GiB.
    int64 Offset;
    if (!Info.TryGetNumberField(TEXT("offset"), Offset)) return false;
    if (Offset < Base) return false;
    Offset -= Base;
    const int32 Vertices = Info.GetIntegerField(TEXT("vertices"));
    const int32 Indices = Info.GetIntegerField(TEXT("indices"));
    if (Offset < 0 || Offset % 4 || Vertices <= 0 || Indices <= 0 || Indices % 3 ||
        int64(Vertices) * Columns * 4 + int64(Indices) * 4 > Data.Num() - Offset) return false;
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

namespace FarmLibrary
{
// The package contains no cooked farm textures. Supply real linear-light mips for
// oblique trays and shrinking foliage, stopping before neighbouring tiles bleed.
UTexture2D* LoadTexture(const FString& Path, bool SRGB, bool Atlas)
{
    FImage Pixels;
    if (!FImageUtils::LoadImage(*Path, Pixels)) return nullptr;
    Pixels.GammaSpace = SRGB ? EGammaSpace::sRGB : EGammaSpace::Linear;
    Pixels.ChangeFormat(ERawImageFormat::BGRA8, Pixels.GammaSpace);
    UTexture2D* Texture = UTexture2D::CreateTransient(Pixels.SizeX, Pixels.SizeY, PF_B8G8R8A8, NAME_None, Pixels.RawData);
    if (!Texture) return nullptr;
    Texture->SRGB = SRGB;
    // Preserve the diode pitch and slab grain under highly oblique views.
    Texture->LODGroup = TEXTUREGROUP_World;
    Texture->Filter = Atlas ? TF_Default : TF_Trilinear;
    Texture->AddressX = Texture->AddressY = TA_Clamp;
    if (Atlas)
    {
        // The 8 x 8 atlases have a 2.5% border. Keep at least 32 texels per cell.
        const int32 MinWidth = Pixels.SizeX == Pixels.SizeY ? 256 : 128;
        while (Pixels.SizeX > MinWidth && Pixels.SizeY > 64)
        {
            FImageCore::ResizeImageInPlace(Pixels, Pixels.SizeX / 2, Pixels.SizeY / 2);
            auto* Mip = new FTexture2DMipMap();
            Mip->SizeX = Pixels.SizeX;
            Mip->SizeY = Pixels.SizeY;
            Mip->SizeZ = 1;
            Mip->BulkData.Lock(LOCK_READ_WRITE);
            void* Ptr = Mip->BulkData.Realloc(Pixels.RawData.Num());
            FMemory::Memcpy(Ptr, Pixels.RawData.GetData(), Pixels.RawData.Num());
            Mip->BulkData.Unlock();
            Texture->GetPlatformData()->Mips.Add(Mip);
        }
    }
    Texture->UpdateResource();
    return Texture;
}

// UV0 moves to a 4096x2048 tile per ripeness. UV1 is always the physics binding.
void BerryUV(FProcMeshSection& Section)
{
    for (auto& Vertex : Section.ProcVertexBuffer)
    {
        if (Vertex.UV3.Y != 4) continue;
        const FVector2D P = Vertex.UV0 * 8;
        const int32 U = FMath::FloorToInt(P.X);
        const int32 V = FMath::FloorToInt(P.Y);
        const int32 Cell = V * 8 + U == 24 ? 3 : V * 8 + U - 52;
        Vertex.UV0 = .5 * FVector2D(P.X - U + (Cell % 2), P.Y - V + (Cell / 2));
    }
}

// Separate the rotating solid blades and the exposure-integrated translucent surface.
FProcMeshSection Subset(const FProcMeshSection& Source, int32 Slot)
{
    FProcMeshSection Out;
    TArray<int32> Remap;
    Remap.Init(INDEX_NONE, Source.ProcVertexBuffer.Num());
    for (uint32 Id : Source.ProcIndexBuffer)
    {
        const auto& V = Source.ProcVertexBuffer[Id];
        const int32 Kind = int32(V.UV3.Y);
        if (Kind != Slot) continue;
        if (Remap[Id] == INDEX_NONE)
        {
            Remap[Id] = Out.ProcVertexBuffer.Add(V);
            Out.SectionLocalBox += V.Position;
        }
        Out.ProcIndexBuffer.Add(Remap[Id]);
    }
    return Out;
}

UTexture2D* StateTable(int32 Rows)
{
    UTexture2D* Result = UTexture2D::CreateTransient(TableWidth, Rows, PF_A32B32G32R32F);
    Result->SRGB = false;
    Result->Filter = TF_Nearest;
    Result->UpdateResource();
    return Result;
}
}

namespace FarmLibrary
{
// Keep the solid spinning hardware in the same shaft frame as its blade carrier.
// The covered material is evaluated once on entry to a closed, outward-facing shell.
UStaticMesh* BuildExposedRotor(const FProcMeshSection& Source, UMaterialInterface* Skin,
                               UMaterialInstanceDynamic* Film, bool Resin)
{
    struct FKnot { double Radius; FVector4f Value; };
    TArray<FKnot> Knots;
    for (const auto& V : Source.ProcVertexBuffer)
    {
        // UV1 on the positive X meridian is (-centre, half-chord), in blade periods.
        if (V.UV3.Y == 8 && V.Position.X > 0 && FMath::Abs(V.Position.Y) < 1.e-6)
            Knots.Add({V.Position.X * 10, FVector4f(-V.UV1.X, V.UV1.Y, V.UV2.X * 1000, V.UV2.Y * 1000)});
    }
    if (Knots.Num() < 2 || !Film || !Skin) return nullptr;
    Knots.Sort([](const FKnot& A, const FKnot& B) { return A.Radius < B.Radius; });
    const double Start = Knots[0].Radius, End = Knots.Last().Radius;
    if (!(End > Start && Start > 0)) return nullptr;
    constexpr int32 Entries = 256;
    TArray<FVector4f> Values;
    Values.Reserve(Entries);
    int32 J = 1;
    double Extent = 0;
    for (int32 I = 0; I < Entries; ++I)
    {
        const double Radius = FMath::Lerp(Start, End, I / double(Entries - 1));
        while (J + 1 < Knots.Num() && Knots[J].Radius < Radius) ++J;
        const FKnot& A = Knots[J-1];
        const FKnot& B = Knots[J];
        if (!(B.Radius > A.Radius)) return nullptr;
        const float U = float((Radius - A.Radius) / (B.Radius - A.Radius));
        const FVector4f Value = A.Value + U * (B.Value - A.Value);
        Values.Add(Value);
        Extent = FMath::Max(Extent, double(FMath::Max(FMath::Abs(Value.Z), FMath::Abs(Value.W))));
    }
    if (!(Extent > 0)) return nullptr;
    const TConstArrayView64<uint8> Bytes(reinterpret_cast<const uint8*>(Values.GetData()),
                                        Values.Num() * sizeof(FVector4f));
    auto* Profile = UTexture2D::CreateTransient(Entries, 1, PF_A32B32G32R32F, NAME_None, Bytes);
    if (!Profile) return nullptr;
    Profile->SRGB = false;
    Profile->Filter = TF_Bilinear;
    Profile->AddressX = Profile->AddressY = TA_Clamp;
    Profile->UpdateResource();
    Film->SetTextureParameterValue(TEXT("Profile"), Profile);
    Film->SetScalarParameterValue(TEXT("Resin"), Resin ? 1.f : 0.f);
    const double HalfZ = FMath::CeilToDouble(Extent + .2);
    Film->SetScalarParameterValue(TEXT("HalfZ"), float(HalfZ));

    FProcMeshSection Carrier;
    TArray<int32> Remap;
    Remap.Init(INDEX_NONE, Source.ProcVertexBuffer.Num());
    for (uint32 Id : Source.ProcIndexBuffer)
    {
        const auto& V = Source.ProcVertexBuffer[Id];
        if (V.UV3.Y != 9) continue;
        const int32 Tile = FMath::FloorToInt(V.UV0.X * 8) + 8 * FMath::FloorToInt(V.UV0.Y * 8);
        if (Tile == 46) continue; // Only the three wings become part of the shutter integral.
        if (Remap[Id] == INDEX_NONE)
        {
            Remap[Id] = Carrier.ProcVertexBuffer.Add(V);
            if (Resin) Carrier.ProcVertexBuffer.Last().UV3.Y = 1;
            Carrier.SectionLocalBox += V.Position;
        }
        Carrier.ProcIndexBuffer.Add(Remap[Id]);
    }
    if (Carrier.ProcIndexBuffer.IsEmpty() || Carrier.ProcIndexBuffer.Num() % 3) return nullptr;
    // FLU millimetres in UV1/2. A constant basis recovers shaft-local viewing rays
    // after the component transform, including inversion and a moving observer.
    auto Add = [&](double X, double Y, double Z) -> uint32
    {
        auto& V = Carrier.ProcVertexBuffer.AddDefaulted_GetRef();
        V.Position = FVector(X, -Y, Z) * .1;
        V.Normal = FVector::UpVector;
        V.Tangent = FProcMeshTangent(FVector::ForwardVector, false);
        V.UV0 = FVector2D(6.5,5.5) / 8;
        V.UV1 = FVector2D(X, Y);
        V.UV2 = FVector2D(Z, End);
        V.UV3 = FVector2D(Start, 8);
        Carrier.SectionLocalBox += V.Position;
        return Carrier.ProcVertexBuffer.Num() - 1;
    };
    const uint32 Bottom = Add(0, 0, -HalfZ);
    const uint32 Top = Add(0, 0, HalfZ);
    constexpr uint32 Sides = 96;
    const double R = End / FMath::Cos(UE_DOUBLE_PI / Sides) + .001;
    for (uint32 I = 0; I < Sides; ++I)
    {
        const double Angle = I * (2 * UE_DOUBLE_PI / Sides);
        const double X = R * FMath::Cos(Angle), Y = R * FMath::Sin(Angle);
        Add(X, Y, -HalfZ);
        Add(X, Y, HalfZ);
    }
    for (uint32 I = 0; I < Sides; ++I)
    {
        const uint32 A = Top + 1 + 2 * I;
        const uint32 B = Top + 1 + 2 * ((I + 1) % Sides);
        Carrier.ProcIndexBuffer.Append({Bottom, B, A, Top, A+1, B+1, A, B, B+1, A, B+1, A+1});
    }
    UStaticMesh* Rotor = BuildFarmMesh({&Carrier}, Skin, 8, Film);
    if (!Rotor) return nullptr;
    // The bounding volume is not an opaque rotor. Keep the hardware's
    // shadows, but exclude the view-dependent shutter integral from TLAS.
    for (auto& Section : Rotor->GetRenderData()->LODResources[0].Sections)
    {
        if (Section.MaterialIndex != 1) continue;
        Section.bCastShadow = false;
        Section.bVisibleInRayTracing = false;
    }
    return Rotor;
}

struct FAircraftNode
{
    FString Id;
    FVector Pivot;
    UStaticMesh* Mesh;
    TArray<TPair<FVector, bool>> Indicators;

    UFarmIndicator* MountIndicators(UStaticMeshComponent& Part, bool Studio) const
    {
        UFarmIndicator* Beacon = nullptr;
        for (const auto& Lens : Indicators)
        {
            auto* Light = NewObject<UFarmIndicator>(Part.GetOwner());
            Light->Mount(Part, Lens.Key, Lens.Value, Studio);
            if (Lens.Value) Beacon = Light;
        }
        return Beacon;
    }
};

// Read only body sections. A native 01 has solid blades, without the extra
// shutter geometry of the presentation sample and the 03 / 04 packs.
bool ReadAircraft(AActor& Owner, const FString& Folder, const FString& Model,
                  UMaterialInterface* Skin, TArray<FAircraftNode>& Result, FVector Studio = FVector::ZeroVector,
                  FFarmTurntable* StudioModel = nullptr,
                  TMap<FString, TObjectPtr<UStaticMesh>>* Films = nullptr, bool VerifyTwin = false)
{
    if (Model != TEXT("01") && Model != TEXT("03") && Model != TEXT("04")) return false;
    const bool Original = Model == TEXT("01");
    const bool Native01 = VerifyTwin && Original;
    const FString Root = Native01 ? Folder : Original ? Folder / TEXT("sample") : Folder / TEXT("aircraft") / Model;
    TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*(Root / TEXT("geometry.bin"))));
    FString Json;
    TSharedPtr<FJsonObject> Scene;
    if (!File || !FFileHelper::LoadFileToString(Json, *(Root / TEXT("scene.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Scene) || !Scene) return false;
    FString Declared;
    if (!Original && (!Scene->TryGetStringField(TEXT("model"), Declared) || Declared != Model)) return false;
    if (VerifyTwin && !FFarmTwin::VerifyAircraft(*Scene, *File, Original)) return false;
    auto* Optic = LoadObject<UMaterialInterface>(nullptr, Original ?
        TEXT("/Game/Farm/M_Glass.M_Glass") : TEXT("/Game/Farm/M_Optics.M_Optics"));
    if (!Optic || !Skin) return false;
    UMaterialInterface* Cover = Optic;
    UMaterialInterface* Resin = nullptr;
    if (!Original)
    {
        auto* Propeller = UMaterialInstanceDynamic::Create(Optic, &Owner);
        Propeller->SetScalarParameterValue(TEXT("Resin"), 1);
        Propeller->SetScalarParameterValue(TEXT("Gloss"), .14f);
        Resin = Propeller;
        if (!Studio.IsZero())
        {
            auto* Front = UMaterialInstanceDynamic::Create(Optic, &Owner);
            Front->SetVectorParameterValue(TEXT("StudioOrigin"), Studio);
            Propeller->SetVectorParameterValue(TEXT("StudioOrigin"), Studio);
            Cover = Front;
        }
    }
    const auto& Meshes = Scene->GetArrayField(TEXT("meshes"));
    TSet<FString> Expected = {TEXT("airframe"),TEXT("gimbal"),TEXT("rotor1"),TEXT("rotor2"),
                              TEXT("rotor3"),TEXT("rotor4")};
    if (Model == TEXT("04")) Expected.Add(TEXT("gimbal2"));
    int64 Read = 0;
    for (const auto& V : Scene->GetArrayField(TEXT("parts")))
    {
        const auto& Part = *V->AsObject();
        if (!Part.GetBoolField(TEXT("body"))) continue;
        const int32 Index = Part.GetIntegerField(TEXT("mesh"));
        if (!Meshes.IsValidIndex(Index)) return false;
        const auto& Info = *Meshes[Index]->AsObject();
        int64 Base;
        if (!Info.TryGetNumberField(TEXT("offset"), Base)) return false;
        const int64 Size = int64(Info.GetIntegerField(TEXT("vertices"))) * Columns * 4 +
                           int64(Info.GetIntegerField(TEXT("indices"))) * 4;
        if (Size <= 0 || Base < 0 || Size > File->TotalSize() - Base) return false;
        TArray64<uint8> Bytes;
        Bytes.SetNumUninitialized(Size);
        File->Seek(Base);
        File->Serialize(Bytes.GetData(), Size);
        FProcMeshSection Section;
        if (File->IsError() || !DecodeMesh(Info, Bytes, Section, Base)) return false;
        const FString Id = Part.GetStringField(TEXT("name"));
        if (!Expected.Remove(Id)) return false;
        const bool Rotor = Id.StartsWith(TEXT("rotor"));
        if (Rotor && Films && !Native01)
        {
            auto* Shutter = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Shutter.M_Shutter"));
            if (!Shutter) return false;
            auto* Material = UMaterialInstanceDynamic::Create(Shutter, &Owner);
            for (const TCHAR* Param : {TEXT("Atlas"), TEXT("Relief")})
            {
                UTexture* Texture = nullptr;
                if (!Skin->GetTextureParameterValue(FMaterialParameterInfo(Param), Texture) || !Texture) return false;
                Material->SetTextureParameterValue(Param, Texture);
            }
            auto* Blur = BuildExposedRotor(Section, Skin, Material, !Original);
            if (!Blur) return false;
            Films->Add(Id, Blur);
        }
        if (Rotor && !Native01) Section = Subset(Section, 9);
        if (StudioModel) StudioModel->CacheTriangles(Id, Section);
        if (Rotor && !Original)
        {
            // Only the three resin wings use a translucent section. The hub,
            // spokes and shaft nut are in the same moving mesh but stay solid.
            for (auto& Vertex : Section.ProcVertexBuffer)
            {
                const int32 Tile = FMath::FloorToInt(Vertex.UV0.X*8) + 8*FMath::FloorToInt(Vertex.UV0.Y*8);
                Vertex.UV3.Y = Tile == 46 ? 7 : 1;
            }
        }
        auto* Mesh = Rotor && Original ? BuildFarmMesh({&Section}, Skin)
                                       : BuildFarmMesh({&Section}, Skin, 7, Rotor ? Resin : Cover);
        if (!Mesh) return false;
        const auto& XYZ = Part.GetArrayField(TEXT("center"));
        if (XYZ.Num() != 3) return false;
        const FVector Pivot = 100 * FVector(XYZ[0]->AsNumber(), -XYZ[1]->AsNumber(), XYZ[2]->AsNumber());
        if (Pivot.ContainsNaN()) return false;
        auto& Node = Result.Add_GetRef({Id, Pivot, Mesh, {}});
        if (!Original && Id == TEXT("airframe"))
        {
            // One cap centre per lens in airframe03.py. Move 1 mm clear of the glass.
            for (const auto& Vertex : Section.ProcVertexBuffer)
                if (Vertex.UV3.X == 1 && (Vertex.UV3.Y == 14 || Vertex.UV3.Y == 15))
                    Node.Indicators.Emplace(Vertex.Position + .1 * Vertex.Normal, Vertex.UV3.Y == 15);
        }
        Read += Size;
    }
    UE_LOG(LogFarm, Display, TEXT("Aircraft %s read %lld bytes for %d components"), *Model, Read, Result.Num());
    return Expected.IsEmpty();
}
}

using namespace FarmLibrary;

bool FFarmTurntable::LoadModel(AActor& Owner, const FString& Folder, const FString& Model, const FVector& Center,
                              UMaterialInterface* Skin)
{
    if (!Skin)
    {
        auto* Solid = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Farm.M_Farm"));
        UTexture2D* Atlas = LoadTexture(Folder / TEXT("aircraft-fine.png"), true, true);
        UTexture2D* Relief = LoadTexture(Folder / TEXT("aircraft-relief.png"), false, true);
        if (!Solid || !Atlas || !Relief) return false;
        auto* StudioSkin = UMaterialInstanceDynamic::Create(Solid, &Owner);
        StudioSkin->SetTextureParameterValue(TEXT("Atlas"), Atlas);
        StudioSkin->SetTextureParameterValue(TEXT("Relief"), Relief);
        Skin = StudioSkin;
    }
    TArray<FAircraftNode> Nodes;
    if (!ReadAircraft(Owner, Folder, Model, Skin, Nodes, Center, this)) return false;
    for (const auto& Node : Nodes)
    {
        auto* Item = NewObject<UStaticMeshComponent>(&Owner);
        Item->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Item->SetVisibleInRayTracing(false);
        Item->SetStaticMesh(Node.Mesh);
        Item->SetMaterial(0, Skin);
        Item->SetWorldLocation(Center + Node.Pivot);
        Item->RegisterComponent();
        if (!Node.Indicators.IsEmpty()) Beacon = Node.MountIndicators(*Item, true);
        PartMap.Add(Node.Id, Item);
    }
    // A matte sweep behind the model gives clear parts an opaque background
    // at every elevation, including views straight up through the propellers.
    FProcMeshSection Sweep;
    for (int32 I = 0; I < 4; ++I)
    {
        auto& Corner = Sweep.ProcVertexBuffer.AddDefaulted_GetRef();
        Corner.Position = FVector(0, I & 1 ? 128 : -128, I & 2 ? 92 : -92);
        Corner.Normal = FVector::ForwardVector;
        Corner.Tangent = FProcMeshTangent(FVector::RightVector, false);
        Corner.UV0 = FVector2D(6.5,.5) / 8; // Charcoal tile.
        Sweep.SectionLocalBox += Corner.Position;
    }
    Sweep.ProcIndexBuffer = {0,2,1, 2,3,1};
    Backdrop = NewObject<UStaticMeshComponent>(&Owner);
    Backdrop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Backdrop->SetVisibleInRayTracing(false);
    Backdrop->SetCastShadow(false);
    Backdrop->SetStaticMesh(BuildFarmMesh({&Sweep}, Skin));
    Backdrop->RegisterComponent();
    return true;
}

bool FFarmSite::Airframe(AFarmMode& Owner, UMaterialInterface* Skin)
{
    return Owner.InstallAirframe(DataRoot / TEXT("fuyang"), Skin);
}

bool AFarmMode::InstallAirframe(const FString& Folder, UMaterialInterface* Skin, const FString& Model)
{
    TArray<FAircraftNode> Nodes;
    const bool Native01 = Twin && Model == TEXT("01");
    if (!ReadAircraft(*this, Folder, Model, Skin, Nodes,
                      FVector::ZeroVector, nullptr, &Discs, Twin.IsValid())) return false;
    for (const auto& Node : Nodes)
    {
        auto* Part = NewObject<UStaticMeshComponent>(this);
        Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Part->SetStaticMesh(Node.Mesh);
        if (Node.Id.StartsWith(TEXT("rotor"))) Blades.Add(Node.Id, Node.Mesh);
        else Part->SetMaterial(0, Skin);
        Part->RegisterComponent();
        Node.MountIndicators(*Part, false);
        Body.Add(Node.Id, Part);
        Pivots.Add(Node.Id, Node.Pivot);
    }
    AirframeId = Model;
    return (Native01 || Discs.Num() == 4) && Body.Num() == (Model == TEXT("04") ? 7 : 6);
}

// Commit stationary and moving geometry, including model-specific hardware, together.
bool AFarmMode::SelectAirframe(const FString& Model)
{
    if (Model == AirframeId) return true;
    const bool Site = Explore && Explore->Site;
    if ((!Site && (!bSample || Farm != TEXT("fuyang"))) || bResearch || !Body.Contains(TEXT("airframe"))) return false;
    auto* Skin = Body[TEXT("airframe")]->GetMaterial(0);
    TArray<FAircraftNode> Nodes;
    const FString Folder = Site ? Explore->Site->DataRoot / TEXT("fuyang") : AircraftFolder;
    TMap<FString, TObjectPtr<UStaticMesh>> NewDiscs;
    if (!ReadAircraft(*this, Folder, Model, Skin, Nodes, FVector::ZeroVector, nullptr, &NewDiscs)
        || NewDiscs.Num() != 4) return false;
    for (const auto& Node : Nodes)
        if (Node.Id.StartsWith(TEXT("rotor")) && !Pivots[Node.Id].Equals(Node.Pivot,.001)) return false;
    Discs = MoveTemp(NewDiscs);
    for (auto& Pair : Body)
    {
        // DestroyComponent otherwise detaches the lights at the old pose.
        TArray<USceneComponent*> Attachments;
        Pair.Value->GetChildrenComponents(false, Attachments);
        for (auto* Child : Attachments)
            if (Child->IsA<UFarmIndicator>()) Child->DestroyComponent();
        Pair.Value->DestroyComponent();
    }
    Body.Reset();
    Pivots.Reset();
    for (const auto& Node : Nodes)
    {
        auto* Item = NewObject<UStaticMeshComponent>(this);
        Item->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Item->SetStaticMesh(Node.Mesh);
        if (Node.Id.StartsWith(TEXT("rotor"))) Blades.Add(Node.Id, Node.Mesh);
        else Item->SetMaterial(0, Skin);
        Item->RegisterComponent();
        Node.MountIndicators(*Item, false);
        Body.Add(Node.Id, Item);
        Pivots.Add(Node.Id, Node.Pivot);
    }
    AirframeId = Model;
    UE_LOG(LogFarm, Display, TEXT("Installed airframe %s, %d nodes"), *AirframeId, Body.Num());
    ResetViewHistory();
    return true;
}

// Load only local simulation assets. All distances are converted once at this boundary.
bool AFarmMode::Import(const FString& Folder)
{
    if (Twin && Twin->IsSketch()) return true; // The first complete packet owns the simplified room.
    if (Explore && Explore->Site) return Explore->Site->Import(*this);
    if (Explore && Explore->Lab)
    {
        auto* Solid = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Farm/M_Farm.M_Farm"));
        auto* Atlas = LoadTexture(Folder / TEXT("aircraft-fine.png"), true, true);
        auto* Relief = LoadTexture(Folder / TEXT("aircraft-relief.png"), false, true);
        if (!Solid || !Atlas || !Relief) return false;
        auto* Skin = UMaterialInstanceDynamic::Create(Solid, this);
        Skin->SetTextureParameterValue(TEXT("Atlas"), Atlas);
        Skin->SetTextureParameterValue(TEXT("Relief"), Relief);
        LayoutHash = TEXT("lab-v1");
        int32 Hidden = 0;
        for (int32 I = 0; I < 12; ++I) if (!Explore->LabVisible(I)) Hidden |= 1 << I;
        return InstallAirframe(Folder, Skin) && Explore->Lab->Build(*this, Replay, Hidden);
    }
    FString Json;
    TArray64<uint8> Data;
    TSharedPtr<FJsonObject> Scene;
    const TCHAR* Cmd = FarmArguments();
    const FString Geometry = bSample ? Folder / TEXT("sample") : bShowcase ? Folder / TEXT("detail") : Folder;
    if (!FFileHelper::LoadFileToString(Json, *(Geometry / TEXT("scene.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Scene) ||
        !FFileHelper::LoadFileToArray(Data, *(Geometry / TEXT("geometry.bin")))) return false;
    LayoutHash.Reset();
    Scene->TryGetStringField(TEXT("layout_hash"), LayoutHash);
    if (Twin && !Twin->BindScene(Folder, Scene, Data)) return false;
    auto MaterialAt = [](const FString& Label)
    {
        return LoadObject<UMaterialInterface>(nullptr, *(TEXT("/Game/Farm/M_") + Label + TEXT(".M_") + Label));
    };
    auto* Solid = MaterialAt(TEXT("Farm"));
    auto* Plant = MaterialAt(TEXT("Plant"));
    auto* Berry = MaterialAt(TEXT("Berry"));
    auto* Glass = MaterialAt(TEXT("Glass"));
    auto* Disc = MaterialAt(TEXT("Shutter"));
    if (!Solid || !Plant || !Berry || !Glass || !Disc) return false;
    Organs = Scene->GetIntegerField(TEXT("organ_count"));
    if (Organs <= 0 || Organs > 1000000) return false;
    const int32 Rows = FMath::DivideAndRoundUp(Organs, TableWidth);
    Motion.SetNumZeroed(TableWidth * Rows);
    Table = StateTable(Rows);
    Previous = StateTable(Rows);
    if (bSample && FarmRaster())
        Lighting.Raster = FSceneViewExtensions::NewExtension<FFarmRaster>(GetWorld(), Table.Get(), nullptr);

    const auto& Descriptions = Scene->GetArrayField(TEXT("meshes"));
    TArray<FProcMeshSection> Meshes;
    Meshes.SetNum(Descriptions.Num());
    auto Retrieve = [&](int32 Index) -> FProcMeshSection*
    {
        if (!Meshes.IsValidIndex(Index)) return nullptr;
        auto& Section = Meshes[Index];
        if (!Section.ProcVertexBuffer.Num() && !DecodeMesh(*Descriptions[Index]->AsObject(), Data, Section))
            return nullptr;
        return &Section;
    };
    const bool LeafShadows = !FParse::Param(Cmd, TEXT("NoLeafShadows"));
    const bool Cards = bShowcase && FParse::Param(Cmd, TEXT("SurfaceCards"));
    int32 CardCount = 0;
    // Sub-pixel achenes belong in the packed atlas during a walk or an inspection.
    // Only load their tessellated prototype and large texture for close photography.
    bool Relief = FParse::Param(Cmd, TEXT("FruitRelief"));
    for (const FString& Lens : Shots)
        Relief |= IsFruitLens(Lens);
    const bool HiFruit = bShowcase && (Relief || IsFruitLens(View)) &&
                         FPaths::FileExists(Folder / TEXT("berries-fine.png"));
    const bool TrackWind = FParse::Param(Cmd, TEXT("RayWind")) || FParse::Param(Cmd, TEXT("Mega")) ||
                           FParse::Param(Cmd, TEXT("PathReference")) ||
                           FParse::Param(Cmd, TEXT("RayShadows")) || FParse::Param(Cmd, TEXT("Lumen")) ||
                           FParse::Param(Cmd, TEXT("LumenReflections"));
    const bool AlwaysUpdate = FParse::Param(Cmd, TEXT("RayWind"));
    if (TrackWind && !AlwaysUpdate) OrganPatch.Init(INDEX_NONE, Organs);
    TMap<int32, TSet<int32>> PatchJoints;
    TMap<int32, UStaticMesh*> Patches;
    TMap<FString, UTexture2D*> Textures;
    TMap<FString, UMaterialInstanceDynamic*> Surfaces;
    float LeafScatter = 1, LeafCool = 0, LeafSpecular = .17f, Wear = 0;
    if (bShowcase)
    {
        FParse::Value(Cmd, TEXT("LeafScatter="), LeafScatter);
        FParse::Value(Cmd, TEXT("LeafCool="), LeafCool);
        FParse::Value(Cmd, TEXT("LeafSpecular="), LeafSpecular);
        FParse::Value(Cmd, TEXT("Wear="), Wear);
        UE_LOG(LogFarm, Display, TEXT("Foliage transmission=%.2f cool=%.2f specular=%.3f"),
               LeafScatter, LeafCool, LeafSpecular);
    }
    auto MakeSurface = [&](UMaterialInterface* Parent, const FString& Image, int32 Instance)
        -> UMaterialInstanceDynamic*
    {
        const FString Key = FString::Printf(TEXT("%s:%s:%d"), *Parent->GetName(), *Image, Instance);
        if (auto* Cached = Surfaces.FindRef(Key)) return Cached;
        const FString Base = FPaths::GetBaseFilename(Image);
        const bool Atlas = Base == TEXT("hall") || Base == TEXT("aircraft") || Base == TEXT("berries")
                           || (bShowcase && Base == TEXT("slab"));
        auto Load = [&](const FString& File, bool SRGB)
        {
            UTexture2D*& Texture = Textures.FindOrAdd(File);
            if (!Texture) Texture = LoadTexture(Folder / File, SRGB, Atlas);
            return Texture;
        };
        UTexture2D* Color = Load(Atlas ? Base + TEXT("-fine.png") : Image, true);
        if (!Color) return nullptr;
        auto* Material = UMaterialInstanceDynamic::Create(Parent, this);
        Material->SetTextureParameterValue(TEXT("Atlas"), Color);
        if (bShowcase && Base == TEXT("hall") && Parent == Solid)
        {
            Material->SetScalarParameterValue(TEXT("Hall"), Farm == TEXT("jiande") ? 1.6f : 1.f);
            Material->SetScalarParameterValue(TEXT("Wear"), Wear);
        }
        UTexture2D* Layer = nullptr;
        if (Atlas) Layer = Load(Base + TEXT("-relief.png"), false);
        else
        {
            UTexture2D*& Flat = Textures.FindOrAdd(TEXT("_flat"));
            if (!Flat)
            {
                static constexpr uint8 Pixel[] = {0, 145, 128, 255};
                Flat = UTexture2D::CreateTransient(1, 1, PF_B8G8R8A8, NAME_None, Pixel);
                Flat->SRGB = false;
                Flat->UpdateResource();
            }
            Layer = Flat;
        }
        if (!Layer) return nullptr;
        Material->SetTextureParameterValue(TEXT("Relief"), Layer);
        if (Parent == Plant || Parent == Berry)
        {
            Material->SetScalarParameterValue(TEXT("Exhibit"), bShowcase ? 1.f : 0.f);
            if (bShowcase && Parent == Plant)
            {
                Material->SetScalarParameterValue(TEXT("LeafSpecular"), LeafSpecular);
                Material->SetScalarParameterValue(TEXT("LeafScatter"), LeafScatter);
                Material->SetScalarParameterValue(TEXT("LeafCool"), LeafCool);
                Material->SetScalarParameterValue(TEXT("Centered"), FParse::Param(Cmd, TEXT("SmoothLeaves")) ? 1.f : 0.f);
            }
            Material->SetTextureParameterValue(TEXT("Motion"), Table);
            Material->SetTextureParameterValue(TEXT("Previous"), Previous);
            Material->SetScalarParameterValue(TEXT("First"), Instance);
        }
        Surfaces.Add(Key, Material);
        return Material;
    };
    TArray<uint8> Baked;
    int32 ShadeIndex = 0;
    if (FParse::Param(Cmd, TEXT("Baked")) && !bShowcase &&
        !FFileHelper::LoadFileToArray(Baked, *(Folder / TEXT("static.bin")))) return false;
#if WITH_EDITOR
    TMap<int32, UStaticMesh*> Racks;
    const bool Nanite = FParse::Param(Cmd, TEXT("RackNanite"));
#endif
    TMap<int32, UStaticMesh*> Rigid;
    if (bShowcase) Lighting.WorkLights(*Scene);
    int32 Total = 0, Blocks = 0;
    for (const auto& Value : Scene->GetArrayField(TEXT("parts")))
    {
        const FJsonObject& Part = *Value->AsObject();
        const FString Id = Part.GetStringField(TEXT("name"));
        const auto& C = Part.GetArrayField(TEXT("center"));
        const FVector Center(C[0]->AsNumber(), -C[1]->AsNumber(), C[2]->AsNumber());
        const bool Aircraft = Part.GetBoolField(TEXT("body"));
        if (Twin && Aircraft) continue; // The bound model may live in a different export.
        const int32 Begin = Part.GetIntegerField(TEXT("begin"));
        const int32 Count = Part.GetIntegerField(TEXT("count"));
        const int32 Mesh = Part.GetIntegerField(TEXT("mesh"));
        if (!Meshes.IsValidIndex(Mesh) || Begin < 0 || Count < 0 || int64(Begin) + Count > Organs) return false;
        const FString Image = Part.GetStringField(TEXT("texture"));
        if (Image != FPaths::GetCleanFilename(Image)) return false;
        if (Count)
        {
            bool Foliage = false;
            Part.TryGetBoolField(TEXT("foliage"), Foliage);
            auto* Leaves = MakeSurface(Plant, Image, Begin);
            auto* Fruit = Foliage ? nullptr : MakeSurface(Berry, HiFruit ? TEXT("berries.png") : Image, Begin);
            if (!Leaves || (!Foliage && !Fruit)) return false;
            UStaticMesh*& Patch = Patches.FindOrAdd(Mesh);
            if (!Patch)
            {
                TArray<int32> Indices{Mesh};
                if (Part.HasField(TEXT("lods")))
                    for (const auto& Level : Part.GetArrayField(TEXT("lods"))) Indices.Add(int32(Level->AsNumber()));
                if (bShowcase && !HiFruit && !Foliage && Indices.Num() == 3) Indices.RemoveAt(0);
                TArray<const FProcMeshSection*> Levels;
                for (int32 Index : Indices)
                {
                    auto* Level = Retrieve(Index);
                    if (!Level) return false;
                    if (HiFruit && !Foliage) BerryUV(*Level);
                    Levels.Add(Level);
                }
                if (!OrganPatch.IsEmpty())
                {
                    auto& Joints = PatchJoints.Add(Mesh);
                    for (const auto& V : Levels[0]->ProcVertexBuffer)
                        Joints.Add(FMath::RoundToInt(V.UV1.X));
                }
                Patch = Foliage ? BuildFarmMesh(Levels, Plant) : BuildFarmMesh(Levels, Plant, 4, Berry);
                if (!Patch) return false;
                if (Patches.Num() == 1 && Levels.Num() == 3)
                {
                    const auto* LODs = Patch->GetRenderData()->ScreenSize;
                    UE_LOG(LogFarm, Display, TEXT("First plant screen sizes=%.3f %.3f"), LODs[1].Default, LODs[2].Default);
                }
                for (int32 Index : Indices) Meshes[Index] = FProcMeshSection();
            }
            auto* Canopy = NewObject<UStaticMeshComponent>(this);
            Canopy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Canopy->SetStaticMesh(Patch);
            Canopy->SetMaterial(0, Leaves);
            if (Fruit) Canopy->SetMaterial(1, Fruit);
            Canopy->SetCastShadow(LeafShadows);
            Canopy->SetEvaluateWorldPositionOffset(true);
            Canopy->SetBoundsScale(FarmBoundsScale);
            Canopy->SetWorldLocation(100 * Center);
            Canopy->RegisterComponent();
            if (Lighting.Raster)
            {
                const double Lip = Scene->GetNumberField(TEXT("first_lip"));
                const double Pitch = Scene->GetNumberField(TEXT("pitch"));
                const int32 Level = FMath::Clamp(FMath::FloorToInt((Center.Z - Lip) / Pitch), 0, 5);
                Lighting.Raster->Shadow.Add(Canopy, Begin, Level + (Center.Y > 0 ? 6 : 0));
            }
            if (LodTrace) LodTrace->Add(Id, Canopy);
            // UE 5.9 ignores this setter until registration has created the scene proxy.
            if (AlwaysUpdate) Canopy->SetEvaluateWorldPositionOffsetInRayTracing(true);
            if (!OrganPatch.IsEmpty())
            {
                const int32 Index = WindPatches.Add(FWindPatch{Canopy});
                for (int32 Joint : PatchJoints.FindChecked(Mesh))
                {
                    if (Joint < 0 || Joint >= Count || OrganPatch[Begin + Joint] != INDEX_NONE) return false;
                    OrganPatch[Begin + Joint] = Index;
                }
            }
            ++Blocks;
            Total += Patch->GetRenderData()->LODResources[0].GetNumTriangles();
            continue;
        }
        auto* Section = Retrieve(Mesh);
        if (!Section) return false;
        int32 Group = INDEX_NONE;
        if (Id.StartsWith(TEXT("bed-")) || Id.StartsWith(TEXT("lights-")) || Id == TEXT("roof"))
        {
            for (const auto& V : Section->ProcVertexBuffer)
                if (V.UV3.Y == 2) { Group = FMath::RoundToInt(V.UV1.X); break; }
            if (Group > FFarmLighting::Roof || Group < INDEX_NONE) return false;
            if (!bShowcase && Part.HasField(TEXT("group"))) Group = Part.GetIntegerField(TEXT("group"));
            // Rigid diffuser vertices have no twist lever. Reuse its free Z
            // channel for the exact driver loss, leaving all organ UVs untouched.
            if (Group >= 0 && Group <= FFarmLighting::Roof)
                for (auto& V : Section->ProcVertexBuffer)
                    if (V.UV3.Y == 2 || V.UV3.Y == 10)
                        V.UV3.X = Lighting.Reduction(Group, Center.X + V.Position.X * .01);
        }
        auto* Material = MakeSurface(Solid, Image, Group);
        if (!Material) return false;
        if (Group != INDEX_NONE) Lighting.Lens(Group, Material);
        if (!Baked.IsEmpty() && !Aircraft)
        {
            if (Section->ProcVertexBuffer.Num() > Baked.Num() - ShadeIndex) return false;
            for (auto& V : Section->ProcVertexBuffer)
            {
                const uint8 AO = Baked[ShadeIndex++];
                V.Color = FColor(AO, AO, AO, 255);
            }
        }
        Total += Section->ProcIndexBuffer.Num() / 3;
#if WITH_EDITOR
        if (Nanite && !Aircraft && Image == TEXT("hall.jpg"))
        {
            UStaticMesh*& Rack = Racks.FindOrAdd(Mesh);
            if (!Rack || !Baked.IsEmpty()) Rack = BuildFarmNanite(*Section, Solid);
            if (!Rack) return false;
            auto* Static = NewObject<UStaticMeshComponent>(this);
            Static->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Static->SetStaticMesh(Rack);
            Static->SetMaterial(0, Material);
            Static->SetWorldLocation(100 * Center);
            Static->RegisterComponent();
            continue;
        }
#endif
        UStaticMesh* Shape = nullptr;
        const bool Rotor = Aircraft && bShowcase && Id.StartsWith(TEXT("rotor"));
        if (Rotor)
        {
            auto* FilmMaterial = MakeSurface(Disc, Image, Discs.Num());
            if (!FilmMaterial) return false;
            const auto BladePart = Subset(*Section, 9);
            Shape = BuildFarmMesh({&BladePart}, Material);
            auto* Spinning = BuildExposedRotor(*Section, Material, FilmMaterial, false);
            if (!Spinning) return false;
            Blades.Add(Id, Shape);
            Discs.Add(Id, Spinning);
        }
        else
        {
            auto*& Prototype = Rigid.FindOrAdd(Mesh);
            if (!Prototype || !Baked.IsEmpty())
            {
                if (Aircraft && bShowcase)
                    Prototype = BuildFarmMesh({Section}, Solid, 7, Glass);
                else
                    Prototype = BuildFarmMesh({Section}, Solid);
                if (Cards && !Aircraft && Prototype) CardCount += BuildFarmCards(Prototype);
            }
            Shape = Prototype;
        }
        if (!Shape) return false;
        auto* Component = NewObject<UStaticMeshComponent>(this);
        Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (!Aircraft) Component->SetMobility(EComponentMobility::Static);
        Component->SetStaticMesh(Shape);
        if (!Rotor) Component->SetMaterial(0, Material);
        Component->SetWorldLocation(100 * Center);
        Component->RegisterComponent();
        if (Twin) Twin->BindPart(Id, Component);
        if (Aircraft)
        {
            Body.Add(Id, Component);
            Pivots.Add(Id, 100 * Center);
        }
    }
    if (ShadeIndex != Baked.Num()) return false;
    if (Cards) UE_LOG(LogFarm, Display, TEXT("Lumen rigid cards=%d"), CardCount);
    UE_LOG(LogFarm, Display, TEXT("Baked rigid vertices=%d, patches=%d, berry atlas=%d"), ShadeIndex, Patches.Num(), HiFruit);
#if WITH_EDITOR
    UE_LOG(LogFarm, Display, TEXT("Nanite rigid prototypes=%d"), Racks.Num());
#endif
    if (!Lighting.Load(this, *Scene, Geometry)) return false;
    Lighting.Save(Output / TEXT("lighting.csv"));
    UE_LOG(LogFarm, Display, TEXT("Imported %d triangles at LOD0, %d organs, %d blocks, %d aircraft nodes, %d textures"),
           Total, Organs, Blocks, Body.Num(), Textures.Num());
    return Twin || Body.Num() == 6;
}
