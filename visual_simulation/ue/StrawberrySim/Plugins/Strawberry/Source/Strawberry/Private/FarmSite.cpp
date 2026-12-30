// Local exhibition scene. Only a structurally identical layout may bind recorded motion.
#include "FarmSite.h"
#include "FarmFloor.h"
#include "FarmRaster.h"
#include "FarmRecording.h"
#include "FarmBinding.h"
#include "FarmLibrary.h"
#include "FarmMarkings.h"
#include "FarmMesh.h"
#include "FarmNanite.h"
#include "FarmOcclusion.h"
#include "FarmPlateGrid.h"
#include "FarmMode.h"
#include "FarmExplore.h"
#include "FarmProfile.h"
#include "FarmSitePlan.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/GameViewportClient.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MeshCardBuild.h"
#include "ProceduralMeshComponent.h"
#include "RenderUtils.h"
#include "RHIGlobals.h"
#include "StaticMeshResources.h"
#include "Serialization/Archive.h"
#include "Serialization/JsonSerializer.h"
#include "UnrealClient.h"

namespace FarmSiteData
{
using FObject = TSharedPtr<FJsonObject>;

FObject JsonFile(const FString& File)
{
    FString Text;
    FObject Object;
    if (!FFileHelper::LoadFileToString(Text, *File) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Object)) return {};
    return Object;
}

bool SameInput(const FJsonObject& A, const FJsonObject& B)
{
    // Changing petals or the presentation density does not renumber the solver.
    // Every other key, including IDs, route and source revision, is binding.
    for (const auto& Pair : A.Values)
    {
        if (Pair.Key == TEXT("presentation")) continue;
        const auto* Other = B.Values.Find(Pair.Key);
        if (!Other || !Pair.Value || !*Other || !(*Pair.Value == **Other)) return false;
    }
    for (const auto& Pair : B.Values)
        if (Pair.Key != TEXT("presentation") && !A.HasField(Pair.Key)) return false;
    return true;
}

// Validate the same 14-float vertex and uint32 index layout before allocating
// a section and when checking poses that the current site does not instantiate.
static bool MeshRange(const FObject& Mesh, int64 FileBytes, int64& Offset, int64& Length)
{
    int32 Vertices, Indices;
    if (!Mesh || !Mesh->TryGetNumberField(TEXT("offset"), Offset) || Offset < 0 || Offset % 4 ||
        !Mesh->TryGetNumberField(TEXT("vertices"), Vertices) || Vertices <= 0 ||
        !Mesh->TryGetNumberField(TEXT("indices"), Indices) || Indices <= 0 || Indices % 3) return false;
    Length = (int64(Vertices) * 14 + Indices) * 4;
    return Offset <= FileBytes && Length <= FileBytes - Offset;
}

// A legacy kit has neither a pose declaration nor any alternate parts. Check
// the whole new kit, even if the current vigor happens to use only one tier.
static bool CheckLeafPoses(const FJsonObject& Library, const TMap<FString, FObject>& Parts,
                           int32 Alternates, int64 Bytes, FString& Error)
{
    if (!Alternates && !Library.HasField(TEXT("strawberry_leaf_poses"))) return true;
    Error = TEXT("草莓叶姿部件库版本不匹配或不完整");
    const TArray<TSharedPtr<FJsonValue>>* Meshes;
    double Poses;
    if (!Library.TryGetNumberField(TEXT("strawberry_leaf_poses"), Poses) || Poses != 2 ||
        Alternates != 18 || !Parts.Contains(TEXT("lamp-45")) ||
        !Library.TryGetArrayField(TEXT("meshes"), Meshes)) return false;
    // Only the appended poses must own their four meshes exclusively.
    TMap<int32, int32> References;
    for (const auto& Entry : Parts)
    {
        int32 Id;
        const TArray<TSharedPtr<FJsonValue>>* Lods;
        if (Entry.Value->TryGetNumberField(TEXT("mesh"), Id)) ++References.FindOrAdd(Id);
        if (Entry.Value->TryGetArrayField(TEXT("lods"), Lods))
            for (const auto& Lod : *Lods)
                if (Lod && Lod->TryGetNumber(Id)) ++References.FindOrAdd(Id);
    }
    auto HasMesh = [&](int32 Id, bool Exclusive)
    {
        if (!Meshes->IsValidIndex(Id) || !(*Meshes)[Id] || (Exclusive && References.FindRef(Id) != 1)) return false;
        int64 Offset, Length;
        return MeshRange((*Meshes)[Id]->AsObject(), Bytes, Offset, Length);
    };
    auto HasLevels = [&](const FObject& Part, bool Exclusive)
    {
        const TArray<TSharedPtr<FJsonValue>>* Lods;
        int32 Id;
        if (!Part || !Part->TryGetNumberField(TEXT("mesh"), Id) || !HasMesh(Id, Exclusive) ||
            !Part->TryGetArrayField(TEXT("lods"), Lods) || Lods->Num() != 3) return false;
        for (const auto& Lod : *Lods)
            if (!Lod || !Lod->TryGetNumber(Id) || !HasMesh(Id, Exclusive)) return false;
        return true;
    };
    for (int32 Tier = 0; Tier < 3; ++Tier)
        for (int32 Seed = 0; Seed < 6; ++Seed)
        {
            const FString Name = FString::Printf(TEXT("crop-strawberry-%d-%d"), Tier, Seed);
            const auto Original = Parts.FindRef(Name), Alternate = Parts.FindRef(Name + TEXT("-leaf"));
            Error = TEXT("草莓叶姿缺少模型或绑定不匹配  ") + Name;
            if (!HasLevels(Original, false) || !HasLevels(Alternate, true)) return false;
            for (const TCHAR* Key : {TEXT("crop"), TEXT("seed"), TEXT("density"), TEXT("count"),
                                     TEXT("plants"), TEXT("joints"), TEXT("flowers"),
                                     TEXT("decorative_flowers"), TEXT("berries")})
            {
                const auto A = Original->Values.FindRef(Key), B = Alternate->Values.FindRef(Key);
                if (!A || !B || !(*A == *B)) return false;
            }
            if (Library.HasField(TEXT("strawberry_truss_seeds")))
            {
                const TArray<TSharedPtr<FJsonValue>>* Seeds;
                const TArray<TSharedPtr<FJsonValue>>* Plants;
                const auto Truss = Parts.FindRef(Name + TEXT("-truss"));
                Error = TEXT("草莓花果变体缺件或株数不符  ") + Name;
                if (!Library.TryGetArrayField(TEXT("strawberry_truss_seeds"), Seeds) || Seeds->Num() != 6 ||
                    !HasLevels(Truss, true) || Truss->GetIntegerField(TEXT("seed")) != (*Seeds)[Seed]->AsNumber() ||
                    !Truss->TryGetArrayField(TEXT("plants"), Plants) || Plants->Num() != 2 + Seed % 2) return false;
            }
        }
    return true;
}

// The same flower and fruit anchors persist across the three vigor tiers.
// Read the actual concentrations once, rather than assigning meanings to
// seed numbers. Older kits have no compact silhouettes.
static bool HarvestProfiles(const TMap<FString, FObject>& Parts, TArray<FFarmHarvestProfile>& Out)
{
    const auto First = Parts.FindRef(TEXT("crop-strawberry-1-0"));
    if (!First) return false;
    if (!First->HasField(TEXT("compactness"))) return true;
    for (int32 I = 0; I < 12; ++I)
    {
        const FString Name = FString::Printf(TEXT("crop-strawberry-1-%d"), I % 6);
        const auto Part = Parts.FindRef(I < 6 ? Name : Name + TEXT("-truss"));
        const auto Other = I < 6 ? Parts.FindRef(Name + TEXT("-leaf")) : Part;
        const TArray<TSharedPtr<FJsonValue>> *Fruit, *Blooms, *Decorative;
        double Compact, Alternate;
        if (!Part || !Other || !Part->TryGetArrayField(TEXT("berries"), Fruit) ||
            !Part->TryGetArrayField(TEXT("flowers"), Blooms) ||
            !Part->TryGetArrayField(TEXT("decorative_flowers"), Decorative) ||
            !Part->TryGetNumberField(TEXT("compactness"), Compact) ||
            !Other->TryGetNumberField(TEXT("compactness"), Alternate) ||
            !(Compact >= 0. && Compact <= 1. && Alternate >= 0. && Alternate <= 1.)) return false;
        const int32 Plants = 2 + I % 2;
        auto Setback = [](const FObject& Model, double Shape)
        {
            double Metres;
            return Model->TryGetNumberField(TEXT("setback_m"), Metres)
                 ? FMath::Clamp(Metres / .074, 0., 1.) : Shape;
        };
        Out.Add({FMath::Min(1., Fruit->Num() / (3.6 * Plants)),
                 FMath::Min(1., (Blooms->Num() + Decorative->Num()) / (1.6 * Plants)), Compact, Alternate,
                 Setback(Part, Compact), Setback(Other, Alternate)});
    }
    return true;
}

// Each organ occupies a contiguous vertex interval from its own pedicel
// to its tip. Select it once per prototype, before binding bee targets.
// The four LODs have different intervals but exactly the same organ order.
struct FSeasonalCrop
{
    // A stalk atlas cell is also used by petioles and raised midribs.
    // Only the fruit and flower springs carry the lighter truss foliage.
    static constexpr uint8 TrussTag = 254;
    TArray<uint8> TrussJoints;

    struct FLevel
    {
        TArray<FIntPoint> Basal, Hidden;

        bool Apply(FProcMeshSection& Section) const
        {
            auto& Vertices = Section.ProcVertexBuffer;
            for (int32 Id = 0; Id < Basal.Num(); ++Id)
            {
                const auto& Span = Basal[Id];
                if (Span.Y > Vertices.Num() || Id + 1 >= TrussTag) return false;
                for (int32 I = Span.X; I < Span.Y; ++I) Vertices[I].Color.A = uint8(Id + 1);
            }
            if (Hidden.IsEmpty()) return true;
            TArray<int32> Remap;
            Remap.SetNumZeroed(Vertices.Num());
            for (const auto& Span : Hidden)
            {
                if (Span.Y > Vertices.Num()) return false;
                for (int32 I = Span.X; I < Span.Y; ++I) Remap[I] = INDEX_NONE;
            }
            int32 Count = 0;
            for (int32 I = 0; I < Vertices.Num(); ++I)
            {
                if (Remap[I] == INDEX_NONE) continue;
                if (I != Count) Vertices[Count] = Vertices[I];
                Remap[I] = Count++;
            }
            Vertices.SetNum(Count, EAllowShrinking::No);
            auto& Indices = Section.ProcIndexBuffer;
            int32 Write = 0;
            for (int32 I = 0; I < Indices.Num(); I += 3)
            {
                const int32 A = Remap[Indices[I]], B = Remap[Indices[I+1]], C = Remap[Indices[I+2]];
                if (A == INDEX_NONE && B == INDEX_NONE && C == INDEX_NONE) continue;
                if (A < 0 || B < 0 || C < 0) return false;
                Indices[Write++] = A;
                Indices[Write++] = B;
                Indices[Write++] = C;
            }
            Indices.SetNum(Write, EAllowShrinking::No);
            return Write > 0;
        }
    };
    FLevel Levels[4];

    bool Select(FJsonObject& Part, const FFarmMapDisplay& Display)
    {
        const FObject* Spans;
        if (!Part.TryGetObjectField(TEXT("organ_spans"), Spans)) return false;
        for (const auto& Entry : Part.GetArrayField(TEXT("joints")))
        {
            const FObject* Joint;
            FString Kind;
            if (!Entry->TryGetObject(Joint) || !(*Joint)->TryGetStringField(TEXT("kind"), Kind)) return false;
            TrussJoints.Add(Kind == TEXT("fruit") || Kind == TEXT("flower"));
        }
        const double Seed = Part.GetIntegerField(TEXT("seed")) * .7548776662466927;
        auto Read = [&](const TCHAR* Key, double Rate, double Offset, bool Age = false)
        {
            using FList = TArray<TSharedPtr<FJsonValue>>;
            const FList *Ranges, *Anchors = nullptr;
            if (!(*Spans)->TryGetArrayField(Key, Ranges) ||
                (!Age && (!Part.TryGetArrayField(Key, Anchors) || Anchors->Num() != Ranges->Num()))) return false;
            FList Kept;
            for (int32 Id = 0; Id < Ranges->Num(); ++Id)
            {
                // Distribute thresholds over the branch. Alternate leaf
                // poses and vigor tiers of one seed retain the same organs.
                if (!Age && FMath::Frac(Seed + Offset + Id * .61803398875) < 2. * Rate)
                {
                    Kept.Add((*Anchors)[Id]);
                    continue;
                }
                const FList* Lods;
                if (!(*Ranges)[Id]->TryGetArray(Lods) || Lods->Num() != 4) return false;
                for (int32 L = 0; L < 4; ++L)
                {
                    const FList* Pair;
                    FIntPoint Span;
                    if (!(*Lods)[L]->TryGetArray(Pair) || Pair->Num() != 2 ||
                        !(*Pair)[0]->TryGetNumber(Span.X) || !(*Pair)[1]->TryGetNumber(Span.Y) ||
                        Span.X < 0 || Span.Y <= Span.X) return false;
                    (Age ? Levels[L].Basal : Levels[L].Hidden).Add(Span);
                }
            }
            if (!Age && Kept.Num() != Anchors->Num()) Part.SetArrayField(Key, MoveTemp(Kept));
            return true;
        };
        return Read(TEXT("basal"), 0., 0., true) &&
               Read(TEXT("berries"), Display.FruitSet, .163) &&
               Read(TEXT("flowers"), Display.BloomRate, .431) &&
               Read(TEXT("decorative_flowers"), Display.BloomRate, .812);
    }
};

bool PlaceDisplay(const FFarmMap& Map, const FJsonObject& Library,
                  const TMap<FString, TSharedPtr<FJsonObject>>& Parts, bool Exhibit, int32 Alternates,
                  TArray<FFarmSiteInstance>& Plan, TFunctionRef<bool()> Cancelled, FString& Error)
{
    const bool FuyangKit = Parts.Contains(TEXT("fy-rail")) && Parts.Contains(TEXT("fy-rail-1")) &&
                            Parts.Contains(TEXT("fy-rail-2")) && Parts.Contains(TEXT("fy-anchor"));
    const bool MixCrops = Exhibit && Library.HasField(TEXT("strawberry_truss_seeds"));
    TArray<FFarmHarvestProfile> Profiles;
    if (MixCrops && !HarvestProfiles(Parts, Profiles))
    {
        Error = TEXT("草莓冠层与花果数据不完整");
        return false;
    }
    if (!MakeFarmSitePlan(Map, Plan, Error, Parts.Contains(TEXT("lamp-45")), FuyangKit, false,
                          Cancelled, MixCrops, Profiles)) return false;
    if (Alternates)
        for (auto& Item : Plan)
            if (Item.bAlternateLeaves) Item.Name += TEXT("-leaf");
    if (Exhibit && Parts.Contains(TEXT("bed-soil-1")))
    {
        // Only the soil changes. Keep the planned shell, label and matching feed.
        // Draw once per bay at assembly and exclude the last mix along the shelf.
        FRandomStream Soil(Map.Seed);
        int32 Mix = Soil.RandRange(0, 3);
        for (auto& Item : Plan)
            if (Item.Name == TEXT("bed") || Item.Name.StartsWith(TEXT("bed-")))
            {
                Mix = (Mix + Soil.RandRange(1, 3)) % 4;
                if (Mix) Item.Name += FString::Printf(TEXT("-soil-%d"), Mix);
            }
    }
    return true;
}

bool HiddenVertices(FJsonObject& Part, const FFarmMap& Map, TArray<FIntPoint>& Hidden)
{
    FSeasonalCrop Selection;
    if (!Selection.Select(Part, Map.Display)) return false;
    Hidden = MoveTemp(Selection.Levels[0].Hidden);
    return true;
}

struct FSurface
{
    UTexture2D* Atlas = nullptr;
    UTexture2D* Relief = nullptr;
    bool Load(const FString& Prefix)
    {
        Atlas = FarmLibrary::LoadTexture(Prefix + TEXT("-fine.png"), true, true);
        Relief = FarmLibrary::LoadTexture(Prefix + TEXT("-relief.png"), false, true);
        return Atlas && Relief;
    }
    UMaterialInstanceDynamic* Make(UMaterialInterface* Parent, AActor& Owner) const
    {
        auto* Material = UMaterialInstanceDynamic::Create(Parent, &Owner);
        Material->SetTextureParameterValue(TEXT("Atlas"), Atlas);
        Material->SetTextureParameterValue(TEXT("Relief"), Relief);
        return Material;
    }
};

struct FGroup
{
    FObject Part;
    TArray<FTransform> Transforms;
    TArray<float> Bases;
    TArray<FVector2f> Tones;
    TArray<int32> Circuits;
    UMaterialInstanceDynamic* Lamp = nullptr;
};

UStaticMesh* Prototype(const FJsonObject& Part, const FJsonObject& Library,
                       FArchive& Geometry, UMaterialInterface* Parent, UMaterialInterface* Fruit,
                       int32 SingleLevel = INDEX_NONE, TArray<FVector2f>* Limits = nullptr,
                       const FSeasonalCrop* Season = nullptr, bool Nanite = false, bool* ClosedPlate = nullptr)
{
    const auto& Meshes = Library.GetArrayField(TEXT("meshes"));
    TArray<int32> Ids{Part.GetIntegerField(TEXT("mesh"))};
    const TArray<TSharedPtr<FJsonValue>>* Lods = nullptr;
    if (Part.TryGetArrayField(TEXT("lods"), Lods))
        for (const auto& Item : *Lods) Ids.Add(int32(Item->AsNumber()));
    if (SingleLevel != INDEX_NONE)
    {
        if (!Ids.IsValidIndex(SingleLevel)) return nullptr;
        Ids[0] = Ids[SingleLevel];
        Ids.SetNum(1);
    }
    TArray<FProcMeshSection> Sections;
    Sections.SetNum(Ids.Num());
    TArray<const FProcMeshSection*> Levels;
    // The library also contains crops and growth stages absent from this plan.
    // Keep only one encoded LOD in scratch memory during prototype construction.
    TArray64<uint8> Bytes;
    for (int32 I = 0; I < Ids.Num(); ++I)
    {
        if (!Meshes.IsValidIndex(Ids[I]) || !Meshes[Ids[I]]) return nullptr;
        const auto Mesh = Meshes[Ids[I]]->AsObject();
        int64 Offset, Length;
        if (!MeshRange(Mesh, Geometry.TotalSize(), Offset, Length)) return nullptr;
        Bytes.SetNumUninitialized(Length, EAllowShrinking::No);
        Geometry.Seek(Offset);
        Geometry.Serialize(Bytes.GetData(), Length);
        if (Geometry.IsError() || !FarmLibrary::DecodeMesh(*Mesh, Bytes, Sections[I], Offset)) return nullptr;
        if (ClosedPlate) *ClosedPlate = Ids.Num() == 1 && FFarmPlateGrid::Matches(Sections[I]);
        if (Fruit || Season)
        {
            // Each berry begins with one contiguous skin, separated from
            // its siblings by a pedicel. Its ordinal is independent of LOD.
            // Leave the joint index and the torsion lever completely intact.
            int32 Joint = INDEX_NONE, Ordinal = 0;
            bool Skin = false;
            uint8 Tag = 0;
            for (auto& V : Sections[I].ProcVertexBuffer)
            {
                if (V.UV3.Y != 4.)
                {
                    const int32 Id = int32(V.UV1.X);
                    if (Season && V.UV3.Y == 3. && Season->TrussJoints.IsValidIndex(Id) && Season->TrussJoints[Id])
                        V.Color.A = FSeasonalCrop::TrussTag;
                    Skin = false;
                    continue;
                }
                if (Joint != int32(V.UV1.X)) { Joint = int32(V.UV1.X); Ordinal = 0; Skin = false; }
                if (!Skin)
                {
                    ++Ordinal;
                    // UE's fast mesh build encodes the linear colour as sRGB.
                    const FColor Code(0, uint8(32 * FMath::Min(Ordinal, 7)), 0);
                    Tag = FLinearColor::FromSRGBColor(Code).ToFColor(false).G;
                }
                V.Color.G = Tag;
                Skin = true;
            }
        }
        if (Season && !Season->Levels[SingleLevel].Apply(Sections[I])) return nullptr;
        if (Limits)
        {
            // Canopy.ush adds w * (translation + twist * lever). Take the
            // maximum lever and weight over the real vertices of every
            // resident level, including levels built on a settings change.
            for (const auto& V : Sections[I].ProcVertexBuffer)
            {
                const int32 Joint = FMath::RoundToInt(V.UV1.X);
                if (!Limits->IsValidIndex(Joint)) return nullptr;
                auto& M = (*Limits)[Joint];
                const float W = float(FMath::Abs(V.UV1.Y));
                const float Arm = float(FMath::Sqrt(V.UV2.SizeSquared()+V.UV3.X*V.UV3.X));
                M.X = FMath::Max(M.X,W);
                M.Y = FMath::Max(M.Y,W*Arm);
            }
        }
        Levels.Add(&Sections[I]);
    }
    if (Nanite)
    {
        if (auto* Mesh = FarmNanitePlant(Sections[0], Parent, Fruit))
        {
            if (FarmRaster()) return Mesh;
            // Only the primary view may simplify clusters. Require the complete
            // fallback for both hardware rays and the deformed ISM batches.
            const auto* Data = Mesh->GetRenderData();
            const auto* Proxy = Data ? Data->RayTracingProxy : nullptr;
            const int32 Triangles = Data && Data->LODResources.Num() ? Data->LODResources[0].GetNumTriangles() : 0;
            if (Proxy && Proxy->bUsingRenderingLODs && Proxy->LODs.Num() == 1 &&
                Triangles == Sections[0].ProcIndexBuffer.Num() / 3) return Mesh;
            UE_LOG(LogFarm, Warning, TEXT("Using conventional plant for RT: shared=%d triangles=%d/%d"),
                   Proxy && Proxy->bUsingRenderingLODs, Triangles, Sections[0].ProcIndexBuffer.Num() / 3);
        }
#if WITH_EDITOR
        if (FParse::Param(FarmArguments(), TEXT("FarmBakePlants"))) return nullptr;
#endif
    }
    return Fruit ? BuildFarmMesh(Levels, Parent, 4, Fruit) : BuildFarmMesh(Levels, Parent);
}

UTexture2D* JointTable(TArray<float>& Entries)
{
    // A float address is exact through 2^24. Bound allocations before upload.
    if (Entries.Num() > 256 * 16384) return nullptr;
    const int32 Rows = FMath::Max(1, FMath::DivideAndRoundUp(Entries.Num(), 256));
    Entries.SetNumZeroed(Rows * 256);
    auto* Image = UTexture2D::CreateTransient(256, Rows, PF_R32_FLOAT, NAME_None,
        MakeArrayView(reinterpret_cast<const uint8*>(Entries.GetData()), Entries.Num()*int32(sizeof(float))));
    if (Image)
    {
        Image->SRGB = false;
        Image->Filter = TF_Nearest;
        Image->UpdateResource();
    }
    return Image;
}
}

static UInstancedStaticMeshComponent* MakeCropBatch(AActor& Owner, UStaticMesh* Mesh, UMaterialInterface* Skin,
                                                   UMaterialInterface* Fruit, bool Rest, bool Recorded)
{
    auto* Batch = NewObject<UInstancedStaticMeshComponent>(&Owner);
    Batch->SetMobility(Rest ? EComponentMobility::Static : EComponentMobility::Movable);
    Batch->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Batch->SetCanEverAffectNavigation(false);
    Batch->SetStaticMesh(Mesh);
    Batch->SetMaterial(0, Skin);
    if (Fruit) Batch->SetMaterial(1, Fruit);
    Batch->SetRemoveSwap();
    Batch->SetNumCustomDataFloats(3);
    // The runtime setters ignore unregistered or still-empty batches.
    Batch->bEvaluateWorldPositionOffset = Recorded && !Rest;
    Batch->bEvaluateWorldPositionOffsetInRayTracing = false;
    Batch->SetBoundsScale(FarmBoundsScale);
    return Batch;
}

void FFarmSite::FCrop::AddLevel(int32 Level, AActor& Owner, UStaticMesh* Mesh, UMaterialInterface* Skin,
                                UMaterialInterface* Fruit, bool Rest, bool Recorded,
                                UStaticMesh* RayMesh, bool TraceShadows)
{
    // Control for GI rays that read the Lumen surface cache. Populate the
    // loaded template before registering the first batch. Never resave it.
    if (!RayMesh && FarmTraceTrial(TEXT("FarmCropCards")))
    {
        const auto* Before = Mesh->GetRenderData()->LODResources[0].CardRepresentationData;
        const int32 Existing = Before ? Before->MeshCardsBuildData.CardBuildData.Num() : INDEX_NONE;
        const int32 Added = BuildFarmCards(Mesh, true);
        UE_LOG(LogFarm, Display, TEXT("FarmCropCards level=%d previous=%d added=%d"), Level, Existing, Added);
    }
    auto* Batch = MakeCropBatch(Owner, Mesh, Skin, Fruit, Rest, Recorded);
    if (RayMesh)
    {
        // UE's shadow, indirect and reflection masks are independent. Keep
        // the primary Nanite shell and exclude duplicate hits from the TLAS.
        if (TraceShadows) Batch->SetVisibleInRayTracing(false);
        else Batch->SetAffectDynamicIndirectLighting(false);
        auto* Proxy = MakeCropBatch(Owner, RayMesh, Skin, Fruit, true, false);
        Proxy->SetHiddenInGame(true);
        Proxy->SetAffectIndirectLightingWhileHidden(true);
        Proxy->SetCastHiddenShadow(TraceShadows);
        Proxy->RegisterComponent();
        Levels[Level].RayProxy = Proxy;
    }
    Levels[Level].Component = Batch;
    Levels[Level].Model = Level;
    Batch->RegisterComponent();
#if WITH_EDITOR
    if (Mesh->HasValidNaniteData())
        UE_LOG(LogFarm, Display, TEXT("Built crop Nanite LOD%d"), Level);
#endif
}

// Fine HWRT can only select the two double-sided shells. Keep the remaining
// recipes, not their UStaticMeshes or an open archive. Build both coarser
// levels together on an explicit change of quality, never at a distance cut.
struct FFarmSite::FDeferredCrops
{
    FarmSiteData::FObject Library;
    TArray<FarmSiteData::FObject> Parts;
    TMap<FString, FarmSiteData::FSeasonalCrop> Seasons;

    bool Load(FFarmSite& Site)
    {
        auto* Root = Site.StaticRoot.Get();
        if (!Root || Parts.Num() != Site.Crops.Num()) return false;
        const FString File = Site.DataRoot / TEXT("site/geometry.bin");
        TUniquePtr<FArchive> Geometry(IFileManager::Get().CreateFileReader(*File));
        if (!Geometry) return false;
        for (int32 I = 0; I < Parts.Num(); ++I)
        {
            auto& Family = Site.Crops[I];
            auto* Base = Family.Levels[0].Component.Get();
            if (!Base || !Base->GetStaticMesh()) return false;
            UStaticMesh* Original = Base->GetStaticMesh();
            const bool Fruit = Original->GetStaticMaterials().Num() > 1;
            // Cooked Nanite slots have static materials without the joint table.
            // The conventional lower levels must still supply moving batches.
            auto* Leaves = Family.MovingLeaves ? Family.MovingLeaves.Get() : Original->GetMaterial(0);
            auto* Berry = Family.MovingFruit ? Family.MovingFruit.Get() : (Fruit ? Original->GetMaterial(1) : nullptr);
            const auto* Season = Seasons.Find(Parts[I]->GetStringField(TEXT("name")));
            for (int32 Level = 2; Level < 4; ++Level)
            {
                auto* Mesh = FarmSiteData::Prototype(*Parts[I], *Library, *Geometry, Leaves, Berry, Level,
                    Site.TraceMotion ? &Family.JointLimits : nullptr, Season);
                if (!Mesh) return false;
                Family.AddLevel(Level, *Root, Mesh, Base->GetMaterial(0), Fruit ? Base->GetMaterial(1) : nullptr,
                                Site.bRestBatches, Site.bRecorded);
            }
        }
        return true;
    }
};

// This viewer is the only owner of the temporary ray tracing overrides.
// SimulationCount=1 reuses one deformed leaf mesh across all instances,
// which is invalid when each placement has its own signed joint address.
struct FFarmSite::FMotionPass
{
    IConsoleVariable* WPO = nullptr;
    IConsoleVariable* Count = nullptr;
    IConsoleVariable* AsyncBuild = nullptr;
    const FName Tag{TEXT("StrawberrySiteMotion")};
    float RadiusCm = 800.f, Threshold = .0002f;
    int32 Capacity = 256;
    bool All = false;

    bool Open()
    {
        const auto* Cmd = FarmArguments();
        All = FParse::Param(Cmd,TEXT("WindCheck")) && FParse::Param(Cmd,TEXT("SiteDynamicRT"));
        float Metres = .01f*RadiusCm, Millimetres = 1000.f*Threshold;
        FParse::Value(Cmd,TEXT("SiteMotionRadius="),Metres);
        FParse::Value(Cmd,TEXT("SiteMotionMM="),Millimetres);
        FParse::Value(Cmd,TEXT("SiteMotionBatch="),Capacity);
        RadiusCm = 100.f*FMath::Clamp(Metres,0.f,100.f);
        Threshold = .001f*FMath::Clamp(Millimetres,0.f,100.f);
        // UE 5.9 clamps the number of independently deformed ISM instances
        // to 256 per component even when SimulationCount is -1.
        Capacity = FMath::Clamp(Capacity,1,256);
        WPO = IConsoleManager::Get().FindConsoleVariable(TEXT("r.RayTracing.Geometry.InstancedStaticMeshes.EvaluateWPO"));
        Count = IConsoleManager::Get().FindConsoleVariable(TEXT("r.RayTracing.Geometry.InstancedStaticMeshes.SimulationCount"));
        auto* Mode = IConsoleManager::Get().FindConsoleVariable(TEXT("r.RayTracing.Geometry.StaticMeshes.WPO"));
        // At mode 0 UE drops every WPO-enabled BLAS, even with the ISM override.
        if (!WPO || !Count || !Mode || Mode->GetInt() == 0) return false;
        Count->Set(-1, ECVF_SetByTemp, Tag);
        WPO->Set(1, ECVF_SetByTemp, Tag);
        // Only move the existing updates to the compute queue. Do not
        // reduce the number of independently simulated leaf instances.
        if (FParse::Param(Cmd, TEXT("FarmAsyncBuild")) && GRHISupportsRayTracingAsyncBuildAccelerationStructure)
        {
            AsyncBuild = IConsoleManager::Get().FindConsoleVariable(TEXT("r.RayTracing.AsyncBuild"));
            if (AsyncBuild) AsyncBuild->Set(1, ECVF_SetByTemp, Tag);
        }
        UE_LOG(LogFarm,Display,TEXT("Site RT WPO=%d instances=%d capacity=%d radius_cm=%.0f threshold_mm=%.3f all=%d"),
               WPO->GetInt(),Count->GetInt(),Capacity,RadiusCm,1000.f*Threshold,All);
        return WPO->GetInt() == 1 && Count->GetInt() == -1;
    }

    ~FMotionPass()
    {
        // Remove only this viewer's entries, including their priority.
        if (WPO) WPO->Unset(ECVF_SetByTemp,Tag);
        if (Count) Count->Unset(ECVF_SetByTemp,Tag);
        if (AsyncBuild) AsyncBuild->Unset(ECVF_SetByTemp,Tag);
    }

    bool Active(const FCrop& Family, const FCrop::FPatch& Patch, TConstArrayView<FVector> Eyes,
                TConstArrayView<FVector4f> Motion, TConstArrayView<float> Indices, bool Hold) const
    {
        if (All) return true;
        const double R2 = FMath::Square(RadiusCm + (Hold ? 30.f : 0.f));
        bool Near = false;
        for (const auto& P : Eyes)
            if (FVector::DistSquared(P,Patch.Center) <= R2) { Near = true; break; }
        if (!Near) return false;
        const int32 First = FMath::RoundToInt(FMath::Abs(Patch.Base))-1;
        const float Limit = Hold ? Threshold*.5f : Threshold;
        for (int32 J = 0; J < Family.JointLimits.Num(); ++J)
        {
            const int32 Id = int32(Indices[First+J]);
            if (!Motion.IsValidIndex(Id)) continue;
            const auto& V = Motion[Id];
            const auto& W = Family.JointLimits[J];
            if (W.X*FMath::Sqrt(V.X*V.X+V.Y*V.Y+V.Z*V.Z) + W.Y*FMath::Abs(V.W) > Limit) return true;
        }
        return false;
    }
};

bool FFarmSite::Prepare(const FString& Data, const FString& File, FString& Error)
{
    using namespace FarmSiteData;
    DataRoot = Data;
    Path = File;
    if (!Map.Read(File, Error) || !Walk.Open(Map, Error)) return false;
    if (!FPaths::FileExists(Data / TEXT("site/scene.json")) || !FPaths::FileExists(Data / TEXT("site/marks.bin")))
    {
        Error = TEXT("缺少全场模型库或标记字典，请检查数据版本");
        return false;
    }
    TArray<FString> Names;
    const FString Fields = Data / TEXT("fields");
    IFileManager::Get().FindFiles(Names, *(Fields / TEXT("*")), false, true);
    Names.Sort();
    for (const auto& Key : Names)
    {
        const FString Candidate = Fields / Key;
        const auto Layout = JsonFile(Candidate / TEXT("layout.json"));
        if (!Layout || !SameInput(*Map.Root, *Layout)) continue;
        const auto Meta = JsonFile(Candidate / TEXT("scene.json"));
        if (!Meta || Meta->GetStringField(TEXT("layout_id")) != Map.LayoutId ||
            Meta->GetStringField(TEXT("generator_version")) != Map.Generator ||
            Meta->GetIntegerField(TEXT("revision")) != Map.Revision ||
            Meta->GetStringField(TEXT("layout_hash")).Len() != 64)
        {
            Error = TEXT("布局与器官表版本不一致，请用相同版本重新导出");
            return false;
        }
        Field = Candidate;
        Scene = Meta;
        const bool Header = FPaths::FileExists(Field / TEXT("replay.jsonl"));
        const bool Binary = FPaths::FileExists(Field / TEXT("replay.bin"));
        if (Header != Binary || (!Header && FPaths::FileExists(Field / TEXT("summary.json")))) { Error = TEXT("场景的回放文件不完整"); return false; }
        bRecorded = Header;
        if (bRecorded) break;
    }
    Status = bRecorded ? TEXT("配套回放") : TEXT("静态场景 · 无配套回放");
    UE_LOG(LogFarm, Display, TEXT("Selected layout=%s revision=%d hall=%s field=%s recorded=%d"),
           *Map.LayoutId, Map.Revision, *File, *Field, bRecorded);
    return true;
}

bool FFarmSite::Import(AFarmMode& Owner)
{
    FString Error;
    if (!Build(Owner, Error))
    {
        TraceMotion.Reset();
        UE_LOG(LogFarm, Error, TEXT("Unable to build %s: %s"), *Path, *Error);
        return false;
    }
    return true;
}

bool FFarmSite::Build(AFarmMode& Owner, FString& Error)
{
    using namespace FarmSiteData;
    const double Start = FPlatformTime::Seconds();
    const FString Folder = DataRoot / TEXT("site");
    const auto Library = JsonFile(Folder / TEXT("scene.json"));
    TUniquePtr<FArchive> Geometry(IFileManager::Get().CreateFileReader(*(Folder / TEXT("geometry.bin"))));
    Error = TEXT("无法载入场景模块");
    if (!Library || Library->GetStringField(TEXT("library")) != TEXT("site-art-v1") ||
        !Geometry || Geometry->TotalSize() <= 0) return false;
    TMap<FString, FObject> Parts;
    int32 Alternates = 0;
    for (const auto& P : Library->GetArrayField(TEXT("parts")))
    {
        const auto Part = P ? P->AsObject() : nullptr;
        FString Name;
        if (!Part || !Part->TryGetStringField(TEXT("name"), Name))
        {
            Error = TEXT("场景模块缺少名称");
            return false;
        }
        if (Name.StartsWith(TEXT("crop-strawberry-")) && Name.EndsWith(TEXT("-leaf"))) ++Alternates;
        Parts.Add(Name, Part);
    }
    if (!CheckLeafPoses(*Library, Parts, Alternates, Geometry->TotalSize(), Error)) return false;
    TArray<FFarmSiteInstance> Plan;
    const bool Exhibit = !bExternal && FParse::Param(FarmArguments(), TEXT("Explore")) &&
                         !FParse::Param(FarmArguments(), TEXT("Research"));
    if (!PlaceDisplay(Map, *Library, Parts, Exhibit, Alternates, Plan, []{ return false; }, Error)) return false;
    TMap<FString, FSeasonalCrop> Seasons;
    if (Exhibit)
        for (const auto& Entry : Parts)
            if (Entry.Key.StartsWith(TEXT("crop-strawberry-")) && Entry.Value->HasField(TEXT("organ_spans")) &&
                !Seasons.Add(Entry.Key).Select(*Entry.Value, Map.Display))
            {
                Error = TEXT("草莓花果数据不完整  ") + Entry.Key;
                return false;
            }
    const bool Audit = Exhibit && FParse::Param(FarmArguments(), TEXT("FarmGrowthAudit"));
    FString Csv;
    if (Audit)
        Csv = TEXT("aisle,rack,north,level,bay,patch,plants,part,leaf_tone,maturity,berries,flowers,base,inner,leaf_age\n");
    FFarmBinding Binding;
    if (!Binding.Open(Map, Scene.Get(), Field, Error)) return false;
    Owner.Organs = Binding.Organs;
    Owner.LayoutHash = Scene ? Scene->GetStringField(TEXT("layout_hash")) : TEXT("local-") + Map.LayoutId;
    const int32 Rows = FMath::DivideAndRoundUp(Owner.Organs, 256);
    Owner.Motion.SetNumZeroed(Rows * 256);
    Owner.Table = FarmLibrary::StateTable(Rows);
    Owner.Previous = FarmLibrary::StateTable(Rows);
    if (bRecorded && !bExternal)
    {
        Error = TEXT("回放帧与场景绑定不一致");
        if (!Recording || Recording->Frames.IsEmpty()) return false;
        if (FParse::Param(FarmArguments(), TEXT("RecordingAudit")) && !Recording->Audit(Owner.Output)) return false;
        Owner.Replay = MoveTemp(Recording->Frames);
    }
    else
    {
        // A single parked pose represents the display model. No trajectory or
        // physical time is fabricated when the selected layout has no session.
        FFarmFrame& Parked = Owner.Replay.AddDefaulted_GetRef();
        Parked.Position = FVector(Map.Pad.X * 100, -Map.Pad.Y * 100, 10);
        Parked.SourceKind = TEXT("parked");
        Parked.LayoutHash = Owner.LayoutHash;
        Parked.LayoutId = Map.LayoutId;
        Parked.LayoutRevision = Map.Revision;
    }
    if (FParse::Param(FarmArguments(), TEXT("WalkCheck")) && !Walk.Check(Owner.Output, Error, Owner.Replay))
        return false;
    auto* Root = Owner.GetWorld()->SpawnActor<AActor>();
    if (!Root) return false;
    StaticRoot = Root;
    FSurface Hall, Slab, Aircraft;
    auto* Solid = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Farm/M_Farm.M_Farm"));
    auto* Plant = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Farm/M_Plant.M_Plant"));
    auto* Berry = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Farm/M_Berry.M_Berry"));
    Error = TEXT("共享材质或机身贴图缺失");
    if (!Solid || !Plant || !Berry || !Hall.Load(DataRoot / TEXT("fuyang/hall")) ||
        !Aircraft.Load(DataRoot / TEXT("fuyang/aircraft")) || !Slab.Load(Folder / TEXT("slab"))) return false;
    if (!Airframe(Owner, Aircraft.Make(Solid, Owner))) return false;
    if (!Lights.Open(*Root, Map)) return false;
    const bool Jiande = Map.Farm == TEXT("jiande");
    auto HallSurface = [&]()
    {
        auto* Skin = Hall.Make(Solid, *Root);
        Skin->SetScalarParameterValue(TEXT("Hall"), Jiande ? 1.6f : 1.f);
        Skin->SetScalarParameterValue(TEXT("Wear"), Jiande ? .70f : .18f);
        return Skin;
    };
    TMap<FString, FGroup> Groups;
    for (const auto& Item : Plan)
    {
        const auto Part = Parts.FindRef(Item.Name);
        if (!Part) { Error = TEXT("缺少模块  ") + Item.Name; return false; }
        const bool Fixture = Item.Name.StartsWith(TEXT("lamp")) || Item.Name == TEXT("ceiling");
        const FString Key = Fixture ? FString::Printf(TEXT("%s:%d:%d:%d"), *Item.Name, Item.Aisle,
                                                      Item.Level, Item.bNorth) : Item.Name;
        auto& Group = Groups.FindOrAdd(Key);
        Group.Part = Part;
        Group.Transforms.Add(Item.Placement);
        if (Fixture)
        {
            if (!Group.Lamp) Group.Lamp = HallSurface();
            Lights.Add(Item, Group.Lamp, *Part);
        }
        if (Item.Name.StartsWith(TEXT("crop-")))
        {
            float Base = 0;
            if (!Binding.Place(Item, *Part, Base, Error)) return false;
            if (Audit && Item.Name.StartsWith(TEXT("crop-strawberry-")))
            {
                const auto* Season = Seasons.Find(Item.Name);
                Csv.Appendf(TEXT("%d,%d,%d,%d,%d,%d,%d,%s,%.6f,%.6f,%d,%d,%.0f,%d,%.4f\n"),
                            Item.Aisle, Item.Rack, int32(Item.bNorth), Item.Level, Item.Bay, Item.Patch,
                            Item.PlantCount, *Item.Name, Item.CropTone.X, Item.CropTone.Y,
                            Part->GetArrayField(TEXT("berries")).Num(),
                            Part->GetArrayField(TEXT("flowers")).Num() + Part->GetArrayField(TEXT("decorative_flowers")).Num(),
                            Base, Season ? Season->Levels[0].Basal.Num() : 0, Map.Display.LeafAge);
            }
            Group.Bases.Add(Base);
            Group.Tones.Add(Item.CropTone);
            Group.Circuits.Add(Lights.Index(Item));
        }
    }
    if (Audit && !FFileHelper::SaveStringToFile(Csv, *(Owner.Output / TEXT("growth.csv")),
                                               FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)) return false;
    if (!Lights.Valid()) { Error = TEXT("灯具信息不完整"); return false; }
    const int32 Addresses = Binding.Indices.Num();
    auto* Indices = JointTable(Binding.Indices);
    if (!Indices) { Error = TEXT("场景关节总数超出贴图容量"); return false; }
    if ((FarmRaster() || (!bExternal && (FarmFastSite() || FarmTransferTrial()))) && Map.Lights)
    {
        Error = TEXT("照明布局与当前场地不一致，请重新应用布局");
        if (!LightingData) return false;
        Raster = FSceneViewExtensions::NewExtension<FFarmRaster>(Owner.GetWorld(), Owner.Table.Get(), Indices);
        if (!Lights.Attach(Raster.ToSharedRef(), LightingData.ToSharedRef())) return false;
    }
    auto* Metal = HallSurface();
    auto* Floor = Slab.Make(Solid, *Root);
    if (Exhibit) BindFarmFloor(*Floor, Map);
    if (Exhibit && Map.Farm == TEXT("fuyang") && FParse::Param(FarmArguments(), TEXT("FarmFloorCoat")))
        Floor->SetScalarParameterValue(TEXT("FloorCoat"), 1.f);
    auto* Leaves = Hall.Make(Plant, *Root);
    auto* Fruit = Hall.Make(Berry, *Root);
    // Keep the hall UVs for stage, variant and ripening. The close-up atlas
    // uses the very same socket layout, sampled only under magnification.
    if (Exhibit && Map.Species == TEXT("strawberry") &&
        !FParse::Param(FarmArguments(), TEXT("FarmBaseBerries")))
    {
        FSurface Close;
        if (Close.Load(DataRoot / TEXT("fuyang/berries")))
        {
            Fruit->SetTextureParameterValue(TEXT("BerryColour"), Close.Atlas);
            Fruit->SetTextureParameterValue(TEXT("BerryHeight"), Close.Relief);
            Fruit->SetScalarParameterValue(TEXT("BerryDetail"), 1.f);
        }
    }
    for (auto* Surface : {Leaves, Fruit})
    {
        Surface->SetTextureParameterValue(TEXT("Indices"), Indices);
        Surface->SetTextureParameterValue(TEXT("Motion"), Owner.Table);
        Surface->SetTextureParameterValue(TEXT("Previous"), Owner.Previous);
        Surface->SetScalarParameterValue(TEXT("Exhibit"), 1);
    }
    float Scatter = 2.65f, Specular = .125f, Cool = 1;
    FParse::Value(FarmArguments(), TEXT("LeafScatter="), Scatter);
    FParse::Value(FarmArguments(), TEXT("LeafSpecular="), Specular);
    FParse::Value(FarmArguments(), TEXT("LeafCool="), Cool);
    Leaves->SetScalarParameterValue(TEXT("LeafScatter"), Scatter);
    Leaves->SetScalarParameterValue(TEXT("LeafSpecular"), Specular);
    Leaves->SetScalarParameterValue(TEXT("LeafCool"), Cool);
    if (Exhibit) Leaves->SetScalarParameterValue(TEXT("LeafAge"), float(Map.Display.LeafAge));
    if (!FarmRaster())
    {
        float Chroma = .12f;
        FParse::Value(FarmArguments(), TEXT("LeafReturnChroma="), Chroma);
        Leaves->SetScalarParameterValue(TEXT("LeafReturnChroma"), FMath::Clamp(Chroma, 0.f, 1.f));
    }
    Leaves->SetScalarParameterValue(TEXT("Centered"), 1);
    if (Exhibit) Fruit->SetScalarParameterValue(TEXT("LeafPalette"), 1.f);
    // The site shares one leaf MID. Leave it unchanged for mixed-crop layouts.
    if (Map.Farm == TEXT("fuyang") && Map.Species == TEXT("strawberry") &&
        FParse::Param(FarmArguments(), TEXT("Explore")) && !FParse::Param(FarmArguments(), TEXT("Research")) &&
        !Map.Racks.ContainsByPredicate([](const FFarmMapRack& Rack)
        {
            return !Rack.Species.IsEmpty() && Rack.Species != TEXT("strawberry");
        }))
    {
        float Palette = 1.f;
        FParse::Value(FarmArguments(), TEXT("LeafPalette="), Palette);
        Palette = FMath::Clamp(Palette,0.f,1.f);
        Leaves->SetScalarParameterValue(TEXT("LeafPalette"), Palette);
        // Narrow the pale blade's excess transmission without changing reflection.
        float Pale = .88f;
        FParse::Value(FarmArguments(), TEXT("LeafPaleScatter="), Pale);
        Leaves->SetScalarParameterValue(TEXT("LeafPaleScatter"),
                                       FMath::Lerp(1.f, FMath::Clamp(Pale,.8f,1.f), Palette));
    }
    if (bRecorded && IsRayTracingEnabled() && FParse::Param(FarmArguments(),TEXT("Explore")) &&
        !FParse::Param(FarmArguments(),TEXT("Research")) && !FParse::Param(FarmArguments(),TEXT("NoSiteMotionRT")))
    {
        TraceMotion = MakeShared<FMotionPass>();
        if (!TraceMotion->Open())
        {
            TraceMotion.Reset();
            UE_LOG(LogFarm, Warning, TEXT("Site ray tracing deformation unavailable, keeping rest-pose shadows"));
        }
    }
    bFullCasters = FParse::Param(FarmArguments(), TEXT("FarmFullCasters"));
    bHardwareCrops = Exhibit && !FarmRaster() && IsRayTracingEnabled();
    bRestBatches = ((FarmRaster() && !bExternal && !TraceMotion) || bHardwareCrops) &&
                   !FParse::Param(FarmArguments(), TEXT("FarmAllMotion"));
    if (Raster || TraceMotion || bRestBatches) CropJoints = MoveTemp(Binding.Indices);
    auto* RestLeaves = Leaves;
    auto* RestFruit = Fruit;
    if (bRestBatches)
    {
        auto* StillPlant = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Farm/M_PlantStill.M_PlantStill"));
        auto* StillBerry = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Farm/M_BerryStill.M_BerryStill"));
        if (!StillPlant || !StillBerry) { Error = TEXT("静态植株材质缺失"); return false; }
        RestLeaves = UMaterialInstanceDynamic::Create(StillPlant, Root);
        RestFruit = UMaterialInstanceDynamic::Create(StillBerry, Root);
        RestLeaves->CopyParameterOverrides(Leaves);
        RestFruit->CopyParameterOverrides(Fruit);
    }
    if (bHardwareCrops && !FParse::Param(FarmArguments(), TEXT("FarmEagerPlants")))
        DeferredCrops = MakeShared<FDeferredCrops>();
    const int32 WarmLevels = DeferredCrops ? 2 : 4;
    const auto* RayMode = IConsoleManager::Get().FindConsoleVariable(TEXT("r.RayTracing.Nanite.Mode"));
    const bool FullFallback = bHardwareCrops && RayMode && RayMode->GetInt() == 0;
    const bool NanitePlants = Exhibit && ((Raster && !bHardwareCrops) || FullFallback) && bRestBatches &&
        FParse::Param(FarmArguments(), TEXT("FarmNanitePlants")) && UseNanite(GMaxRHIShaderPlatform);
    int32 Candidates = 0, Loaded = 0;
    const bool FarRays = FarmTraceTrial(TEXT("FarmFarRays"));
    const bool FarProxy = FarRays || FarmTraceTrial(TEXT("FarmFarIndirect"));
    if (FarProxy && (!NanitePlants || !bHardwareCrops || bExternal)) return false;
    TMap<FString, UStaticMesh*> Meshes;
    const bool TestPlates = bHardwareCrops && !bExternal && Map.Lights &&
        FarmTraceTrial(TEXT("FarmPlateGrid")) && !FarmTransferTrial();
    bool ClosedPlate = false;
    int64 FullTriangles = 0;
    for (auto& Entry : Groups)
    {
        const auto& Group = Entry.Value;
        const FString Name = Group.Part->GetStringField(TEXT("name"));
        const bool Crop = !Group.Bases.IsEmpty();
        const bool Strawberry = Name.StartsWith(TEXT("crop-strawberry-"));
        // Vegetative and flower-only clusters need no berry material slot.
        const TArray<TSharedPtr<FJsonValue>>* Berries;
        const bool HasFruit = Strawberry && (!Group.Part->TryGetArrayField(TEXT("berries"), Berries)
                                             || !Berries->IsEmpty());
        auto* Skin = Group.Lamp ? Group.Lamp : Crop ? RestLeaves : Name.StartsWith(TEXT("floor")) ? Floor : Metal;
        FCrop* Family = Crop ? &Crops.AddDefaulted_GetRef() : nullptr;
        if (Family)
        {
            Family->Levels.SetNum(4);
            Family->bStrawberry = Strawberry;
            Family->JointCount = Group.Part->GetIntegerField(TEXT("count"));
            if (TraceMotion || (NanitePlants && Strawberry)) Family->JointLimits.SetNumZeroed(Family->JointCount);
            if (DeferredCrops) DeferredCrops->Parts.Add(Group.Part);
        }
        for (int32 Level = 0; Level < (Crop ? WarmLevels : 1); ++Level)
        {
            const FString Key = Crop ? FString::Printf(TEXT("%s:%d"), *Name, Level) : Name;
            auto*& Mesh = Meshes.FindOrAdd(Key);
            if (!Mesh)
            {
                const bool Candidate = NanitePlants && Strawberry && Level < 2;
                Mesh = Prototype(*Group.Part, *Library, *Geometry, Crop ? Leaves : Solid,
                                 HasFruit ? Fruit : nullptr, Crop ? Level : INDEX_NONE,
                                 (Family && !Family->JointLimits.IsEmpty()) ? &Family->JointLimits : nullptr, Seasons.Find(Name),
                                 Candidate, TestPlates && Name == TEXT("deck") ? &ClosedPlate : nullptr);
                if (!Mesh) { Error = TEXT("无效网格  ") + Name; return false; }
                if (Candidate)
                {
                    ++Candidates;
                    if (Mesh->HasValidNaniteData()) ++Loaded;
                }
                // The low-detail trough seals the service channel with a
                // single face. Keep the open recess and its occlusion until
                // the whole two-metre unit subtends a much smaller angle.
                float Override = 0.f;
                if (Raster && !bHardwareCrops && (Name == TEXT("bed") || Name.StartsWith(TEXT("bed-"))) &&
                    !FParse::Value(FarmArguments(), TEXT("CloseLOD="), Override))
                {
                    auto* LOD = Mesh->GetRenderData();
                    if (LOD && LOD->LODResources.Num() == 3)
                    {
                        LOD->ScreenSize[1].Default = .45f;
                        LOD->ScreenSize[2].Default = .16f;
                    }
                }
                if (!Crop && FParse::Param(FarmArguments(), TEXT("SurfaceCards"))) BuildFarmCards(Mesh);
            }
            if (Crop)
            {
                UStaticMesh* RayMesh = nullptr;
                if (FarProxy && Strawberry && Level == 1)
                {
                    RayMesh = Prototype(*Group.Part, *Library, *Geometry, Leaves, HasFruit ? Fruit : nullptr,
                                        2, nullptr, Seasons.Find(Name));
                    if (!RayMesh || !RayMesh->GetRenderData() || !RayMesh->GetRenderData()->RayTracingProxy ||
                        !Mesh->HasValidNaniteData()) return false;
                }
                Family->AddLevel(Level, *Root, Mesh, Skin, HasFruit ? RestFruit : nullptr, bRestBatches, bRecorded,
                                 RayMesh, FarRays);
                if (Mesh->HasValidNaniteData())
                {
                    Family->MovingLeaves.Reset(Leaves);
                    if (HasFruit) Family->MovingFruit.Reset(Fruit);
                }
                if (Level == 0)
                {
                    const auto Bounds = Mesh->GetBounds();
                    Family->Patches.Reserve(Group.Transforms.Num());
                    for (int32 I = 0; I < Group.Transforms.Num(); ++I)
                    {
                        const auto& T = Group.Transforms[I];
                        const float Radius = float(Bounds.SphereRadius * FarmBoundsScale * T.GetMaximumAxisScale());
                        Family->Patches.Add({T, T.TransformPosition(Bounds.Origin), Radius, Group.Bases[I],
                                             Group.Tones[I], Group.Circuits[I]});
                    }
                }
            }
            else
            {
                auto* Batch = NewObject<UInstancedStaticMeshComponent>(Root);
                Batch->SetMobility(EComponentMobility::Static);
                Batch->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                Batch->SetCanEverAffectNavigation(false);
                Batch->SetStaticMesh(Mesh);
                Batch->SetMaterial(0, Skin);
                Batch->AddInstances(Group.Transforms, false, false, false);
                Batch->RegisterComponent();
            }
        }
        if (Family && Strawberry && FarmFastSite() && !FarmTraceTrial(TEXT("FarmFastFullShadow")))
        {
            // Only the projection atlas uses the simplified mesh. Keep all
            // shadow views on a single level so moving a joint or turning
            // the camera cannot switch the silhouette between frames.
            UStaticMesh* Projected = WarmLevels > 2 ? Family->Levels[2].Component->GetStaticMesh().Get() :
                Prototype(*Group.Part, *Library, *Geometry, Leaves, HasFruit ? Fruit : nullptr,
                          2, Family->JointLimits.IsEmpty() ? nullptr : &Family->JointLimits, Seasons.Find(Name));
            if (!Projected) { Error = TEXT("植株投影网格加载失败  ") + Name; return false; }
            Family->ShadowMesh.Reset(Projected);
        }
        const int32 MeshId = Group.Part->GetIntegerField(TEXT("mesh"));
        const auto& Description = Library->GetArrayField(TEXT("meshes"))[MeshId]->AsObject();
        FullTriangles += int64(Group.Transforms.Num()) * (Description->GetIntegerField(TEXT("indices"))/3);
    }
    Geometry.Reset();
    if (DeferredCrops)
    {
        DeferredCrops->Library = MakeShared<FJsonObject>();
        DeferredCrops->Library->SetArrayField(TEXT("meshes"), Library->GetArrayField(TEXT("meshes")));
        DeferredCrops->Seasons = MoveTemp(Seasons);
    }
    if (Audit)
    {
        if (!FFileHelper::SaveStringToFile(FString::Printf(TEXT("eligible,nanite,fallback\n%d,%d,%d\n"),
            Candidates, Loaded, Candidates - Loaded), *(Owner.Output / TEXT("plant-meshes.csv")),
            FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)) return false;
        CropAuditPath = Owner.Output / TEXT("crop-batches.csv");
        CropAudit = TEXT("step,x_cm,y_cm,z_cm,lod0,lod1,lod2,lod3,rest,view_motion,trace_motion,models,instance_triangles,changed,instance_cards,ray_rest,ray_source_triangles,ray_proxy_triangles\n");
    }
    if (!FFarmMarkings::Build(*Root, Map, DataRoot, Error) ||
        !Ambient.Open(*Root, Binding.Flowers, Map.Seed, Map.Display.Bees, Map.Display.Petals)) return false;
    if (bHardwareCrops && NanitePlants && Candidates > 0 && Loaded == Candidates && Map.Farm == TEXT("fuyang"))
        Lights.EnableAdaptiveSampling();
    // This only filters primary draws. Off-camera instances stay in the ray tracing scene.
    if (((Raster && !bHardwareCrops) || (bHardwareCrops && FParse::Param(FarmArguments(), TEXT("FarmHardwareOcclusion")))) &&
        !FParse::Param(FarmArguments(), TEXT("NoFarmOcclusion")))
        Occlusion = FSceneViewExtensions::NewExtension<FFarmOcclusion>(Owner.GetWorld());
    if (ClosedPlate)
        PlateGrid = FSceneViewExtensions::NewExtension<FFarmPlateGrid>(Owner.GetWorld(), TConstArrayView<FFarmSiteInstance>(Plan), Lights);
    UE_LOG(LogFarm, Display, TEXT("Built site %s parts=%d instances=%d batches=%d LOD0=%lld organs=%d joints=%d flowers=%d recorded=%d seconds=%.3f"),
           *Map.LayoutId, Meshes.Num(), Plan.Num(), Groups.Num()+(WarmLevels-1)*Crops.Num(), FullTriangles, Owner.Organs, Addresses,
           Binding.Flowers.Num(), bRecorded, FPlatformTime::Seconds()-Start);
    return true;
}

TMap<FString,FTransform> FFarmSite::Anchors() const
{
    TMap<FString,FTransform> Result;
    const double X = 50*(Map.East + Map.West), Y = -50*(Map.North + Map.South);
    Result.Add(TEXT("west_wall"), FTransform(FVector(100*Map.West,Y,170)));
    Result.Add(TEXT("east_wall"), FTransform(FRotator(0,180,0), FVector(100*Map.East,Y,170)));
    Result.Add(TEXT("north_wall"), FTransform(FRotator(0,90,0), FVector(X,-100*Map.North,170)));
    Result.Add(TEXT("south_wall"), FTransform(FRotator(0,-90,0), FVector(X,-100*Map.South,170)));
    for (const auto& Rack : Map.Racks)
        Result.Add(Rack.Id, FTransform(FRotator(0,-Rack.Yaw,0), FVector(100*Rack.X,-100*Rack.Y,100*Rack.FirstLip)));
    return Result;
}

void FFarmSite::Configure(int32 Lod)
{
    bFarDetail = (FarmRaster() || bHardwareCrops) && !FParse::Param(FarmArguments(), TEXT("FarmFullDetail"));
    if (FParse::Param(FarmArguments(), TEXT("SiteCheck")))
    {
        if (FParse::Value(FarmArguments(), TEXT("SitePlantLod="), Lod)) bFarDetail = false;
        Lod = FMath::Clamp(Lod, 0, 4);
        UE_LOG(LogFarm, Display, TEXT("Site plant LOD override=%d (0 automatic)"), Lod);
    }
    ForcedCropLevel = FMath::Clamp(Lod,0,4);
    CropEyes.Reset();
}

int32 FFarmSite::FCrop::MotionBatch(int32 Level, int32 Capacity, bool RayTracing)
{
    for (int32 I = 4; I < Levels.Num(); ++I)
    {
        const auto& Page = Levels[I];
        if (Page.Model == Level && Page.bTraceMotion == RayTracing &&
            Page.Members.Num()+Page.Arriving.Num() < Capacity) return I;
    }

    // Only moving instances need the mesh's original WPO materials.
    // In RT each page also needs its own bounded BLAS allocation.
    auto* Base = Levels[Level].Component.Get();
    if (!Base || !Base->GetOwner()) return INDEX_NONE;
    auto* Batch = NewObject<UInstancedStaticMeshComponent>(Base->GetOwner(),NAME_None,RF_Transient);
    Batch->SetMobility(EComponentMobility::Movable);
    Batch->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Batch->SetCanEverAffectNavigation(false);
    Batch->SetStaticMesh(Base->GetStaticMesh());
    if (Base->GetStaticMesh()->HasValidNaniteData())
    {
        Batch->SetForceDisableNanite(true);
        Batch->SetMaterial(0, MovingLeaves.Get());
        if (MovingFruit) Batch->SetMaterial(1, MovingFruit.Get());
    }
    Batch->SetRemoveSwap();
    Batch->SetNumCustomDataFloats(3);
    Batch->bEvaluateWorldPositionOffset = true;
    Batch->bEvaluateWorldPositionOffsetInRayTracing = RayTracing;
    Batch->SetBoundsScale(FarmBoundsScale);
    Batch->RegisterComponent();
    auto& Page = Levels.AddDefaulted_GetRef();
    Page.Component = Batch;
    Page.Model = Level;
    Page.bTraceMotion = RayTracing;
    return Levels.Num()-1;
}

// Match Canopy.ush exactly. Even a single nonzero twist needs the full path.
bool FFarmSite::IsDeformed(float Base, int32 Count, TConstArrayView<FVector4f> Motion) const
{
    const int32 Start = int32(FMath::Abs(Base)) - 1;
    if (Start < 0 || Count <= 0 || Count > CropJoints.Num() - Start) return true;
    for (int32 J = Start; J < Start + Count; ++J)
    {
        const int32 Id = int32(CropJoints[J]);
        if (Id == INDEX_NONE) continue;
        if (!Motion.IsValidIndex(Id)) return true;
        const auto& V = Motion[Id];
        if (V.X != 0 || V.Y != 0 || V.Z != 0 || V.W != 0) return true;
    }
    return false;
}

// UE chooses a BLAS per component, while automatic ISM raster LOD is per
// instance. A decimated leaf under the original curved shell can lose almost
// all of its direct light. Use the same actual triangles in both passes.
bool FFarmSite::UpdateCrops(const FVector& Eye, TConstArrayView<FVector> Cameras, float Projection, bool Cut,
                            TConstArrayView<FVector4f> Motion, bool NewFrame)
{
    Cut |= CropEyes.Num() != 1+Cameras.Num();
    bool Same = !Cut && !NewFrame && CropProjection == Projection;
    if (!Cut)
    {
        for (int32 I = 0; I < CropEyes.Num(); ++I)
        {
            const FVector& P = I == 0 ? Eye : Cameras[I-1];
            Same &= P == CropEyes[I];
            Cut |= FVector::DistSquared(P,CropEyes[I]) > 10000.;
        }
    }
    if (Same) return true;
    if (DeferredCrops && (ForcedCropLevel == 0 || ForcedCropLevel > 2))
    {
        if (!DeferredCrops->Load(*this)) return false;
        DeferredCrops.Reset();
    }
    CropEyes.Reset();
    CropEyes.Add(Eye);
    CropEyes.Append(Cameras.GetData(),Cameras.Num());
    CropProjection = Projection;
    const bool Test = FParse::Param(FarmArguments(),TEXT("SiteCheck"));
    // Preserve curled leaves and their own shadows within the local
    // three-tube footprint. A simpler shell can unfold under an oblique
    // tube and expose a whole leaf at once. Move BOTH passes together.
    double Near = Raster && !bHardwareCrops ? 362. : 0.;
    if (Raster && !bHardwareCrops && FParse::Value(FarmArguments(), TEXT("FarmDetail="), Near))
        Near = FMath::Clamp(Near, 0., 480.);
    int32 Totals[4] = {};
    int32 Moves = 0;
    int32 Active = 0, Pages = 0, Pool = 0, Largest = 0;
    int32 RestCount = 0, ViewMotion = 0, TraceCount = 0;
    int64 InstanceTriangles = 0, InstanceCards = 0;
    int32 RayRest = 0;
    int64 RaySource = 0, RayProxy = 0;
    TArray<FTransform> Places;
    TArray<float> InstanceData;
    TArray<int32,TInlineAllocator<32>> PendingMotion;
    for (auto& Family : Crops)
    {
        PendingMotion.Reset();
        for (int32 I = 0; I < Family.Patches.Num(); ++I)
        {
            auto& Patch = Family.Patches[I];
            int32 Next = ForcedCropLevel-1;
            const bool Far = Next == 0 && bFarDetail && Family.bStrawberry;
            if (Next == INDEX_NONE || Far)
            {
                // Same screen-diameter cuts as FarmMesh. Select the finest
                // requested by any active view. Hold a finer level for 8%
                // on retreat, except after a cut, a seek or a settings change.
                constexpr double Size[] = {.62, .22, .085};
                double D2 = FVector::DistSquared(Eye,Patch.Center) / (Projection*Projection);
                constexpr double PreviewProjection = 2.195; // 78 degrees, 16:9
                for (const FVector& P : Cameras)
                    D2 = FMath::Min(D2, FVector::DistSquared(P,Patch.Center)/FMath::Square(PreviewProjection));
                Next = 0;
                if (Far)
                {
                    // R86 shell samples differ by ~5.1 mm at the 95th
                    // percentile, or ~0.85 px at the 2160p HWRT cut.
                    // Retain both sides even for off-screen GI hits.
                    const double Scale = FMath::Max(1., Patch.Placement.GetMaximumAxisScale());
                    const double Limit = (bHardwareCrops ? 648. : 540.) * Scale *
                                         (!Cut && Patch.Level == 0 ? 1.08 : 1.);
                    Next = D2 > Limit * Limit ? 1 : 0;
                }
                while (!Far && Next < 3)
                {
                    const bool Hold = !Cut && Patch.Level != INDEX_NONE && Patch.Level <= Next;
                    const double Limit = Size[Next] * (Hold ? .92 : 1.);
                    if (FMath::Square(Patch.Radius) >= D2 * Limit * Limit) break;
                    ++Next;
                }
                if (Near > 0. && Next > 0)
                {
                    const double Reach = Near * (!Cut && Patch.Level == 0 ? 1.08 : 1.);
                    for (const FVector& P : CropEyes)
                    {
                        const FVector D = Patch.Center - P;
                        if (D.X*D.X + 5.*D.Y*D.Y + 4.*D.Z*D.Z <= Reach*Reach)
                        {
                            Next = 0;
                            break;
                        }
                    }
                }
            }
            ++Totals[Next];
            if ((Raster || bRestBatches) && (NewFrame || Patch.Batch == INDEX_NONE))
            {
                Patch.bDeformed = IsDeformed(Patch.Base, Family.JointCount, Motion);
                // PreviousFrameSwitch still needs the last pose on return to
                // rest. Bridge two more source frames to avoid batch churn.
                if (Patch.bDeformed) Patch.MovingFrames = 4;
                else if (Patch.MovingFrames) --Patch.MovingFrames;
            }
            // RT's radius and displacement budget apply only to BLAS updates.
            // Main-view WPO must also follow sub-threshold and distant motion.
            const bool Trace = TraceMotion && (TraceMotion->All || !bRestBatches || Patch.bDeformed) &&
                TraceMotion->Active(Family,Patch,CropEyes,Motion,CropJoints,!Cut && Patch.bTraceMotion);
            const bool Dynamic = Trace || (bRestBatches && bRecorded && Patch.MovingFrames != 0);
            if (Next == Patch.Level && Dynamic == (Patch.Batch >= 4) && Trace == Patch.bTraceMotion) continue;
            ++Moves;
            // Remove all departures before appending any arrivals. Mirror
            // RemoveAtSwap so the moved patch keeps the same solver address.
            if (Patch.Batch != INDEX_NONE)
            {
                auto& Old = Family.Levels[Patch.Batch];
                auto* Component = Old.Component.Get();
                if (!Component || !Old.Members.IsValidIndex(Patch.Slot) || Old.Members[Patch.Slot] != I ||
                    !Component->RemoveInstance(Patch.Slot)) return false;
                if (auto* Proxy = Old.RayProxy.Get())
                {
                    if (!Proxy->RemoveInstance(Patch.Slot)) return false;
                    if (Proxy->GetInstanceCount() == 0) Proxy->MarkRenderStateDirty();
                }
                Old.Members.RemoveAtSwap(Patch.Slot,1,EAllowShrinking::No);
                if (Old.Members.IsValidIndex(Patch.Slot))
                    Family.Patches[Old.Members[Patch.Slot]].Slot = Patch.Slot;
                if (Patch.Batch >= 4 && Old.Members.IsEmpty()) Component->MarkRenderStateDirty();
            }
            Patch.Level = Next;
            Patch.bTraceMotion = Trace;
            if (Dynamic) PendingMotion.Add(I);
            else
            {
                Patch.Batch = Next;
                Family.Levels[Next].Arriving.Add(I);
            }
        }
        // Reuse slots freed by any departures before allocating another page.
        for (int32 I : PendingMotion)
        {
            auto& Patch = Family.Patches[I];
            Patch.Batch = Family.MotionBatch(Patch.Level, Patch.bTraceMotion ? TraceMotion->Capacity : MAX_int32,
                                             Patch.bTraceMotion);
            if (Patch.Batch == INDEX_NONE) return false;
            Family.Levels[Patch.Batch].Arriving.Add(I);
        }
        for (int32 B = 0; B < Family.Levels.Num(); ++B)
        {
            auto& Level = Family.Levels[B];
            if (DeferredCrops && (B == 2 || B == 3))
            {
                if (!Level.Arriving.IsEmpty() || !Level.Members.IsEmpty()) return false;
                continue;
            }
            auto* Batch = Level.Component.Get();
            auto* Proxy = Level.RayProxy.Get();
            if (Level.RayProxy.IsStale() || (Proxy && Proxy->GetInstanceCount() != Level.Members.Num())) return false;
            if (!Batch || Batch->GetInstanceCount() != Level.Members.Num()) return false;
            if (!Level.Arriving.IsEmpty())
            {
                const int32 First = Level.Members.Num();
                Places.Reset(Level.Arriving.Num());
                InstanceData.Reset(3 * Level.Arriving.Num());
                for (int32 I : Level.Arriving)
                {
                    auto& Patch = Family.Patches[I];
                    Patch.Slot = Level.Members.Add(I);
                    Places.Add(Patch.Placement);
                    // Keep the motion address exact. The two independent
                    // tints follow the patch through swaps, LOD and sleep.
                    InstanceData.Add(Patch.Base);
                    InstanceData.Add(Patch.Tone.X);
                    InstanceData.Add(Patch.Tone.Y);
                }
                auto Upload = [&](UInstancedStaticMeshComponent* Target)
                {
                    Target->AddInstances(Places,false,false,false);
                    if (Target->GetInstanceCount() != Level.Members.Num() ||
                        !Target->SetCustomData(First,Level.Members.Num()-1,InstanceData,false)) return false;
                    if (!First) Target->MarkRenderStateDirty(); // Previously empty, possibly no scene proxy.
                    return true;
                };
                if (!Upload(Batch) || (Proxy && !Upload(Proxy))) return false;
                Level.Arriving.Reset();
            }
            if (!CropAuditPath.IsEmpty() && !Level.Members.IsEmpty())
            {
                const int32 Count = Level.Members.Num();
                if (Level.bTraceMotion) TraceCount += Count;
                else if (B >= 4 || (bRecorded && !bRestBatches)) ViewMotion += Count;
                else RestCount += Count;
                const auto& Model = Batch->GetStaticMesh()->GetRenderData()->LODResources[0];
                InstanceTriangles += int64(Count) * Model.GetNumTriangles();
                if (Proxy)
                {
                    RayRest += Count;
                    RaySource += int64(Count) * Model.GetNumTriangles();
                    RayProxy += int64(Count) * Proxy->GetStaticMesh()->GetRenderData()->LODResources[0].GetNumTriangles();
                    if (Proxy->PerInstanceSMCustomData != Batch->PerInstanceSMCustomData) return false;
                }
                // Read after registration as editor card generation can be asynchronous.
                if (const auto* Cards = Model.CardRepresentationData)
                    InstanceCards += int64(Count) * Cards->MeshCardsBuildData.CardBuildData.Num();
            }
            if (Test)
            {
                if (B >= 4)
                {
                    if ((!TraceMotion && !bRestBatches) || !Batch->bEvaluateWorldPositionOffset ||
                        (Level.bTraceMotion && (!TraceMotion || Level.Members.Num() > TraceMotion->Capacity)) ||
                        Batch->bEvaluateWorldPositionOffsetInRayTracing != Level.bTraceMotion) return false;
                    ++Pool;
                    if (!Level.Members.IsEmpty()) ++Pages;
                    Active += Level.Members.Num();
                    Largest = FMath::Max(Largest,Level.Members.Num());
                }
                for (int32 J = 0; J < Level.Members.Num(); ++J)
                {
                    const auto& Patch = Family.Patches[Level.Members[J]];
                    if (Patch.bTraceMotion != Level.bTraceMotion) return false;
                    if (bRestBatches && ((B >= 4) != bool(Patch.bTraceMotion || (bRecorded && Patch.MovingFrames)) ||
                        (bRecorded && B < 4 && IsDeformed(Patch.Base, Family.JointCount, Motion)))) return false;
                    FTransform T;
                    if (Patch.Batch != B || Patch.Level != Level.Model || Patch.Slot != J ||
                        !Batch->GetInstanceTransform(J,T) || !T.Equals(Patch.Placement,.002) ||
                        Batch->PerInstanceSMCustomData[3*J] != Patch.Base ||
                        Batch->PerInstanceSMCustomData[3*J+1] != Patch.Tone.X ||
                        Batch->PerInstanceSMCustomData[3*J+2] != Patch.Tone.Y) return false;
                }
            }
        }
    }
    if (!CropAuditPath.IsEmpty() && (Moves > 0 || Cut))
        CropAudit.Appendf(TEXT("%d,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d,%d,%d,%lld,%d,%lld,%d,%lld,%lld\n"),
                          CropStep, Eye.X, Eye.Y, Eye.Z, Totals[0], Totals[1], Totals[2], Totals[3],
                          RestCount, ViewMotion, TraceCount, Crops.Num()*(DeferredCrops ? 2 : 4), InstanceTriangles, Moves,
                          InstanceCards, RayRest, RaySource, RayProxy);
    if (Test && Moves > 0)
    {
        UE_LOG(LogFarm, Display, TEXT("Site crop batches LOD=%d/%d/%d/%d changed=%d views=%d cut=%d"),
               Totals[0],Totals[1],Totals[2],Totals[3],Moves,CropEyes.Num(),Cut);
        if (TraceMotion || bRestBatches)
            UE_LOG(LogFarm, Display, TEXT("Site moving clusters=%d batches=%d pool=%d largest=%d"), Active,Pages,Pool,Largest);
    }
    return true;
}

void FFarmSite::Update(AFarmMode& Owner, const FVector& Eye, TConstArrayView<FVector> Cameras)
{
    FVector Lamp;
    TArray<FVector,TInlineAllocator<5>> Active;
    if (Owner.Explore && Owner.Explore->Spotlight.Eye(Lamp))
    {
        Active.Append(Cameras.GetData(), Cameras.Num());
        Active.Add(Lamp);
        Cameras = Active;
    }
    Aisle = Walk.Aisle(bExternal ? Owner.Replay[Owner.Step].Position : Eye);
    const auto* Lens = Owner.Observer->GetCameraComponent();
    const float Angle = FMath::DegreesToRadians(.5f * FMath::Clamp(Lens->FieldOfView,5.f,170.f));
    float Projection = FMath::Max(1.f,Lens->AspectRatio)/FMath::Tan(Angle);
    if (bFarDetail && ForcedCropLevel == 1)
    {
        const auto* Client = Owner.GetWorld()->GetGameViewport();
        if (Client && Client->Viewport)
            Projection *= FMath::Max(1.f, Client->Viewport->GetSizeXY().Y / 2160.f);
    }
    const bool Seek = bRecorded && CropStep != INDEX_NONE && Owner.Step != CropStep && Owner.Step != CropStep + Owner.Stride;
    const bool NewFrame = (TraceMotion || (bRecorded && (Raster || bRestBatches))) &&
                          (bExternal || CropStep != Owner.Step);
    CropStep = Owner.Step;
    if (!UpdateCrops(Eye,Cameras,Projection,Seek,Owner.Motion,NewFrame))
    {
        UE_LOG(LogFarm,Error,TEXT("Failed to update site crop level or joint address"));
        Owner.Stop(false);
        return;
    }
    Lights.UpdateSampling(*Lens);
    Lights.Update(Eye, Cameras);
    if (Raster)
    {
        FFarmShadow& Shadows = Raster->Shadow;
        Shadows.BeginFrame();
        // Level changes move instances between batches. Even a stationary
        // camera needs new depth on every update of the organ texture.
        for (const auto& Family : Crops)
        {
            for (const auto& Patch : Family.Patches)
            {
                const auto* Batch = Family.Levels[Patch.Batch].Component.Get();
                if (!Batch) continue;
                const bool Moving = bFullCasters || Patch.bDeformed;
                float Bend = -1.f;
                if (Moving && !Family.JointLimits.IsEmpty())
                {
                    // Bound every vertex of every resident LOD by the current
                    // translation plus |twist| times the longest weighted lever.
                    const int32 First = FMath::RoundToInt(FMath::Abs(Patch.Base)) - 1;
                    Bend = 0.f;
                    for (int32 J = 0; J < Family.JointLimits.Num(); ++J)
                    {
                        if (!CropJoints.IsValidIndex(First + J)) { Bend = -1.f; break; }
                        const int32 Id = int32(CropJoints[First + J]);
                        if (Id == INDEX_NONE) continue;
                        if (!Owner.Motion.IsValidIndex(Id)) { Bend = -1.f; break; }
                        const auto& M = Owner.Motion[Id];
                        const auto& W = Family.JointLimits[J];
                        const float Radius = W.X * FMath::Sqrt(M.X*M.X + M.Y*M.Y + M.Z*M.Z) + W.Y * FMath::Abs(M.W);
                        Bend = FMath::Max(Bend, 100.f * Radius + .1f);
                    }
                }
                UStaticMesh* Projected = Family.ShadowMesh ? Family.ShadowMesh.Get() : Batch->GetStaticMesh().Get();
                Shadows.Add(Projected, Patch.Placement, Moving ? Patch.Base : 0.f, Patch.Circuit, Bend);
            }
        }
        Raster->Aircraft(Owner.Body, Owner.Blades);
        TArray<FVector,TInlineAllocator<6>> Receivers;
        Receivers.Append(Cameras.GetData(), Cameras.Num());
        if (const auto* Body = Owner.Body.FindRef(TEXT("airframe")).Get()) Receivers.Add(Body->GetComponentLocation());
        Shadows.FinishFrame(Eye, Receivers);
    }
    if (bExternal) Ambient.Update(Eye, MakeArrayView(&Owner.Replay[Owner.Step], 1), 0, Owner.Motion);
    else if (bRecorded) Ambient.Update(Eye, Owner.Replay, Owner.Step, Owner.Motion);
    else Ambient.Update(Eye, {}, INDEX_NONE, {}, Time);
}

void FFarmSite::Close()
{
    if (!CropAuditPath.IsEmpty())
    {
        FFileHelper::SaveStringToFile(CropAudit, *CropAuditPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        CropAuditPath.Reset();
        CropAudit.Reset();
    }
    Ambient.Close();
    if (Occlusion) Occlusion->Close();
    Occlusion.Reset();
    PlateGrid.Reset();
    Lights.Close();
    Raster.Reset();
    LightingData.Reset();
    if (StaticRoot.IsValid()) StaticRoot->Destroy();
    StaticRoot.Reset();
    Crops.Reset();
    DeferredCrops.Reset();
    CropJoints.Reset();
    TraceMotion.Reset();
    CropEyes.Reset();
    CropStep = INDEX_NONE;
}
