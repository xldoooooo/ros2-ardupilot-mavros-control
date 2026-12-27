// Local exhibition scene. Only a structurally identical layout may bind recorded motion.
#include "FarmSite.h"
#include "FarmRaster.h"
#include "FarmRecording.h"
#include "FarmBinding.h"
#include "FarmLibrary.h"
#include "FarmMarkings.h"
#include "FarmMesh.h"
#include "FarmMode.h"
#include "FarmExplore.h"
#include "FarmProfile.h"
#include "FarmSitePlan.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"
#include "RenderUtils.h"
#include "StaticMeshResources.h"
#include "Serialization/JsonSerializer.h"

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
        const auto Mesh = (*Meshes)[Id]->AsObject();
        int64 Offset;
        int32 V, I;
        return Mesh && Mesh->TryGetNumberField(TEXT("offset"), Offset) && Offset >= 0 && Offset % 4 == 0 &&
            Mesh->TryGetNumberField(TEXT("vertices"), V) && V > 0 &&
            Mesh->TryGetNumberField(TEXT("indices"), I) && I > 0 && I % 3 == 0 &&
            (int64(V) * 14 + I) * 4 <= Bytes - Offset;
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
        }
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
    TArray<int32> Circuits;
    UMaterialInstanceDynamic* Lamp = nullptr;
};

UStaticMesh* Prototype(const FJsonObject& Part, const FJsonObject& Library,
                       const TArray64<uint8>& Bytes, UMaterialInterface* Parent, UMaterialInterface* Fruit,
                       int32 SingleLevel = INDEX_NONE, TArray<FVector2f>* Limits = nullptr)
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
    for (int32 I = 0; I < Ids.Num(); ++I)
    {
        if (!Meshes.IsValidIndex(Ids[I]) || !Meshes[Ids[I]]->AsObject() ||
            !FarmLibrary::DecodeMesh(*Meshes[Ids[I]]->AsObject(), Bytes, Sections[I])) return nullptr;
        if (Limits)
        {
            // Canopy.ush adds w * (translation + twist * lever). Take the
            // maximum lever and weight over the real vertices of all levels.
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

// This viewer is the only owner of the temporary ray tracing overrides.
// SimulationCount=1 reuses one deformed leaf mesh across all instances,
// which is invalid when each placement has its own signed joint address.
struct FFarmSite::FMotionPass
{
    TArray<float> Indices;
    IConsoleVariable* WPO = nullptr;
    IConsoleVariable* Count = nullptr;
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
        UE_LOG(LogFarm,Display,TEXT("Site RT WPO=%d instances=%d capacity=%d radius_cm=%.0f threshold_mm=%.3f all=%d"),
               WPO->GetInt(),Count->GetInt(),Capacity,RadiusCm,1000.f*Threshold,All);
        return WPO->GetInt() == 1 && Count->GetInt() == -1;
    }

    ~FMotionPass()
    {
        // Remove only this viewer's entries, including their priority.
        if (WPO) WPO->Unset(ECVF_SetByTemp,Tag);
        if (Count) Count->Unset(ECVF_SetByTemp,Tag);
    }

    bool Active(const FCrop& Family, const FCrop::FPatch& Patch, TConstArrayView<FVector> Eyes,
                TConstArrayView<FVector4f> Motion, bool Hold) const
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
    TArray64<uint8> Bytes;
    Error = TEXT("无法载入场景模块");
    if (!Library || Library->GetStringField(TEXT("library")) != TEXT("site-art-v1") ||
        !FFileHelper::LoadFileToArray(Bytes, *(Folder / TEXT("geometry.bin")))) return false;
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
    if (!CheckLeafPoses(*Library, Parts, Alternates, Bytes.Num(), Error)) return false;
    TArray<FFarmSiteInstance> Plan;
    const bool FuyangKit = Parts.Contains(TEXT("fy-rail")) && Parts.Contains(TEXT("fy-rail-1")) &&
                            Parts.Contains(TEXT("fy-rail-2")) && Parts.Contains(TEXT("fy-anchor"));
    if (!MakeFarmSitePlan(Map, Plan, Error, Parts.Contains(TEXT("lamp-45")), FuyangKit)) return false;
    if (Alternates)
        for (auto& Item : Plan)
            if (Item.bAlternateLeaves) Item.Name += TEXT("-leaf");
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
            Group.Bases.Add(Base);
            Group.Circuits.Add(Lights.Index(Item));
        }
    }
    if (!Lights.Valid()) { Error = TEXT("灯具信息不完整"); return false; }
    const int32 Addresses = Binding.Indices.Num();
    auto* Indices = JointTable(Binding.Indices);
    if (!Indices) { Error = TEXT("场景关节总数超出贴图容量"); return false; }
    if (FarmRaster() && Map.Lights)
    {
        Error = TEXT("照明布局与当前场地不一致，请重新应用布局");
        if (!LightingData) return false;
        Raster = FSceneViewExtensions::NewExtension<FFarmRaster>(Owner.GetWorld(), Owner.Table.Get(), Indices);
        if (!Lights.Attach(Raster.ToSharedRef(), LightingData.ToSharedRef())) return false;
    }
    auto* Metal = HallSurface();
    auto* Floor = Slab.Make(Solid, *Root);
    auto* Leaves = Hall.Make(Plant, *Root);
    auto* Fruit = Hall.Make(Berry, *Root);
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
    if (!FarmRaster())
    {
        float Chroma = .12f;
        FParse::Value(FarmArguments(), TEXT("LeafReturnChroma="), Chroma);
        Leaves->SetScalarParameterValue(TEXT("LeafReturnChroma"), FMath::Clamp(Chroma, 0.f, 1.f));
    }
    Leaves->SetScalarParameterValue(TEXT("Centered"), 1);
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
        if (TraceMotion->Open()) TraceMotion->Indices = MoveTemp(Binding.Indices);
        else
        {
            TraceMotion.Reset();
            UE_LOG(LogFarm, Warning, TEXT("Site ray tracing deformation unavailable, keeping rest-pose shadows"));
        }
    }
    if (Raster && !FParse::Param(FarmArguments(), TEXT("FarmFullCasters")))
        ShadowJoints = MoveTemp(Binding.Indices);
    TMap<FString, UStaticMesh*> Meshes;
    int64 FullTriangles = 0;
    for (auto& Entry : Groups)
    {
        const auto& Group = Entry.Value;
        const FString Name = Group.Part->GetStringField(TEXT("name"));
        const bool Crop = !Group.Bases.IsEmpty();
        const bool HasFruit = Name.StartsWith(TEXT("crop-strawberry-"));
        auto* Skin = Group.Lamp ? Group.Lamp : Crop ? Leaves : Name.StartsWith(TEXT("floor")) ? Floor : Metal;
        FCrop* Family = Crop ? &Crops.AddDefaulted_GetRef() : nullptr;
        if (Family)
        {
            Family->Levels.SetNum(4);
            Family->JointCount = Group.Part->GetIntegerField(TEXT("count"));
            if (TraceMotion) Family->JointLimits.SetNumZeroed(Family->JointCount);
        }
        for (int32 Level = 0; Level < (Crop ? 4 : 1); ++Level)
        {
            const FString Key = Crop ? FString::Printf(TEXT("%s:%d"), *Name, Level) : Name;
            auto*& Mesh = Meshes.FindOrAdd(Key);
            if (!Mesh)
            {
                Mesh = Prototype(*Group.Part, *Library, Bytes, Crop ? Plant : Solid,
                                 HasFruit ? Berry : nullptr, Crop ? Level : INDEX_NONE,
                                 (Family && TraceMotion) ? &Family->JointLimits : nullptr);
                if (!Mesh) { Error = TEXT("无效网格  ") + Name; return false; }
                // The low-detail trough seals the service channel with a
                // single face. Keep the open recess and its occlusion until
                // the whole two-metre unit subtends a much smaller angle.
                float Override = 0.f;
                if (Raster && (Name == TEXT("bed") || Name.StartsWith(TEXT("bed-"))) &&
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
            auto* Batch = NewObject<UInstancedStaticMeshComponent>(Root);
            Batch->SetMobility(Crop ? EComponentMobility::Movable : EComponentMobility::Static);
            Batch->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Batch->SetCanEverAffectNavigation(false);
            Batch->SetStaticMesh(Mesh);
            Batch->SetMaterial(0, Skin);
            if (HasFruit) Batch->SetMaterial(1, Fruit);
            if (Crop)
            {
                Batch->SetRemoveSwap();
                Batch->SetNumCustomDataFloats(1);
                // The runtime setters ignore unregistered or still-empty batches.
                Batch->bEvaluateWorldPositionOffset = bRecorded;
                Batch->bEvaluateWorldPositionOffsetInRayTracing = false;
                Batch->SetBoundsScale(FarmBoundsScale);
                Family->Levels[Level].Component = Batch;
                Family->Levels[Level].Model = Level;
                if (Level == 0)
                {
                    const auto Bounds = Mesh->GetBounds();
                    Family->Patches.Reserve(Group.Transforms.Num());
                    for (int32 I = 0; I < Group.Transforms.Num(); ++I)
                    {
                        const auto& T = Group.Transforms[I];
                        const float Radius = float(Bounds.SphereRadius * FarmBoundsScale * T.GetMaximumAxisScale());
                        Family->Patches.Add({T, T.TransformPosition(Bounds.Origin), Radius, Group.Bases[I], Group.Circuits[I]});
                    }
                }
            }
            else Batch->AddInstances(Group.Transforms, false, false, false);
            Batch->RegisterComponent();
        }
        const int32 MeshId = Group.Part->GetIntegerField(TEXT("mesh"));
        const auto& Description = Library->GetArrayField(TEXT("meshes"))[MeshId]->AsObject();
        FullTriangles += int64(Group.Transforms.Num()) * (Description->GetIntegerField(TEXT("indices"))/3);
    }
    Bytes.Empty();
    if (!FFarmMarkings::Build(*Root, Map, DataRoot, Error) ||
        !Ambient.Open(*Root, Binding.Flowers, Map.Seed, Map.Display.Bees, Map.Display.Petals)) return false;
    UE_LOG(LogFarm, Display, TEXT("Built site %s parts=%d instances=%d batches=%d LOD0=%lld organs=%d joints=%d flowers=%d recorded=%d seconds=%.3f"),
           *Map.LayoutId, Meshes.Num(), Plan.Num(), Groups.Num()+3*Crops.Num(), FullTriangles, Owner.Organs, Addresses,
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
    if (FParse::Param(FarmArguments(), TEXT("SiteCheck")))
    {
        FParse::Value(FarmArguments(), TEXT("SitePlantLod="), Lod);
        Lod = FMath::Clamp(Lod, 0, 4);
        UE_LOG(LogFarm, Display, TEXT("Site plant LOD override=%d (0 automatic)"), Lod);
    }
    ForcedCropLevel = FMath::Clamp(Lod,0,4);
    CropEyes.Reset();
}

int32 FFarmSite::FCrop::MotionBatch(int32 Level, int32 Capacity)
{
    for (int32 I = 4; I < Levels.Num(); ++I)
    {
        const auto& Page = Levels[I];
        if (Page.Model == Level && Page.Members.Num()+Page.Arriving.Num() < Capacity) return I;
    }

    // Pool per populated variant and LOD. The mesh, shading and joint
    // tables remain shared with static instances; only the BLAS is private.
    auto* Base = Levels[Level].Component.Get();
    if (!Base || !Base->GetOwner()) return INDEX_NONE;
    auto* Batch = NewObject<UInstancedStaticMeshComponent>(Base->GetOwner(),NAME_None,RF_Transient);
    Batch->SetMobility(EComponentMobility::Movable);
    Batch->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Batch->SetCanEverAffectNavigation(false);
    Batch->SetStaticMesh(Base->GetStaticMesh());
    for (int32 I = 0; I < Base->GetNumMaterials(); ++I) Batch->SetMaterial(I,Base->GetMaterial(I));
    Batch->SetRemoveSwap();
    Batch->SetNumCustomDataFloats(1);
    Batch->bEvaluateWorldPositionOffset = true;
    Batch->bEvaluateWorldPositionOffsetInRayTracing = true;
    Batch->SetBoundsScale(FarmBoundsScale);
    Batch->RegisterComponent();
    auto& Page = Levels.AddDefaulted_GetRef();
    Page.Component = Batch;
    Page.Model = Level;
    return Levels.Num()-1;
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
    CropEyes.Reset();
    CropEyes.Add(Eye);
    CropEyes.Append(Cameras.GetData(),Cameras.Num());
    CropProjection = Projection;
    const bool Test = FParse::Param(FarmArguments(),TEXT("SiteCheck"));
    // Preserve curled leaves and their own shadows within the local
    // three-tube footprint. A simpler shell can unfold under an oblique
    // tube and expose a whole leaf at once. Move BOTH passes together.
    double Near = Raster ? 362. : 0.;
    if (Raster && FParse::Value(FarmArguments(), TEXT("FarmDetail="), Near))
        Near = FMath::Clamp(Near, 0., 480.);
    int32 Totals[4] = {};
    int32 Moves = 0;
    int32 Active = 0, Pages = 0, Pool = 0, Largest = 0;
    TArray<FTransform> Places;
    TArray<float> Bases;
    TArray<int32,TInlineAllocator<32>> PendingMotion;
    for (auto& Family : Crops)
    {
        PendingMotion.Reset();
        for (int32 I = 0; I < Family.Patches.Num(); ++I)
        {
            auto& Patch = Family.Patches[I];
            int32 Next = ForcedCropLevel-1;
            if (Next == INDEX_NONE)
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
                while (Next < 3)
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
            const bool Dynamic = TraceMotion && TraceMotion->Active(Family,Patch,CropEyes,Motion,!Cut && Patch.Batch >= 4);
            if (Next == Patch.Level && Dynamic == (Patch.Batch >= 4)) continue;
            ++Moves;
            // Remove all departures before appending any arrivals. Mirror
            // RemoveAtSwap so the moved patch keeps the same solver address.
            if (Patch.Batch != INDEX_NONE)
            {
                auto& Old = Family.Levels[Patch.Batch];
                auto* Component = Old.Component.Get();
                if (!Component || !Old.Members.IsValidIndex(Patch.Slot) || Old.Members[Patch.Slot] != I ||
                    !Component->RemoveInstance(Patch.Slot)) return false;
                Old.Members.RemoveAtSwap(Patch.Slot,1,EAllowShrinking::No);
                if (Old.Members.IsValidIndex(Patch.Slot))
                    Family.Patches[Old.Members[Patch.Slot]].Slot = Patch.Slot;
                if (Patch.Batch >= 4 && Old.Members.IsEmpty()) Component->MarkRenderStateDirty();
            }
            Patch.Level = Next;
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
            Patch.Batch = Family.MotionBatch(Patch.Level,TraceMotion->Capacity);
            if (Patch.Batch == INDEX_NONE) return false;
            Family.Levels[Patch.Batch].Arriving.Add(I);
        }
        for (int32 B = 0; B < Family.Levels.Num(); ++B)
        {
            auto& Level = Family.Levels[B];
            auto* Batch = Level.Component.Get();
            if (!Batch || Batch->GetInstanceCount() != Level.Members.Num()) return false;
            if (!Level.Arriving.IsEmpty())
            {
                const int32 First = Level.Members.Num();
                Places.Reset(Level.Arriving.Num());
                Bases.Reset(Level.Arriving.Num());
                for (int32 I : Level.Arriving)
                {
                    auto& Patch = Family.Patches[I];
                    Patch.Slot = Level.Members.Add(I);
                    Places.Add(Patch.Placement);
                    Bases.Add(Patch.Base);
                }
                Batch->AddInstances(Places,false,false,false);
                if (Batch->GetInstanceCount() != Level.Members.Num() ||
                    !Batch->SetCustomData(First,Level.Members.Num()-1,Bases,false)) return false;
                if (!First) Batch->MarkRenderStateDirty(); // Previously empty, possibly no scene proxy.
                Level.Arriving.Reset();
            }
            if (Test)
            {
                if (B >= 4)
                {
                    if (!TraceMotion || Level.Members.Num() > TraceMotion->Capacity ||
                        !Batch->bEvaluateWorldPositionOffsetInRayTracing) return false;
                    ++Pool;
                    if (!Level.Members.IsEmpty()) ++Pages;
                    Active += Level.Members.Num();
                    Largest = FMath::Max(Largest,Level.Members.Num());
                }
                for (int32 J = 0; J < Level.Members.Num(); ++J)
                {
                    const auto& Patch = Family.Patches[Level.Members[J]];
                    FTransform T;
                    if (Patch.Batch != B || Patch.Level != Level.Model || Patch.Slot != J ||
                        !Batch->GetInstanceTransform(J,T) || !T.Equals(Patch.Placement,.002) ||
                        Batch->PerInstanceSMCustomData[J] != Patch.Base) return false;
                }
            }
        }
    }
    if (Test && Moves > 0)
    {
        UE_LOG(LogFarm, Display, TEXT("Site crop batches LOD=%d/%d/%d/%d changed=%d views=%d cut=%d"),
               Totals[0],Totals[1],Totals[2],Totals[3],Moves,CropEyes.Num(),Cut);
        if (TraceMotion)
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
    const float Projection = FMath::Max(1.f,Lens->AspectRatio)/FMath::Tan(Angle);
    const bool Seek = bRecorded && CropStep != INDEX_NONE && Owner.Step != CropStep && Owner.Step != CropStep + Owner.Stride;
    const bool NewFrame = TraceMotion && (bExternal || CropStep != Owner.Step);
    CropStep = Owner.Step;
    if (!UpdateCrops(Eye,Cameras,Projection,Seek,Owner.Motion,NewFrame))
    {
        UE_LOG(LogFarm,Error,TEXT("Failed to update site crop level or joint address"));
        Owner.Stop(false);
        return;
    }
    Lights.Update(Eye, Cameras);
    if (Raster)
    {
        FFarmShadow& Shadows = Raster->Shadow;
        Shadows.BeginFrame();
        // The shadow atlas only needs the current pose. Keep the exact signed
        // address if any bound organ moves, however little, or on invalid input.
        // Site addresses are one-based. Zero denotes a verified rest pose here.
        auto ShadowBase = [&](float Base, int32 Count) -> float
        {
            const int32 Start = int32(FMath::Abs(Base)) - 1;
            if (Start < 0 || Count <= 0 || Count > ShadowJoints.Num() - Start) return Base;
            for (int32 J = Start; J < Start + Count; ++J)
            {
                const int32 Id = int32(ShadowJoints[J]);
                if (Id == INDEX_NONE) continue;
                if (!Owner.Motion.IsValidIndex(Id)) return Base;
                const auto& V = Owner.Motion[Id];
                if (V.X != 0 || V.Y != 0 || V.Z != 0 || V.W != 0) return Base;
            }
            return 0.f;
        };
        // Level changes move instances between batches. Even a stationary
        // camera needs new depth on every update of the organ texture.
        for (const auto& Family : Crops)
        {
            for (const auto& Patch : Family.Patches)
            {
                const auto* Batch = Family.Levels[Patch.Batch].Component.Get();
                if (Batch)
                    Shadows.Add(Batch->GetStaticMesh(), Patch.Placement, ShadowBase(Patch.Base, Family.JointCount), Patch.Circuit);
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
    Ambient.Close();
    Lights.Close();
    Raster.Reset();
    LightingData.Reset();
    if (StaticRoot.IsValid()) StaticRoot->Destroy();
    StaticRoot.Reset();
    Crops.Reset();
    ShadowJoints.Reset();
    TraceMotion.Reset();
    CropEyes.Reset();
    CropStep = INDEX_NONE;
}
