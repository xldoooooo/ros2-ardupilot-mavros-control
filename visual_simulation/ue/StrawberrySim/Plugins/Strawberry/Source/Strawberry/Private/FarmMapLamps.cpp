// Orthographic preview. Only the selected row and its neighbouring aisles
// are projected. Building a world or a lighting cache while dragging is unnecessary.
#include "SFarmMapEditor.h"
#include "FarmLampPlacement.h"
#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonSerializer.h"

void SFarmMapEditor::ReadLamps(const FString& SceneFile)
{
    FString Text, LibraryId;
    TSharedPtr<FJsonObject> Scene;
    const TArray<TSharedPtr<FJsonValue>>* Parts = nullptr;
    if (!FFileHelper::LoadFileToString(Text, *SceneFile) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Scene) || !Scene ||
        !Scene->TryGetStringField(TEXT("library"), LibraryId) || LibraryId != TEXT("site-art-v1") ||
        !Scene->TryGetArrayField(TEXT("parts"), Parts)) return;

    TMap<FString,TArray<FFixture>> Parsed;
    for (const auto& Item : *Parts)
    {
        const TSharedPtr<FJsonObject>* Part = nullptr;
        FString Name;
        if (!Item || !Item->TryGetObject(Part) || !*Part || !(*Part)->TryGetStringField(TEXT("name"), Name)) return;
        const bool Ceiling = Name == TEXT("ceiling");
        if (!Ceiling && !Name.StartsWith(TEXT("lamp"))) continue;
        const TArray<TSharedPtr<FJsonValue>>* Fixtures = nullptr;
        if (!(*Part)->TryGetArrayField(TEXT("fixtures"), Fixtures) || Fixtures->Num() != (Ceiling ? 1 : 3)) return;
        auto& Tubes = Parsed.Add(Name);
        for (const auto& Value : *Fixtures)
        {
            const TSharedPtr<FJsonObject>* Fixture = nullptr;
            const TArray<TSharedPtr<FJsonValue>>* XYZ = nullptr;
            double X, Y, Z, Width;
            if (!Value || !Value->TryGetObject(Fixture) || !*Fixture ||
                !(*Fixture)->TryGetArrayField(TEXT("center"), XYZ) || XYZ->Num() != 3 ||
                !(*XYZ)[0]->TryGetNumber(X) || !(*XYZ)[1]->TryGetNumber(Y) || !(*XYZ)[2]->TryGetNumber(Z) ||
                !(*Fixture)->TryGetNumberField(TEXT("width"), Width) || Width <= 0 ||
                !FMath::IsFinite(X + Y + Z + Width)) return;
            Tubes.Add({FVector(X,Y,Z), Width});
        }
    }
    LampFixtures = MoveTemp(Parsed);
}

void SFarmMapEditor::UpdateLamps()
{
    LampLines.Reset();
    LampHeights.Reset();
    LampInfo.Reset();
    LampCircuits = 0;
    const auto& M = Draft.Map;
    if (!M.Root || Draft.Pick.Kind != EFarmMapKind::Rack || !M.Has(Draft.Pick)) return;
    const auto& R = M.Racks[Draft.Pick.Index];
    LampInfo = FString::Printf(TEXT("%s    /    %d 层    /    "), *R.Id, R.Levels);
    if (!M.Lights) { LampInfo += TEXT("栽培照明已关闭"); return; }
    const FFarmLampBank Bank(R, LampFixtures.Contains(TEXT("lamp-45")));
    const auto* Tubes = LampFixtures.Find(FString(TEXT("lamp")) + Bank.Suffix);
    const auto* Roof = LampFixtures.Find(TEXT("ceiling"));
    if (!Tubes || !Roof || R.Levels <= 0 || Bank.Scale.GetMin() <= 0 || !M.WithinLampPrecision())
    {
        LampInfo += TEXT("无法预览灯位，请检查架排与模型库");
        return;
    }
    auto Project = [&](const FFixture& Tube, FVector2D Origin, double Yaw, FVector Scale, bool Ceiling)
    {
        const auto P = Origin + FVector2D(Tube.Centre.X * Scale.X, Tube.Centre.Y * Scale.Y).GetRotated(Yaw);
        const auto Half = FVector2D(.5 * Tube.Width * Scale.X, 0).GetRotated(Yaw);
        LampLines.Add({P-Half, P+Half, Ceiling});
    };
    for (const auto& A : M.Aisles)
    {
        const int32 South = M.RackIndex(A.SouthRack), North = M.RackIndex(A.NorthRack);
        if (South == INDEX_NONE || North == INDEX_NONE) continue;
        LampCircuits += M.Racks[South].Levels + M.Racks[North].Levels + 1;
        if (South != Draft.Pick.Index && North != Draft.Pick.Index) continue;
        const bool bNorth = North == Draft.Pick.Index;
        for (int32 B = 0; B < R.Bays; ++B)
        {
            const auto Mount = Bank.At(R,bNorth,B);
            for (const auto& Tube : *Tubes)
                Project(Tube, Mount, R.Yaw + (bNorth ? 0. : 180.), Bank.Scale, false);
        }
        if (A.Width <= 0 || M.East <= M.West) continue;
        const FFarmCeilingRun Run(M,A,M.Racks[South],M.Racks[North]);
        for (int32 J = 0; J < Run.Count; ++J)
            Project((*Roof)[0], Run.At(M,A,J), 0, Run.Scale, true);
    }
    // All tiers of a bank share the same plan projection.
    for (int32 Level = 0; Level < R.Levels; ++Level)
        LampHeights.Add(FFarmLampBank::Deck(R,Level) + (*Tubes)[0].Centre.Z);
    LampInfo += FString::Printf(TEXT("架灯高 %.3f – %.3f m    /    全场 %d 路"),
                               LampHeights[0], LampHeights.Last(), LampCircuits);
}
