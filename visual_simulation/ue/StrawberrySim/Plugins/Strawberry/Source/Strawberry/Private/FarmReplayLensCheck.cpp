// Read back real tiles from the paused local player. Never opens a sensor socket.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmSite.h"
#include "SFarmRigEditor.h"
#include "Components/StaticMeshComponent.h"
#include "Misc/CommandLine.h"
#include "Serialization/JsonSerializer.h"
#include "UnrealClient.h"

void FFarmExplore::CheckReplayLenses()
{
    const TCHAR* Cmd = FCommandLine::Get();
    if (CheckMode != TEXT("site") || !FParse::Param(Cmd,TEXT("SiteCheck")) ||
        !FParse::Param(Cmd,TEXT("ReplayLensCheck")) || !Site || Site->bExternal || !Site->bRecorded ||
        !bLoaded || !Site->Recording || Farm.bResearch || Farm.Port || Farm.Receiver ||
        Farm.AirframeId != TEXT("04") || Farm.Replay.Num() < 3 ||
        !FPaths::IsSamePath(UserRoot,Farm.Output) || FPaths::FileExists(UserRoot / TEXT("Rigs/active-04.json")))
        return Farm.Stop(false);
    if (FScreenshotRequest::IsScreenshotRequested()) return;

    const FString Trace = Farm.Output / TEXT("replay-lenses.csv");
    const FString Parts = Farm.Output / TEXT("replay-housings.csv");
    const int32 Samples = Site->Map.Aisles.Num() + 2;
    auto Grid = [&](int32 I) { return Farm.Output / FString::Printf(TEXT("lens-grid-%02d.png"),I); };
    if (!CheckWait && CheckStep && IFileManager::Get().FileSize(*Grid(CheckStep-1)) <= 0)
        return Farm.Stop(false);
    if (CheckStep == Samples)
    {
        TArray<FString> Lines;
        if (!FFileHelper::LoadFileToStringArray(Lines,*Trace) || Lines.Num() != 1 + Samples*3)
            return Farm.Stop(false);
        CloseRig();
        UE_LOG(LogFarm,Display,TEXT("ExploreCheck passed, recorded preview samples=%d lenses=3"), Samples);
        return FinishCheck();
    }

    if (!CheckWait)
    {
        bPaused = true;
        // First state, one genuine flight pose near the centre of every
        // aisle, then the last state. Do not synthesize or retime a sample.
        Farm.Step = CheckStep ? Farm.Replay.Num()-1 : 0;
        if (CheckStep > 0 && CheckStep < Samples-1)
        {
            const auto& A = Site->Map.Aisles[CheckStep-1];
            const FVector Middle(50*(A.West+A.East), -100*A.Y, 150);
            double Best = TNumericLimits<double>::Max();
            for (int32 I = 0; I < Farm.Replay.Num(); ++I)
            {
                const auto& P = Farm.Replay[I].Position;
                if (FMath::Abs(P.Y-Middle.Y) > 50*A.Width || P.X < 100*A.West || P.X > 100*A.East) continue;
                const double D = FVector::DistSquared(Middle,P);
                if (D < Best) { Farm.Step = I; Best = D; }
            }
            if (Best == TNumericLimits<double>::Max()) return Farm.Stop(false);
        }
        const auto& State = Farm.Replay[Farm.Step];
        if (State.Index != Farm.Step || State.SourceKind != TEXT("replay") || State.CameraIds.Num() != 3 ||
            State.RigHash.Len() != 64 || State.SessionId.IsEmpty()) return Farm.Stop(false);
        ApplyPose();
        if (Farm.bFinished) return;
        if (!CheckStep)
        {
            // Require a frozen preset for this diagnostic. The actual draft
            // is exported separately for independent canonical hash checking.
            FString Json, Identity, Error;
            TSharedPtr<FJsonObject> Preset;
            if (!FFileHelper::LoadFileToString(Json, *(DataRoot() / TEXT("rigs/04/camera_rig.json"))) ||
                !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json),Preset) || !Preset ||
                !Preset->TryGetStringField(TEXT("rig_hash"), Identity) || Identity != State.RigHash)
            {
                UE_LOG(LogFarm,Error,TEXT("ReplayLensCheck requires a frozen 04 preset matching the recorded rig"));
                return Farm.Stop(false);
            }
            OpenRig(true,true);
            if (!RigEditor || !RigEditor->Draft.Save(Farm.Output / TEXT("replay-assembly.json"), false, Error))
                return Farm.Stop(false);
            const auto Encoding = FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM;
            if (!FFileHelper::SaveStringToFile(
                    TEXT("frame,source_s,source_session,source_rig,layout_hash,preview_session,preview_rig,camera_id,")
                    TEXT("width,height,fx,fy,cx,cy,x_cm,y_cm,z_cm,qx,qy,qz,qw\n"),
                    *Trace, Encoding, &IFileManager::Get(), FILEWRITE_NoReplaceExisting) ||
                !FFileHelper::SaveStringToFile(TEXT("frame,mount_id,x_cm,y_cm,z_cm,qx,qy,qz,qw\n"),
                    *Parts, Encoding, &IFileManager::Get(), FILEWRITE_NoReplaceExisting)) return Farm.Stop(false);
        }
        else if (RigEditor)
        {
            // Reopen on a held source pose for the normal first-view warmup.
            RigEditor->SetView(SFarmRigEditor::EView::Assembly);
            RigEditor->ShowPreview();
        }
    }

    if (!RigEditor || !RigEditor->IsPreviewing() || !RigEditor->bInstalled ||
        RigEditor->Draft.Changed() || RigEditor->Streams.Num() != 3 || !RigEditor->Host.Tile ||
        !RigEditor->Host.Snapshot) return Farm.Stop(false);
    UpdateRig(0);
    if (++CheckWait < 21) return;
    const auto& State = Farm.Replay[Farm.Step];
    TSet<const UObject*> Targets;
    for (const int32 I : RigEditor->Streams)
    {
        const FString Id = RigEditor->Draft.Id(I);
        const auto Tile = RigEditor->Host.Tile(Id);
        FString Error;
        if (!State.CameraIds.Contains(Id) || !Tile.Image || !Tile.Image->GetResourceObject() ||
            !FMath::IsNearlyEqual(Tile.SourceSeconds, State.Time, 1.e-9) ||
            !RigEditor->Host.Snapshot(Id, Error)) return Farm.Stop(false);
        Targets.Add(Tile.Image->GetResourceObject());
    }
    if (Targets.Num() != 3) return Farm.Stop(false);
    for (const FString& Id : {FString(TEXT("gimbal")), FString(TEXT("gimbal2"))})
    {
        const auto* Item = Farm.Body.FindRef(Id).Get();
        const auto* Joint = State.Gimbals.Find(Id);
        if (!IsValid(Item) || !Joint) return Farm.Stop(false);
        const FVector P = Item->GetComponentLocation();
        const FQuat R = Item->GetComponentQuat();
        if (!R.Equals(State.Rotation * (*Joint), 1.e-6)) return Farm.Stop(false);
        const FString Row = FString::Printf(TEXT("%d,%s,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f\n"),
            State.Index, *Id, P.X, P.Y, P.Z, R.X, R.Y, R.Z, R.W);
        if (!FFileHelper::SaveStringToFile(Row, *Parts, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
            &IFileManager::Get(), FILEWRITE_Append)) return Farm.Stop(false);
    }
    FScreenshotRequest::RequestScreenshot(Grid(CheckStep),true,false);
    ++CheckStep;
    CheckWait = 0;
}
