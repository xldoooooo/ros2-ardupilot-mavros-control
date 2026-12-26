// Explicit offscreen UI acceptance only. Three separate packaged-game processes
// share one isolated Rigs directory; each has an independent FarmOutput.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "SFarmMenu.h"
#include "SFarmRigEditor.h"
#include "UnrealClient.h"

struct FFarmRigJourney
{
    FString Phase, Token, PendingPNG;
    TMap<FString,FTransform> Baseline;
    int32 Aircraft = 0;
    double Started = FPlatformTime::Seconds();

    static bool Write(const FString& File, const FString& Value, bool Append = false)
    {
        return FFileHelper::SaveStringToFile(Value, *File, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
            &IFileManager::Get(), Append ? FILEWRITE_Append : FILEWRITE_NoReplaceExisting);
    }
};

bool FFarmExplore::BeginRigJourney(const FString& Phase, const FString& Root)
{
    const TCHAR* Cmd = FCommandLine::Get();
    if (!FParse::Param(Cmd,TEXT("Explore")) || !FParse::Param(Cmd,TEXT("ExploreDefaults")) ||
        !FParse::Param(Cmd,TEXT("ExploreCheck")) || !FParse::Param(Cmd,TEXT("RenderOffscreen")) ||
        !FParse::Param(Cmd,TEXT("RigCheck")) || FParse::Param(Cmd,TEXT("Observe")) ||
        (Phase != TEXT("save") && Phase != TEXT("reopen") && Phase != TEXT("restored")) ||
        FPaths::IsRelative(Root) || Root.Contains(TEXT("..")) || FPaths::IsUnderDirectory(Root,FPaths::ProjectSavedDir()) ||
        !FPaths::IsSamePath(Farm.Output,Root+TEXT("-")+Phase))
        return false;

    // The runner creates a fresh, unpredictable sibling of the three output
    // folders. Never accept a general UserRoot or a pre-existing user profile.
    const FString Label = FPaths::GetCleanFilename(Root);
    const FString Token = Label.Right(32);
    FString Identity;
    FGuid Nonce;
    if (Label != TEXT("rigui-")+Token || !FGuid::ParseExact(Token, EGuidFormats::Digits, Nonce) ||
        !FFileHelper::LoadFileToString(Identity,*(Root / TEXT("identity.txt"))) ||
        Identity != TEXT("StrawberrySim-RigJourney-v1/")+Token ||
        FPaths::FileExists(Root / (Phase + TEXT(".done"))) ||
        FPaths::FileExists(Farm.Output / TEXT("journey.csv"))) return false;
    const FString Rigs = Root / TEXT("Rigs");
    if (Phase == TEXT("save"))
    {
        if (FPaths::DirectoryExists(Rigs) || FPaths::FileExists(Root / TEXT("reopen.done"))) return false;
    }
    else
    {
        FString Previous;
        if (!FFileHelper::LoadFileToString(Previous,*(Root / (Phase == TEXT("reopen") ?
                TEXT("save.done") : TEXT("reopen.done")))) || !Previous.StartsWith(Token+TEXT(",")) ||
            !FPaths::FileExists(Rigs / TEXT("active-04.json")) ||
            !FPaths::FileExists(Rigs / TEXT("shifted-04.json"))) return false;
    }
    if (!FFarmRigJourney::Write(Farm.Output / TEXT("journey.csv"),
            TEXT("pid,phase,aircraft,step,ok,frame,source_s,ui\n")) ||
        !FFarmRigJourney::Write(Farm.Output / TEXT("lenses.csv"),
            TEXT("batch,camera_id,frame,source_s,width,height,file\n"))) return false;
    RigJourney = MakeShared<FFarmRigJourney>();
    RigJourney->Phase = Phase;
    RigJourney->Token = Token;
    RigJourney->Aircraft = Phase == TEXT("save") ? 0 : 2;
    UserRoot = Root;
    return true;
}

bool FFarmExplore::CheckRigJourney()
{
    using A = EFarmAction;
    using P = EFarmPage;
    using C = SFarmRigEditor::ECommand;
    using V = SFarmRigEditor::EView;
    using Q = SFarmRigEditor::EPrompt;
    auto& J = *RigJourney;
    auto* UI = RigEditor.Get();
    if (FPlatformTime::Seconds()-J.Started > 300.)
    {
        Farm.Stop(false);
        return true;
    }
    if (Page == P::Loading || bShowRig || bEnterRig || bCloseRig || (!UI && SincePage < .3f) ||
        FScreenshotRequest::IsScreenshotRequested() || (Model.Image() && Model.Pending() && (!UI || !UI->IsPreviewing())) ||
        ++CheckWait < (UI && UI->IsPreviewing() ? 21 : 8)) return false;
    CheckWait = 0;
    const bool Save = J.Phase == TEXT("save"), Reopen = J.Phase == TEXT("reopen");
    const FString Id = J.Aircraft == 0 ? TEXT("01") : J.Aircraft == 1 ? TEXT("03") : TEXT("04");
    const int32 Expected = J.Aircraft != 2 ? 2 : Reopen ? 4 : 3;
    const FString Prefix = TEXT("rig-") + Id + TEXT("-");
    const FString Right = TEXT("gimbal_right");
    const FString Extra = TEXT("gimbal_right_01");
    const uint32 Pid = FPlatformProcess::GetCurrentProcessId();
    FString Error, Shot;
    auto Photograph = [&](const TCHAR* Label)
    {
        Shot = Prefix + Label + TEXT(".png");
        J.PendingPNG = Farm.Output / Shot;
        if (FPaths::FileExists(J.PendingPNG)) return false;
        FScreenshotRequest::RequestScreenshot(J.PendingPNG,true,false);
        return FScreenshotRequest::IsScreenshotRequested();
    };
    auto Assembly = [&](const TCHAR* Label, int32 Count, bool InScene)
    {
        if (!UI || UI->Host.Aircraft != Id || UI->Host.bInScene != InScene ||
            UI->View != V::Assembly || UI->Prompt != Q::None || !UI->Validation.IsEmpty() ||
            UI->Draft.Count() != Count || UI->Cameras.Num() != Count || UI->Streams.Num() != Count ||
            !FPaths::IsSamePath(UI->Host.UserFolder,UserRoot / TEXT("Rigs")) ||
            (InScene && (Farm.AirframeId != Id || Farm.Step != 0))) return false;
        // Serialize the editor's actual interpreted draft, never the input file.
        return UI->Draft.Save(Farm.Output / (Prefix + Label + TEXT(".json")),false,Error) && Photograph(Label);
    };
    auto Grid = [&](const TCHAR* Label, int32 Count)
    {
        if (!UI || UI->View != V::Grid || UI->Draft.Changed() || !UI->Host.Tile ||
            UI->Streams.Num() != Count || Farm.AirframeId != Id || Farm.Step != 0) return false;
        TSet<const UObject*> Targets;
        for (int32 Index : UI->Streams)
        {
            const FString CameraId = UI->Draft.Id(Index);
            const auto Tile = UI->Host.Tile(CameraId);
            const auto* Lens = UI->Camera(Index);
            if (!Lens || !Tile.Image || !Tile.Image->GetResourceObject() ||
                !FMath::IsNearlyEqual(Tile.SourceSeconds,SourceTime(),1.e-9)) return false;
            Targets.Add(Tile.Image->GetResourceObject());
            const FString Filter = UserRoot / TEXT("Rigs/Snapshots/lens-") + CameraId + TEXT("-*.png");
            TArray<FString> Before, After;
            IFileManager::Get().FindFiles(Before,*Filter,true,false);
            if (!UI->Click(C::Snapshot,Index)) return false;
            IFileManager::Get().FindFiles(After,*Filter,true,false);
            After.RemoveAll([&](const FString& File){return Before.Contains(File);});
            if (After.Num()!=1 || !J.Write(Farm.Output / TEXT("lenses.csv"),FString::Printf(
                TEXT("%s,%s,%d,%.9f,%d,%d,%s\n"), *(Prefix+Label),*CameraId,SourceIndex(),
                Tile.SourceSeconds,Lens->Size.X,Lens->Size.Y,*After[0]),true)) return false;
        }
        return Targets.Num()==Count && Photograph(Label);
    };
    auto View = [&](V Target)
    {
        return UI && UI->Click(C::View,int32(Target)) && UI->View==Target;
    };
    auto Field = [&](const TCHAR* Name)
    {
        const int32 Index = UI->Properties.IndexOfByPredicate([&](const FFarmRigField& F){return F.Key==Name;});
        return Index!=INDEX_NONE && UI->Click(C::Field,Index) && UI->Prompt==Q::Value;
    };
    auto Confirm = [&] { return UI->Click(C::Confirm) && UI->Prompt==Q::None; };

    const bool CompletePNG = J.PendingPNG.IsEmpty() || IFileManager::Get().FileSize(*J.PendingPNG)>0;
    J.PendingPNG.Reset();
    bool Ok = CompletePNG;
    int32 Next = CheckStep + 1;
    const int32 Entry = CheckStep;
    if (!UI && Entry >= 3 && Entry <= 49) Ok = false;
    if (Ok) switch (Entry)
    {
    // Enter via visible cards, including on both fresh processes. No preset,
    // reload or import click is allowed before the startup proofs.
    case 0: Ok = Page==P::Home && Menu->Activate(A::Tab,int32(P::Aircraft)); break;
    case 1: Ok = Page==P::Aircraft && Menu->Activate(A::Card,J.Aircraft) && Page==P::Inspect; break;
    case 2: Ok = Id==Aircraft().Id && Model.Image() && Menu->Activate(A::Rig,0) && RigEditor.IsValid(); break;
    case 3:
        Ok = !UI->Draft.Changed() && !UI->Draft.CanUndo() && !UI->bInstalled &&
             !UI->bMessageError && Assembly(TEXT("hangar"),Expected,false);
        break;
    case 4: Ok = UI->Click(C::View,int32(V::Grid)) && bEnterRig; break;
    case 5:
        Ok = !UI->Draft.Changed() && !UI->Draft.CanUndo() && !UI->bInstalled &&
             !UI->bMessageError && Assembly(TEXT("assembly"),Expected,true);
        break;
    case 6: Ok = View(V::Grid); break;
    case 7:
        Ok = Grid(TEXT("grid"),Expected);
        if (!Save && !Reopen) Next = 60;
        break;
    case 8:
        Ok = View(V::Assembly);
        if (J.Aircraft!=2) Next = 49;
        else if (Reopen) Next = 40;
        break;
    // Exercise the actual joint editor. The two untouched optical poses must
    // remain fixed while the right lens and its offset rotate together.
    case 9:
        for (const auto& CameraView : UI->Cameras)
            J.Baseline.Add(UI->Draft.Id(CameraView.Index),CameraView.Pose);
        Ok = J.Baseline.Num()==3 && UI->Click(C::Select,UI->Draft.Find(Right));
        break;
    case 10: Ok = UI->Click(C::Tab,FFarmRigEdit::Joint); break;
    case 11: Ok = Field(TEXT("home0")); break;
    case 12:
        UI->Insert(TEXT("12"));
        Ok = Confirm() && UI->Draft.Changed() && UI->Cameras.Num()==3;
        for (const auto& CameraView : UI->Cameras)
        {
            const FString CameraId = UI->Draft.Id(CameraView.Index);
            const auto* StartPose = J.Baseline.Find(CameraId);
            Ok &= StartPose && (CameraId == Right ?
                !StartPose->GetUnitAxis(EAxis::X).Equals(CameraView.Pose.GetUnitAxis(EAxis::X),1.e-4) &&
                !StartPose->GetLocation().Equals(CameraView.Pose.GetLocation(),1.e-4) :
                StartPose->Equals(CameraView.Pose,1.e-6));
        }
        break;
    case 13: Ok = Assembly(TEXT("right-12deg"),3,true); break;
    case 14: Ok = UI->Click(C::View,int32(V::Grid)) && UI->Prompt==Q::Apply; break;
    case 15: Ok = Confirm() && UI->View==V::Grid; break;
    case 16: Ok = Grid(TEXT("rotated"),3); break;
    case 17: Ok = View(V::Assembly); break;
    case 18:
        Ok = UI->Draft.Id(UI->Draft.Selected)==Right && UI->Click(C::Copy) &&
             UI->Draft.Count()==4 && UI->Draft.Id(UI->Draft.Selected)==Extra;
        break;
    case 19: Ok = Assembly(TEXT("copy"),4,true); break;
    case 20: Ok = Field(TEXT("pose0")); break;
    case 21:
        UI->Insert(TEXT("35"));
        Ok = Confirm() && FMath::IsNearlyEqual(UI->Draft.Local().GetTranslation().X,3.5,1.e-6);
        break;
    case 22: Ok = Assembly(TEXT("offset"),4,true); break;
    case 23: Ok = UI->Click(C::Save) && UI->Prompt==Q::Save; break;
    case 24: UI->Insert(TEXT("shifted-04")); break;
    case 25: Ok = Photograph(TEXT("save-as")); break;
    case 26: Ok = Confirm() && UI->Draft.Changed() && FPaths::FileExists(UserRoot / TEXT("Rigs/shifted-04.json")); break;
    case 27: Ok = UI->Click(C::Apply) && UI->Prompt==Q::Apply; break;
    case 28: Ok = Photograph(TEXT("apply")); break;
    case 29: Ok = Confirm() && !UI->Draft.Changed() && FPaths::FileExists(UI->ActivePath); break;
    case 30: Ok = Assembly(TEXT("saved"),4,true); break;
    case 31: Ok = View(V::Grid); break;
    case 32: Ok = Grid(TEXT("four"),4); Next = 60; break;

    // Second process only, after a full read-back of the untouched active rig.
    case 40: Ok = UI->Click(C::Preset) && UI->Draft.Changed() && UI->Draft.Count()==3; break;
    case 41: Ok = UI->Click(C::Apply) && UI->Prompt==Q::Apply; break;
    case 42: Ok = Confirm() && !UI->Draft.Changed(); break;
    case 43: Ok = Assembly(TEXT("restored"),3,true); break;
    case 44: Ok = View(V::Grid); break;
    case 45: Ok = Grid(TEXT("restored-grid"),3); Next = 60; break;

    // The first process changes aircraft via the visible pause and home menus.
    case 49: Ok = UI->Click(C::Close) && bCloseRig; break;
    case 50:
        Ok = !UI && Page==P::World;
        Key(EKeys::Escape);
        Ok &= Page==P::Pause;
        break;
    case 51:
        Ok = Menu->Activate(A::Home,0) && Page==P::Home;
        ++J.Aircraft;
        Next = 0;
        break;
    case 60:
        Ok = J.Write(UserRoot / (J.Phase+TEXT(".done")),J.Token+FString::Printf(TEXT(",%u"),Pid));
        break;
    default: Ok = false; break;
    }
    const FString Row = FString::Printf(TEXT("%u,%s,%s,%d,%d,%d,%.9f,%s\n"),Pid,
        *J.Phase,*Id,Entry,Ok,SourceIndex(),SourceTime(),*Shot);
    if (!J.Write(Farm.Output / TEXT("journey.csv"),Row,true) || !Ok)
    {
        UE_LOG(LogFarm, Error,TEXT("RigJourney failed %s %s step=%d %s"),*J.Phase,*Id,Entry,*Error);
        Farm.Stop(false);
        return true;
    }
    if (Entry==60)
    {
        UE_LOG(LogFarm,Display,TEXT("ExploreCheck passed, rig journey %s pid=%u"),*J.Phase,Pid);
        FinishCheck();
        return true;
    }
    CheckStep = Next;
    return false;
}
