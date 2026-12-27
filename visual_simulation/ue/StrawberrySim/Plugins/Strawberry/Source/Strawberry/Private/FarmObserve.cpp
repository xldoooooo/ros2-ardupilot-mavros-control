// Read-only loopback viewer. No handshake, replies or local source clock.
#include "FarmExplore.h"
#include "FarmState.h"
#include "FarmSite.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "Misc/Crc.h"
#include "UnrealClient.h"

FString FFarmExplore::StreamStatus() const
{
    const FString Title = Site->Map.Farm == TEXT("jiande") ? TEXT("建德") : TEXT("富阳");
    FString Place = TEXT("横道 / 起降区");
    if (!LiveFrames) Place.Reset();
    else for (const auto& A : Site->Map.Aisles)
    {
        if (A.Id != Site->Aisle) continue;
        // Indicate longitudinal position, never infer task completion from camera progress.
        const double X = Farm.Replay[Farm.Step].Position.X / 100.;
        Place = FString::Printf(TEXT("%s  西端 %.1f / %.1f m"), *A.Id,
            FMath::Clamp(X - A.West, 0., A.East-A.West), A.East-A.West);
        break;
    }
    return FString::Printf(TEXT("%s   /   v%d   %s   %s"), *Title, Site->Map.Revision, *Site->Status, *Place);
}

void FFarmExplore::PollObserver()
{
    const double Now = FPlatformTime::Seconds();
    const bool Check = CheckMode == TEXT("observe");
    if (!LiveStart)
    {
        LiveStart = Now;
        if (Check) LiveLog = TEXT("elapsed,event,connection,frame,t,plant_s,paused,speed,count,session,source,rig,cameras,x_cm,y_cm,z_cm,organs_crc32,identity,viewer_paused\n");
    }
    auto Event = [&](const FString& Key, const TCHAR* Identity = TEXT(""))
    {
        const auto& F = Farm.Replay[Farm.Step];
        if (Key != TEXT("frame")) UE_LOG(LogFarm, Display, TEXT("Observer %s link=%d frame=%d t=%.6f paused=%d rate=%.3f session=%s"),
            *Key, LiveConnections, F.Index, F.Time, F.bPaused, F.PlaybackSpeed, *F.SessionId);
        if (!Check) return;
        LiveLog += FString::Printf(TEXT("%.6f,%s,%d,%d,%.9f,%.9f,%d,%.4f,%d,%s,%s,%s,%s,%.5f,%.5f,%.5f,%08x,%s,%d\n"),
            Now-LiveStart, *Key, LiveConnections, F.Index, F.Time, F.Source, F.bPaused, F.PlaybackSpeed,
            F.Count, *F.SessionId, *F.SourceKind, *F.RigHash, *FString::Join(F.CameraIds,TEXT("|")),
            F.Position.X, F.Position.Y, F.Position.Z, FCrc::MemCrc32(Farm.Sparse.GetData(), Farm.Sparse.Num()), Identity, int32(bPaused));
        if (Key != TEXT("frame") && LiveEvents < 24 && !FScreenshotRequest::IsScreenshotRequested())
            FScreenshotRequest::RequestScreenshot(Farm.Output / FString::Printf(TEXT("live-%02d-%s.png"), LiveEvents++, *Key), true, false);
    };
    if (Check && (LiveFirst ? Now - LiveFirst >= 120 : Now - LiveStart > 100))
    {
        const bool Saved = FFileHelper::SaveStringToFile(LiveLog, *(Farm.Output / TEXT("observer.csv")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        if (!Saved || LiveConnections < 2 || LiveLog.Contains(TEXT(",invalid,")) ||
            !LiveLog.Contains(TEXT(",closed,")) || !LiveLog.Contains(TEXT(",seek,")) ||
            !LiveLog.Contains(TEXT(",hold,"))) return Farm.Stop(false);
        UE_LOG(LogFarm, Display, TEXT("ExploreCheck passed, observer links=%d frames=%d"), LiveConnections, LiveFrames);
        return FinishCheck();
    }
    if (bHoldVelocity)
    {
        Farm.SettleMotion();
        bHoldVelocity = false;
    }
    if (!Live)
    {
        if (Now < LiveRetry) return;
        // A refused WinSock connect may block the game thread for seconds.
        if (!PendingLink.IsValid())
        {
            PendingLink = Async(EAsyncExecution::ThreadPool, []
            {
                TSharedPtr<FReceiver> Socket = MakeShared<FReceiver>();
                if (!Socket->Connect(18785)) Socket.Reset();
                return Socket;
            });
            return;
        }
        if (!PendingLink.IsReady()) return;
        Live = PendingLink.Get();
        PendingLink = {};
        if (!Live)
        {
            LiveRetry = FPlatformTime::Seconds()+1;
            return;
        }
    }
    auto Disconnect = [&](const TCHAR* Invalid)
    {
        Live.Reset();
        LiveRetry = Now + 1;
        bPaused = true;
        Site->Status = Invalid ? FString::Printf(TEXT("%s 不匹配 · 重试中"), Invalid) : TEXT("已断开 · 重连中");
        if (Invalid) UE_LOG(LogFarm, Warning, TEXT("Rejected observer field: %s"), Invalid);
        if (bLinked || Invalid) Event(Invalid ? TEXT("invalid") : TEXT("closed"), Invalid ? Invalid : TEXT(""));
        bLinked = false;
    };
    FFarmFrame F;
    TArray<uint8> Data;
    TSharedPtr<FJsonObject> Header;
    const int32 Read = Live->Poll(Site->Map.Farm, F, Data, &Header);
    if (Read < 0) return Disconnect(Read == -2 ? TEXT("packet") : nullptr);
    // Edit and paused replay have no heartbeat. Only EOF or socket errors
    // indicate disconnect. Keep displaying the last complete state.
    if (!Read)
    {
        if (Check && bLinked && bPaused && !bCheckedHold && Now-LiveLast >= 10)
        {
            Event(TEXT("hold"));
            bCheckedHold = true;
        }
        return;
    }
    LiveLast = Now;
    bCheckedHold = false;
    if (!Header || !Site->Scene) return Disconnect(TEXT("scene"));
    if (!Header->HasTypedField<EJson::String>(TEXT("layout_hash")) ||
        !F.LayoutHash.Equals(Farm.LayoutHash, ESearchCase::CaseSensitive)) return Disconnect(TEXT("layout_hash"));
    if (!Header->HasTypedField<EJson::String>(TEXT("layout_id")) ||
        !F.LayoutId.Equals(Site->Map.LayoutId, ESearchCase::CaseSensitive)) return Disconnect(TEXT("layout_id"));
    if (!Header->HasTypedField<EJson::Number>(TEXT("layout_revision")) ||
        Header->GetNumberField(TEXT("layout_revision")) != Site->Map.Revision) return Disconnect(TEXT("layout_revision"));
    bool Legacy;
    if (const TCHAR* Mismatch = FarmViewer::GeometryMismatch(*Header, *Site->Scene, Legacy)) return Disconnect(Mismatch);
    if (Header->HasField(TEXT("scene")) && (!Header->HasTypedField<EJson::String>(TEXT("scene")) ||
        !Header->GetStringField(TEXT("scene")).Equals(Site->Map.Farm, ESearchCase::CaseSensitive)))
        return Disconnect(TEXT("scene"));
    if (const TCHAR* Mismatch = Live->ObserverMismatch(*Header, F)) return Disconnect(Mismatch);
    if (F.SessionId.IsEmpty() ||
        F.Count > Farm.Organs || !FMath::IsFinite(F.PlaybackSpeed) ||
        !(F.SourceKind == TEXT("edit") || F.SourceKind == TEXT("demo") ||
          F.SourceKind == TEXT("replay") || F.SourceKind == TEXT("sitl")))
        return Disconnect(TEXT("状态"));
    // Validate the entire record before modifying either the retained pose or the GPU table.
    for (int32 Offset = 0; Offset < Data.Num(); Offset += 20)
    {
        uint32 Id;
        FVector4f Shift;
        FMemory::Memcpy(&Id, Data.GetData()+Offset, 4);
        FMemory::Memcpy(&Shift, Data.GetData()+Offset+4, 16);
        if (Id >= uint32(Farm.Organs) || Shift.ContainsNaN()) return Disconnect(TEXT("器官"));
    }
    const auto& Old = Farm.Replay[Farm.Step];
    const bool Cut = !bLinked || !F.SessionId.Equals(Old.SessionId, ESearchCase::CaseSensitive) ||
        !F.SourceKind.Equals(Old.SourceKind, ESearchCase::CaseSensitive) || F.Time < Old.Time || F.Index < Old.Index;
    const FString Action = !bLinked ? TEXT("connected") : F.SourceKind != Old.SourceKind ? TEXT("source") : Cut ? TEXT("seek") :
        F.bPaused != Old.bPaused ? F.bPaused ? TEXT("pause") : TEXT("resume") :
        F.PlaybackSpeed != Old.PlaybackSpeed ? TEXT("speed") : TEXT("frame");
    if (!bLinked)
    {
        if (Legacy) UE_LOG(LogFarm, Warning,
            TEXT("Legacy observer stream omits mesh_version, hall_hash or binding_hash; checking supplied fields only."));
        ++LiveConnections;
        bLinked = true;
        if (!LiveFirst) LiveFirst = Now;
        for (auto& Part : Farm.Body) Part.Value->SetHiddenInGame(false);
    }
    if (Cut)
    {
        Farm.Replay.Reset();
        Farm.LastIndex = INDEX_NONE;
    }
    if (Farm.Replay.Num() >= 240) Farm.Replay.RemoveAt(0, 120, EAllowShrinking::No);
    Farm.Sparse = MoveTemp(Data);
    bPaused = F.bPaused;
    Site->Status = FString::Printf(TEXT("只读 %s %s  %d 镜%s"), *F.SourceKind,
        F.bPaused ? TEXT("停表") : *FString::Printf(TEXT("%.2f×"), F.PlaybackSpeed), F.CameraIds.Num(),
        Legacy ? TEXT(" · 旧版") : TEXT(""));
    Farm.Step = Farm.Replay.Add(MoveTemp(F));
    ApplyPose();
    ++LiveFrames;
    if (Farm.bFinished) return;
    if (Check && LiveFrames % 100 == 0 && LiveFrames <= 500) Event(TEXT("sample"));
    if (Check || Action != TEXT("frame")) Event(Action, Legacy ? TEXT("legacy") : TEXT("verified"));
}
