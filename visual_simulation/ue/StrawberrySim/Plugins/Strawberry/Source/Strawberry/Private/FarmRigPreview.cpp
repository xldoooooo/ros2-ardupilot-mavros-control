// Each local preview session owns its optics, timelines and render targets.
// It observes the selected replay state and never writes a sensor or state packet.
#include "FarmRigPreview.h"
#include "FarmDistortion.h"
#include "FarmExplore.h"
#include "FarmLocalRig.h"
#include "FarmMode.h"
#include "FarmOptics.h"
#include "FarmPreviewAudit.h"
#include "SFarmRigEditor.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/TextureRenderTarget2D.h"
#include "ImageUtils.h"
#include "Misc/CommandLine.h"
#include "RHIGlobals.h"
#include "UnrealClient.h"

namespace
{
bool PreviewFailure(FString& Error, const FString& Reason)
{
    Error = Reason;
    return false;
}
}

struct FFarmRigPreview::FSession
{
    struct FHousing
    {
        FString Part;
        FString Mount;
        FTransform Offset;
    };

    struct FFeed
    {
        FSlateBrush Brush;
        FString Problem;
        double Rate = 0;
        int64 PhaseNs = 0;
        double Slot = -1;
        double Source = 0;
        int32 Frame = INDEX_NONE;
        bool bSkipped = false;
        TArray<double, TInlineAllocator<64>> Wall;

        void Cut()
        {
            Brush.SetResourceObject(nullptr);
            Problem.Reset();
            Frame = INDEX_NONE;
            Slot = -1;
            Source = 0;
            bSkipped = false;
            Wall.Reset();
        }

        void Show(UTextureRenderTarget2D* Image, const FFarmCapture& Shot, double NextSlot)
        {
            Brush.DrawAs = ESlateBrushDrawType::Image;
            Brush.SetImageSize(FVector2f(Image->SizeX,Image->SizeY));
            Brush.SetResourceObject(Image);
            Frame = Shot.Frame;
            Source = Shot.ExposureNs * 1.e-9;
            bSkipped = Slot >= 0 && NextSlot > Slot + 1;
            Slot = NextSlot;
            Problem.Reset();
            const double Now = FPlatformTime::Seconds();
            Wall.Add(Now);
            // Keep at least two samples even for slow, deliberately sparse feeds.
            while (Wall.Num() > 2 && Wall[1] <= Now - 1.)
                Wall.RemoveAt(0,1,EAllowShrinking::No);
        }

        FFarmRigTile Tile(bool bHeld) const
        {
            FFarmRigTile Result;
            if (!Problem.IsEmpty()) Result.Status = Problem;
            else if (Frame == INDEX_NONE) Result.Status = TEXT("等待相位");
            else
            {
                Result.Image = &Brush;
                Result.SourceSeconds = Source;
                if (bHeld) Result.Status = TEXT("暂停");
                else
                {
                    // Count actual new preview images over wall time. Multiple
                    // Slate paints of the same source image do not count.
                    if (Wall.Num() >= 2)
                    {
                        const double Span = FMath::Max(Wall.Last()-Wall[0], FPlatformTime::Seconds()-Wall[1]);
                        if (Span > 0) Result.FPS = (Wall.Num()-1) / Span;
                    }
                    if (Wall.Num() < 2) Result.Status = TEXT("持帧");
                    else if (bSkipped) Result.Status = TEXT("源帧不足");
                }
            }
            return Result;
        }
    };

    AFarmMode& Farm;
    const FString Aircraft, SnapshotFolder;
    const bool bInScene;
    TMap<FString,FTransform> Anchors;
    FFarmLocalRig Rig, Reference;
    TArray<FHousing> Factory, Parts;
    TSet<FString> External;
    TUniquePtr<FOptics> Optics;
    TMap<FString,FFeed> Feeds;
    TArray<FVector> Positions;
    TArray<FFarmCapture> Pending;
    bool bOpening = false, bCut = false, bSettle = false;
    // The opening image counts toward the eight-render maximum. Only newly
    // created local views may accumulate on this one held source pose.
    static constexpr int32 OpeningLimit = 8;
    TArray<FFarmCapture> OpeningShots;
    int32 OpeningRenders = 0;
    TOptional<FFarmFrame> Previous;
    bool bObserver = false, bConnected = false;
    int32 Connection = 0;
    bool bInstalled = false, bVisible = false, bPaused = false;
    const bool bLensAudit = FParse::Param(FCommandLine::Get(),TEXT("ReplayLensCheck")) &&
        FParse::Param(FCommandLine::Get(),TEXT("SiteCheck")) &&
        FParse::Param(FCommandLine::Get(),TEXT("ExploreCheck")) &&
        FParse::Param(FCommandLine::Get(),TEXT("RenderOffscreen"));

    FSession(AFarmMode& Owner, const FFarmRigEditorArgs& Args)
        : Farm(Owner), Aircraft(Args.Aircraft), SnapshotFolder(Args.UserFolder / TEXT("Snapshots")),
          bInScene(Args.bInScene), Anchors(Args.Anchors)
    {
        if (!bInScene) return;
        // Match actual mesh pivots to the original mount, never to a camera
        // name alone. The 03 legacy left lens has no matching exterior yoke.
        FFarmRigEdit Preset;
        FString Reason;
        if (!Preset.Load(Args.PresetFolder / Aircraft / TEXT("camera_rig.json"), Aircraft, Reason, true) ||
            !Reference.Load(Preset.Snapshot(),Reason))
        {
            UE_LOG(LogFarm, Warning, TEXT("Preview housing reference unavailable: %s"), *Reason);
            return;
        }
        for (int32 I = 0; I < Preset.Count(); ++I)
        {
            Preset.Selected = I;
            if (Preset.IsExternal(I)) continue;
            const FString Mount = Preset.Parent(I);
            const FString Part = Farm.Pivots.Contains(Mount) ? Mount : Preset.Id(I);
            if (Part != TEXT("gimbal") && Part != TEXT("gimbal2")) continue;
            const auto* Pivot = Farm.Pivots.Find(Part);
            if (Pivot && Pivot->Equals(Preset.Local(true).GetTranslation(), .001))
                Factory.Add(FHousing{Part,Mount,Preset.Local().Inverse()});
        }
    }

    ~FSession()
    {
        Release();
        RestoreParts();
    }

    const FFarmFrame* Frame() const
    {
        if (!bInScene || !Farm.Explore || Farm.bFinished || Farm.bResearch || Farm.Port || Farm.Receiver ||
            Farm.AirframeId != Aircraft || !Farm.Replay.IsValidIndex(Farm.Step)) return nullptr;
        return &Farm.Replay[Farm.Step];
    }

    bool IsSourceOwned() const
    {
        const auto* Current = Frame();
        return bObserver || (Current && (!Current->SessionId.IsEmpty() || !Current->Gimbals.IsEmpty() ||
                                         Current->SourceKind == TEXT("replay")));
    }

    void RestoreParts()
    {
        const FFarmFrame* Current = Frame();
        if (!Current || IsSourceOwned()) return;
        for (const FHousing& Part : Parts)
        {
            auto* Item = Farm.Body.FindRef(Part.Part).Get();
            const auto* Pivot = Farm.Pivots.Find(Part.Part);
            if (!IsValid(Item) || !Pivot) continue;
            const FQuat* Recorded = Current->Gimbals.Find(Part.Part);
            Item->SetWorldLocationAndRotation(Current->Position + Current->Rotation.RotateVector(*Pivot),
                Current->Rotation * (Recorded ? *Recorded : Current->Gimbal));
        }
    }

    void PoseParts(const TMap<FString,FTransform>& Mounts)
    {
        // In a paired replay or external flight the aircraft belongs to the
        // source. Only the detached optics and editor stand follow the draft.
        if (IsSourceOwned()) return;
        for (const FHousing& Part : Parts)
        {
            auto* Item = Farm.Body.FindRef(Part.Part).Get();
            const auto* Mount = Mounts.Find(Part.Mount);
            if (!IsValid(Item) || !Mount) continue;
            const FTransform Pose = Part.Offset * (*Mount);
            Item->SetWorldLocationAndRotation(Pose.GetLocation(), Pose.GetRotation());
        }
    }

    void BindParts(const TSharedPtr<FJsonObject>& Root)
    {
        Parts.Reset();
        External.Reset();
        TMap<FString,FString> Parents;
        for (const auto& Item : Root->GetArrayField(TEXT("mounts")))
        {
            const auto& Node = Item->AsObject();
            Parents.Add(Node->GetStringField(TEXT("mount_id")),Node->GetStringField(TEXT("parent_id")));
        }
        // The local rig has already validated every reference and rejected cycles.
        // Match the editor's first physical instance, even if preview is off.
        TSet<FString> Assigned;
        for (const auto& Item : Root->GetArrayField(TEXT("instances")))
        {
            const auto& Node = Item->AsObject();
            const FString Mount = Node->GetStringField(TEXT("mount_id"));
            FString RootId = Mount;
            while (const auto* Parent = Parents.Find(RootId)) RootId = *Parent;
            if (RootId != TEXT("body"))
            {
                External.Add(Node->GetStringField(TEXT("camera_id")));
                continue;
            }
            for (const auto& Ref : Factory)
            {
                if (Mount != Ref.Mount || Assigned.Contains(Ref.Part)) continue;
                FTransform Optical;
                if (!FFarmLocalRig::Decode(Node,TEXT("T_mount_camera"),true,Optical)) continue;
                Assigned.Add(Ref.Part);
                Parts.Add(FHousing{Ref.Part,Mount,Ref.Offset * Optical});
            }
        }
    }

    void Release()
    {
        Previous.Reset();
        ReleaseViews();
    }

    void ReleaseViews()
    {
        Positions.Reset();
        Pending.Reset();
        bSettle = false;
        OpeningShots.Reset();
        OpeningRenders = 0;
        for (auto& Pair : Feeds) Pair.Value.Cut();
        Feeds.Reset();
        if (Optics)
        {
            // Preview() has no readback queue. Never finalize to Farm.Output.
            Optics->Release();
            Optics.Reset();
        }
    }

    bool Apply(const TSharedPtr<FJsonObject>& Root, FString& Error)
    {
        FFarmLocalRig Candidate;
        if (!Candidate.Load(Root,Error,&Reference)) return false;
        if (Root->GetStringField(TEXT("aircraft_id")) != Aircraft)
            return PreviewFailure(Error,TEXT("方案机型与当前飞行器不匹配"));
        if (!bInScene) return true; // The hangar persists the validated draft for the next binding.
        const FFarmFrame* Current = Frame();
        if (!Current) return PreviewFailure(Error,TEXT("当前场景还没有可用的本地回放"));
        TArray<FFarmCapture> Shots;
        TMap<FString,FTransform> Mounts;
        // Only a complete offline recording is contiguous. The observer may
        // deliver just the last 120 to 240 samples, with repeated or missing IDs.
        if (!bObserver && !Candidate.Prepare(Farm.Replay,Error)) return false;
        if (!Candidate.Resolve(*Current,Anchors,Shots,Error,&Mounts)) return false;
        // Validate against the active RHI before detaching a working assembly.
        // Allocate no GPU targets until the user actually opens a preview.
        for (const auto& Shot : Shots)
        {
            const auto& C = Shot.Camera;
            if (!Candidate.WantsPreview(C.Id)) continue;
            FFarmDistortion Warp;
            if (!Warp.Init(C)) return PreviewFailure(Error, C.Id + TEXT(" 的原始畸变超出了渲染范围"));
            const int64 W = C.Width + 2LL * Warp.Padding.X, H = C.Height + 2LL * Warp.Padding.Y;
            const int64 Max = GetMax2DTextureDimension();
            if (W > Max || H > Max || W*H > MAX_int32 / 4)
                return PreviewFailure(Error, C.Id + TEXT(" 的输出画幅或畸变留边超出显卡限制"));
        }
        Release();
        RestoreParts();
        Rig = MoveTemp(Candidate);
        BindParts(Root);
        PoseParts(Mounts);
        bInstalled = true;
        UE_LOG(LogFarm, Display, TEXT("Preview assembly aircraft=%s enabled=%d housings=%d"),
            *Aircraft,Shots.Num(),Parts.Num());
        return true;
    }

    void SetObserver(bool bLinked, int32 Connections)
    {
        // Reconnect can legitimately start at the identical session, source
        // time and index. Retire the old textures before displaying it.
        if (!bObserver || Connection != Connections || (bLinked && !bConnected)) Release();
        bObserver = true;
        bConnected = bLinked;
        Connection = Connections;
        if (!bLinked) OpeningShots.Reset(); // Hold the last completed view, without re-rendering it.
    }

    void SetVisible(bool bOpen)
    {
        if (bOpen == bVisible) return;
        bVisible = bOpen;
        // Closing a tile panel must not reset the actuator history. A paused
        // observer can reopen on this pose with a fresh optical history.
        if (!bVisible) ReleaseViews();
    }

    void Open(const TArray<FFarmCapture>& Shots)
    {
        Optics = MakeUnique<FOptics>(&Farm,SnapshotFolder);
        for (const auto& Shot : Shots)
        {
            const FString& Id = Shot.Camera.Id;
            if (!Rig.WantsPreview(Id)) continue;
            auto& Feed = Feeds.Add(Id);
            // Only lenses on the aircraft itself need the self-occlusion mask.
            const bool Added = External.Contains(Id) ? Optics->Add(Shot.Camera,{}) : Optics->Add(Shot.Camera,Farm.Body);
            if (!Added || !Rig.GetTiming(Id,Feed.Rate,Feed.PhaseNs))
                Feed.Problem = TEXT("注册失败");
        }
        UE_LOG(LogFarm, Display, TEXT("Preview subscriptions=%d"),Feeds.Num());
    }

    void SettleOpening()
    {
        if (OpeningShots.IsEmpty()) return;
        for (const FFarmCapture& Shot : OpeningShots)
        {
            FFeed& Feed = Feeds.FindChecked(Shot.Camera.Id);
            if (!Feed.Problem.IsEmpty()) continue;
            // Same lens, session, source instant and pose. Preserve that
            // lens's own history. Never call Show() or advance the FPS clock.
            const FFarmPreviewAudit Audit(Farm.Output, Shot, Frame(), Farm.Body, true);
            auto* Texture = Optics->Preview(Shot,false);
            if (!IsValid(Texture) || Texture != Feed.Brush.GetResourceObject())
                Feed.Problem = TEXT("预热异常");
        }
        if (++OpeningRenders >= OpeningLimit)
        {
            UE_LOG(LogFarm, Display, TEXT("Preview held frame=%d lenses=%d renders=%d source_images=1"),
                OpeningShots[0].Frame,OpeningShots.Num(),OpeningRenders);
            OpeningShots.Reset();
        }
    }

    void Prepare()
    {
        Pending.Reset();
        bSettle = false;
        if (!bInstalled || (bObserver && !bConnected)) return;
        const FFarmFrame* Current = Frame();
        if (!Current)
        {
            if (Optics) Release();
            return;
        }
        const bool Paused = Current->bPaused || Farm.Explore->bPaused;
        if (Paused != bPaused)
        {
            bPaused = Paused;
            for (auto& Pair : Feeds) Pair.Value.Wall.Reset();
        }
        using ESample = FFarmLocalRig::ESample;
        const ESample Change = FFarmLocalRig::Classify(Previous.IsSet() ? &Previous.GetValue() : nullptr,
                                                       *Current,bObserver);
        if (Change == ESample::Hold)
        {
            Previous->bPaused = Current->bPaused;
            if (!bVisible || Optics)
            {
                bSettle = !OpeningShots.IsEmpty();
                return;
            }
        }
        if (Previous.IsSet() && Change == ESample::NewSource) Release();
        // Never revisit old views after advancing or seeking. Even a single
        // intervening source tick changes the plant and aircraft geometry.
        OpeningShots.Reset();
        bCut = Change == ESample::NewSource || Change == ESample::Cut;
        TMap<FString,FTransform> Mounts;
        FString Error;
        if ((bObserver && Change != ESample::Hold && !Rig.Observe(*Current,bCut,Error)) ||
            !Rig.Resolve(*Current,Anchors,Pending,Error,&Mounts))
        {
            Pending.Reset();
            Positions.Reset();
            if (Previous.IsSet()) UE_LOG(LogFarm, Warning, TEXT("Preview resolution: %s"),*Error);
            for (auto& Pair : Feeds) Pair.Value.Problem = TEXT("支架无效");
            Previous.Reset();
            return;
        }
        PoseParts(Mounts);
        Previous = *Current; // Never keep a pointer into the observer's rolling buffer.
        if (!bVisible) return;
        bOpening = !Optics;
        if (bOpening)
        {
            Open(Pending);
            OpeningRenders = 1;
        }
        Positions.Reset(Feeds.Num());
        // An active lens remains an LOD/shadow receiver between exposures.
        for (const auto& Shot : Pending)
            if (const auto* Feed = Feeds.Find(Shot.Camera.Id); Feed && Feed->Rate > 0)
                Positions.Add(Shot.Position);
    }

    void Capture()
    {
        if (!bVisible || !Optics || !Previous.IsSet() || Farm.bFinished) return;
        if (bSettle) return SettleOpening();
        const auto* Current = &Previous.GetValue();
        for (const auto& Shot : Pending)
        {
            auto* Feed = Feeds.Find(Shot.Camera.Id);
            if (!Feed || Feed->Rate <= 0) continue;
            if (bCut) Feed->Cut();
            if (Shot.ExposureNs < Feed->PhaseNs) continue;
            // Round each source instant to the nearest nanosecond, just like
            // the reference schedule. Never catch up by duplicating a pose.
            const double Slot = FMath::FloorToDouble((double(Shot.ExposureNs-Feed->PhaseNs)+.5)*Feed->Rate*1.e-9);
            if (Slot <= Feed->Slot) continue;
            const FFarmPreviewAudit Audit(Farm.Output, Shot, Frame(), Farm.Body, false);
            auto* Image = Optics->Preview(Shot,bCut || bOpening);
            if (IsValid(Image))
            {
                Feed->Show(Image,Shot,Slot);
                if (bLensAudit && !bObserver && Current->SourceKind == TEXT("replay"))
                    TraceLens(*Current, Shot, Image);
                if (bOpening) OpeningShots.Add(Shot);
            }
            else
            {
                Feed->Cut();
                Feed->Problem = TEXT("取景失败");
                Positions.RemoveSingle(Shot.Position);
            }
        }
    }

    // Only successful local previews. A preview owns a separate session and
    // its editable draft need not have a hash. Keep both identities distinct.
    void TraceLens(const FFarmFrame& Source, const FFarmCapture& Shot, const UTextureRenderTarget2D* Image) const
    {
        const auto& P = Shot.Position;
        const auto& R = Shot.Rotation;
        const auto& Lens = Shot.Camera;
        const FString Row = FString::Printf(
            TEXT("%d,%.9f,%s,%s,%s,%s,%s,%s,%d,%d,%.12f,%.12f,%.12f,%.12f,")
            TEXT("%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f\n"),
            Shot.Frame, Shot.ExposureNs * 1.e-9, *Source.SessionId, *Source.RigHash, *Source.LayoutHash,
            *Shot.SessionId, *Shot.RigHash, *Lens.Id, Image->SizeX, Image->SizeY, Lens.Fx, Lens.Fy, Lens.Cx, Lens.Cy,
            P.X, P.Y, P.Z, R.X, R.Y, R.Z, R.W);
        if (!FFileHelper::SaveStringToFile(Row, *(Farm.Output / TEXT("replay-lenses.csv")),
            FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_Append))
            UE_LOG(LogFarm, Error, TEXT("Cannot record the local replay lens check"));
    }

    FFarmRigTile Tile(const FString& Id) const
    {
        const auto* Feed = Feeds.Find(Id);
        FFarmRigTile Result = Feed ? Feed->Tile(bPaused) : FFarmRigTile{};
        if (Result.Image && !bPaused && !OpeningShots.IsEmpty()) Result.Status = TEXT("预热");
        if (bObserver && !bConnected)
        {
            Result.Status = Result.Image ? TEXT("本地预览·断开持帧") : TEXT("本地预览·待连接");
            Result.FPS = 0;
        }
        else if (IsSourceOwned())
            Result.Status = Result.Status.IsEmpty() ? FString(TEXT("本地预览")) : TEXT("本地预览·") + Result.Status;
        return Result;
    }

    bool Snapshot(const FString& Id, FString& Message) const
    {
        const auto* Feed = Feeds.Find(Id);
        if (!Feed || Feed->Frame == INDEX_NONE || !Feed->Problem.IsEmpty())
            return PreviewFailure(Message,TEXT("此镜头尚无可以抓拍的图像"));
        auto* Target = Cast<UTextureRenderTarget2D>(Feed->Brush.GetResourceObject());
        if (!IsValid(Target)) return PreviewFailure(Message,TEXT("镜头画面已释放"));
        // Read the lens texture itself, including its optional distortion pass.
        // No second render or viewport/Slate overlay is involved.
        auto* Resource = Target->GameThread_GetRenderTargetResource();
        TArray<FColor> Pixels;
        FReadSurfaceDataFlags Flags(RCM_UNorm);
        Flags.SetLinearToGamma(false);
        if (!Resource || !Resource->ReadPixels(Pixels,Flags) || Pixels.Num() != Target->SizeX * Target->SizeY)
            return PreviewFailure(Message,TEXT("无法读取镜头图像"));
        for (auto& P : Pixels) P.A = 255;
        const FImageView Image(Pixels.GetData(),Target->SizeX,Target->SizeY);
        TArray64<uint8> Bytes;
        if (!FImageUtils::CompressImage(Bytes,TEXT("png"),Image,0))
            return PreviewFailure(Message,TEXT("无法编码镜头图像"));
        const FString File = FString::Printf(TEXT("lens-%s-%06d-%s.png"), *Id,Feed->Frame,
            *FGuid::NewGuid().ToString(EGuidFormats::Digits).Left(12));
        const FString Path = SnapshotFolder / File;
        if (!IFileManager::Get().MakeDirectory(*SnapshotFolder,true) ||
            !FFileHelper::SaveArrayToFile(Bytes,*Path,&IFileManager::Get(),FILEWRITE_NoReplaceExisting))
            return PreviewFailure(Message,TEXT("抓拍写入失败，请检查目录权限或磁盘空间"));
        UE_LOG(LogFarm,Display,TEXT("Preview snapshot id=%s frame=%d time=%.9f size=%dx%d png=%s"),
            *Id,Feed->Frame,Feed->Source,Target->SizeX,Target->SizeY,*Path);
        Message = (bObserver && !bConnected ? TEXT("已抓拍本地持帧  ") : TEXT("已抓拍  ")) +
            FPaths::ConvertRelativePathToFull(Path);
        return true;
    }
};

void FFarmRigPreview::Bind(FFarmRigEditorArgs& Args)
{
    Close();
    Session = MakeShared<FSession>(Farm,Args);
    TWeakPtr<FSession> Weak(Session);
    Args.Apply = [Weak](const TSharedPtr<FJsonObject>& Root, FString& Error)
    {
        if (auto Current = Weak.Pin()) return Current->Apply(Root,Error);
        return PreviewFailure(Error,TEXT("装配窗口已关闭"));
    };
    Args.Preview = [Weak](bool bOpen)
    {
        if (auto Current = Weak.Pin()) Current->SetVisible(bOpen);
    };
    Args.Tile = [Weak](const FString& Id)
    {
        if (auto Current = Weak.Pin()) return Current->Tile(Id);
        return FFarmRigTile{};
    };
    Args.Snapshot = [Weak](const FString& Id, FString& Message)
    {
        if (auto Current = Weak.Pin()) return Current->Snapshot(Id,Message);
        return PreviewFailure(Message,TEXT("预览已关闭"));
    };
}

void FFarmRigPreview::SetObserver(bool bLinked, int32 Connections)
{
    if (Session) Session->SetObserver(bLinked,Connections);
}

void FFarmRigPreview::SetAnchors(const TMap<FString,FTransform>& Anchors)
{
    if (Session) Session->Anchors = Anchors;
}

void FFarmRigPreview::Prepare()
{
    if (Session) Session->Prepare();
}

void FFarmRigPreview::Capture()
{
    if (Session) Session->Capture();
}

const TArray<FVector>& FFarmRigPreview::Eyes() const
{
    static const TArray<FVector> Empty;
    return Session ? Session->Positions : Empty;
}

void FFarmRigPreview::Close()
{
    Session.Reset();
}
