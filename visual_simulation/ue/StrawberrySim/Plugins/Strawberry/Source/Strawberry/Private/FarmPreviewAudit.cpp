// No fence, readback or mutable game-thread reference enters a capture.
#include "FarmPreviewAudit.h"
#include "FarmMode.h"
#include "Components/StaticMeshComponent.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#include "SceneView.h"

namespace FarmPreviewAudit
{
struct FCheck
{
    FString File, Camera;
    uint64 Serial = 0, Tick = 0, ShadowTick = 0;
    uint32 Root = 0, ShadowRoot = 0;
    int32 Source = INDEX_NONE, Shot = INDEX_NONE, Views = 0, Eyes = 0, Parts = 0, Phases = 0, Draws = 0;
    int64 SourceNs = -1, ExposureNs = -1;
    bool Warmup = false;
    FVector Eye, Centre = FVector::ZeroVector;
    FQuat Rotation;
    TArray<FVector4f> Poses;
    double ViewCm = -1, ForwardDeg = -1, UpDeg = -1, EyeCm = -1, BodyCm = -1, PoseCm = -1, AxisDelta = -1;
    double SourceDeg = -1;

    // Draw batching changes the order. Match each central 3x4 transform once.
    void Compare(TConstArrayView<FVector4f> Rows)
    {
        Parts = Rows.Num() / 3;
        if (!Parts || Rows.Num() != Poses.Num()) return;
        TBitArray<> Used(false, Parts);
        PoseCm = AxisDelta = 0;
        for (int32 A = 0; A < Parts; ++A)
        {
            double Best = MAX_dbl, Distance = 0, Basis = 0;
            int32 Match = INDEX_NONE;
            for (int32 B = 0; B < Parts; ++B)
            {
                if (Used[B]) continue;
                double D = 0, R = 0;
                for (int32 K = 0; K < 3; ++K)
                {
                    const auto Delta = Rows[B*3+K] - Poses[A*3+K];
                    D += FMath::Square(double(Delta.W));
                    for (int32 J = 0; J < 3; ++J) R = FMath::Max(R, FMath::Abs(double(Delta[J])));
                }
                if (D + R*R < Best)
                {
                    Best = D + R*R;
                    Distance = FMath::Sqrt(D);
                    Basis = R;
                    Match = B;
                }
            }
            if (Match == INDEX_NONE) { PoseCm = AxisDelta = -1; return; }
            Used[Match] = true;
            PoseCm = FMath::Max(PoseCm, Distance);
            AxisDelta = FMath::Max(AxisDelta, Basis);
        }
    }

    void Save() const
    {
        FString Text;
        if (!IFileManager::Get().FileExists(*File))
            Text = TEXT("serial,gt_tick,shadow_tick,source_frame,shot_frame,source_ns,exposure_ns,camera,warmup,")
                   TEXT("views,eyes,parts,shadow_parts,phases,draws,root,shadow_root,view_cm,forward_deg,up_deg,")
                   TEXT("eye_cm,body_cm,pose_cm,axis_delta,source_deg\n");
        Text += FString::Printf(
            TEXT("%llu,%llu,%llu,%d,%d,%lld,%lld,\"%s\",%d,%d,%d,%d,%d,%d,%d,%u,%u,")
            TEXT("%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n"),
            Serial, Tick, ShadowTick, Source, Shot, SourceNs, ExposureNs, *Camera, int32(Warmup),
            Views, Eyes, Poses.Num()/3, Parts, Phases, Draws, Root, ShadowRoot,
            ViewCm, ForwardDeg, UpDeg, EyeCm, BodyCm, PoseCm, AxisDelta, SourceDeg);
        if (!FFileHelper::SaveStringToFile(Text, *File, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
                                          &IFileManager::Get(), FILEWRITE_Append))
            UE_LOG(LogFarm, Error, TEXT("Failed to write local preview audit"));
    }
};

// CaptureScene submits its renderer synchronously. Begin and End bracket
// only this local capture on the render queue, even for held warmup frames.
static TOptional<FCheck> Current; // Render thread only.
}

bool FFarmPreviewAudit::Enabled()
{
    static const bool On = []()
    {
        const TCHAR* Cmd = FCommandLine::Get();
        return FParse::Param(Cmd, TEXT("RenderOffscreen")) && FParse::Param(Cmd, TEXT("ExploreCheck")) &&
               FParse::Param(Cmd, TEXT("SiteCheck")) && (FParse::Param(Cmd, TEXT("ReplayLensCheck")) ||
                                                        FParse::Param(Cmd, TEXT("FarmPreviewAudit")));
    }();
    return On;
}

FFarmPreviewAudit::FFarmPreviewAudit(const FString& Output, const FFarmCapture& Shot, const FFarmFrame* Source,
                                     const TMap<FString, TObjectPtr<UStaticMeshComponent>>& Body, bool Warmup)
    : bEnabled(Enabled() && !Output.IsEmpty())
{
    if (!bEnabled) return;
    static uint64 Serial = 0; // Game thread only.
    FarmPreviewAudit::FCheck Check;
    Check.File = Output / TEXT("preview-audit.csv");
    Check.Camera = Shot.Camera.Id.Replace(TEXT("\""), TEXT("\"\""));
    Check.Serial = ++Serial;
    Check.Tick = GFrameCounter;
    Check.Warmup = Warmup;
    Check.Shot = Shot.Frame;
    Check.ExposureNs = Shot.ExposureNs;
    Check.Eye = Shot.Position;
    Check.Rotation = Shot.Rotation;
    if (Source)
    {
        Check.Source = Source->Index;
        Check.SourceNs = FMath::RoundToInt64(Source->Time * 1.e9);
    }
    if (const auto* Root = Body.FindRef(TEXT("airframe")).Get())
    {
        Check.Root = Root->GetUniqueID();
        Check.Centre = Root->GetComponentLocation();
        if (Source) Check.SourceDeg = FMath::RadiansToDegrees(Root->GetComponentQuat().AngularDistance(Source->Rotation));
    }
    for (const auto& Pair : Body)
    {
        const auto* Part = Pair.Value.Get();
        if (!Part || !Part->IsVisible() || !Part->CastShadow || !Part->GetStaticMesh()) continue;
        const int32 I = Check.Poses.AddUninitialized(3);
        FMatrix44f(Part->GetComponentTransform().ToMatrixWithScale()).To3x4MatrixTranspose(&Check.Poses[I].X);
    }
    ENQUEUE_RENDER_COMMAND(FarmPreviewBegin)([Next = MoveTemp(Check)](FRHICommandListImmediate&) mutable
    {
        FarmPreviewAudit::Current.Emplace(MoveTemp(Next));
    });
}

void FFarmPreviewAudit::Observe(const FSceneView& View, const FShadow* Shadow, FVector4f Aircraft,
                                TConstArrayView<FVector4f> Rows, int32 Phases, int32 Draws)
{
    if (!FarmPreviewAudit::Current.IsSet()) return;
    auto& C = FarmPreviewAudit::Current.GetValue();
    ++C.Views;
    C.ViewCm = FVector::Distance(View.ViewMatrices.GetViewOrigin(), C.Eye);
    auto Angle = [](FVector A, FVector B)
    {
        return FMath::RadiansToDegrees(FMath::Atan2(A.Cross(B).Size(), A.Dot(B)));
    };
    C.ForwardDeg = Angle(View.GetViewDirection(), C.Rotation.GetForwardVector());
    C.UpDeg = Angle(View.GetViewUp(), C.Rotation.GetUpVector());
    if (!Shadow) return;
    C.ShadowTick = Shadow->Tick;
    C.ShadowRoot = Shadow->Root;
    C.Eyes = Shadow->Eyes.Num();
    for (const FVector& Eye : Shadow->Eyes)
    {
        const double D = FVector::Distance(C.Eye, Eye);
        if (C.EyeCm < 0 || D < C.EyeCm) C.EyeCm = D;
    }
    if (Aircraft.W > 0) C.BodyCm = FVector::Distance(FVector(Aircraft), C.Centre);
    C.Draws = Draws;
    C.Phases = Phases;
    C.Compare(Rows);
}

FFarmPreviewAudit::~FFarmPreviewAudit()
{
    if (!bEnabled) return;
    ENQUEUE_RENDER_COMMAND(FarmPreviewEnd)([](FRHICommandListImmediate&)
    {
        FarmPreviewAudit::Current.GetValue().Save();
        FarmPreviewAudit::Current.Reset();
    });
}
