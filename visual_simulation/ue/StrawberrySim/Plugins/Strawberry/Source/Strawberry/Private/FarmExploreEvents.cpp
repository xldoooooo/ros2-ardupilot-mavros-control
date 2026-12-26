// Opt-in game-thread markers. Join to Windows presentation events by QPC.
// Only a profiling run stores the trace. No per-frame disk I/O.
#include "FarmExplore.h"
#include "FarmMode.h"
#include "FarmSite.h"
#include "Camera/CameraActor.h"
#include "Misc/FileHelper.h"
#include "RHI.h"

#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#include "Windows/AllowWindowsPlatformTypes.h"
#include <dxgi1_4.h>
#include <d3d12.h>
#include "Windows/HideWindowsPlatformTypes.h"
#endif

class FFarmEventLog
{
public:
    FString Buffer = TEXT("qpc,event,scene,aisle,camera,frame,eye_x_cm,eye_y_cm,eye_z_cm,scale,aa,vsync,max_fps,dynamic_res,quality,lights,budget_mib,usage_mib,shared_budget_mib,shared_mib,source_s\n");
    FString File;
    int32 Scale = 0, AA = 0, VSync = 0, Rate = 0, Dynamic = 0;
    double Budget = -1, Local = -1, OtherBudget = -1, Shared = -1, Last = -1;
#if PLATFORM_WINDOWS
    TRefCountPtr<IDXGIAdapter3> Adapter;
#endif

    explicit FFarmEventLog(const FString& Folder)
    {
        IFileManager::Get().MakeDirectory(*Folder,true);
        File = Folder / TEXT("explore-events.csv");
        if (FPaths::FileExists(File))
            File = Folder / FString::Printf(TEXT("explore-events-%llu.csv"), FPlatformTime::Cycles64());
        Buffer.Reserve(512 * 1024);
#if PLATFORM_WINDOWS
        // Some drivers enumerate the same PCI ID more than once. Ask the
        // rendering device for its actual locally unique adapter identifier.
        if (!GDynamicRHI || GDynamicRHI->GetInterfaceType() != ERHIInterfaceType::D3D12) return;
        auto* Device = static_cast<ID3D12Device*>(GDynamicRHI->RHIGetNativeDevice());
        TRefCountPtr<IDXGIFactory4> Factory;
        if (!Device || FAILED(CreateDXGIFactory1(__uuidof(IDXGIFactory4), (void**)Factory.GetInitReference()))) return;
        Factory->EnumAdapterByLuid(Device->GetAdapterLuid(), __uuidof(IDXGIAdapter3), (void**)Adapter.GetInitReference());
        UE_LOG(LogFarm, Display, TEXT("ExploreTiming DXGI=%d, adapter=%s, output=%s"),
               Adapter.IsValid(), *GRHIAdapterName, *File);
#endif
    }
    void Sample(bool Force)
    {
        const double Now = FPlatformTime::Seconds();
        if (!Force && Now-Last < .25) return;
        Last = Now;
        auto Read = [](const TCHAR* Name)
        {
            auto* Variable = IConsoleManager::Get().FindConsoleVariable(Name);
            return Variable ? Variable->GetInt() : -1;
        };
        Scale = Read(TEXT("r.ScreenPercentage"));
        AA = Read(TEXT("r.AntiAliasingMethod"));
        VSync = Read(TEXT("r.VSync"));
        Rate = Read(TEXT("t.MaxFPS"));
        Dynamic = Read(TEXT("r.DynamicRes.OperationMode"));
#if PLATFORM_WINDOWS
        if (Adapter)
        {
            auto Query = [&](DXGI_MEMORY_SEGMENT_GROUP Group, double& Limit, double& Used)
            {
                DXGI_QUERY_VIDEO_MEMORY_INFO Info{};
                Limit = Used = -1;
                if (SUCCEEDED(Adapter->QueryVideoMemoryInfo(0, Group, &Info)))
                {
                    Limit = Info.Budget / 1048576.;
                    Used = Info.CurrentUsage / 1048576.;
                }
            };
            Query(DXGI_MEMORY_SEGMENT_GROUP_LOCAL, Budget, Local);
            Query(DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL, OtherBudget, Shared);
        }
#endif
    }
};

void FFarmExplore::Record(const TCHAR* Name)
{
    const uint64 Stamp = FPlatformTime::Cycles64();
    if (!Events)
    {
        if (FCString::Strcmp(Name,TEXT("app_open")) || !FParse::Param(FCommandLine::Get(),TEXT("ExploreTiming"))) return;
        FString Folder = FPaths::ProjectSavedDir() / TEXT("Profiling");
        FParse::Value(FCommandLine::Get(),TEXT("FarmOutput="),Folder);
        Events = MakeShared<FFarmEventLog>(Folder);
    }
    auto& T = *Events;
    T.Sample(FCString::Strcmp(Name,TEXT("frame")) != 0);
    const bool Valid = bLoaded && Farm.Replay.IsValidIndex(Farm.Step);
    const FVector P = Farm.Observer ? Farm.Observer->GetActorLocation() : FVector::ZeroVector;
    const FString Scene = Site ? Site->Map.LayoutId.Replace(TEXT(","),TEXT("_")) :
        bLoaded ? TEXT("sample") : Cards(EFarmPage::Scenes)[Selected[0]].Id;
    const FString Aisle = Site ? Site->Aisle.Replace(TEXT(","),TEXT("_")) : TEXT("");
    T.Buffer += FString::Printf(TEXT("%llu,%s,%s,%s,%d,%d,%.2f,%.2f,%.2f,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.9f\n"),
        Stamp, Name, *Scene, *Aisle, int32(Camera), Valid ? SourceIndex() : -1, P.X, P.Y, P.Z, T.Scale,
        T.AA, T.VSync, T.Rate, T.Dynamic, Applied.Value[FFarmSettings::Preset], LightAisle, T.Budget,
        T.Local, T.OtherBudget, T.Shared, Valid ? SourceTime() : 0.);
    if (FCString::Strcmp(Name,TEXT("close")) == 0)
    {
        if (!FFileHelper::SaveStringToFile(T.Buffer,*T.File,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
            UE_LOG(LogFarm, Error, TEXT("Could not write timing trace %s"), *T.File);
        Events.Reset();
    }
}
