// The observer only consumes complete, independently decodable physics snapshots.
#pragma once

#include "FarmMode.h"
#include "Sockets.h"

class FJsonObject;

FQuat FarmAttitude(double Roll, double Pitch, double Yaw);

// Only the frozen, resolved calibration crosses into research rendering.
struct FFarmRig
{
    static constexpr const TCHAR* VideoEncoding = TEXT("nvenc-v1");
    FString Hash;
    TMap<FString, FFarmCamera> Cameras;
    TArray<FFarmCapture> Neutral;
    bool bGpuVideoReady = false; // Only after the live receiver announces this extension.
    bool Load(const FString& Path, const FString& Sensors);
    bool ReadCaptures(const FJsonObject& Row, FFarmFrame& Frame) const;
};

bool ReadHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame, const FFarmRig* Rig = nullptr);

// Viewer-only metadata. A recording and the passive observer share the same
// scene identity checks without altering the research receiver's protocol.
namespace FarmViewer
{
bool OpticalPose(const FJsonObject& Row, const TCHAR* Field, FFarmCapture& Shot);
bool ReadRecordedHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame, TSharedPtr<FJsonObject>& Row);
bool Integer(const FJsonObject& Row, const TCHAR* Key, int64& Value);
bool BindText(const FJsonObject& Row, const TCHAR* Key, FString& Expected, int32 Length = 0);
bool BindCameras(const FJsonObject& Row, TArray<FString>& Expected, bool AllowEmpty = false);
const TCHAR* GeometryMismatch(const FJsonObject& Header, const FJsonObject& Scene, bool& Legacy);
}

class FReceiver
{
public:
    ~FReceiver();
    bool Connect(int32 Port);
    bool Announce(const FString& Farm, const FString& Layout, TSharedPtr<FFarmRig> Rig);
    // 1 complete, 0 partial, -1 closed, -2 invalid. Only the read-only viewer
    // requests the parsed header to check it against its selected scene.
    int32 Poll(const FString& Farm, FFarmFrame& Frame, TArray<uint8>& Payload,
               TSharedPtr<FJsonObject>* ObserverHeader = nullptr);
    const TCHAR* ObserverMismatch(const FJsonObject& Header, const FFarmFrame& Frame);
    bool Send(uint32 Index, TArrayView<const uint8> Jpeg);
    bool Send(const FFarmCapture& Capture, TArrayView<const uint8> Jpeg,
              const FString& Error = FString());
    bool SendVideo(const FFarmCapture& Capture, TArrayView<const uint8> Packet,
                   TArrayView<const uint8> Gray, TArrayView<const uint8> Jpeg, bool Keyframe);
private:
    FString ObserverSession, ObserverSource, ObserverRun, ObserverPlan, ObserverRig;
    TArray<FString> ObserverCameras;
    // Header and payload must stay adjacent when several encoders finish together.
    FCriticalSection WriteMutex;
    bool Write(const uint8* Data, int32 Size);
    bool SendJson(const TSharedRef<FJsonObject>& Header, TArrayView<const uint8> Payload,
                  TArrayView<const uint8> Gray = {}, TArrayView<const uint8> Jpeg = {});
    FSocket* Socket = nullptr;
    TSharedPtr<FFarmRig> CameraRig;
    TArray<uint8> Buffer;
    int32 HeaderBytes = 0;
    TSharedPtr<FJsonObject> PendingHeader;
    FFarmFrame Pending;
};
