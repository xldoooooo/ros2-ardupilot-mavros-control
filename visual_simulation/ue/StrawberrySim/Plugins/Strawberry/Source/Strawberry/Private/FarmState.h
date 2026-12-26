// The observer only consumes complete, independently decodable physics snapshots.
#pragma once

#include "FarmMode.h"
#include "Sockets.h"

class FJsonObject;

FQuat FarmAttitude(double Roll, double Pitch, double Yaw);

// Only the frozen, resolved calibration crosses into research rendering.
struct FFarmRig
{
    FString Hash;
    TMap<FString, FFarmCamera> Cameras;
    TArray<FFarmCapture> Neutral;
    bool Load(const FString& Path, const FString& Sensors);
    bool ReadCaptures(const FJsonObject& Row, FFarmFrame& Frame) const;
};

bool ReadHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame, const FFarmRig* Rig = nullptr);

class FReceiver
{
public:
    ~FReceiver();
    bool Connect(int32 Port);
    bool Announce(const FString& Farm, const FString& Layout, TSharedPtr<FFarmRig> Rig);
    // Return 1 for a full message, 0 for a partial message, -1 when closed.
    int32 Poll(const FString& Farm, FFarmFrame& Frame, TArray<uint8>& Payload);
    bool Send(uint32 Index, TArrayView<const uint8> Jpeg);
    bool Send(const FFarmCapture& Capture, TArrayView<const uint8> Jpeg,
              const FString& Error = FString());
private:
    // Header and payload must stay adjacent when several encoders finish together.
    FCriticalSection WriteMutex;
    bool Write(const uint8* Data, int32 Size);
    bool SendJson(const TSharedRef<FJsonObject>& Header, TArrayView<const uint8> Payload);
    FSocket* Socket = nullptr;
    TSharedPtr<FFarmRig> CameraRig;
    TArray<uint8> Buffer;
    int32 HeaderBytes = 0;
    FFarmFrame Pending;
};
