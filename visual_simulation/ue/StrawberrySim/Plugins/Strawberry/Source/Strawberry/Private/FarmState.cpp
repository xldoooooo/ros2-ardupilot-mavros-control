// Source-clock replay and optional loopback TCP, using the same 20-byte records.
#include "FarmState.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Texture2D.h"
#include "IPAddress.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonSerializer.h"
#include "SocketSubsystem.h"

namespace
{
constexpr int32 RecordBytes = 20; // uint32 global index, ENU displacement XYZ and twist.
constexpr double Limit = UE_DOUBLE_PI / 6; // Mechanical leveller limit in radians.

FQuat Attitude(double R, double P, double Y)
{
    // S Rz Ry Rx S in UE's left-handed world, S = diag(1,-1,1).
    return FQuat(FVector::UpVector, -Y) * FQuat(FVector::RightVector, P) *
           FQuat(FVector::ForwardVector, -R);
}
}

bool ReadHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame)
{
    TSharedPtr<FJsonObject> Row;
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Line), Row)) return false;
    FString Site(TEXT("fuyang"));
    Row->TryGetStringField(TEXT("scene"), Site);
    if (Site != Farm) return false;
    if (!Row->TryGetNumberField(TEXT("frame"), Frame.Index) ||
        !Row->TryGetNumberField(TEXT("t"), Frame.Time) ||
        !Row->TryGetNumberField(TEXT("plant_source_s"), Frame.Source) ||
        !Row->TryGetNumberField(TEXT("offset_bytes"), Frame.Offset) ||
        !Row->TryGetNumberField(TEXT("count"), Frame.Count)) return false;
    if (Frame.Count < 0 || Frame.Count > 1000000 || Frame.Offset < 0 || Frame.Offset % RecordBytes) return false;
    const auto& Pose = Row->GetArrayField(TEXT("pose"));
    const auto& Phases = Row->GetArrayField(TEXT("phase_rad"));
    const auto& Speeds = Row->GetArrayField(TEXT("rpm"));
    if (Pose.Num() != 6 || Phases.Num() != 4 || Speeds.Num() != 4) return false;
    Frame.Position = 100 * FVector(Pose[0]->AsNumber(), -Pose[1]->AsNumber(), Pose[2]->AsNumber());
    const double R = Pose[3]->AsNumber(), P = Pose[4]->AsNumber();
    Frame.Rotation = Attitude(R, P, Pose[5]->AsNumber());
    Frame.Gimbal = Attitude(.9 * FMath::Clamp(R, -Limit, Limit), .9 * FMath::Clamp(P, -Limit, Limit), 0).Inverse();
    for (int32 I = 0; I < 4; ++I)
    {
        Frame.Phase[I] = Phases[I]->AsNumber();
        Frame.RPM[I] = Speeds[I]->AsNumber();
    }
    Row->TryGetStringField(TEXT("sensor"), Frame.Sensor);
    return true;
}

bool AFarmMode::OpenReplay(const FString& Stem)
{
    TArray<FString> Lines;
    if (!FFileHelper::LoadFileToStringArray(Lines, *(Stem + TEXT(".jsonl"))) ||
        !FFileHelper::LoadFileToArray(Sparse, *(Stem + TEXT(".bin")))) return false;
    Replay.Reserve(Lines.Num());
    for (const FString& Line : Lines)
    {
        FFarmFrame& F = Replay.AddDefaulted_GetRef();
        if (!ReadHeader(Line, Farm, F) || F.Index != Replay.Num() - 1 ||
            int64(F.Offset) + F.Count * RecordBytes > Sparse.Num()) return false;
    }
    UE_LOG(LogFarm, Display, TEXT("Loaded %d source states from %s"), Replay.Num(), *Stem);
    return Replay.Num() > 0;
}

// Clear then scatter, including after a seek. GPU work owns its upload until completion.
bool AFarmMode::Apply(const FFarmFrame& Frame, TArrayView<const uint8> Records)
{
    if (Frame.Count > Organs || Records.Num() != Frame.Count * RecordBytes) return false;
    FMemory::Memzero(Motion.GetData(), Motion.Num() * sizeof(FVector4f));
    for (int32 Offset = 0; Offset < Records.Num(); Offset += RecordBytes)
    {
        uint32 Id;
        FMemory::Memcpy(&Id, Records.GetData() + Offset, sizeof(Id));
        if (Id >= uint32(Organs)) return false;
        FMemory::Memcpy(&Motion[Id], Records.GetData() + Offset + sizeof(Id), sizeof(FVector4f));
    }
    auto* Copy = new TArray<FVector4f>(Motion);
    const int32 Width = Table->GetSizeX();
    auto* Area = new FUpdateTextureRegion2D(0, 0, 0, 0, Width, Table->GetSizeY());
    Table->UpdateTextureRegions(0, 1, Area, Width * sizeof(FVector4f), sizeof(FVector4f),
        reinterpret_cast<uint8*>(Copy->GetData()),
        [Copy, Area](uint8*, const FUpdateTextureRegion2D*) {delete Copy; delete Area;});

    const FVector Target = Frame.Position;
    for (auto& Pair : Body)
    {
        FQuat Local = FQuat::Identity;
        if (Pair.Key.StartsWith(TEXT("rotor")))
        {
            int32 Id = FCString::Atoi(*Pair.Key.Right(1)) - 1;
            if (Id < 0 || Id > 3) return false;
            Local = FQuat(FVector::UpVector, -Frame.Phase[Id]);
        }
        if (Pair.Key == TEXT("gimbal")) Local = Frame.Gimbal;
        Pair.Value->SetWorldLocationAndRotation(Target + Frame.Rotation.RotateVector(Pivots[Pair.Key]),
                                                Frame.Rotation * Local);
    }
    // Same observer transforms as the Qt reference. Only this camera follows the aircraft.
    FVector Eye = Target + FVector(-216.657706, 0, 38.202599);
    FVector Aim = Target;
    float Fov = 92.641057f;
    if (View == TEXT("drone"))
    {
        Eye = Target + FVector(74.789749, 24.300663, 55.063338);
        Fov = 70.005978f;
    }
    else if (View == TEXT("canopy"))
    {
        Eye = Target + FVector(0, -8.1, 1.6);
        Aim = Eye + FVector(0, -100, 0);
        Fov = 70;
    }
    else if (View == TEXT("berries"))
    {
        Eye = FVector(447.876167, -26.075363, 114.782178);
        Aim = FVector(431.876135, -49.575365, 123.482180);
        Fov = 40.34131f;
    }
    else if (View == TEXT("follow"))
    {
        Eye = Target + FVector(-114, 12, 24);
        Fov = 83;
    }
    Observer->SetActorLocationAndRotation(Eye, (Aim - Eye).Rotation());
    Observer->GetCameraComponent()->SetFieldOfView(Fov);
    return true;
}

FReceiver::~FReceiver()
{
    if (Socket)
    {
        Socket->Close();
        ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(Socket);
    }
}

bool FReceiver::Connect(int32 Port)
{
    ISocketSubsystem* Net = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
    auto Address = Net->CreateInternetAddr();
    Address->SetIp(0x7f000001);
    Address->SetPort(Port);
    Socket = Net->CreateSocket(NAME_Stream, TEXT("FarmLoopback"), Address->GetProtocolType());
    if (!Socket || !Socket->Connect(*Address)) return false;
    Socket->SetNoDelay(true);
    return Socket->SetNonBlocking(true);
}

int32 FReceiver::Poll(const FString& Farm, FFarmFrame& Frame, TArray<uint8>& Payload)
{
    // TCP can fragment either the header or a sparse record. Do not merge requests.
    while (true)
    {
        if (!HeaderBytes && Buffer.Num() >= 4)
        {
            FMemory::Memcpy(&HeaderBytes, Buffer.GetData(), 4);
            if (HeaderBytes <= 0 || HeaderBytes > 65536) return -2;
        }
        if (HeaderBytes && Buffer.Num() >= 4 + HeaderBytes)
        {
            const FUTF8ToTCHAR Text(reinterpret_cast<const ANSICHAR*>(Buffer.GetData() + 4), HeaderBytes);
            Pending = FFarmFrame();
            if (!ReadHeader(FString(Text.Length(), Text.Get()), Farm, Pending) || Pending.Offset != 0) return -2;
            const int32 Bytes = Pending.Count * RecordBytes;
            if (Buffer.Num() >= 4 + HeaderBytes + Bytes)
            {
                Frame = Pending;
                Payload.Reset(Bytes);
                Payload.Append(Buffer.GetData() + 4 + HeaderBytes, Bytes);
                Buffer.RemoveAt(0, 4 + HeaderBytes + Bytes, EAllowShrinking::No);
                HeaderBytes = 0;
                return 1;
            }
        }
        if (!Socket->Wait(ESocketWaitConditions::WaitForRead, FTimespan::Zero())) return 0;
        uint8 Part[32768];
        int32 Read = 0;
        if (!Socket->Recv(Part, sizeof(Part), Read) || Read <= 0) return Buffer.IsEmpty() ? -1 : -2;
        Buffer.Append(Part, Read);
    }
}

bool FReceiver::Send(uint32 Index, TArrayView<const uint8> Jpeg)
{
    uint32 Header[] = {Index, uint32(Jpeg.Num())};
    auto Write = [&](const uint8* P, int32 N)
    {
        while (N > 0)
        {
            int32 Sent = 0;
            if (!Socket->Wait(ESocketWaitConditions::WaitForWrite, FTimespan::FromSeconds(10)) ||
                !Socket->Send(P, N, Sent) || Sent <= 0) return false;
            N -= Sent;
            P += Sent;
        }
        return true;
    };
    return Write(reinterpret_cast<uint8*>(Header), sizeof(Header)) && Write(Jpeg.GetData(), Jpeg.Num());
}
