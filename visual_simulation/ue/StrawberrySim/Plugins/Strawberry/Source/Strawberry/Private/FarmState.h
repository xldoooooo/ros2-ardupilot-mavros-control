// The observer only consumes complete, independently decodable physics snapshots.
#pragma once

#include "FarmMode.h"
#include "Sockets.h"

bool ReadHeader(const FString& Line, const FString& Farm, FFarmFrame& Frame);

class FReceiver
{
public:
    ~FReceiver();
    bool Connect(int32 Port);
    // Return 1 for a full message, 0 for a partial message, -1 when closed.
    int32 Poll(const FString& Farm, FFarmFrame& Frame, TArray<uint8>& Payload);
    bool Send(uint32 Index, TArrayView<const uint8> Jpeg);
private:
    FSocket* Socket = nullptr;
    TArray<uint8> Buffer;
    int32 HeaderBytes = 0;
    FFarmFrame Pending;
};
