// Shared mesh and image decoder for native, sample and configurable layouts.
#pragma once

#include "CoreMinimal.h"

class FJsonObject;
class UTexture2D;
struct FProcMeshSection;

namespace FarmLibrary
{
bool DecodeMesh(const FJsonObject& Info, const TArray64<uint8>& Data, FProcMeshSection& Section, int64 Base = 0);
UTexture2D* LoadTexture(const FString& Path, bool SRGB, bool Atlas);
UTexture2D* StateTable(int32 Rows);
}
