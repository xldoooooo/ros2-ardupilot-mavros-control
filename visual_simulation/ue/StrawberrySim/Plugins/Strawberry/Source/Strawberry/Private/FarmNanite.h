// Exhibition meshes only. Missing or incompatible cooked plants fall back per prototype.
#pragma once

#include "CoreMinimal.h"

class UStaticMesh;
struct FProcMeshSection;
UStaticMesh* FarmNanitePlant(const FProcMeshSection& Section, UMaterialInterface* Material,
                            UMaterialInterface* Fruit);
#if WITH_EDITOR
UStaticMesh* BuildFarmNanite(const FProcMeshSection& Section, UMaterialInterface* Material,
                             UMaterialInterface* Fruit = nullptr);
#endif
