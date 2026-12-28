// Editor-only A/B test. Geometry is built in memory and never replaces sensor assets.
#pragma once

#include "CoreMinimal.h"

class UStaticMesh;
struct FProcMeshSection;
#if WITH_EDITOR
UStaticMesh* BuildFarmNanite(const FProcMeshSection& Section, UMaterialInterface* Material,
                             UMaterialInterface* Fruit = nullptr);
#endif
