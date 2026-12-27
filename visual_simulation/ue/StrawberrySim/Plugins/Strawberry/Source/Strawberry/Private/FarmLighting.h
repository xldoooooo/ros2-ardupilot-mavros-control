// Movable fixtures and indirect diffuse patches share the same thirteen dimmers.
#pragma once

#include "CoreMinimal.h"

class AFarmMode;
class URectLightComponent;
class UMaterialInstanceDynamic;
class FJsonObject;

class FFarmLighting
{
public:
    static constexpr int32 Roof = 12; // L1..L6, R1..R6, then ceiling.
    TSharedPtr<class FFarmRaster> Raster;
    TSharedPtr<struct FFarmTransfer> Prepared;
    void Close();
    bool Load(AFarmMode* Owner, const FJsonObject& Scene, const FString& GeometryPath);
    void WorkLights(const FJsonObject& Scene);
    float Reduction(int32 Group, double X) const;
    void Lens(int32 Group, UMaterialInstanceDynamic* Material);
    bool Set(const FString& Group, double Value);
    float Level(int32 Group) const { return Groups[Group].Value; }
    void Test(int32 Index);
    void Save(const FString& Path) const;
    static FString Name(int32 Group);

private:
    struct FCircuit
    {
        struct FBay { double Min, Max; float Reduction; };
        struct FSource
        {
            URectLightComponent* Light;
            float RatedCd;
            float Reduction;
            URectLightComponent* Shoulder = nullptr;
        };
        TArray<FBay> Bays;
        float Value = 1;
        float Luminance = 0;
        TArray<FSource> Sources;
        TArray<UMaterialInstanceDynamic*> Lenses;
    };
    struct FReflector
    {
        URectLightComponent* Light = nullptr;
        TArray<TPair<int32, FLinearColor>> Inputs;
    };
    FCircuit Groups[Roof + 1];
    float ShoulderScale = 0;
    TArray<FReflector> Reflectors;
    void Drive(int32 Group, float Value);
    void Reflect();
};
