// A transient, independently lit preview of the selected aircraft.
// No preview actor or capture remains registered once the page closes.
#pragma once

#include "CoreMinimal.h"
#include "Styling/SlateBrush.h"

class AActor;
class USceneCaptureComponent2D;
class UStaticMeshComponent;

class FFarmTurntable
{
public:
    bool Open(UWorld& World, const FString& Folder, const FString& Model);
    void Close();
    void Update(float Delta);
    void Rotate(float DX, float DY);
    void Zoom(float Ticks);
    void Reset();
    const FSlateBrush* Image() const { return Stand.IsValid() ? &Brush : nullptr; }
    bool Pending() const { return Dirty > 0; }

    float Azimuth = 0, Elevation = 0, Distance = 0;
    bool bAuto = false;

private:
    bool LoadModel(AActor& Owner, const FString& Folder, const FString& Model, const FVector& Center);
    TWeakObjectPtr<AActor> Stand;
    USceneCaptureComponent2D* Capture = nullptr;
    UStaticMeshComponent* Backdrop = nullptr;
    FSlateBrush Brush;
    int32 Dirty = 0;
};
