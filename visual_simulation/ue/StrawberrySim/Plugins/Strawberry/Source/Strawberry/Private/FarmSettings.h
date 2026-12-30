// Interactive preferences live outside the engine's global scalability settings.
#pragma once

#include "CoreMinimal.h"

class FJsonObject;

struct FFarmChoice
{
    const TCHAR* Key;
    const TCHAR* Title;
    const TCHAR* Hint;
    TArray<FString> Options;
    int32 Default;
};

struct FFarmSettings
{
    enum EField
    {
        Preset, Scale, GI, Hardware, Reflections, Shadows, Plants,
        Display, Resolution, Limit, VSync, Stats,
        Focus, Bloom, Fog, Renderer, Count
    };
    int32 Value[Count];
    static const FFarmChoice& Field(int32 Id);
    static int32 SavedRenderer();
    static bool HardwareUnavailable();
    FFarmSettings();
    void SelectPreset(int32 Level);
    void Change(int32 Id, int32 Direction);
    bool Read(const FString& Path);
    bool Write(const FString& Path) const;
    bool Read(const FJsonObject& Object);
    void Write(FJsonObject& Object) const;
    void ApplyDisplay() const;
    void ApplyRendering() const;
};
