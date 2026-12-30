// Opt-in DX12 acceptance run. No system cursor, desktop keys or game saves.
#pragma once
class FFarmExplore;
class FFarmTour
{
public:
    void Tick(FFarmExplore& Session);
private:
    void Photograph(FFarmExplore& Session);
    int32 Stage = 0, Wait = 0, Held = 0;
    int32 DragStep = 0;
    float StartU = 0, StartV = 0;
    FString DragCsv;
};
