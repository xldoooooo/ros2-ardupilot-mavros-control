#include "FarmExplore.h"
#include "FarmMode.h"
#include "LabRoom.h"

const TCHAR* FFarmExplore::LabLabel(int32 Index)
{
    static const TCHAR* Labels[] = {TEXT("水池"), TEXT("黑色航空箱"), TEXT("货架 01"), TEXT("货架 02"),
        TEXT("货架 03"), TEXT("货架 04"), TEXT("电脑工作区"), TEXT("水冷主机"), TEXT("维修台与储物柜"),
        TEXT("三联控制台"), TEXT("动捕相机 × 16"), TEXT("防护网")};
    return Labels[Index];
}

void FFarmExplore::NextLabView()
{
    if (Camera != EFarmCamera::Free) SetCamera(EFarmCamera::Free);
    struct FView { FVector From, Target; int32 Part; const TCHAR* Name; };
    const FView Views[] = {
        {{378,457,160},{1030,377,91},-1,TEXT("飞行区")},
        {{283,667,109},{310,729,101},7,TEXT("水冷主机")},
        {{176,420,157},{319,522,102},6,TEXT("电脑工作区")},
        {{558,288,180},{1000,680,68},-1,TEXT("水池与黑箱")},
        {{1580,234,159},{620,473,102},-1,TEXT("实验室全景")},
        {{187,482,156},{40,482,115},8,TEXT("维修台")},
        {{1392,370,159},{1660,696,115},9,TEXT("三联控制台")},
        {{1445,766,165},{1450,1260,156},-1,TEXT("窗外")}
    };
    do { LabView = (LabView+1) % UE_ARRAY_COUNT(Views); }
    while (Views[LabView].Part >= 0 && !LabVisible(Views[LabView].Part));
    const auto& View = Views[LabView];
    Eye = View.From;
    Look = (View.Target-Eye).Rotation();
    Velocity = FVector::ZeroVector;
    Farm.ResetViewHistory();
    Observe(0);
    Notice(View.Name);
}

void FFarmExplore::ReadLab()
{
    FString Data;
    int32 Mask = 0;
    if (FFileHelper::LoadFileToString(Data, *(UserRoot / TEXT("LabLayout.txt"))) &&
        LexTryParseString(Mask, *Data) && Mask >= 0 && Mask < 4096) LabHidden = Mask;
}

void FFarmExplore::ToggleLab(int32 Index)
{
    if (Page != EFarmPage::LabEditor || Index < 0 || Index > 12) return;
    int32 Next = Index == 12 ? 0 : LabHidden ^ (1 << Index);
    // The tower has to stand on its desk.
    if (Index == 6 && (Next & 64)) Next |= 128;
    if (Index == 7 && !(Next & 128)) Next &= ~64;
    if (!FFileHelper::SaveStringToFile(FString::FromInt(Next), *(UserRoot / TEXT("LabLayout.txt"))))
        return Notice(TEXT("布局保存失败，请检查磁盘空间"));
    LabHidden = Next;
    if (Lab)
    {
        Lab->Apply(Next);
        Farm.ResetViewHistory();
    }
}