// EN: observer geometry, in UE centimetres. X runs away from the workstations.
#include "LabBuilder.h"

void LabCamera(FLabBuilder& B);

namespace LabArchitecture
{
using M = ELabMat;
constexpr uint32 Wall = 0xE9E5DF, Trim = 0x565452, Enamel = 0xEEEFEF;

void Door(FLabBuilder& B, double X)
{
    B.Box({X,0,111},{121,20,222},Trim);
    B.Box({X,10,107},{108,3,214},0xAC804C,M::Wood);
    B.Box({X-28,12,137},{17,2,117},0x46484A);
    B.Box({X-28,13,137},{14,.5,113},0x263446);
    B.Box({X+41,12,103},{6,3,24},0x9D978D,M::Metal);
    B.Rod({X+41,12,108},{X+41,19,108},1.5,Trim,M::Metal);
    B.Rod({X+41,19,108},{X+29,19,108},1.4,0xC9C8C4,M::Metal);
    B.Box({X+85,5,27},{37,26,54},0xBD2027,M::Paint,FRotator::ZeroRotator,1.4);
    for (double I : {-8.,8.})
    {
        B.Rod({X+85+I,17,7},{X+85+I,17,40},6,0xDB2736);
        B.Box({X+85+I,17,44},{10,5,5},0x292933);
        B.Box({X+85+I,23,25},{6,1,10},0xF3DDD1);
    }
}

void WindowWall(FLabBuilder& B, double Length, const TArray<double>& Centers)
{
    // Local +Y looks outwards. Leave real openings, reveals and inner sills.
    double Last = 0;
    auto Pier = [&](double End)
    {
        B.Box({(Last+End)/2,10,145},{End-Last,20,290},Wall);
    };
    for (double X : Centers)
    {
        Pier(X-63);
        Last = X+63;
        B.Box({X,10,44},{126,20,88},Wall);
        B.Box({X,10,268},{126,20,44},Wall);
        B.Box({X,5,88},{130,34,3},0xBFBDB4);
        for (double J : {-60.,60.}) B.Box({X+J,11,167},{6,10,158},0x343437,M::Metal);
        for (double J : {92.,242.}) B.Box({X,11,J},{116,10,7},0x343437,M::Metal);
        B.Box({X+23,11,167},{4,9,145},0x363536,M::Metal);
        B.Box({X+25,5,144},{2,4,16},0x141619,M::Metal);
        B.Box({X,12,167},{115,.45,146},0xA7C6DC,M::Glass);
    }
    Pier(Length);
    B.Box({Length/2,-.7,4},{Length,1.4,8},Trim);
}

// Generic skyline rather than a survey of the neighbourhood. Ground lies 24 m below the floor.
void City(FLabBuilder& B)
{

    FRandomStream Random(716);
    for (int32 I=0; I<16; ++I)
    {
        const double X = I*1950.-14200, Y = Random.FRandRange(5400,9600);
        const double H = 310*Random.RandRange(6,13), Top = H-2400;
        B.Box({X,Y,H/2-2400},{1610,1460,H},I%2 ? 0xBBC6CF : 0xD8D3C4,M::Screen);
        B.Box({X,Y,Top+90},{710,580,185},0xBBC2CE,M::Screen);
        for (double Z = Top-199; Z>-2200; Z-=310)
        {
            for (int J=-3; J<=3; ++J)
            {
                B.Box({X+J*211,Y-733,Z},{135,9,147},J%2 ? 0x617F9A : 0x7995AD,M::Screen);
                B.Box({X+J*211,Y-739,Z},{6,6,147},0xA3B1BF,M::Screen);
                B.Box({X+J*211,Y-739,Z+34},{135,6,5},0xA3B1BF,M::Screen);
            }
            for (double Side : {-810.,810.})
                B.Box({X+Side,Y,Z},{12,1460,274},0x9BA9B4,M::Screen);
            B.Box({X,Y-729,Z-99},{1620,35,32},0xC0C9D3,M::Screen);
        }
    }
}
}

void LabBuilding(FLabBuilder& B)
{
    using namespace LabArchitecture;
    B.Box({900,400,-4},{1800,800,8},0xB6B6BC,M::Tile);
    B.Box({900,400,1},{1100,799,2},0xE2C16F,M::Foam);
    // Tape and the square marks at the ends of the alignment line.
    B.Box({900,181,2.04},{1100,.93,.05},0x292C32,M::Rubber);
    for (double X : {364.,903.,1436.})
    {
        B.Box({X,181,2.1},{18,18,.06},Enamel);
        for (int32 I=0; I<8; ++I)
            for (int32 J=0; J<8; ++J)
                if (!I || I==7 || !J || J==7 || (0x76A5 & (1<<((I*3+J*7)%16))))
                    B.Box({X+2*I-7,174.+2*J,2.16},{2,2,.05},0x202225);
    }
    B.Box({-10,400,145},{20,800,290},Wall);
    B.Box({900,-10,145},{1800,20,290},Wall);
    B.Box({900,.6,4},{1800,1.2,8},Trim);
    B.Box({.6,400,4},{1.2,800,8},Trim);
    Door(B,208);
    Door(B,1650);
    B.Transform = FTransform(FRotator::ZeroRotator,{0,800,0});
    WindowWall(B,1800,{263,462,662,862,1062,1262,1462});
    B.Transform = FTransform(FRotator(0,-90,0),{1800,800,0});
    WindowWall(B,800,{310,481});
    B.Transform = FTransform::Identity;
    // Suspended ceiling, metal service rails, diffusers and return-air grilles.
    B.Box({900,400,295},{1800,800,10},0xEBEBE8);
    for (double Y : {64.,736.})
    {
        B.Box({900,Y,286},{1800,128,8},0xE3E2DE);
        B.Box({900,Y<400?130.:670.,287},{1800,4,6},0xA09F99,M::Metal);
        for (double X=72;X<1800;X+=240)
        {
            B.Box({X,Y,281.2},{92,15,1.7},Enamel);
            B.Box({X,Y,280.3},{89,13,.25},0x39393D);
            for (int I=-3;I<=3;++I) B.Box({X,Y+I*1.8,280.05},{89,.34,.5},0xA8ABAD,M::Metal);
            B.Rod({X+82,Y,279},{X+82,Y,282},4.4,Enamel);
            B.Rod({X+82,Y,278.9},{X+82,Y,279},3.7,0xfff4dc,M::Glow);
        }
    }
    for (double X=120;X<1800;X+=300)
    {
        B.Box({X,400,288.9},{20,536,2},0x9A9690,M::Metal);
        for (int J=0;J<5;++J)
            B.Box({X,188.+J*106,287.7},{17,105,.65},0xfff6ec,M::Glow);
        B.Rod({X+65,351,286},{X+65,351,290},7.5,Enamel);
        B.Rod({X+65,351,285.8},{X+65,351,286},5.2,0xBEBBB3);
        for (double U : {75.,150.,225.}) B.Box({X+U,400,289.87},{.16,534,.18},0xc7c6c3);
    }
}

void LabExterior(FLabBuilder& B)
{
    constexpr double D = 18000;
    for (int32 I=0; I<4; ++I)
    {
        B.Transform = FTransform(FRotator(0,90.*I,0));
        B.Quad({-D,D,-D},{D,D,-D},{D,D,D},{-D,D,D},0xffffff,ELabMat::Sky);
    }
    B.Transform = FTransform::Identity;
    B.Quad({-D,-D,D},{-D,D,D},{D,D,D},{D,-D,D},0xffffff,ELabMat::Sky);
    B.Quad({-D,-D,-D},{D,-D,-D},{D,D,-D},{-D,D,-D},0xffffff,ELabMat::Sky);
    LabArchitecture::City(B);
    B.Transform = FTransform(FRotator(0,-90,0),{1800,1300,0});
    LabArchitecture::City(B);
}

void LabCaptureRig(FLabBuilder& B)
{
    using namespace LabArchitecture;
    auto Unit = [&](FVector Anchor)
    {
        const FRotator Facing = (FVector(915,367,92)-Anchor).Rotation();
        B.Transform = FTransform(Facing,Anchor);
        LabCamera(B);
        B.Transform = FTransform::Identity;
    };
    for (double Y : {31.,769.})
    {
        B.Box({909,Y,254},{1084,4,4},0xBBBBB6,M::Metal);
        for (double X=394;X<1450;X+=203)
        {
            B.Rod({X,Y,254},{X,Y,282},1.3,Enamel,M::Metal);
            Unit({X,Y,258});
        }
    }
    for (double X : {370.,1450.})
    {
        B.Box({X,400,254},{4,740,4},0xCACBCD,M::Metal);
        for (double Y : {240.,560.})
        {
            B.Rod({X,Y,254},{X,Y,290},1.3,Enamel,M::Metal);
            Unit({X,Y,258});
        }
    }
}

void LabNets(FLabBuilder& B)
{
    using namespace LabArchitecture;
    for (double Y : {28.,772.})
    {
        const uint32 Color = 0xE1DBD0;
        B.Quad({370,Y,2},{1450,Y,2},{1450,Y,249},{370,Y,249},Color,M::Net);
        for (double H : {4.,249.}) B.Rod({370,Y,H},{1450,Y,H},.8,Color);
        for (double X=379;X<=1450;X+=20) B.Ring({X,Y,251},{1,0,0},3.4,.28,Color,M::Paint,8);
    }
    for (int I=0; I<12; ++I)
    {
        const double X=1450.+(I%2)*9, Y=29.+I*6;
        B.Quad({X,Y,2},{X+(I%2?-9.:9.),Y+6,2},{X+(I%2?-9.:9.),Y+6,252},{X,Y,252},0xE8E3DC,M::Net);
    }
}