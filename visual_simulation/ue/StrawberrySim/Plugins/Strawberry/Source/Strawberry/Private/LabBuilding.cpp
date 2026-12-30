// EN: observer geometry, in UE centimetres. X runs away from the workstations.
#include "LabBuilder.h"
#include "LabPlan.h"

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
        B.Box({X,5,88},{130,34,3},0xBDBBB4,M::Paint,FRotator::ZeroRotator,.45);
        B.Box({X,5,90},{119,5,1.1},0x676967,M::Metal);
        for (double Edge : {-56.,20.,26.,56.})
            B.Box({X+Edge,6.2,167},{1.05,1.6,144},0x555357,M::Rubber);
        for (double J : {-60.,60.}) B.Box({X+J,11,167},{6,10,158},0x343437,M::Metal);
        for (double J : {92.,242.}) B.Box({X,11,J},{116,10,7},0x343437,M::Metal);
        B.Box({X+23,11,167},{4,9,145},0x363536,M::Metal);
        B.Box({X+25,5,144},{2,4,16},0x141619,M::Metal);
        B.Box({X,12,167},{115,.45,146},0xA7C6DC,M::Glass);
    }
    Pier(Length);
    B.Box({Length/2,-.7,4},{Length,1.4,8},Trim);
}

// The last span of each surface ends on the diagonal, including the lowered soffit.
void Deck(FLabBuilder& B, double From, double To, double Z, uint32 Color, M Material, bool Up)
{
    for (double Y=From; Y<To;)
    {
        const double Next = Y<LabPlan::End ? FMath::Min(To,LabPlan::End) : To;
        const FVector A(0,Y,Z), P(LabPlan::LimitX(Y),Y,Z), Q(LabPlan::LimitX(Next),Next,Z), R(0,Next,Z);
        if (Up) B.Quad(A,P,Q,R,Color,Material);
        else B.Quad(R,Q,P,A,Color,Material);
        Y = Next;
    }
}

void Mats(FLabBuilder& B)
{
    // The two exposed edges have actual tabs, including the 2 cm vertical cut.
    constexpr uint32 Foam = 0xE2C16F;
    B.Quad({352,0,2},{1448,0,2},{1448,800,2},{352,800,2},Foam,M::Foam);
    const FVector2D Edge[] = {
        {1.2,0},{1.2,2.26},{.97,2.51},{-.94,2.06},{-1.2,2.37},
        {-1.2,7.63},{-.94,7.94},{.97,7.49},{1.2,7.74},{1.2,10}
    };
    for (double Side : {-1.,1.})
    {
        const double X = 900+Side*550;
        const double Back = X-Side*2;
        for (int Tooth=0;Tooth<80;++Tooth)
        {
            auto Point = [=](FVector2D V)
            {
                return FVector(X+Side*V.X,400+Side*(Tooth*10+V.Y-400),2);
            };
            // Join the undercuts to the flat field without overlapping the tabs.
            constexpr double Inner[] = {0,1.2,1.4,1.55,2.,8.,8.45,8.6,8.8,10.};
            for (int J=0;J+1<int(UE_ARRAY_COUNT(Edge));++J)
            {
                const FVector P = Point(Edge[J]), Q = Point(Edge[J+1]);
                const FVector L(Back,400+Side*(Tooth*10+Inner[J]-400),2);
                const FVector R(Back,400+Side*(Tooth*10+Inner[J+1]-400),2);
                B.Quad(P,Q,R,L,Foam,M::Foam);
                B.Quad(Q,P,P-FVector(0,0,2),Q-FVector(0,0,2),Foam,M::Foam);
            }
        }
    }
}

void Ceiling(FLabBuilder& B)
{
    Deck(B,0,800,290,0xECEBE7,M::Ceiling,false);
    for (double Y : {64.,736.})
    {
        Deck(B,Y-64,Y+64,282,0xE9E7E1,M::Ceiling,false);
        const double Edge = Y<400 ? 128 : 672, L = LabPlan::LimitX(Edge);
        B.Box({L/2,Edge,286},{L,1.3,8},0xBAB9B1);
        B.Box({L/2,Edge+(Y<400?2:-2),289},{L,3,2},0x706E6A,M::Metal);
        B.Box({L/2,Edge,282.3},{L,2,.7},0xE1DFD9,M::Metal);
        for (double X=72; X+48<LabPlan::LimitX(Y+10); X+=240)
        {
            B.Box({X,Y,281.7},{94,16,.7},0xC1C0BC,M::Metal);
            B.Box({X,Y,281.3},{92,14,.2},0x323235);
            for (int I=-3;I<=3;++I) B.Box({X,Y+I*1.8,280.99},{91,.44,.56},0xC7C6C2,M::Metal);
            for (double U : {-27.,0.,27.}) B.Box({X+U,Y,281.02},{.42,14,.44},0x979795,M::Metal);
            if (X+89 > LabPlan::LimitX(Y+7)) continue;
            B.Rod({X+82,Y,281.4},{X+82,Y,282},5.1,0xD1CCC2,M::Metal,24);
            B.Rod({X+82,Y,281.25},{X+82,Y,281.4},3.65,0xFFF1DB,M::Glow,24);
        }
    }
    for (double X=120;X<1800;X+=300)
    {
        B.Box({X,400,289},{21,536,2},0x8E8C89,M::Metal);
        B.Box({X,400,287.92},{18,533,.18},0x6A6867);
        for (int J=0;J<5;++J)
            B.Box({X,188.+J*106,287.66},{17,105,.52},0xFFF6EC,M::Glow);
        // Flanged smoke sensors with vent slots, plus small pendant sprinkler heads.
        const FVector P(X+65,351,290);
        B.Rod(P,P-FVector(0,0,1),6.7,0xC5C5C0,M::Paint,24);
        B.Rod(P-FVector(0,0,1),P-FVector(0,0,3),5.6,0xEEEEEB,M::Paint,24);
        B.Rod(P-FVector(0,0,3),P-FVector(0,0,4),4.8,0x83837D,M::Paint,24);
        B.Rod(P-FVector(0,0,4),P-FVector(0,0,4.8),4.6,Enamel,M::Paint,24);
        for (int J=0;J<14;++J)
            B.Box(P+FRotator(0,J*360./14,0).RotateVector({4.8,0,-3.45}),
                  {.36,.55,1.13},Enamel,M::Paint,FRotator(0,J*360./14,0));
        for (double Y : {214.,602.})
        {
            B.Rod({X-67,Y,290},{X-67,Y,289.4},3.7,Enamel,M::Metal);
            B.Rod({X-67,Y,289.4},{X-67,Y,285.8},1,0xACA69A,M::Metal);
            B.Rod({X-67,Y,285.8},{X-67,Y,285.5},1.85,Trim,M::Metal);
        }
    }
}
}

void LabBuilding(FLabBuilder& B)
{
    using namespace LabArchitecture;
    Deck(B,0,800,0,0xBFBFC2,M::Tile,true);
    Mats(B);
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
    WindowWall(B,LabPlan::Side,{263,462,662,862,1062,1262,1462});
    B.Transform = FTransform(FRotator(0,-90,0),{1800,LabPlan::End,0});
    WindowWall(B,LabPlan::End,{LabPlan::End-475,LabPlan::End-308});
    B.Transform = LabPlan::ConsoleWall();
    WindowWall(B,LabPlan::Cut*UE_DOUBLE_SQRT_2,{});
    B.Transform = FTransform::Identity;
    Ceiling(B);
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
