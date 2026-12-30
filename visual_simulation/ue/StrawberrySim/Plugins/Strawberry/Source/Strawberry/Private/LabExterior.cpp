#include "LabBuilder.h"

namespace LabCampus
{
using M = ELabMat;
constexpr double Ground = -2400;
constexpr double Block = 3800;

// Heights relative to the pavement. Wide quads use real depth all the way to the horizon.
void Paving(FLabBuilder& B, double X, double Y, double Z, double W, double H, uint32 Tint)
{
    const FVector A(X-W/2,Y-H/2,Z), U(W,0,0), V(0,H,0);
    B.Quad(A,A+U,A+U+V,A+V,Tint,M::City);
}

void Tree(FLabBuilder& B, double X, double Y, FRandomStream& Seed)
{
    const double R = Seed.FRandRange(125,208);
    const FVector Crown(X,Y,2.33*R);
    B.Rod({X,Y,13},Crown,12,0x54463A,M::City,6);
    constexpr uint32 Color[] = {0x699351,0x588155,0x789448,0x488264,0x80A05A};
    const uint32 Tint = Color[Seed.RandRange(0,4)];
    const double Spin = Seed.FRandRange(0,6);
    auto Leaf = [&](int I, double Z)
    {
        const double Angle = Spin + I*UE_DOUBLE_PI/4;
        const double Radius = R*FMath::Sqrt(1.-Z*Z)*(.96+.13*FMath::Sin(Angle*3+Spin+Z));
        return Crown+FVector(Radius*FMath::Cos(Angle),Radius*FMath::Sin(Angle),Z*R*1.22);
    };
    for (int I=0;I<8;++I)
    {
        double Prev=-.94;
        for (double Next : {-.41,.36,.83,.998})
        {
            B.Quad(Leaf(I,Prev),Leaf(I+1,Prev),Leaf(I+1,Next),Leaf(I,Next),Tint,M::City);
            Prev = Next;
        }
    }
    B.Rod({X+R*.57,Y+R*.28,15},{X+R*.57,Y+R*.28,17},R*.92,0x465E45,M::City,10);
}

void Building(FLabBuilder& B, double W, double D, int Floors, int Style, bool bNear)
{
    constexpr uint32 Cladding[] = {0xE7D9BE,0xD6E1E7,0xC2C1B9,0xAC8A77,0xEAE8DF};
    const double H=Floors*315.;
    B.Box({0,0,H/2},{W,D,H},Cladding[Style],M::Facade);
    B.Box({0,0,H+8},{W+32,D+32,24},0xCFD3D2,M::City);
    B.Box({0,0,H+20},{W-28,D-28,12},0x8E9AA2,M::City);
    B.Box({-W*.23,0,H+162},{468,402,278},0xCFCCC2,M::City);
    if (!bNear) return;
    B.Box({-W*.23,0,H+306},{492,429,19},0xECEDE9,M::City);
    for (int I=0;I<3;++I)
    {
        const double X = W*.06+I*181;
        B.Box({X,0,H+89},{159,171,129},0xB9C2C3,M::City);
        B.Rod({X,0,H+150},{X,0,H+163},62,0x586673,M::City,10);
    }
    // Recessed lobby, canopy and plinth.
    B.Box({0,0,60},{W+16,D+16,112},0x687A85,M::City);
    B.Box({0,-D/2,172},{478,28,323},0x3E5E72,M::City);
    B.Box({0,-D/2-111,335},{571,253,28},0x979FA5,M::City);
    for (double X : {-252.,252.}) B.Box({X,-D/2-212,165},{27,27,330},0xC6CACC,M::City);
    for (double Z=315;Z<H;Z+=Style==3?945:630)
        B.Box({0,0,Z},{W+27,D+27,19},0xB6BFC5,M::City);
    for (double X : {-W/2+37,W/2-37})
        B.Box({X,-D/2,H*.5},{75,47,H},0xCDD0CB,M::City);
}

void Street(FLabBuilder& B, bool bNear, FRandomStream& Seed)
{
    for (double Side : {-1.,1.})
        Paving(B,0,Side*1513,10,3050,23,0xD0CEC1);
    // A sidewalk and a pair of tree strips front the crossing.
    Paving(B,0,-1078,13,323,857,0xD5CBBA);
    Paving(B,0,-1368,12,2960,168,0xC7C8C1);
    Paving(B,0,1114,13,243,776,0xBEB8AF);
    Paving(B,0,1381,12,2960,155,0xC6C4B6);
    for (double S : {-1.,1.})
    {
        Paving(B,0,1900+342*S,1,2840,9,0xDDDBCC);
        Paving(B,1900+342*S,0,1,9,2840,0xDDDBCC);
    }
    for (int I=-4; I<=4; ++I)
    {
        Paving(B,I*290.,1900,1,144,13,0xEBD59C);
        Paving(B,1900,I*290.,1,13,144,0xEBD59C);
    }
    if (!bNear) return;
    for (int I=-5; I<=5; ++I)
    {
        Paving(B,1333,1900+I*62.,2,184,32,0xDADBCD);
        Paving(B,1900+I*62.,1333,2,32,184,0xDADBCD);
    }
    for (double I : {-1200.,-714.,-304.,332.,790.,1230.})
    {
        Tree(B,I,1170,Seed);
        Tree(B,-1295,I,Seed);
        Tree(B,I,-1148,Seed);
    }
    // A few parked cars give the street a scale reference from the eighth floor.
    constexpr uint32 Cars[] = {0x355D84,0xDFDEDB,0xA84D39,0x4A515C,0xE9E9E4};
    for (double X : {-818.,-317.,686.})
    {
        if (Seed.FRand()<.29) continue;
        uint32 Paint = Cars[Seed.RandRange(0,4)];
        Paving(B,X+31,1667,3,445,190,0x3E494B);
        B.Box({X,1642,53},{435,174,79},Paint,M::City,FRotator::ZeroRotator,22);
        B.Box({X-18,1642,105},{293,163,67},0x354756,M::City,FRotator::ZeroRotator,31);
        B.Box({X-26,1642,139},{182,139,8},Paint,M::City);
        B.Box({X+211,1642,66},{12,123,14},0xFAF2BF,M::City);
    }
    for (double X : {-931.,920.})
    {
        B.Rod({X,1465,8},{X,1465,592},6,0x657078,M::City,6);
        B.Rod({X,1465,591},{X,1550,628},5,0x76808A,M::City,6);
        B.Box({X,1584,628},{43,97,17},0xC7CACB,M::City);
    }
}
}

void LabExterior(FLabBuilder& B)
{
    using namespace LabCampus;
    constexpr double D = 52500;
    for (int32 I=0; I<4; ++I)
    {
        B.Transform = FTransform(FRotator(0,90.*I,0));
        B.Quad({-D,D,Ground-4},{D,D,Ground-4},{D,D,D},{-D,D,D},0xffffff,M::Sky);
    }
    B.Transform = FTransform::Identity;
    B.Quad({-D,-D,D},{-D,D,D},{D,D,D},{D,-D,D},0xffffff,M::Sky);
    Paving(B,0,0,Ground,2*D,2*D,0x666D73);
    B.Box({900,400,(Ground-1)/2},{1830,830,-Ground-1},0xC5C3BC,M::Facade);
    FRandomStream Seed(716);
    const FTransform Grid(FRotator(0,-9,0),{900,400,Ground});
    for (int I=-6;I<=6;++I)
        for (int J=-6;J<=6;++J)
        {
            if (I<0 && J<0) continue;
            const int Ring = FMath::Max(FMath::Abs(I),FMath::Abs(J));
            B.Transform = FTransform(FVector(Block*I,Block*J,0))*Grid;
            const int Style = Seed.RandRange(0,4);
            const bool Avenue = FMath::Abs(I-J)<=1 || I==0 || J==0;
            const int Floors = Seed.RandRange(Ring<=1 ? 4 : 6,Ring<=1 ? 8 : Avenue ? 10 : 14);
            const double W=210.*Seed.RandRange(8,11), H=210.*Seed.RandRange(5,8);
            if (Ring<=3)
            {
                B.Box({0,0,4},{3040,3040,8},0x80985F,M::City);
                Street(B,Ring<=1,Seed);
                Paving(B,0,0,9,W+239,H+271,0xBDBBAF);
                Paving(B,141,69,10,W+411,H+272,0x5A6764);
            }
            if (Ring>0) Building(B,W,H,Floors,Style,Ring<=2);
        }
}
