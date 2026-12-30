// Lab fixtures. Dimensions in centimetres, including the 2 cm mat under each item.
#include "LabBuilder.h"

namespace LabEquipment
{
using M = ELabMat;
constexpr uint32 Chrome = 0xc9cdd0, Dark = 0x24242a, Black = 0x121319, Pvc = 0xf1efea;
constexpr uint32 Canary = 0xffbd0f;

// Long and short sides share a profile. The liner bows out between its top sleeve and the floor.
static void Liner(FLabBuilder& B, FVector Origin, FVector Along, FVector Out, double Half)
{
    const FVector Profile[] = {Origin, Origin + Out*5 + FVector(0,0,6), Origin + Out*7 + FVector(0,0,19),
        Origin + Out*6 + FVector(0,0,46), Origin + Out*3 + FVector(0,0,65), Origin + FVector(0,0,82)};
    const FVector Tangent = Along*Half;
    for (int32 I=0; I<5; ++I)
    {
        const FVector L = Tangent + Along*((Profile[I]-Origin).Dot(Out));
        const FVector H = Tangent + Along*((Profile[I+1]-Origin).Dot(Out));
        B.Quad(Profile[I]-L, Profile[I]+L, Profile[I+1]+H, Profile[I+1]-H, 0x1b469e);
        const FVector P = Profile[I]-Out*.5;
        const FVector Q = Profile[I+1]-Out*.5;
        B.Quad(P-L, Q-H, Q+H, P+L, 0x5697c3);
        // The pale seams of the printed liner continue below the waterline.
        const FVector Offset = Out*.12;
        for (double D=-Half+2; D<Half; D+=4)
        {
            const FVector T = Along*D-Offset;
            B.Quad(P+T, Q+T, Q+T+Along*.34, P+T+Along*.34, 0xbfe3ee);
        }
        const double Height = Q.Z-P.Z;
        for (double D=0; D<Height-.3; D+=4)
        {
            const FVector A = P+(Q-P)*(D/Height)-Offset;
            const FVector V = (Q-P)*(.3/Height);
            B.Quad(A-Tangent, A-Tangent+V, A+Tangent+V, A+Tangent, 0xbfe3ee);
        }
    }
    const FVector Rail = Profile[5];
    B.Rod(Rail-Tangent, Rail+Tangent, 3.6, 0x204998, M::Paint, 20);
    const int32 Count = Half > 150 ? 4 : 2;
    for (int32 I=1; I<Count; ++I)
    {
        const FVector Top = Rail + Tangent*(2.0*I/Count-1);
        const FVector Knee = Top + Out*8 - FVector(0,0,24);
        for (double Extension : {10., 27.})
        {
            const FVector Foot = Top+Out*Extension-FVector(0,0,82);
            B.Rod(Knee, Foot, 1.14, Pvc);
            B.Rod(Foot-FVector(0,0,1), Foot+FVector(0,0,1), 3, 0xd6d7d5);
        }
        B.Rod(Top, Knee, 1.48, Pvc);
        B.Rod(Top-Along*6, Top+Along*6, 3.82, Pvc);
        B.Rod(Top-Out*2, Top+Out*3, 2.1, 0xe3e3da);
    }
}

static void Carton(FLabBuilder& B, double X, double Bottom, double Width, double Height)
{
    const double Z = Bottom+Height*.5;
    B.Box({X,70,Z},{Width,45,Height},0xbe905f,M::Paint,{},.55);
    B.Box({X,70,Z},{5.4,45.2,Height+.18},0xd6a673);
    B.Box({X,92.62,Z-.8},{Width-.6,.18,4.6},0xc39764);
    B.Box({X-Width*.26,92.82,Z+Height*.22},{13,.12,7.2},0xece2d0);
    for (int32 I=0; I<13; ++I)
        B.Box({X-Width*.26-5+I*.78,92.94,Z+Height*.22},{I%3==0?.44:.2,.12,4.8},Dark);
}

static void Instrument(FLabBuilder& B, double X, double Bottom, double Width)
{
    B.Box({X,73,Bottom+7},{Width,32,14},0x565963,M::Paint,{},1.2);
    B.Box({X,89,Bottom+7},{Width-3,.3,9},Dark);
    B.Box({X-Width*.18,89.3,Bottom+7},{Width*.32,.45,6},0x142835);
    for (double Shift : {.12,.28})
        B.Rod({X+Width*Shift,89,Bottom+7},{X+Width*Shift,91,Bottom+7},1.7,Chrome,M::Metal);
    B.Box({X,73,Bottom+14.7},{Width*.48,6,1.4},Black);
}
}

void LabPool(FLabBuilder& B)
{
    using namespace LabEquipment;
    // Keep the blue ground cloth and all braces inside the removable pool group.
    B.Box({1125,632.5,2.18},{450,245,.36},0x2355a2);
    B.Box({1125,632.5,3},{390,185,1},0x6aaabb);
    for (int32 I=-1; I<=1; I+=2)
    {
        const double S = I;
        Liner(B,{1125,632.5+S*92.5,3.4},{-S,0,0},{0,S,0},195);
        Liner(B,{1125+S*195,632.5,3.4},{0,S,0},{S,0,0},92.5);
        for (double T : {-1.,1.})
        {
            const FVector Corner(1125+S*195,632.5+T*92.5,85.4);
            B.Rod(Corner-FVector(10*S,0,0),Corner+FVector(10*S,0,0),3.98,Pvc);
            B.Rod(Corner-FVector(0,10*T,0),Corner+FVector(0,10*T,0),3.98,Pvc);
            const FVector Foot = Corner+FVector(9*S,9*T,-82);
            B.Rod(Corner+FVector(7*S,7*T,0),Foot,1.45,Pvc);
            B.Rod(Corner+FVector(10*S,0,0),Corner+FVector(0,10*T,0),3.6,Pvc);
            B.Rod(Foot-FVector(0,0,1),Foot+FVector(0,0,2),3,0xdbdcd6);
        }
    }
    // White safety markings and inspection badges on the aisle side.
    for (double X : {1090.,1018.,1038.})
    {
        B.Ring({X,535.5,66},{0,-1,0},4.5,.43,0xe3f1fd);
        B.Rod({X-3,535.5,63},{X+3,535.5,69},.4,0xe3f1fd);
    }
    for (int32 I=0; I<7; ++I)
        B.Box({1108,535-I*.4,69-I*1.7},{I==6?11.:20.,.12,.57},0xbcd6ed);
    // Printed mark follows the face of the upper blue panel.
    auto Stripe = [&B](double X0, double Z0, double X1, double Z1)
    {
        const auto OnWall = [](double U, double V)
        {
            return FVector(1191.-U, 534.+(61.+V-49.4)*(3./19.)-.12, 61.+V);
        };
        const FVector2D Side = FVector2D(Z0-Z1,X1-X0).GetSafeNormal()*.66;
        B.Quad(OnWall(X0-Side.X,Z0-Side.Y), OnWall(X0+Side.X,Z0+Side.Y),
               OnWall(X1+Side.X,Z1+Side.Y), OnWall(X1-Side.X,Z1-Side.Y), 0xe9f5ff);
    };
    Stripe(0,0,0,7);
    Stripe(3,0,3,7); Stripe(3,7,8,0); Stripe(8,0,8,7);
    Stripe(10,7,16,7); Stripe(13,7,13,0);
    Stripe(18,0,18,7); Stripe(18,7,23,7); Stripe(18,3.5,22,3.5); Stripe(18,0,23,0);
    Stripe(25,0,30,7); Stripe(25,7,30,0);
    // Blue tiled floor under a single translucent sheet, without overlapping back faces.
    for (double X=933; X<1320; X+=4)
        B.Quad({X,540,3.56},{X+.32,540,3.56},{X+.32,725,3.56},{X,725,3.56},0xb0dce4);
    for (double Y=542; Y<725; Y+=4)
        B.Quad({930,Y,3.57},{1320,Y,3.57},{1320,Y+.32,3.57},{930,Y+.32,3.57},0xb0dce4);
    B.Quad({925,535,56},{1325,535,56},{1325,730,56},{925,730,56},0x66badc,M::Water);
}

void LabCase(FLabBuilder& B)
{
    using namespace LabEquipment;
    B.Box({782.5,720,38},{133,76,56},0x232324,M::Rubber,{},1);
    B.Box({782.5,720,71},{133,76,9.5},Dark,M::Rubber,{},1);
    for (double X : {716.,849.})
    {
        for (double Y : {682.,758.})
        {
            B.Box({X,Y,43},{2,2,66},Chrome,M::Metal,{},.45);
            for (double Z : {11.,64.,68.,75.})
                B.Box({X,Y,Z},{4,4,4},0xa7a5a4,M::Metal,{},1);
            B.Box({X,Y,66},{3.3,3.3,13},0x77787e,M::Metal,{},.45);
            const double WheelX = X<780?X+6:X-6, WheelY = Y<720?Y+6:Y-6;
            B.Box({WheelX,WheelY,9},{6,7,4},Chrome,M::Metal);
            B.Rod({WheelX,WheelY-1.8,5.6},{WheelX,WheelY+1.8,5.6},3.6,Black,M::Rubber,20);
            B.Rod({WheelX,WheelY-2,5.6},{WheelX,WheelY+2,5.6},1.9,Chrome,M::Metal);
        }
        for (double Z : {11.,64.,68.,75.})
            B.Box({X,720,Z},{1.5,76,2.5},Chrome,M::Metal);
        const double S = X<780?-1.:1.;
        for (double Y : {697.,743.})
        {
            B.Box({X+S*.42,Y,53},{.7,16,10},Chrome,M::Metal,{},.3);
            B.Box({X+S*.86,Y,53},{.33,13,7.5},0x454649);
            B.Rod({X+S*1.4,Y-6,52},{X+S*1.4,Y+6,52},1,Chrome,M::Metal);
        }
    }
    for (double Y : {682.,758.})
    {
        for (double Z : {11.,64.,68.,75.})
            B.Box({782.5,Y,Z},{133,1.5,2.5},Chrome,M::Metal);
        for (double X : {728.,837.})
        {
            B.Box({X,Y,65},{9,2,12},Chrome,M::Metal,{},.75);
            B.Box({X,Y,65},{6,2.3,9},0x545558);
            B.Box({X,Y,65},{4,3,4},Chrome,M::Metal,{},.4);
        }
    }
    B.Box({782.5,720,75.85},{21,13,.3},Chrome,M::Metal);
    B.Box({782.5,720,76.1},{18,10,.3},0x68686b);
    B.Box({782.5,720,76.4},{14,3,.45},Chrome,M::Metal);
}

void LabShelf(FLabBuilder& B, int32 Index)
{
    using namespace LabEquipment;
    const double Center = 580 + 190.*Index;
    // Punched steel posts, alternating side braces and folded tray lips.
    for (double X : {Center-86,Center+86})
    {
        for (double Y : {43.,97.})
        {
            B.Box({X,Y,102},{7,5,200},Dark,M::Paint,{},.45);
            B.Box({X,Y,2.7},{8,6,1.4},Black,M::Rubber);
            for (double Z=7; Z<201; Z+=6)
            {
                for (double Column : {X-1.7,X+1.7})
                {
                    const double Face = Y+2.54;
                    B.Quad({Column-.45,Face,Z-1},{Column-.45,Face,Z+1},
                        {Column+.45,Face,Z+1},{Column+.45,Face,Z-1},0x090a0d);
                }
            }
        }
        for (int32 I=0; I<3; ++I)
        {
            const double Z = 14 + 57.*I;
            const FVector Span(0,I%2 ? -54.:54.,57);
            B.Box({X,70,Z+28.5},{Span.Size(),3,4},Dark,M::Paint,Span.Rotation());
        }
        B.Box({X,70,89},{3,54,3},Dark);
    }
    const double Top = Index==0?193.:181.;
    for (double Z : {18.,88.,136.,Top})
    {
        B.Box({Center,70,Z-1},{166,58,2},0xffcf42,M::Paint,{},.32);
        for (double Y : {43.,97.})
        {
            B.Box({Center,Y,Z-2.5},{166,4,5},Canary,M::Paint,{},.34);
            B.Box({Center,Y,Z-4.75},{166,4.3,.55},0xef9a09);
            for (double S : {-1.,1.})
            {
                const double X = Center+S*83.5;
                B.Box({X,Y+2.9,Z-5.4},{4.7,1.1,10.8},Canary,M::Paint,{},.21);
                for (double Bolt : {Z-2.5,Z-8.5})
                    B.Rod({X,Y+3.4,Bolt},{X,Y+3.7,Bolt},.66,0x79502a,M::Metal,6);
            }
        }
    }
    switch (Index)
    {
    case 0:
        // An open bay with a small diffuser, stand and flat stock.
        B.Rod({Center-49,73,18},{Center-49,73,30},9.5,Pvc,M::Paint,28);
        B.Rod({Center-49,73,30},{Center-49,73,35},7.1,0xe7e4de,M::Paint,28);
        B.Rod({Center-49,73,35},{Center-49,73,38},4.8,Pvc,M::Paint,28);
        for (double S : {-1.,1.})
            B.Rod({Center+20*S,74,88},{Center,74,94},.46,Black);
        B.Box({Center+20,70,136.8},{61,41,1.6},0xe8e5db);
        B.Box({Center+20,70,137.8},{61,41,.4},0xfffbf2);
        break;
    case 1:
        // Cable reel, benchtop supply and stacked foam instrument cases.
        for (double Y : {64.,80.})
        {
            B.Rod({Center-19,Y,37},{Center-19,Y+1.5,37},15.5,Canary,M::Paint,32);
            for (double Sign : {-1.,1.})
                B.Rod({Center-19+Sign*16,Y-2,19},{Center-19,Y-2,40},1,Black);
        }
        B.Rod({Center-19,65,37},{Center-19,80,37},13,Black,M::Rubber,24);
        B.Rod({Center-19,81,37},{Center-19,83,37},5,0xd7900b);
        B.Rod({Center-29,72,54},{Center-9,72,54},1.4,Dark,M::Rubber);
        for (double Y : {67.,77.})
            B.Rod({Center-19,Y,48},{Center-19,Y,54},.65,Dark);
        Instrument(B,Center+44,18,37);
        for (int32 I=0; I<4; ++I)
        {
            const double Z = I==3 ? 143. : 95.+I*14.;
            B.Box({Center-42,69,Z},{66,48,14},Dark,M::Rubber,{},1);
            B.Box({Center-42,69,Z+3.5},{66.3,48.4,.65},Black);
            for (double X : {Center-60,Center-24})
                B.Box({X,93.6,Z+3.5},{4,1.6,4},0x444549,M::Metal);
        }
        B.Box({Center+19,70,89.6},{47,33,3.2},Chrome,M::Metal,{},.4);
        break;
    case 2:
        Carton(B,Center+33,18,68,53);
        B.Box({Center-44,68,30},{49,40,24},0x717577,M::Paint,{},1.2);
        B.Box({Center-44,68,42},{51,42,3},0x94999a);
        B.Box({Center-44,89,39},{14,1,5},Dark);
        Instrument(B,Center-45,88,40);
        for (int32 I=0; I<3; ++I)
        {
            const double Z = 94.+I*12.;
            B.Box({Center+46,67,Z},{39,38,12},0x2a2424);
            B.Box({Center+61,86.2,Z},{8,.4,11.8},0xe46821);
            B.Box({Center+37,86.3,Z},{11,.4,3.5},Pvc);
        }
        break;
    default:
        Carton(B,Center-34,18,66,40);
        B.Box({Center+46,66,39},{41,43,42},0x27303e,M::Rubber,{},1.6);
        for (double X : {Center+27,Center+65})
            B.Box({X,87.5,39},{1.1,1.2,40},Chrome,M::Metal);
        B.Box({Center-34,69,93.5},{57,43,11},0xeeeeeb);
        B.Box({Center-34,69,100.5},{53,43,3},0x293b57);
        Instrument(B,Center+40,88,41);
        break;
    }
}

void LabCamera(FLabBuilder& B)
{
    using namespace LabEquipment;
    // Rail clamp, geared pan head, locking handle and a short dressed cable loop.
    B.Box({0,0,-2},{6,6,4},Black,M::Paint,{},.48);
    B.Rod({0,0,0},{0,0,-7.8},1.72,Dark,M::Metal);
    B.Rod({0,-3,-5},{0,3,-5},2.12,Dark);
    B.Rod({0,3,-5},{0,3.15,-5},1.2,0xb99d5f,M::Metal);
    B.Rod({0,-3,-5},{-7,-8,-9},.45,Black);
    B.Rod({-7,-8,-9},{-11,-10.8,-11.3},.98,Dark,M::Rubber);
    B.Box({0,0,-8},{6,6,2},Dark);
    for (double X : {-4.,-3.3})
        B.Ring({X,7,-6},{1,0,0},3.8,.33,Black,M::Rubber,20);
    B.Rod({-4,6,-3},{0,2,-1},.3,Black);
    B.Rod({-4,7,-9.8},{-5,3,-14},.3,Black);

    // Four standoffs between the rear enclosure and the IR emitter plate.
    B.Box({-3.5,0,-15},{3.5,12,12},Dark,M::Paint,{},.7);
    B.Box({-5.3,0,-15},{.5,10,10},Black,M::Rubber);
    B.Box({4.2,0,-15},{1,9,9},Dark,M::Paint,{},.42);
    for (double Y : {-5.2,5.2})
        for (double Z : {-20.2,-9.8})
        {
            B.Rod({-2,Y,Z},{4.15,Y,Z},.47,Chrome,M::Metal,8);
            B.Rod({3.7,0,-15},{3.7,Y,Z},1.27,Dark);
            B.Rod({3.7,Y,Z},{4.72,Y,Z},1.1,Dark);
        }
    B.Rod({-2,0,-15},{4,0,-15},2.3,Black);
    B.Rod({4,0,-15},{4.95,0,-15},4.28,0x111115,M::Rubber,24);
    B.Rod({4.95,0,-15},{5.17,0,-15},2.4,0x262530,M::Metal,20);
    B.Rod({5.17,0,-15},{5.42,0,-15},1.93,0x141826,M::Metal,20);
    B.Ring({5.43,0,-15},{1,0,0},1.76,.13,0x775d40,M::Metal,20);
    B.Rod({5.41,.6,-14.4},{5.46,.6,-14.4},.34,0x8f97a7,M::Metal,8);
    for (int32 I=0; I<16; ++I)
    {
        const double Angle=I*UE_DOUBLE_PI/8.;
        B.Box({5.,3.41*FMath::Cos(Angle),-15+3.41*FMath::Sin(Angle)},
              {.17,.63,.63},0xffedd7,M::Paint,FRotator(0,0,-22.5*I));
    }
    B.Box({4.2,0,-20.45},{1.8,4,2.2},Dark,M::Paint,{},.22);
    B.Box({5.12,0,-20.45},{.1,3.4,1.6},Black);
    for (double Y : {-1.,0.,1.})
        B.Box({5.2,Y,-20.45},{.06,.6,1.1},0x8b8078);
}
