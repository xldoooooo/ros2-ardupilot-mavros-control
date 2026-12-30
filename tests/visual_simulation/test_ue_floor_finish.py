"""Exercise the shipping floor shader in UE centimetres, without launching UE."""

import pytest

from tests.visual_simulation.test_ue_surface_detail import SHADERS, check_shader


@pytest.mark.parametrize("east,mid,pitch,half", [(36, 3.4, 1.7, .5), (46, 3.2, 1.6, .45)])
def test_epoxy_wash_follows_the_aisle_and_door(tmp_path, east, mid, pitch, half):
    shader = (SHADERS / "Floor.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        float4 floorAt(float x, float y, float finish, bool room, bool regular, float Coat = 0., float mu = 1.) {{
            float3 ToEye = float3(sqrt(1. - mu*mu), 0, mu);
            float3 FloorRoom = room ? float3(-2, {east}, {mid}) : 0.;
            float3 FloorRows = float3(2, {east} - 4, 0);
            float3 FloorGrid = regular ? float3({pitch}, {half}, 2) : 0.;
            float3 WorldCm = float3(x * 100, y * 100, -.03);
            float3 Albedo = float3(.24,.26,.27), Relief = float3(.5,finish,0);
            {shader}
            return float4(Albedo, finish);
        }}
        float main() : SV_Target {{
            // First interior lane north of the reference origin in ENU.
            float4 aisle = floorAt(6,-{pitch},.54,true,true);
            float4 plain = floorAt(6,-{pitch},.54,true,false);
            float y = -({pitch}+{half});
            float4 post = floorAt(6,y,.54,true,true);
            float4 base = floorAt(6,y,.54,true,false);
            float4 door = floorAt(-1.9,-{mid},.54,true,false);
            // Check continuity across a slab joint with the same underlying grain.
            float4 west = floorAt(6.39999,0,.54,true,true);
            float4 east = floorAt(6.40001,0,.54,true,true);
            float4 nearPaint = floorAt(6,-{pitch},.54,true,true,1.,.5);
            float4 farPaint = floorAt(6,-{pitch},.54,true,true,1.,.3);
            return aisle.a < plain.a && post.a > base.a && door.a < .53 &&
                   all(floorAt(6,-{pitch},.54,true,true,1.,1.) == aisle) &&
                   all(farPaint.rgb < nearPaint.rgb) && all(nearPaint.rgb < aisle.rgb) &&
                   farPaint.a == aisle.a && all(farPaint.rgb > 0.) &&
                   all(floorAt(6,0,.54,false,true,1.,.3) == float4(.24,.26,.27,.54)) &&
                   all(abs(west-east) < .0002) &&
                   abs(aisle.r * .26 - aisle.g * .24) < .00001 &&
                   aisle.a >= .33 && floorAt(6,0,.23,true,true).a == .23 &&
                   all(floorAt(6,0,.54,false,true) == float4(.24,.26,.27,.54));
        }}
    """)
