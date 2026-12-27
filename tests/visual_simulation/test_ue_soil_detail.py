"""Check the bed-only detail on real display vertices and a DXC sample fixture."""

import numpy as np
import pytest

from tests.visual_simulation.test_ue_surface_detail import SHADERS, check_shader
from visual_simulation.factory.textures import crop_palette
from visual_simulation.ue.site_racks import _trough
from visual_simulation.ue.soil import _moisture


@pytest.mark.parametrize("lod", [0, 1, 2])
def test_only_the_continuous_bed_carries_feed_at_every_lod(lod):
    vertices, ids = _trough(1, lod, 2)
    tiles = np.floor(vertices[:, 6:8] * 8) @ [1, 8]
    assert list(crop_palette())[57] == "earth"
    tagged = vertices[:, 8] == 1
    assert np.all(tiles[tagged] == 57)
    assert np.all((0 <= vertices[tagged, 9]) & (vertices[tagged, 9] <= 1))
    faces = tagged[ids.reshape(-1, 3)]
    assert np.all(faces.all(axis=1) == faces.any(axis=1))
    assert faces.all(axis=1).sum() == 4 * (16 * 11 * 2, 16, 12)[lod]
    if not lod:
        assert np.any((tiles == 57) & ~tagged)


def test_pockets_and_subsurface_inlets_retain_more_moisture():
    points = np.array([[.072, .128, -.006], [.072, .300, -.006], [.072, .128, -.003]])
    feed, rear, crest = _moisture(points, [0., .223], np.zeros(4))
    assert 0 < rear < crest < feed <= 1


def test_fine_soil_stays_in_its_tile_and_fades_with_pixel_footprint(tmp_path):
    shader = (SHADERS / "Soil.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        // Positive height and roughness only when both samples avoid the atlas rim.
        float4 sampleBed(float2 uv) {{
            float2 xy = uv * 8 - float2(1, 7);
            return all(xy >= .04) && all(xy <= .96) ? float4(.69,.73,0,0) : 0;
        }}
        #define Texture2DSampleGrad(tex,smpl,uv,gx,gy) sampleBed(uv)
        #define ddx(pt) float3(width,0,0)
        #define ddy(pt) float3(0,width,0)
        float4 shade(float Hall, float tile, float2 Bed, float dist, float width) {{
            float2 Coord = float2(tile % 8 + .5, floor(tile / 8) + .5) / 8;
            float3 Detail = float3(.48,.6,0), WorldCm = float3(-114,72,130);
            float3 PointCm = float3(dist,0,0);
            {shader}
        }}
        float main() : SV_Target {{
            float2 fed = float2(1,1), dry = float2(1,0);
            float4 base = float4(.48,.6,0,1);
            float4 farSoil = shade(1,57,fed,160,.01);
            float4 close = shade(1,57,fed,20,.01);
            return all(shade(0,57,fed,20,.01) == base)
                && all(shade(1,57,0,20,.01) == base)
                && all(shade(1,56,fed,20,.01) == base)
                && all(shade(1,57,dry,160,.01) == base)
                && all(farSoil == shade(1,57,fed,20,.16))
                && farSoil.y < base.y && farSoil.w < base.w
                && all(close.xyw > farSoil.xyw);
        }}
    """)
