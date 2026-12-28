"""Exercise actual UE custom-node HLSL by constant folding small fixtures in DXC."""

import os
from pathlib import Path
import re
import runpy
import shutil
import subprocess
import sys
from unittest.mock import MagicMock

import pytest

from visual_simulation.factory.textures import crop_palette


PROJECT = Path(__file__).resolve().parents[2] / "visual_simulation/ue/StrawberrySim"
SHADERS = PROJECT / "Plugins/Strawberry/Shaders"


def test_blower_and_leaf_atlas_indices():
    tiles = list(crop_palette())
    assert tiles[48:52] == [f"foliar{i}" for i in range(4)]
    assert tiles[24] == "whitefruit"
    assert tiles[52:55] == ["ripe", "blush", "greenfruit"]
    assert tiles[58] == "icefan"
    assert tiles[58 - 2 * 8 - 2] == "shell"


@pytest.mark.parametrize("option,models", [("-CropMaterials", ("M_Plant", "M_Berry")),
                                            ("-BerryMaterials", ("M_Berry",))])
def test_still_graphs_share_pixel_inputs_without_motion_tables(monkeypatch, tmp_path, option, models):
    """Replay the graph builder, recording actual pins without opening the editor."""
    ue = MagicMock()
    monkeypatch.setitem(sys.modules, "unreal", ue)
    ue.SystemLibrary.get_command_line.return_value = option
    ue.Paths.convert_relative_path_to_full.return_value = str(PROJECT / "Plugins")
    ue.EditorAssetLibrary.does_asset_exist.return_value = False
    graphs = {}

    def material(name, *args):
        graphs[name] = obj = MagicMock(nodes=[], channels=set())
        obj.set_editor_property.side_effect = lambda key, value: setattr(obj, key, value)
        return obj

    def expression(graph, kind, *args):
        node = MagicMock(graph=graph, kind=kind, parameter_name=None)
        node.set_editor_property.side_effect = lambda key, value: setattr(node, key, value)
        graph.nodes.append(node)
        return node

    def connect(src, output, channel):
        src.graph.channels.add(channel)
        return True

    ue.AssetToolsHelpers.get_asset_tools.return_value.create_asset.side_effect = material
    ue.MaterialEditingLibrary.create_material_expression.side_effect = expression
    ue.MaterialEditingLibrary.connect_material_property.side_effect = connect
    runpy.run_path(str(PROJECT / "Content/Python/farm_material.py"))
    assert set(graphs) == {model + suffix for model in models for suffix in ("", "Still")}
    for model in models:
        moving, still = graphs[model], graphs[model + "Still"]
        assert moving.dithered_lod_transition and not still.dithered_lod_transition
        assert moving.channels - still.channels == {ue.MaterialProperty.MP_WORLD_POSITION_OFFSET}
        assert still.channels < moving.channels
        motion = {"Motion", "Previous", "Indices"}
        params = {node.parameter_name for node in still.nodes}
        assert not params & motion
        assert params | motion == {node.parameter_name for node in moving.nodes}
        assert not any(node.kind is ue.MaterialExpressionPreviousFrameSwitch for node in still.nodes)
        # Every static surface test must consume the decoded UV3 type. A
        # one-ULP barycentric error used to bypass blade and skin shading.
        edges = ue.MaterialEditingLibrary.connect_material_expressions.call_args_list
        raw, = [n for n in still.nodes if n.kind is ue.MaterialExpressionTextureCoordinate
                and n.coordinate_index == 3]
        decode, = [dst for (src, _, dst, pin), _ in edges if src is raw and pin == "Raw"]
        kinds = [src for (src, _, dst, pin), _ in edges if dst.graph is still and pin == "Kind"]
        assert kinds and all(src is decode for src in kinds)
        check_shader(tmp_path, f"""
            float2 decode(float2 Raw) {{ {decode.code} }}
            float main() : SV_Target {{
                return all(decode(float2(-.125, 2.99999976)) == float2(-.125, 3)) &&
                       all(decode(float2(1.75, 13.000001)) == float2(1.75, 13)) &&
                       all(decode(float2(.25, 4.00000048)) == float2(.25, 4));
            }}
        """)
        for graph in (moving, still):
            slots = {n.data_index for n in graph.nodes if n.kind is ue.MaterialExpressionPerInstanceCustomData}
            assert slots == {0, 1 if model == "M_Plant" else 2}
            colour, = [n for n in graph.nodes if n.kind is ue.MaterialExpressionVertexColor]
            edges = ue.MaterialEditingLibrary.connect_material_expressions.call_args_list
            tags = [(channel, pin) for (src, channel, _, pin), _ in edges if src is colour]
            assert tags == ([("A", "Tag"), ("A", "LeafTag")] if model == "M_Plant" else [("", "BerryTag")])
            if model == "M_Plant":
                mask, = [dst for (src, _, dst, pin), _ in edges if src is colour and pin == "Tag"]
                masked = [dst for (src, _, dst, pin), _ in edges if src is mask and pin == "Blade"]
                outputs = ue.MaterialEditingLibrary.connect_material_property.call_args_list
                channels = {pin for (src, _, pin), _ in outputs if any(src is node for node in masked)}
                props = ue.MaterialProperty
                assert channels == {props.MP_NORMAL, props.MP_SPECULAR, props.MP_ROUGHNESS}
            age = [n.default_value for n in graph.nodes if n.parameter_name == "LeafAge"]
            assert age == ([0] if model == "M_Plant" else [])
            specular = [n.default_value for n in graph.nodes if n.parameter_name == "SkinSpecular"]
            assert specular == ([.32] if model == "M_Berry" else [])


def check_shader(tmp_path, source):
    compiler = shutil.which("dxc")
    if not compiler and os.name == "nt":
        sdk = Path(os.environ["ProgramFiles(x86)"]) / "Windows Kits/10/bin"
        compiler = max(sdk.glob("*/x64/dxc.exe"), default=None)
    if not compiler:
        pytest.skip("Requires DirectX Shader Compiler")
    shader = tmp_path / "surface.hlsl"
    shader.write_text(source, encoding="utf-8")
    result = subprocess.run([compiler, "-T", "ps_6_6", "-E", "main", shader], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    # The constant predicate compiles to a single SV_Target write, without a GPU.
    value = re.search(r"call void @dx\.op\.storeOutput\.f32\(.*float ([^)]*)\)", result.stdout)
    assert value and float(value[1]) == 1


@pytest.mark.parametrize("skin", [0, 1])
def test_leaf_and_seed_finish(tmp_path, skin):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN {skin}
        float4 shade(float Cluster, float3 Relief) {{
            float3 Albedo = .22;
            float3 BerryTag = 1;
            float First = 0, Exhibit = 1, LeafPalette = 1, Cool = 1, Season = 0, LeafTag = 1, LeafAge = 0;
            float2 Joint = float2(9,0), Kind = float2(0,FARM_SKIN ? 4 : 3);
            float2 Coord = float2(.05,.78);
            {shader}
        }}
        float main() : SV_Target {{
            float3 top = float3(.75,.50,.42), trough = float3(.31,.50,.08);
            float4 s = shade(13,top);
            return all(s == shade(-13,top)) && s.a != shade(14,top).a &&
                   s.a < shade(13,trough).a && shade(0,top).a == shade(0,trough).a &&
                   abs(shade(0,top).a - (FARM_SKIN ? .50 : .428)) < .0001;
        }}
    """)


@pytest.mark.parametrize("tile", [24, 52, 53, 54])
def test_sibling_ripening_keeps_achene_and_research_colours(tmp_path, tile):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN 1
        float4 shade(float Cluster, float tag, float LeafPalette, float transmission) {{
            float3 Albedo = float3(.42,.23,.18), Relief = float3(.5,.35,transmission);
            float3 BerryTag = float3(1,tag / 255.,1);
            float First = 0, Exhibit = 1, Season = 0;
            float2 Joint = float2(9,1), Kind = float2(0,4);
            float2 Coord = (float2({tile % 8},{tile // 8}) + float2(.5,.86)) / 8;
            {shader}
        }}
        float main() : SV_Target {{
            float4 fruit = shade(11,32,1,.38);
            float4 adjacent = shade(11,64,1,.38);
            return any(fruit.rgb != adjacent.rgb) && fruit.a == adjacent.a &&
                   any(fruit.rgb != shade(12,32,1,.38).rgb) &&
                   all(fruit == shade(-11,32,1,.38)) &&
                   all(shade(11,32,0,.38) == shade(11,255,1,.38)) &&
                   all(shade(0,32,1,.38) == shade(0,64,1,.38)) &&
                   all(shade(11,32,1,.06) == shade(11,64,1,.06));
        }}
    """)


@pytest.mark.parametrize("skin", [0, 1])
def test_shelf_colour_is_local_to_exhibit_blades_and_skin(tmp_path, skin):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN {skin}
        float4 shade(float Cluster, float Season, float atlasIndex, float transmission) {{
            float3 Albedo = float3(.36,.21,.11), Relief = float3(.56,.38,transmission);
            float3 BerryTag = float3(1,32./255.,1);
            float First = 0, Exhibit = 1, LeafPalette = 1, Cool = 1, LeafTag = 1, LeafAge = 0;
            float2 Joint = float2(7,1), Kind = float2(0,FARM_SKIN ? 4 : 3);
            float2 Coord = (float2(atlasIndex % 8,floor(atlasIndex/8)) + float2(.5,.75)) / 8;
            {shader}
        }}
        float main() : SV_Target {{
            float cell = FARM_SKIN ? 53 : 49;
            float4 a = shade(76,-1,cell,.42), b = shade(76,1,cell,.42);
            return any(a.rgb != b.rgb) && a.a == b.a &&
                   all(shade(0,-1,cell,.42) == shade(0,1,cell,.42)) &&
                   all(shade(76,-1,41,.04) == shade(76,1,41,.04));
        }}
    """)


@pytest.mark.parametrize("kind", [3, 13])
def test_fuyang_pigment_increases_chroma_without_tinting_the_truss(tmp_path, kind):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN 0
        float4 shade(float LeafPalette, float code, float Exhibit) {{
            float3 Albedo = float3(.05,.16,.03), Relief = float3(.59,.47,.42);
            float First = 0, Cluster = 23, Cool = .52, Season = 0, LeafAge = 0, LeafTag = code / 255.;
            float2 Joint = float2(4,1), Kind = float2(0,{kind}), Coord = float2(.5,6.5) / 8;
            {shader}
        }}
        float main() : SV_Target {{
            float4 a = shade(0,255,1), b = shade(1,255,1);
            return b.g > b.r && b.r > b.b && b.b / b.g < a.b / a.g * .8 &&
                   all(shade(1,255,0) == shade(0,255,0)) &&
                   ({kind} != 3 || all(shade(1,254,1) == shade(0,254,1)));
        }}
    """)


@pytest.mark.parametrize("tile", [18, 19, 48, 51, 56])
def test_strawberry_truss_green_is_separate_from_age_and_petioles(tmp_path, tile):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN 0
        float4 shade(float slot, float code, float Cluster, float LeafAge) {{
            float3 Albedo = slot == 56 ? float3(.154,.31,.025) : float3(.048,.164,.019);
            float3 Relief = float3(.58,.47,.42);
            float First = 0, LeafPalette = 1, Cool = 1, Season = 0, Exhibit = 1, LeafTag = code / 255.;
            float2 Joint = float2(4,1), Kind = float2(0,3);
            float2 Coord = (float2(slot % 8,floor(slot/8)) + .5) / 8;
            {shader}
        }}
        float main() : SV_Target {{
            float cell = {tile};
            float4 branch = shade(cell,254,25,0), base = shade(cell,255,25,0);
            float4 leaf = shade(48,255,25,0);
            return branch.g > leaf.g && branch.g > branch.r && branch.r > branch.b &&
                   branch.b > base.b && branch.a == base.a &&
                   all(branch == shade(cell,254,25,1)) &&
                   all(base == shade(cell,0,25,0)) &&
                   all(shade(cell,254,0,0) == shade(cell,255,0,0)) &&
                   all(shade(55,254,25,0) == shade(55,255,25,0)) &&
                   all(shade(62,254,25,0) == shade(62,255,25,0));
        }}
    """)


@pytest.mark.parametrize("kind", [3, 13])
def test_only_tagged_sheltered_blades_age_on_both_sides(tmp_path, kind):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN 0
        float4 shade(float Cluster, float code, float LeafAge, float u, float Exhibit) {{
            float3 Albedo = float3(.043,.16,.03), Relief = float3(.59,.47,.42);
            float First = 0, LeafPalette = 1, Cool = 1, Season = 0, LeafTag = code / 255.;
            float2 Joint = float2(4,1), Kind = float2(0,{kind});
            float2 Coord = float2(u,6.5) / 8;
            {shader}
        }}
        float main() : SV_Target {{
            // Leaf 6 of cluster 25 falls in the first 15% and has a dry tip.
            float4 young = shade(25,6,0,.96,1), dry = shade(25,6,.15,.96,1);
            float4 middle = shade(25,6,.15,.5,1);
            return all(young == shade(25,0,1,.96,1)) && all(young == shade(25,255,1,.96,1)) &&
                   all(dry == shade(-25,6,1,.96,1)) && dry.a > middle.a && middle.a > young.a &&
                   dry.r > dry.g && dry.g < middle.g && middle.r > young.r &&
                   all(shade(25,6,1,.96,0) == shade(25,6,0,.96,0)) &&
                   all(shade(17,1,.15,.96,1) == shade(17,1,0,.96,1)) &&
                   all(shade(17,1,1,.96,1) != shade(17,1,0,.96,1)) &&
                   all(shade(0,6,1,.96,1) == shade(0,6,0,.96,1));
        }}
    """)


@pytest.mark.parametrize("tile", [52, 53])
def test_late_fruit_keeps_red_nose_below_pale_shoulder(tmp_path, tile):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN 1
        float4 shade(float Season, float latitude, float row) {{
            float3 Albedo = float3(.55,.025,.02), Relief = float3(.58,.41,.42);
            float3 BerryTag = float3(1,32./255.,1);
            float First = 0, Cluster = 27, LeafPalette = 1, Exhibit = 1;
            float2 Joint = float2(9,1), Kind = float2(0,4);
            float2 Coord = (float2({tile % 8},{tile // 8}) + .5 * float2(.5,row + latitude)) / 8;
            {shader}
        }}
        float main() : SV_Target {{
            float4 shoulder = shade(-1,.08,0), tip = shade(-1,.92,0), normal = shade(0,.92,0);
            return shoulder.g > .65 * shoulder.r && tip.r > 2 * tip.g && normal.r > 2 * normal.g &&
                   all(shoulder == shade(-1,.08,1)) && all(tip == shade(-1,.92,1));
        }}
    """)


@pytest.mark.parametrize("tile,albedo", [(24, ".41,.61,.18"), (52, ".39,.003,.004"),
                                         (53, ".65,.16,.08"), (54, ".30,.48,.11")])
def test_ripeness_extremes_preserve_seeds_and_roughness(tmp_path, tile, albedo):
    shader = (SHADERS / "Pigment.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define FARM_SKIN 1
        float4 shade(float Season, float transmission, float Exhibit) {{
            float3 Albedo = float3({albedo}), Relief = float3(.58,.4,transmission);
            float3 BerryTag = float3(1,32./255.,1);
            float First = 0, Cluster = 27, LeafPalette = 1;
            float2 Joint = float2(9,1), Kind = float2(0,4);
            float2 Coord = (float2({tile % 8},{tile // 8}) + float2(.5,.75)) / 8;
            {shader}
        }}
        float main() : SV_Target {{
            float4 green = shade(-2,.42,1), red = shade(2,.42,1);
            float4 young = shade(1,.42,1);
            bool unripe = {tile} == 24 || {tile} == 54;
            return (!unripe || young.g > young.r * 1.12) &&
                   green.r < green.g && red.r > 2 * red.g && green.a == red.a &&
                   all(shade(-2,.06,1) == shade(2,.06,1)) &&
                   all(shade(-2,.42,0) == shade(2,.42,0));
        }}
    """)


def test_moulded_shell_responds_to_scan_only_in_hall(tmp_path):
    shader = (SHADERS / "Finish.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        struct Params {{ float3x3 TangentToWorld; }};
        float4 shade(float Hall, float gloss) {{
            Params Parameters = (Params)0;
            float3 Albedo = .25, Relief = float3(.5,gloss,0), WorldCm = 0;
            float2 Coord = float2(.3,.91), Form = 0;
            float Wear = .18;
            {shader}
        }}
        float main() : SV_Target {{
            return all(shade(0,.58) == float4(.25,.25,.25,.58)) &&
                   shade(1,.35).a < shade(1,.43).a && abs(shade(1,.39).a - .37) < .0001;
        }}
    """)


@pytest.mark.parametrize("tile,stage", [(52, 0), (53, 1), (54, 2), (24, 3)])
def test_macro_skin_keeps_the_same_variant_and_fades_by_texel_size(tmp_path, tile, stage):
    shader = (SHADERS / "BerryDetail.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        #define ddx(x) float2(size/4096.,0)
        #define ddy(x) float2(0,size/4096.)
        float3 mapBerry(float2 Coord, float Enabled, float size) {{
            {shader}
        }}
        float main() : SV_Target {{
            bool ok = true;
            [unroll] for (int i = 0; i < 4; ++i) {{
                float2 p = .5 * (float2(i%2,i/2) + float2(.23,.71));
                float2 base = (float2({tile}%8,{tile}/8) + p) / 8.;
                float2 nearUV = (float2({stage}%2,{stage}/2) + p) / 2.;
                float3 h = mapBerry(base,1.,.1);
                float m = mapBerry(base,1.,.8).z;
                ok = ok && all(abs(h.xy - nearUV) < .00001) && h.z == 1.
                    && m > 0. && m < 1. && mapBerry(base,1.,2.).z == 0.
                    && mapBerry(base,0.,.1).z == 0.;
            }}
            return ok;
        }}
    """)
