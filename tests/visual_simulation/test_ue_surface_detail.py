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


def test_still_graphs_share_pixel_inputs_without_motion_tables(monkeypatch):
    """Replay the graph builder, recording actual pins without opening the editor."""
    ue = MagicMock()
    monkeypatch.setitem(sys.modules, "unreal", ue)
    ue.SystemLibrary.get_command_line.return_value = "-CropMaterials"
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
    for model in ("M_Plant", "M_Berry"):
        moving, still = graphs[model], graphs[model + "Still"]
        assert moving.dithered_lod_transition and not still.dithered_lod_transition
        assert moving.channels - still.channels == {ue.MaterialProperty.MP_WORLD_POSITION_OFFSET}
        assert still.channels < moving.channels
        motion = {"Motion", "Previous", "Indices"}
        params = {node.parameter_name for node in still.nodes}
        assert not params & motion
        assert params | motion == {node.parameter_name for node in moving.nodes}
        assert not any(node.kind is ue.MaterialExpressionPreviousFrameSwitch for node in still.nodes)
        for graph in (moving, still):
            slots = {n.data_index for n in graph.nodes if n.kind is ue.MaterialExpressionPerInstanceCustomData}
            assert slots == {0, 1 if model == "M_Plant" else 2}
            assert any(node.kind is ue.MaterialExpressionVertexColor for node in graph.nodes) == (model == "M_Berry")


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
            float First = 0, Exhibit = 1, LeafPalette = 1, Cool = 1, Season = 0;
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
            float First = 0, Exhibit = 1, LeafPalette = 1, Cool = 1;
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


def test_moulded_shell_responds_to_scan_only_in_hall(tmp_path):
    shader = (SHADERS / "Finish.ush").read_text(encoding="utf-8")
    check_shader(tmp_path, f"""
        struct Params {{ float3x3 TangentToWorld; }};
        float4 shade(float Hall, float gloss) {{
            Params Parameters = (Params)0;
            float3 Albedo = .25, Relief = float3(.5,gloss,0), WorldCm = 0;
            float2 Coord = float2(.3,.91);
            float Wear = .18;
            {shader}
        }}
        float main() : SV_Target {{
            return all(shade(0,.58) == float4(.25,.25,.25,.58)) &&
                   shade(1,.35).a < shade(1,.43).a && abs(shade(1,.39).a - .37) < .0001;
        }}
    """)
