"""Generate editable UE material graphs from versioned shader snippets.
Rigid surfaces never access the organ table. Run in the Python commandlet.
"""

from pathlib import Path

import unreal as ue

LIB = ue.MaterialEditingLibrary
SHADERS = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_plugins_dir())) / "Strawberry/Shaders"


def build(name, moving):
    """Connect the physical surface, near-field lighting and optional deformation."""
    tools = ue.AssetToolsHelpers.get_asset_tools()
    assets = ue.EditorAssetLibrary
    path = "/Game/Farm/" + name
    if assets.does_asset_exist(path):
        material = ue.load_asset(path)
        LIB.delete_all_material_expressions(material)
    else:
        material = tools.create_asset(name, "/Game/Farm", ue.Material, ue.MaterialFactoryNew())
    material.set_editor_property("two_sided", True)

    def node(kind, x, y, **attrs):
        obj = LIB.create_material_expression(material, getattr(ue, "MaterialExpression" + kind), x, y)
        for key, value in attrs.items():
            obj.set_editor_property(key, value)
        return obj

    def put(src, channel):
        if not LIB.connect_material_property(src, "", getattr(ue.MaterialProperty, "MP_" + channel)):
            raise RuntimeError(channel)

    def custom(y, code, size=3, **inputs):
        fields = []
        for key in inputs:
            field = ue.CustomInput()
            field.set_editor_property("input_name", key)
            fields.append(field)
        op = node("Custom", -510, y, code=code, inputs=fields,
                  output_type=getattr(ue.CustomMaterialOutputType, f"CMOT_FLOAT{size}"))
        for key, src in inputs.items():
            if not LIB.connect_material_expressions(src, "", op, key):
                raise RuntimeError(f"Cannot connect {src.get_name()} to {key}")
        return op

    def scalar(key, value, y):
        return node("ScalarParameter", -1280, y, parameter_name=key, default_value=value)

    def uv(index, y):
        return node("TextureCoordinate", -1600, y, coordinate_index=index)

    default = ue.load_asset("/Engine/EngineResources/DefaultTexture")
    atlas = node("TextureSampleParameter2D", -1700, -1100, parameter_name="Atlas", texture=default)
    relief = node("TextureSampleParameter2D", -1320, -1100, parameter_name="Relief", texture=default)
    point = node("WorldPosition", -1300, -680)
    kind = uv(3, -400)
    put(atlas, "BASE_COLOR")
    shade = node("VertexColor", -1310, 1050)
    put(custom(1040, "return Shade.r;", 1, Shade=shade), "AMBIENT_OCCLUSION")
    put(custom(-650, "return Kind.y == 1 ? .78 : .01;", 1, Kind=kind), "METALLIC")
    put(custom(-850, "return clamp(Relief.g,.16,.91);", 1, Relief=relief), "ROUGHNESS")
    put(custom(-400, (SHADERS / "Relief.ush").read_text(),
               Detail=relief, Kind=kind, PointCm=point), "NORMAL")
    put(custom(10, (SHADERS / "Light.ush").read_text(), Albedo=atlas, Shade=shade, Relief=relief, PointCm=point,
               PixelN=node("PixelNormalWS", -1520, -170), ViewDir=node("CameraVectorWS", -1520, -50),
               Kind=kind, Aisle=scalar("Aisle", .5, 80), Lip=scalar("Lip", .235, 220),
               Pitch=scalar("Pitch", .5, 360)), "EMISSIVE_COLOR")
    if moving:
        table = node("TextureObjectParameter", -1320, 680, parameter_name="Motion", texture=default)
        put(custom(660, (SHADERS / "Canopy.ush").read_text(), StateTex=table, First=scalar("First", 0, 540),
                   Joint=uv(1, 660), Lever=uv(2, 800), Kind=kind), "WORLD_POSITION_OFFSET")
    LIB.recompile_material(material)
    if not assets.save_loaded_asset(material, False):
        raise RuntimeError(path)


build("M_Farm", False)
build("M_Plant", True)
