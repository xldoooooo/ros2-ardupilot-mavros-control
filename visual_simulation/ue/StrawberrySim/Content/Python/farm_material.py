"""Build the farm's UE material graphs from tracked HLSL and physical maps.
Only the diffuser emits in the room. The detached catalogue capture uses
a separate reflection environment for its transparent optical surfaces.
"""

from pathlib import Path

import unreal as ue

LIB = ue.MaterialEditingLibrary
SHADERS = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_plugins_dir())) / "Strawberry/Shaders"


def build(name, *, still=False):
    """Install a fully editable material with only the inputs its optical model uses."""
    tools = ue.AssetToolsHelpers.get_asset_tools()
    assets = ue.EditorAssetLibrary
    asset = "M_" + name + ("Still" if still else "")
    path = "/Game/Farm/" + asset
    if assets.does_asset_exist(path):
        material = ue.load_asset(path)
        LIB.delete_all_material_expressions(material)
    else:
        material = tools.create_asset(asset, "/Game/Farm", ue.Material, ue.MaterialFactoryNew())
    crop = name in ("Plant", "Berry")
    moving = crop and not still
    material.set_editor_property("two_sided", name not in ("Glass", "Optics", "Shutter"))
    material.set_editor_property("tangent_space_normal", name in ("Glass", "Optics", "Shutter"))
    material.set_editor_property("dithered_lod_transition", moving)
    if name == "Plant":
        material.set_editor_property("shading_model", ue.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    elif name == "Berry":
        material.set_editor_property("shading_model", ue.MaterialShadingModel.MSM_SUBSURFACE)
    elif name in ("Glass", "Optics", "Shutter"):
        material.set_editor_property("blend_mode", ue.BlendMode.BLEND_TRANSLUCENT)
        material.set_editor_property("translucency_lighting_mode", ue.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)

    def node(kind, x, y, **attrs):
        obj = LIB.create_material_expression(material, getattr(ue, "MaterialExpression" + kind), x, y)
        for key, value in attrs.items():
            obj.set_editor_property(key, value)
        return obj

    def put(src, channel):
        if not LIB.connect_material_property(src, "", getattr(ue.MaterialProperty, "MP_" + channel)):
            raise RuntimeError(channel)

    def connect(src, dest, pin):
        src, output = src if isinstance(src, tuple) else (src, "")
        if not LIB.connect_material_expressions(src, output, dest, pin):
            raise RuntimeError(f"Cannot connect {src.get_name()} to {pin}")

    def custom(y, code, size=3, **inputs):
        fields = []
        for key in inputs:
            field = ue.CustomInput()
            field.set_editor_property("input_name", key)
            fields.append(field)
        op = node("Custom", -560, y, code=code, inputs=fields,
                  output_type=getattr(ue.CustomMaterialOutputType, f"CMOT_FLOAT{size}"))
        for key, src in inputs.items():
            connect(src, op, key)
        return op

    def scalar(key, value, y):
        return node("ScalarParameter", -1280, y, parameter_name=key, default_value=value)

    def rotor_light(normal, view, base, rough, resin):
        # Each rotor gets its own zero-default values on the raster path only.
        inputs = {}
        for i, label in enumerate(("NegativeRGB", "NegativeDir", "PositiveRGB", "PositiveDir",
                                   "CeilingRGB", "CeilingDir")):
            inputs[label] = node("VectorParameter", -1290, 990 + 200*i, parameter_name="Rotor" + label,
                                 default_value=ue.LinearColor(0, 0, 0, 0),
                                 use_custom_primitive_data=True, primitive_data_index=4*i)
        glints = node("ScalarParameter", -1290, 2200, parameter_name="RotorSpecularOn",
                      default_value=0, use_custom_primitive_data=True, primitive_data_index=24)
        return custom(970, (SHADERS / "RotorLight.ush").read_text(),
                      N=normal, V=view, Albedo=base, Roughness=rough, Resin=resin,
                      SpecularOn=glints, **inputs)

    def uv(index, y):
        return node("TextureCoordinate", -1600, y, coordinate_index=index)

    if name.startswith("Lab"):
        finish = name[3:]
        clear = finish in ("Glass", "Water", "Net")
        unlit = clear or finish in ("Glow", "Screen", "Breathe", "Sky", "City", "Facade")
        material.set_editor_property("two_sided", finish == "Net")
        if clear:
            material.set_editor_property("blend_mode", ue.BlendMode.BLEND_TRANSLUCENT)
        if unlit:
            material.set_editor_property("shading_model", ue.MaterialShadingModel.MSM_UNLIT)
        code = (SHADERS / "Lab.ush").read_text()
        inputs = dict(Tint=node("VertexColor", -1400, -280), Coord=uv(0, -40),
                      PointCm=node("WorldPosition", -1400, 200),
                      ToEye=node("CameraVectorWS", -1400, 410), ClockTime=node("Time", -1400, 610))

        if finish == "Foam":
            inputs["Hidden"] = scalar("LabHidden", 0, 1180)

        def shade(base=False, normal=False):
            flags = {f"LAB_{s.upper()}": int(finish == s) for s in LAB_FINISHES}
            flags["LAB_BASE"] = int(base)
            flags["LAB_NORMAL"] = int(normal)
            body = "".join(f"#define {k} {v}\n" for k, v in flags.items()) + code
            body += "".join(f"\n#undef {k}" for k in flags) + "\n"
            return custom(-500 if base else 720 if normal else 140, body, 4, **inputs)

        lighting = shade(False)
        if not unlit:
            put(custom(-490, "return S.rgb;", S=shade(True)), "BASE_COLOR")
            if finish in ("Foam", "Tile", "Wood", "Ceiling"):
                put(custom(710, "return S.rgb;", S=shade(normal=True)), "NORMAL")
            roughness = {"Metal": .29, "Tile": .36, "Wood": .41, "Rubber": .81, "Foam": .63, "Ceiling": .33}
            put(scalar("Roughness", roughness.get(finish, .53), 850), "ROUGHNESS")
            if finish == "Metal":
                put(scalar("Metallic", .52, 1020), "METALLIC")
        put(custom(150, "return S.rgb;", S=lighting), "EMISSIVE_COLOR")
        if clear:
            put(custom(380, "return S.a;", 1, S=lighting), "OPACITY")
        LIB.recompile_material(material)
        if not assets.save_loaded_asset(material, False):
            raise RuntimeError(path)
        return

    default = ue.load_asset("/Engine/EngineResources/DefaultTexture")
    atlas = node("TextureSampleParameter2D", -1740, -1100, parameter_name="Atlas", texture=default)
    relief = node("TextureSampleParameter2D", -1320, -1100, parameter_name="Relief", texture=default)
    kind = uv(3, -400)
    if still:
        # Nanite reconstructs attributes with barycentrics. Decode the
        # discrete surface id once, keeping the continuous lever untouched.
        kind = custom(-370, "return float2(Raw.x, round(Raw.y));", 2, Raw=kind)
    offsets = ue.WorldPositionIncludedOffsets
    if name == "Glass":
        put(custom(-700, "return float3(.006,.020,.044);"), "BASE_COLOR")
        put(scalar("Gloss", .13, -550), "ROUGHNESS")
        put(custom(-300, "return .18 + .48 * pow(1 - saturate(dot(N,V)), 4);", 1,
                   N=node("PixelNormalWS", -1260, -300), V=node("CameraVectorWS", -1260, -165)), "OPACITY")
        put(scalar("Specular", .18, -10), "SPECULAR")
    elif name == "Optics":
        # Zero for a coated sensor window, one for a smoked resin propeller.
        resin = scalar("Resin", 0, -960)
        normal = node("PixelNormalWS", -1260, -300)
        view = node("CameraVectorWS", -1260, -165)
        base = custom(-700, "return lerp(float3(.011,.018,.027),float3(.16,.167,.176),P);", P=resin)
        rough = scalar("Gloss", .07, -550)
        put(base, "BASE_COLOR")
        put(rough, "ROUGHNESS")
        put(custom(-300, "return lerp(.23,.34,P) + .45 * pow(1 - saturate(dot(N,V)), 4);", 1,
                   P=resin, N=normal, V=view), "OPACITY")
        put(scalar("Specular", .55, -10), "SPECULAR")
        studio = custom(300, (SHADERS / "Studio.ush").read_text(), N=normal, V=view,
                        PointCm=node("WorldPosition", -1580, 180),
                        Origin=node("VectorParameter", -1280, 360, parameter_name="StudioOrigin",
                                    default_value=ue.LinearColor(0, 0, 0, 1)))
        light = rotor_light(normal, view, base, rough, resin)
        put(custom(580, "return Studio + P * LightRGB;", Studio=studio, P=resin, LightRGB=light),
            "EMISSIVE_COLOR")
    elif name == "Shutter":
        material.set_editor_property("shading_model", ue.MaterialShadingModel.MSM_DEFAULT_LIT)
        resin = scalar("Resin", 0, -960)
        base = custom(-1150, "return lerp(Atlas,float3(.16,.167,.176),P);", Atlas=atlas, P=resin)
        rough = custom(-920, "return lerp(clamp(Relief.g,.13,.95),.14,P);", 1, Relief=relief, P=resin)
        put(base, "BASE_COLOR")
        put(rough, "ROUGHNESS")
        put(custom(-730, "return lerp(.50,.55,P);", 1, P=resin), "SPECULAR")
        profile = node("TextureObjectParameter", -1740, 680, parameter_name="Profile", texture=default)
        view = node("CameraVectorWS", -1340, -350)
        image = custom(-200, (SHADERS / "Shutter.ush").read_text(), 4,
                       PointXY=uv(1,-90), PointZR=uv(2,40), Kind=kind, Profile=profile,
                       Sweep=scalar("Sweep", 1, 180), HalfZ=scalar("HalfZ", 5, 330), Resin=resin,
                       V=view, SceneZ=node("SceneDepth", -1320, 500),
                       PixelZ=node("PixelDepth", -1320, 630))
        put(custom(100, "return Image.xyz;", Image=image), "NORMAL")
        put(custom(300, "return Image.w;", 1, Image=image), "OPACITY")
        put(rotor_light(node("PixelNormalWS", -1620, 870), view, base, rough, resin), "EMISSIVE_COLOR")
    else:
        coord = uv(0, -515)
        if crop:
            exhibit = scalar("Exhibit", 0, 330)
            palette = scalar("LeafPalette", 0, -1510)
            tag = node("VertexColor", -1600, -1310)
        else:
            hall = scalar("Hall", 0, 450)
            # The blower has continuous arc-length UVs but a flat height tile (58).
            # Read the moulded PVC scan (40) at the same local UV instead. Retain
            # the original colour coordinates, mip derivatives and sampler count.
            relief_uv = custom(-1650, """float cell = dot(floor(Coord * 8),float2(1,8));
                               return Hall > 0 && cell == 58 ? Coord - float2(.25,.25) : Coord;""",
                               2, Coord=coord, Hall=hall)
            connect(relief_uv, relief, "Coordinates")
        point = node("WorldPosition", -1300, -680, world_position_shader_offset=offsets.WPT_CAMERA_RELATIVE)
        rest = node("WorldPosition", -1300, -565,
                    world_position_shader_offset=offsets.WPT_CAMERA_RELATIVE_NO_OFFSETS) if moving else point
        normal = (SHADERS / "Relief.ush").read_text()
        inputs = {}
        if crop:
            inputs["Heights"] = node("TextureObjectParameter", -1830, -680, parameter_name="Relief", texture=default)
            if name == "Plant":
                # The green sepals on a flower borrow the blade texture.
                # Only actual blades in the Fuyang palette get the matte finish.
                blade = custom(-1480, """float cell = dot(floor(Coord * 8),float2(1,8));
                               bool leaf = (Kind.y == 3 || Kind.y == 13) && cell >= 48 && cell <= 51;
                               return leaf && round(Tag * 255.) != 254 ? Exhibit * Palette : 0;""", 1,
                               Kind=kind, Coord=coord, Tag=(tag, "A"), Exhibit=exhibit, Palette=palette)
                inputs.update(Detail=relief, Exhibit=exhibit, Centered=scalar("Centered", 0, -310), Blade=blade)
            else:
                macro = custom(-1920, (SHADERS / "BerryDetail.ush").read_text(),
                               Coord=coord, Enabled=scalar("BerryDetail", 0, -1930))
                colour = node("TextureObjectParameter", -1840, -2020, parameter_name="BerryColour", texture=default)
                height = node("TextureObjectParameter", -1840, -2220, parameter_name="BerryHeight", texture=default)
                inputs.update(MacroUV=macro, MacroHeight=height)

                def skin_sample(y, base, high):
                    return custom(y, """float2 u = 4. * ddx(Coord), v = 4. * ddy(Coord);
                                  [branch] if (MacroUV.z > 0.) {
                                      float3 detail = Texture2DSampleGrad(High, HighSampler, MacroUV.xy, u, v).rgb;
                                      return lerp(Base, detail, MacroUV.z);
                                  }
                                  return Base;""", Coord=coord, MacroUV=macro, Base=base, High=high)

                atlas = skin_sample(-2110, atlas, colour)
                relief = skin_sample(-2310, relief, height)
        else:
            world = node("WorldPosition", -1580, -1320)
            soil = custom(-2040, (SHADERS / "Soil.ush").read_text(), 4,
                          Detail=relief, Coord=coord, Bed=uv(1, -1870), WorldCm=world, PointCm=point, Hall=hall,
                          Heights=node("TextureObjectParameter", -1830, -680, parameter_name="Relief", texture=default))
            detail = custom(-1840, "return Soil.rgb;", Soil=soil)
            inputs.update(Detail=detail, Hall=hall)
        code = (f"#define FARM_SKIN {int(name == 'Berry')}\n#define FARM_PLANT {int(name == 'Plant')}\n"
                f"#define FARM_BENDING {int(moving)}\n{normal}\n#undef FARM_BENDING\n#undef FARM_PLANT\n#undef FARM_SKIN\n")
        put(custom(-400, code, Kind=kind, Coord=coord, PointCm=point, RestCm=rest, **inputs), "NORMAL")
        if crop:
            first = scalar("First", 0, 480)
            joint = uv(1, 650)
            # The signed address survives ISM compaction, LOD changes and sleep.
            cluster = node("PerInstanceCustomData", -1740, 900, data_index=0)
            season = node("PerInstanceCustomData", -1740, 1000, data_index=1 if name == "Plant" else 2)
            shade = (SHADERS / "Pigment.ush").read_text()
            # The default VertexColor output is RGB. Only alpha preserves
            # a per-leaf byte without the mesh builder's sRGB conversion.
            tags = ({"BerryTag": tag} if name == "Berry" else
                    {"LeafTag": (tag, "A"), "LeafAge": scalar("LeafAge", 0, -1640)})
            surface = custom(-1200, f"#define FARM_SKIN {int(name == 'Berry')}\n{shade}\n#undef FARM_SKIN\n", 4,
                             Albedo=atlas, Relief=relief, Cluster=cluster, Season=season, First=first,
                             Joint=joint, Kind=kind, Coord=coord, Exhibit=exhibit,
                             Cool=scalar("LeafCool", 0, -1380),
                             LeafPalette=palette, **tags)
            pigment = custom(-1080, "return Surface.rgb;", Surface=surface)
            if name == "Plant":
                put(custom(-850, "return min(.95, Surface.a + .13 * Blade);", 1,
                           Surface=surface, Blade=blade), "ROUGHNESS")
                # Lumen adds reflected and transmitted diffuse light. Limit the
                # green return towards the ceiling while retaining its luminance.
                chroma = scalar("LeafReturnChroma", 1, -334)

                def leaf_return(y, color):
                    return custom(y, """#if LUMEN_CARD_CAPTURE || (RAYHITGROUPSHADER && !PATH_TRACING)
                                  float tile = dot(floor(Coord * 8),float2(1,8));
                                  if (tile >= 48 && tile <= 51 && (Kind.y == 3 || Kind.y == 13))
                                  {
                                      float amount = 1 - Chroma;
                                      #if RAYHITGROUPSHADER
                                      // At a hit this vector points back along the incoming ray.
                                      // Keep horizontal reflections and the underside unchanged.
                                      amount *= smoothstep(0.,.32,Parameters.CameraVector.z);
                                      #endif
                                      return lerp(C,dot(C, float3(.2126,.7152,.0722)).xxx,amount);
                                  }
                                  #endif
                                  return C;""",
                                  Kind=kind, Coord=coord, C=color, Chroma=chroma)

                put(leaf_return(-1050, pigment), "BASE_COLOR")
                through = custom(-180, """float3 baseline = Albedo * float3(1.1,1.0,.72) * 1.22;
                           float tile = dot(floor(Coord * 8),float2(1,8));
                           float gain = tile >= 48 && tile <= 51 ? Scatter : 1;
                           if (tile == 50 && (Kind.y == 3 || Kind.y == 13))
                               gain *= PaleFactor;
                           float3 thin = Pigment * float3(1.36,1.21,.69) * gain;
                           return saturate(lerp(baseline,thin,Exhibit) * Relief.b * (Kind.y == 13 ? 1.13 : 1));""",
                           Albedo=atlas, Relief=relief, Pigment=pigment, Exhibit=exhibit, Coord=coord,
                           Kind=kind, Scatter=scalar("LeafScatter", 1, -42),
                           PaleFactor=scalar("LeafPaleScatter", 1, -188))
                put(leaf_return(0, through), "SUBSURFACE_COLOR")
                put(custom(110, "return Spec * (Kind.y == 13 ? .78 : 1) * (1 - .67 * Blade);", 1,
                           Kind=kind, Spec=scalar("LeafSpecular", .25, 110), Blade=blade), "SPECULAR")
            else:
                put(custom(-850, "return Surface.a;", 1, Surface=surface), "ROUGHNESS")
                put(pigment, "BASE_COLOR")
                put(custom(-180, """float3 pulp = lerp(Albedo,Pigment,saturate(abs(Season)-1));
                           return pulp * float3(1,.6,.46) * Relief.b;""",
                           Albedo=atlas, Relief=relief, Pigment=pigment, Season=season), "SUBSURFACE_COLOR")
                put(custom(100, "return 1 - Relief.b * .65;", 1, Relief=relief), "OPACITY")
                put(scalar("SkinSpecular", .32, 260), "SPECULAR")
            if moving:
                # Velocity pass needs the preceding solved pose as well as the current one.
                lever = uv(2, 800)
                switch = node("PreviousFrameSwitch", -185, 740)
                indices = node("TextureObjectParameter", -1740, 1140, parameter_name="Indices", texture=default)
                for y, key, pin in ((650, "Motion", "Current Frame"), (1140, "Previous", "Previous Frame")):
                    table = node("TextureObjectParameter", -1320, y, parameter_name=key, texture=default)
                    offset = custom(y, (SHADERS / "Canopy.ush").read_text(), StateTex=table, First=first,
                                    Joint=joint, Lever=lever, Kind=kind, Cluster=cluster, Indices=indices)
                    connect(offset, switch, pin)
                put(switch, "WORLD_POSITION_OFFSET")
        else:
            layout = {key: node("VectorParameter", -1820, -2450 - 210*i,
                                parameter_name=key, default_value=ue.LinearColor(0, 0, 0, 0))
                      for i, key in enumerate(("FloorRoom", "FloorRows", "FloorGrid"))}
            finish_code = (SHADERS / "Floor.ush").read_text() + "\n" + (SHADERS / "Finish.ush").read_text()
            # Surface-cache captures and secondary rays need the pigment without the view term.
            coat = node("RayTracingQualitySwitch", -980, -2570)
            connect(scalar("FloorCoat", 0, -2580), coat, "Normal")
            connect(node("Constant", -1280, -2430, r=0.), coat, "RayTraced")
            finish = custom(-1330, finish_code, 4,
                            Coat=coat, ToEye=node("CameraVectorWS", -1280, -2250),
                            Albedo=custom(-1610, "return Albedo * Soil.w;", Soil=soil, Albedo=atlas),
                            Relief=detail, Coord=coord, Hall=hall, Wear=scalar("Wear", 0, -1470),
                            WorldCm=world, Form=uv(2, 620), **layout)
            put(custom(-1060, "return Finish.rgb;", Finish=finish), "BASE_COLOR")
            put(custom(-850, "return Finish.a;", 1, Finish=finish), "ROUGHNESS")
            put(custom(-600, "return Kind.y == 1 ? .78 : .005;", 1, Kind=kind), "METALLIC")
            put(custom(-180, "return Shade.r;", 1, Shade=node("VertexColor", -1100, -200)), "AMBIENT_OCCLUSION")
            put(custom(160, (SHADERS / "Light.ush").read_text(), Albedo=atlas, Detail=relief, Kind=kind,
                       Coord=uv(0, 60), V=node("CameraVectorWS", -1180, 230),
                       Circuit=uv(1, 60), BayLoss=scalar("BayLoss", 1, 760),
                       RayLamp=scalar("RayLamp", 1, 445), CardLamp=scalar("CardLamp", 1, 610),
                       Drive=scalar("Drive", 0, 110), Spectrum=node("VectorParameter", -1280, 275,
                           parameter_name="Spectrum", default_value=ue.LinearColor(1, .925, .98, 1))), "EMISSIVE_COLOR")

    if name == "Farm" or still:
        # Nanite and conventional instances share the same surface graph.
        LIB.set_base_material_usage(material, ue.MaterialUsage.MATUSAGE_NANITE, True)
        if not LIB.has_material_usage(material, ue.MaterialUsage.MATUSAGE_NANITE):
            raise RuntimeError(f"Nanite usage missing on {asset}")
    if crop or name == "Farm":
        LIB.set_base_material_usage(material, ue.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES, True)
    LIB.recompile_material(material)
    if not assets.save_loaded_asset(material, False):
        raise RuntimeError(path)


def build_print():
    """Lit floor prints and signs with actual holes over the visible slab."""
    library = ue.MaterialEditingLibrary
    assets = ue.EditorAssetLibrary
    path = "/Game/Farm/M_Print"
    if assets.does_asset_exist(path):
        material = ue.load_asset(path)
        library.delete_all_material_expressions(material)
    else:
        material = ue.AssetToolsHelpers.get_asset_tools().create_asset(
            "M_Print", "/Game/Farm", ue.Material, ue.MaterialFactoryNew())
    material.set_editor_property("blend_mode", ue.BlendMode.BLEND_MASKED)
    material.set_editor_property("opacity_mask_clip_value", 0.5)
    material.set_editor_property("two_sided", True)
    atlas = library.create_material_expression(material, ue.MaterialExpressionTextureSampleParameter2D, -640, -240)
    atlas.set_editor_property("texture", ue.load_asset("/Engine/EngineResources/DefaultTexture"))
    atlas.set_editor_property("parameter_name", "Atlas")
    rough = library.create_material_expression(material, ue.MaterialExpressionScalarParameter, -460, 80)
    rough.set_editor_property("parameter_name", "Roughness")
    rough.set_editor_property("default_value", 145 / 255)
    prop = ue.MaterialProperty
    for source, channel, target in ((atlas, "", prop.MP_BASE_COLOR),
                                    (atlas, "A", prop.MP_OPACITY_MASK),
                                    (rough, "", prop.MP_ROUGHNESS)):
        if not library.connect_material_property(source, channel, target):
            raise RuntimeError(f"M_Print connection failed for {target}")
    library.recompile_material(material)
    if not assets.save_loaded_asset(material, False):
        raise RuntimeError(path)


LAB_FINISHES = ("Paint", "Metal", "Glass", "Glow", "Breathe", "Screen", "Rubber",
                "Water", "Foam", "Tile", "Sky", "Net", "Wood", "Ceiling", "City", "Facade")
lab_models = tuple("Lab" + s for s in LAB_FINISHES)
models = ("Farm", "Plant", "Berry", "Glass", "Shutter", "Optics") + lab_models
still_only = "-StillMaterials" in ue.SystemLibrary.get_command_line()
if "-LabMaterials" in ue.SystemLibrary.get_command_line():
    models = lab_models
elif "-ShutterMaterial" in ue.SystemLibrary.get_command_line():
    models = ("Shutter",)
elif "-RotorMaterials" in ue.SystemLibrary.get_command_line():
    models = ("Shutter", "Optics")
elif "-AircraftMaterials" in ue.SystemLibrary.get_command_line():
    models = ("Optics",)
elif "-FixtureMaterials" in ue.SystemLibrary.get_command_line():
    models = ("Farm",)
elif "-BerryMaterials" in ue.SystemLibrary.get_command_line():
    models = ("Berry",)
elif "-CropMaterials" in ue.SystemLibrary.get_command_line() or still_only:
    models = ("Plant", "Berry")
elif "-SiteMaterials" in ue.SystemLibrary.get_command_line():
    models = ("Farm", "Plant", "Berry")
if "Plant" in models and "Farm" in models:
    build_print()
for model in models:
    if not still_only:
        build(model)
    if model in ("Plant", "Berry"):
        build(model, still=True)
