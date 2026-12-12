MAX_POINT_LIGHTS       :: 16;
MAX_SPOT_LIGHTS        :: 16;
MAX_DIRECTIONAL_LIGHTS :: 4;

BLENDER_GLTF_WATTS_TO_LUMENS :: 683.0;

Point_Light :: struct {
    position: Vector3;
    color: Vector3 = .{1, 1, 1};
    range: float32 = 30;
    intensity: float32 = 1;
    enabled: bool = true;
    casts_shadows: bool = true;
}

Spot_Light :: struct {
    using pl: Point_Light;
    direction: Vector3;
    // Cone half-angles, measured in turns.
    inner_angle_turns: float32 = 1.0 / 12.0;
    outer_angle_turns: float32 = 1.0 / 12.0 + 0.01;
}

Directional_Light :: struct {
    // World-space direction in which the light travels.
    direction: Vector3 = .{0, 0, -1};
    color: Vector3 = .{1, 1, 1};
    intensity: float32 = 1;
    enabled: bool = true;
    casts_shadows: bool = true;
}

Surface_Shading_Model :: enum s32 {
    METALLIC_ROUGHNESS;
    SPECULAR_GLOSSINESS;
    BLINN_PHONG;
    PHONG;
    LAMBERT;
    UNLIT;
    // Display-referred image color, without lighting or the filmic curve.
    UNLIT_COLOR;
}

Surface_Shading :: struct {
    model: Surface_Shading_Model = .METALLIC_ROUGHNESS;
    specular_color: Vector3 = .{1, 1, 1};
    ambient_color: Vector3 = .{1, 1, 1};
    emission: Vector3;
    shininess: float32 = 32;
    gloss_channel: s32 = 3;
}

surface_shading_model_name :: (model: Surface_Shading_Model) -> string {
    if model == {
        case .METALLIC_ROUGHNESS; return "PBR: Metallic / Roughness";
        case .SPECULAR_GLOSSINESS; return "PBR: Specular / Glossiness";
        case .BLINN_PHONG; return "Blinn-Phong";
        case .PHONG; return "Phong";
        case .LAMBERT; return "Lambert";
        case .UNLIT; return "Unlit";
        case .UNLIT_COLOR; return "Unlit";
    }
    return "Unknown";
}
