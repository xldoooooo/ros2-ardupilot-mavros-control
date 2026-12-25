// Atlas is sRGB. Keep direct lighting and shadows in Quick 3D's shaded pass.
VARYING vec3 metres;
VARYING float surface;
void MAIN() {
    vec3 rgb = texture(atlasMap, vec2(UV0.x,1.-UV0.y)).rgb;
    vec3 base = pow(rgb, vec3(2.2));
    int kind = int(surface+.5);
    bool fruit = kind == 4;
    bool leaf = kind == 3;
    bool alloy = kind == 1;
    float depth = abs(metres.z)-aisle;
    float h = mod(metres.y-lip+.13,pitch)-.13;
    float lamp = pitch-.15-h;
    float dy = .07-depth;
    float fill = 1./(1.+9.*(lamp*lamp+dy*dy));
    float top = max(0., NORMAL.y);
    float backlight = leaf ? .28*max(0., -NORMAL.y) : 0.;
    vec3 tint = mix(vec3(1.,.98,.95),vec3(1.,.82,.90),.25+.20*cos(3.14*metres.x));
    BASE_COLOR = vec4(base * gain, 1.);
    METALNESS = alloy ? .54 : 0.;
    ROUGHNESS = fruit ? .30 : (alloy ? .38 : (leaf ? .53 : .73));
    EMISSIVE_COLOR = base * gain * tint * fill * (.22+.55*top+backlight);
    if (kind == 2) EMISSIVE_COLOR = base * 1.45;
}
