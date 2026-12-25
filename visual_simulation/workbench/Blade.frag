// Integrate a rotating three-blade mask over the observer shutter, in radians.
VARYING vec2 disc;
float coverage(float angle, float width) {
    float period = 2.0943951;
    float phase = angle + width*.5;
    return floor(phase / period) * width + min(mod(phase,period),width);
}
void MAIN() {
    float r = length(disc);
    if (r > 1. || r < .12) discard;
    float a = atan(disc.y,disc.x);
    float chord = mix(.137, .065, smoothstep(.38,1.,r)) / r;
    float swept = coverage(a+exposure*.5,chord)-coverage(a-exposure*.5,chord);
    vec3 tint = mix(vec3(.017,.023,.030),vec3(.11,.12,.13),smoothstep(.91,.95,r));
    FRAGCOLOR = vec4(tint,mask * swept / max(.001,exposure));
}
