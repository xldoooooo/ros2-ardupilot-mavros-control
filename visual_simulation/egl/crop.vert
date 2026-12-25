#version 330
// ENU metres. Project each bed to its own LED depth slice to avoid cross-tier shadows.
layout(location=0) in vec3 rest;
layout(location=1) in vec3 normal;
layout(location=2) in vec2 atlasUV;
layout(location=3) in vec2 joint;
layout(location=4) in vec4 torsion;
uniform sampler2D windMap;
uniform mat4 clip;
uniform vec3 center, eye;
uniform vec4 farm;
uniform int base;
uniform float fanAngle;
uniform bool isDepth;
out vec3 point, n, lightCoord;
out vec2 uv;
flat out int material;
void main() {
    point = rest + center;
    if (base >= 0) {
        int i = base + int(joint.x);
        vec4 v = texelFetch(windMap, ivec2(i%256, i/256), 0);
        point += joint.y * (v.xyz + v.w * torsion.xyz);
    }
    n = normal;
    if (base == -2) {
        float s = sin(fanAngle), c = cos(fanAngle);
        mat2 spin = mat2(c,s,-s,c);
        point.yz = center.yz + spin * rest.yz;
        n.yz = spin * n.yz;
    }
    material = int(torsion.w);
    uv = atlasUV;
    float tier = base >= 0 ? round((center.z-farm.y-.093)/farm.x)
                           : floor((point.z-farm.y+.13)/farm.x);
    float z = point.z-farm.y-tier* farm.x;
    float strip = tier + step(0.,point.y)*farm.z;
    lightCoord = vec3((point.x-eye.x-.16*z)/4. + .5,
                      (strip + clamp((abs(point.y)-farm.w+.23-.22*z)/.8,.001,.999))/(2.*farm.z),
                      .7 - z/farm.x);
    gl_Position = isDepth ? vec4(lightCoord*2.-1.,1.) : clip*vec4(point,1.);
}
