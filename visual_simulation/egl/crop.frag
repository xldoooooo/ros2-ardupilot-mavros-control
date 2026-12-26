#version 330
// Layered near-field irradiance, two-sided leaf transmission and a damp lacquer lobe.
in vec3 point, n, lightCoord;
in vec2 uv;
flat in int material;
uniform sampler2D atlas;
uniform sampler2DShadow shadowMap;
uniform vec4 farm;
uniform vec3 rack;
uniform bool noLamps;
uniform float gain;
uniform vec3 eye, body;
out vec4 color;
void main() {
    vec3 albedo = texture(atlas, uv).rgb;
    vec3 V = normalize(eye - point);
    vec3 N = normalize(n);
    if (dot(V, N)<0.) N = -N;
    float lateral = rack.z > 0. ? farm.w-abs(point.y-rack.x) : abs(point.y)-farm.w;
    float side = rack.z > 0. ? sign(rack.x-point.y) : sign(point.y);
    float h = mod(point.z - farm.y + .13, farm.x) - .13;
    float lamp = farm.x - .15 - h;
    float dy = .07 - lateral;
    vec3 L = normalize(vec3(.065, side*dy, max(.04,lamp)));
    float visibility = 1.;
    if (!noLamps && rack.z >= 0. && abs(lightCoord.x-.5)<.5 && abs(lateral)<.46 &&
        lightCoord.z>0. && lightCoord.z<1.) {
        float pcf = 0.;
        vec2 texel = 1. / vec2(textureSize(shadowMap, 0));
        for (int x=-1;x<=1;x++) for (int y=-1;y<=1;y++)
            pcf += texture(shadowMap, lightCoord + vec3(vec2(x,y)*texel,-.010));
        visibility -= (1.-pcf/9.) * smoothstep(0.,.125,.5-abs(lightCoord.x));
    }
    float back = clamp(dot(-N,L),0.,1.);
    float light = (.30 + max(0.,dot(N,L)) + (material==3 ? .47 : .05)*back)
               * (.28+.72*visibility)/(1.+6.*(lamp*lamp+dy*dy));
    vec3 linear = pow(albedo,vec3(2.2));
    // Aisle light leaking through the foliage and indirect sky between fixtures.
    float depth = max(lateral,0.);
    float ao = mix(1.,.66,smoothstep(.02,.34,depth));
    if (material==3) {
        linear *= mix(.76,1.17,smoothstep(-.04,.23,h));
        linear += vec3(.025,.040,.006)*back*visibility;
    }
    vec3 lit = linear * (.47 + .27*max(N.z,0.) + vec3(1.15,1.06,1.12)*light);
    float spec = material==4 ? .45 : material==1 ? .29 : .068;
    lit += spec * visibility * pow(max(0.,dot(N,normalize(L+V))), material==4 ? 52. : 25.);
    lit *= ao;
    if (material==2) lit = linear * 2.0;
    if (noLamps) lit = linear * (.47 + .27*max(N.z,0.));
    vec3 delta = point-body;
    float d = dot(delta.xy,delta.xy);
    if (delta.z < 0.) lit *= 1. - .35*exp(-d/(.046+.024*abs(delta.z)));
    vec3 rgb = pow(max(vec3(0.),lit * gain),vec3(1./2.2));
    color = vec4(min(rgb,.86 + .14*(1.-exp(-max(rgb-.86,vec3(0.))*7.))),1.);
}
