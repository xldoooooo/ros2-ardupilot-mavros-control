// Packed float attributes are read once. Bindings survive material and mesh instancing.
VARYING vec3 metres;
VARYING float surface;
void MAIN() {
    if (firstJoint >= 0) {
        int key = firstJoint + int(UV1.x);
        vec4 motion = texelFetch(windMap, ivec2(key % 256, key / 256), 0);
        VERTEX += UV1.y * (vec3(motion.x, motion.z, -motion.y) + COLOR.xyz * motion.w);
    }
    metres = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz * .01;
    surface = COLOR.w;
}
