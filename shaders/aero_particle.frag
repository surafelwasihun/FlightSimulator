#version 330 core

in vec2 vUV;
in vec3 vColor;
in float vAlpha;
in float vKind;
in float vSeed;
in float vFog;

out vec4 FragColor;

uniform float uNight;

void main() {
    vec2 p = vUV;
    float r = length(p);
    float shape;

    if (vKind < 0.5) {
        // Wingtip vortex: soft wisp with a swirling internal structure.
        float ang = atan(p.y, p.x + 1e-5);
        float swirl = 0.55 + 0.45 * sin(ang * 3.0 + vSeed * 6.2831);
        shape = (1.0 - smoothstep(0.15, 1.0, r)) * swirl;
    } else if (vKind < 1.5) {
        // Contrail: soft persistent puff.
        float k = 1.0 - smoothstep(0.0, 1.0, r);
        shape = k * k;
    } else if (vKind < 2.5) {
        // Wing condensation sheet: thin horizontal vapor band.
        shape = (1.0 - smoothstep(0.25, 1.0, abs(p.y))) *
                (1.0 - smoothstep(0.20, 1.0, abs(p.x)));
    } else if (vKind < 3.5) {
        // Airflow streak: faint elongated trace.
        shape = (1.0 - smoothstep(0.0, 1.0, r)) * 0.60;
    } else if (vKind < 4.5) {
        // M61 tracer core with a narrow, hard-edged luminous streak.
        shape = (1.0 - smoothstep(0.10, 0.72, abs(p.x))) *
                (1.0 - smoothstep(0.45, 1.0, abs(p.y)));
    } else if (vKind < 5.5) {
        // Short radial muzzle flash with a brighter centre and tapered rays.
        float ang = atan(p.y, p.x);
        float rays = 0.55 + 0.45 * pow(abs(cos(ang * 4.0)), 8.0);
        shape = (1.0 - smoothstep(0.18, 1.0, r)) * rays;
    } else if (vKind < 6.5) {
        // Incandescent flare core: white-hot centre with a compact orange edge.
        float core = 1.0 - smoothstep(0.02, 0.72, r);
        float lobe = 0.78 + 0.22 * abs(cos(atan(p.y, p.x) * 3.0 + vSeed * 6.2831));
        shape = core * lobe;
    } else if (vKind < 7.5) {
        // Soft, broad halo around the burning flare.
        shape = pow(1.0 - smoothstep(0.02, 1.0, r), 1.7);
    } else if (vKind < 8.5) {
        // Reflective chaff strips flash as small rotating diamond glints.
        float diamond = 1.0 - smoothstep(0.05, 1.0, abs(p.x) + abs(p.y));
        float crossGlint = max(1.0 - smoothstep(0.0, 0.14, abs(p.x)),
                               1.0 - smoothstep(0.0, 0.14, abs(p.y)));
        shape = max(diamond * 0.70, crossGlint * (1.0 - smoothstep(0.56, 1.0, r)) * 0.52);
    } else if (vKind < 9.5) {
        // Simulated seeker body and its short red-hot exhaust streak.
        shape = (1.0 - smoothstep(0.10, 0.68, abs(p.x))) *
                (1.0 - smoothstep(0.48, 1.0, abs(p.y)));
    } else if (vKind < 10.5) {
        // Missile motor plume: white-hot core with a long tapered flame.
        float core = 1.0 - smoothstep(0.10, 0.80, abs(p.x));
        float taper = 1.0 - smoothstep(0.30, 1.0, abs(p.y) + abs(p.x) * 0.55);
        shape = core * taper;
    } else {
        // Missile exhaust smoke: soft billowing puff.
        float k = 1.0 - smoothstep(0.0, 1.0, r);
        shape = k * k;
    }

    float a = vAlpha * vFog * shape;
    if (a < 0.003) discard;

    bool emissive = vKind >= 4.0 && vKind < 10.5;
    vec3 col = vColor * (emissive ? 1.0 : mix(1.0, 0.38, clamp(uNight, 0.0, 1.0)));
    FragColor = vec4(col * a, a); // premultiplied alpha blend
}
