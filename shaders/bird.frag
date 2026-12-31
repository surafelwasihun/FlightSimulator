#version 330 core

in vec3 vNormal;
in vec3 vColor;
in float vDistance;

uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform vec3 uAmbientColor;
uniform vec3 uFogColor;
uniform float uFogStart;
uniform float uFogEnd;

out vec4 FragColor;

void main() {
    vec3 n = normalize(vNormal);
    if (!gl_FrontFacing) {
        n = -n; // thin two-sided wings
    }
    float ndl = max(dot(n, normalize(uLightDir)), 0.0);
    vec3 lit = vColor * (uAmbientColor + uLightColor * (0.30 + 0.80 * ndl));

    float fog = clamp((vDistance - uFogStart) / max(uFogEnd - uFogStart, 1.0), 0.0, 1.0);
    fog = fog * fog;

    FragColor = vec4(mix(lit, uFogColor, fog), 1.0);
}
