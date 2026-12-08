#version 330 core

in vec3 vWorldPos;
in vec2 vFlowCoord;

uniform vec3 uCameraPos;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform vec3 uSkyHorizonColor;
uniform float uAircraftAltitude;
uniform float uMistOpacity;
uniform float uTime;

out vec4 FragColor;

vec3 toLinear(vec3 srgb) {
    return pow(max(srgb, vec3(0.0)), vec3(2.2));
}

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float valueNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

void main() {
    vec2 flowUv = vFlowCoord + vec2(uTime * 0.008, -uTime * 0.004);
    float n = valueNoise(flowUv) * 0.56 + valueNoise(flowUv * 2.3 + 5.1) * 0.30 + valueNoise(flowUv * 5.2 - 3.4) * 0.14;

    float dist = length(vWorldPos.xz - uCameraPos.xz);
    float ringFade = smoothstep(320.0, 1450.0, dist) * (1.0 - smoothstep(2300.0, 3600.0, dist));
    float altScale = clamp(1.0 - uAircraftAltitude / 1150.0, 0.22, 1.0);

    vec3 horizonLin = toLinear(uSkyHorizonColor);
    vec3 sunColLin  = toLinear(min(uSunColor, vec3(1.0)));

    vec3 rayDir = normalize(vWorldPos - uCameraPos);
    float sunGlow = pow(max(dot(rayDir, normalize(uSunDir)), 0.0), 4.0);
    vec3 mistColor = mix(horizonLin, sunColLin, sunGlow * 0.35);

    float alpha = smoothstep(0.36, 0.84, n) * ringFade * altScale * clamp(uMistOpacity, 0.04, 0.72);
    FragColor = vec4(mistColor, alpha);
}
