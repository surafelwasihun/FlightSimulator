#version 330 core

in vec2 vUV;

uniform sampler2D uHdrScene;
uniform vec2 uTexelSize;
uniform float uExposure;
uniform vec3 uSunTint;
uniform float uGlareStrength;
uniform bool uBloomEnabled;

out vec4 FragColor;

vec3 acesFilmic(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 brightSample(vec2 uv) {
    vec3 col = texture(uHdrScene, uv).rgb;
    float lum = dot(col, vec3(0.2126, 0.7152, 0.0722));
    return max(col - vec3(0.92), vec3(0.0)) * smoothstep(0.85, 2.2, lum);
}

void main() {
    vec3 hdr = texture(uHdrScene, vUV).rgb;

    if (uBloomEnabled) {
        // Fast 5-tap bloom halo for sun disc, airport ALS strobes, aircraft exhaust & night windows
        vec2 t1 = uTexelSize * 3.0;
        vec2 t2 = uTexelSize * 6.5;
        vec3 bloom = brightSample(vUV) * 0.28;
        bloom += (brightSample(vUV + vec2( t1.x,  t1.y)) +
                  brightSample(vUV + vec2(-t1.x, -t1.y)) +
                  brightSample(vUV + vec2(-t2.x,  t2.y)) +
                  brightSample(vUV + vec2( t2.x, -t2.y))) * 0.16;
        hdr += bloom * (0.45 + 0.35 * uGlareStrength) * mix(vec3(1.0), uSunTint, 0.25);
    }

    vec3 mapped = acesFilmic(hdr * uExposure);
    // Crisp display gamma encoding with gentle filmic micro-contrast S-curve
    vec3 srgb = pow(mapped, vec3(1.0 / 2.2));
    vec3 sCurve = srgb * srgb * (3.0 - 2.0 * srgb);
    srgb = mix(srgb, sCurve, 0.16);
    FragColor = vec4(srgb, 1.0);
}
