#version 330 core

in vec2 vQuadUv;
in float vSeed;
in float vDensity;
in float vDistFade;
in float vSunHeightBias;
in vec3 vWorldPos;

uniform vec3 uCameraPos;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform vec3 uSkyHorizonColor;
uniform vec3 uSkyZenithColor;
uniform float uCloudDarkness;
uniform float uNightFactor;
uniform float uLightningFlash;
uniform float uVisibilityMeters;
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

float noise2(vec2 p) {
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
    if (vDistFade < 0.01) discard;

    // Fluffy cumulus flat-bottomed lobe profile modulated by multi-octave billow detail
    vec2 stretched = vec2(vQuadUv.x, (vQuadUv.y > 0.0) ? (vQuadUv.y * 0.92) : (vQuadUv.y * 1.48));
    float radial = length(stretched);
    if (radial > 1.02) discard;

    vec2 nUv = vQuadUv * 2.45 + vec2(vSeed * 19.7, vSeed * 7.3) + vec2(uTime * 0.012, 0.0);
    float billow = noise2(nUv) * 0.65 + noise2(nUv * 2.25 + 4.3) * 0.35;
    float edgeMask = 1.0 - smoothstep(0.32, 0.96, radial + (billow - 0.5) * 0.34);
    float alpha = edgeMask * vDensity * vDistFade * 0.66;
    if (alpha < 0.012) discard;

    vec3 rayDir = normalize(vWorldPos - uCameraPos);
    float sunAlign = max(dot(rayDir, normalize(uSunDir)), 0.0);

    vec3 sunColLin  = toLinear(min(uSunColor, vec3(1.0))) * max(max(uSunColor.r, max(uSunColor.g, uSunColor.b)), 1.0);
    vec3 horizonLin = toLinear(uSkyHorizonColor);
    vec3 zenithLin  = toLinear(uSkyZenithColor);

    float lightProfile = clamp(vSunHeightBias * 0.78 + billow * 0.30, 0.0, 1.0);
    vec3 litCrown = mix(vec3(0.95, 0.97, 1.00), sunColLin * 1.06, 0.36);
    vec3 coolBase = mix(zenithLin * 0.48 + vec3(0.09, 0.12, 0.18), horizonLin * 0.65, 0.45);
    vec3 cloudCol = mix(coolBase, litCrown, lightProfile);

    // Storm thickening + silver forward scatter rim + night moonlight attenuation
    const vec3 stormSlate = vec3(0.025, 0.032, 0.048);
    cloudCol = mix(cloudCol, stormSlate, clamp(uCloudDarkness * 0.82, 0.0, 0.88));
    float silverRim = pow(sunAlign, 8.0) * (1.0 - edgeMask * 0.45) * (1.0 - uNightFactor);
    cloudCol += sunColLin * silverRim * 0.65 * (1.0 - uCloudDarkness * 0.60);
    cloudCol *= mix(1.0, 0.18, uNightFactor);
    cloudCol += toLinear(vec3(0.68, 0.82, 1.0)) * uLightningFlash * (0.45 + 0.75 * billow);

    // Aerial perspective matching terrain/city far horizon blend
    float dist = length(vWorldPos - uCameraPos);
    float fogMix = 1.0 - exp(-pow(dist / max(uVisibilityMeters * 1.35, 350.0), 1.65));
    cloudCol = mix(cloudCol, horizonLin, clamp(fogMix * 0.88, 0.0, 0.94));

    FragColor = vec4(cloudCol, clamp(alpha, 0.0, 0.82));
}
