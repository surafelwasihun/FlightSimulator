#version 330 core

in vec3 vTexDir;

uniform samplerCube uSkybox;
uniform vec3 uSunDir;
uniform vec3 uMoonDir;
uniform vec3 uSunColor;
uniform vec3 uSkyZenithColor;
uniform vec3 uSkyHorizonColor;
uniform vec3 uSunColorLin;
uniform vec3 uSkyHorizonColorLin;
uniform vec3 uSkyZenithColorLin;
uniform float uStarVisibility;
uniform float uNightFactor;
uniform float uCloudCoverage;
uniform float uCloudDarkness;
uniform float uLightningFlash;
uniform float uVisibilityMeters;
uniform int uCloudOctaves;
uniform float uTime;

out vec4 FragColor;

vec3 toLinear(vec3 srgb) {
    return pow(max(srgb, vec3(0.0)), vec3(2.2));
}

float hash31(vec3 p) {
    p = fract(p * vec3(443.8975, 397.2973, 491.1871));
    p += dot(p, p.yxz + 19.19);
    return fract((p.x + p.y) * p.z);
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

float fbmClouds(vec2 p, int octaves) {
    float v = 0.0;
    float a = 0.5;
    float norm = 0.0;
    mat2 rot = mat2(0.80, -0.60, 0.60, 0.80);
    for (int i = 0; i < 5; ++i) {
        if (i >= octaves) break;
        v += a * noise2(p);
        norm += a;
        p = rot * (p * 2.04) + vec2(11.3, 7.7);
        a *= 0.5;
    }
    return v / max(norm, 0.001);
}

vec3 computeStarfield(vec3 dir, float scale) {
    vec3 grid = dir * scale;
    vec3 cell = floor(grid);
    vec3 f = fract(grid) - 0.5;

    float rnd = hash31(cell);
    if (rnd < 0.966) return vec3(0.0);

    vec3 jitter = vec3(hash31(cell + 1.1), hash31(cell + 2.3), hash31(cell + 3.7)) - 0.5;
    float dist = length(f - jitter * 0.45);
    float starPoint = smoothstep(0.18, 0.02, dist);

    float twinkle = 0.72 + 0.28 * sin(uTime * (2.4 + rnd * 4.2) + rnd * 50.0);
    vec3 starColor = mix(toLinear(vec3(1.0, 0.86, 0.70)), toLinear(vec3(0.75, 0.88, 1.0)), fract(rnd * 37.0));
    return starColor * starPoint * twinkle * 2.8;
}

void main() {
    vec3 dir = normalize(vTexDir);
    vec3 sunDir = normalize(uSunDir);
    vec3 moonDir = normalize(uMoonDir);

    vec3 zenithLin  = uSkyZenithColorLin;
    vec3 horizonLin = uSkyHorizonColorLin;
    vec3 sunColLin  = uSunColorLin;

    // Rayleigh-like zenith to horizon scattering dome blended subtly with cubemap sky
    vec3 cubeSky = texture(uSkybox, dir).rgb;
    float upCurve = pow(max(dir.y, 0.0), 0.52);
    vec3 rayleighSky = mix(horizonLin, zenithLin, smoothstep(0.0, 0.72, upCurve));

    // Directional solar atmospheric warmth & rich golden-amber sunset sector glow
    float sunDot = max(dot(dir, sunDir), 0.0);
    float hgPhase = pow(sunDot, 3.0) * 0.42 + pow(sunDot, 16.0) * 0.56;
    float twilightMask = smoothstep(-0.15, 0.25, sunDir.y) * (1.0 - smoothstep(0.18, 0.55, sunDir.y));
    vec3 sunScatterTint = mix(sunColLin, toLinear(vec3(1.0, 0.46, 0.14)), twilightMask * 0.78);
    rayleighSky += sunScatterTint * hgPhase * (1.0 - smoothstep(0.0, 0.48, max(dir.y, 0.0))) * (1.0 - uNightFactor * 0.82);

    vec3 dayBase = mix(rayleighSky, cubeSky * 0.42 + rayleighSky * 0.58, 0.22);
    vec3 skyColor = mix(dayBase, rayleighSky, clamp(uNightFactor * 0.90 + uCloudDarkness * 0.62, 0.0, 1.0));

    // High-altitude wispy cirrus ice-crystal streaks (non-repeating domain-warped filaments)
    float skyCloudOccl = 0.0;
    if (dir.y > 0.02 && uCloudCoverage > 0.02) {
        vec2 cirrusUv = dir.xz / (dir.y + 0.24) * vec2(0.55, 1.65) + vec2(uTime * 0.0045, uTime * 0.0020);
        float cStr = fbmClouds(cirrusUv + vec2(fbmClouds(cirrusUv * 0.85, 2) * 0.75), max(2, min(uCloudOctaves, 3)));
        float cirrusAlpha = smoothstep(0.54, 0.82, cStr) * smoothstep(0.02, 0.26, dir.y) * (0.34 * (1.0 - uCloudDarkness * 0.65));
        if (cirrusAlpha > 0.003) {
            vec3 cirrusTint = mix(vec3(0.92, 0.95, 1.00), sunScatterTint, 0.35 + 0.45 * twilightMask) * mix(1.0, 0.14, uNightFactor);
            skyColor = mix(skyColor, cirrusTint, cirrusAlpha);
        }
    }

    // Domain-warped lower cumulus anvil deck with silver/golden forward scatter & directional shading
    if (dir.y > 0.01 && uCloudCoverage > 0.01) {
        vec2 windDrift = vec2(uTime * 0.0085, uTime * 0.0042);
        vec2 rawUv = dir.xz / (dir.y + 0.15) * 1.10 + windDrift;
        vec2 warpVec = vec2(noise2(rawUv * 0.65 + 3.1), noise2(rawUv * 0.65 - 7.4)) * 0.48;
        vec2 domeUv = rawUv + warpVec;
        int oct = clamp(uCloudOctaves, 2, 5);
        float cBase = fbmClouds(domeUv, oct);
        float threshold = mix(0.60, 0.27, clamp(uCloudCoverage, 0.0, 1.0));

        // Skip expensive detail & self-shadow noise passes on clear blue gaps between clouds
        if (cBase > threshold - 0.14) {
            int subOct = max(2, oct - 1);
            float cDetail = fbmClouds(domeUv * 2.25 + vec2(4.7, -2.3), subOct);
            float cNoise = mix(cBase, cDetail, 0.32);

            float cloudAlpha = smoothstep(threshold, threshold + 0.21, cNoise) *
                               smoothstep(0.01, 0.15, dir.y) *
                               clamp(uCloudCoverage * 1.18, 0.0, 0.97);
            skyCloudOccl = cloudAlpha;

            if (cloudAlpha > 0.002) {
                vec2 sunStep = sunDir.xz / max(abs(sunDir.y) + 0.35, 0.35) * 0.065;
                float sunOccl = clamp((cNoise - fbmClouds(domeUv + sunStep, min(subOct, 2))) * 3.1 + 0.5, 0.0, 1.0);

                vec3 cloudTop = mix(vec3(0.956, 0.978, 1.000), sunColLin * 0.95, 0.32 + 0.38 * twilightMask);
                vec3 cloudBot = mix(vec3(0.082, 0.112, 0.181), horizonLin * 0.72, 0.35);
                const vec3 stormDark = vec3(0.013, 0.018, 0.032);
                vec3 cloudLit = mix(cloudBot, cloudTop, clamp(sunOccl * 0.82 + dir.y * 0.25, 0.0, 1.0));
                cloudLit = mix(cloudLit, stormDark, clamp(uCloudDarkness * 0.85, 0.0, 0.92));

                float silverRim = pow(sunDot, 10.0) * (1.0 - cloudAlpha * 0.55) * (1.0 - uNightFactor);
                cloudLit += sunColLin * silverRim * 0.90 * (1.0 - uCloudDarkness * 0.65);

                cloudLit *= mix(1.0, 0.16, uNightFactor);
                cloudLit += vec3(0.531, 0.699, 1.000) * uLightningFlash * (0.65 + 0.95 * cNoise);

                skyColor = mix(skyColor, cloudLit, cloudAlpha);
            }
        }
    }

    // Crisp twinkling stars above twilight haze (skip when dense cloud overcast hides sky)
    if (uStarVisibility > 0.01 && dir.y > 0.02 && skyCloudOccl < 0.88) {
        float horizonFade = smoothstep(0.02, 0.25, dir.y);
        float clearMask = clamp(1.0 - uCloudCoverage * 0.88, 0.06, 1.0) * (1.0 - skyCloudOccl);
        if (horizonFade * clearMask * uStarVisibility > 0.02) {
            vec3 stars = computeStarfield(dir, 185.0) * 1.15;
            skyColor += stars * (uStarVisibility * horizonFade * clearMask);
        }
    }

    // Solar HDR disc + Mie glare (feeds ACES Filmic & optional bloom cleanly)
    float sunAbove = smoothstep(-0.06, 0.12, sunDir.y);
    float visAtten = smoothstep(450.0, 2200.0, uVisibilityMeters);
    float sunClear = clamp(1.0 - uCloudDarkness * 0.88, 0.08, 1.0) * visAtten;
    float corona = pow(sunDot, 16.0) * 0.32 + pow(sunDot, 140.0) * 0.85;
    float disc   = smoothstep(0.99925, 0.99972, sunDot) * 4.2;
    skyColor += sunColLin * (corona + disc) * sunAbove * sunClear;

    // Lunar disc & cool silver halo
    float moonAbove = smoothstep(-0.05, 0.15, moonDir.y);
    float moonClear = clamp(1.0 - uCloudCoverage * 0.82, 0.12, 1.0) * visAtten;
    float moonCos = max(dot(dir, moonDir), 0.0);
    float moonHalo = pow(moonCos, 48.0) * 0.18;
    float moonDisc = smoothstep(0.99945, 0.99974, moonCos) * 1.45;
    skyColor += toLinear(vec3(0.82, 0.90, 1.0)) * (moonHalo + moonDisc) * uStarVisibility * moonAbove * moonClear;

    // Horizon aerial-perspective blend preserving golden sunset scatter beam in the sun azimuth
    float fogBand = 1.0 - smoothstep(-0.05, 0.12, dir.y);
    vec3 fogHorizon = mix(horizonLin, sunScatterTint * 0.85, hgPhase * twilightMask * 0.72 * (1.0 - uNightFactor * 0.85));
    skyColor = mix(skyColor, fogHorizon, fogBand * 0.94);

    FragColor = vec4(skyColor, 1.0);
}
