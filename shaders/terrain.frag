#version 330 core

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vTexCoord;
in vec3 vBiomeColor;

uniform sampler2D uTexSand;
uniform sampler2D uTexGrass;
uniform sampler2D uTexRock;
uniform sampler2D uTexSnow;
uniform sampler2DArrayShadow uShadowMap;

uniform vec3 uCameraPos;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform vec3 uAmbientColor;
uniform vec3 uSkyHorizonColor;
uniform vec3 uSkyZenithColor;
uniform vec3 uSunColorLin;
uniform vec3 uAmbientColorLin;
uniform vec3 uSkyHorizonColorLin;
uniform vec3 uSkyZenithColorLin;
uniform float uAircraftAltitude;
uniform float uVisibilityMeters;
uniform float uWeatherWetness;
uniform float uWeatherSnowCover;
uniform float uCloudCoverage;
uniform float uTime;
uniform float uWaterLevel;
uniform bool uIsWater;
uniform vec2 uTerrainWorldOffset;

uniform int uCascadeCount;
uniform int uShadowPcfTaps;
uniform float uShadowStrength;
uniform float uShadowTexelSize;
uniform float uShadowMaxDistSq;
uniform mat4 uLightViewProj[3];
uniform vec3 uCascadeCenters[3];
uniform float uCascadeRadii[3];

uniform vec3 uAcLandPosL;
uniform vec3 uAcLandPosR;
uniform vec3 uAcLandDir;
uniform vec3 uAcLandColor;
uniform vec3 uAcTaxiPos;
uniform vec3 uAcTaxiDir;
uniform vec3 uAcTaxiColor;
uniform vec3 uAcStandPos;
uniform vec3 uAcStandColor;
uniform int uAcLightMask;
uniform vec4 uAcLightBound;

out vec4 FragColor;

vec3 toLinear(vec3 srgb) {
    return pow(max(srgb, vec3(0.0)), vec3(2.2));
}

vec3 evalAircraftSpot(vec3 worldPos, vec3 normal, vec3 viewDir, vec3 albedo, float specPow, float specStr,
                      vec3 lightPos, vec3 lightDir, vec3 lightCol, float cosInner, float cosOuter, float maxRange) {
    vec3 delta = worldPos - lightPos;
    if (dot(delta, lightDir) <= 0.0) return vec3(0.0);
    float d2 = dot(delta, delta);
    if (d2 > maxRange * maxRange || d2 < 0.04) return vec3(0.0);
    float invD = inversesqrt(d2);
    float d = d2 * invD;
    vec3 toSurf = delta * invD;
    float theta = dot(toSurf, lightDir);
    float cone = smoothstep(cosOuter, cosInner, theta);
    if (cone <= 0.0001) return vec3(0.0);
    float atten = (1.0 / (1.0 + 0.0055 * d + 0.000042 * d2)) * smoothstep(maxRange, maxRange * 0.45, d);
    vec3 L = -toSurf;
    float ndl = max(dot(normal, L), 0.0);
    // Account cleanly for shallow landing/taxiway grazing angles ahead of nose
    float surfTerm = max(ndl, 0.34 * smoothstep(-0.15, 0.45, normal.y));
    float sp = 0.0;
    if (specStr > 0.08) {
        vec3 H = normalize(L + viewDir);
        sp = pow(max(dot(normal, H), 0.0), specPow) * specStr * (1.0 + uWeatherWetness * 1.45);
    }
    vec3 litAlbedo = max(albedo, vec3(0.095));
    return lightCol * cone * atten * (litAlbedo * surfTerm + vec3(sp));
}

vec3 computeAircraftExteriorLighting(vec3 worldPos, vec3 normal, vec3 viewDir, vec3 albedo, float specPow, float specStr) {
    if (uAcLightMask == 0) return vec3(0.0);
    vec3 bDelta = worldPos - uAcLightBound.xyz;
    if (dot(bDelta, bDelta) > uAcLightBound.w) return vec3(0.0);

    vec3 acc = vec3(0.0);
    if ((uAcLightMask & 1) != 0) {
        // Beyond 55m twin wing-root beams overlap nearly identically; evaluate one combined far beam at half ALU cost
        vec3 midPos = 0.5 * (uAcLandPosL + uAcLandPosR);
        vec3 dMid = worldPos - midPos;
        if (dot(dMid, dMid) < 55.0 * 55.0) {
            acc += evalAircraftSpot(worldPos, normal, viewDir, albedo, specPow, specStr,
                                    uAcLandPosL, uAcLandDir, uAcLandColor, 0.962, 0.875, 620.0);
            acc += evalAircraftSpot(worldPos, normal, viewDir, albedo, specPow, specStr,
                                    uAcLandPosR, uAcLandDir, uAcLandColor, 0.962, 0.875, 620.0);
        } else {
            acc += evalAircraftSpot(worldPos, normal, viewDir, albedo, specPow, specStr,
                                    midPos, uAcLandDir, uAcLandColor * 1.94, 0.960, 0.872, 620.0);
        }
    }
    if ((uAcLightMask & 2) != 0) {
        acc += evalAircraftSpot(worldPos, normal, viewDir, albedo, specPow, specStr,
                                uAcTaxiPos, uAcTaxiDir, uAcTaxiColor, 0.900, 0.720, 220.0);
    }
    if ((uAcLightMask & 4) != 0) {
        vec3 dVec = worldPos - uAcStandPos;
        float d2 = dot(dVec, dVec);
        if (d2 < 85.0 * 85.0 && d2 > 0.04) {
            float d = sqrt(d2);
            float att = (1.0 / (1.0 + 0.045 * d + 0.0018 * d2)) * smoothstep(85.0, 32.0, d);
            vec3 L = -dVec / d;
            float nTerm = max(dot(normal, L) * 0.75 + 0.25, 0.12);
            acc += uAcStandColor * att * (albedo * nTerm);
        }
    }
    return acc;
}

float hash21(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

vec2 hash22(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * vec3(0.1031, 0.1030, 0.0973));
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.xx + p3.yz) * p3.zy);
}

float worldNoisePeriodic(vec2 p, float period) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    vec2 i00 = mod(i, period);
    vec2 i10 = mod(i + vec2(1.0, 0.0), period);
    vec2 i01 = mod(i + vec2(0.0, 1.0), period);
    vec2 i11 = mod(i + vec2(1.0, 1.0), period);
    float a = hash21(i00);
    float b = hash21(i10);
    float c = hash21(i01);
    float d = hash21(i11);
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float worldBiomeFbm(vec2 worldXZ) {
    float n1 = worldNoisePeriodic(worldXZ * (1.0 / 512.0), 16.0);
    float n2 = worldNoisePeriodic(worldXZ * (1.0 / 128.0) + vec2(3.7, 1.9), 64.0);
    return n1 * 0.62 + n2 * 0.38;
}

// Stochastic anti-tiling sample: breaks up macro grid repetition while staying seamless across chunk seams
vec3 sampleAntiTile(sampler2D tex, vec2 uv) {
    vec2 i = floor(uv);
    vec2 f = fract(uv);
    vec2 w = f * f * (3.0 - 2.0 * f);

    vec2 off00 = hash22(i) * 0.65;
    vec2 off10 = hash22(i + vec2(1.0, 0.0)) * 0.65;
    vec2 off01 = hash22(i + vec2(0.0, 1.0)) * 0.65;
    vec2 off11 = hash22(i + vec2(1.0, 1.0)) * 0.65;

    // Preserves crisp anisotropic derivatives cleanly using regular UV gradients
    vec2 dx = dFdx(uv);
    vec2 dy = dFdy(uv);
    vec3 s00 = textureGrad(tex, uv + off00, dx, dy).rgb;
    vec3 s10 = textureGrad(tex, uv + off10, dx, dy).rgb;
    vec3 s01 = textureGrad(tex, uv + off01, dx, dy).rgb;
    vec3 s11 = textureGrad(tex, uv + off11, dx, dy).rgb;
    return mix(mix(s00, s10, w.x), mix(s01, s11, w.x), w.y);
}

vec3 sampleMultiScale(sampler2D tex, vec2 uv, bool nearDetail) {
    if (!nearDetail) {
        // Beyond 580m mipmapping removes high-frequency micro/tiling detail; 2 taps preserve color identically
        vec3 midSample   = texture(tex, uv * 22.0).rgb;
        vec3 macroSample = texture(tex, uv * 5.0).rgb;
        return midSample * 0.45 + macroSample * 0.55;
    }
    // Integer spatial frequencies on [0..1] chunk UVs stay watertight across chunk borders
    vec3 microSample = texture(tex, uv * 88.0).rgb;
    vec3 midSample   = texture(tex, uv * 22.0).rgb;
    vec3 macroSample = sampleAntiTile(tex, uv * 5.0);
    return microSample * 0.34 + midSample * 0.38 + macroSample * 0.28;
}

vec3 sampleRockTriplanar(sampler2D tex, vec2 uv, vec3 worldPos, vec3 nrm, bool nearDetail) {
    vec3 flatSample = sampleMultiScale(tex, uv, nearDetail);
    if (nrm.y > 0.90) {
        return flatSample;
    }
    vec3 blendW = abs(nrm);
    blendW = pow(blendW, vec3(3.0));
    blendW /= max(blendW.x + blendW.y + blendW.z, 0.0001);

    // Camera-relative world XZ/Y rock strata projections eliminate vertical cliff UV stretch
    vec3 sideX = nearDetail
        ? (texture(tex, worldPos.zy * 0.022).rgb * 0.55 + texture(tex, worldPos.zy * 0.072).rgb * 0.45)
        : texture(tex, worldPos.zy * 0.022).rgb;
    vec3 sideZ = nearDetail
        ? (texture(tex, worldPos.xy * 0.022).rgb * 0.55 + texture(tex, worldPos.xy * 0.072).rgb * 0.45)
        : texture(tex, worldPos.xy * 0.022).rgb;
    return flatSample * blendW.y + sideX * blendW.x + sideZ * blendW.z;
}

float sampleCascadePCF(int layer, vec3 projCoords, float bias) {
    float texel = max(uShadowTexelSize, 1.0 / 2048.0);
    float cmpZ = clamp(projCoords.z - bias, 0.0, 0.9999);
    if (uShadowPcfTaps <= 1) {
        return texture(uShadowMap, vec4(projCoords.xy, float(layer), cmpZ));
    }

    const vec2 kPoisson9[9] = vec2[9](
        vec2( 0.00,  0.00),
        vec2(-0.82, -0.45),
        vec2( 0.84, -0.40),
        vec2(-0.36,  0.86),
        vec2( 0.48,  0.80),
        vec2(-0.92,  0.34),
        vec2( 0.90,  0.30),
        vec2(-0.18, -0.92),
        vec2( 0.25, -0.88)
    );
    float spread = (layer == 0) ? 1.25 : ((layer == 1) ? 1.45 : 1.70);
    int taps = min(uShadowPcfTaps, 9);
    float sum = 0.0;
    for (int i = 0; i < taps; ++i) {
        vec2 off = kPoisson9[i] * texel * spread;
        sum += texture(uShadowMap, vec4(projCoords.xy + off, float(layer), cmpZ));
    }
    return sum / float(taps);
}

float computeShadowFactor(vec3 worldPos, vec3 normal, vec3 sunDir) {
    if (uCascadeCount <= 0 || uShadowStrength <= 0.001) {
        return 1.0;
    }

    float nDotL = max(dot(normal, sunDir), 0.0);
    vec3 samplePos = worldPos + normal * 0.16;

    vec4 clip0 = uLightViewProj[0] * vec4(samplePos, 1.0);
    vec3 ndc0  = clip0.xyz / clip0.w;
    vec3 proj0 = ndc0 * 0.5 + 0.5;
    float margin0 = max(abs(ndc0.x), abs(ndc0.y));
    if (margin0 < 0.95 && proj0.z > 0.01 && proj0.z < 0.99) {
        float bias0 = max(0.0012 * (1.0 - nDotL), 0.00028);
        float sh0 = sampleCascadePCF(0, proj0, bias0);
        if (margin0 > 0.80) {
            float t = smoothstep(0.80, 0.95, margin0);
            if (uCascadeCount >= 2) {
                vec4 clip1 = uLightViewProj[1] * vec4(samplePos, 1.0);
                vec3 proj1 = (clip1.xyz / clip1.w) * 0.5 + 0.5;
                float sh1 = sampleCascadePCF(1, proj1, bias0 * 1.95);
                sh0 = mix(sh0, sh1, t);
            } else {
                sh0 = mix(sh0, 1.0, t);
            }
        }
        return mix(1.0, sh0, uShadowStrength);
    }

    if (uCascadeCount >= 2) {
        vec4 clip1 = uLightViewProj[1] * vec4(samplePos, 1.0);
        vec3 ndc1  = clip1.xyz / clip1.w;
        vec3 proj1 = ndc1 * 0.5 + 0.5;
        float margin1 = max(abs(ndc1.x), abs(ndc1.y));
        if (margin1 < 0.95 && proj1.z > 0.01 && proj1.z < 0.99) {
            float bias1 = max(0.0012 * (1.0 - nDotL), 0.00028) * 1.95;
            float sh1 = sampleCascadePCF(1, proj1, bias1);
            if (margin1 > 0.80) {
                float t = smoothstep(0.80, 0.95, margin1);
                if (uCascadeCount >= 3) {
                    vec4 clip2 = uLightViewProj[2] * vec4(samplePos, 1.0);
                    vec3 proj2 = (clip2.xyz / clip2.w) * 0.5 + 0.5;
                    float sh2 = sampleCascadePCF(2, proj2, bias1 * 1.48);
                    sh1 = mix(sh1, sh2, t);
                } else {
                    sh1 = mix(sh1, 1.0, t);
                }
            }
            return mix(1.0, sh1, uShadowStrength);
        }
    }

    if (uCascadeCount >= 3) {
        vec4 clip2 = uLightViewProj[2] * vec4(samplePos, 1.0);
        vec3 ndc2  = clip2.xyz / clip2.w;
        vec3 proj2 = ndc2 * 0.5 + 0.5;
        float margin2 = max(abs(ndc2.x), abs(ndc2.y));
        if (margin2 < 0.95 && proj2.z > 0.01 && proj2.z < 0.99) {
            float bias2 = max(0.0012 * (1.0 - nDotL), 0.00028) * 2.90;
            float sh2 = sampleCascadePCF(2, proj2, bias2);
            if (margin2 > 0.80) {
                sh2 = mix(sh2, 1.0, smoothstep(0.80, 0.95, margin2));
            }
            return mix(1.0, sh2, uShadowStrength);
        }
    }
    return 1.0;
}

vec3 applyAtmosphericFog(vec3 surfaceColor, vec3 worldPos, float dist, vec3 rayDir, vec3 zenithLin, vec3 horizonLin, vec3 sunColorLin, vec3 sunDir) {
    float visMeters = max(uVisibilityMeters, 150.0);
    float altFactor = clamp(1.0 - uAircraftAltitude / 1800.0, 0.34, 1.0);
    float clearFactor = smoothstep(1400.0, 3600.0, visMeters);
    float baseDensity = (mix(1.74, 0.78, clearFactor) / visMeters) * mix(0.48, 1.0, altFactor);

    float valleyMist = exp(-max(worldPos.y, 0.0) * 0.012) * mix(0.32, 0.07, clearFactor) * altFactor;
    float density = baseDensity * (1.0 + valleyMist);

    float fogFactor = 1.0 - exp(-pow(dist * density, 1.75));
    fogFactor = clamp(fogFactor, 0.0, 1.0);

    float sunAlign = pow(max(dot(rayDir, sunDir), 0.0), 6.0);
    float aerialBlue = smoothstep(750.0, 3200.0, dist) * 0.28 * clearFactor;
    vec3 skyMist = mix(horizonLin, zenithLin * 0.50 + horizonLin * 0.50, aerialBlue);
    vec3 scatterColor = mix(skyMist, sunColorLin * 0.68 + skyMist * 0.32, sunAlign * 0.32);
    return mix(surfaceColor, scatterColor, fogFactor);
}

void main() {
    vec3 sunDir = normalize(uSunDir);
    vec3 toCam = uCameraPos - vWorldPos;
    float fragDistSq = dot(toCam, toCam);
    float fragDist = sqrt(max(fragDistSq, 1e-8));
    vec3 viewDir = toCam / fragDist;
    vec3 rayDir = -viewDir;

    vec3 sunColorLin = uSunColorLin;
    vec3 ambientLin  = uAmbientColorLin;
    vec3 horizonLin  = uSkyHorizonColorLin;
    vec3 zenithLin   = uSkyZenithColorLin;

    if (uIsWater) {
        // Multi-directional periodic ripples across chunk UVs (seamless + animated)
        const float twoPi = 6.2831853;
        float w1 = sin((vTexCoord.x * 9.0  + vTexCoord.y * 5.0)  * twoPi + uTime * 1.35);
        float w2 = cos((vTexCoord.y * 11.0 - vTexCoord.x * 7.0)  * twoPi - uTime * 1.05);
        float w3 = sin((vTexCoord.x * 26.0 - vTexCoord.y * 23.0) * twoPi + uTime * 2.15);
        float w4 = cos((vTexCoord.x * 41.0 + vTexCoord.y * 37.0) * twoPi - uTime * 2.75);
        vec3 waterNormal = normalize(vec3(
            w1 * 0.016 + w3 * 0.010 + w4 * 0.006,
            1.0,
            w2 * 0.016 - w3 * 0.010 + w4 * 0.005
        ));

        float shadow = (fragDistSq < uShadowMaxDistSq) ? computeShadowFactor(vWorldPos, vec3(0.0, 1.0, 0.0), sunDir) : 1.0;
        float diff = max(dot(waterNormal, sunDir), 0.0) * shadow;

        vec3 reflDir = reflect(-viewDir, waterNormal);
        float reflUp = clamp(reflDir.y, 0.0, 1.0);
        vec3 skyReflect = mix(horizonLin, zenithLin, pow(reflUp, 0.55));
        float reflSunAlign = pow(max(dot(reflDir, sunDir), 0.0), 18.0);
        skyReflect += sunColorLin * reflSunAlign * 0.25 * shadow;

        vec3 halfVec = normalize(sunDir + viewDir);
        float spec = pow(max(dot(waterNormal, halfVec), 0.0), 220.0) * shadow;

        float nDotV = max(dot(waterNormal, viewDir), 0.0);
        float fresnel = 0.02 + 0.98 * pow(1.0 - nDotV, 5.0);

        const vec3 deepWater   = vec3(0.00084, 0.0290, 0.0815);
        const vec3 shallowTint = vec3(0.0063,  0.0931, 0.1479);
        float waveShading = 0.5 + 0.5 * (w1 * 0.6 + w2 * 0.4);
        vec3 bodyWater = mix(deepWater, shallowTint, waveShading * 0.28) * (ambientLin + diff * sunColorLin * 0.55);

        vec3 color = mix(bodyWater, skyReflect, clamp(fresnel * 0.92 + 0.08, 0.08, 0.94));
        color += sunColorLin * spec * 1.35;
        color += computeAircraftExteriorLighting(vWorldPos, waterNormal, viewDir, bodyWater, 160.0, 0.55);
        color = applyAtmosphericFog(color, vWorldPos, fragDist, rayDir, zenithLin, horizonLin, sunColorLin, sunDir);

        FragColor = vec4(color, clamp(0.76 + fresnel * 0.20, 0.76, 0.96));
        return;
    }

    vec3 baseNormal = normalize(vNormal);
    float height = vWorldPos.y;
    float slope = 1.0 - clamp(baseNormal.y, 0.0, 1.0);
    vec2 lockedXZ = vWorldPos.xz + uTerrainWorldOffset;
    float biomePatch = worldBiomeFbm(lockedXZ);
    float finePatch  = worldNoisePeriodic(lockedXZ * (1.0 / 32.0), 256.0);

    float wSand  = 1.0 - smoothstep(1.0, 5.2, height);
    float wGrass = smoothstep(1.8, 7.5, height) * (1.0 - smoothstep(145.0, 265.0, height));
    float wRock  = smoothstep(105.0, 215.0, height) * (1.0 - smoothstep(455.0, 585.0, height));
    float wSnow  = smoothstep(455.0, 585.0, height);

    float cliffFactor = smoothstep(0.09, 0.34, slope);
    float soilExpose  = smoothstep(0.56, 0.80, biomePatch) * smoothstep(0.04, 0.16, slope);
    wRock = max(wRock, cliffFactor * 1.85 + soilExpose * 0.35);
    wGrass *= (1.0 - cliffFactor * 0.92);
    wSnow  *= (1.0 - cliffFactor * 0.82);

    float weatherSnow = uWeatherSnowCover * smoothstep(0.55, 0.14, slope) * smoothstep(2.0, 22.0, height);
    wSnow = max(wSnow, weatherSnow * 1.65);

    bool nearTexDetail = (fragDistSq < 580.0 * 580.0);
    vec3 texAccum = vec3(0.0);
    if (wSand  > 0.035) texAccum += sampleMultiScale(uTexSand, vTexCoord, nearTexDetail) * wSand;
    if (wGrass > 0.035) texAccum += sampleMultiScale(uTexGrass, vTexCoord, nearTexDetail) * wGrass;
    if (wRock  > 0.035) texAccum += sampleRockTriplanar(uTexRock, vTexCoord, vWorldPos, baseNormal, nearTexDetail) * wRock;
    if (wSnow  > 0.035) texAccum += sampleMultiScale(uTexSnow, vTexCoord, nearTexDetail) * wSnow;

    float weightSum = max(
        (wSand  > 0.035 ? wSand  : 0.0) +
        (wGrass > 0.035 ? wGrass : 0.0) +
        (wRock  > 0.035 ? wRock  : 0.0) +
        (wSnow  > 0.035 ? wSnow  : 0.0),
        0.0001
    );
    vec3 texAlbedo = texAccum / weightSum;

    // Rich organic Ethiopian highland grassland, dry ochre meadow & reddish laterite earth variation
    float grassRatio = clamp(wGrass / weightSum, 0.0, 1.0);
    if (grassRatio > 0.04) {
        const vec3 valleyLushLin  = vec3(0.055, 0.105, 0.034);
        const vec3 drySavannaLin  = vec3(0.185, 0.155, 0.068);
        const vec3 lateriteEarth  = vec3(0.150, 0.088, 0.048);
        float dryMix = smoothstep(0.42, 0.76, biomePatch * 0.72 + finePatch * 0.28 + slope * 0.55);
        float earthMix = smoothstep(0.64, 0.88, finePatch * 0.6 + biomePatch * 0.4) * smoothstep(0.03, 0.15, slope);
        vec3 highlandTint = mix(valleyLushLin, drySavannaLin, dryMix * 0.74);
        highlandTint = mix(highlandTint, lateriteEarth, earthMix * 0.62);
        texAlbedo = mix(texAlbedo, texAlbedo * 0.45 + highlandTint * 0.85, grassRatio * 0.72);
    }

    // Grounded river gravel/silt near water instead of artificial bright beach sand
    float sandRatio = clamp(wSand / weightSum, 0.0, 1.0);
    if (sandRatio > 0.04) {
        texAlbedo = mix(texAlbedo, vec3(0.125, 0.108, 0.082), sandRatio * 0.72);
    }

    // Stratified highland volcanic basalt & scree shading on mountain cliffs & mid-far ridges
    float rockRatio = clamp(wRock / weightSum, 0.0, 1.0);
    if (rockRatio > 0.04) {
        float cragGrain = worldNoisePeriodic(lockedXZ * (1.0 / 16.0), 512.0);
        float ridgeLine = worldNoisePeriodic(lockedXZ * (1.0 / 64.0) + vec2(7.1, 2.3), 128.0);
        float strata = sin(vWorldPos.y * 0.46 + (lockedXZ.x - lockedXZ.y) * 0.024 + finePatch * 2.4 + ridgeLine * 1.8) * 0.5 + 0.5;
        vec3 basaltWarm = mix(vec3(0.105, 0.092, 0.078), vec3(0.168, 0.142, 0.116), biomePatch * 0.65 + ridgeLine * 0.35);
        float creviceDark = 0.68 + 0.38 * strata + 0.18 * (cragGrain - 0.5);
        texAlbedo = mix(texAlbedo, basaltWarm * creviceDark, rockRatio * 0.72);
    }

    // Subtle macro tonal variation across distant slopes to eliminate smooth CGI hill gradients
    texAlbedo *= (0.86 + 0.28 * (biomePatch * 0.65 + finePatch * 0.35));

    // Luminance gradient micro-bump perturbation gives crisp close-range detail; skip beyond 700m where sub-pixel
    vec3 normal = baseNormal;
    if (fragDistSq < 700.0 * 700.0) {
        float lum = dot(texAlbedo, vec3(0.299, 0.587, 0.114));
        vec3 dpdx = dFdx(vWorldPos);
        vec3 dpdy = dFdy(vWorldPos);
        float dldx = dFdx(lum);
        float dldy = dFdy(lum);
        float bumpScale = mix(0.25, 0.68, clamp(wRock / weightSum, 0.0, 1.0));
        vec3 surfGrad = normalize(cross(dpdy, baseNormal) * dldx + cross(baseNormal, dpdx) * dldy + vec3(1e-6));
        float gradMag = clamp(length(vec2(dldx, dldy)) * 18.0, 0.0, 0.45);
        normal = normalize(baseNormal - surfGrad * bumpScale * gradMag);
    }

    const vec3 snowTintLin = vec3(0.832, 0.893, 0.978);
    vec3 baseBiome = mix(vBiomeColor, snowTintLin, clamp(weatherSnow, 0.0, 0.85));
    vec3 albedo = mix(baseBiome, texAlbedo, 0.78);

    // Rich riverbank & shoreline wet sand/silt transition near water level
    if (height < uWaterLevel + 3.2) {
        float shoreWet = 1.0 - smoothstep(uWaterLevel - 1.5, uWaterLevel + 3.2, height);
        albedo = mix(albedo, albedo * vec3(0.42, 0.46, 0.48), shoreWet * 0.75);
    }

    float snowRatio = clamp(wSnow / weightSum, 0.0, 1.0);
    float shoreSpecBoost = (height < uWaterLevel + 2.4) ? (1.0 - smoothstep(uWaterLevel - 1.0, uWaterLevel + 2.4, height)) * 0.32 : 0.0;
    float wetSurface = clamp(uWeatherWetness * (1.0 - snowRatio) + shoreSpecBoost, 0.0, 1.0);
    albedo *= mix(1.0, 0.68, wetSurface);

    float baseNdotL = dot(baseNormal, sunDir);
    float shadow = (baseNdotL > -0.05)
        ? ((fragDistSq < uShadowMaxDistSq) ? computeShadowFactor(vWorldPos, baseNormal, sunDir) : 1.0)
        : 0.0;
    float cloudShadow = 1.0;
    if (uCloudCoverage > 0.06 && uShadowStrength > 0.01 && sunDir.y > 0.02) {
        vec2 cXZ = lockedXZ - vec2(mod(uTime * 11.5, 8192.0), mod(uTime * 5.2, 8192.0));
        float cn = worldNoisePeriodic(cXZ * (1.0 / 1024.0), 8.0) * 0.65
                 + worldNoisePeriodic(cXZ * (1.0 / 512.0) + vec2(3.1, 1.7), 16.0) * 0.35;
        float cThresh = mix(0.62, 0.28, clamp(uCloudCoverage, 0.0, 1.0));
        float cCov = smoothstep(cThresh, cThresh + 0.22, cn);
        cloudShadow = mix(1.0, mix(0.46, 0.34, clamp(uCloudCoverage - 0.5, 0.0, 0.5)), cCov * smoothstep(0.06, 0.35, uCloudCoverage));
    }
    shadow *= cloudShadow;
    float diff = max(dot(normal, sunDir), 0.0) * shadow;
    float hemi = 0.5 + 0.5 * normal.y;
    const vec3 groundBounceBase = vec3(0.00386, 0.00499, 0.00205);
    vec3 groundBounce = groundBounceBase * (0.35 + 0.65 * clamp(baseNdotL, 0.0, 1.0));
    vec3 ambient = mix(groundBounce, ambientLin * 1.10, hemi) * albedo;
    vec3 diffuse = diff * sunColorLin * albedo;

    vec3 halfVec = normalize(sunDir + viewDir);
    float shininess = mix(14.0, 56.0, snowRatio);
    shininess = mix(shininess, 110.0, wetSurface * (1.0 - slope * 0.45));
    float specStrength = mix(0.03, 0.24, snowRatio) + wetSurface * 0.36;
    float spec = (diff > 0.001) ? (pow(max(dot(normal, halfVec), 0.0), shininess) * specStrength * shadow) : 0.0;

    vec3 litColor = ambient + diffuse + sunColorLin * spec;
    litColor += computeAircraftExteriorLighting(vWorldPos, normal, viewDir, albedo, shininess, specStrength);
    litColor = applyAtmosphericFog(litColor, vWorldPos, fragDist, rayDir, zenithLin, horizonLin, sunColorLin, sunDir);
    FragColor = vec4(litColor, 1.0);
}
