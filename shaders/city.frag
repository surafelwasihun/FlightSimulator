#version 330 core

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vTexCoord;
in vec3 vBaseColor;
in vec3 vBaseColorLin;
in float vMatType;
in float vPartId;
in float vSeedPhase;
in float vHeightMeters;
in vec3 vLocalPos;
in float vIsInstanced;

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
uniform float uNightFactor;
uniform float uTime;
uniform vec2 uCityWorldOffset;

uniform sampler2DArrayShadow uShadowMap;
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

float smoothNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float fbm2(vec2 p) {
    return smoothNoise(p) * 0.62 + smoothNoise(p * 2.13 + 7.1) * 0.27 + smoothNoise(p * 4.51 - 3.7) * 0.11;
}

float worldNoisePeriodic(vec2 p, float period) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(mod(i, period));
    float b = hash21(mod(i + vec2(1.0, 0.0), period));
    float c = hash21(mod(i + vec2(0.0, 1.0), period));
    float d = hash21(mod(i + vec2(1.0, 1.0), period));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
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

float computeCityShadow(vec3 worldPos, vec3 normal, vec3 sunDir) {
    if (uCascadeCount <= 0 || uShadowStrength <= 0.001) {
        return 1.0;
    }
    float nDotL = max(dot(normal, sunDir), 0.0);
    vec3 samplePos = worldPos + normal * 0.14;

    vec4 clip0 = uLightViewProj[0] * vec4(samplePos, 1.0);
    vec3 ndc0  = clip0.xyz / clip0.w;
    vec3 proj0 = ndc0 * 0.5 + 0.5;
    float margin0 = max(abs(ndc0.x), abs(ndc0.y));
    if (margin0 < 0.95 && proj0.z > 0.01 && proj0.z < 0.99) {
        float bias0 = max(0.0011 * (1.0 - nDotL), 0.00025);
        float sh0 = sampleCascadePCF(0, proj0, bias0);
        if (margin0 > 0.80) {
            float t = smoothstep(0.80, 0.95, margin0);
            if (uCascadeCount >= 2) {
                vec4 clip1 = uLightViewProj[1] * vec4(samplePos, 1.0);
                vec3 proj1 = (clip1.xyz / clip1.w) * 0.5 + 0.5;
                float sh1 = sampleCascadePCF(1, proj1, bias0 * 1.90);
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
            float bias1 = max(0.0011 * (1.0 - nDotL), 0.00025) * 1.90;
            float sh1 = sampleCascadePCF(1, proj1, bias1);
            if (margin1 > 0.80) {
                float t = smoothstep(0.80, 0.95, margin1);
                if (uCascadeCount >= 3) {
                    vec4 clip2 = uLightViewProj[2] * vec4(samplePos, 1.0);
                    vec3 proj2 = (clip2.xyz / clip2.w) * 0.5 + 0.5;
                    float sh2 = sampleCascadePCF(2, proj2, bias1 * 1.47);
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
            float bias2 = max(0.0011 * (1.0 - nDotL), 0.00025) * 2.80;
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
    vec3 normal = normalize(vNormal);
    vec3 sunDir = normalize(uSunDir);
    vec3 toCam = uCameraPos - vWorldPos;
    float fragDistSq = dot(toCam, toCam);
    float fragDist = sqrt(max(fragDistSq, 1e-8));
    vec3 viewDir = toCam / fragDist;
    vec3 rayDir = -viewDir;
    vec3 halfVec = normalize(sunDir + viewDir);

    vec3 sunColLin  = uSunColorLin;
    vec3 ambientLin = uAmbientColorLin;
    vec3 horizonLin = uSkyHorizonColorLin;
    vec3 zenithLin  = uSkyZenithColorLin;

    float specPow = 28.0;
    float specStrength = 0.08;
    float reflBlend = 0.0;
    float aoFactor = 1.0;
    float leafBacklight = 0.0;

    vec3 albedo = vBaseColorLin;
    vec3 emissive = vec3(0.0);

    // ------------------------------------------------------------------------
    // Static Ground Infrastructure Materials (vIsInstanced < 0.5)
    // ------------------------------------------------------------------------
    if (vIsInstanced < 0.5) {
        int gType = int(floor(vMatType + 0.5));
        bool nearGrain  = (fragDistSq < 420.0 * 420.0);
        bool nearPuddle = (fragDistSq < 950.0 * 950.0);
        if (gType == 10) {
            if (nearGrain) {
                float macroTex = fbm2(vTexCoord * 0.14);
                float microTex = smoothNoise(vTexCoord * 2.8) * 0.5 + smoothNoise(vTexCoord * 9.5) * 0.5;
                float wearBand = smoothstep(0.28, 0.90, abs(sin(vTexCoord.x * 0.42 + vTexCoord.y * 0.05))) * 0.020;
                albedo = toLinear(vec3(0.245, 0.248, 0.256) + vec3((microTex - 0.5) * 0.032 + (macroTex - 0.5) * 0.024 + wearBand * 0.5));
            } else {
                albedo = vec3(0.047, 0.048, 0.052);
            }

            if (uWeatherWetness > 0.02) {
                float puddleRaw = nearPuddle
                    ? ((uWeatherWetness > 0.25) ? fbm2(vTexCoord * 0.085) : smoothNoise(vTexCoord * 0.085))
                    : 0.54;
                float puddleMask = smoothstep(0.46, 0.68, puddleRaw) * uWeatherWetness;
                albedo *= (1.0 - puddleMask * 0.42);
                specPow = mix(52.0, 220.0, max(uWeatherWetness * 0.65, puddleMask));
                specStrength = 0.09 + uWeatherWetness * 0.45 + puddleMask * 0.65;
                reflBlend = uWeatherWetness * 0.18 + puddleMask * 0.52;
            } else {
                specPow = 48.0;
                specStrength = 0.08;
            }
            if (nearGrain && uNightFactor > 0.14) {
                float lampPool = pow(max(sin(vTexCoord.y * 0.092), 0.0), 3.0) * smoothstep(2.0, 7.5, abs(sin(vTexCoord.x * 0.22)));
                emissive += toLinear(vec3(1.0, 0.72, 0.34)) * (uNightFactor * 0.28 * lampPool);
            }
        } else if (gType == 11) {
            albedo = toLinear(vec3(0.94, 0.74, 0.16));
            emissive = albedo * (0.04 + 0.16 * uNightFactor);
        } else if (gType == 12) {
            albedo = toLinear(vec3(0.90, 0.92, 0.94));
            emissive = albedo * (0.04 + 0.14 * uNightFactor);
        } else if (gType == 13) {
            // Sidewalk travertine pavers (2 m expansion grid + micro-grain bevel)
            float gridX = smoothstep(0.90, 0.97, fract(vTexCoord.x * 0.50));
            float gridZ = smoothstep(0.90, 0.97, fract(vTexCoord.y * 0.50));
            float stone = fbm2(vTexCoord * 1.6);
            float joint = max(gridX, gridZ) * 0.065;
            albedo = toLinear(vec3(0.56, 0.54, 0.50) + vec3((stone - 0.5) * 0.04) - vec3(joint));
            specStrength = 0.07 + uWeatherWetness * 0.28;
            reflBlend = uWeatherWetness * 0.12;
        } else if (gType == 14) {
            // Urban parkland, HAAB airport turf & Ethiopian highland lawn: world-locked multi-scale
            // patches, mowing bands and fine grain so large grass fields never read as flat fill
            vec2 gxz = vWorldPos.xz + uCityWorldOffset;
            float lawnPatch = fbm2(gxz * 0.0085 + vec2(3.1, 7.7));          // ~120 m tonal patches
            float lawnClump = fbm2(gxz * 0.038 + vec2(11.3, 2.9));          // ~26 m clumps
            float lawnFine  = smoothNoise(gxz * 0.33) * 0.55 + smoothNoise(gxz * 1.15) * 0.45; // m-scale grain
            float stripe    = sin((gxz.x * 0.94 + gxz.y * 0.34) * 0.11) * 0.009; // mowing bands
            float dry       = smoothstep(0.58, 0.84, lawnPatch * 0.65 + lawnClump * 0.35);
            vec3 lawn = vec3(0.150, 0.270, 0.125);
            lawn += vec3((lawnClump - 0.5) * 0.050 + (lawnPatch - 0.5) * 0.035 + (lawnFine - 0.5) * 0.040,
                         stripe + (lawnClump - 0.5) * 0.060 + (lawnPatch - 0.5) * 0.050 + (lawnFine - 0.5) * 0.055,
                         (lawnClump - 0.5) * 0.028 + (lawnFine - 0.5) * 0.024);
            lawn = mix(lawn, vec3(0.30, 0.29, 0.165) + vec3((lawnFine - 0.5) * 0.05), dry * 0.32);
            albedo = toLinear(lawn);
            specStrength = 0.02;
        } else if (gType == 15) {
            // Architectural concrete bridge viaducts, curbs & parapets
            float panel = smoothstep(0.92, 0.98, fract((vTexCoord.x + vTexCoord.y) * 0.14)) * 0.045;
            float stone = fbm2(vTexCoord * 1.4);
            albedo = toLinear(vec3(0.60, 0.59, 0.56) + vec3((stone - 0.5) * 0.04) - vec3(panel));
            specStrength = 0.08 + uWeatherWetness * 0.26;
        } else if (gType == 16) {
            // Bole International Airport grooved runway & taxiway asphalt
            if (nearGrain) {
                float microGrain = smoothNoise(vTexCoord * 4.5) * 0.55 + smoothNoise(vTexCoord * 13.0) * 0.45;
                float macroPatch = fbm2(vTexCoord * 0.12);
                float tireWear = smoothstep(0.35, 0.95, 1.0 - abs(fract(vTexCoord.y * 0.05) - 0.5) * 2.0) * 0.015;
                albedo = toLinear(vec3(0.112, 0.118, 0.128) + vec3((microGrain - 0.5) * 0.022 + (macroPatch - 0.5) * 0.018 - tireWear));
            } else {
                albedo = vec3(0.0082, 0.0092, 0.0109);
            }

            if (uWeatherWetness > 0.02) {
                float puddleRaw = nearPuddle
                    ? ((uWeatherWetness > 0.25) ? fbm2(vTexCoord * 0.09) : smoothNoise(vTexCoord * 0.09))
                    : 0.55;
                float puddleMask = smoothstep(0.48, 0.70, puddleRaw) * uWeatherWetness;
                albedo *= (1.0 - puddleMask * 0.35);
                specPow = mix(64.0, 220.0, max(uWeatherWetness * 0.7, puddleMask));
                specStrength = 0.11 + uWeatherWetness * 0.48 + puddleMask * 0.62;
                reflBlend = uWeatherWetness * 0.22 + puddleMask * 0.52;
            } else {
                specPow = 64.0;
                specStrength = 0.11;
            }
        } else if (gType == 17) {
            albedo = toLinear(vec3(0.98, 0.88, 0.48));
            emissive = albedo * mix(0.35, 2.20, uNightFactor);
        } else if (gType == 18) {
            // Stadium terracotta running track
            float laneGroove = smoothstep(0.45, 0.92, abs(sin((vTexCoord.x + vTexCoord.y) * 0.50))) * 0.026;
            albedo = toLinear(vec3(0.66, 0.25, 0.16) - vec3(laneGroove));
            specStrength = 0.04 + uWeatherWetness * 0.22;
        } else if (gType == 19) {
            // Meskel Square & courtyard travertine stone paving
            float gridX = smoothstep(0.91, 0.97, fract(vTexCoord.x * 0.24));
            float gridZ = smoothstep(0.91, 0.97, fract(vTexCoord.y * 0.24));
            float stoneVar = fbm2(vTexCoord * 0.38);
            albedo = toLinear(vec3(0.74, 0.68, 0.55) + vec3((stoneVar - 0.5) * 0.06) - vec3(max(gridX, gridZ) * 0.055));
            specStrength = 0.06 + uWeatherWetness * 0.24;
            reflBlend = uWeatherWetness * 0.10;
        } else if (gType == 20) {
            albedo = toLinear(vec3(0.14, 0.54, 0.25));
            emissive = albedo * mix(0.08, 1.45, uNightFactor);
        } else if (gType == 21) {
            float stripe = step(0.5, fract(vTexCoord.y * 0.12)) * 0.024;
            albedo = toLinear(vec3(0.13, 0.34, 0.14) + vec3(0.0, stripe, 0.0));
            specStrength = 0.02;
        } else if (gType == 22) {
            float grain = smoothNoise(vTexCoord * 3.0) * 0.024;
            albedo = toLinear(vec3(0.19, 0.195, 0.205) + vec3(grain));
            specPow = 46.0;
            specStrength = 0.08 + uWeatherWetness * 0.40;
            reflBlend = uWeatherWetness * 0.18;
        } else if (gType == 23) {
            // Cultivated Ethiopian highland farmland (natural dark teff earth, olive pasture & muted golden crop)
            vec2 warpedCoord = vTexCoord + vec2(fbm2(vTexCoord * 0.015), fbm2(vTexCoord * 0.015 + 4.3)) * 18.0;
            vec2 fieldCell = floor(warpedCoord * 0.016);
            float patchRnd = hash21(fieldCell);
            float furrowDir = (fract(patchRnd * 7.3) > 0.5) ? vTexCoord.x : vTexCoord.y;
            float furrow = sin(furrowDir * 1.6 + fbm2(vTexCoord * 0.05) * 2.2) * 0.016;
            float soilMicro = (fbm2(vTexCoord * 0.28) - 0.5) * 0.045;
            vec3 soil = vec3(0.26, 0.215, 0.155);
            vec3 cropGold = vec3(0.33, 0.30, 0.17);
            vec3 cropGreen = vec3(0.18, 0.27, 0.13);
            vec3 fieldTint = (patchRnd < 0.40) ? soil : ((patchRnd < 0.78) ? cropGreen : cropGold);
            albedo = toLinear(fieldTint + vec3(furrow + soilMicro));
            specStrength = 0.02;
        } else if (gType == 24) {
            // Entoto Cascade Waterfall & Mountain Stream Water (deep highland rock-gorge water + smooth slope foam)
            float fallFactor = smoothstep(0.93, 0.54, abs(normal.y));
            float flowSpeed = mix(0.55, 2.25, fallFactor);
            float flowA = fbm2(vec2(vTexCoord.x * 0.28, vTexCoord.y * 0.16 + uTime * flowSpeed));
            float flowB = fbm2(vec2(vTexCoord.x * 0.72 - 3.1, vTexCoord.y * 0.38 + uTime * (flowSpeed * 1.45)));
            vec3 waterNorm = normalize(normal + vec3((flowA - 0.5) * 0.36, 0.0, (flowB - 0.5) * 0.36));
            float nDotV = max(dot(waterNorm, viewDir), 0.0);
            float fresnel = 0.03 + 0.97 * pow(1.0 - nDotV, 4.5);

            float aerated = smoothstep(0.34, 0.80, flowA * 0.55 + flowB * 0.45);
            float bankFoam = smoothstep(0.68, 0.92, flowA * 0.60 + flowB * 0.40);
            vec3 streamTint = toLinear(vec3(0.035, 0.135, 0.165));
            vec3 mistBlue = toLinear(vec3(0.11, 0.26, 0.32));
            vec3 whiteFoam = toLinear(vec3(0.84, 0.90, 0.94));

            vec3 fallColor = mix(mistBlue, whiteFoam, aerated * 0.84);
            vec3 poolColor = mix(streamTint, whiteFoam, bankFoam * 0.38);
            albedo = mix(poolColor, fallColor, fallFactor);
            emissive = whiteFoam * aerated * fallFactor * 0.11;
            reflBlend = mix(clamp(fresnel * 0.85 + 0.12, 0.12, 0.90), fresnel * 0.32, fallFactor);
            normal = waterNorm;
            specPow = mix(175.0, 120.0, fallFactor);
            specStrength = 0.85;
        } else if (gType == 25) {
            // HAAB Concrete Apron 6 m Bays
            if (nearGrain) {
                float jointX = smoothstep(0.945, 0.985, fract(vTexCoord.x * 0.167));
                float jointZ = smoothstep(0.945, 0.985, fract(vTexCoord.y * 0.167));
                float slabVar = (hash21(floor(vTexCoord * 0.167)) - 0.5) * 0.045;
                float fineConc = fbm2(vTexCoord * 0.9);
                float grime = (1.0 - smoothNoise(vTexCoord * 0.08)) * 0.045;
                albedo = toLinear(vec3(0.54, 0.53, 0.50) + vec3(slabVar + (fineConc - 0.5) * 0.035 - grime) - vec3(max(jointX, jointZ) * 0.085));
            } else {
                albedo = vec3(0.242, 0.233, 0.205);
            }

            if (uWeatherWetness > 0.02) {
                float puddleRaw = nearPuddle
                    ? ((uWeatherWetness > 0.25) ? fbm2(vTexCoord * 0.085) : smoothNoise(vTexCoord * 0.085))
                    : 0.54;
                float puddleMask = smoothstep(0.48, 0.70, puddleRaw) * uWeatherWetness;
                albedo *= (1.0 - puddleMask * 0.28);
                specPow = mix(52.0, 200.0, max(uWeatherWetness * 0.65, puddleMask));
                specStrength = 0.10 + uWeatherWetness * 0.40 + puddleMask * 0.50;
                reflBlend = uWeatherWetness * 0.18 + puddleMask * 0.45;
            } else {
                specPow = 52.0;
                specStrength = 0.10;
            }
        } else if (gType == 26) {
            // Sequential Airport Approach Rabbit Strobe (gType == 26)
            float rabbit = smoothstep(0.55, 0.98, sin(uTime * 10.5 - vTexCoord.x * 0.12));
            albedo = toLinear(vec3(0.98, 0.96, 0.90));
            emissive = albedo * (0.70 + 2.40 * rabbit * (0.45 + 0.85 * uNightFactor));
        } else if (gType == 27) {
            // 4-Box PAPI Precision Approach Path Indicator (angle-sensitive Red/White glidepath)
            vec2 hNorm = normalize(normal.xz + vec2(1e-5, 0.0));
            float approachDist = dot(toCam.xz, hNorm);
            float azCos = approachDist / max(length(toCam.xz), 0.01);
            if (approachDist > 1.5 && azCos > 0.30) {
                float glideDeg = degrees(atan(toCam.y, approachDist));
                float whiteMix = smoothstep(vTexCoord.y - 0.14, vTexCoord.y + 0.14, glideDeg);
                vec3 sigCol = mix(toLinear(vec3(1.00, 0.07, 0.05)), toLinear(vec3(1.00, 0.98, 0.90)), whiteMix);
                albedo = sigCol;
                emissive = sigCol * (1.75 + 1.55 * uNightFactor);
            } else {
                albedo = toLinear(vec3(0.05, 0.055, 0.06));
                specStrength = 0.25;
            }
        } else if (gType == 28) {
            // Illuminated Airport Runway Hold (Red/White) & Taxiway Guide Signboards (Yellow/Black)
            bool holdSign = (vTexCoord.x < 0.5);
            vec2 su = fract(vec2(vTexCoord.x * 2.0, vTexCoord.y));
            float frame = max(step(su.x, 0.06), max(step(0.94, su.x), max(step(su.y, 0.12), step(0.88, su.y))));
            float glyphBand = step(0.32, su.y) * step(su.y, 0.68) * step(0.16, fract(su.x * 5.0));
            vec3 faceCol = holdSign
                ? mix(vec3(0.88, 0.10, 0.09), vec3(0.96, 0.96, 0.95), max(frame, glyphBand))
                : mix(vec3(0.94, 0.72, 0.10), vec3(0.08, 0.08, 0.09), max(frame, glyphBand * 0.85));
            albedo = toLinear(faceCol);
            emissive = albedo * (0.28 + 1.35 * uNightFactor);
        } else {
            // Cobalt Blue Aviation Taxiway Edge Lights (gType == 29)
            albedo = toLinear(vec3(0.14, 0.50, 1.00));
            emissive = albedo * mix(0.28, 2.35, uNightFactor);
        }

        if (uWeatherSnowCover > 0.02 && gType != 17 && gType != 20 && gType != 24 && gType < 26) {
            float roadMask = (gType == 10 || gType == 16 || gType == 22 || gType == 25) ? 0.35 : 0.85;
            albedo = mix(albedo, toLinear(vec3(0.88, 0.91, 0.96)), clamp(uWeatherSnowCover * roadMask, 0.0, 0.85));
        }

        // Warm amber reflection streaks on wet city streets at night
        if (uWeatherWetness > 0.05 && (gType == 10 || gType == 16 || gType == 25)) {
            float nightGlint = smoothNoise(vTexCoord * 0.18 + vec2(0.0, uTime * 0.12));
            emissive += toLinear(vec3(1.0, 0.72, 0.32)) * uNightFactor * uWeatherWetness * pow(nightGlint, 2.0) * 0.22;
        }
    } else {
        // --------------------------------------------------------------------
        // Instanced Buildings, Curtain-Wall Glass, Trees, Vehicles & Airport
        // --------------------------------------------------------------------
        int mType = int(floor(vMatType + 0.5));
        int part  = int(floor(vPartId + 0.5));

        if (mType <= 4 || mType == 10 || mType == 11 || mType == 21 || mType == 22) {
            float edgeDist = max(abs(vLocalPos.x), abs(vLocalPos.z));
            float cornerAO = mix(1.0, 0.85, smoothstep(0.40, 0.50, edgeDist));
            float baseAO = mix(0.74, 1.0, smoothstep(0.0, 1.8, vHeightMeters));
            aoFactor = cornerAO * baseAO;
        }

        if (part == 2) {
            if (mType == 5 || mType == 15 || mType == 19) {
                float pulse = smoothstep(0.0, 0.6, sin(uTime * 3.4 + vSeedPhase * 6.283));
                albedo = toLinear(vec3(1.0, 0.18, 0.12));
                emissive = toLinear(vec3(1.0, 0.14, 0.09)) * (0.45 + 2.25 * max(pulse, uNightFactor));
            } else if (mType == 18) {
                float side = step(0.0, vLocalPos.x);
                float pulse = smoothstep(0.55, 0.98, sin(uTime * 2.8 + vSeedPhase * 6.283));
                albedo = toLinear((side > 0.5) ? vec3(0.18, 0.96, 0.35) : vec3(1.0, 0.22, 0.16));
                emissive = albedo * (0.35 + 1.85 * max(pulse, uNightFactor));
            } else if (mType == 20) {
                float flash = smoothstep(0.1, 0.8, sin(uTime * 6.5 + vSeedPhase * 6.283));
                albedo = toLinear(vec3(1.0, 0.72, 0.12));
                emissive = albedo * (0.60 + 2.00 * flash);
            } else if (mType == 8 || mType == 9) {
                albedo = toLinear(vec3(1.0, 0.96, 0.85));
                emissive = albedo * mix(0.28, 2.35, uNightFactor);
            } else if (mType == 12) {
                float phase = fract(uTime * 0.11 + vSeedPhase);
                if (phase < 0.44) {
                    albedo = toLinear(vec3(0.14, 0.95, 0.40));
                    emissive = albedo * mix(0.95, 2.00, uNightFactor);
                } else if (phase < 0.52) {
                    albedo = toLinear(vec3(1.00, 0.72, 0.12));
                    emissive = albedo * mix(0.95, 2.00, uNightFactor);
                } else {
                    albedo = toLinear(vec3(0.16, 0.18, 0.16));
                    emissive = vec3(0.0);
                }
            } else {
                albedo = toLinear(vec3(1.0, 0.86, 0.54));
                emissive = toLinear(vec3(1.0, 0.78, 0.38)) * mix(0.10, 2.40, uNightFactor);
            }
        } else if (part == 3) {
            if (mType == 12) {
                float phase = fract(uTime * 0.11 + vSeedPhase);
                if (phase >= 0.52) {
                    albedo = toLinear(vec3(1.0, 0.16, 0.12));
                    emissive = albedo * mix(0.95, 2.10, uNightFactor);
                } else {
                    albedo = toLinear(vec3(0.22, 0.12, 0.12));
                    emissive = vec3(0.0);
                }
            } else if (mType == 17) {
                float panelX = clamp(vLocalPos.x + 0.5, 0.0, 1.0);
                float stripe = step(0.18, panelX) * step(panelX, 0.82);
                vec3 accentCol = vec3(0.96, 0.78, 0.22);
                albedo = toLinear(mix(vBaseColor, mix(vec3(0.96), accentCol, step(0.55, vLocalPos.y)), stripe * 0.65));
                emissive = albedo * mix(0.12, 1.35, uNightFactor);
            } else if (mType == 18) {
                specPow = 84.0;
                specStrength = 0.56;
                reflBlend = 0.18;
            } else if (mType == 11 || mType == 13) {
                albedo = toLinear(mix(vec3(0.16, 0.48, 0.30), vec3(0.95, 0.76, 0.26), step(0.5, fract(vTexCoord.x * 0.35))));
                emissive = albedo * mix(0.08, 1.60, uNightFactor);
            } else if (mType == 14) {
                float border = step(0.42, abs(vLocalPos.x)) + step(0.92, vLocalPos.y);
                albedo = toLinear((border > 0.5) ? vec3(0.94, 0.95, 0.96) : vec3(0.10, 0.46, 0.24));
                emissive = albedo * (0.04 + 0.24 * uNightFactor);
            } else {
                albedo = toLinear(vec3(0.95, 0.12, 0.10));
                emissive = albedo * mix(0.18, 1.95, uNightFactor);
            }
        } else if (part == 4) {
            if (mType == 6) {
                float bark = sin(vTexCoord.y * 8.0 + vTexCoord.x * 4.0) * 0.03 + (smoothNoise(vTexCoord * 8.0) - 0.5) * 0.05;
                albedo = toLinear(vec3(0.25, 0.17, 0.10) + vec3(bark));
            } else if (mType == 3) {
                albedo = toLinear(vec3(0.32, 0.18, 0.10));
                specStrength = 0.16;
            } else {
                albedo = toLinear(vec3(0.10, 0.11, 0.13));
                specStrength = 0.22;
            }
        } else if (part == 5) {
            float stoneNoise = (smoothNoise(vTexCoord * 2.2) - 0.5) * 0.04;
            float blockSeam = step(0.94, fract(vTexCoord.x * 0.32)) * 0.04;
            albedo = toLinear(clamp(vBaseColor * 0.88 + vec3(0.08 + stoneNoise - blockSeam), vec3(0.08), vec3(0.96)));
            specStrength = 0.07 + uWeatherWetness * 0.24;
            if (uWeatherSnowCover > 0.02 && normal.y > 0.45) {
                albedo = mix(albedo, toLinear(vec3(0.92, 0.94, 0.98)), clamp(uWeatherSnowCover * 0.90, 0.0, 0.92));
            }
        } else if (part == 6) {
            // Terminal glass curtain wall, skyscraper lobby, airport tower cab glazing
            float fresnel = 0.04 + 0.96 * pow(1.0 - max(dot(normal, viewDir), 0.0), 4.0);
            float mullion = step(0.89, fract(vTexCoord.x * 0.42));
            if (mullion > 0.5) {
                albedo = toLinear(vec3(0.17, 0.19, 0.22));
                specStrength = 0.35;
            } else {
                albedo = toLinear(vec3(0.09, 0.14, 0.20));
                reflBlend = 0.48 + 0.42 * fresnel;
                float nightGlow = smoothstep(0.12, 0.78, uNightFactor);
                emissive = toLinear(vec3(1.00, 0.82, 0.52)) * (0.14 + 1.35 * nightGlow);
                specPow = 128.0;
                specStrength = 0.82;
            }
        } else if (part == 7) {
            if (mType == 18) {
                // Polished aluminum turbofan nacelle inlet lip & chrome landing gear oleos
                albedo = toLinear(vec3(0.78, 0.81, 0.86));
                specPow = 148.0;
                specStrength = 0.94;
                reflBlend = 0.52;
            } else {
                albedo = toLinear((mType == 21) ? vec3(0.88, 0.15, 0.15) : vBaseColor);
                emissive = albedo * mix(0.12, 1.15, uNightFactor);
            }
        } else if (part == 1) {
            if (mType == 6) {
                // Organic multi-tone foliage leaf dapple, crown cavity depth & sunlit canopy translucency
                float crownLift = mix(0.52, 1.32, smoothstep(0.18, 0.92, clamp(vLocalPos.y, 0.0, 1.0)));
                float leafDapple = (fbm2(vLocalPos.xz * 12.5 + vSeedPhase * 23.0) - 0.5) * 0.32;
                vec3 hueShift = mix(vec3(0.90, 1.03, 0.86), vec3(1.08, 0.96, 0.84), fract(vSeedPhase * 11.7));
                albedo = clamp((albedo * hueShift) * crownLift + albedo * leafDapple, vec3(0.005), vec3(0.75));
                specStrength = 0.03;
                leafBacklight = pow(max(dot(viewDir, -sunDir), 0.0), 3.0) * (0.50 + 0.55 * clamp(vLocalPos.y, 0.0, 1.0));
            } else if (mType == 22) {
                float ring = sin(vLocalPos.y * 44.0) * 0.04;
                float straw = (smoothNoise(vLocalPos.xz * 26.0) - 0.5) * 0.06;
                albedo = toLinear(vec3(0.56, 0.45, 0.25) + vec3(ring + straw));
                specStrength = 0.02;
            } else if (mType == 18) {
                albedo = toLinear(vec3(0.84, 0.86, 0.89));
                specPow = 96.0;
                specStrength = 0.60;
                reflBlend = 0.24;
            } else if (mType == 8 || mType == 9 || mType == 20) {
                albedo = toLinear(vec3(0.08, 0.12, 0.16));
                reflBlend = 0.52;
                specPow = 110.0;
                specStrength = 0.72;
            } else if (mType == 11) {
                float rib = max(step(0.86, fract(vTexCoord.x * 0.35)), step(0.86, fract(vTexCoord.y * 0.35)));
                albedo = toLinear(mix(vec3(0.14, 0.20, 0.25), vec3(0.24, 0.25, 0.28), rib));
                reflBlend = (1.0 - rib) * 0.56;
                emissive = (1.0 - rib) * toLinear(vec3(1.0, 0.78, 0.44)) * (0.04 + 0.34 * uNightFactor);
                specPow = 128.0;
                specStrength = 0.78;
            } else if (mType == 3) {
                float corrug = sin(vTexCoord.x * 9.0) * 0.025;
                albedo = toLinear(clamp(vBaseColor * 0.44 + vec3(0.16, 0.075, 0.055) + vec3(corrug), vec3(0.08), vec3(0.90)));
                specStrength = 0.14 + uWeatherWetness * 0.28;
            } else {
                float mem = (smoothNoise(vTexCoord * 0.9) - 0.5) * 0.04;
                albedo = toLinear(vBaseColor * 0.48 + vec3(0.20 + mem));
            }

            if (uWeatherSnowCover > 0.02 && normal.y > 0.45) {
                albedo = mix(albedo, toLinear(vec3(0.92, 0.94, 0.98)), clamp(uWeatherSnowCover * 0.90, 0.0, 0.92));
            }
        } else if ((mType <= 4 || mType == 10 || mType == 11 || mType == 21 || mType == 22) && abs(normal.y) < 0.45) {
            float floorH = (mType == 0) ? 3.8 : ((mType == 10 || mType == 11 || mType == 21) ? 3.9 : (mType == 3 || mType == 22 ? 3.2 : 3.4));
            float bayW   = (mType == 0) ? 3.0 : (mType == 4 ? 5.6 : (mType == 11 ? 4.4 : 3.2));

            vec2 gridPos = vec2(vTexCoord.x / bayW, vTexCoord.y / floorH);
            vec2 cellId  = floor(gridPos);
            vec2 cellUv  = fract(gridPos);

            bool frontEntrance = (vLocalPos.z > 0.40 && abs(vLocalPos.x) < 0.18 && vHeightMeters < 3.6);
            bool groundLevel = (vHeightMeters < 2.9);

            if (frontEntrance && mType != 4 && mType != 22) {
                float doorFrame = step(0.16, abs(vLocalPos.x));
                albedo = toLinear((doorFrame > 0.5) ? vec3(0.20, 0.17, 0.14) : ((mType == 3) ? vec3(0.34, 0.18, 0.10) : vec3(0.10, 0.16, 0.22)));
                reflBlend = (doorFrame > 0.5 || mType == 3) ? 0.0 : 0.46;
                emissive = toLinear(vec3(1.0, 0.83, 0.50)) * (0.14 + 1.25 * smoothstep(0.15, 0.80, uNightFactor));
                specPow = 96.0;
                specStrength = (mType == 3) ? 0.20 : 0.72;
            } else {
                bool inWindow = false;
                if (mType == 0) {
                    inWindow = (!groundLevel && cellUv.x > 0.12 && cellUv.x < 0.88 && cellUv.y > 0.14 && cellUv.y < 0.90);
                } else if (mType == 1 || mType == 10 || mType == 11 || mType == 21) {
                    inWindow = (!groundLevel && cellUv.x > 0.19 && cellUv.x < 0.81 && cellUv.y > 0.22 && cellUv.y < 0.83);
                } else if (mType == 2) {
                    inWindow = (!groundLevel && cellUv.x > 0.23 && cellUv.x < 0.77 && cellUv.y > 0.24 && cellUv.y < 0.79);
                } else if (mType == 3) {
                    inWindow = (vHeightMeters > 0.95 && cellUv.x > 0.26 && cellUv.x < 0.74 && cellUv.y > 0.28 && cellUv.y < 0.75);
                } else if (mType == 22) {
                    inWindow = (vHeightMeters > 1.0 && cellUv.x > 0.34 && cellUv.x < 0.66 && cellUv.y > 0.35 && cellUv.y < 0.68);
                } else {
                    inWindow = (cellUv.x > 0.14 && cellUv.x < 0.86 && cellUv.y > 0.68 && cellUv.y < 0.90);
                }

                if (inWindow) {
                    float fresnel = 0.05 + 0.95 * pow(1.0 - max(dot(normal, viewDir), 0.0), 3.4);
                    float rnd = hash21(cellId + vec2(vSeedPhase * 71.3, vSeedPhase * 19.7));

                    // Window frame sill shadow & interior blinds at close-mid range; streamlined far grid > 950m
                    bool nearBldg = (fragDistSq < 950.0 * 950.0);
                    float glassMod = 0.92;
                    if (nearBldg) {
                        float lintelAO = smoothstep(0.90, 0.72, cellUv.y) * 0.28 + 0.72;
                        float interiorDepth = mix(0.65, 1.15, smoothstep(0.2, 0.8, fract(cellUv.y + dot(viewDir.xz, normal.xz) * 0.08 + rnd)));
                        float glassVar = mix(0.84, 1.12, fract(rnd * 5.3));
                        glassMod = lintelAO * interiorDepth * glassVar;
                    }
                    const vec3 glassLinA = vec3(0.009, 0.013, 0.017);
                    const vec3 glassLinB = vec3(0.015, 0.017, 0.019);
                    albedo = mix(glassLinA, glassLinB, fract(rnd * 9.1)) * glassMod;
                    reflBlend = 0.44 + 0.46 * fresnel;

                    float suiteGroup = hash21(vec2(floor(cellId.x * 0.5), cellId.y) + vec2(vSeedPhase * 17.3, 3.1));
                    float litChance = (mType == 0 || mType == 1 || mType == 10 || mType == 21) ? 0.32 : (mType == 3 ? 0.28 : 0.20);
                    float isLit = step(1.0 - litChance, mix(rnd, suiteGroup, 0.55));
                    const vec3 warmLit = vec3(1.000, 0.660, 0.240);
                    const vec3 coolLit = vec3(0.680, 0.840, 1.000);
                    vec3 warmOrCool = mix(warmLit, coolLit, step(0.72, fract(rnd * 13.7)));
                    float nightGlow = smoothstep(0.16, 0.80, uNightFactor);

                    emissive = warmOrCool * (isLit * nightGlow * mix(0.45, 1.32, fract(rnd * 7.1)));
                    specPow = 128.0;
                    specStrength = 0.84;
                } else {
                    float floorSeam = smoothstep(0.0, 0.15, cellUv.y);
                    float stoneGrain = (fragDistSq < 700.0 * 700.0) ? ((smoothNoise(vTexCoord * 2.4) - 0.5) * 0.04) : 0.0;
                    vec3 wallCol = vBaseColor * (0.84 + 0.16 * floorSeam) + vec3(stoneGrain);
                    if (groundLevel && (mType == 3 || mType == 1 || mType == 10 || mType == 21)) {
                        wallCol = wallCol * 0.72 + vec3(0.08, 0.075, 0.068);
                    }
                    if (mType == 4) {
                        wallCol *= (0.93 + 0.07 * sin(vTexCoord.x * 5.0));
                    }
                    albedo = toLinear(wallCol);
                    specStrength = 0.08 + uWeatherWetness * 0.24;
                }
            }
        } else {
            if (mType == 18) {
                // Commercial airliner composite white fuselage, airline cheatline livery & oval cabin windows
                vec3 upperWhite = vec3(0.94, 0.95, 0.96);
                vec3 lowerBelly = vec3(0.75, 0.78, 0.82);
                vec3 liveryCol  = vBaseColor;
                vec3 goldTrim   = vec3(0.92, 0.72, 0.18);

                float bellyMask = smoothstep(0.324, 0.294, vLocalPos.y);
                vec3 fuseCol = mix(upperWhite, lowerBelly, bellyMask);

                float tailSweep = smoothstep(-0.20, -0.45, vLocalPos.z) * 0.080;
                float beltY = vLocalPos.y - tailSweep;
                float cheatMain = smoothstep(0.003, 0.0, abs(beltY - 0.324) - 0.011);
                float cheatGold = smoothstep(0.002, 0.0, abs(beltY - 0.338) - 0.0035);
                fuseCol = mix(fuseCol, liveryCol, cheatMain);
                fuseCol = mix(fuseCol, goldTrim, cheatGold * 0.90);

                float noseCone = smoothstep(0.458, 0.480, vLocalPos.z);
                float apuCone  = smoothstep(-0.445, -0.470, vLocalPos.z);
                fuseCol = mix(fuseCol, vec3(0.16, 0.17, 0.19), noseCone * 0.85);
                fuseCol = mix(fuseCol, vec3(0.28, 0.30, 0.34), apuCone * 0.75);

                bool inCabinSpan = (abs(vLocalPos.x) > 0.056 && vLocalPos.z > -0.25 && vLocalPos.z < 0.29 &&
                                    vLocalPos.y > 0.336 && vLocalPos.y < 0.366);
                float winGlow = 0.0;
                if (inCabinSpan) {
                    float wU = fract(vLocalPos.z * 36.0) - 0.5;
                    float wV = (vLocalPos.y - 0.351) / 0.011;
                    bool nearDoor = (abs(vLocalPos.z - 0.275) < 0.012) || (abs(vLocalPos.z + 0.235) < 0.012);
                    float ovalDist = (wU * wU) / (0.28 * 0.28) + wV * wV;
                    if (!nearDoor && ovalDist < 1.0) {
                        fuseCol = vec3(0.06, 0.10, 0.15);
                        winGlow = smoothstep(0.15, 0.85, uNightFactor) * 1.15;
                        reflBlend = 0.55;
                    } else if (nearDoor) {
                        fuseCol *= 0.88;
                    }
                }
                float panelSeam = smoothstep(0.94, 0.99, fract(vLocalPos.z * 12.0)) * 0.035;
                albedo = toLinear(fuseCol - vec3(panelSeam));
                emissive = toLinear(vec3(1.0, 0.84, 0.52)) * winGlow;
                specPow = 115.0;
                specStrength = 0.68;
                if (winGlow < 0.01) reflBlend = 0.26;
            } else {
                specStrength = (mType == 8 || mType == 9 || mType == 20) ? 0.52 : (0.07 + uWeatherWetness * 0.22);
                reflBlend = (mType == 8 || mType == 9 || mType == 20) ? 0.22 : 0.0;
            }
        }
    }

    albedo *= (1.0 - 0.18 * uWeatherWetness);
    float nDotSun = dot(normal, sunDir);
    float shadow = (nDotSun > 0.001 && fragDistSq < uShadowMaxDistSq) ? computeCityShadow(vWorldPos, normal, sunDir) : 1.0;
    float cloudShadow = 1.0;
    if (uCloudCoverage > 0.06 && uShadowStrength > 0.01 && sunDir.y > 0.02) {
        vec2 cXZ = (vWorldPos.xz + uCityWorldOffset) - vec2(mod(uTime * 11.5, 8192.0), mod(uTime * 5.2, 8192.0));
        float cn = worldNoisePeriodic(cXZ * (1.0 / 1024.0), 8.0) * 0.65
                 + worldNoisePeriodic(cXZ * (1.0 / 512.0) + vec2(3.1, 1.7), 16.0) * 0.35;
        float cThresh = mix(0.62, 0.28, clamp(uCloudCoverage, 0.0, 1.0));
        float cCov = smoothstep(cThresh, cThresh + 0.22, cn);
        cloudShadow = mix(1.0, mix(0.46, 0.34, clamp(uCloudCoverage - 0.5, 0.0, 0.5)), cCov * smoothstep(0.06, 0.35, uCloudCoverage));
    }
    shadow *= cloudShadow;
    float diff = max(nDotSun, 0.0) * shadow;
    float spec = (nDotSun > 0.001) ? (pow(max(dot(normal, halfVec), 0.0), specPow) * specStrength * shadow) : 0.0;

    float hemi = 0.5 + 0.5 * normal.y;
    vec3 indirectLight = mix(ambientLin * 0.72, ambientLin * 1.15 + zenithLin * 0.08, hemi);

    vec3 surfaceBase = albedo;
    if (reflBlend > 0.001) {
        vec3 skyRefl = mix(horizonLin, zenithLin, clamp(reflect(-viewDir, normal).y * 0.8 + 0.2, 0.0, 1.0));
        surfaceBase = mix(albedo, skyRefl, clamp(reflBlend, 0.0, 0.92));
    }
    vec3 translucent = (leafBacklight > 0.001) ? (albedo * sunColLin * leafBacklight * (0.45 + 0.55 * shadow)) : vec3(0.0);

    vec3 lit = surfaceBase * aoFactor * (indirectLight + sunColLin * diff * 0.94)
             + translucent
             + sunColLin * spec
             + computeAircraftExteriorLighting(vWorldPos, normal, viewDir, surfaceBase * aoFactor, specPow, specStrength)
             + emissive;

    lit = applyAtmosphericFog(lit, vWorldPos, fragDist, rayDir, zenithLin, horizonLin, sunColLin, sunDir);
    FragColor = vec4(lit, 1.0);
}
