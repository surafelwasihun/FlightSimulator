#version 330 core

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vTexCoord;
in vec3 vLocalPos;
in vec3 vLocalNormal;

uniform vec3 uCameraPos;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform vec3 uAmbientColor;
uniform vec3 uSkyHorizonColor;
uniform vec3 uSkyZenithColor;
uniform float uAircraftAltitude;
uniform float uVisibilityMeters;
uniform float uWeatherWetness;
uniform float uWeatherSnowCover;
uniform float uNightFactor;

uniform vec3 uMatDiffuse;
uniform vec3 uMatSpecular;
uniform vec3 uMatEmissive;
uniform float uMatShininess;
uniform int uAcMatKind;     // 0=generic,1=brushed metal,2=canopy glass,3=exhaust glow,4=rubber tire,5=bulb lens,6=airframe skin,7=control surface,8=cockpit trim
uniform float uAcBeamAlpha; // >0 for volumetric exterior light beam shafts
uniform bool uHasTexture;
uniform sampler2D uDiffuseTex;
uniform sampler2DArrayShadow uShadowMap;

uniform int uCascadeCount;
uniform int uShadowPcfTaps;
uniform float uShadowStrength;
uniform float uShadowTexelSize;
uniform mat4 uLightViewProj[3];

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

vec3 evalAircraftSpotAir(vec3 worldPos, vec3 normal, vec3 viewDir, vec3 albedo, float specPow, float specStr,
                         vec3 lightPos, vec3 lightDir, vec3 lightCol, float cosInner, float cosOuter, float maxRange) {
    vec3 delta = worldPos - lightPos;
    if (dot(delta, lightDir) <= 0.0) return vec3(0.0);
    float d2 = dot(delta, delta);
    if (d2 > maxRange * maxRange || d2 < 0.09) return vec3(0.0);
    float d = sqrt(d2);
    vec3 toSurf = delta / d;
    float cone = smoothstep(cosOuter, cosInner, dot(toSurf, lightDir));
    if (cone <= 0.0001) return vec3(0.0);
    float atten = (1.0 / (1.0 + 0.02 * d + 0.0005 * d2)) * smoothstep(maxRange, maxRange * 0.45, d);
    vec3 L = -toSurf;
    float ndl = max(dot(normal, L), 0.0);
    vec3 H = normalize(L + viewDir);
    float sp = pow(max(dot(normal, H), 0.0), specPow) * specStr;
    return lightCol * cone * atten * (albedo * ndl + vec3(sp));
}

float computeAircraftShadow(vec3 worldPos, vec3 normal, vec3 sunDir) {
    if (uCascadeCount <= 0 || uShadowStrength <= 0.001) return 1.0;
    vec3 p = worldPos + normal * 0.08;
    float nDotL = max(dot(normal, sunDir), 0.0);
    float texel = max(uShadowTexelSize, 1.0 / 2048.0);
    vec4 clip0 = uLightViewProj[0] * vec4(p, 1.0);
    vec3 ndc0 = clip0.xyz / clip0.w;
    vec3 proj0 = ndc0 * 0.5 + 0.5;
    if (max(abs(ndc0.x), abs(ndc0.y)) < 0.94 && proj0.z > 0.01 && proj0.z < 0.99) {
        float bias = max(0.0010 * (1.0 - nDotL), 0.00025);
        float cmpZ = clamp(proj0.z - bias, 0.0, 0.9999);
        float sh = 0.0;
        sh += texture(uShadowMap, vec4(proj0.xy + vec2(-texel, -texel), 0.0, cmpZ));
        sh += texture(uShadowMap, vec4(proj0.xy + vec2( texel, -texel), 0.0, cmpZ));
        sh += texture(uShadowMap, vec4(proj0.xy + vec2(-texel,  texel), 0.0, cmpZ));
        sh += texture(uShadowMap, vec4(proj0.xy + vec2( texel,  texel), 0.0, cmpZ));
        return mix(1.0, sh * 0.25, uShadowStrength);
    }
    return 1.0;
}

void main() {
    vec3 normal = normalize(vNormal);
    vec3 sunDir = normalize(uSunDir);
    vec3 viewDir = normalize(uCameraPos - vWorldPos);

    // Volumetric translucent exterior light beam shaft pass
    if (uAcBeamAlpha > 0.001) {
        float axialFade = smoothstep(0.0, 0.06, -vLocalPos.z) * (1.0 - smoothstep(0.32, 1.0, -vLocalPos.z));
        float edgeFade = pow(abs(dot(normal, viewDir)), 1.55);
        float beamAlpha = clamp(axialFade * edgeFade * uAcBeamAlpha, 0.0, 0.55);
        if (beamAlpha < 0.002) discard;
        FragColor = vec4(uMatEmissive * (0.65 + 0.55 * (1.0 + vLocalPos.z)), beamAlpha);
        return;
    }

    vec3 baseColor = toLinear(uMatDiffuse);
    if (uHasTexture) {
        baseColor *= texture(uDiffuseTex, vTexCoord).rgb;
    }

    vec3 sunColLin  = toLinear(min(uSunColor, vec3(1.0))) * max(max(uSunColor.r, max(uSunColor.g, uSunColor.b)), 1.0);
    vec3 ambientLin = toLinear(uAmbientColor);
    vec3 horizonLin = toLinear(uSkyHorizonColor);
    vec3 zenithLin  = toLinear(uSkyZenithColor);
    vec3 specMatLin = toLinear(uMatSpecular);
    vec3 emisLin    = toLinear(uMatEmissive) * 2.2;
    float effShininess = uMatShininess;
    float envReflScale = 0.24;
    float metallicMix  = 0.0;
    bool isGlass = (uAcMatKind == 2);
    bool isLens  = (uAcMatKind == 5);

    if (uAcMatKind == 6) {
        // Airframe hull & wing skins: structural station frame & wing rib seams in local airframe meters
        float stationRing = smoothstep(0.47, 0.50, abs(fract(vLocalPos.z * 1.08) - 0.5));
        float ribSeam     = smoothstep(0.475, 0.50, abs(fract(vLocalPos.x * 1.45) - 0.5));
        float seamMask    = max(stationRing, ribSeam * step(0.85, abs(vLocalPos.x)));
        baseColor *= (1.0 - seamMask * 0.065);

        // Subtle aft nacelle exhaust plume wear & belly service panel shading
        float nacelleSoot = smoothstep(1.2, 5.2, vLocalPos.z) *
                            (1.0 - smoothstep(0.55, 1.45, abs(abs(vLocalPos.x) - 0.90))) *
                            smoothstep(0.45, -0.35, vLocalPos.y);
        baseColor *= (1.0 - nacelleSoot * 0.12);

        // Anti-glare matte charcoal radome cap on forward nose tip
        if (vLocalPos.z < -6.18) {
            float capMask = smoothstep(-6.18, -6.34, vLocalPos.z);
            baseColor = mix(baseColor, toLinear(vec3(0.08, 0.09, 0.11)), capMask);
            specMatLin = mix(specMatLin, vec3(0.16), capMask);
            effShininess = mix(effShininess, 28.0, capMask);
        }

        // Business-jet oval passenger cabin window belt along sides of white cabin hull
        if (abs(vLocalPos.x) > 0.38 && abs(vLocalNormal.x) > 0.58 &&
            vLocalPos.z > -1.80 && vLocalPos.z < 1.38 &&
            vLocalPos.y > 0.14 && vLocalPos.y < 0.48) {
            float bayU = fract((vLocalPos.z + 1.80) / 0.53) - 0.5;
            float bayV = (vLocalPos.y - 0.31) / 0.11;
            float ovalDist = bayU * bayU * 4.4 + bayV * bayV;
            float winMask = 1.0 - smoothstep(0.58, 0.88, ovalDist);
            if (winMask > 0.01) {
                vec3 glassCol = toLinear(vec3(0.04, 0.09, 0.16));
                baseColor = mix(baseColor, glassCol, winMask * 0.92);
                specMatLin = mix(specMatLin, vec3(0.95), winMask);
                effShininess = mix(effShininess, 180.0, winMask);
                envReflScale = mix(envReflScale, 0.65, winMask);
                emisLin += toLinear(vec3(1.00, 0.78, 0.42)) * (winMask * smoothstep(0.15, 0.80, uNightFactor) * 0.55);
            }
        }
        envReflScale = max(envReflScale, 0.38);
    } else if (uAcMatKind == 7) {
        // Movable flight control surfaces & flaps: chordwise structural rib seams
        float chordSeam = smoothstep(0.47, 0.50, abs(fract(vLocalPos.x * 2.6) - 0.5));
        baseColor *= (1.0 - chordSeam * 0.075);
        envReflScale = 0.30;
    } else if (uAcMatKind == 1) {
        // Brushed aerospace alloy / titanium (DarkMetal nacelles, oleo struts, rims, cockpit anodized bezels)
        float brush = (sin(vLocalPos.z * 78.0 + vLocalPos.x * 18.0) * 0.5 + 0.5) * 0.08;
        baseColor *= (0.94 + brush);
        effShininess = max(effShininess, 132.0);
        envReflScale = 0.74;
        metallicMix  = 0.62;
    } else if (isGlass) {
        // Canopy & flight deck windshield glass: deep coat tint + strong reflection + subtle cockpit glow
        effShininess = max(effShininess, 220.0);
        envReflScale = 0.92;
        emisLin += toLinear(vec3(0.18, 0.45, 0.58)) * (0.04 + 0.20 * smoothstep(0.20, 0.85, uNightFactor));
    } else if (uAcMatKind == 3) {
        // Turbine exhaust cone: glowing radial thermal core inside metallic nozzle collar
        float rad = clamp(length(vec2(abs(abs(vLocalPos.x) - 0.90), vLocalPos.y - 0.34)) / 0.26, 0.0, 1.0);
        vec3 coreHeat = mix(toLinear(vec3(1.00, 0.78, 0.34)), toLinear(vec3(0.88, 0.26, 0.06)), smoothstep(0.15, 0.88, rad));
        emisLin = mix(coreHeat * max(length(uMatEmissive) * 0.85, 0.15), toLinear(uMatEmissive) * 0.65, rad);
        baseColor = mix(toLinear(vec3(0.32, 0.22, 0.18)), toLinear(vec3(0.16, 0.17, 0.19)), smoothstep(0.45, 0.98, rad));
        envReflScale = 0.35;
    } else if (uAcMatKind == 4) {
        // Rubber landing-gear tires: circumferential tread grooves & matte finish
        float tread = sin(vLocalPos.y * 42.0 + vLocalPos.z * 42.0) * 0.06;
        baseColor = clamp(baseColor + vec3(tread * 0.02), vec3(0.008), vec3(0.06));
        effShininess = 22.0;
        envReflScale = 0.05;
    } else if (isLens) {
        // Optical light lens bulb: central optical filament hotspot + beveled glass lens sheen
        float centerHot = pow(max(dot(normal, viewDir), 0.0), 2.0);
        emisLin *= (0.85 + 1.45 * centerHot);
        effShininess = 180.0;
        envReflScale = 0.68;
    } else if (uAcMatKind == 8) {
        // Cockpit anti-glare & interior upholstery micro-pebble grain
        float grain = fract(sin(dot(floor(vLocalPos * 140.0), vec3(12.9898, 78.233, 37.719))) * 43758.5453);
        baseColor *= (0.94 + grain * 0.09);
        effShininess = min(effShininess, 32.0);
        envReflScale = 0.08;
    } else {
        vec2 seamGrid = abs(fract(vTexCoord * 8.0) - 0.5);
        float panelEdge = smoothstep(0.47, 0.50, max(seamGrid.x, seamGrid.y));
        baseColor *= (1.0 - panelEdge * 0.06);
    }

    // Rain-wet surface sheen & subtle bead shimmer on exterior painted/metal upper surfaces
    if (uWeatherWetness > 0.04 && uAcMatKind != 8) {
        effShininess = mix(effShininess, max(effShininess, 175.0), uWeatherWetness);
        specMatLin = mix(specMatLin, vec3(0.95), uWeatherWetness * 0.35);
        baseColor *= (1.0 - 0.10 * uWeatherWetness * clamp(normal.y, 0.0, 1.0));
    }

    float hemi = 0.5 + 0.5 * normal.y;
    vec3 skyBounce = ambientLin * 1.15;
    vec3 groundBounce = vec3(0.0218, 0.0331, 0.0133);
    vec3 ambient = mix(groundBounce, skyBounce, hemi) * baseColor * (1.0 - 0.55 * metallicMix);

    float shadow = computeAircraftShadow(vWorldPos, normal, sunDir);
    float diff = max(dot(normal, sunDir), 0.0) * shadow;
    vec3 diffuse = diff * sunColLin * baseColor * (1.0 - 0.45 * metallicMix);

    vec3 halfVec = normalize(sunDir + viewDir);
    float spec = pow(max(dot(normal, halfVec), 0.0), effShininess) * shadow;
    vec3 specTint = mix(specMatLin, max(baseColor, specMatLin), metallicMix * 0.65);
    vec3 specular = spec * specTint * sunColLin * 1.15;

    // Sky/sun environment Fresnel reflection on clearcoat hull, brushed metal, and canopy glass
    vec3 reflDir = reflect(-viewDir, normal);
    vec3 reflEnv = mix(horizonLin, zenithLin, clamp(reflDir.y * 0.82 + 0.18, 0.0, 1.0));
    float reflSunGlint = pow(max(dot(reflDir, sunDir), 0.0), isGlass ? 96.0 : 28.0) * shadow;
    reflEnv += sunColLin * reflSunGlint * (isGlass ? 1.15 : (0.42 + 0.44 * metallicMix));

    float f0 = isGlass ? 0.05 : mix(0.04, 0.36, metallicMix);
    float fresnel = f0 + (1.0 - f0) * pow(1.0 - max(dot(normal, viewDir), 0.0), isGlass ? 3.5 : 4.2);
    vec3 rimReflect = reflEnv * fresnel * (envReflScale + 0.28 * uWeatherWetness) * max(length(specMatLin) * 0.58, 0.30);

    vec3 result = ambient + diffuse + specular + rimReflect + emisLin;
    if (uAcLightMask != 0) {
        if ((uAcLightMask & 4) != 0) {
            vec3 dVec = vWorldPos - uAcStandPos;
            float d2 = dot(dVec, dVec);
            if (d2 < 36.0 * 36.0) {
                float d = sqrt(max(d2, 0.04));
                float att = (1.0 / (1.0 + 0.14 * d + 0.01 * d2)) * smoothstep(36.0, 8.0, d);
                vec3 L = -dVec / d;
                float nTerm = max(dot(normal, L) * 0.65 + 0.35, 0.15);
                result += uAcStandColor * att * (baseColor * nTerm);
            }
        }
        if ((uAcLightMask & 1) != 0) {
            result += evalAircraftSpotAir(vWorldPos, normal, viewDir, baseColor, effShininess, 0.35,
                                          uAcLandPosL, uAcLandDir, uAcLandColor, 0.96, 0.87, 160.0);
            result += evalAircraftSpotAir(vWorldPos, normal, viewDir, baseColor, effShininess, 0.35,
                                          uAcLandPosR, uAcLandDir, uAcLandColor, 0.96, 0.87, 160.0);
        }
        if ((uAcLightMask & 2) != 0) {
            result += evalAircraftSpotAir(vWorldPos, normal, viewDir, baseColor, effShininess, 0.35,
                                          uAcTaxiPos, uAcTaxiDir, uAcTaxiColor, 0.90, 0.72, 85.0);
        }
    }

    vec3 toFrag = vWorldPos - uCameraPos;
    float dist = length(toFrag);
    float visMeters = max(uVisibilityMeters, 150.0);
    float altFactor = clamp(1.0 - uAircraftAltitude / 1800.0, 0.34, 1.0);
    float clearFactor = smoothstep(1400.0, 3600.0, visMeters);
    float density = (mix(1.74, 0.78, clearFactor) / visMeters) * mix(0.48, 1.0, altFactor);
    float fogFactor = clamp(1.0 - exp(-pow(dist * density, 1.75)), 0.0, 1.0);
    result = mix(result, horizonLin, fogFactor);

    FragColor = vec4(result, 1.0);
}
