#version 330 core

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vTexCoord;

uniform sampler2D uDisplayTex;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform vec3 uAmbientColor;
uniform float uBacklight;
uniform float uNightFactor;
uniform float uHudGlass; // 1.0 for the transparent fighter HUD combiner glass quad

out vec4 FragColor;

vec3 toLinear(vec3 srgb) {
    return pow(max(srgb, vec3(0.0)), vec3(2.2));
}

void main() {
    vec4 tex = texture(uDisplayTex, vTexCoord);
    vec3 texLin = toLinear(tex.rgb);

    vec3 n = normalize(vNormal);
    vec3 lDir = normalize(uSunDir);
    float diff = max(dot(n, lDir), 0.0);
    vec3 sunLin = toLinear(min(uSunColor, vec3(1.0)));
    vec3 ambLin = toLinear(uAmbientColor);

    // Tempered avionics glass antireflective sheen + subtle dial-edge bezel vignette
    vec2 cellGlint = abs(fract(vTexCoord * vec2(3.0, 2.0)) - 0.5);
    float glassVignette = 1.0 - smoothstep(0.36, 0.50, max(cellGlint.x, cellGlint.y)) * 0.14;
    float glint = pow(clamp(diff, 0.0, 1.0), 10.0) * (1.0 - uNightFactor * 0.85) * 0.10;

    vec3 dayIllum = ambLin * 1.12 + sunLin * (diff * 0.72);
    float dayEmis = 0.86 * clamp(uBacklight * 1.75, 0.50, 1.08);
    float nightEmis = 1.50 * clamp(uBacklight, 0.14, 1.18);
    float emisScale = mix(dayEmis, nightEmis, uNightFactor);

    // Subtle warm incandescent instrument night tint when dimmed at night
    vec3 backlightTint = mix(vec3(1.0), vec3(0.95, 0.98, 1.02), uNightFactor * 0.5);
    if (uHudGlass > 0.5) {
        // HUD combiner glass: only the glyph pixels are drawn (alpha from atlas); empty glass is discarded
        // so the sky and terrain passes that follow leave the rest of the combiner clear.
        float a = tex.a;
        if (a < 0.04) discard;
        vec3 hudCol = texLin * 3.0 * (0.65 + 0.75 * clamp(uBacklight, 0.25, 1.0)) * (0.75 + 0.45 * (1.0 - uNightFactor));
        FragColor = vec4(hudCol, clamp(a * 2.0, 0.0, 1.0));
        return;
    }

    vec3 lit = texLin * glassVignette * (dayIllum + backlightTint * emisScale) + sunLin * glint;
    FragColor = vec4(lit, 1.0);
}
