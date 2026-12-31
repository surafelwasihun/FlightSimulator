#version 330 core

in vec2 vUV;
in vec3 vLocalPos;
in vec3 vNormal;
in float vPane;

out vec4 FragColor;

uniform float uTime;
uniform float uRain;
uniform float uSnow;
uniform float uSpeed01;
uniform float uFog;
uniform float uIce;
uniform float uNight;
uniform vec2  uFlow;      // drift direction of the water film in pane UV space
uniform vec2  uWiperPos;  // blade progress per front pane (left, right)
uniform float uWiperOn;
uniform float uBoeingDeck; // 1.0 = 737 large panes cleared by the 3D wiper arms
uniform vec3  uSunDirLocal;
uniform vec3  uLightColor;
uniform vec3  uAmbientColor;
uniform vec3  uCameraLocalPos;
uniform float uSunFacing;

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 345.45));
    p += dot(p, p + 34.345);
    return fract(p.x * p.y);
}

float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

// Beaded water film: cells that slowly slide with gravity and airflow.
float dropletField(vec2 uv, float density, float speed) {
    if (density < 0.01) return 0.0;
    float acc = 0.0;
    for (int layer = 0; layer < 3; ++layer) {
        float scale = 16.0 + float(layer) * 12.0;
        vec2 p = uv * scale;
        vec2 id = floor(p);
        vec2 f = fract(p) - 0.5;
        float h = hash21(id + float(layer) * 23.7);
        if (h < density * 0.50) {
            vec2 c = vec2(hash21(id + 4.1), hash21(id + 8.3)) - 0.5;
            float slide = fract(uTime * (0.03 + 0.09 * hash21(id + 2.7)) + h);
            c += uFlow * slide * (0.20 + 0.55 * speed);
            c = fract(c + 0.5) - 0.5;
            float rad = mix(0.10, 0.22, hash21(id + 12.9)) * mix(1.0, 0.75, speed);
            vec2 d = f - c;
            d.y /= (1.0 + speed * 1.6);
            float len = length(d);
            float body = 1.0 - smoothstep(rad * 0.28, rad, len);
            float core = 1.0 - smoothstep(0.0, rad * 0.62, len);
            float rim = max(body - core, 0.0);
            acc = max(acc, body * 0.42 + rim * 0.58);
        }
    }
    acc += (1.0 - smoothstep(0.55, 0.95, vnoise(uv * 34.0 + uTime * 0.03))) * density * 0.03;
    return clamp(acc, 0.0, 1.0);
}

float iceField(vec2 uv) {
    vec2 g = uv * vec2(13.0, 8.0);
    vec2 id = floor(g);
    vec2 f = fract(g);
    float best = 8.0;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            vec2 o = vec2(float(x), float(y));
            vec2 pt = o + vec2(hash21(id + o), hash21(id + o + 17.3)) - f;
            best = min(best, dot(pt, pt));
        }
    }
    float crystals = 1.0 - smoothstep(0.0, 0.16, best);
    float frost = smoothstep(0.62, 0.95, vnoise(uv * 34.0)) * 0.5;
    return clamp(crystals + frost, 0.0, 1.0);
}

// Returns x = cleared band, y = visible wiper arm/blade.
vec2 wiperMask(vec2 uv, float progress, bool leftPane) {
    float pivotX = leftPane ? 0.0 : 1.0;
    float dirSign = leftPane ? 1.0 : -1.0;
    vec2 pivot = vec2(pivotX, 0.02);
    float ang = mix(0.08, 1.30, clamp(progress, 0.0, 1.0));
    vec2 dir = normalize(vec2(cos(ang) * dirSign, sin(ang)));
    vec2 d = uv - pivot;
    float along = dot(d, dir);
    float across = abs(dot(d, vec2(-dir.y, dir.x)));

    float clear = (1.0 - smoothstep(0.02, 0.16, across)) * step(0.0, along);
    float rubber = (1.0 - smoothstep(0.014, 0.034, across)) *
                   step(0.30, along) * step(along, 1.02);
    float arm = (1.0 - smoothstep(0.005, 0.014, across)) *
                step(0.0, along) * step(along, 1.02);
    float hub = 1.0 - smoothstep(0.028, 0.048, length(d));
    float blade = clamp(max(max(arm, rubber * 0.9), hub), 0.0, 1.0);
    return vec2(clamp(clear, 0.0, 1.0), blade);
}

// Boeing 737 front pane: cleared band follows the 3D wiper arm and blade.
// Pane is 1.0 m wide (pivot at the outboard lower corner, x = 0) and 1.15 m along the slope.
float deckWiperClear(vec2 uv, float progress, bool leftPane) {
    float xm = (leftPane ? uv.x : 1.0 - uv.x);
    float ym = uv.y * 1.15;
    vec2 p = vec2(xm, ym);
    float phi = mix(0.21, 1.19, clamp(progress, 0.0, 1.0));
    vec2 dir = vec2(cos(phi), sin(phi));
    vec2 side = vec2(-dir.y, dir.x);
    float across = abs(dot(p, side));
    float along = dot(p, dir);
    float band = (1.0 - smoothstep(0.055, 0.125, across)) * step(0.24, along) * (1.0 - smoothstep(0.83, 0.92, along));
    float hub = 1.0 - smoothstep(0.03, 0.06, length(p));
    return clamp(max(band, hub), 0.0, 1.0);
}

void main() {
    vec2 uv = vUV;
    float speed = clamp(uSpeed01, 0.0, 1.0);
    float precipitation = clamp(uRain + uSnow * 0.85, 0.0, 1.0);

    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCameraLocalPos - vLocalPos);

    float density = precipitation * (1.0 - 0.45 * speed) *
                    (0.55 + 0.45 * vnoise(uv * 7.0 + vPane * 11.0));
    float drops = dropletField(uv, density, speed);

    float clear = 0.0;
    float blade = 0.0;
    if (vPane < 1.5 && uWiperOn > 0.01) {
        bool leftPane = (vPane < 0.5);
        float prog = leftPane ? uWiperPos.x : uWiperPos.y;
        if (uBoeingDeck > 0.5) {
            clear = deckWiperClear(uv, prog, leftPane) * (precipitation > 0.01 ? 1.0 : 0.0);
            blade = 0.0;
        } else {
            vec2 wm = wiperMask(uv, prog, leftPane);
            clear = wm.x * (precipitation > 0.01 ? 1.0 : 0.0);
            blade = wm.y;
        }
    }
    drops *= (1.0 - clear * 0.94);

    float fog = clamp(uFog, 0.0, 1.0) * (0.28 + 0.72 * smoothstep(0.05, 0.95, uv.y));
    fog *= 0.75 + 0.25 * vnoise(uv * 12.0 + vec2(0.0, uTime * 0.02));
    fog *= (1.0 - clear * 0.35);
    float ice = clamp(uIce, 0.0, 1.0) * iceField(uv);
    ice *= (1.0 - clear * 0.55);

    // Glass body: Fresnel sky/ambient reflection plus a soft solar glint.
    float fresnel = pow(1.0 - abs(dot(N, V)), 3.0);
    vec3 skyRefl = mix(uAmbientColor, uLightColor, 0.45);
    float sunGlint = pow(max(dot(reflect(-normalize(uSunDirLocal), N), V), 0.0), 90.0);
    vec3 color = vec3(0.035, 0.055, 0.070) + skyRefl * fresnel * 0.55;
    color += uLightColor * sunGlint * (0.9 + 0.8 * uSunFacing) * (1.0 - uNight * 0.55);

    vec3 dropCol = mix(vec3(0.030, 0.045, 0.060), uLightColor * 0.35 + skyRefl * 0.15, 0.45);
    color = mix(color, dropCol, drops * 0.60);
    color += uLightColor * pow(drops, 6.0) * 0.10;

    vec3 fogCol = mix(vec3(0.42, 0.47, 0.52), uLightColor, 0.25);
    color = mix(color, fogCol, fog * 0.68);

    vec3 iceCol = mix(vec3(0.58, 0.68, 0.80), uLightColor, 0.20);
    color = mix(color, iceCol, ice * 0.62);
    color += vec3(0.06, 0.09, 0.12) * ice * pow(vnoise(uv * 60.0), 3.0);

    color += skyRefl * clear * 0.10;
    color = mix(color, vec3(0.020, 0.024, 0.028), blade * 0.85);

    float alpha = clamp(drops * 0.52 + fog * 0.62 + ice * 0.70 +
                        fresnel * 0.10 + sunGlint * 0.35 + blade * 0.82, 0.0, 0.94);
    FragColor = vec4(color, alpha);
}
