#version 330 core

in vec2 vUV;
in float vAlpha;
in float vIsSnow;
in vec3 vLightLin;

out vec4 FragColor;

void main() {
    vec2 centered = vUV * 2.0 - 1.0;

    if (vIsSnow > 0.5) {
        float r = length(centered);
        float mask = smoothstep(1.0, 0.12, r);
        // Pre-linearized snow highlight tint (avoids per-fragment pow)
        vec3 snowCol = vec3(0.818, 0.875, 0.960) * clamp(vLightLin + vec3(0.28), 0.25, 1.25);
        FragColor = vec4(snowCol, vAlpha * mask);
    } else {
        // Tapered translucent rain streak with specular highlight core
        float edgeX = 1.0 - smoothstep(0.08, 1.0, abs(centered.x));
        float edgeY = 1.0 - smoothstep(0.22, 1.0, abs(centered.y));
        vec3 rainCol = vec3(0.517, 0.668, 0.840) * clamp(vLightLin + vec3(0.26), 0.24, 1.25);
        FragColor = vec4(rainCol, vAlpha * edgeX * edgeY);
    }
}
