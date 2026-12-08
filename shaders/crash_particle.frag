#version 330 core

in vec2 vUV;
in vec4 vColor;
in float vType;

out vec4 FragColor;

void main() {
    vec2 p = vUV * 2.0 - 1.0;
    float r = length(p);

    if (vType > 2.5) {
        // Tumbling irregular angular metallic debris fragment
        float ang = atan(p.y, p.x);
        float shardBound = 0.62 + 0.19 * sin(ang * 3.0 + 0.8) + 0.12 * cos(ang * 5.0 - 0.6);
        if (r > shardBound) discard;
        float rim = smoothstep(shardBound, shardBound - 0.14, r);
        float shade = 0.50 + 0.45 * clamp(dot(p, vec2(-0.65, 0.75)) * 1.4 + 0.5, 0.0, 1.0);
        FragColor = vec4(vColor.rgb * shade, vColor.a * rim);
        return;
    }

    if (vType > 1.5) {
        // High-energy glowing HDR impact spark
        float streak = smoothstep(1.0, 0.05, r);
        float core = smoothstep(0.55, 0.0, r);
        vec3 col = vColor.rgb * (1.8 + 2.8 * core);
        FragColor = vec4(col, vColor.a * streak);
        return;
    }

    if (vType > 0.5) {
        // Flickering HDR fire plume
        float wobble = 0.14 * sin(p.x * 5.0 + p.y * 4.0);
        float mask = smoothstep(0.95, 0.10, r + wobble);
        float hotCore = smoothstep(0.58, 0.0, r);
        vec3 fireCol = mix(vColor.rgb, vec3(2.8, 2.2, 1.0), hotCore * 0.65);
        FragColor = vec4(fireCol, vColor.a * mask);
        return;
    }

    // Soft volumetric dark/grey damage smoke puff
    float smokeMask = smoothstep(1.0, 0.14, r);
    float puffShade = 0.78 + 0.22 * (1.0 - r);
    FragColor = vec4(vColor.rgb * puffShade, vColor.a * smokeMask);
}
