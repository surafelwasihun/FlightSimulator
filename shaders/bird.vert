#version 330 core

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in float aWing;      // 0 = body, -1 = right wing, +1 = left wing

// Per-instance attributes
layout(location = 3) in vec4 iPosScale;   // xyz = camera-relative world position, w = scale
layout(location = 4) in vec4 iAttitude;   // x = yaw, y = pitch, z = roll, w = flap phase
layout(location = 5) in vec4 iColor;      // rgb = feather tint, w = camera distance

uniform mat4 uProjection;
uniform mat4 uView;
uniform float uFlapAmplitude;

out vec3 vNormal;
out vec3 vColor;
out float vDistance;

void main() {
    vec3 p = aPos;
    vec3 n = aNormal;

    if (abs(aWing) > 0.5) {
        // Wing flapping around the body (roll) axis; amplitude tapers toward the root.
        float bend = clamp(abs(p.x) / 0.5, 0.0, 1.0);
        float theta = sin(iAttitude.w) * uFlapAmplitude * bend * sign(aWing);
        float cs = cos(theta);
        float sn = sin(theta);
        p = vec3(p.x * cs - p.y * sn, p.x * sn + p.y * cs, p.z);
        n = vec3(n.x * cs - n.y * sn, n.x * sn + n.y * cs, n.z);
    }

    p *= iPosScale.w;

    float cy = cos(iAttitude.x), sy = sin(iAttitude.x);
    float cp = cos(iAttitude.y), sp = sin(iAttitude.y);
    float cr = cos(iAttitude.z), sr = sin(iAttitude.z);

    mat3 Ry = mat3(cy, 0.0, -sy, 0.0, 1.0, 0.0, sy, 0.0, cy);
    mat3 Rx = mat3(1.0, 0.0, 0.0, 0.0, cp, sp, 0.0, -sp, cp);
    mat3 Rz = mat3(cr, sr, 0.0, -sr, cr, 0.0, 0.0, 0.0, 1.0);
    mat3 R = Ry * Rz * Rx;

    vec3 world = iPosScale.xyz + R * p;
    vNormal = normalize(R * n);
    vColor = iColor.rgb;
    vDistance = iColor.w;

    gl_Position = uProjection * uView * vec4(world, 1.0);
}
