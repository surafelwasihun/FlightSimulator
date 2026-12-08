#version 330 core

layout (location = 0) in vec2 aCorner;        // [-1..1] quad corner
layout (location = 1) in vec4 aCloudPosScale; // xyz = wrapped base world XYZ, w = horiz radius (m)
layout (location = 2) in vec4 aCloudParams;   // x = vert half-height (m), y = seed, z = density, w = fluff

uniform mat4 uView;
uniform mat4 uProjection;
uniform vec2 uCamWrapXZ;
uniform float uCamWorldY;
uniform vec2 uWindOffsetXZ;
uniform float uCloudScaleMul;

out vec2 vQuadUv;
out float vSeed;
out float vDensity;
out float vDistFade;
out float vSunHeightBias;
out vec3 vWorldPos;

void main() {
    const float kWrapSpan = 9600.0;
    const float kHalfSpan = 4800.0;

    vec2 wrappedXZ = mod(aCloudPosScale.xz + uWindOffsetXZ - uCamWrapXZ + kHalfSpan, kWrapSpan) - kHalfSpan;
    vec3 center = vec3(wrappedXZ.x, aCloudPosScale.y, wrappedXZ.y);

    float radXZ = aCloudPosScale.w * uCloudScaleMul;
    float radY  = aCloudParams.x * uCloudScaleMul;

    vec3 camRight = normalize(vec3(uView[0][0], uView[1][0], uView[2][0]));
    vec3 camUpRaw = normalize(vec3(uView[0][1], uView[1][1], uView[2][1]));
    // Keep cumulus anvils mostly vertical so cloud bases stay grounded to the horizon while pitching
    vec3 billboardUp = normalize(mix(vec3(0.0, 1.0, 0.0), camUpRaw, 0.42));

    vec3 worldPos = center + camRight * (aCorner.x * radXZ) + billboardUp * (aCorner.y * radY);

    vec3 deltaToCam = center - vec3(0.0, uCamWorldY, 0.0);
    float dist3D = length(deltaToCam);
    float distXZ = length(wrappedXZ);

    // Distance fade at wrap perimeter & smooth optical breakup when approaching cockpit (<160 m)
    float outerFade = smoothstep(4700.0, 3150.0, distXZ);
    float nearFade  = smoothstep(radXZ * 0.25, radXZ * 1.15 + 65.0, dist3D);

    vQuadUv = aCorner;
    vSeed = aCloudParams.y;
    vDensity = aCloudParams.z;
    vDistFade = outerFade * nearFade;
    vSunHeightBias = clamp(aCorner.y * 0.5 + 0.5, 0.0, 1.0);
    vWorldPos = worldPos;

    gl_Position = uProjection * uView * vec4(worldPos, 1.0);
}
