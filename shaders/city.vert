#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aTexCoord;
layout (location = 3) in float aPartId;

// Per-instance attributes (active when uIsInstanced == true)
layout (location = 4) in vec4 iPosYaw;     // xyz = camera-relative world pos, w = yaw (radians)
layout (location = 5) in vec4 iScaleMat;   // xyz = scale (m), w = material type
layout (location = 6) in vec4 iColorSeed;  // rgb = color tint, w = procedural seed phase

uniform mat4 uProjection;
uniform mat4 uView;
uniform bool uIsInstanced;
uniform vec3 uChunkRelOffset;
uniform float uTime;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vTexCoord;
out vec3 vBaseColor;
out vec3 vBaseColorLin;
out float vMatType;
out float vPartId;
out float vSeedPhase;
out float vHeightMeters;
out vec3 vLocalPos;
out float vIsInstanced;

void main() {
    if (uIsInstanced) {
        vec3 scaled = aPos * iScaleMat.xyz;
        float sway = 0.0;
        if (abs(iScaleMat.w - 6.0) < 0.25 && aPartId > 0.5 && aPartId < 1.5) {
            sway = sin(uTime * 1.65 + iColorSeed.w * 6.283 + iPosYaw.x * 0.09 + iPosYaw.z * 0.07)
                 * (0.14 * clamp(aPos.y, 0.0, 1.0) * min(iScaleMat.y * 0.08, 1.8));
        }

        float c = cos(iPosYaw.w);
        float s = sin(iPosYaw.w);

        vec3 rotatedPos = vec3(
            scaled.x * c + scaled.z * s + sway,
            scaled.y,
            -scaled.x * s + scaled.z * c + sway * 0.45
        );

        vec3 localNormal = normalize(aNormal / max(iScaleMat.xyz, vec3(0.05)));
        vec3 rotatedNormal = normalize(vec3(
            localNormal.x * c + localNormal.z * s,
            localNormal.y,
            -localNormal.x * s + localNormal.z * c
        ));

        vWorldPos = iPosYaw.xyz + rotatedPos;
        vNormal = rotatedNormal;

        float horizExtent = (abs(aNormal.z) >= abs(aNormal.x))
            ? (aPos.x * iScaleMat.x)
            : (aPos.z * iScaleMat.z);
        bool isWallPart = (aPartId < 0.5) || (abs(aPartId - 6.0) < 0.25);
        vTexCoord = (abs(aNormal.y) < 0.45 && isWallPart)
            ? vec2(horizExtent, aPos.y * iScaleMat.y)
            : (aTexCoord * vec2(max(iScaleMat.x, iScaleMat.z), max(iScaleMat.y, 1.0)));

        vBaseColor = iColorSeed.rgb;
        vBaseColorLin = pow(max(vBaseColor, vec3(0.0)), vec3(2.2));
        vMatType = iScaleMat.w;
        vPartId = aPartId;
        vSeedPhase = iColorSeed.w;
        vHeightMeters = aPos.y * iScaleMat.y;
        vLocalPos = aPos;
        vIsInstanced = 1.0;
    } else {
        vWorldPos = aPos + uChunkRelOffset;
        vNormal = normalize(aNormal);
        vTexCoord = aTexCoord;
        vBaseColor = vec3(1.0);
        vBaseColorLin = vec3(1.0);
        vMatType = floor(aPartId + 0.5);
        vPartId = aPartId;
        vSeedPhase = 0.0;
        vHeightMeters = aPos.y;
        vLocalPos = vec3(0.0, 0.5, 0.0);
        vIsInstanced = 0.0;
    }

    gl_Position = uProjection * uView * vec4(vWorldPos, 1.0);
}
