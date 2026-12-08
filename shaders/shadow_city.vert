#version 330 core

layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec2 aTexCoord;
layout (location = 3) in float aPartId;

layout (location = 4) in vec4 iPosYaw;
layout (location = 5) in vec4 iScaleMat;
layout (location = 6) in vec4 iColorSeed;

uniform mat4 uLightViewProj;
uniform bool uIsInstanced;
uniform vec3 uChunkRelOffset;
uniform float uTime;

void main() {
    vec3 worldPos;
    if (uIsInstanced) {
        vec3 scaled = aPos * iScaleMat.xyz;
        float mType = iScaleMat.w;
        float sway = 0.0;
        if (abs(mType - 6.0) < 0.25 && aPartId > 0.5 && aPartId < 1.5) {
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
        worldPos = iPosYaw.xyz + rotatedPos;
    } else {
        worldPos = aPos + uChunkRelOffset;
    }
    gl_Position = uLightViewProj * vec4(worldPos, 1.0);
}
