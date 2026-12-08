#version 330 core

layout(location = 0) in vec3 aPos;

uniform mat4 uView;
uniform mat4 uProjection;

out vec3 vTexDir;

void main() {
    vTexDir = aPos;
    vec4 clipPos = uProjection * uView * vec4(aPos, 1.0);
    // Force depth z/w = 1.0 so the skybox always sits at the far plane behind all geometry
    gl_Position = clipPos.xyww;
}
