#version 330 core

in vec2 vTexCoord;
in vec4 vColor;
in float vUseTexture;

uniform sampler2D uFontAtlas;

out vec4 FragColor;

void main() {
    if (vUseTexture > 1.5) {
        FragColor = texture(uFontAtlas, vTexCoord) * vColor;
    } else if (vUseTexture > 0.5) {
        float glyphAlpha = texture(uFontAtlas, vTexCoord).r;
        FragColor = vec4(vColor.rgb, vColor.a * glyphAlpha);
    } else {
        FragColor = vColor;
    }
}
