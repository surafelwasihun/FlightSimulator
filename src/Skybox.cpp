#include "Skybox.h"
#include "AssetPath.h"

#include <stb_image.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>

namespace {

constexpr float kCloudWrapSpanMeters = 9600.0f;

inline float hashCloudFloat(uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return static_cast<float>((state >> 8) & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
}

inline float wrapPositiveMod(double val, float period) {
    double m = std::fmod(val, static_cast<double>(period));
    if (m < 0.0) m += static_cast<double>(period);
    return static_cast<float>(m);
}

} // namespace

Skybox::~Skybox() {
    if (m_cloudInstanceVbo != 0) glDeleteBuffers(1, &m_cloudInstanceVbo);
    if (m_cloudQuadVbo != 0) glDeleteBuffers(1, &m_cloudQuadVbo);
    if (m_cloudVao != 0) glDeleteVertexArrays(1, &m_cloudVao);
    if (m_cubemapTex != 0) glDeleteTextures(1, &m_cubemapTex);
    if (m_vbo != 0) glDeleteBuffers(1, &m_vbo);
    if (m_vao != 0) glDeleteVertexArrays(1, &m_vao);
}

bool Skybox::initialize(const std::string& textureDir) {
    setupCubeMesh();
    setupCloudDeck();
    const std::array<std::string, 6> faces = {
        textureDir + "/right.png",
        textureDir + "/left.png",
        textureDir + "/top.png",
        textureDir + "/bottom.png",
        textureDir + "/front.png",
        textureDir + "/back.png"
    };
    return loadCubemap(faces);
}

void Skybox::setupCubeMesh() {
    static constexpr float kCubeVertices[] = {
        // Positions
        -1.0f,  1.0f, -1.0f,  -1.0f, -1.0f, -1.0f,   1.0f, -1.0f, -1.0f,
         1.0f, -1.0f, -1.0f,   1.0f,  1.0f, -1.0f,  -1.0f,  1.0f, -1.0f,

        -1.0f, -1.0f,  1.0f,  -1.0f, -1.0f, -1.0f,  -1.0f,  1.0f, -1.0f,
        -1.0f,  1.0f, -1.0f,  -1.0f,  1.0f,  1.0f,  -1.0f, -1.0f,  1.0f,

         1.0f, -1.0f, -1.0f,   1.0f, -1.0f,  1.0f,   1.0f,  1.0f,  1.0f,
         1.0f,  1.0f,  1.0f,   1.0f,  1.0f, -1.0f,   1.0f, -1.0f, -1.0f,

        -1.0f, -1.0f,  1.0f,  -1.0f,  1.0f,  1.0f,   1.0f,  1.0f,  1.0f,
         1.0f,  1.0f,  1.0f,   1.0f, -1.0f,  1.0f,  -1.0f, -1.0f,  1.0f,

        -1.0f,  1.0f, -1.0f,   1.0f,  1.0f, -1.0f,   1.0f,  1.0f,  1.0f,
         1.0f,  1.0f,  1.0f,  -1.0f,  1.0f,  1.0f,  -1.0f,  1.0f, -1.0f,

        -1.0f, -1.0f, -1.0f,  -1.0f, -1.0f,  1.0f,   1.0f, -1.0f, -1.0f,
         1.0f, -1.0f, -1.0f,  -1.0f, -1.0f,  1.0f,   1.0f, -1.0f,  1.0f
    };

    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kCubeVertices), kCubeVertices, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
    glBindVertexArray(0);
}

bool Skybox::loadCubemap(const std::array<std::string, 6>& facePaths) {
    glGenTextures(1, &m_cubemapTex);
    glBindTexture(GL_TEXTURE_CUBE_MAP, m_cubemapTex);

    // OpenGL cubemap face coordinate orientation uses top-left origin (no vertical flip)
    stbi_set_flip_vertically_on_load(0);

    bool allLoaded = true;
    for (size_t i = 0; i < facePaths.size(); ++i) {
        const std::string resolved = AssetPath::resolve(facePaths[i]);
        int width = 0, height = 0, channels = 0;
        unsigned char* data = stbi_load(resolved.c_str(), &width, &height, &channels, 4);
        if (!data) {
            std::cerr << "[Skybox Error] Failed to load cubemap face: " << resolved << "\n";
            allLoaded = false;
            continue;
        }
        glTexImage2D(
            static_cast<GLenum>(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i),
            0,
            GL_SRGB8_ALPHA8,
            width,
            height,
            0,
            GL_RGBA,
            GL_UNSIGNED_BYTE,
            data
        );
        stbi_image_free(data);
    }

    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);

    return allLoaded;
}

namespace {
// Linear-space copies of the sRGB sky colours, computed once per draw instead of per pixel.
glm::vec3 skySrgbToLinear(const glm::vec3& srgb) {
    return glm::vec3(std::pow(std::max(srgb.r, 0.0f), 2.2f),
                     std::pow(std::max(srgb.g, 0.0f), 2.2f),
                     std::pow(std::max(srgb.b, 0.0f), 2.2f));
}
glm::vec3 skySunColorLinear(const glm::vec3& sunColor) {
    return skySrgbToLinear(glm::min(sunColor, glm::vec3(1.0f))) *
           std::max(std::max(sunColor.r, std::max(sunColor.g, sunColor.b)), 1.0f);
}
} // namespace

void Skybox::render(const Shader& shader,
                    const glm::mat4& view,
                    const glm::mat4& projection,
                    const glm::vec3& sunDir,
                    const glm::vec3& moonDir,
                    const glm::vec3& sunColor,
                    const glm::vec3& skyZenith,
                    const glm::vec3& skyHorizon,
                    float starVisibility,
                    float nightFactor,
                    float cloudCoverage,
                    float cloudDarkness,
                    float lightningFlash,
                    float visibilityMeters,
                    int cloudOctaves,
                    float timeSeconds) const {
    if (m_vao == 0 || m_cubemapTex == 0) return;

    // Depth test LEQUAL allows skybox fragments at z/w == 1.0 to fill background pixels cleanly
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    shader.use();
    // Strip translation from view matrix so the skybox always stays centered around the camera
    const glm::mat4 viewNoTranslation = glm::mat4(glm::mat3(view));
    shader.setMat4("uView", viewNoTranslation);
    shader.setMat4("uProjection", projection);
    shader.setVec3("uSunDir", sunDir);
    shader.setVec3("uMoonDir", moonDir);
    shader.setVec3("uSunColor", sunColor);
    shader.setVec3("uSkyZenithColor", skyZenith);
    shader.setVec3("uSkyHorizonColor", skyHorizon);
    shader.setVec3("uSunColorLin", skySunColorLinear(sunColor));
    shader.setVec3("uSkyHorizonColorLin", skySrgbToLinear(skyHorizon));
    shader.setVec3("uSkyZenithColorLin", skySrgbToLinear(skyZenith));
    shader.setFloat("uStarVisibility", starVisibility);
    shader.setFloat("uNightFactor", nightFactor);
    shader.setFloat("uCloudCoverage", cloudCoverage);
    shader.setFloat("uCloudDarkness", cloudDarkness);
    shader.setFloat("uLightningFlash", lightningFlash);
    shader.setFloat("uVisibilityMeters", visibilityMeters);
    shader.setInt("uCloudOctaves", cloudOctaves);
    shader.setFloat("uTime", timeSeconds);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, m_cubemapTex);
    shader.setInt("uSkybox", 0);

    glBindVertexArray(m_vao);
    glDrawArrays(GL_TRIANGLES, 0, 36);
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
}

void Skybox::setupCloudDeck() {
    if (!m_cloudShader.loadFromFiles("shaders/clouds.vert", "shaders/clouds.frag")) {
        std::cerr << "[Skybox Warning] Could not load 3D volumetric cloud shaders.\n";
    }

    m_cloudPuffs.clear();
    m_cloudPuffs.reserve(300);

    // 60 multi-puff cloud clusters distributed across 9600x9600m wrapping domain at 390..780 m altitude
    uint32_t rng = 0x5A17C93Du;
    for (int bank = 0; bank < 60; ++bank) {
        const int gx = bank % 8;
        const int gz = bank / 8;
        const float cellX = (static_cast<float>(gx) + 0.15f + 0.70f * hashCloudFloat(rng)) * (kCloudWrapSpanMeters / 8.0f);
        const float cellZ = (static_cast<float>(gz) + 0.15f + 0.70f * hashCloudFloat(rng)) * (kCloudWrapSpanMeters / 8.0f);
        const float bankAlt = 400.0f + hashCloudFloat(rng) * 320.0f;
        const float baseScale = 195.0f + hashCloudFloat(rng) * 190.0f;

        for (int p = 0; p < 5; ++p) {
            CloudPuffInstance inst;
            const float ang = hashCloudFloat(rng) * 6.283185f;
            const float offsetR = (p == 0) ? 0.0f : (0.35f + 0.55f * hashCloudFloat(rng)) * baseScale;
            const float px = wrapPositiveMod(cellX + std::cos(ang) * offsetR, kCloudWrapSpanMeters);
            const float pz = wrapPositiveMod(cellZ + std::sin(ang) * offsetR, kCloudWrapSpanMeters);
            const float py = bankAlt + (p == 0 ? 18.0f : (hashCloudFloat(rng) - 0.35f) * 58.0f);
            const float radXZ = baseScale * (0.62f + 0.45f * hashCloudFloat(rng));
            const float radY  = radXZ * (0.34f + 0.16f * hashCloudFloat(rng));
            inst.posRad = glm::vec4(px, py, pz, radXZ);
            inst.params = glm::vec4(radY, hashCloudFloat(rng), 0.72f + 0.28f * hashCloudFloat(rng), 1.0f);
            m_cloudPuffs.push_back(inst);
        }
    }

    static constexpr float kQuadVerts[] = {
        -1.0f, -1.0f,
         1.0f, -1.0f,
         1.0f,  1.0f,
        -1.0f, -1.0f,
         1.0f,  1.0f,
        -1.0f,  1.0f
    };

    glGenVertexArrays(1, &m_cloudVao);
    glGenBuffers(1, &m_cloudQuadVbo);
    glGenBuffers(1, &m_cloudInstanceVbo);

    glBindVertexArray(m_cloudVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_cloudQuadVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kQuadVerts), kQuadVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);

    glBindBuffer(GL_ARRAY_BUFFER, m_cloudInstanceVbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(m_cloudPuffs.size() * sizeof(CloudPuffInstance)),
                 m_cloudPuffs.data(),
                 GL_STATIC_DRAW);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(CloudPuffInstance),
                          reinterpret_cast<void*>(offsetof(CloudPuffInstance, posRad)));
    glVertexAttribDivisor(1, 1);

    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(CloudPuffInstance),
                          reinterpret_cast<void*>(offsetof(CloudPuffInstance, params)));
    glVertexAttribDivisor(2, 1);

    glBindVertexArray(0);
}

void Skybox::renderClouds(const glm::mat4& view,
                          const glm::mat4& projection,
                          const glm::dvec3& cameraWorldPos,
                          const glm::vec3& sunDir,
                          const glm::vec3& sunColor,
                          const glm::vec3& skyZenith,
                          const glm::vec3& skyHorizon,
                          float nightFactor,
                          float cloudCoverage,
                          float cloudDarkness,
                          float lightningFlash,
                          float visibilityMeters,
                          float timeSeconds) const {
    if (m_cloudVao == 0 || !m_cloudShader.isValid() || m_cloudPuffs.empty() || cloudCoverage <= 0.03f) {
        return;
    }

    const int activeCount = std::clamp(
        static_cast<int>(std::round(cloudCoverage * static_cast<float>(m_cloudPuffs.size()) * 1.05f)),
        0,
        static_cast<int>(m_cloudPuffs.size())
    );
    if (activeCount <= 0) return;

    const glm::vec2 camWrap(
        wrapPositiveMod(cameraWorldPos.x, kCloudWrapSpanMeters),
        wrapPositiveMod(cameraWorldPos.z, kCloudWrapSpanMeters)
    );
    const glm::vec2 windOff(
        wrapPositiveMod(static_cast<double>(timeSeconds) * 7.5, kCloudWrapSpanMeters),
        wrapPositiveMod(static_cast<double>(timeSeconds) * 3.2, kCloudWrapSpanMeters)
    );

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDepthFunc(GL_LEQUAL);
    glDisable(GL_CULL_FACE);

    m_cloudShader.use();
    m_cloudShader.setMat4("uView", view);
    m_cloudShader.setMat4("uProjection", projection);
    m_cloudShader.setVec2("uCamWrapXZ", camWrap);
    m_cloudShader.setFloat("uCamWorldY", static_cast<float>(cameraWorldPos.y));
    m_cloudShader.setVec2("uWindOffsetXZ", windOff);
    m_cloudShader.setFloat("uCloudScaleMul", 0.78f + 0.44f * std::clamp(cloudCoverage, 0.0f, 1.0f));
    m_cloudShader.setVec3("uCameraPos", glm::vec3(0.0f, static_cast<float>(cameraWorldPos.y), 0.0f));
    m_cloudShader.setVec3("uSunDir", sunDir);
    m_cloudShader.setVec3("uSunColor", sunColor);
    m_cloudShader.setVec3("uSkyHorizonColor", skyHorizon);
    m_cloudShader.setVec3("uSkyZenithColor", skyZenith);
    m_cloudShader.setVec3("uSunColorLin", skySunColorLinear(sunColor));
    m_cloudShader.setVec3("uSkyHorizonColorLin", skySrgbToLinear(skyHorizon));
    m_cloudShader.setVec3("uSkyZenithColorLin", skySrgbToLinear(skyZenith));
    m_cloudShader.setFloat("uCloudDarkness", cloudDarkness);
    m_cloudShader.setFloat("uNightFactor", nightFactor);
    m_cloudShader.setFloat("uLightningFlash", lightningFlash);
    m_cloudShader.setFloat("uVisibilityMeters", visibilityMeters);
    m_cloudShader.setFloat("uTime", timeSeconds);

    glBindVertexArray(m_cloudVao);
    glDrawArraysInstanced(GL_TRIANGLES, 0, 6, activeCount);
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

float Skybox::sampleCloudImmersion(const glm::dvec3& cameraWorldPos,
                                   float cloudCoverage,
                                   float timeSeconds) const {
    if (m_cloudPuffs.empty() || cloudCoverage <= 0.05f || cameraWorldPos.y < 290.0 || cameraWorldPos.y > 960.0) {
        return 0.0f;
    }

    const int activeCount = std::clamp(
        static_cast<int>(std::round(cloudCoverage * static_cast<float>(m_cloudPuffs.size()) * 1.05f)),
        0,
        static_cast<int>(m_cloudPuffs.size())
    );
    const float scaleMul = 0.78f + 0.44f * std::clamp(cloudCoverage, 0.0f, 1.0f);
    const float camWrapX = wrapPositiveMod(cameraWorldPos.x, kCloudWrapSpanMeters);
    const float camWrapZ = wrapPositiveMod(cameraWorldPos.z, kCloudWrapSpanMeters);
    const float windX = wrapPositiveMod(static_cast<double>(timeSeconds) * 7.5, kCloudWrapSpanMeters);
    const float windZ = wrapPositiveMod(static_cast<double>(timeSeconds) * 3.2, kCloudWrapSpanMeters);
    const float camY = static_cast<float>(cameraWorldPos.y);

    float maxImmerse = 0.0f;
    for (int i = 0; i < activeCount; ++i) {
        const CloudPuffInstance& p = m_cloudPuffs[static_cast<size_t>(i)];
        float rx = std::fmod(p.posRad.x + windX - camWrapX + kCloudWrapSpanMeters * 0.5f, kCloudWrapSpanMeters);
        if (rx < 0.0f) rx += kCloudWrapSpanMeters;
        rx -= kCloudWrapSpanMeters * 0.5f;

        float rz = std::fmod(p.posRad.z + windZ - camWrapZ + kCloudWrapSpanMeters * 0.5f, kCloudWrapSpanMeters);
        if (rz < 0.0f) rz += kCloudWrapSpanMeters;
        rz -= kCloudWrapSpanMeters * 0.5f;

        const float radXZ = p.posRad.w * scaleMul * 1.15f;
        const float radY  = p.params.x * scaleMul * 1.25f;
        const float dy = camY - p.posRad.y;
        const float normDistSq = (rx * rx + rz * rz) / (radXZ * radXZ) + (dy * dy) / (radY * radY);
        if (normDistSq < 1.0f) {
            const float d = std::sqrt(normDistSq);
            const float m = std::clamp(1.0f - d, 0.0f, 1.0f) * p.params.z;
            maxImmerse = std::max(maxImmerse, m);
        }
    }
    return std::clamp(maxImmerse * (0.65f + 0.35f * cloudCoverage), 0.0f, 0.94f);
}
