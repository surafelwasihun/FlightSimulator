#include "ShadowMap.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>

ShadowMap::~ShadowMap() {
    releaseGL();
}

void ShadowMap::releaseGL() {
    if (m_shadowArrayTex != 0) {
        glDeleteTextures(1, &m_shadowArrayTex);
        m_shadowArrayTex = 0;
    }
    if (m_fbo != 0) {
        glDeleteFramebuffers(1, &m_fbo);
        m_fbo = 0;
    }
}

bool ShadowMap::initialize(int resolution, int cascadeCount) {
    if (!m_terrainShadowShader.loadFromFiles("shaders/shadow_terrain.vert", "shaders/shadow.frag") ||
        !m_cityShadowShader.loadFromFiles("shaders/shadow_city.vert", "shaders/shadow.frag") ||
        !m_aircraftShadowShader.loadFromFiles("shaders/shadow_aircraft.vert", "shaders/shadow.frag")) {
        std::cerr << "[ShadowMap Error] Failed to load shadow depth shaders.\n";
        return false;
    }
    return rebuildResources(resolution, cascadeCount);
}

void ShadowMap::configure(int resolution, int cascadeCount) {
    const int targetRes = (cascadeCount <= 0) ? 0 : std::clamp(resolution, 512, 4096);
    const int targetCascades = std::clamp(cascadeCount, 0, kMaxCascades);
    if (targetRes != m_resolution || targetCascades != m_cascadeCount) {
        rebuildResources(targetRes, targetCascades);
    }
}

bool ShadowMap::rebuildResources(int resolution, int cascadeCount) {
    releaseGL();
    m_resolution = (cascadeCount <= 0) ? 0 : resolution;
    m_cascadeCount = std::clamp(cascadeCount, 0, kMaxCascades);
    if (m_cascadeCount <= 0 || m_resolution <= 0) {
        return true;
    }

    glGenFramebuffers(1, &m_fbo);
    glGenTextures(1, &m_shadowArrayTex);

    glBindTexture(GL_TEXTURE_2D_ARRAY, m_shadowArrayTex);
    glTexImage3D(
        GL_TEXTURE_2D_ARRAY,
        0,
        GL_DEPTH_COMPONENT24,
        m_resolution,
        m_resolution,
        m_cascadeCount,
        0,
        GL_DEPTH_COMPONENT,
        GL_FLOAT,
        nullptr
    );
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    static constexpr float kBorder[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    glTexParameterfv(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_BORDER_COLOR, kBorder);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glBindTexture(GL_TEXTURE_2D_ARRAY, 0);

    glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);
    glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, m_shadowArrayTex, 0, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "[ShadowMap Error] Shadow framebuffer incomplete!\n";
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        releaseGL();
        m_cascadeCount = 0;
        m_resolution = 0;
        return false;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return true;
}

void ShadowMap::updateCascades(const glm::vec3& cameraRelPos,
                               const glm::vec3& cameraForward,
                               const glm::vec3& lightDir,
                               float nightFactor,
                               const float weatherAttenuation) {
    if (!isEnabled()) {
        m_shadowStrength = 0.0f;
        return;
    }

    // Smoothly attenuate shadows during overcast storms, dense fog, or low twilight transitions
    const float rawElev = lightDir.y;
    const float elevFade = glm::clamp((rawElev + 0.02f) / 0.12f, 0.0f, 1.0f);
    const float dayOrMoon = glm::mix(0.86f, 0.42f, nightFactor);
    m_shadowStrength = glm::clamp(weatherAttenuation * 1.15f, 0.0f, 1.0f) * elevFade * dayOrMoon;

    glm::vec3 dir = glm::normalize(lightDir);
    if (dir.y < 0.14f) {
        dir = glm::normalize(glm::vec3(dir.x, 0.14f, dir.z));
    }

    glm::vec2 horizFwd(cameraForward.x, cameraForward.z);
    const float fLen = glm::length(horizFwd);
    horizFwd = (fLen > 1e-4f) ? (horizFwd / fLen) : glm::vec2(0.0f, -1.0f);

    if (m_cascadeCount == 1) {
        m_cascadeRadii = { 460.0f, 460.0f, 460.0f };
    } else if (m_cascadeCount == 2) {
        m_cascadeRadii = { 210.0f, 1080.0f, 1080.0f };
    } else {
        m_cascadeRadii = { 170.0f, 760.0f, 2150.0f };
    }

    const glm::vec3 upRef = (std::abs(dir.y) > 0.94f)
        ? glm::vec3(0.0f, 0.0f, 1.0f)
        : glm::vec3(0.0f, 1.0f, 0.0f);

    for (int i = 0; i < m_cascadeCount; ++i) {
        const float radius = m_cascadeRadii[i];
        const glm::vec3 centerRel(
            horizFwd.x * radius * 0.42f,
            cameraRelPos.y * 0.35f + 45.0f,
            horizFwd.y * radius * 0.42f
        );
        m_cascadeCenters[i] = centerRel;

        // Place light eye high enough along dir cleanly outside tall Entoto peaks and towers
        const glm::mat4 lightView = glm::lookAt(centerRel + dir * 1100.0f, centerRel, upRef);
        // Note centerRel is the lookAt origin in lightView space -> texel grid snaps relative to world origin!
        const glm::mat4 worldToLightOrigin = glm::lookAt(dir * 1100.0f, glm::vec3(0.0f), upRef);
        const glm::vec4 originCenterLS = worldToLightOrigin * glm::vec4(centerRel, 1.0f);
        const float texelSize = (2.0f * radius) / static_cast<float>(m_resolution);
        const float snappedX = std::floor(originCenterLS.x / texelSize) * texelSize;
        const float snappedY = std::floor(originCenterLS.y / texelSize) * texelSize;

        const glm::mat4 lightOrtho = glm::ortho(
            snappedX - radius,
            snappedX + radius,
            snappedY - radius,
            snappedY + radius,
            30.0f,
            2450.0f
        );
        m_lightViewProj[i] = lightOrtho * worldToLightOrigin;
        (void)lightView;
    }
}

void ShadowMap::beginCascade(int cascadeIndex) const {
    glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);
    glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, m_shadowArrayTex, 0, cascadeIndex);
    glViewport(0, 0, m_resolution, m_resolution);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.8f, 4.0f);
}

void ShadowMap::endShadowPass(int restoreViewportW, int restoreViewportH) const {
    glDisable(GL_POLYGON_OFFSET_FILL);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, std::max(1, restoreViewportW), std::max(1, restoreViewportH));
}

void ShadowMap::applyToShader(const Shader& shader, int shadowPcfTaps) const {
    shader.use();
    shader.setInt("uCascadeCount", isEnabled() ? m_cascadeCount : 0);
    shader.setInt("uShadowPcfTaps", shadowPcfTaps);
    shader.setFloat("uShadowStrength", isEnabled() ? m_shadowStrength : 0.0f);
    shader.setFloat("uShadowTexelSize", isEnabled() ? (1.0f / static_cast<float>(m_resolution)) : 0.0f);
    if (!isEnabled()) {
        return;
    }

    glActiveTexture(GL_TEXTURE6);
    glBindTexture(GL_TEXTURE_2D_ARRAY, m_shadowArrayTex);
    shader.setInt("uShadowMap", 6);

    static constexpr const char* kLightVpNames[kMaxCascades] = {
        "uLightViewProj[0]", "uLightViewProj[1]", "uLightViewProj[2]"
    };
    static constexpr const char* kCenterNames[kMaxCascades] = {
        "uCascadeCenters[0]", "uCascadeCenters[1]", "uCascadeCenters[2]"
    };
    static constexpr const char* kRadiusNames[kMaxCascades] = {
        "uCascadeRadii[0]", "uCascadeRadii[1]", "uCascadeRadii[2]"
    };
    for (int i = 0; i < kMaxCascades; ++i) {
        shader.setMat4(kLightVpNames[i], m_lightViewProj[i]);
        shader.setVec3(kCenterNames[i], m_cascadeCenters[i]);
        shader.setFloat(kRadiusNames[i], m_cascadeRadii[i]);
    }
    const float maxRange = (m_cascadeCount > 0) ? (m_cascadeRadii[m_cascadeCount - 1] * 1.45f) : 0.0f;
    shader.setFloat("uShadowMaxDistSq", maxRange * maxRange);
}
