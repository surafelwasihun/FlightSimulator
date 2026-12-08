#pragma once

#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <array>

// OpenGL 3.3 Core Cascaded Shadow Mapping (1-3 cascades via GL_TEXTURE_2D_ARRAY).
// Aligns orthographic texels to camera-relative coordinates so shadows stay shimmer-free during flight.
class ShadowMap {
public:
    static constexpr int kMaxCascades = 3;

    ShadowMap() = default;
    ~ShadowMap();

    ShadowMap(const ShadowMap&) = delete;
    ShadowMap& operator=(const ShadowMap&) = delete;

    bool initialize(int resolution, int cascadeCount);
    void configure(int resolution, int cascadeCount);

    void updateCascades(const glm::vec3& cameraRelPos,
                        const glm::vec3& cameraForward,
                        const glm::vec3& lightDir,
                        float nightFactor,
                        const float weatherAttenuation);

    void beginCascade(int cascadeIndex) const;
    void endShadowPass(int restoreViewportW, int restoreViewportH) const;

    void applyToShader(const Shader& shader, int shadowPcfTaps) const;

    bool isEnabled() const { return m_cascadeCount > 0 && m_resolution > 0 && m_shadowArrayTex != 0; }
    int getCascadeCount() const { return m_cascadeCount; }
    int getResolution() const { return m_resolution; }
    float getShadowStrength() const { return m_shadowStrength; }
    float getCascadeRadius(int idx) const { return m_cascadeRadii[idx]; }
    const glm::vec3& getCascadeCenter(int idx) const { return m_cascadeCenters[idx]; }
    const glm::mat4& getLightViewProj(int idx) const { return m_lightViewProj[idx]; }
    const Shader& getTerrainShader() const { return m_terrainShadowShader; }
    const Shader& getCityShader() const { return m_cityShadowShader; }
    const Shader& getAircraftShader() const { return m_aircraftShadowShader; }

private:
    GLuint m_fbo = 0;
    GLuint m_shadowArrayTex = 0;

    int m_resolution = 0;
    int m_cascadeCount = 0;
    float m_shadowStrength = 1.0f;

    std::array<glm::mat4, kMaxCascades> m_lightViewProj{};
    std::array<glm::vec3, kMaxCascades> m_cascadeCenters{};
    std::array<float, kMaxCascades>     m_cascadeRadii{ 200.0f, 1050.0f, 2200.0f };

    Shader m_terrainShadowShader;
    Shader m_cityShadowShader;
    Shader m_aircraftShadowShader;

    bool rebuildResources(int resolution, int cascadeCount);
    void releaseGL();
};
