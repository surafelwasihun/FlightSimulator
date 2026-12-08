#pragma once

#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <array>
#include <string>
#include <vector>

// Renders a seamless atmospheric skybox with 3D instanced cloud banks and dynamic solar halo.
class Skybox {
public:
    Skybox() = default;
    ~Skybox();

    Skybox(const Skybox&) = delete;
    Skybox& operator=(const Skybox&) = delete;

    bool initialize(const std::string& textureDir = "textures/skybox");
    void render(const Shader& shader,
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
                float timeSeconds) const;

    void renderClouds(const glm::mat4& view,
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
                      float timeSeconds) const;

    float sampleCloudImmersion(const glm::dvec3& cameraWorldPos,
                               float cloudCoverage,
                               float timeSeconds) const;

private:
    struct CloudPuffInstance {
        glm::vec4 posRad;  // xz = wrap domain [0..9600), y = base altitude (m), w = horiz radius (m)
        glm::vec4 params;  // x = vert half-height (m), y = seed, z = density, w = unused
    };

    GLuint m_vao = 0;
    GLuint m_vbo = 0;
    GLuint m_cubemapTex = 0;

    Shader m_cloudShader;
    GLuint m_cloudVao = 0;
    GLuint m_cloudQuadVbo = 0;
    GLuint m_cloudInstanceVbo = 0;
    std::vector<CloudPuffInstance> m_cloudPuffs;

    bool loadCubemap(const std::array<std::string, 6>& facePaths);
    void setupCubeMesh();
    void setupCloudDeck();
};
