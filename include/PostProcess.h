#pragma once

#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

// Offscreen HDR MSAA render target + ACES Filmic tone mapping & sun glare resolve pass.
// Supports dynamic MSAA sample count (0/2x/4x) and resolution changes without recreating the GLFW context.
class PostProcess {
public:
    PostProcess() = default;
    ~PostProcess();

    PostProcess(const PostProcess&) = delete;
    PostProcess& operator=(const PostProcess&) = delete;

    bool initialize(int width, int height, int msaaSamples);
    void ensureSizeAndSamples(int width, int height, int msaaSamples);

    void beginScenePass() const;
    void endAndPresent(int screenWidth,
                       int screenHeight,
                       const glm::vec3& sunScreenDirColor,
                       float sunGlareStrength,
                       bool bloomEnabled,
                       float exposure = 1.05f) const;

    int getWidth() const { return m_width; }
    int getHeight() const { return m_height; }
    int getSamples() const { return m_samples; }

private:
    Shader m_postShader;
    GLuint m_quadVao = 0;
    GLuint m_quadVbo = 0;

    GLuint m_msaaFbo = 0;
    GLuint m_msaaColorRbo = 0;
    GLuint m_msaaDepthRbo = 0;

    GLuint m_resolveFbo = 0;
    GLuint m_resolveColorTex = 0;
    GLuint m_resolveDepthRbo = 0;

    int m_width = 0;
    int m_height = 0;
    int m_samples = 0;
    int m_maxSupportedSamples = 4;

    bool rebuildTargets(int width, int height, int requestedSamples);
    void releaseTargets();
};
