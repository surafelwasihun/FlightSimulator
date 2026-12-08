#include "PostProcess.h"

#include <algorithm>
#include <iostream>

PostProcess::~PostProcess() {
    releaseTargets();
    if (m_quadVbo != 0) glDeleteBuffers(1, &m_quadVbo);
    if (m_quadVao != 0) glDeleteVertexArrays(1, &m_quadVao);
}

void PostProcess::releaseTargets() {
    if (m_msaaColorRbo != 0) { glDeleteRenderbuffers(1, &m_msaaColorRbo); m_msaaColorRbo = 0; }
    if (m_msaaDepthRbo != 0) { glDeleteRenderbuffers(1, &m_msaaDepthRbo); m_msaaDepthRbo = 0; }
    if (m_msaaFbo != 0)      { glDeleteFramebuffers(1, &m_msaaFbo); m_msaaFbo = 0; }

    if (m_resolveColorTex != 0) { glDeleteTextures(1, &m_resolveColorTex); m_resolveColorTex = 0; }
    if (m_resolveDepthRbo != 0) { glDeleteRenderbuffers(1, &m_resolveDepthRbo); m_resolveDepthRbo = 0; }
    if (m_resolveFbo != 0)      { glDeleteFramebuffers(1, &m_resolveFbo); m_resolveFbo = 0; }
}

bool PostProcess::initialize(int width, int height, int msaaSamples) {
    if (!m_postShader.loadFromFiles("shaders/post.vert", "shaders/post.frag")) {
        std::cerr << "[PostProcess Error] Failed to load post-processing shaders.\n";
        return false;
    }

    GLint maxSamples = 4;
    glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
    m_maxSupportedSamples = std::max(1, static_cast<int>(maxSamples));

    static constexpr float kQuadVerts[] = {
        -1.0f, -1.0f,  0.0f, 0.0f,
         1.0f, -1.0f,  1.0f, 0.0f,
         1.0f,  1.0f,  1.0f, 1.0f,
        -1.0f, -1.0f,  0.0f, 0.0f,
         1.0f,  1.0f,  1.0f, 1.0f,
        -1.0f,  1.0f,  0.0f, 1.0f
    };

    glGenVertexArrays(1, &m_quadVao);
    glGenBuffers(1, &m_quadVbo);
    glBindVertexArray(m_quadVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_quadVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kQuadVerts), kQuadVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));
    glBindVertexArray(0);

    return rebuildTargets(width, height, msaaSamples);
}

bool PostProcess::rebuildTargets(int width, int height, int requestedSamples) {
    releaseTargets();

    const int safeW = std::max(1, width);
    const int safeH = std::max(1, height);
    const int effSamples = (requestedSamples <= 0)
        ? 0
        : std::clamp(requestedSamples, 1, m_maxSupportedSamples);

    // 1. Single-sampled HDR resolve texture (plus optional direct depth attachment when MSAA is off)
    glGenFramebuffers(1, &m_resolveFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m_resolveFbo);

    glGenTextures(1, &m_resolveColorTex);
    glBindTexture(GL_TEXTURE_2D, m_resolveColorTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, safeW, safeH, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_resolveColorTex, 0);

    if (effSamples == 0) {
        glGenRenderbuffers(1, &m_resolveDepthRbo);
        glBindRenderbuffer(GL_RENDERBUFFER, m_resolveDepthRbo);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, safeW, safeH);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, m_resolveDepthRbo);
    }

    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "[PostProcess Error] Resolve FBO incomplete.\n";
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        releaseTargets();
        return false;
    }

    // 2. Multisampled HDR scene FBO when MSAA > 0
    if (effSamples > 0) {
        glGenFramebuffers(1, &m_msaaFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, m_msaaFbo);

        glGenRenderbuffers(1, &m_msaaColorRbo);
        glBindRenderbuffer(GL_RENDERBUFFER, m_msaaColorRbo);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, effSamples, GL_RGBA16F, safeW, safeH);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, m_msaaColorRbo);

        glGenRenderbuffers(1, &m_msaaDepthRbo);
        glBindRenderbuffer(GL_RENDERBUFFER, m_msaaDepthRbo);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, effSamples, GL_DEPTH24_STENCIL8, safeW, safeH);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, m_msaaDepthRbo);

        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            std::cerr << "[PostProcess Error] MSAA FBO incomplete; falling back to 0x MSAA.\n";
            glDeleteRenderbuffers(1, &m_msaaColorRbo); m_msaaColorRbo = 0;
            glDeleteRenderbuffers(1, &m_msaaDepthRbo); m_msaaDepthRbo = 0;
            glDeleteFramebuffers(1, &m_msaaFbo); m_msaaFbo = 0;
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            return rebuildTargets(safeW, safeH, 0);
        }
    }

    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    m_width = safeW;
    m_height = safeH;
    m_samples = effSamples;
    return true;
}

void PostProcess::ensureSizeAndSamples(int width, int height, int msaaSamples) {
    const int safeW = std::max(1, width);
    const int safeH = std::max(1, height);
    const int clampedSamples = (msaaSamples <= 0) ? 0 : std::clamp(msaaSamples, 1, m_maxSupportedSamples);
    if (safeW != m_width || safeH != m_height || clampedSamples != m_samples) {
        rebuildTargets(safeW, safeH, clampedSamples);
    }
}

void PostProcess::beginScenePass() const {
    const GLuint targetFbo = (m_msaaFbo != 0) ? m_msaaFbo : m_resolveFbo;
    glBindFramebuffer(GL_FRAMEBUFFER, targetFbo);
    glViewport(0, 0, m_width, m_height);
    if (m_samples > 0) {
        glEnable(GL_MULTISAMPLE);
    } else {
        glDisable(GL_MULTISAMPLE);
    }
}

void PostProcess::endAndPresent(int screenWidth,
                                int screenHeight,
                                const glm::vec3& sunScreenTint,
                                float sunGlareStrength,
                                bool bloomEnabled,
                                float exposure) const {
    if (m_msaaFbo != 0) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, m_msaaFbo);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, m_resolveFbo);
        glBlitFramebuffer(0, 0, m_width, m_height, 0, 0, m_width, m_height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, std::max(1, screenWidth), std::max(1, screenHeight));
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);

    m_postShader.use();
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m_resolveColorTex);
    m_postShader.setInt("uHdrScene", 0);
    m_postShader.setVec2("uTexelSize", glm::vec2(1.0f / std::max(1, m_width), 1.0f / std::max(1, m_height)));
    m_postShader.setFloat("uExposure", exposure);
    m_postShader.setVec3("uSunTint", sunScreenTint);
    m_postShader.setFloat("uGlareStrength", sunGlareStrength);
    m_postShader.setBool("uBloomEnabled", bloomEnabled);

    glBindVertexArray(m_quadVao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
}
