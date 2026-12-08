#include "Cockpit.h"
#include "AssetPath.h"

#include <glm/gtc/matrix_transform.hpp>
#include <stb_truetype.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>

namespace {

void appendTri(std::vector<AircraftVertex>& v,
               std::vector<uint32_t>& idx,
               const glm::vec3& a,
               const glm::vec3& b,
               const glm::vec3& c,
               const glm::vec2& uva = glm::vec2(0.25f),
               const glm::vec2& uvb = glm::vec2(0.25f),
               const glm::vec2& uvc = glm::vec2(0.25f)) {
    glm::vec3 n = glm::cross(b - a, c - a);
    const float len = glm::length(n);
    n = (len > 1e-6f) ? (n / len) : glm::vec3(0.0f, 1.0f, 0.0f);
    const uint32_t base = static_cast<uint32_t>(v.size());
    v.push_back({ a, n, uva });
    v.push_back({ b, n, uvb });
    v.push_back({ c, n, uvc });
    idx.push_back(base + 0);
    idx.push_back(base + 1);
    idx.push_back(base + 2);
}

void appendQuad(std::vector<AircraftVertex>& v,
                std::vector<uint32_t>& idx,
                const glm::vec3& a,
                const glm::vec3& b,
                const glm::vec3& c,
                const glm::vec3& d,
                const glm::vec2& uv0 = glm::vec2(0.25f),
                const glm::vec2& uv1 = glm::vec2(0.25f),
                const glm::vec2& uv2 = glm::vec2(0.25f),
                const glm::vec2& uv3 = glm::vec2(0.25f)) {
    appendTri(v, idx, a, b, c, uv0, uv1, uv2);
    appendTri(v, idx, a, c, d, uv0, uv2, uv3);
}

void appendTransformedBox(std::vector<AircraftVertex>& v,
                          std::vector<uint32_t>& idx,
                          const glm::mat4& xform,
                          const glm::vec3& halfExtents) {
    const glm::vec3 hx(halfExtents.x, halfExtents.y, halfExtents.z);
    const auto pt = [&](float x, float y, float z) {
        return glm::vec3(xform * glm::vec4(x * hx.x, y * hx.y, z * hx.z, 1.0f));
    };
    const glm::vec3 p000 = pt(-1.0f, -1.0f, -1.0f);
    const glm::vec3 p100 = pt(+1.0f, -1.0f, -1.0f);
    const glm::vec3 p110 = pt(+1.0f, +1.0f, -1.0f);
    const glm::vec3 p010 = pt(-1.0f, +1.0f, -1.0f);
    const glm::vec3 p001 = pt(-1.0f, -1.0f, +1.0f);
    const glm::vec3 p101 = pt(+1.0f, -1.0f, +1.0f);
    const glm::vec3 p111 = pt(+1.0f, +1.0f, +1.0f);
    const glm::vec3 p011 = pt(-1.0f, +1.0f, +1.0f);

    appendQuad(v, idx, p010, p110, p111, p011); // +Y
    appendQuad(v, idx, p000, p001, p101, p100); // -Y
    appendQuad(v, idx, p000, p100, p110, p010); // -Z
    appendQuad(v, idx, p101, p001, p011, p111); // +Z
    appendQuad(v, idx, p001, p000, p010, p011); // -X
    appendQuad(v, idx, p100, p101, p111, p110); // +X
}

void appendOctaCylinderY(std::vector<AircraftVertex>& v,
                         std::vector<uint32_t>& idx,
                         const glm::mat4& xform,
                         float radius,
                         float halfHeight,
                         int segs = 12) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const glm::vec3 b0 = glm::vec3(xform * glm::vec4(std::cos(a0) * radius, -halfHeight, std::sin(a0) * radius, 1.0f));
        const glm::vec3 b1 = glm::vec3(xform * glm::vec4(std::cos(a1) * radius, -halfHeight, std::sin(a1) * radius, 1.0f));
        const glm::vec3 t1 = glm::vec3(xform * glm::vec4(std::cos(a1) * radius, +halfHeight, std::sin(a1) * radius, 1.0f));
        const glm::vec3 t0 = glm::vec3(xform * glm::vec4(std::cos(a0) * radius, +halfHeight, std::sin(a0) * radius, 1.0f));
        const glm::vec3 topC = glm::vec3(xform * glm::vec4(0.0f, +halfHeight, 0.0f, 1.0f));
        const glm::vec3 botC = glm::vec3(xform * glm::vec4(0.0f, -halfHeight, 0.0f, 1.0f));
        appendQuad(v, idx, b0, b1, t1, t0);
        appendTri(v, idx, topC, t0, t1);
        appendTri(v, idx, botC, b1, b0);
    }
}

void appendOctaWheelX(std::vector<AircraftVertex>& v,
                      std::vector<uint32_t>& idx,
                      const glm::vec3& center,
                      float radiusYZ,
                      float halfThickX,
                      int segs = 14) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const glm::vec3 l0 = center + glm::vec3(-halfThickX, std::cos(a0) * radiusYZ, std::sin(a0) * radiusYZ);
        const glm::vec3 l1 = center + glm::vec3(-halfThickX, std::cos(a1) * radiusYZ, std::sin(a1) * radiusYZ);
        const glm::vec3 r1 = center + glm::vec3(+halfThickX, std::cos(a1) * radiusYZ, std::sin(a1) * radiusYZ);
        const glm::vec3 r0 = center + glm::vec3(+halfThickX, std::cos(a0) * radiusYZ, std::sin(a0) * radiusYZ);
        appendQuad(v, idx, l0, l1, r1, r0);
        appendTri(v, idx, center + glm::vec3(-halfThickX, 0.0f, 0.0f), l1, l0);
        appendTri(v, idx, center + glm::vec3(+halfThickX, 0.0f, 0.0f), r0, r1);
    }
}

void appendStrutBetween(std::vector<AircraftVertex>& v,
                        std::vector<uint32_t>& idx,
                        const glm::vec3& a,
                        const glm::vec3& b,
                        float halfThickX,
                        float halfThickZ) {
    const glm::vec3 dir = b - a;
    const float len = glm::length(dir);
    if (len < 1e-4f) return;
    const glm::vec3 yAxis = dir / len;
    const glm::vec3 ref = (std::abs(yAxis.x) < 0.8f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
    const glm::vec3 zAxis = glm::normalize(glm::cross(ref, yAxis));
    const glm::vec3 xAxis = glm::normalize(glm::cross(yAxis, zAxis));
    glm::mat4 rot(1.0f);
    rot[0] = glm::vec4(xAxis, 0.0f);
    rot[1] = glm::vec4(yAxis, 0.0f);
    rot[2] = glm::vec4(zAxis, 0.0f);
    const glm::mat4 m = glm::translate(glm::mat4(1.0f), (a + b) * 0.5f) * rot;
    appendTransformedBox(v, idx, m, glm::vec3(halfThickX, len * 0.5f, halfThickZ));
}

void appendBezelRing(std::vector<AircraftVertex>& v,
                     std::vector<uint32_t>& idx,
                     const glm::mat4& panelXform,
                     const glm::vec2& centerXY,
                     float innerR,
                     float outerR,
                     float depthZ,
                     int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const float c0 = std::cos(a0), s0 = std::sin(a0);
        const float c1 = std::cos(a1), s1 = std::sin(a1);

        const auto p = [&](float r, float c, float sn, float z) {
            return glm::vec3(panelXform * glm::vec4(centerXY.x + r * c, centerXY.y + r * sn, z, 1.0f));
        };
        const glm::vec3 fi0 = p(innerR, c0, s0, depthZ);
        const glm::vec3 fi1 = p(innerR, c1, s1, depthZ);
        const glm::vec3 fo0 = p(outerR, c0, s0, depthZ);
        const glm::vec3 fo1 = p(outerR, c1, s1, depthZ);
        const glm::vec3 bi0 = p(innerR, c0, s0, 0.0f);
        const glm::vec3 bi1 = p(innerR, c1, s1, 0.0f);
        const glm::vec3 bo0 = p(outerR, c0, s0, 0.0f);
        const glm::vec3 bo1 = p(outerR, c1, s1, 0.0f);

        appendQuad(v, idx, fi0, fo0, fo1, fi1);
        appendQuad(v, idx, bo0, bo1, fo1, fo0);
        appendQuad(v, idx, bi0, fi0, fi1, bi1);
    }
}

void uploadPartMesh(const std::vector<AircraftVertex>& verts,
                    const std::vector<uint32_t>& inds,
                    GLuint& vao,
                    GLuint& vbo,
                    GLuint& ebo,
                    uint32_t& indexCount) {
    if (verts.empty() || inds.empty()) return;
    indexCount = static_cast<uint32_t>(inds.size());
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glGenBuffers(1, &ebo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(AircraftVertex)),
                 verts.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(inds.size() * sizeof(uint32_t)),
                 inds.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, position)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                          reinterpret_cast<void*>(offsetof(AircraftVertex, texCoord)));
    glBindVertexArray(0);
}

glm::mat4 getMainPanelTransform() {
    glm::mat4 m = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.68f, -3.28f));
    m = glm::rotate(m, glm::radians(-12.0f), glm::vec3(1.0f, 0.0f, 0.0f));
    return m;
}

glm::mat4 getAnnunciatorTransform() {
    glm::mat4 m = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.870f, -3.215f));
    m = glm::rotate(m, glm::radians(-16.0f), glm::vec3(1.0f, 0.0f, 0.0f));
    return m;
}

// Clockwise angle (0 deg = straight UP / 12 o'clock) to unit 2D vector in Y-down screen coordinates
glm::vec2 cwDir(float cwDeg) {
    const float rad = glm::radians(cwDeg);
    return { std::sin(rad), -std::cos(rad) };
}

} // namespace

Cockpit::~Cockpit() {
    releaseGL();
}

void Cockpit::releaseGL() {
    const auto freePart = [](auto& m) {
        if (m.ebo != 0) { glDeleteBuffers(1, &m.ebo); m.ebo = 0; }
        if (m.vbo != 0) { glDeleteBuffers(1, &m.vbo); m.vbo = 0; }
        if (m.vao != 0) { glDeleteVertexArrays(1, &m.vao); m.vao = 0; }
        m.indexCount = 0;
    };
    for (auto& p : m_staticParts) freePart(p);
    m_staticParts.clear();
    freePart(m_yokeColumnMesh);
    freePart(m_yokeWheelMesh);
    freePart(m_pedalMesh);
    freePart(m_throttleKnobMesh);
    freePart(m_flapKnobMesh);
    freePart(m_gearKnobMesh);
    freePart(m_dimmerKnobMesh);
    freePart(m_parkingBrakeMesh);
    freePart(m_engineSwitchMesh);
    freePart(m_mcpButtonMesh);
    freePart(m_switchEmissiveMesh);

    if (m_screenEbo != 0) { glDeleteBuffers(1, &m_screenEbo); m_screenEbo = 0; }
    if (m_screenVbo != 0) { glDeleteBuffers(1, &m_screenVbo); m_screenVbo = 0; }
    if (m_screenVao != 0) { glDeleteVertexArrays(1, &m_screenVao); m_screenVao = 0; }
    m_screenIndexCount = 0;

    glDeleteBuffers(2, m_display2DVbo);
    glDeleteVertexArrays(2, m_display2DVao);
    m_display2DVbo[0] = m_display2DVbo[1] = 0;
    m_display2DVao[0] = m_display2DVao[1] = 0;
    m_display2DVboBytes[0] = m_display2DVboBytes[1] = 0;
    if (m_displayTex != 0) { glDeleteTextures(1, &m_displayTex); m_displayTex = 0; }
    if (m_displayFbo != 0) { glDeleteFramebuffers(1, &m_displayFbo); m_displayFbo = 0; }
    if (m_fontTex != 0) { glDeleteTextures(1, &m_fontTex); m_fontTex = 0; }
    if (m_gpsMapTex != 0) { glDeleteTextures(1, &m_gpsMapTex); m_gpsMapTex = 0; }

    m_totalVertexCount = 0;
    m_totalTriangleCount = 0;
}

void Cockpit::addStaticPart(const std::vector<AircraftVertex>& verts,
                            const std::vector<uint32_t>& inds,
                            const glm::vec3& diffuse,
                            const glm::vec3& specular,
                            float shininess,
                            const glm::vec3& emissive,
                            int matKind) {
    CockpitPartMesh part;
    part.diffuse = diffuse;
    part.specular = specular;
    part.shininess = shininess;
    part.emissive = emissive;
    part.matKind = matKind;
    uploadPartMesh(verts, inds, part.vao, part.vbo, part.ebo, part.indexCount);
    m_totalVertexCount += verts.size();
    m_totalTriangleCount += inds.size() / 3;
    m_staticParts.push_back(part);
}

bool Cockpit::initializeAvionicsFBO(const std::string& fontPath) {
    if (!m_display2DShader.loadFromFiles("shaders/hud.vert", "shaders/hud.frag")) {
        std::cerr << "[Cockpit Error] Failed to load avionics 2D shader.\n";
        return false;
    }
    if (!m_panel3DShader.loadFromFiles("shaders/cockpit_display.vert", "shaders/cockpit_display.frag")) {
        std::cerr << "[Cockpit Error] Failed to load cockpit display shader.\n";
        return false;
    }

    std::string resolved = AssetPath::resolve(fontPath);
    if (!std::filesystem::exists(resolved)) {
        const std::string fallback = "C:/Windows/Fonts/consola.ttf";
        if (std::filesystem::exists(fallback)) resolved = fallback;
    }
    std::ifstream file(resolved, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        std::cerr << "[Cockpit Error] Unable to open font file: " << resolved << "\n";
        return false;
    }
    const std::streamsize size = file.tellg();
    if (size <= 0) return false;
    file.seekg(0, std::ios::beg);
    std::vector<unsigned char> ttfBuf(static_cast<size_t>(size));
    if (!file.read(reinterpret_cast<char*>(ttfBuf.data()), size)) return false;

    std::vector<unsigned char> alphaBmp(static_cast<size_t>(kFontAtlasSize) * kFontAtlasSize);
    std::array<stbtt_bakedchar, kFontCharCount> baked{};
    m_fontPixelHeight = 20.0f;
    if (stbtt_BakeFontBitmap(ttfBuf.data(), 0, m_fontPixelHeight, alphaBmp.data(),
                             kFontAtlasSize, kFontAtlasSize, kFontFirstChar, kFontCharCount, baked.data()) <= 0) {
        std::cerr << "[Cockpit Error] stbtt_BakeFontBitmap failed.\n";
        return false;
    }
    for (int i = 0; i < kFontCharCount; ++i) {
        m_fontGlyphs[static_cast<size_t>(i)] = {
            baked[static_cast<size_t>(i)].x0,
            baked[static_cast<size_t>(i)].y0,
            baked[static_cast<size_t>(i)].x1,
            baked[static_cast<size_t>(i)].y1,
            baked[static_cast<size_t>(i)].xoff,
            baked[static_cast<size_t>(i)].yoff,
            baked[static_cast<size_t>(i)].xadvance
        };
    }

    glGenTextures(1, &m_fontTex);
    glBindTexture(GL_TEXTURE_2D, m_fontTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, kFontAtlasSize, kFontAtlasSize, 0, GL_RED, GL_UNSIGNED_BYTE, alphaBmp.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    // 1024x512 RGBA8 FBO for all 6 dials + Engine MFD + Glareshield Annunciators
    glGenTextures(1, &m_displayTex);
    glBindTexture(GL_TEXTURE_2D, m_displayTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kDisplayWidth, kDisplayHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    // 96x96 dynamic RGBA moving map texture for GPS Navigation MFD page
    glGenTextures(1, &m_gpsMapTex);
    glBindTexture(GL_TEXTURE_2D, m_gpsMapTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 96, 96, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);

    glGenFramebuffers(1, &m_displayFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m_displayFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_displayTex, 0);
    const GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (status != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "[Cockpit Error] Avionics FBO incomplete.\n";
        return false;
    }

    glGenVertexArrays(2, m_display2DVao);
    glGenBuffers(2, m_display2DVbo);
    const size_t initCap = 12288 * sizeof(Cockpit2DVertex);
    m_2dVertices.reserve(12288);

    for (int b = 0; b < 2; ++b) {
        m_display2DVboBytes[b] = initCap;
        glBindVertexArray(m_display2DVao[b]);
        glBindBuffer(GL_ARRAY_BUFFER, m_display2DVbo[b]);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(initCap), nullptr, GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, pos)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, uv)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, color)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(Cockpit2DVertex),
                              reinterpret_cast<void*>(offsetof(Cockpit2DVertex, useTexture)));
    }
    glBindVertexArray(0);
    return true;
}

void Cockpit::buildInteriorGeometry() {
    // 1. Matte dark-slate tub floor, padded sidewalls, bulkheads & side consoles
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.25f, -2.64f)), glm::vec3(0.58f, 0.03f, 0.96f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.70f, -1.70f)), glm::vec3(0.62f, 0.48f, 0.04f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.50f, -3.58f)), glm::vec3(0.56f, 0.30f, 0.04f));

        for (int side : { -1, 1 }) {
            const float sx = static_cast<float>(side);
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.60f, 0.49f, -2.64f)),
                                 glm::vec3(0.03f, 0.24f, 0.95f));
            glm::mat4 conM = glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.43f, 0.42f, -2.74f));
            conM = glm::rotate(conM, glm::radians(-sx * 8.0f), glm::vec3(0.0f, 0.0f, 1.0f));
            appendTransformedBox(v, i, conM, glm::vec3(0.15f, 0.14f, 0.56f));
            // Soft padded top armrest lip along each cockpit side sill
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 0.54f, 0.61f, -2.72f)),
                                 glm::vec3(0.048f, 0.020f, 0.46f));
        }

        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.30f, -3.14f)),
                             glm::vec3(0.09f, 0.06f, 0.24f));

        addStaticPart(v, i, glm::vec3(0.20f, 0.22f, 0.25f), glm::vec3(0.16f, 0.16f, 0.19f), 20.0f, glm::vec3(0.0f), 8);
    }

    // 2. Anti-glare textured glareshield cowl, annunciator housing, AP MCP bar & main panel backing plate
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        const glm::mat4 pan = getMainPanelTransform();
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, -0.02f)),
                             glm::vec3(0.52f, 0.175f, 0.02f));
        glm::mat4 gs = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.888f, -3.330f));
        gs = glm::rotate(gs, glm::radians(4.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        appendTransformedBox(v, i, gs, glm::vec3(0.54f, 0.015f, 0.110f));
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -0.185f, -0.02f)),
                             glm::vec3(0.50f, 0.018f, 0.03f));

        // Integrated glare-shield annunciator bay + Autopilot Mode Control Panel (MCP) housing strip
        appendTransformedBox(v, i, getAnnunciatorTransform() * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, -0.012f)),
                             glm::vec3(0.136f, 0.028f, 0.012f));
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(-0.28f, 0.175f, 0.008f)),
                             glm::vec3(0.150f, 0.022f, 0.014f));

        addStaticPart(v, i, glm::vec3(0.16f, 0.17f, 0.20f), glm::vec3(0.14f, 0.14f, 0.16f), 16.0f, glm::vec3(0.0f), 8);
    }

    // 3. Machined anodized metallic 6-pack instrument bezels, MFD frame, gear placard & console tracks
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        const glm::mat4 pan = getMainPanelTransform();

        const std::array<glm::vec2, 6> dialCenters{{
            { -0.35f,  0.072f }, // IAS
            { -0.17f,  0.072f }, // Artificial Horizon
            { +0.01f,  0.072f }, // Altimeter
            { -0.35f, -0.072f }, // Turn Coordinator
            { -0.17f, -0.072f }, // Heading Indicator
            { +0.01f, -0.072f }  // VSI
        }};
        for (const glm::vec2& c : dialCenters) {
            appendBezelRing(v, i, pan, c, 0.056f, 0.066f, 0.018f, 28);
        }

        // Chamfered Rectangular MFD Bezel Frame + Gear Lever Slotted Housing Backplate
        const float mx0 = 0.13f, mx1 = 0.43f, my0 = -0.132f, my1 = 0.132f;
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3((mx0 + mx1) * 0.5f, my1, 0.008f)),
                             glm::vec3((mx1 - mx0) * 0.5f, 0.009f, 0.013f));
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3((mx0 + mx1) * 0.5f, my0, 0.008f)),
                             glm::vec3((mx1 - mx0) * 0.5f, 0.009f, 0.013f));
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(mx0, 0.0f, 0.008f)),
                             glm::vec3(0.009f, (my1 - my0) * 0.5f, 0.013f));
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(mx1, 0.0f, 0.008f)),
                             glm::vec3(0.009f, (my1 - my0) * 0.5f, 0.013f));

        // Gear lever vertical track slot housing on right sub-panel (compact, flush)
        appendTransformedBox(v, i, pan * glm::translate(glm::mat4(1.0f), glm::vec3(0.472f, -0.05f, 0.006f)),
                             glm::vec3(0.028f, 0.052f, 0.010f));

        // Left Side-Console Throttle & Flap Quadrant + Parking Brake Gate Plate
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.36f, 0.56f, -2.86f)),
                             glm::vec3(0.055f, 0.008f, 0.145f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.27f, 0.56f, -2.86f)),
                             glm::vec3(0.032f, 0.008f, 0.135f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.44f, 0.555f, -2.62f)),
                             glm::vec3(0.038f, 0.010f, 0.055f)); // Parking brake plate
        // Right Console Engine Start & Dimmer Switch Panel Plate
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(+0.36f, 0.56f, -2.80f)),
                             glm::vec3(0.068f, 0.009f, 0.180f));

        addStaticPart(v, i, glm::vec3(0.44f, 0.47f, 0.52f), glm::vec3(0.86f, 0.88f, 0.92f), 124.0f, glm::vec3(0.0f), 1);
    }

    // 4. Sculpted Ergonomic Pilot Seat (bolstered cushions, backrest, armrests, headrest & 4-pt harness)
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.36f, -2.48f)),
                             glm::vec3(0.18f, 0.055f, 0.22f));
        for (float sx : { -0.20f, +0.20f }) {
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx, 0.385f, -2.48f)),
                                 glm::vec3(0.045f, 0.072f, 0.21f));
        }
        glm::mat4 backM = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.68f, -2.24f));
        backM = glm::rotate(backM, glm::radians(-11.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        appendTransformedBox(v, i, backM, glm::vec3(0.17f, 0.28f, 0.045f));
        for (float sx : { -0.19f, +0.19f }) {
            appendTransformedBox(v, i, glm::rotate(glm::translate(glm::mat4(1.0f), glm::vec3(sx, 0.68f, -2.25f)), glm::radians(-11.0f), glm::vec3(1.0f, 0.0f, 0.0f)),
                                 glm::vec3(0.042f, 0.26f, 0.060f));
            // Padded folding armrests
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(sx * 1.18f, 0.52f, -2.45f)),
                                 glm::vec3(0.032f, 0.032f, 0.18f));
        }
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.03f, -2.18f)),
                             glm::vec3(0.11f, 0.085f, 0.042f));
        addStaticPart(v, i, glm::vec3(0.24f, 0.26f, 0.30f), glm::vec3(0.18f, 0.18f, 0.20f), 18.0f, glm::vec3(0.0f), 8);
    }

    // 5. Brushed Alloy Panoramic Windshield A-Pillars, Overhead Arch & Standby Magnetic Compass Pod
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(-0.52f, 0.84f, -3.32f), glm::vec3(-0.36f, 1.24f, -2.84f), 0.017f, 0.020f);
        appendStrutBetween(v, i, glm::vec3(+0.52f, 0.84f, -3.32f), glm::vec3(+0.36f, 1.24f, -2.84f), 0.017f, 0.020f);
        appendStrutBetween(v, i, glm::vec3(-0.36f, 1.24f, -2.84f), glm::vec3(+0.36f, 1.24f, -2.84f), 0.018f, 0.022f);
        appendStrutBetween(v, i, glm::vec3(-0.36f, 1.24f, -2.84f), glm::vec3(-0.46f, 1.16f, -1.72f), 0.017f, 0.020f);
        appendStrutBetween(v, i, glm::vec3(+0.36f, 1.24f, -2.84f), glm::vec3(+0.46f, 1.16f, -1.72f), 0.017f, 0.020f);
        appendStrutBetween(v, i, glm::vec3(0.0f, 1.25f, -2.84f), glm::vec3(0.0f, 1.18f, -1.72f), 0.015f, 0.018f);
        appendStrutBetween(v, i, glm::vec3(-0.58f, 0.72f, -3.32f), glm::vec3(-0.58f, 0.72f, -1.72f), 0.018f, 0.020f);
        appendStrutBetween(v, i, glm::vec3(+0.58f, 0.72f, -3.32f), glm::vec3(+0.58f, 0.72f, -1.72f), 0.018f, 0.020f);
        // Overhead standby compass pod & sun visor brow
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.18f, -2.86f)),
                             glm::vec3(0.040f, 0.026f, 0.034f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.225f, -2.86f)),
                             glm::vec3(0.28f, 0.008f, 0.040f));

        addStaticPart(v, i, glm::vec3(0.25f, 0.27f, 0.31f), glm::vec3(0.68f, 0.70f, 0.74f), 96.0f, glm::vec3(0.0f), 1);
    }

    // 6. Toggle Switch Guards & Circuit Panel Bezels
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        for (int row = 0; row < 5; ++row) {
            const float zPos = -2.38f - static_cast<float>(row) * 0.12f;
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.49f, 0.56f, zPos)),
                                 glm::vec3(0.016f, 0.012f, 0.014f));
            appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(+0.44f, 0.56f, zPos)),
                                 glm::vec3(0.020f, 0.012f, 0.014f));
        }
        addStaticPart(v, i, glm::vec3(0.72f, 0.75f, 0.80f), glm::vec3(0.90f, 0.92f, 0.95f), 128.0f, glm::vec3(0.0f), 1);
    }
}

void Cockpit::buildDisplayScreenQuads() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const glm::mat4 pan = getMainPanelTransform();
    const float invW = 1.0f / static_cast<float>(kDisplayWidth);
    const float invH = 1.0f / static_cast<float>(kDisplayHeight);
    const auto uvFromPx = [&](float px, float py) -> glm::vec2 {
        return { px * invW, 1.0f - py * invH };
    };

    // 6 Circular Primary Flight Instrument Dials (atlas left side: 3x2 grid in X=[0..636], Y=[0..512])
    const std::array<glm::vec2, 6> dial3D{{
        { -0.35f,  0.072f }, // 0: Airspeed
        { -0.17f,  0.072f }, // 1: Artificial Horizon
        { +0.01f,  0.072f }, // 2: Altimeter
        { -0.35f, -0.072f }, // 3: Turn Coordinator
        { -0.17f, -0.072f }, // 4: Heading Indicator
        { +0.01f, -0.072f }  // 5: Vertical Speed
    }};
    const std::array<glm::vec2, 6> dialAtlasPx{{
        { 106.0f, 128.0f },
        { 319.0f, 128.0f },
        { 532.0f, 128.0f },
        { 106.0f, 384.0f },
        { 319.0f, 384.0f },
        { 532.0f, 384.0f }
    }};
    constexpr float kDialR3D = 0.0565f;
    constexpr float kDialRPx = 96.0f;
    constexpr int kSegs = 28;
    constexpr float kTwoPi = 6.28318530718f;

    const glm::vec3 panelNormal = glm::normalize(glm::mat3(pan) * glm::vec3(0.0f, 0.0f, 1.0f));
    for (size_t d = 0; d < 6; ++d) {
        const uint32_t centerIdx = static_cast<uint32_t>(v.size());
        const glm::vec3 centerPos = glm::vec3(pan * glm::vec4(dial3D[d].x, dial3D[d].y, 0.002f, 1.0f));
        v.push_back({ centerPos, panelNormal, uvFromPx(dialAtlasPx[d].x, dialAtlasPx[d].y) });

        for (int s = 0; s <= kSegs; ++s) {
            const float a = kTwoPi * static_cast<float>(s) / static_cast<float>(kSegs);
            const float ca = std::cos(a), sa = std::sin(a);
            const glm::vec3 pos = glm::vec3(pan * glm::vec4(dial3D[d].x + kDialR3D * ca, dial3D[d].y + kDialR3D * sa, 0.002f, 1.0f));
            const glm::vec2 uv = uvFromPx(dialAtlasPx[d].x + kDialRPx * ca, dialAtlasPx[d].y - kDialRPx * sa);
            v.push_back({ pos, panelNormal, uv });
        }
        for (int s = 0; s < kSegs; ++s) {
            i.push_back(centerIdx);
            i.push_back(centerIdx + 1 + static_cast<uint32_t>(s));
            i.push_back(centerIdx + 1 + static_cast<uint32_t>(s + 1));
        }
    }

    // Engine & Systems Multi-Function Display quad (Right section of Main Panel -> atlas [646..1018] x [6..426])
    {
        const glm::vec3 bl = glm::vec3(pan * glm::vec4(0.136f, -0.126f, 0.002f, 1.0f));
        const glm::vec3 br = glm::vec3(pan * glm::vec4(0.424f, -0.126f, 0.002f, 1.0f));
        const glm::vec3 tr = glm::vec3(pan * glm::vec4(0.424f, +0.126f, 0.002f, 1.0f));
        const glm::vec3 tl = glm::vec3(pan * glm::vec4(0.136f, +0.126f, 0.002f, 1.0f));
        appendQuad(v, i, bl, br, tr, tl,
                   uvFromPx(646.0f, 426.0f), uvFromPx(1018.0f, 426.0f),
                   uvFromPx(1018.0f, 6.0f), uvFromPx(646.0f, 6.0f));
    }

    // Glare-shield 8-tile Master Annunciator Shelf -> atlas [644..1020] x [434..508] (1:1 aspect ratio)
    {
        const glm::mat4 annM = getAnnunciatorTransform();
        const glm::vec3 bl = glm::vec3(annM * glm::vec4(-0.125f, -0.024f, 0.002f, 1.0f));
        const glm::vec3 br = glm::vec3(annM * glm::vec4(+0.125f, -0.024f, 0.002f, 1.0f));
        const glm::vec3 tr = glm::vec3(annM * glm::vec4(+0.125f, +0.024f, 0.002f, 1.0f));
        const glm::vec3 tl = glm::vec3(annM * glm::vec4(-0.125f, +0.024f, 0.002f, 1.0f));
        appendQuad(v, i, bl, br, tr, tl,
                   uvFromPx(644.0f, 508.0f), uvFromPx(1020.0f, 508.0f),
                   uvFromPx(1020.0f, 434.0f), uvFromPx(644.0f, 434.0f));
    }

    uploadPartMesh(v, i, m_screenVao, m_screenVbo, m_screenEbo, m_screenIndexCount);
    m_totalVertexCount += v.size();
    m_totalTriangleCount += i.size() / 3;
}

void Cockpit::buildInteractiveControlMeshes() {
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.25f, -3.12f), glm::vec3(0.0f, 0.58f, -2.98f), 0.020f, 0.020f);
        uploadPartMesh(v, i, m_yokeColumnMesh.vao, m_yokeColumnMesh.vbo, m_yokeColumnMesh.ebo, m_yokeColumnMesh.indexCount);
        m_yokeColumnMesh.diffuse = glm::vec3(0.32f, 0.34f, 0.38f);
        m_yokeColumnMesh.specular = glm::vec3(0.70f);
        m_yokeColumnMesh.shininess = 96.0f;
        m_yokeColumnMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 0.0f)), glm::vec3(0.052f, 0.030f, 0.020f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -0.028f, 0.0f)), glm::vec3(0.150f, 0.013f, 0.014f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.145f, 0.025f, 0.01f)), glm::vec3(0.015f, 0.062f, 0.017f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(+0.145f, 0.025f, 0.01f)), glm::vec3(0.015f, 0.062f, 0.017f));
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(-0.142f, 0.080f, 0.022f)), glm::vec3(0.010f, 0.010f, 0.010f));
        uploadPartMesh(v, i, m_yokeWheelMesh.vao, m_yokeWheelMesh.vbo, m_yokeWheelMesh.ebo, m_yokeWheelMesh.indexCount);
        m_yokeWheelMesh.diffuse = glm::vec3(0.18f, 0.20f, 0.23f);
        m_yokeWheelMesh.specular = glm::vec3(0.32f);
        m_yokeWheelMesh.shininess = 28.0f;
        m_yokeWheelMesh.matKind = 8;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 0.0f)), glm::vec3(0.048f, 0.052f, 0.014f));
        uploadPartMesh(v, i, m_pedalMesh.vao, m_pedalMesh.vbo, m_pedalMesh.ebo, m_pedalMesh.indexCount);
        m_pedalMesh.diffuse = glm::vec3(0.55f, 0.58f, 0.62f);
        m_pedalMesh.specular = glm::vec3(0.84f);
        m_pedalMesh.shininess = 112.0f;
        m_pedalMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(-0.015f, 0.0f, 0.0f), glm::vec3(-0.015f, 0.088f, 0.0f), 0.005f, 0.005f);
        appendStrutBetween(v, i, glm::vec3(+0.015f, 0.0f, 0.0f), glm::vec3(+0.015f, 0.088f, 0.0f), 0.005f, 0.005f);
        appendOctaWheelX(v, i, glm::vec3(-0.016f, 0.095f, 0.0f), 0.018f, 0.014f, 12);
        appendOctaWheelX(v, i, glm::vec3(+0.016f, 0.095f, 0.0f), 0.018f, 0.014f, 12);
        uploadPartMesh(v, i, m_throttleKnobMesh.vao, m_throttleKnobMesh.vbo, m_throttleKnobMesh.ebo, m_throttleKnobMesh.indexCount);
        m_throttleKnobMesh.diffuse = glm::vec3(0.24f, 0.26f, 0.30f);
        m_throttleKnobMesh.specular = glm::vec3(0.60f);
        m_throttleKnobMesh.shininess = 72.0f;
        m_throttleKnobMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.075f, 0.0f), 0.0045f, 0.0045f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.082f, 0.0f)), glm::vec3(0.022f, 0.009f, 0.016f));
        uploadPartMesh(v, i, m_flapKnobMesh.vao, m_flapKnobMesh.vbo, m_flapKnobMesh.ebo, m_flapKnobMesh.indexCount);
        m_flapKnobMesh.diffuse = glm::vec3(0.86f, 0.88f, 0.90f);
        m_flapKnobMesh.specular = glm::vec3(0.75f);
        m_flapKnobMesh.shininess = 88.0f;
        m_flapKnobMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        // Slanted brushed metal lever arm + genuine circular tire-shaped landing gear knob
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, 0.056f), 0.005f, 0.005f);
        appendOctaWheelX(v, i, glm::vec3(0.0f, 0.0f, 0.066f), 0.019f, 0.011f, 14);
        uploadPartMesh(v, i, m_gearKnobMesh.vao, m_gearKnobMesh.vbo, m_gearKnobMesh.ebo, m_gearKnobMesh.indexCount);
        m_gearKnobMesh.diffuse = glm::vec3(0.88f, 0.90f, 0.93f);
        m_gearKnobMesh.specular = glm::vec3(0.75f);
        m_gearKnobMesh.shininess = 90.0f;
        m_gearKnobMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendOctaCylinderY(v, i, glm::mat4(1.0f), 0.021f, 0.016f, 12);
        uploadPartMesh(v, i, m_dimmerKnobMesh.vao, m_dimmerKnobMesh.vbo, m_dimmerKnobMesh.ebo, m_dimmerKnobMesh.indexCount);
        m_dimmerKnobMesh.diffuse = glm::vec3(0.36f, 0.40f, 0.45f);
        m_dimmerKnobMesh.specular = glm::vec3(0.82f);
        m_dimmerKnobMesh.shininess = 104.0f;
        m_dimmerKnobMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendStrutBetween(v, i, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.064f, 0.0f), 0.005f, 0.005f);
        appendTransformedBox(v, i, glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.068f, 0.0f)), glm::vec3(0.026f, 0.009f, 0.012f));
        uploadPartMesh(v, i, m_parkingBrakeMesh.vao, m_parkingBrakeMesh.vbo, m_parkingBrakeMesh.ebo, m_parkingBrakeMesh.indexCount);
        m_parkingBrakeMesh.diffuse = glm::vec3(0.88f, 0.22f, 0.14f);
        m_parkingBrakeMesh.specular = glm::vec3(0.55f);
        m_parkingBrakeMesh.shininess = 64.0f;
        m_parkingBrakeMesh.matKind = 0;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::mat4(1.0f), glm::vec3(0.015f, 0.014f, 0.020f));
        uploadPartMesh(v, i, m_engineSwitchMesh.vao, m_engineSwitchMesh.vbo, m_engineSwitchMesh.ebo, m_engineSwitchMesh.indexCount);
        m_engineSwitchMesh.diffuse = glm::vec3(0.28f, 0.32f, 0.36f);
        m_engineSwitchMesh.specular = glm::vec3(0.70f);
        m_engineSwitchMesh.shininess = 86.0f;
        m_engineSwitchMesh.matKind = 1;
    }
    {
        std::vector<AircraftVertex> v;
        std::vector<uint32_t> i;
        appendTransformedBox(v, i, glm::mat4(1.0f), glm::vec3(0.019f, 0.012f, 0.008f));
        uploadPartMesh(v, i, m_mcpButtonMesh.vao, m_mcpButtonMesh.vbo, m_mcpButtonMesh.ebo, m_mcpButtonMesh.indexCount);
        m_mcpButtonMesh.diffuse = glm::vec3(0.24f, 0.27f, 0.32f);
        m_mcpButtonMesh.specular = glm::vec3(0.55f);
        m_mcpButtonMesh.shininess = 68.0f;
        m_mcpButtonMesh.matKind = 1;
    }
}

bool Cockpit::initialize(const std::string& fontPath) {
    releaseGL();
    if (!initializeAvionicsFBO(fontPath)) {
        return false;
    }
    buildInteriorGeometry();
    buildDisplayScreenQuads();
    buildInteractiveControlMeshes();
    return true;
}

// ----------------------------------------------------------------------------
// 2D Avionics Batch Drawing Helpers (renders to 1024x512 RGBA8 FBO)
// ----------------------------------------------------------------------------

void Cockpit::add2DRect(float x, float y, float w, float h, const glm::vec4& col) {
    m_2dVertices.push_back({ {x, y},         {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x + w, y},     {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x + w, y + h}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x, y},         {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x + w, y + h}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x, y + h},     {0.0f, 0.0f}, col, 0.0f });
}

void Cockpit::add2DRectOutline(float x, float y, float w, float h, float t, const glm::vec4& col) {
    add2DRect(x, y, w, t, col);
    add2DRect(x, y + h - t, w, t, col);
    add2DRect(x, y + t, t, h - 2.0f * t, col);
    add2DRect(x + w - t, y + t, t, h - 2.0f * t, col);
}

void Cockpit::add2DLine(float x0, float y0, float x1, float y1, float thick, const glm::vec4& col) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-4f) return;
    const float nx = (-dy / len) * (thick * 0.5f);
    const float ny = ( dx / len) * (thick * 0.5f);
    m_2dVertices.push_back({ {x0 + nx, y0 + ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x1 + nx, y1 + ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x1 - nx, y1 - ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x0 + nx, y0 + ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x1 - nx, y1 - ny}, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ {x0 - nx, y0 - ny}, {0.0f, 0.0f}, col, 0.0f });
}

void Cockpit::add2DTri(const glm::vec2& a, const glm::vec2& b, const glm::vec2& c, const glm::vec4& col) {
    m_2dVertices.push_back({ a, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ b, {0.0f, 0.0f}, col, 0.0f });
    m_2dVertices.push_back({ c, {0.0f, 0.0f}, col, 0.0f });
}

void Cockpit::add2DCircle(float cx, float cy, float r, const glm::vec4& col, int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        add2DTri({ cx, cy },
                 { cx + std::cos(a0) * r, cy + std::sin(a0) * r },
                 { cx + std::cos(a1) * r, cy + std::sin(a1) * r }, col);
    }
}

void Cockpit::add2DCircleOutline(float cx, float cy, float r, float thick, const glm::vec4& col, int segs) {
    add2DArc(cx, cy, r, 0.0f, 360.0f, thick, col, segs);
}

void Cockpit::add2DArc(float cx, float cy, float r, float startCwDeg, float endCwDeg, float thick, const glm::vec4& col, int segs) {
    const float rIn = r - thick * 0.5f;
    const float rOut = r + thick * 0.5f;
    for (int s = 0; s < segs; ++s) {
        const float t0 = static_cast<float>(s) / static_cast<float>(segs);
        const float t1 = static_cast<float>(s + 1) / static_cast<float>(segs);
        const glm::vec2 d0 = cwDir(glm::mix(startCwDeg, endCwDeg, t0));
        const glm::vec2 d1 = cwDir(glm::mix(startCwDeg, endCwDeg, t1));
        const glm::vec2 c{ cx, cy };
        add2DTri(c + d0 * rIn, c + d0 * rOut, c + d1 * rOut, col);
        add2DTri(c + d0 * rIn, c + d1 * rOut, c + d1 * rIn, col);
    }
}

float Cockpit::measure2DText(const std::string& txt, float scale) const {
    float x = 0.0f;
    for (unsigned char ch : txt) {
        if (ch >= kFontFirstChar && ch < kFontFirstChar + kFontCharCount) {
            x += m_fontGlyphs[static_cast<size_t>(ch - kFontFirstChar)].xadvance * scale;
        }
    }
    return x;
}

void Cockpit::add2DText(const std::string& txt, float x, float y, float scale, const glm::vec4& col) {
    float penX = x;
    const float baseY = y + m_fontPixelHeight * 0.78f * scale;
    const float inv = 1.0f / static_cast<float>(kFontAtlasSize);
    for (unsigned char ch : txt) {
        if (ch < kFontFirstChar || ch >= kFontFirstChar + kFontCharCount) continue;
        const CockpitFontGlyph& g = m_fontGlyphs[static_cast<size_t>(ch - kFontFirstChar)];
        const float x0 = penX + g.xoff * scale;
        const float y0 = baseY + g.yoff * scale;
        const float x1 = x0 + static_cast<float>(g.x1 - g.x0) * scale;
        const float y1 = y0 + static_cast<float>(g.y1 - g.y0) * scale;
        const float s0 = static_cast<float>(g.x0) * inv;
        const float t0 = static_cast<float>(g.y0) * inv;
        const float s1 = static_cast<float>(g.x1) * inv;
        const float t1 = static_cast<float>(g.y1) * inv;
        m_2dVertices.push_back({ {x0, y0}, {s0, t0}, col, 1.0f });
        m_2dVertices.push_back({ {x1, y0}, {s1, t0}, col, 1.0f });
        m_2dVertices.push_back({ {x1, y1}, {s1, t1}, col, 1.0f });
        m_2dVertices.push_back({ {x0, y0}, {s0, t0}, col, 1.0f });
        m_2dVertices.push_back({ {x1, y1}, {s1, t1}, col, 1.0f });
        m_2dVertices.push_back({ {x0, y1}, {s0, t1}, col, 1.0f });
        penX += g.xadvance * scale;
    }
}

void Cockpit::add2DTextCentered(const std::string& txt, float cx, float y, float scale, const glm::vec4& col) {
    add2DText(txt, cx - measure2DText(txt, scale) * 0.5f, y, scale, col);
}

void Cockpit::flush2DBatch(int fboW, int fboH) {
    if (m_2dVertices.empty()) return;
    glBindFramebuffer(GL_FRAMEBUFFER, m_displayFbo);
    glViewport(0, 0, fboW, fboH);
    glClearColor(0.04f, 0.05f, 0.06f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    m_display2DShader.use();
    const glm::mat4 ortho = glm::ortho(0.0f, static_cast<float>(fboW), static_cast<float>(fboH), 0.0f, -1.0f, 1.0f);
    m_display2DShader.setMat4("uProjection", ortho);
    m_display2DShader.setInt("uFontAtlas", 0);

    m_display2DParity ^= 1;
    const int b = m_display2DParity;
    glBindVertexArray(m_display2DVao[b]);
    glBindBuffer(GL_ARRAY_BUFFER, m_display2DVbo[b]);

    const size_t baseVertCount = m_2dVertices.size();
    const bool drawGpsBg = (m_drawGpsBgQuad && m_gpsMapTex != 0);
    if (drawGpsBg) {
        static constexpr float mx0 = 660.0f, my0 = 42.0f, mx1 = 1004.0f, my1 = 294.0f;
        m_2dVertices.push_back({ {mx0, my0}, {0.0f, 0.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx1, my0}, {1.0f, 0.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx1, my1}, {1.0f, 1.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx0, my0}, {0.0f, 0.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx1, my1}, {1.0f, 1.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
        m_2dVertices.push_back({ {mx0, my1}, {0.0f, 1.0f}, {1.0f, 1.0f, 1.0f, 1.0f}, 2.0f });
    }

    const size_t bytes = m_2dVertices.size() * sizeof(Cockpit2DVertex);
    if (bytes > m_display2DVboBytes[b]) {
        m_display2DVboBytes[b] = bytes * 2;
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(m_display2DVboBytes[b]), nullptr, GL_STREAM_DRAW);
    }
    glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), m_2dVertices.data());

    glActiveTexture(GL_TEXTURE0);
    if (drawGpsBg) {
        glBindTexture(GL_TEXTURE_2D, m_gpsMapTex);
        glDrawArrays(GL_TRIANGLES, static_cast<GLint>(baseVertCount), 6);
    }

    glBindTexture(GL_TEXTURE_2D, m_fontTex);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(baseVertCount));
    glBindVertexArray(0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_BLEND);
    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Cockpit::updateGpsMovingMapTexture(const NavigationSystem& nav,
                                        const Aircraft& aircraft,
                                        const Terrain& terrain,
                                        const City& city) {
    if (m_gpsMapTex == 0) return;
    const glm::dvec3 pos = aircraft.getWorldPosition();
    const float hdg = aircraft.getHeadingDegrees();
    const bool trkUp = nav.isTrackUp();
    const int zoom = nav.getZoomIndex();
    float dHdg = std::abs(hdg - m_lastMapHeadingDeg);
    if (dHdg > 180.0f) dHdg = 360.0f - dHdg;
    const double dPos = std::hypot(pos.x - m_lastMapX, pos.z - m_lastMapZ);

    if (m_lastMapZoom == zoom && m_lastMapTrackUp == trkUp && dPos < 42.0 && (!trkUp || dHdg < 3.5f)) {
        return;
    }

    nav.rasterizeMovingMapRGBA(aircraft, terrain, city, 96, m_gpsMapBuffer);
    glBindTexture(GL_TEXTURE_2D, m_gpsMapTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 96, 96, GL_RGBA, GL_UNSIGNED_BYTE, m_gpsMapBuffer.data());
    glBindTexture(GL_TEXTURE_2D, 0);

    m_lastMapX = pos.x;
    m_lastMapZ = pos.z;
    m_lastMapHeadingDeg = hdg;
    m_lastMapZoom = zoom;
    m_lastMapTrackUp = trkUp;
}

// ----------------------------------------------------------------------------
// Primary Flight Instruments (Stage 2)
// ----------------------------------------------------------------------------

void Cockpit::drawAirspeedIndicator(float cx, float cy, float r, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    static constexpr float kMaxKts = 480.0f;
    static constexpr float kMaxArcDeg = 320.0f;
    const auto ktsToDeg = [](float kts) {
        return std::clamp(kts, 0.0f, kMaxKts) / kMaxKts * kMaxArcDeg;
    };

    // Colored operating arcs: Red stall (0..52), Green normal (60..424), Red Vmo (424..480), Inner White Flap (50..290)
    add2DArc(cx, cy, r - 9.0f, ktsToDeg(0.0f),   ktsToDeg(52.0f),  4.5f, glm::vec4(0.95f, 0.20f, 0.18f, 1.0f), 12);
    add2DArc(cx, cy, r - 9.0f, ktsToDeg(60.0f),  ktsToDeg(424.0f), 4.5f, glm::vec4(0.20f, 0.82f, 0.38f, 1.0f), 32);
    add2DArc(cx, cy, r - 9.0f, ktsToDeg(424.0f), ktsToDeg(480.0f), 5.0f, glm::vec4(0.98f, 0.22f, 0.20f, 1.0f), 10);
    add2DArc(cx, cy, r - 15.0f, ktsToDeg(50.0f), ktsToDeg(290.0f), 3.0f, glm::vec4(0.92f, 0.94f, 0.98f, 0.95f), 22);

    for (int k = 0; k <= 480; k += 10) {
        const float deg = ktsToDeg(static_cast<float>(k));
        const glm::vec2 d = cwDir(deg);
        const bool major40 = (k % 40 == 0);
        const bool med20 = (k % 20 == 0);
        const float rIn = major40 ? (r - 24.0f) : (med20 ? (r - 18.0f) : (r - 13.0f));
        add2DLine(cx + d.x * rIn, cy + d.y * rIn, cx + d.x * (r - 6.0f), cy + d.y * (r - 6.0f),
                  major40 ? 2.4f : (med20 ? 1.5f : 1.0f), glm::vec4(0.94f, 0.96f, 0.99f, major40 ? 1.0f : 0.85f));
        if (k % 80 == 0 && k < 480) {
            char b[16];
            std::snprintf(b, sizeof(b), "%d", k);
            const glm::vec2 tp{ cx + d.x * (r - 36.0f), cy + d.y * (r - 36.0f) };
            add2DTextCentered(b, tp.x, tp.y - 7.0f, 0.66f, glm::vec4(0.92f, 0.96f, 1.0f, 1.0f));
        }
    }

    add2DTextCentered("AIRSPEED", cx, cy - 34.0f, 0.62f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));
    add2DTextCentered("KTS", cx, cy - 20.0f, 0.56f, glm::vec4(0.55f, 0.68f, 0.80f, 1.0f));

    // Real-time acceleration airspeed trend arc (8-second predicted airspeed delta)
    const float iasKts = std::max(0.0f, tel.speedMps * 1.94384f);
    const float trendKts = std::clamp(iasKts + tel.accelMps2 * 1.94384f * 6.0f, 0.0f, kMaxKts);
    if (std::abs(trendKts - iasKts) > 2.0f) {
        const float d0 = ktsToDeg(iasKts);
        const float d1 = ktsToDeg(trendKts);
        const glm::vec4 tCol = (trendKts > iasKts) ? glm::vec4(0.28f, 0.98f, 0.58f, 0.88f) : glm::vec4(1.00f, 0.68f, 0.14f, 0.88f);
        add2DArc(cx, cy, r - 21.0f, std::min(d0, d1), std::max(d0, d1), 3.4f, tCol, 8);
    }

    // Moving white tapered needle rendered beneath digital inset box
    const glm::vec2 nd = cwDir(ktsToDeg(iasKts));
    const glm::vec2 np{ -nd.y, nd.x };
    const glm::vec2 tip{ cx + nd.x * (r - 13.0f), cy + nd.y * (r - 13.0f) };
    const glm::vec2 bL{ cx - nd.x * 16.0f + np.x * 4.0f, cy - nd.y * 16.0f + np.y * 4.0f };
    const glm::vec2 bR{ cx - nd.x * 16.0f - np.x * 4.0f, cy - nd.y * 16.0f - np.y * 4.0f };
    add2DTri(tip, bL, bR, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(cx, cy, 7.5f, glm::vec4(0.22f, 0.25f, 0.30f, 1.0f), 16);

    // Digital IAS & Mach readout windows rendered on top
    const glm::vec4 digCol = (warn.stall || warn.overspeed)
        ? glm::vec4(1.0f, 0.30f, 0.25f, 1.0f)
        : glm::vec4(0.32f, 0.98f, 0.60f, 1.0f);
    add2DRect(cx - 28.0f, cy + 16.0f, 56.0f, 20.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx - 28.0f, cy + 16.0f, 56.0f, 20.0f, 1.5f, digCol);
    char ktsBuf[16];
    std::snprintf(ktsBuf, sizeof(ktsBuf), "%3.0f", iasKts);
    add2DTextCentered(ktsBuf, cx, cy + 17.5f, 0.82f, digCol);

    char machBuf[16];
    const float mach = std::clamp(tel.speedMps / 340.3f, 0.0f, 1.2f);
    std::snprintf(machBuf, sizeof(machBuf), "M.%02d", static_cast<int>(std::round(mach * 100.0f)) % 100);
    add2DTextCentered(machBuf, cx, cy + 40.0f, 0.48f, glm::vec4(0.45f, 0.88f, 1.0f, 0.95f));
}

void Cockpit::drawArtificialHorizon(float cx, float cy, float r, const CockpitTelemetry& tel) {
    // Horizon coordinate frame rotated opposite to aircraft bank angle
    const float rollRad = glm::radians(-tel.rollDeg);
    const glm::vec2 rightV{ std::cos(rollRad), std::sin(rollRad) };
    const glm::vec2 upV{ std::sin(rollRad), -std::cos(rollRad) };
    const glm::vec2 c{ cx, cy };

    const float pxPerDeg = 2.3f;
    const float clipR = r - 6.0f;
    const float h0 = -std::clamp(tel.pitchDeg * pxPerDeg, -clipR * 0.86f, clipR * 0.86f);

    // Clip Sky (s >= h0) and Earth Ground (s <= h0) directly inside circular dial face
    constexpr int kRimSegs = 48;
    constexpr float kTwoPi = 6.28318530718f;
    std::vector<glm::vec2> skyPoly;
    std::vector<glm::vec2> gndPoly;
    skyPoly.reserve(kRimSegs + 4);
    gndPoly.reserve(kRimSegs + 4);

    const auto rimPoint = [&](int s) -> glm::vec2 {
        const float a = kTwoPi * static_cast<float>(s % kRimSegs) / static_cast<float>(kRimSegs);
        return c + (std::cos(a) * clipR) * rightV + (std::sin(a) * clipR) * upV;
    };
    const auto rimHeight = [&](int s) -> float {
        const float a = kTwoPi * static_cast<float>(s % kRimSegs) / static_cast<float>(kRimSegs);
        return std::sin(a) * clipR;
    };

    for (int s = 0; s < kRimSegs; ++s) {
        const glm::vec2 p0 = rimPoint(s);
        const glm::vec2 p1 = rimPoint(s + 1);
        const float s0 = rimHeight(s);
        const float s1 = rimHeight(s + 1);
        const bool inSky0 = (s0 >= h0);
        const bool inSky1 = (s1 >= h0);
        if (inSky0) skyPoly.push_back(p0);
        else        gndPoly.push_back(p0);

        if (inSky0 != inSky1) {
            const float t = (h0 - s0) / (s1 - s0);
            const glm::vec2 inter = p0 + (p1 - p0) * t;
            skyPoly.push_back(inter);
            gndPoly.push_back(inter);
        }
    }

    const auto fillConvex = [&](const std::vector<glm::vec2>& poly, const glm::vec4& col) {
        if (poly.size() < 3) return;
        for (size_t k = 1; k + 1 < poly.size(); ++k) {
            add2DTri(poly[0], poly[k], poly[k + 1], col);
        }
    };
    fillConvex(skyPoly, glm::vec4(0.11f, 0.45f, 0.80f, 1.0f));
    fillConvex(gndPoly, glm::vec4(0.45f, 0.28f, 0.14f, 1.0f));

    // Horizon line intersecting circle cleanly
    const float chordHalf = std::sqrt(std::max(0.0f, clipR * clipR - h0 * h0));
    if (chordHalf > 4.0f) {
        const glm::vec2 hL = c + h0 * upV - chordHalf * rightV;
        const glm::vec2 hR = c + h0 * upV + chordHalf * rightV;
        add2DLine(hL.x, hL.y, hR.x, hR.y, 2.8f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    }

    // Pitch ladder (-30..+30 deg) clipped safely inside inner circle
    for (int deg = -30; deg <= 30; deg += 10) {
        if (deg == 0) continue;
        const float sRung = (static_cast<float>(deg) - tel.pitchDeg) * pxPerDeg;
        if (std::abs(sRung) > clipR * 0.72f) continue;
        const float maxW = std::sqrt(std::max(0.0f, (clipR * 0.82f) * (clipR * 0.82f) - sRung * sRung));
        const float halfW = std::min((std::abs(deg) == 20) ? 28.0f : 20.0f, maxW);
        if (halfW < 8.0f) continue;
        const glm::vec2 rc = c + sRung * upV;
        if (deg > 0) {
            add2DLine(rc.x - rightV.x * halfW, rc.y - rightV.y * halfW,
                      rc.x + rightV.x * halfW, rc.y + rightV.y * halfW,
                      2.0f, glm::vec4(0.96f, 0.98f, 1.0f, 0.95f));
        } else {
            // Dashed negative pitch bars
            add2DLine(rc.x - rightV.x * halfW, rc.y - rightV.y * halfW,
                      rc.x - rightV.x * (halfW * 0.3f), rc.y - rightV.y * (halfW * 0.3f),
                      2.0f, glm::vec4(0.96f, 0.92f, 0.82f, 0.95f));
            add2DLine(rc.x + rightV.x * (halfW * 0.3f), rc.y + rightV.y * (halfW * 0.3f),
                      rc.x + rightV.x * halfW, rc.y + rightV.y * halfW,
                      2.0f, glm::vec4(0.96f, 0.92f, 0.82f, 0.95f));
        }
    }

    // Outer circular mask ring & fixed top bank scale ticks (0, +-10, +-20, +-30, +-45, +-60)
    add2DCircleOutline(cx, cy, r - 3.5f, 7.0f, glm::vec4(0.07f, 0.08f, 0.10f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);
    for (int bank : { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 }) {
        const glm::vec2 bd = cwDir(static_cast<float>(bank));
        const bool maj = (bank == 0 || std::abs(bank) == 30 || std::abs(bank) == 60);
        const float tIn = maj ? (r - 17.0f) : (r - 13.0f);
        add2DLine(cx + bd.x * tIn, cy + bd.y * tIn, cx + bd.x * (r - 5.0f), cy + bd.y * (r - 5.0f),
                  maj ? 2.4f : 1.5f, (bank == 0) ? glm::vec4(1.0f, 0.65f, 0.12f, 1.0f) : glm::vec4(0.95f, 0.98f, 1.0f, 1.0f));
    }

    // Rotating roll bank pointer triangle & coordinated slip trapeze aligned with aircraft up vector
    const glm::vec2 bTip = c + upV * (r - 14.0f);
    const glm::vec2 bL = c + upV * (r - 25.0f) - rightV * 6.0f;
    const glm::vec2 bR = c + upV * (r - 25.0f) + rightV * 6.0f;
    add2DTri(bTip, bL, bR, glm::vec4(1.0f, 0.96f, 0.82f, 1.0f));
    const float slipPx = std::clamp(tel.slipFactor, -1.0f, 1.0f) * 9.0f;
    const glm::vec2 slipC = c + upV * (r - 29.0f) + rightV * slipPx;
    add2DLine(slipC.x - rightV.x * 6.0f, slipC.y - rightV.y * 6.0f,
              slipC.x + rightV.x * 6.0f, slipC.y + rightV.y * 6.0f, 2.5f, glm::vec4(1.0f, 0.94f, 0.72f, 0.95f));

    // Autopilot / ILS Flight Director Magenta Command Bars driven by live AP state
    if (tel.apState.master || tel.ilsTel.hasSignal) {
        float fdBankErr = 0.0f;
        if (tel.apState.master) {
            if (tel.apState.lateral == ApLateralMode::ApproachIls && tel.ilsTel.hasSignal) {
                fdBankErr = std::clamp(tel.ilsTel.locDevDots * 11.0f - tel.rollDeg, -24.0f, 24.0f);
            } else {
                float hdgErr = tel.apState.targetHeadingDeg - tel.headingDeg;
                if (hdgErr > 180.0f) hdgErr -= 360.0f;
                if (hdgErr < -180.0f) hdgErr += 360.0f;
                fdBankErr = std::clamp(hdgErr * 0.6f - tel.rollDeg, -24.0f, 24.0f);
            }
        } else if (tel.ilsTel.hasSignal) {
            fdBankErr = std::clamp(tel.ilsTel.locDevDots * 10.0f, -24.0f, 24.0f);
        }
        float fdPitchOff = 0.0f;
        if (tel.apState.master && tel.apState.vertical == ApVerticalMode::GlideSlope && tel.ilsTel.gsAlive) {
            fdPitchOff = std::clamp(-tel.ilsTel.gsDevDots * 6.5f, -18.0f, 18.0f);
        } else if (tel.apState.master && tel.apState.vertical == ApVerticalMode::AltitudeHold) {
            const float altErrFt = tel.apState.targetAltitudeFt - tel.altitudeM * 3.28084f;
            fdPitchOff = std::clamp(-altErrFt * 0.045f, -18.0f, 18.0f);
        }
        const glm::vec4 fdMag(0.98f, 0.34f, 0.94f, 0.92f);
        add2DLine(cx + fdBankErr, cy - 26.0f, cx + fdBankErr, cy + 22.0f, 2.2f, fdMag);
        add2DLine(cx - 24.0f, cy + fdPitchOff, cx + 24.0f, cy + fdPitchOff, 2.2f, fdMag);
    }

    // Fixed bright orange aircraft reference gull-wing at exact center
    const glm::vec4 org(1.00f, 0.58f, 0.08f, 1.0f);
    add2DLine(cx - 28.0f, cy, cx - 10.0f, cy, 3.2f, org);
    add2DLine(cx - 10.0f, cy, cx, cy + 7.0f, 3.2f, org);
    add2DLine(cx, cy + 7.0f, cx + 10.0f, cy, 3.2f, org);
    add2DLine(cx + 10.0f, cy, cx + 28.0f, cy, 3.2f, org);
    add2DCircle(cx, cy, 3.5f, org, 12);

    // Stage 5: Live ILS Localizer (horizontal bottom) & Glideslope (vertical right) CDI deviation scales on ADI
    if (tel.ilsTel.hasSignal) {
        const glm::vec4 cMag(0.98f, 0.34f, 0.94f, 1.0f);
        const glm::vec4 cGrn(0.32f, 0.98f, 0.56f, 1.0f);
        const glm::vec4 scaleCol(0.85f, 0.90f, 0.96f, 0.85f);

        // Horizontal Localizer bar along lower inner dial
        const float locY = cy + r - 22.0f;
        add2DRect(cx - 38.0f, locY - 7.0f, 76.0f, 14.0f, glm::vec4(0.03f, 0.05f, 0.08f, 0.82f));
        for (int dot = -2; dot <= 2; ++dot) {
            const float dx = cx + static_cast<float>(dot) * 14.0f;
            if (dot == 0) add2DRectOutline(dx - 3.5f, locY - 3.5f, 7.0f, 7.0f, 1.2f, scaleCol);
            else          add2DCircle(dx, locY, 2.0f, scaleCol, 8);
        }
        const float locBugX = cx + std::clamp(tel.ilsTel.locDevDots / 2.5f, -1.0f, 1.0f) * 32.0f;
        const glm::vec4 locCol = tel.ilsTel.locCaptured ? cGrn : cMag;
        add2DTri({ locBugX, locY - 5.5f }, { locBugX + 5.0f, locY }, { locBugX, locY + 5.5f }, locCol);
        add2DTri({ locBugX, locY - 5.5f }, { locBugX, locY + 5.5f }, { locBugX - 5.0f, locY }, locCol);

        // Vertical Glideslope bar along right inner dial
        if (tel.ilsTel.gsAlive) {
            const float gsX = cx + r - 21.0f;
            add2DRect(gsX - 7.0f, cy - 38.0f, 14.0f, 76.0f, glm::vec4(0.03f, 0.05f, 0.08f, 0.82f));
            for (int dot = -2; dot <= 2; ++dot) {
                const float dy = cy + static_cast<float>(dot) * 14.0f;
                if (dot == 0) add2DRectOutline(gsX - 3.5f, dy - 3.5f, 7.0f, 7.0f, 1.2f, scaleCol);
                else          add2DCircle(gsX, dy, 2.0f, scaleCol, 8);
            }
            // Positive gsDevDots = beam ABOVE aircraft -> diamond shifted UP (-Y in ortho)
            const float gsBugY = cy - std::clamp(tel.ilsTel.gsDevDots / 2.5f, -1.0f, 1.0f) * 32.0f;
            const glm::vec4 gsCol = tel.ilsTel.gsCaptured ? cGrn : cMag;
            add2DTri({ gsX, gsBugY - 5.0f }, { gsX + 5.5f, gsBugY }, { gsX, gsBugY + 5.0f }, gsCol);
            add2DTri({ gsX, gsBugY - 5.0f }, { gsX, gsBugY + 5.0f }, { gsX - 5.5f, gsBugY }, gsCol);
        }
    }
}

void Cockpit::drawAltimeter(float cx, float cy, float r, const CockpitTelemetry& tel) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    for (int t = 0; t < 50; ++t) {
        const float deg = static_cast<float>(t) * 7.2f; // 360 / 50
        const glm::vec2 d = cwDir(deg);
        const bool major = (t % 5 == 0);
        const float rIn = major ? (r - 19.0f) : (r - 12.0f);
        add2DLine(cx + d.x * rIn, cy + d.y * rIn, cx + d.x * (r - 5.0f), cy + d.y * (r - 5.0f),
                  major ? 2.4f : 1.2f, glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));
        if (major) {
            char b[8];
            std::snprintf(b, sizeof(b), "%d", t / 5);
            const glm::vec2 tp{ cx + d.x * (r - 31.0f), cy + d.y * (r - 31.0f) };
            add2DTextCentered(b, tp.x, tp.y - 7.0f, 0.72f, glm::vec4(0.95f, 0.98f, 1.0f, 1.0f));
        }
    }

    add2DTextCentered("ALT FT", cx, cy - 36.0f, 0.58f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));

    // Exact conversion: 1 m = 3.28084 feet
    const float altFeet = tel.altitudeM * 3.28084f;
    const float aglFeet = std::max(0.0f, tel.aglAltitudeM * 3.28084f);

    // AP Selected Altitude Target Bug (on 1,000-ft outer rim) & Kollsman barometric reference
    {
        const float bugAngleDeg = std::fmod(std::max(0.0f, tel.apState.targetAltitudeFt), 1000.0f) / 1000.0f * 360.0f;
        const glm::vec2 bd = cwDir(bugAngleDeg);
        const glm::vec2 bp{ -bd.y, bd.x };
        const glm::vec4 bugCol = (tel.apState.master && tel.apState.vertical == ApVerticalMode::AltitudeHold)
            ? glm::vec4(0.32f, 0.98f, 0.56f, 1.0f)
            : glm::vec4(0.96f, 0.36f, 0.92f, 0.95f);
        add2DTri(glm::vec2(cx, cy) + bd * (r - 15.0f),
                 glm::vec2(cx, cy) + bd * (r - 3.0f) - bp * 5.0f,
                 glm::vec2(cx, cy) + bd * (r - 3.0f) + bp * 5.0f, bugCol);
        add2DText("1013 HPA", cx + 22.0f, cy - 6.0f, 0.38f, glm::vec4(0.55f, 0.82f, 0.96f, 0.92f));
    }

    // Broad 1,000-ft hand + thin 100-ft needle rendered beneath digital readout drum
    const float angle1kDeg = std::fmod(std::max(0.0f, altFeet), 10000.0f) / 10000.0f * 360.0f;
    const glm::vec2 d1k = cwDir(angle1kDeg);
    const glm::vec2 p1k{ -d1k.y, d1k.x };
    add2DTri({ cx + d1k.x * (r - 36.0f), cy + d1k.y * (r - 36.0f) },
             { cx - d1k.x * 10.0f + p1k.x * 6.0f, cy - d1k.y * 10.0f + p1k.y * 6.0f },
             { cx - d1k.x * 10.0f - p1k.x * 6.0f, cy - d1k.y * 10.0f - p1k.y * 6.0f },
             glm::vec4(0.75f, 0.88f, 1.0f, 0.95f));

    const float angle100Deg = std::fmod(std::max(0.0f, altFeet), 1000.0f) / 1000.0f * 360.0f;
    const glm::vec2 d100 = cwDir(angle100Deg);
    const glm::vec2 p100{ -d100.y, d100.x };
    add2DTri({ cx + d100.x * (r - 12.0f), cy + d100.y * (r - 12.0f) },
             { cx - d100.x * 16.0f + p100.x * 3.5f, cy - d100.y * 16.0f + p100.y * 3.5f },
             { cx - d100.x * 16.0f - p100.x * 3.5f, cy - d100.y * 16.0f - p100.y * 3.5f },
             glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(cx, cy, 7.5f, glm::vec4(0.22f, 0.25f, 0.30f, 1.0f), 16);

    add2DRect(cx - 34.0f, cy + 16.0f, 68.0f, 22.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx - 34.0f, cy + 16.0f, 68.0f, 22.0f, 1.5f, glm::vec4(0.45f, 0.88f, 1.0f, 0.95f));
    char altBuf[20];
    std::snprintf(altBuf, sizeof(altBuf), "%05.0f", std::max(0.0f, altFeet));
    add2DTextCentered(altBuf, cx, cy + 18.0f, 0.80f, glm::vec4(0.45f, 0.88f, 1.0f, 1.0f));

    char aglBuf[20];
    std::snprintf(aglBuf, sizeof(aglBuf), "AGL %.0f", aglFeet);
    add2DTextCentered(aglBuf, cx, cy + 41.0f, 0.48f, glm::vec4(0.32f, 0.98f, 0.58f, 0.95f));
}

void Cockpit::drawTurnCoordinator(float cx, float cy, float r, const CockpitTelemetry& tel) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    add2DTextCentered("TURN COORD", cx, cy - 58.0f, 0.56f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));
    add2DText("L", cx - r + 14.0f, cy - 12.0f, 0.72f, glm::vec4(0.94f, 0.97f, 1.0f, 1.0f));
    add2DText("R", cx + r - 24.0f, cy - 12.0f, 0.72f, glm::vec4(0.94f, 0.97f, 1.0f, 1.0f));

    // Standard-rate (+-20 deg) & level wing reference ticks
    for (float ang : { -20.0f, 0.0f, +20.0f }) {
        const float rr = glm::radians(ang);
        for (float side : { -1.0f, 1.0f }) {
            const float xIn = side * (r - 28.0f) * std::cos(rr);
            const float yIn = side * (r - 28.0f) * std::sin(rr);
            const float xOut = side * (r - 15.0f) * std::cos(rr);
            const float yOut = side * (r - 15.0f) * std::sin(rr);
            add2DLine(cx + xIn, cy - 6.0f + yIn, cx + xOut, cy - 6.0f + yOut, 2.4f,
                      glm::vec4(0.96f, 0.98f, 1.0f, 1.0f));
        }
    }

    // Miniature aircraft tilted proportionally to real turn rate (+ initial bank angle feel)
    const float tiltDeg = std::clamp(tel.turnRateDegPerSec * 4.5f + tel.rollDeg * 0.25f, -26.0f, 26.0f);
    const float rad = glm::radians(tiltDeg);
    const glm::vec2 wingV{ std::cos(rad), std::sin(rad) };
    const glm::vec2 tailV{ -std::sin(rad), std::cos(rad) };
    const glm::vec2 ac{ cx, cy - 6.0f };
    add2DLine(ac.x - wingV.x * 46.0f, ac.y - wingV.y * 46.0f,
              ac.x + wingV.x * 46.0f, ac.y + wingV.y * 46.0f, 4.0f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DLine(ac.x - tailV.x * 16.0f, ac.y - tailV.y * 16.0f,
              ac.x + tailV.x * 5.0f,  ac.y + tailV.y * 5.0f, 3.2f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DLine(ac.x - tailV.x * 13.0f - wingV.x * 14.0f, ac.y - tailV.y * 13.0f - wingV.y * 14.0f,
              ac.x - tailV.x * 13.0f + wingV.x * 14.0f, ac.y - tailV.y * 13.0f + wingV.y * 14.0f,
              2.6f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(ac.x, ac.y, 7.0f, glm::vec4(0.98f, 0.99f, 1.0f, 1.0f), 14);

    // Bottom curved inclinometer tube & slip/skid ball
    const float tubeY = cy + 44.0f;
    add2DRect(cx - 46.0f, tubeY - 9.0f, 92.0f, 18.0f, glm::vec4(0.84f, 0.90f, 0.88f, 0.90f));
    add2DRectOutline(cx - 46.0f, tubeY - 9.0f, 92.0f, 18.0f, 1.5f, glm::vec4(0.25f, 0.30f, 0.35f, 1.0f));
    const float ballX = cx + std::clamp(tel.slipFactor, -1.0f, 1.0f) * 32.0f;
    add2DCircle(ballX, tubeY, 6.8f, glm::vec4(0.08f, 0.09f, 0.12f, 1.0f), 14);
    add2DLine(cx - 9.0f, tubeY - 9.0f, cx - 9.0f, tubeY + 9.0f, 2.0f, glm::vec4(0.08f, 0.09f, 0.12f, 1.0f));
    add2DLine(cx + 9.0f, tubeY - 9.0f, cx + 9.0f, tubeY + 9.0f, 2.0f, glm::vec4(0.08f, 0.09f, 0.12f, 1.0f));

    char trBuf[20];
    std::snprintf(trBuf, sizeof(trBuf), "%+4.1f D/S", tel.turnRateDegPerSec);
    add2DTextCentered(trBuf, cx, cy + 60.0f, 0.48f, glm::vec4(0.45f, 0.88f, 1.0f, 0.95f));
}

void Cockpit::drawHeadingIndicator(float cx, float cy, float r, const CockpitTelemetry& tel) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    // Compass rose rotated cleanly so actual heading sits at 12 o'clock top lubber mark
    for (int deg = 0; deg < 360; deg += 5) {
        const float relCwDeg = static_cast<float>(deg) - tel.headingDeg;
        const glm::vec2 d = cwDir(relCwDeg);
        const bool major30 = (deg % 30 == 0);
        const bool med10 = (deg % 10 == 0);
        const float rIn = major30 ? (r - 22.0f) : (med10 ? (r - 16.0f) : (r - 11.0f));
        add2DLine(cx + d.x * rIn, cy + d.y * rIn, cx + d.x * (r - 6.0f), cy + d.y * (r - 6.0f),
                  major30 ? 2.4f : 1.3f, glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));

        if (major30) {
            const char* label = nullptr;
            char numBuf[8];
            if (deg == 0) label = "N";
            else if (deg == 90) label = "E";
            else if (deg == 180) label = "S";
            else if (deg == 270) label = "W";
            else {
                std::snprintf(numBuf, sizeof(numBuf), "%02d", deg / 10);
                label = numBuf;
            }
            const glm::vec4 tCol = (deg == 0)
                ? glm::vec4(1.0f, 0.45f, 0.22f, 1.0f)
                : ((deg % 90 == 0) ? glm::vec4(0.45f, 0.90f, 1.0f, 1.0f) : glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));
            const glm::vec2 tp{ cx + d.x * (r - 35.0f), cy + d.y * (r - 35.0f) };
            add2DTextCentered(label, tp.x, tp.y - 7.0f, (deg % 90 == 0) ? 0.78f : 0.62f, tCol);
        }
    }

    // Selected Autopilot Heading Bug Notch + Active GPS Bearing Pointer on outer HSI ring
    if (tel.gpsTel.hasActiveWaypoint) {
        const float gpsRelDeg = tel.gpsTel.bearingDeg - tel.headingDeg;
        const glm::vec2 gd = cwDir(gpsRelDeg);
        const glm::vec2 gp{ -gd.y, gd.x };
        add2DLine(cx + gd.x * (r - 28.0f), cy + gd.y * (r - 28.0f),
                  cx + gd.x * (r - 15.0f), cy + gd.y * (r - 15.0f), 2.4f, glm::vec4(0.28f, 0.94f, 1.0f, 0.95f));
        add2DTri(glm::vec2(cx, cy) + gd * (r - 11.0f),
                 glm::vec2(cx, cy) + gd * (r - 19.0f) - gp * 4.5f,
                 glm::vec2(cx, cy) + gd * (r - 19.0f) + gp * 4.5f, glm::vec4(0.28f, 0.94f, 1.0f, 0.95f));
    }
    {
        const float bugRelDeg = tel.apState.targetHeadingDeg - tel.headingDeg;
        const glm::vec2 bd = cwDir(bugRelDeg);
        const glm::vec2 bp{ -bd.y, bd.x };
        const glm::vec4 bugCol = (tel.apState.master && tel.apState.lateral == ApLateralMode::HeadingHold)
            ? glm::vec4(0.32f, 0.98f, 0.56f, 1.0f)
            : glm::vec4(0.96f, 0.36f, 0.92f, 0.95f);
        const glm::vec2 bIn  = glm::vec2(cx, cy) + bd * (r - 19.0f);
        const glm::vec2 bOut = glm::vec2(cx, cy) + bd * (r - 4.0f);
        add2DTri(bIn, bOut - bp * 6.5f, bOut + bp * 6.5f, bugCol);
    }

    // Fixed orange top lubber triangle & center jet icon
    const glm::vec4 org(1.00f, 0.58f, 0.08f, 1.0f);
    add2DTri({ cx, cy - r + 15.0f }, { cx - 6.0f, cy - r + 3.0f }, { cx + 6.0f, cy - r + 3.0f }, org);
    add2DLine(cx, cy - 18.0f, cx, cy + 16.0f, 2.4f, org);
    add2DLine(cx - 14.0f, cy - 3.0f, cx + 14.0f, cy - 3.0f, 2.4f, org);
    add2DLine(cx - 7.0f, cy + 11.0f, cx + 7.0f, cy + 11.0f, 2.0f, org);

    // Digital HDG box at bottom of dial
    const int hdgInt = ((static_cast<int>(std::round(tel.headingDeg)) % 360) + 360) % 360;
    add2DRect(cx - 28.0f, cy + 20.0f, 56.0f, 20.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx - 28.0f, cy + 20.0f, 56.0f, 20.0f, 1.5f, glm::vec4(0.45f, 0.88f, 1.0f, 1.0f));
    char hBuf[12];
    std::snprintf(hBuf, sizeof(hBuf), "%03d", hdgInt);
    add2DTextCentered(hBuf, cx, cy + 21.0f, 0.78f, glm::vec4(0.45f, 0.88f, 1.0f, 1.0f));
}

void Cockpit::drawVerticalSpeedIndicator(float cx, float cy, float r, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    add2DCircle(cx, cy, r, glm::vec4(0.05f, 0.06f, 0.08f, 1.0f), 40);
    add2DCircleOutline(cx, cy, r - 2.0f, 2.5f, glm::vec4(0.32f, 0.36f, 0.42f, 1.0f), 40);

    // Standard VSI: 0 at 9 o'clock (270 deg CW). Climb (+FPM) sweeps CW upward; Descent (-FPM) CCW downward.
    const auto fpmToCwDeg = [](float fpm) -> float {
        const float clamped = std::clamp(fpm, -12000.0f, 12000.0f);
        const float a = std::abs(clamped);
        float offset = 0.0f;
        if (a <= 2000.0f) {
            offset = (a / 2000.0f) * 90.0f; // High precision +-2000 FPM = 90 deg
        } else {
            offset = 90.0f + ((a - 2000.0f) / 10000.0f) * 72.0f; // +-2000..+-12000 FPM -> 90..162 deg
        }
        return (clamped >= 0.0f) ? (270.0f + offset) : (270.0f - offset);
    };

    for (float fpm : { -12000.0f, -6000.0f, -2000.0f, -1000.0f, 0.0f, 1000.0f, 2000.0f, 6000.0f, 12000.0f }) {
        const glm::vec2 d = cwDir(fpmToCwDeg(fpm));
        add2DLine(cx + d.x * (r - 20.0f), cy + d.y * (r - 20.0f),
                  cx + d.x * (r - 5.0f),  cy + d.y * (r - 5.0f),
                  2.4f, glm::vec4(0.95f, 0.97f, 1.0f, 1.0f));
        char b[8];
        if (fpm == 0.0f) std::snprintf(b, sizeof(b), "0");
        else             std::snprintf(b, sizeof(b), "%.0f", std::abs(fpm) / 1000.0f);
        const glm::vec2 tp{ cx + d.x * (r - 32.0f), cy + d.y * (r - 32.0f) };
        add2DTextCentered(b, tp.x, tp.y - 7.0f, 0.62f, glm::vec4(0.92f, 0.96f, 1.0f, 1.0f));
    }

    add2DText("UP", cx - 18.0f, cy - 42.0f, 0.56f, glm::vec4(0.32f, 0.96f, 0.58f, 1.0f));
    add2DText("DN", cx - 18.0f, cy + 28.0f, 0.56f, glm::vec4(1.0f, 0.72f, 0.22f, 1.0f));
    add2DTextCentered("VS FPM", cx, cy - 16.0f, 0.50f, glm::vec4(0.68f, 0.80f, 0.92f, 1.0f));

    // AP Vertical Speed Bug Marker when VS mode or armed
    {
        const glm::vec2 vd = cwDir(fpmToCwDeg(tel.apState.targetVsFpm));
        const glm::vec2 vp{ -vd.y, vd.x };
        const glm::vec4 vsCol = (tel.apState.master && tel.apState.vertical == ApVerticalMode::VerticalSpeed)
            ? glm::vec4(0.32f, 0.98f, 0.56f, 1.0f)
            : glm::vec4(0.96f, 0.36f, 0.92f, 0.90f);
        add2DTri(glm::vec2(cx, cy) + vd * (r - 16.0f),
                 glm::vec2(cx, cy) + vd * (r - 3.5f) - vp * 4.8f,
                 glm::vec2(cx, cy) + vd * (r - 3.5f) + vp * 4.8f, vsCol);
    }

    // Exact conversion: 1 m/s = 196.85 FPM
    const float vsFpm = tel.verticalSpeedMps * 196.85f;
    const glm::vec4 digCol = warn.highSinkRate
        ? glm::vec4(1.0f, 0.30f, 0.25f, 1.0f)
        : glm::vec4(0.32f, 0.98f, 0.60f, 1.0f);

    const glm::vec2 nd = cwDir(fpmToCwDeg(vsFpm));
    const glm::vec2 np{ -nd.y, nd.x };
    add2DTri({ cx + nd.x * (r - 12.0f), cy + nd.y * (r - 12.0f) },
             { cx - nd.x * 16.0f + np.x * 3.8f, cy - nd.y * 16.0f + np.y * 3.8f },
             { cx - nd.x * 16.0f - np.x * 3.8f, cy - nd.y * 16.0f - np.y * 3.8f },
             glm::vec4(0.98f, 0.99f, 1.0f, 1.0f));
    add2DCircle(cx, cy, 7.5f, glm::vec4(0.22f, 0.25f, 0.30f, 1.0f), 16);

    add2DRect(cx + 10.0f, cy - 10.0f, 68.0f, 20.0f, glm::vec4(0.02f, 0.04f, 0.06f, 1.0f));
    add2DRectOutline(cx + 10.0f, cy - 10.0f, 68.0f, 20.0f, 1.4f, digCol);
    char vsBuf[16];
    std::snprintf(vsBuf, sizeof(vsBuf), "%+5.0f", vsFpm);
    add2DTextCentered(vsBuf, cx + 44.0f, cy - 8.0f, 0.64f, digCol);
}

void Cockpit::drawMfdHeaderTabs(float x, float y, float w, int activePage, const char* rightTag, const glm::vec4& rightCol) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);
    static const char* kMfdTabs[4] = { "ENG/FUEL", "GPS MAP", "AP/ILS", "EXT LTS" };
    const float tabW = 70.0f;
    for (int t = 0; t < 4; ++t) {
        const float tx = x + 10.0f + static_cast<float>(t) * (tabW + 5.0f);
        const bool sel = (activePage == t);
        add2DRect(tx, y + 7.0f, tabW, 20.0f, sel ? glm::vec4(0.10f, 0.34f, 0.46f, 0.95f) : glm::vec4(0.06f, 0.10f, 0.14f, 0.85f));
        add2DRectOutline(tx, y + 7.0f, tabW, 20.0f, sel ? 1.5f : 1.0f, sel ? cCyan : cDim);
        add2DTextCentered(kMfdTabs[t], tx + tabW * 0.5f, y + 10.0f, 0.46f, sel ? cCyan : cDim);
    }
    if (rightTag && rightTag[0] != '\0') {
        add2DText(rightTag, x + w - 62.0f, y + 11.0f, 0.46f, rightCol);
    }
    add2DLine(x + 12.0f, y + 32.0f, x + w - 12.0f, y + 32.0f, 1.5f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
}

void Cockpit::drawEngineAndSystemsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cRed(1.00f, 0.26f, 0.24f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);

    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.05f, 0.07f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));

    char dimBuf[24];
    if (tel.backlightAuto) {
        std::snprintf(dimBuf, sizeof(dimBuf), "DIM AUTO");
    } else {
        std::snprintf(dimBuf, sizeof(dimBuf), "DIM %2.0f%%", tel.panelBacklight * 100.0f);
    }
    drawMfdHeaderTabs(x, y, w, tel.mfdPage, dimBuf, cDim);

    char buf[64];
    // 1. Twin-Engine L/R Spool, EGT & Combined Thrust Readout
    const float thrPct = std::clamp(tel.throttle * 100.0f, 0.0f, 100.0f);
    const float pwrPct = std::clamp(tel.enginePower * 100.0f, 0.0f, 100.0f);
    const float colW = (w - 40.0f) * 0.5f;
    for (size_t e = 0; e < 2u; ++e) {
        const float ex = x + 14.0f + static_cast<float>(e) * (colW + 12.0f);
        const EngineLifecycleState st = tel.engineStates[e];
        glm::vec4 stCol = cGreen;
        if (st == EngineLifecycleState::Failed) stCol = cRed;
        else if (st == EngineLifecycleState::Off || st == EngineLifecycleState::Shutdown) stCol = cAmber;
        else if (st == EngineLifecycleState::Starting) stCol = cCyan;

        std::snprintf(buf, sizeof(buf), "ENG%d %s", static_cast<int>(e + 1), Aircraft::getEngineStateName(st));
        add2DText(buf, ex, y + 40.0f, 0.60f, stCol);

        const float n1Pct = std::clamp(tel.engineSpool[e] * 100.0f, 0.0f, 100.0f);
        add2DRect(ex, y + 60.0f, colW, 13.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
        add2DRectOutline(ex, y + 60.0f, colW, 13.0f, 1.2f, cDim);
        if (n1Pct > 0.5f) {
            add2DRect(ex + 2.0f, y + 62.0f, (colW - 4.0f) * (n1Pct / 100.0f), 9.0f, stCol);
        }
        std::snprintf(buf, sizeof(buf), "N1:%3.0f%% EGT:%3.0fC", n1Pct, tel.engineEgtC[e]);
        add2DText(buf, ex, y + 77.0f, 0.48f, cCyan);
    }

    const glm::vec4 pwrCol = warn.engineOut
        ? cRed
        : (warn.engineDamage ? cAmber : cGreen);
    std::snprintf(buf, sizeof(buf), "THR:%3.0f%%  TOTAL PWR:%3.0f%%  [%s]", thrPct, pwrPct, DamageSystem::getEngineLabel(tel.engineStatus));
    add2DText(buf, x + 14.0f, y + 98.0f, 0.54f, pwrCol);

    add2DLine(x + 12.0f, y + 120.0f, x + w - 12.0f, y + 120.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 2. Jet-A1 Fuel Management & Flow Gauge
    const float fuelPct = std::clamp(tel.fuelPercent, 0.0f, 100.0f);
    const glm::vec4 fuelCol = (tel.fuelEmpty || tel.lowFuelWarning)
        ? cRed
        : ((fuelPct < 26.0f) ? cAmber : cGreen);
    std::snprintf(buf, sizeof(buf), "FUEL %4.0f/%4.0f KG (%3.0f%%)", tel.fuelKg, tel.maxFuelKg, fuelPct);
    add2DText(buf, x + 14.0f, y + 128.0f, 0.60f, fuelCol);

    add2DRect(x + 14.0f, y + 148.0f, w - 28.0f, 13.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
    add2DRectOutline(x + 14.0f, y + 148.0f, w - 28.0f, 13.0f, 1.2f, cDim);
    if (fuelPct > 0.4f) {
        add2DRect(x + 16.0f, y + 150.0f, (w - 32.0f) * (fuelPct / 100.0f), 9.0f, fuelCol);
    }

    if (tel.fuelFlowKgPerHr > 5.0f) {
        const float hrsRem = tel.fuelKg / tel.fuelFlowKgPerHr;
        const int minsRem = static_cast<int>(std::min(999.0f, hrsRem * 60.0f));
        std::snprintf(buf, sizeof(buf), "FF:%4.0f KG/HR  END:%02dh%02dm",
                      tel.fuelFlowKgPerHr, minsRem / 60, minsRem % 60);
    } else {
        std::snprintf(buf, sizeof(buf), "FF:   0 KG/HR  %s",
                      tel.fuelEmpty ? "TANKS EMPTY" : (tel.canRefuelHere ? "[F8] REFUEL READY" : "ENGINES CUTOFF"));
    }
    add2DText(buf, x + 14.0f, y + 165.0f, 0.52f, tel.canRefuelHere ? cCyan : (tel.fuelEmpty ? cRed : cDim));
    if (tel.canRefuelHere && tel.fuelFlowKgPerHr > 5.0f && fuelPct < 99.5f) {
        add2DText("[F8] REFUEL", x + w - 102.0f, y + 165.0f, 0.52f, cCyan);
    }

    add2DLine(x + 12.0f, y + 186.0f, x + w - 12.0f, y + 186.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 3. Airframe Structural Health & Damage State
    const float hpPct = std::clamp(tel.healthPercent, 0.0f, 100.0f);
    const glm::vec4 hpCol = (hpPct < 35.0f) ? cRed : ((hpPct < 70.0f) ? cAmber : cGreen);
    std::snprintf(buf, sizeof(buf), "AIRFRAME  %3.0f%% [%s]", hpPct, DamageSystem::getSeverityLabel(tel.damageSeverity));
    add2DText(buf, x + 14.0f, y + 194.0f, 0.62f, hpCol);
    add2DRect(x + 14.0f, y + 214.0f, w - 28.0f, 12.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
    add2DRectOutline(x + 14.0f, y + 214.0f, w - 28.0f, 12.0f, 1.2f, cDim);
    if (hpPct > 0.5f) {
        add2DRect(x + 16.0f, y + 216.0f, (w - 32.0f) * (hpPct / 100.0f), 8.0f, hpCol);
    }

    add2DLine(x + 12.0f, y + 236.0f, x + w - 12.0f, y + 236.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 4. Flaps 4-Notch Step Gauge (0 / 10 / 20 / 30 deg)
    static const char* kFlapTags[4] = { "RET", "T/O", "APP", "LDG" };
    const char* tag = kFlapTags[std::clamp(tel.flapNotch, 0, 3)];
    const glm::vec4 flapCol = tel.flapOverspeedBlocked ? cRed : ((tel.flapNotch > 0) ? cCyan : cGreen);
    if (tel.flapOverspeedBlocked) {
        std::snprintf(buf, sizeof(buf), "FLAPS %2.0f DEG [VFE BLK]", tel.flapAngleDeg);
    } else {
        std::snprintf(buf, sizeof(buf), "FLAPS %2.0f DEG [%s]", tel.flapAngleDeg, tag);
    }
    add2DText(buf, x + 14.0f, y + 244.0f, 0.62f, flapCol);

    const float flapBarW = w - 28.0f;
    const float flapFrac = std::clamp(tel.flapAngleDeg / 30.0f, 0.0f, 1.0f);
    add2DRect(x + 14.0f, y + 266.0f, flapBarW, 12.0f, glm::vec4(0.06f, 0.09f, 0.12f, 1.0f));
    add2DRectOutline(x + 14.0f, y + 266.0f, flapBarW, 12.0f, 1.2f, cDim);
    if (flapFrac > 0.01f) {
        add2DRect(x + 16.0f, y + 268.0f, (flapBarW - 4.0f) * flapFrac, 8.0f, flapCol);
    }
    for (int n = 0; n <= 3; ++n) {
        const float tx = x + 16.0f + (flapBarW - 4.0f) * (static_cast<float>(n) / 3.0f);
        add2DLine(tx, y + 264.0f, tx, y + 282.0f, (n == tel.flapNotch) ? 2.5f : 1.2f,
                  (n == tel.flapNotch) ? cCyan : cDim);
    }

    add2DLine(x + 12.0f, y + 292.0f, x + w - 12.0f, y + 292.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));

    // 5. Landing Gear 3-Green Indicator Lights + Status Text
    const char* gText = "GEAR DOWN & LOCKED";
    glm::vec4 gCol = cGreen;
    glm::vec4 lightCol = cGreen;
    if (tel.gearStatus == GearStatus::Collapsed) {
        gText = "GEAR COLLAPSED";
        gCol = cRed;
        lightCol = cRed;
    } else if (tel.gearStatus == GearStatus::Damaged) {
        gText = "GEAR DAMAGED";
        gCol = cAmber;
        lightCol = cAmber;
    } else if (tel.gearDeployState == GearDeploymentState::Moving) {
        gText = "GEAR IN TRANSIT";
        gCol = cAmber;
        lightCol = cAmber;
    } else if (tel.gearDeployState == GearDeploymentState::Up) {
        gText = "GEAR UP (RETRACTED)";
        gCol = warn.gearUp ? cRed : cDim;
        lightCol = warn.gearUp ? glm::vec4(0.85f, 0.16f, 0.14f, 1.0f) : glm::vec4(0.14f, 0.18f, 0.20f, 1.0f);
    }
    add2DText(gText, x + 14.0f, y + 302.0f, 0.64f, gCol);

    const float gy = y + 362.0f;
    const std::array<const char*, 3> gearNames{ "NOSE", "L MAIN", "R MAIN" };
    const std::array<float, 3> gearCx{ x + w * 0.5f, x + w * 0.24f, x + w * 0.76f };
    for (size_t gi = 0; gi < 3; ++gi) {
        const float px = gearCx[gi];
        const float py = (gi == 0) ? (gy - 16.0f) : (gy + 12.0f);
        add2DCircle(px, py, 14.0f, lightCol, 20);
        add2DCircleOutline(px, py, 14.0f, 2.0f, gCol, 20);
        add2DTextCentered(gearNames[gi], px, py - 6.0f, 0.44f, glm::vec4(0.03f, 0.04f, 0.05f, 1.0f));
    }
    const char* brkTxt = tel.parkingBrake ? "PRK BRK: SET" : (tel.brakePressure01 > 0.05f ? "BRK ACTIVE" : (tel.groundStopped ? "STOPPED" : "BRK REL"));
    const glm::vec4 brkCol = tel.parkingBrake ? cAmber : (tel.brakePressure01 > 0.05f ? cCyan : cDim);
    add2DText(brkTxt, x + 14.0f, y + 394.0f, 0.48f, brkCol);
    char ltSummary[48];
    std::snprintf(ltSummary, sizeof(ltSummary), "LTS:%c%c%c%c%c%c",
                  tel.extLights.landingLights ? 'L' : '-',
                  tel.extLights.taxiLights    ? 'T' : '-',
                  tel.extLights.parkingLights ? 'P' : '-',
                  tel.extLights.navLights     ? 'N' : '-',
                  tel.extLights.strobeLights  ? 'S' : '-',
                  tel.extLights.beaconLight   ? 'B' : '-');
    add2DText(ltSummary, x + w - 118.0f, y + 394.0f, 0.48f, cCyan);
}

void Cockpit::drawAutopilotAndIlsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cRed(1.00f, 0.26f, 0.24f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);

    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.05f, 0.07f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));

    drawMfdHeaderTabs(x, y, w, tel.mfdPage, "[TAB]", cDim);

    const AutopilotState& ap = tel.apState;
    const glm::vec4 apCol = ap.master ? cGreen : (ap.disconnectedBannerActive ? cRed : cAmber);
    add2DRect(x + 14.0f, y + 40.0f, w - 28.0f, 28.0f, ap.master ? glm::vec4(0.06f, 0.20f, 0.12f, 0.95f) : glm::vec4(0.08f, 0.10f, 0.14f, 0.90f));
    add2DRectOutline(x + 14.0f, y + 40.0f, w - 28.0f, 28.0f, 1.6f, apCol);
    char buf[80];
    if (ap.master) {
        std::snprintf(buf, sizeof(buf), "AUTOPILOT: ENGAGED  [%s / %s]",
                      Autopilot::getLateralModeName(ap.lateral),
                      Autopilot::getVerticalModeName(ap.vertical));
    } else if (ap.disconnectedBannerActive && !ap.disconnectReason.empty()) {
        std::snprintf(buf, sizeof(buf), "%.32s", ap.disconnectReason.c_str());
    } else {
        std::snprintf(buf, sizeof(buf), "AUTOPILOT: STANDBY  [PRESS U]");
    }
    add2DTextCentered(buf, x + w * 0.5f, y + 46.0f, 0.60f, apCol);

    // Active Flight Director Mode Tiles
    struct ModePill { const char* name; bool active; };
    const std::array<ModePill, 6> pills{{
        { "HDG [Y]",  ap.master && ap.lateral == ApLateralMode::HeadingHold },
        { "ALT [J]",  ap.master && ap.vertical == ApVerticalMode::AltitudeHold },
        { "VS [;]",   ap.master && ap.vertical == ApVerticalMode::VerticalSpeed },
        { "SPD [F4]", ap.master && ap.speedHold },
        { "NAV [X]",  ap.master && ap.lateral == ApLateralMode::NavGps },
        { "APR [F3]", ap.master && ap.lateral == ApLateralMode::ApproachIls }
    }};
    const float pillW = (w - 44.0f) / 3.0f;
    for (size_t p = 0; p < pills.size(); ++p) {
        const float px = x + 14.0f + static_cast<float>(p % 3) * (pillW + 8.0f);
        const float py = y + 76.0f + static_cast<float>(p / 3) * 28.0f;
        const bool act = pills[p].active;
        add2DRect(px, py, pillW, 22.0f, act ? glm::vec4(0.08f, 0.28f, 0.16f, 0.95f) : glm::vec4(0.05f, 0.08f, 0.11f, 0.85f));
        add2DRectOutline(px, py, pillW, 22.0f, act ? 1.5f : 1.0f, act ? cGreen : cDim);
        add2DTextCentered(pills[p].name, px + pillW * 0.5f, py + 4.0f, 0.54f, act ? cGreen : cDim);
    }

    add2DLine(x + 12.0f, y + 138.0f, x + w - 12.0f, y + 138.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
    add2DText("TARGET BUGS  ([F7] SEL  [-/+] ADJUST)", x + 14.0f, y + 146.0f, 0.52f, cCyan);

    struct BugRow { ApBugSelect id; const char* lbl; std::string val; };
    const int hdgI = ((static_cast<int>(std::round(ap.targetHeadingDeg)) % 360) + 360) % 360;
    char vH[24], vA[24], vV[24], vS[24];
    std::snprintf(vH, sizeof(vH), "%03d DEG", hdgI);
    std::snprintf(vA, sizeof(vA), "%.0f FT", ap.targetAltitudeFt);
    std::snprintf(vV, sizeof(vV), "%+.0f FPM", ap.targetVsFpm);
    std::snprintf(vS, sizeof(vS), "%.0f KTS", ap.targetSpeedKts);
    const std::array<BugRow, 4> rows{{
        { ApBugSelect::Heading,       "HEADING BUG",   vH },
        { ApBugSelect::Altitude,      "ALTITUDE BUG",  vA },
        { ApBugSelect::VerticalSpeed, "VERT SPD BUG",  vV },
        { ApBugSelect::Speed,         "AIRSPEED BUG",  vS }
    }};
    for (size_t r = 0; r < rows.size(); ++r) {
        const float ry = y + 168.0f + static_cast<float>(r) * 28.0f;
        const bool sel = (ap.selectedBug == rows[r].id);
        add2DRect(x + 14.0f, ry, w - 28.0f, 22.0f, sel ? glm::vec4(0.08f, 0.24f, 0.34f, 0.90f) : glm::vec4(0.05f, 0.08f, 0.11f, 0.70f));
        add2DRectOutline(x + 14.0f, ry, w - 28.0f, 22.0f, sel ? 1.5f : 1.0f, sel ? cCyan : glm::vec4(0.20f, 0.32f, 0.40f, 0.65f));
        add2DText(sel ? "> " : "  ", x + 18.0f, ry + 4.0f, 0.54f, cCyan);
        add2DText(rows[r].lbl, x + 36.0f, ry + 4.0f, 0.54f, sel ? cCyan : cGreen);
        add2DText(rows[r].val, x + w - 118.0f, ry + 4.0f, 0.56f, sel ? cCyan : cGreen);
    }

    add2DLine(x + 12.0f, y + 280.0f, x + w - 12.0f, y + 280.0f, 1.4f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
    const IlsTelemetry& ils = tel.ilsTel;
    std::snprintf(buf, sizeof(buf), "ILS %s RW%s  CRS:%03.0f  [%s]",
                  ils.airportCode.c_str(), ils.runwayDesignator.c_str(), ils.courseDeg,
                  IlsSystem::getPresetLabel(ils.selectedPreset));
    add2DText(buf, x + 14.0f, y + 286.0f, 0.50f, cCyan);

    const glm::vec4 ilsCol = ils.signalLostWarning
        ? cRed
        : ((ils.locCaptured && ils.gsCaptured) ? cGreen : (ils.hasSignal ? glm::vec4(0.96f, 0.40f, 0.92f, 1.0f) : cDim));
    std::snprintf(buf, sizeof(buf), "STAT: %s   THR: %.0f M",
                  ils.statusLabel.c_str(), std::max(0.0f, ils.distToThresholdM));
    add2DText(buf, x + 14.0f, y + 305.0f, 0.50f, ilsCol);

    if (ils.hasSignal) {
        const char clSide = (ils.centerlineErrorM >= 0.0f) ? 'R' : 'L';
        const char gsSide = (ils.glideHeightErrorM >= 0.0f) ? '+' : '-';
        std::snprintf(buf, sizeof(buf), "LOC %c%.1fM (%+.1fD)  |  GS %c%.1fM (%+.1fD)",
                      clSide, std::abs(ils.centerlineErrorM), ils.locDevDots,
                      gsSide, std::abs(ils.glideHeightErrorM), ils.gsDevDots);
        add2DText(buf, x + 14.0f, y + 324.0f, 0.46f, cCyan);

        // Horizontal LOC indicator bar inside MFD
        const float barX = x + 16.0f, barW = w - 32.0f, barY = y + 344.0f;
        add2DRect(barX, barY, barW, 12.0f, glm::vec4(0.05f, 0.08f, 0.12f, 1.0f));
        add2DRectOutline(barX, barY, barW, 12.0f, 1.0f, cDim);
        const float midX = barX + barW * 0.5f;
        add2DLine(midX, barY, midX, barY + 12.0f, 1.5f, cDim);
        const float needleX = midX + std::clamp(ils.locDevDots / 2.5f, -1.0f, 1.0f) * (barW * 0.46f);
        add2DRect(needleX - 4.0f, barY + 1.0f, 8.0f, 10.0f, ils.locCaptured ? cGreen : glm::vec4(0.96f, 0.40f, 0.92f, 1.0f));
    } else {
        add2DText("[F11] CYCLE RUNWAY  |  [F3] ARM APR APPROACH", x + 14.0f, y + 328.0f, 0.46f, cDim);
    }
    add2DText("STICK INPUT OR CRITICAL DMG DISENGAGES AP", x + 14.0f, y + 366.0f, 0.44f, cDim);
}

void Cockpit::drawGpsMovingMapMFD(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cMag(0.96f, 0.36f, 0.92f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);
    const glm::vec4 cBg(0.03f, 0.05f, 0.07f, 1.0f);

    // Map viewport strictly kept open over (660..1004, 42..294) so procedural raster shines through
    const float mx0 = 660.0f, my0 = 42.0f, mw = 344.0f, mh = 252.0f;
    const float mx1 = mx0 + mw, my1 = my0 + mh;
    add2DRect(x, y, w, my0 - y, cBg);                       // Top bezel/header slab
    add2DRect(x, my1, w, (y + h) - my1, cBg);               // Bottom telemetry card slab
    add2DRect(x, my0, mx0 - x, mh, cBg);                    // Left margin slab
    add2DRect(mx1, my0, (x + w) - mx1, mh, cBg);            // Right margin slab
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));

    // Top MFD Page Tabs
    drawMfdHeaderTabs(x, y, w, tel.mfdPage, "GPS", cCyan);
    char rngBuf[24];
    std::snprintf(rngBuf, sizeof(rngBuf), "%s %1.1fK", tel.gpsTel.trackUp ? "TRK" : "N-UP",
                  tel.gpsTel.mapRangeMeters * 0.001f);
    add2DText(rngBuf, x + w - 82.0f, y + 11.0f, 0.48f, cCyan);
    add2DRectOutline(mx0, my0, mw, mh, 1.5f, glm::vec4(0.24f, 0.64f, 0.80f, 0.95f));

    const float mapCx = mx0 + mw * 0.5f;
    const float mapCy = my0 + mh * 0.5f;
    const float halfMinPx = std::min(mw, mh) * 0.5f;
    const float rangeM = std::max(500.0f, tel.gpsTel.mapRangeMeters);
    const float hdgRad = tel.gpsTel.trackUp ? glm::radians(tel.headingDeg) : 0.0f;
    const float cosH = std::cos(hdgRad);
    const float sinH = std::sin(hdgRad);

    auto worldToMap = [&](double wx, double wz, bool& outInside) -> glm::vec2 {
        const float offE = static_cast<float>(wx - tel.aircraftWorldX);
        const float offN = static_cast<float>(tel.aircraftWorldZ - wz); // -Z is North
        // Rotate clockwise from world (East, North) into Track-Up/North-Up map frame
        const float screenRight = ( offE * cosH - offN * sinH) / rangeM;
        const float screenUp    = ( offE * sinH + offN * cosH) / rangeM;
        const float sx = mapCx + screenRight * (mw * 0.5f);
        const float sy = mapCy - screenUp * (mh * 0.5f);
        outInside = (sx >= mx0 + 8.0f && sx <= mx1 - 8.0f && sy >= my0 + 8.0f && sy <= my1 - 8.0f);
        return { sx, sy };
    };

    // Range rings & North marker
    add2DCircleOutline(mapCx, mapCy, halfMinPx * 0.50f, 1.0f, glm::vec4(0.45f, 0.88f, 1.0f, 0.35f), 28);
    add2DCircleOutline(mapCx, mapCy, halfMinPx * 0.96f, 1.2f, glm::vec4(0.45f, 0.88f, 1.0f, 0.45f), 32);
    {
        const float northUpAngleRad = -hdgRad;
        const glm::vec2 nDir{ std::sin(northUpAngleRad), -std::cos(northUpAngleRad) };
        const glm::vec2 nPt = glm::vec2(mapCx, mapCy) + nDir * (halfMinPx * 0.88f);
        add2DTextCentered("N", nPt.x, nPt.y - 6.0f, 0.52f, glm::vec4(1.0f, 0.48f, 0.24f, 0.95f));
    }

    // Flight Plan Magenta Route Legs & Waypoint Icons
    if (tel.gpsWaypoints && !tel.gpsWaypoints->empty()) {
        const auto& wps = *tel.gpsWaypoints;
        for (size_t i = 0; i + 1 < wps.size(); ++i) {
            bool inA = false, inB = false;
            const glm::vec2 pA = worldToMap(wps[i].worldX, wps[i].worldZ, inA);
            const glm::vec2 pB = worldToMap(wps[i + 1].worldX, wps[i + 1].worldZ, inB);
            // Clip coarse segment inside viewport before submitting line
            const bool activeLeg = tel.gpsTel.hasActiveWaypoint && (i + 1 == tel.gpsTel.activeIndex);
            const glm::vec2 cA = glm::clamp(pA, glm::vec2(mx0 + 2.0f, my0 + 2.0f), glm::vec2(mx1 - 2.0f, my1 - 2.0f));
            const glm::vec2 cB = glm::clamp(pB, glm::vec2(mx0 + 2.0f, my0 + 2.0f), glm::vec2(mx1 - 2.0f, my1 - 2.0f));
            if (glm::length(cB - cA) > 2.0f && (inA || inB)) {
                add2DLine(cA.x, cA.y, cB.x, cB.y, activeLeg ? 2.4f : 1.5f,
                          activeLeg ? cMag : glm::vec4(0.86f, 0.34f, 0.78f, 0.68f));
            }
        }
        // Direct-to course line from ownship to active waypoint
        if (tel.gpsTel.hasActiveWaypoint && tel.gpsTel.activeIndex < wps.size()) {
            const NavWaypoint& aw = wps[tel.gpsTel.activeIndex];
            bool inA = false;
            const glm::vec2 pAct = worldToMap(aw.worldX, aw.worldZ, inA);
            const glm::vec2 clampedAct = glm::clamp(pAct, glm::vec2(mx0 + 3.0f, my0 + 3.0f), glm::vec2(mx1 - 3.0f, my1 - 3.0f));
            add2DLine(mapCx, mapCy, clampedAct.x, clampedAct.y, 1.8f, cCyan);
        }

        for (size_t i = 0; i < wps.size(); ++i) {
            bool inside = false;
            const glm::vec2 sp = worldToMap(wps[i].worldX, wps[i].worldZ, inside);
            if (!inside) continue;
            const bool isAct = tel.gpsTel.hasActiveWaypoint && (i == tel.gpsTel.activeIndex);
            const glm::vec4 wc = isAct ? cCyan : ((wps[i].kind == WaypointKind::Airport || wps[i].kind == WaypointKind::Runway) ? cGreen : cMag);
            const float dR = isAct ? 6.0f : 4.5f;
            add2DTri({ sp.x, sp.y - dR }, { sp.x + dR, sp.y }, { sp.x, sp.y + dR }, wc);
            add2DTri({ sp.x, sp.y - dR }, { sp.x, sp.y + dR }, { sp.x - dR, sp.y }, wc);
            add2DText(wps[i].id, sp.x + 8.0f, sp.y - 6.0f, 0.44f, wc);
        }
    }

    // Center Ownship Aircraft Marker (pointing along track/heading)
    const float noseAngleRad = tel.gpsTel.trackUp ? 0.0f : glm::radians(tel.headingDeg);
    const glm::vec2 fDir{ std::sin(noseAngleRad), -std::cos(noseAngleRad) };
    const glm::vec2 rDir{ -fDir.y, fDir.x };
    const glm::vec2 acPt(mapCx, mapCy);
    add2DTri(acPt + fDir * 11.0f, acPt - fDir * 6.0f - rDir * 8.0f, acPt - fDir * 6.0f + rDir * 8.0f, cAmber);

    // Bottom Navigation Telemetry Readouts
    char buf[80];
    const int brgI = ((static_cast<int>(std::round(tel.gpsTel.bearingDeg)) % 360) + 360) % 360;
    const float xtkAbsNm = std::abs(tel.gpsTel.crossTrackErrorKm) / 1.852f;
    const char xtkSide = (tel.gpsTel.crossTrackErrorKm >= 0.0f) ? 'R' : 'L';
    std::snprintf(buf, sizeof(buf), "ACTV: %s  (%s)", tel.gpsTel.activeId.c_str(), tel.gpsTel.activeName.c_str());
    add2DText(buf, x + 14.0f, my1 + 6.0f, 0.56f, cCyan);

    std::snprintf(buf, sizeof(buf), "DIST %5.2f NM   BRG %03d   XTK %c%4.2f NM",
                  tel.gpsTel.distanceNm, brgI, xtkSide, xtkAbsNm);
    add2DText(buf, x + 14.0f, my1 + 26.0f, 0.52f, cGreen);

    std::snprintf(buf, sizeof(buf), "GS %3.0f KTS   ETE %02d:%02d   NEXT %s",
                  tel.gpsTel.groundSpeedKts,
                  tel.gpsTel.eteSeconds / 60, tel.gpsTel.eteSeconds % 60,
                  tel.gpsTel.nextId.c_str());
    add2DText(buf, x + 14.0f, my1 + 46.0f, 0.52f, cCyan);

    add2DText("[B] NXT WPT  [F5] TRK/N  [F10] ZOOM  [X] NAV", x + 14.0f, my1 + 68.0f, 0.46f, cDim);
    add2DText("[F9] ADD WPT AHEAD   [BKSP] REMOVE CUSTOM", x + 14.0f, my1 + 86.0f, 0.44f, cDim);
}

void Cockpit::drawExteriorLightsMFD(float x, float y, float w, float h, const CockpitTelemetry& tel) {
    const glm::vec4 cCyan(0.45f, 0.88f, 1.0f, 1.0f);
    const glm::vec4 cGreen(0.30f, 0.96f, 0.54f, 1.0f);
    const glm::vec4 cAmber(1.00f, 0.72f, 0.16f, 1.0f);
    const glm::vec4 cRed(1.00f, 0.28f, 0.24f, 1.0f);
    const glm::vec4 cDim(0.50f, 0.66f, 0.76f, 0.90f);

    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.05f, 0.07f, 1.0f));
    add2DRectOutline(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f, 2.0f, glm::vec4(0.18f, 0.56f, 0.72f, 0.95f));
    drawMfdHeaderTabs(x, y, w, tel.mfdPage, "[CLICK]", cCyan);

    add2DText("EXTERIOR LIGHTS CONTROL PANEL", x + 14.0f, y + 39.0f, 0.58f, cCyan);

    struct LightRowSpec {
        const char* name;
        const char* detail;
        bool on;
        glm::vec4 onColor;
    };
    const bool taxiGearOk = tel.gearDeployProgress > 0.70f;
    const std::array<LightRowSpec, 6> rows{{
        { "LANDING LIGHTS  [/]",   "DUAL WING BEAM",                 tel.extLights.landingLights, glm::vec4(0.95f, 0.98f, 1.00f, 1.0f) },
        { "TAXI LIGHTS     [']",   taxiGearOk ? "NOSE GEAR BEAM" : "GEAR UP (STOWED)", tel.extLights.taxiLights, taxiGearOk ? cAmber : cRed },
        { "PARKING LIGHTS  [7]",   "STAND FLOOD (NO BRK)",           tel.extLights.parkingLights, cCyan },
        { "NAVIGATION      [~]",   "L:RED  R:GRN  T:WHT",            tel.extLights.navLights,     cGreen },
        { "STROBE LIGHTS   [HM]",  "WINGTIP/TAIL FLASH",             tel.extLights.strobeLights,  glm::vec4(0.95f, 0.98f, 1.00f, 1.0f) },
        { "BEACON          [END]", "UPPER/LOWER RED SWEEP",          tel.extLights.beaconLight,   cRed }
    }};

    for (size_t r = 0; r < rows.size(); ++r) {
        const float ry = y + 60.0f + static_cast<float>(r) * 42.0f;
        const bool isOn = rows[r].on;
        add2DRect(x + 14.0f, ry, w - 28.0f, 34.0f, isOn ? glm::vec4(0.06f, 0.16f, 0.20f, 0.95f) : glm::vec4(0.05f, 0.08f, 0.11f, 0.85f));
        add2DRectOutline(x + 14.0f, ry, w - 28.0f, 34.0f, isOn ? 1.5f : 1.0f, isOn ? rows[r].onColor : cDim);
        add2DText(rows[r].name, x + 22.0f, ry + 4.0f, 0.56f, isOn ? cCyan : cDim);
        add2DText(rows[r].detail, x + 22.0f, ry + 19.0f, 0.44f, isOn ? rows[r].onColor : cDim);

        const float pillX = x + w - 92.0f;
        add2DRect(pillX, ry + 5.0f, 68.0f, 24.0f, isOn ? glm::vec4(0.08f, 0.30f, 0.18f, 0.95f) : glm::vec4(0.10f, 0.12f, 0.15f, 0.95f));
        add2DRectOutline(pillX, ry + 5.0f, 68.0f, 24.0f, 1.4f, isOn ? rows[r].onColor : cDim);
        add2DTextCentered(isOn ? "ON" : "OFF", pillX + 34.0f, ry + 9.0f, 0.60f, isOn ? rows[r].onColor : cDim);
    }

    // Separate Ground Brakes & Parking Brake Card (kept independent from Parking Lights!)
    add2DLine(x + 12.0f, y + 320.0f, x + w - 12.0f, y + 320.0f, 1.5f, glm::vec4(0.18f, 0.48f, 0.64f, 0.85f));
    add2DText("GROUND BRAKES & PARKING BRAKE", x + 14.0f, y + 326.0f, 0.52f, cCyan);
    const float by = y + 346.0f;
    const glm::vec4 pbCol = tel.parkingBrake ? cAmber : cGreen;
    add2DRect(x + 14.0f, by, w - 28.0f, 40.0f, tel.parkingBrake ? glm::vec4(0.24f, 0.14f, 0.04f, 0.95f) : glm::vec4(0.05f, 0.10f, 0.13f, 0.90f));
    add2DRectOutline(x + 14.0f, by, w - 28.0f, 40.0f, 1.5f, pbCol);
    add2DText("PARKING BRAKE [\\]", x + 22.0f, by + 5.0f, 0.54f, pbCol);
    char brkBuf[48];
    std::snprintf(brkBuf, sizeof(brkBuf), "WHEEL BRK [SPC]: %3.0f%%  %s",
                  tel.brakePressure01 * 100.0f,
                  tel.groundStopped ? "[STOPPED]" : "");
    add2DText(brkBuf, x + 22.0f, by + 22.0f, 0.46f, cCyan);
    const float pbPillX = x + w - 106.0f;
    add2DRect(pbPillX, by + 7.0f, 82.0f, 26.0f, tel.parkingBrake ? glm::vec4(0.38f, 0.18f, 0.04f, 0.95f) : glm::vec4(0.06f, 0.18f, 0.12f, 0.95f));
    add2DRectOutline(pbPillX, by + 7.0f, 82.0f, 26.0f, 1.4f, pbCol);
    add2DTextCentered(tel.parkingBrake ? "ENGAGED" : "RELEASED", pbPillX + 41.0f, by + 12.0f, 0.48f, pbCol);
    add2DText("PARKING LIGHTS DO NOT ENGAGE PARKING BRAKE", x + 14.0f, y + 394.0f, 0.44f, cDim);
}

void Cockpit::drawMasterAnnunciators(float x, float y, float w, float h, const CockpitTelemetry& tel, const CockpitWarningState& warn, float timeSec) {
    add2DRect(x, y, w, h, glm::vec4(0.03f, 0.04f, 0.05f, 1.0f));
    add2DRectOutline(x, y, w, h, 1.5f, glm::vec4(0.22f, 0.28f, 0.34f, 1.0f));

    struct TileSpec {
        const char* label;
        bool active;
        bool criticalRed;
        bool pulse;
    };
    const bool fuelTile = warn.lowFuel || tel.fuelEmpty;
    const bool engTile  = warn.engineOut || warn.engineDamage;
    const bool gpwsActive = (tel.gpwsAlert != GpwsWarningType::None);
    const char* gpwsTileLabel = gpwsActive ? getGpwsShortLabel(tel.gpwsAlert) : "LOW ALT";
    const bool gpwsTileRed = gpwsActive ? isGpwsCriticalRed(tel.gpwsAlert) : false;
    const std::array<TileSpec, 8> tiles{{
        { "STALL",       warn.stall,          true,  true  },
        { "OVERSPD",     warn.overspeed,      true,  true  },
        { fuelTile ? "LOW FUEL" : "LOW PWR", fuelTile || warn.lowEnginePower, tel.fuelEmpty, fuelTile },
        { warn.engineOut ? "ENG FAIL" : "ENG DMG", engTile, warn.engineOut || (tel.engineStatus >= EngineStatus::Critical), true },
        { "GEAR UP",     warn.gearUp || (tel.gpwsAlert == GpwsWarningType::TooLowGear), true, true },
        { "FLAP VFE",    warn.flapOverspeed,  false, true  },
        { "HI SINK",     warn.highSinkRate || (tel.gpwsAlert == GpwsWarningType::SinkRate), true, true },
        { gpwsTileLabel, warn.lowAltitude || gpwsActive, gpwsTileRed, true }
    }};

    const bool blinkOn = (std::sin(timeSec * 8.0f) > -0.35f);
    constexpr float kPad = 4.0f;
    const float tileW = (w - 5.0f * kPad) * 0.25f;
    const float tileH = (h - 3.0f * kPad) * 0.50f;

    for (size_t idx = 0; idx < tiles.size(); ++idx) {
        const int col = static_cast<int>(idx % 4);
        const int row = static_cast<int>(idx / 4);
        const float tx = x + kPad + static_cast<float>(col) * (tileW + kPad);
        const float ty = y + kPad + static_cast<float>(row) * (tileH + kPad);
        const TileSpec& t = tiles[idx];

        const bool lit = t.active && (!t.pulse || blinkOn);
        const glm::vec4 bgCol = lit
            ? (t.criticalRed ? glm::vec4(0.86f, 0.14f, 0.12f, 1.0f) : glm::vec4(0.92f, 0.62f, 0.10f, 1.0f))
            : (t.active ? glm::vec4(0.26f, 0.08f, 0.08f, 1.0f) : glm::vec4(0.08f, 0.10f, 0.13f, 1.0f));
        const glm::vec4 borderCol = t.active
            ? (t.criticalRed ? glm::vec4(1.0f, 0.35f, 0.30f, 1.0f) : glm::vec4(1.0f, 0.80f, 0.26f, 1.0f))
            : glm::vec4(0.22f, 0.26f, 0.32f, 1.0f);
        const glm::vec4 txtCol = lit
            ? (t.criticalRed ? glm::vec4(1.0f, 0.98f, 0.96f, 1.0f) : glm::vec4(0.05f, 0.05f, 0.05f, 1.0f))
            : glm::vec4(0.32f, 0.38f, 0.44f, 0.90f);

        add2DRect(tx, ty, tileW, tileH, bgCol);
        add2DRectOutline(tx, ty, tileW, tileH, 1.4f, borderCol);
        add2DTextCentered(t.label, tx + tileW * 0.5f, ty + tileH * 0.25f, 0.68f, txtCol);
    }
}

void Cockpit::updateDisplayTexture(const CockpitTelemetry& tel, float timeSeconds) {
    if (m_displayFbo == 0) return;

    m_2dVertices.clear();
    m_drawGpsBgQuad = (tel.mfdPage == 1);

    const CockpitWarningState warn = evaluateWarnings(tel);

    drawAirspeedIndicator       (106.0f, 128.0f, 94.0f, tel, warn);
    drawArtificialHorizon       (319.0f, 128.0f, 94.0f, tel);
    drawAltimeter               (532.0f, 128.0f, 94.0f, tel);
    drawTurnCoordinator         (106.0f, 384.0f, 94.0f, tel);
    drawHeadingIndicator        (319.0f, 384.0f, 94.0f, tel);
    drawVerticalSpeedIndicator  (532.0f, 384.0f, 94.0f, tel, warn);
    if (tel.mfdPage == 1) {
        drawGpsMovingMapMFD(646.0f, 6.0f, 372.0f, 420.0f, tel);
    } else if (tel.mfdPage == 2) {
        drawAutopilotAndIlsMFD(646.0f, 6.0f, 372.0f, 420.0f, tel);
    } else if (tel.mfdPage == 3) {
        drawExteriorLightsMFD(646.0f, 6.0f, 372.0f, 420.0f, tel);
    } else {
        drawEngineAndSystemsMFD(646.0f, 6.0f, 372.0f, 420.0f, tel, warn);
    }
    drawMasterAnnunciators      (644.0f, 434.0f, 376.0f,  74.0f, tel, warn, timeSeconds);

    flush2DBatch(kDisplayWidth, kDisplayHeight);
}

CockpitTelemetry Cockpit::buildTelemetry(const Aircraft& aircraft,
                                          const FlightControlInput& input,
                                          const DamageSystem& damageSystem,
                                          float aglAltitudeM,
                                          bool lowAltWarning,
                                          bool gearUpApproachWarning,
                                          bool crashModeEnabled,
                                          float nightFactor,
                                          float turnRateDegPerSec,
                                          float slipFactor,
                                          float effectiveBacklight,
                                          bool autoBacklight) {
    CockpitTelemetry tel;
    tel.speedMps = aircraft.getSpeed();
    tel.maxSpeedMps = aircraft.getMaxSpeed();
    tel.aircraftWorldX = aircraft.getWorldPosition().x;
    tel.aircraftWorldZ = aircraft.getWorldPosition().z;
    tel.altitudeM = aircraft.getPosition().y;
    tel.aglAltitudeM = aglAltitudeM;
    tel.headingDeg = aircraft.getHeadingDegrees();
    tel.pitchDeg = aircraft.getPitchDegrees();
    tel.rollDeg = aircraft.getRollDegrees();
    tel.verticalSpeedMps = aircraft.getVelocity().y;
    tel.turnRateDegPerSec = turnRateDegPerSec;
    tel.slipFactor = slipFactor;
    tel.throttle = aircraft.getThrottle();
    tel.enginePower = aircraft.getEnginePower();
    for (size_t e = 0; e < 2u; ++e) {
        const TwinEngineUnit& eng = aircraft.getEngine(static_cast<int>(e));
        tel.engineStates[e] = eng.state;
        tel.engineSpool[e] = eng.spool01;
        tel.engineEgtC[e] = eng.egtCelsius;
    }
    tel.fuelKg = aircraft.getFuelKg();
    tel.maxFuelKg = aircraft.getMaxFuelKg();
    tel.fuelPercent = aircraft.getFuelPercent();
    tel.fuelFlowKgPerHr = aircraft.getFuelFlowKgPerHr();
    tel.lowFuelWarning = aircraft.isLowFuel();
    tel.fuelEmpty = aircraft.isFuelEmpty();
    tel.pitchInput = input.pitch;
    tel.rollInput = input.roll;
    tel.yawInput = input.yaw;
    tel.flapNotch = aircraft.getFlapNotch();
    tel.flapAngleDeg = aircraft.getFlapAngleDegrees();
    tel.flapOverspeedBlocked = aircraft.isFlapOverspeedBlocked();
    tel.gearCommandedDown = aircraft.isGearCommandedDown();
    tel.gearDeployProgress = aircraft.getGearDeployProgress();
    tel.gearDeployState = aircraft.getGearDeploymentState();
    tel.gearStatus = damageSystem.getGearStatus();
    tel.healthPercent = damageSystem.getHealthPercent();
    tel.damageSeverity = damageSystem.getSeverity();
    tel.engineStatus = damageSystem.getEngineStatus();
    tel.crashed = crashModeEnabled && damageSystem.isCrashed();
    tel.crashMode = crashModeEnabled;
    tel.lowAltitudeWarning = lowAltWarning;
    tel.gearUpWarning = gearUpApproachWarning;
    tel.nightFactor = nightFactor;
    tel.panelBacklight = effectiveBacklight;
    tel.backlightAuto = autoBacklight;
    tel.extLights = aircraft.getExteriorLights();
    tel.parkingBrake = aircraft.isParkingBrakeEngaged();
    tel.brakePressure01 = aircraft.getBrakePressure01();
    tel.groundStopped = aircraft.isGroundStopped();
    return tel;
}

CockpitWarningState Cockpit::evaluateWarnings(const CockpitTelemetry& tel) {
    CockpitWarningState w;
    const float iasKts = tel.speedMps * 1.94384f;
    w.stall = (tel.aglAltitudeM > 3.5f) && (iasKts < 52.0f) && !tel.crashed;
    w.overspeed = (iasKts > 424.0f);
    w.lowEnginePower = (tel.aglAltitudeM > 8.0f) && (tel.enginePower < 0.22f) && (iasKts < 120.0f) && !tel.crashed;
    w.engineDamage = (tel.engineStatus >= EngineStatus::Degraded);
    w.gearUp = tel.gearUpWarning || ((tel.aglAltitudeM > 2.0f && tel.aglAltitudeM < 180.0f && tel.verticalSpeedMps < -2.0f &&
                                      tel.gearDeployState != GearDeploymentState::Down));
    w.flapOverspeed = tel.flapOverspeedBlocked;
    w.highSinkRate = (tel.aglAltitudeM > 2.5f && tel.aglAltitudeM < 240.0f && tel.verticalSpeedMps < -8.5f);
    w.lowAltitude = tel.lowAltitudeWarning || isGpwsCriticalRed(tel.gpwsAlert) ||
                    (tel.gpwsAlert == GpwsWarningType::TooLowTerrain) || (tel.gpwsAlert == GpwsWarningType::DontSink);
    w.lowFuel = (tel.lowFuelWarning || tel.fuelEmpty) && !tel.crashed;
    w.engineOut = ((tel.engineStates[0] == EngineLifecycleState::Failed || tel.engineStates[1] == EngineLifecycleState::Failed ||
                    tel.engineStates[0] == EngineLifecycleState::Off    || tel.engineStates[1] == EngineLifecycleState::Off) &&
                   !tel.crashed);
    return w;
}

void Cockpit::adjustBacklightPreset() {
    m_backlightPresetIdx = (m_backlightPresetIdx + 1) % 5;
}

void Cockpit::setBacklightPreset(int levelIndex) {
    m_backlightPresetIdx = std::clamp(levelIndex, 0, 4);
}

float Cockpit::getEffectiveBacklight(float nightFactor) const {
    static constexpr std::array<float, 5> kLevels{ 0.0f, 0.28f, 0.55f, 0.82f, 1.00f };
    if (m_backlightPresetIdx == 0) {
        return glm::mix(0.24f, 0.86f, std::clamp(nightFactor, 0.0f, 1.0f));
    }
    return kLevels[static_cast<size_t>(m_backlightPresetIdx)];
}

void Cockpit::render(const Shader& aircraftShader,
                     const glm::mat4& aircraftModelMtx,
                     const glm::mat4& viewMtx,
                     const glm::mat4& projMtx,
                     const glm::vec3& /*cameraRelPos*/,
                     const glm::vec3& sunDir,
                     const glm::vec3& lightColor,
                     const glm::vec3& ambientColor,
                     const CockpitTelemetry& tel,
                     CockpitControlId hoveredControl) const {
    aircraftShader.use();
    aircraftShader.setBool("uHasTexture", false);
    aircraftShader.setFloat("uNightFactor", tel.nightFactor);
    aircraftShader.setFloat("uAcBeamAlpha", 0.0f);

    const auto drawPart = [&](const CockpitPartMesh& p, const glm::mat4& localMtx,
                              const glm::vec3& extraEmissive = glm::vec3(0.0f),
                              const glm::vec3* overrideDiffuse = nullptr) {
        if (p.vao == 0 || p.indexCount == 0) return;
        const glm::mat4 modelM = aircraftModelMtx * localMtx;
        aircraftShader.setMat4("uModel", modelM);
        aircraftShader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(modelM))));
        aircraftShader.setVec3("uMatDiffuse", overrideDiffuse ? *overrideDiffuse : p.diffuse);
        aircraftShader.setVec3("uMatSpecular", p.specular);
        aircraftShader.setFloat("uMatShininess", p.shininess);
        aircraftShader.setInt("uAcMatKind", p.matKind);
        aircraftShader.setVec3("uMatEmissive", p.emissive + extraEmissive);
        glBindVertexArray(p.vao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(p.indexCount), GL_UNSIGNED_INT, nullptr);
    };

    const float nightFlood = tel.nightFactor * (0.22f + 0.78f * tel.panelBacklight);
    const glm::vec3 subtlePanelGlow = glm::vec3(0.050f, 0.078f, 0.102f) * nightFlood;
    const glm::vec3 subtleCtrlGlow = glm::vec3(0.036f, 0.056f, 0.074f) * nightFlood;
    for (const CockpitPartMesh& p : m_staticParts) {
        drawPart(p, glm::mat4(1.0f), subtlePanelGlow);
    }

    // Animated flight controls
    const float pitchPullZ = tel.pitchInput * 0.048f;
    const float rollWheelDeg = tel.rollInput * 52.0f;
    glm::mat4 yokeColM = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.25f, -3.12f));
    yokeColM = glm::rotate(yokeColM, glm::radians(pitchPullZ * 220.0f), glm::vec3(1.0f, 0.0f, 0.0f));
    yokeColM = glm::translate(yokeColM, glm::vec3(0.0f, -0.25f, 3.12f));
    drawPart(m_yokeColumnMesh, yokeColM, subtleCtrlGlow);

    glm::mat4 yokeWheelM = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.55f, -2.96f + pitchPullZ));
    yokeWheelM = glm::rotate(yokeWheelM, glm::radians(-rollWheelDeg), glm::vec3(0.0f, 0.0f, 1.0f));
    drawPart(m_yokeWheelMesh, yokeWheelM, subtleCtrlGlow);

    const float pedalShiftZ = tel.yawInput * 0.042f;
    drawPart(m_pedalMesh, glm::translate(glm::mat4(1.0f), glm::vec3(-0.14f, 0.30f, -3.38f - pedalShiftZ)), subtleCtrlGlow);
    drawPart(m_pedalMesh, glm::translate(glm::mat4(1.0f), glm::vec3(+0.14f, 0.30f, -3.38f + pedalShiftZ)), subtleCtrlGlow);

    const float thrTravelZ = glm::mix(+0.10f, -0.10f, tel.throttle);
    const glm::vec3 hoverEmis(0.08f, 0.20f, 0.22f);
    drawPart(m_throttleKnobMesh,
             glm::translate(glm::mat4(1.0f), glm::vec3(-0.36f, 0.565f, -2.86f + thrTravelZ)),
             subtleCtrlGlow + ((hoveredControl == CockpitControlId::ThrottleLever) ? hoverEmis : glm::vec3(0.0f)));

    const float flapFrac = std::clamp(tel.flapAngleDeg / 30.0f, 0.0f, 1.0f);
    const float flapZ = glm::mix(-0.09f, +0.09f, flapFrac);
    drawPart(m_flapKnobMesh,
             glm::translate(glm::mat4(1.0f), glm::vec3(-0.27f, 0.565f, -2.86f + flapZ)),
             subtleCtrlGlow + ((hoveredControl == CockpitControlId::FlapLever) ? hoverEmis : glm::vec3(0.0f)));

    const float gearTiltDeg = glm::mix(-24.0f, +24.0f, tel.gearDeployProgress);
    const glm::vec3 gearLedColor = (tel.gearStatus == GearStatus::Damaged || tel.gearStatus == GearStatus::Collapsed)
        ? glm::vec3(0.55f, 0.20f, 0.05f)
        : ((tel.gearDeployState == GearDeploymentState::Moving)
            ? glm::vec3(0.48f, 0.32f, 0.04f)
            : (tel.gearDeployState == GearDeploymentState::Down ? glm::vec3(0.08f, 0.45f, 0.14f) : glm::vec3(0.45f, 0.08f, 0.08f)));
    glm::mat4 gearM = glm::translate(getMainPanelTransform(), glm::vec3(0.47f, -0.05f, 0.015f));
    gearM = glm::rotate(gearM, glm::radians(-gearTiltDeg), glm::vec3(1.0f, 0.0f, 0.0f));
    drawPart(m_gearKnobMesh, gearM,
             gearLedColor * (0.4f + 0.6f * tel.panelBacklight) +
                 ((hoveredControl == CockpitControlId::GearLever) ? hoverEmis : glm::vec3(0.0f)));

    drawPart(m_dimmerKnobMesh,
             glm::translate(glm::mat4(1.0f), glm::vec3(+0.36f, 0.575f, -2.92f)),
             glm::vec3(0.04f, 0.10f, 0.12f) * tel.panelBacklight +
                 ((hoveredControl == CockpitControlId::LightingDimmer) ? hoverEmis : glm::vec3(0.0f)));

    // Parking Brake T-Handle on left sub-console
    {
        glm::mat4 pbM = glm::translate(glm::mat4(1.0f), glm::vec3(-0.44f, 0.562f, -2.62f));
        pbM = glm::rotate(pbM, glm::radians(tel.parkingBrake ? +26.0f : -12.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::vec3 pbEmis = tel.parkingBrake
            ? glm::vec3(0.55f, 0.22f, 0.04f) * (0.4f + 0.6f * tel.panelBacklight)
            : glm::vec3(0.02f, 0.08f, 0.04f) * tel.panelBacklight;
        drawPart(m_parkingBrakeMesh, pbM,
                 pbEmis + ((hoveredControl == CockpitControlId::ParkingBrakeLever) ? hoverEmis : glm::vec3(0.0f)));
    }

    // Engine 1 & 2 Starter/Cutoff Switches on right console
    for (int e = 0; e < 2; ++e) {
        const float ez = (e == 0) ? -2.84f : -2.76f;
        const EngineLifecycleState st = tel.engineStates[static_cast<size_t>(e)];
        const bool isOn = (st == EngineLifecycleState::Running || st == EngineLifecycleState::Starting);
        glm::mat4 swM = glm::translate(glm::mat4(1.0f), glm::vec3(+0.36f, 0.575f, ez));
        swM = glm::rotate(swM, glm::radians(isOn ? -18.0f : +18.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        glm::vec3 swGlow(0.08f, 0.08f, 0.09f);
        if (st == EngineLifecycleState::Running)       swGlow = glm::vec3(0.10f, 0.45f, 0.18f);
        else if (st == EngineLifecycleState::Starting) swGlow = glm::vec3(0.10f, 0.40f, 0.55f);
        else if (st == EngineLifecycleState::Failed)   swGlow = glm::vec3(0.55f, 0.08f, 0.06f);
        const CockpitControlId swId = (e == 0) ? CockpitControlId::Engine1Switch : CockpitControlId::Engine2Switch;
        drawPart(m_engineSwitchMesh, swM,
                 swGlow * (0.4f + 0.6f * tel.panelBacklight) + ((hoveredControl == swId) ? hoverEmis : glm::vec3(0.0f)));
    }

    // 6 Autopilot Mode Control Panel (MCP) Illuminated Pushbuttons above left glareshield (AP, HDG, ALT, VS, NAV, APR)
    {
        const glm::mat4 pan = getMainPanelTransform();
        const std::array<bool, 6> activeFlags{{
            tel.apState.master,
            tel.apState.master && tel.apState.lateral == ApLateralMode::HeadingHold,
            tel.apState.master && tel.apState.vertical == ApVerticalMode::AltitudeHold,
            tel.apState.master && tel.apState.vertical == ApVerticalMode::VerticalSpeed,
            tel.apState.master && tel.apState.lateral == ApLateralMode::NavGps,
            tel.apState.master && tel.apState.lateral == ApLateralMode::ApproachIls
        }};
        for (int b = 0; b < 6; ++b) {
            const float bx = -0.395f + static_cast<float>(b) * 0.046f;
            const bool act = activeFlags[static_cast<size_t>(b)];
            const CockpitControlId bid = static_cast<CockpitControlId>(static_cast<int>(CockpitControlId::McpAp) + b);
            const glm::vec3 btnCol = act ? glm::vec3(0.16f, 0.72f, 0.34f) : glm::vec3(0.24f, 0.27f, 0.32f);
            const glm::vec3 btnGlow = act
                ? glm::vec3(0.10f, 0.48f, 0.18f) * (0.45f + 0.55f * tel.panelBacklight)
                : glm::vec3(0.02f, 0.04f, 0.06f) * nightFlood;
            drawPart(m_mcpButtonMesh,
                     pan * glm::translate(glm::mat4(1.0f), glm::vec3(bx, 0.175f, 0.021f)),
                     btnGlow + ((hoveredControl == bid) ? hoverEmis : glm::vec3(0.0f)),
                     &btnCol);
        }
    }

    // Render all 6 primary instrument faces + Engine MFD + Glareshield annunciators in 1 draw call
    if (m_screenVao != 0 && m_displayTex != 0 && m_panel3DShader.isValid()) {
        m_panel3DShader.use();
        m_panel3DShader.setMat4("uModel", aircraftModelMtx);
        m_panel3DShader.setMat4("uView", viewMtx);
        m_panel3DShader.setMat4("uProjection", projMtx);
        m_panel3DShader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(aircraftModelMtx))));
        m_panel3DShader.setVec3("uSunDir", sunDir);
        m_panel3DShader.setVec3("uSunColor", lightColor);
        m_panel3DShader.setVec3("uAmbientColor", ambientColor);
        m_panel3DShader.setFloat("uBacklight", tel.panelBacklight);
        m_panel3DShader.setFloat("uNightFactor", tel.nightFactor);

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, m_displayTex);
        m_panel3DShader.setInt("uDisplayTex", 0);

        glBindVertexArray(m_screenVao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(m_screenIndexCount), GL_UNSIGNED_INT, nullptr);
    }

    glBindVertexArray(0);
}

CockpitRayHit Cockpit::pickControlAtScreenPos(double mouseX,
                                              double mouseY,
                                              int screenWidth,
                                              int screenHeight,
                                              const glm::mat4& aircraftModelMtx,
                                              const glm::mat4& viewMtx,
                                              const glm::mat4& projMtx) const {
    CockpitRayHit bestHit;
    if (screenWidth <= 0 || screenHeight <= 0) return bestHit;

    const float ndcX = (2.0f * static_cast<float>(mouseX) / static_cast<float>(screenWidth)) - 1.0f;
    const float ndcY = 1.0f - (2.0f * static_cast<float>(mouseY) / static_cast<float>(screenHeight));

    const glm::mat4 invVp = glm::inverse(projMtx * viewMtx);
    glm::vec4 pNear = invVp * glm::vec4(ndcX, ndcY, -1.0f, 1.0f);
    glm::vec4 pFar  = invVp * glm::vec4(ndcX, ndcY,  1.0f, 1.0f);
    pNear /= pNear.w;
    pFar  /= pFar.w;

    const glm::mat4 invModel = glm::inverse(aircraftModelMtx);
    const glm::vec3 rayOrig = glm::vec3(invModel * pNear);
    const glm::vec3 rayEnd  = glm::vec3(invModel * pFar);
    const glm::vec3 rayDir  = glm::normalize(rayEnd - rayOrig);

    auto testAabb = [&](const glm::vec3& bMin, const glm::vec3& bMax, float& outT) -> bool {
        float tMin = 0.02f;
        float tMax = 4.0f;
        for (int axis = 0; axis < 3; ++axis) {
            const float d = rayDir[axis];
            if (std::abs(d) < 1e-6f) {
                if (rayOrig[axis] < bMin[axis] || rayOrig[axis] > bMax[axis]) return false;
            } else {
                float t0 = (bMin[axis] - rayOrig[axis]) / d;
                float t1 = (bMax[axis] - rayOrig[axis]) / d;
                if (t0 > t1) std::swap(t0, t1);
                tMin = std::max(tMin, t0);
                tMax = std::min(tMax, t1);
                if (tMin > tMax) return false;
            }
        }
        outT = tMin;
        return true;
    };

    float bestT = std::numeric_limits<float>::max();

    // 1. Left-Console Throttle Quadrant Gate (X=-0.36, Z=-2.96..-2.76)
    {
        float t = 0.0f;
        if (testAabb(glm::vec3(-0.42f, 0.52f, -3.02f), glm::vec3(-0.305f, 0.72f, -2.70f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::ThrottleLever;
            bestHit.distance = t;
            const glm::vec3 hitPt = rayOrig + rayDir * t;
            bestHit.suggestedThrottle01 = std::clamp((-2.76f - hitPt.z) / 0.20f, 0.0f, 1.0f);
            bestHit.label = "THROTTLE QUADRANT (CLICK/DRAG)";
        }
    }

    // 2. Left-Console Flap Lever Gate (X=-0.27, Z=-2.95..-2.77)
    {
        float t = 0.0f;
        if (testAabb(glm::vec3(-0.305f, 0.52f, -3.02f), glm::vec3(-0.22f, 0.72f, -2.70f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::FlapLever;
            bestHit.distance = t;
            bestHit.label = "FLAP LEVER (CLICK TO CYCLE)";
        }
    }

    // 3. Right Panel Landing Gear Lever
    {
        const glm::vec3 gCenter = glm::vec3(getMainPanelTransform() * glm::vec4(0.47f, -0.05f, 0.05f, 1.0f));
        float t = 0.0f;
        if (testAabb(gCenter - glm::vec3(0.06f, 0.08f, 0.07f), gCenter + glm::vec3(0.06f, 0.08f, 0.07f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::GearLever;
            bestHit.distance = t;
            bestHit.label = "LANDING GEAR LEVER (CLICK TO TOGGLE)";
        }
    }

    // 4. Right Console Lighting Dimmer Knob
    {
        float t = 0.0f;
        if (testAabb(glm::vec3(0.31f, 0.53f, -2.97f), glm::vec3(0.41f, 0.64f, -2.87f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::LightingDimmer;
            bestHit.distance = t;
            bestHit.label = "INSTRUMENT DIMMER [K]";
        }
    }

    // 4b. Left Sub-Console Parking Brake Lever & Right Console Engine 1/2 Starters
    {
        float t = 0.0f;
        if (testAabb(glm::vec3(-0.48f, 0.54f, -2.69f), glm::vec3(-0.39f, 0.66f, -2.55f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::ParkingBrakeLever;
            bestHit.distance = t;
            bestHit.label = "PARKING BRAKE LEVER [\\]";
        }
        if (testAabb(glm::vec3(+0.32f, 0.54f, -2.87f), glm::vec3(+0.41f, 0.64f, -2.81f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::Engine1Switch;
            bestHit.distance = t;
            bestHit.label = "ENGINE 1 MASTER [8]";
        }
        if (testAabb(glm::vec3(+0.32f, 0.54f, -2.79f), glm::vec3(+0.41f, 0.64f, -2.73f), t) && t < bestT) {
            bestT = t;
            bestHit.control = CockpitControlId::Engine2Switch;
            bestHit.distance = t;
            bestHit.label = "ENGINE 2 MASTER [9]";
        }
    }

    // 4c. Glareshield Autopilot MCP Pushbuttons (AP, HDG, ALT, VS, NAV, APR)
    {
        const glm::mat4 panM = getMainPanelTransform();
        static const char* kMcpLabels[6] = {
            "AP MASTER [U]", "AP HDG HOLD [Y]", "AP ALT HOLD [J]",
            "AP VS HOLD [;]", "AP GPS NAV [X]", "AP ILS APR [F3]"
        };
        for (int b = 0; b < 6; ++b) {
            const float bx = -0.395f + static_cast<float>(b) * 0.046f;
            const glm::vec3 c = glm::vec3(panM * glm::vec4(bx, 0.175f, 0.022f, 1.0f));
            float t = 0.0f;
            if (testAabb(c - glm::vec3(0.021f, 0.020f, 0.024f), c + glm::vec3(0.021f, 0.020f, 0.024f), t) && t < bestT) {
                bestT = t;
                bestHit.control = static_cast<CockpitControlId>(static_cast<int>(CockpitControlId::McpAp) + b);
                bestHit.distance = t;
                bestHit.label = kMcpLabels[b];
            }
        }
    }

    // 5. Right Panel Multi-Function Display Tabs & Exterior Light Switches ([TAB])
    {
        const glm::mat4 panMtx = getMainPanelTransform();
        const glm::mat4 invPan = glm::inverse(panMtx * glm::mat4(1.0f));
        const glm::vec3 pOrig = glm::vec3(invPan * glm::vec4(rayOrig, 1.0f));
        const glm::vec3 pEnd  = glm::vec3(invPan * glm::vec4(rayEnd,  1.0f));
        const glm::vec3 pDir  = pEnd - pOrig;
        if (std::abs(pDir.z) > 1e-5f) {
            const float planeT = (0.002f - pOrig.z) / pDir.z;
            if (planeT > 0.02f && planeT < bestT) {
                const glm::vec3 hitPan = pOrig + pDir * planeT;
                const glm::vec3 hitLocal = glm::vec3(panMtx * glm::vec4(hitPan, 1.0f));
                const float localT = glm::length(hitLocal - rayOrig);
                if (hitPan.x >= 0.136f && hitPan.x <= 0.424f && hitPan.y >= -0.126f && hitPan.y <= 0.126f && localT < bestT) {
                    bestT = localT;
                    bestHit.distance = localT;
                    // Map panel bounds onto atlas pixels [646..1018] x [6..426]
                    const float ax = 646.0f + ((hitPan.x - 0.136f) / (0.424f - 0.136f)) * 372.0f;
                    const float ay = 6.0f + ((0.126f - hitPan.y) / 0.252f) * 420.0f;

                    bool matched = false;
                    // Check MFD header page tabs (x = 646 + 10 + t * 75, w = 70, y in [13..35])
                    if (ay >= 10.0f && ay <= 38.0f) {
                        static constexpr CockpitControlId kTabIds[4] = {
                            CockpitControlId::MfdTab0, CockpitControlId::MfdTab1,
                            CockpitControlId::MfdTab2, CockpitControlId::MfdTab3
                        };
                        static const char* kTabLabels[4] = {
                            "MFD: ENG/FUEL", "MFD: GPS MAP", "MFD: AP/ILS", "MFD: EXT LIGHTS"
                        };
                        for (int t = 0; t < 4; ++t) {
                            const float tx = 656.0f + static_cast<float>(t) * 75.0f;
                            if (ax >= tx && ax <= tx + 70.0f) {
                                bestHit.control = kTabIds[t];
                                bestHit.label = kTabLabels[t];
                                matched = true;
                                break;
                            }
                        }
                    }

                    // Check clickable switches inside EXT LTS page (page 3)
                    if (!matched && m_mfdPage == 3) {
                        if (ax >= 660.0f && ax <= 1004.0f) {
                            if (ay >= 64.0f && ay <= 316.0f) {
                                const int row = static_cast<int>((ay - 66.0f) / 42.0f);
                                static constexpr CockpitControlId kSwIds[6] = {
                                    CockpitControlId::ExtLightLanding, CockpitControlId::ExtLightTaxi,
                                    CockpitControlId::ExtLightParking, CockpitControlId::ExtLightNav,
                                    CockpitControlId::ExtLightStrobe,  CockpitControlId::ExtLightBeacon
                                };
                                static const char* kSwLabels[6] = {
                                    "TOGGLE LANDING LIGHTS [/]", "TOGGLE TAXI LIGHTS [']",
                                    "TOGGLE PARKING LIGHTS [7]", "TOGGLE NAV LIGHTS [~]",
                                    "TOGGLE STROBE LIGHTS [HOME]", "TOGGLE BEACON LIGHT [END]"
                                };
                                if (row >= 0 && row < 6) {
                                    bestHit.control = kSwIds[row];
                                    bestHit.label = kSwLabels[row];
                                    matched = true;
                                }
                            } else if (ay >= 348.0f && ay <= 394.0f) {
                                bestHit.control = CockpitControlId::MfdParkingBrake;
                                bestHit.label = "TOGGLE PARKING BRAKE [\\]";
                                matched = true;
                            }
                        }
                    }

                    if (!matched) {
                        bestHit.control = CockpitControlId::MfdModeButton;
                        bestHit.label = "MFD PAGE CYCLE [TAB]";
                    }
                }
            }
        }
    }

    return bestHit;
}
