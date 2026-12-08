#include "Aircraft.h"
#include "AssetPath.h"

#include <glm/gtc/matrix_transform.hpp>
#include <stb_image.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace {

struct ObjFaceCorner {
    int vIdx = -1;
    int vtIdx = -1;
    int vnIdx = -1;
};

ObjFaceCorner parseFaceToken(const std::string& token, int numV, int numVt, int numVn) {
    ObjFaceCorner c;
    const size_t firstSlash = token.find('/');
    const auto resolveIndex = [](const std::string& s, int total) -> int {
        if (s.empty()) return -1;
        const int raw = std::stoi(s);
        if (raw > 0) return raw - 1;
        if (raw < 0) return total + raw;
        return -1;
    };

    if (firstSlash == std::string::npos) {
        c.vIdx = resolveIndex(token, numV);
        return c;
    }

    c.vIdx = resolveIndex(token.substr(0, firstSlash), numV);
    const size_t secondSlash = token.find('/', firstSlash + 1);
    if (secondSlash == std::string::npos) {
        c.vtIdx = resolveIndex(token.substr(firstSlash + 1), numVt);
    } else {
        c.vtIdx = resolveIndex(token.substr(firstSlash + 1, secondSlash - firstSlash - 1), numVt);
        c.vnIdx = resolveIndex(token.substr(secondSlash + 1), numVn);
    }
    return c;
}

void pushFlatTriangle(std::vector<AircraftVertex>& verts,
                      std::vector<uint32_t>& inds,
                      const glm::vec3& a,
                      const glm::vec3& b,
                      const glm::vec3& c) {
    glm::vec3 n = glm::cross(b - a, c - a);
    const float len = glm::length(n);
    n = (len > 1e-6f) ? (n / len) : glm::vec3(0.0f, 1.0f, 0.0f);
    const uint32_t base = static_cast<uint32_t>(verts.size());
    verts.push_back({ a, n, glm::vec2(0.0f) });
    verts.push_back({ b, n, glm::vec2(1.0f, 0.0f) });
    verts.push_back({ c, n, glm::vec2(0.5f, 1.0f) });
    inds.push_back(base + 0);
    inds.push_back(base + 1);
    inds.push_back(base + 2);
}

void pushQuad(std::vector<AircraftVertex>& verts,
              std::vector<uint32_t>& inds,
              const glm::vec3& a,
              const glm::vec3& b,
              const glm::vec3& c,
              const glm::vec3& d) {
    pushFlatTriangle(verts, inds, a, b, c);
    pushFlatTriangle(verts, inds, a, c, d);
}

AircraftAttachMesh uploadAttachMesh(const std::vector<AircraftVertex>& verts,
                                    const std::vector<uint32_t>& inds) {
    AircraftAttachMesh mesh;
    if (verts.empty() || inds.empty()) return mesh;
    mesh.indexCount = static_cast<uint32_t>(inds.size());

    glGenVertexArrays(1, &mesh.vao);
    glGenBuffers(1, &mesh.vbo);
    glGenBuffers(1, &mesh.ebo);

    glBindVertexArray(mesh.vao);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(AircraftVertex)),
                 verts.data(),
                 GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(inds.size() * sizeof(uint32_t)),
                 inds.data(),
                 GL_STATIC_DRAW);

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
    return mesh;
}

void destroyAttachMesh(AircraftAttachMesh& mesh) {
    if (mesh.ebo != 0) { glDeleteBuffers(1, &mesh.ebo); mesh.ebo = 0; }
    if (mesh.vbo != 0) { glDeleteBuffers(1, &mesh.vbo); mesh.vbo = 0; }
    if (mesh.vao != 0) { glDeleteVertexArrays(1, &mesh.vao); mesh.vao = 0; }
    mesh.indexCount = 0;
}

// Tapered airfoil control surface hinged along Z=0 (spanning -halfSpanX..+halfSpanX, extending to Z=chordZ)
AircraftAttachMesh createBeveledSurfaceMesh(float halfSpanX, float chordZ, float halfThickLE, float halfThickTE) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const glm::vec3 ltLE(-halfSpanX, +halfThickLE, 0.0f);
    const glm::vec3 rtLE(+halfSpanX, +halfThickLE, 0.0f);
    const glm::vec3 rtTE(+halfSpanX, +halfThickTE, chordZ);
    const glm::vec3 ltTE(-halfSpanX, +halfThickTE, chordZ);
    const glm::vec3 lbLE(-halfSpanX, -halfThickLE, 0.0f);
    const glm::vec3 rbLE(+halfSpanX, -halfThickLE, 0.0f);
    const glm::vec3 rbTE(+halfSpanX, -halfThickTE, chordZ);
    const glm::vec3 lbTE(-halfSpanX, -halfThickTE, chordZ);

    pushQuad(v, i, ltLE, ltTE, rtTE, rtLE); // Top (+Y)
    pushQuad(v, i, lbLE, rbLE, rbTE, lbTE); // Bottom (-Y)
    pushQuad(v, i, ltLE, rtLE, rbLE, lbLE); // Leading hinge edge (-Z)
    pushQuad(v, i, rtTE, ltTE, lbTE, rbTE); // Trailing edge (+Z)
    pushQuad(v, i, ltTE, ltLE, lbLE, lbTE); // Left cap (-X)
    pushQuad(v, i, rtLE, rtTE, rbTE, rbLE); // Right cap (+X)
    return uploadAttachMesh(v, i);
}

// Swept vertical rudder panel hinged along the 16 deg tail fin trailing line through (0, 0, 0)
AircraftAttachMesh createVerticalRudderMesh(float heightY, float baseChordZ, float topChordZ, float halfThick) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    const float tanSweep = std::tan(glm::radians(16.0f));
    const float teTop = heightY * tanSweep + topChordZ;
    const float teBot = baseChordZ;
    const float leTop = heightY * tanSweep;
    const float leBot = 0.0f;
    const float htTop = halfThick * 0.65f;

    const glm::vec3 lBL(-halfThick, 0.0f, leBot), rBL(+halfThick, 0.0f, leBot);
    const glm::vec3 lBT(-halfThick * 0.45f, 0.0f, teBot), rBT(+halfThick * 0.45f, 0.0f, teBot);
    const glm::vec3 lTL(-htTop, heightY, leTop), rTL(+htTop, heightY, leTop);
    const glm::vec3 lTT(-htTop * 0.45f, heightY, teTop), rTT(+htTop * 0.45f, heightY, teTop);

    pushQuad(v, i, lBL, lTL, lTT, lBT); // Left side (-X)
    pushQuad(v, i, rTL, rBL, rBT, rTT); // Right side (+X)
    pushQuad(v, i, rBL, lBL, lTL, rTL); // Leading hinge edge
    pushQuad(v, i, lBT, lTT, rTT, rBT); // Trailing edge
    pushQuad(v, i, lTL, rTL, rTT, lTT); // Top cap
    pushQuad(v, i, rBL, lBL, lBT, rBT); // Bottom cap
    return uploadAttachMesh(v, i);
}

void appendBox(std::vector<AircraftVertex>& v,
               std::vector<uint32_t>& i,
               const glm::vec3& c,
               const glm::vec3& h) {
    const glm::vec3 p000 = c + glm::vec3(-h.x, -h.y, -h.z);
    const glm::vec3 p100 = c + glm::vec3(+h.x, -h.y, -h.z);
    const glm::vec3 p110 = c + glm::vec3(+h.x, +h.y, -h.z);
    const glm::vec3 p010 = c + glm::vec3(-h.x, +h.y, -h.z);
    const glm::vec3 p001 = c + glm::vec3(-h.x, -h.y, +h.z);
    const glm::vec3 p101 = c + glm::vec3(+h.x, -h.y, +h.z);
    const glm::vec3 p111 = c + glm::vec3(+h.x, +h.y, +h.z);
    const glm::vec3 p011 = c + glm::vec3(-h.x, +h.y, +h.z);
    pushQuad(v, i, p010, p110, p111, p011);
    pushQuad(v, i, p000, p001, p101, p100);
    pushQuad(v, i, p000, p100, p110, p010);
    pushQuad(v, i, p101, p001, p011, p111);
    pushQuad(v, i, p001, p000, p010, p011);
    pushQuad(v, i, p100, p101, p111, p110);
}

void appendCylinderX(std::vector<AircraftVertex>& v,
                     std::vector<uint32_t>& i,
                     float xCenter,
                     float width,
                     float radius,
                     int segs) {
    const float xL = xCenter - width * 0.5f;
    const float xR = xCenter + width * 0.5f;
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const float y0 = std::cos(a0) * radius, z0 = std::sin(a0) * radius;
        const float y1 = std::cos(a1) * radius, z1 = std::sin(a1) * radius;
        const glm::vec3 pL0(xL, y0, z0), pL1(xL, y1, z1);
        const glm::vec3 pR0(xR, y0, z0), pR1(xR, y1, z1);
        pushQuad(v, i, pL0, pL1, pR1, pR0);
        pushFlatTriangle(v, i, glm::vec3(xL, 0.0f, 0.0f), pL1, pL0);
        pushFlatTriangle(v, i, glm::vec3(xR, 0.0f, 0.0f), pR0, pR1);
    }
}

void appendCylinderY(std::vector<AircraftVertex>& v,
                     std::vector<uint32_t>& i,
                     float yTop,
                     float yBot,
                     float radius,
                     int segs) {
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < segs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(segs);
        const float x0 = std::cos(a0) * radius, z0 = std::sin(a0) * radius;
        const float x1 = std::cos(a1) * radius, z1 = std::sin(a1) * radius;
        pushQuad(v, i, glm::vec3(x0, yTop, z0), glm::vec3(x0, yBot, z0),
                 glm::vec3(x1, yBot, z1), glm::vec3(x1, yTop, z1));
    }
}

AircraftAttachMesh createStrutMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    appendCylinderY(v, i, 0.0f, -0.74f, 0.062f, 12);     // Outer painted oleo housing barrel
    appendCylinderY(v, i, -0.14f, -0.26f, 0.078f, 12);   // Upper actuator steering collar
    appendCylinderY(v, i, -0.58f, -1.0f, 0.044f, 12);    // Polished chrome inner oleo shock piston
    appendCylinderX(v, i, 0.0f, 0.34f, 0.042f, 10);      // Pivot trunnion pin
    // Dual articulated scissor torque links (upper + lower trailing arms)
    appendBox(v, i, glm::vec3(0.0f, -0.34f, 0.105f), glm::vec3(0.024f, 0.18f, 0.028f));
    appendBox(v, i, glm::vec3(0.0f, -0.58f, 0.118f), glm::vec3(0.024f, 0.19f, 0.028f));
    appendBox(v, i, glm::vec3(0.0f, -0.46f, 0.135f), glm::vec3(0.032f, 0.028f, 0.032f)); // Apex hinge pin
    appendCylinderX(v, i, 0.0f, 0.42f, 0.040f, 10);      // Lower bogie axle fork
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createTireMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Dual rounded/chamfered tires flanking the center oleo fork, plus axle bar
    appendCylinderX(v, i, -0.56f, 0.44f, 1.0f, 18);
    appendCylinderX(v, i, +0.56f, 0.44f, 1.0f, 18);
    appendCylinderX(v, i, -0.56f, 0.50f, 0.88f, 18);
    appendCylinderX(v, i, +0.56f, 0.50f, 0.88f, 18);
    appendCylinderX(v, i, 0.0f, 1.56f, 0.28f, 10);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createWheelRimMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Machined aluminum wheel hubs & brake drums centered inside the dual tires
    appendCylinderX(v, i, -0.56f, 0.54f, 0.52f, 14);
    appendCylinderX(v, i, +0.56f, 0.54f, 0.52f, 14);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createFlapTrackMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Sleek streamlined under-wing flap track fairing canoe along Z
    appendBox(v, i, glm::vec3(0.0f, -0.02f, 0.05f), glm::vec3(0.045f, 0.055f, 0.34f));
    appendBox(v, i, glm::vec3(0.0f, -0.03f, 0.42f), glm::vec3(0.030f, 0.036f, 0.16f));
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBezelRingMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Parabolic anodized light housing bucket opening along -Z
    constexpr int kSegs = 12;
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < kSegs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(kSegs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(kSegs);
        const float x0 = std::cos(a0), y0 = std::sin(a0);
        const float x1 = std::cos(a1), y1 = std::sin(a1);
        pushQuad(v, i,
                 glm::vec3(x0 * 0.72f, y0 * 0.72f, +0.9f),
                 glm::vec3(x0 * 1.15f, y0 * 1.15f, -0.4f),
                 glm::vec3(x1 * 1.15f, y1 * 1.15f, -0.4f),
                 glm::vec3(x1 * 0.72f, y1 * 0.72f, +0.9f));
    }
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBeamConeMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    // Open volumetric cone extending along -Z from z=0 (radius 0.12) to z=-1 (radius 1.0)
    constexpr int kSegs = 14;
    constexpr float kTwoPi = 6.28318530718f;
    for (int s = 0; s < kSegs; ++s) {
        const float a0 = kTwoPi * static_cast<float>(s) / static_cast<float>(kSegs);
        const float a1 = kTwoPi * static_cast<float>(s + 1) / static_cast<float>(kSegs);
        const float c0 = std::cos(a0), s0 = std::sin(a0);
        const float c1 = std::cos(a1), s1 = std::sin(a1);
        pushQuad(v, i,
                 glm::vec3(c0 * 0.12f, s0 * 0.12f,  0.0f),
                 glm::vec3(c0 * 1.00f, s0 * 1.00f, -1.0f),
                 glm::vec3(c1 * 1.00f, s1 * 1.00f, -1.0f),
                 glm::vec3(c1 * 0.12f, s1 * 0.12f,  0.0f));
    }
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBoxMesh(const glm::vec3& halfExtents) {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    appendBox(v, i, glm::vec3(0.0f), halfExtents);
    return uploadAttachMesh(v, i);
}

AircraftAttachMesh createBulbSphereMesh() {
    std::vector<AircraftVertex> v;
    std::vector<uint32_t> i;
    constexpr int kRings = 6;
    constexpr int kSectors = 10;
    constexpr float kPi = 3.14159265359f;
    for (int r = 0; r <= kRings; ++r) {
        const float phi = kPi * static_cast<float>(r) / static_cast<float>(kRings);
        const float y = std::cos(phi);
        const float sinPhi = std::sin(phi);
        for (int s = 0; s <= kSectors; ++s) {
            const float theta = 2.0f * kPi * static_cast<float>(s) / static_cast<float>(kSectors);
            const glm::vec3 p(sinPhi * std::cos(theta), y, sinPhi * std::sin(theta));
            v.push_back({ p, glm::normalize(p), glm::vec2(static_cast<float>(s) / kSectors, static_cast<float>(r) / kRings) });
        }
    }
    for (int r = 0; r < kRings; ++r) {
        for (int s = 0; s < kSectors; ++s) {
            const uint32_t a = static_cast<uint32_t>(r * (kSectors + 1) + s);
            const uint32_t b = a + static_cast<uint32_t>(kSectors + 1);
            i.push_back(a); i.push_back(b); i.push_back(a + 1);
            i.push_back(a + 1); i.push_back(b); i.push_back(b + 1);
        }
    }
    return uploadAttachMesh(v, i);
}

void drawAttachMesh(const AircraftAttachMesh& mesh) {
    if (mesh.vao == 0 || mesh.indexCount == 0) return;
    glBindVertexArray(mesh.vao);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(mesh.indexCount), GL_UNSIGNED_INT, nullptr);
}

} // namespace

Aircraft::~Aircraft() {
    releaseGL();
}

void Aircraft::releaseGL() {
    for (auto& sec : m_sections) {
        if (sec.material.diffuseTex != 0) {
            glDeleteTextures(1, &sec.material.diffuseTex);
            sec.material.diffuseTex = 0;
        }
    }
    m_sections.clear();

    if (m_cockpitEbo != 0) { glDeleteBuffers(1, &m_cockpitEbo); m_cockpitEbo = 0; }
    if (m_cockpitVao != 0) { glDeleteVertexArrays(1, &m_cockpitVao); m_cockpitVao = 0; }
    if (m_ebo != 0) { glDeleteBuffers(1, &m_ebo); m_ebo = 0; }
    if (m_vbo != 0) { glDeleteBuffers(1, &m_vbo); m_vbo = 0; }
    if (m_vao != 0) { glDeleteVertexArrays(1, &m_vao); m_vao = 0; }
    releaseAttachedMeshes();
}

GLuint Aircraft::loadTexture2D(const std::string& path) {
    int width = 0, height = 0, channels = 0;
    stbi_set_flip_vertically_on_load(1);
    unsigned char* data = stbi_load(path.c_str(), &width, &height, &channels, 4);
    if (!data) {
        std::cerr << "[Aircraft Warning] Failed to load texture: " << path << "\n";
        return 0;
    }
    GLuint texId = 0;
    glGenTextures(1, &texId);
    glBindTexture(GL_TEXTURE_2D, texId);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glBindTexture(GL_TEXTURE_2D, 0);
    stbi_image_free(data);
    return texId;
}

std::unordered_map<std::string, AircraftMaterial> Aircraft::loadMtlFile(const std::string& mtlPath) {
    std::unordered_map<std::string, AircraftMaterial> materials;
    std::ifstream file(mtlPath);
    if (!file.is_open()) {
        std::cerr << "[Aircraft Warning] Could not open MTL file: " << mtlPath << "\n";
        return materials;
    }

    const std::filesystem::path mtlDir = std::filesystem::path(mtlPath).parent_path();
    AircraftMaterial current;
    bool hasCurrent = false;

    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd) || cmd[0] == '#') {
            continue;
        }
        if (cmd == "newmtl") {
            if (hasCurrent) {
                materials[current.name] = current;
            }
            current = AircraftMaterial{};
            iss >> current.name;
            hasCurrent = true;
        } else if (cmd == "Kd") {
            iss >> current.diffuse.r >> current.diffuse.g >> current.diffuse.b;
        } else if (cmd == "Ks") {
            iss >> current.specular.r >> current.specular.g >> current.specular.b;
        } else if (cmd == "Ke") {
            iss >> current.emissive.r >> current.emissive.g >> current.emissive.b;
        } else if (cmd == "Ns") {
            iss >> current.shininess;
            current.shininess = std::max(current.shininess, 4.0f);
        } else if (cmd == "map_Kd") {
            std::string texFile;
            iss >> texFile;
            const std::filesystem::path fullTex = mtlDir / texFile;
            current.diffuseTex = loadTexture2D(fullTex.string());
            current.hasTexture = (current.diffuseTex != 0);
        }
    }

    if (hasCurrent) {
        materials[current.name] = current;
    }
    return materials;
}

bool Aircraft::loadModel(const std::string& objPath) {
    releaseGL();

    const std::string resolvedObj = AssetPath::resolve(objPath);
    std::ifstream file(resolvedObj);
    if (!file.is_open()) {
        std::cerr << "[Aircraft Error] Failed to open OBJ file: " << resolvedObj << "\n";
        return false;
    }

    const std::filesystem::path objDir = std::filesystem::path(resolvedObj).parent_path();

    std::vector<glm::vec3> rawPositions;
    std::vector<glm::vec2> rawTexCoords;
    std::vector<glm::vec3> rawNormals;
    std::unordered_map<std::string, AircraftMaterial> materials;

    struct RawTriangle {
        AircraftVertex v[3];
    };
    std::vector<std::string> matOrder;
    std::unordered_map<std::string, std::vector<RawTriangle>> buckets;
    std::string activeMaterial = "Default";
    matOrder.push_back(activeMaterial);

    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd) || cmd[0] == '#') {
            continue;
        }

        if (cmd == "mtllib") {
            std::string mtlFile;
            iss >> mtlFile;
            const auto loadedMats = loadMtlFile((objDir / mtlFile).string());
            materials.insert(loadedMats.begin(), loadedMats.end());
        } else if (cmd == "usemtl") {
            iss >> activeMaterial;
            if (buckets.find(activeMaterial) == buckets.end()) {
                matOrder.push_back(activeMaterial);
            }
        } else if (cmd == "v") {
            glm::vec3 p(0.0f);
            iss >> p.x >> p.y >> p.z;
            rawPositions.push_back(p);
        } else if (cmd == "vt") {
            glm::vec2 uv(0.0f);
            iss >> uv.x >> uv.y;
            rawTexCoords.push_back(uv);
        } else if (cmd == "vn") {
            glm::vec3 n(0.0f, 1.0f, 0.0f);
            iss >> n.x >> n.y >> n.z;
            if (glm::dot(n, n) > 1e-8f) {
                n = glm::normalize(n);
            }
            rawNormals.push_back(n);
        } else if (cmd == "f") {
            std::vector<ObjFaceCorner> corners;
            std::string tok;
            while (iss >> tok) {
                corners.push_back(parseFaceToken(
                    tok,
                    static_cast<int>(rawPositions.size()),
                    static_cast<int>(rawTexCoords.size()),
                    static_cast<int>(rawNormals.size())
                ));
            }
            if (corners.size() < 3) {
                continue;
            }

            // Fan-triangulate arbitrary convex/simple polygon faces
            for (size_t i = 1; i + 1 < corners.size(); ++i) {
                const ObjFaceCorner triCorners[3] = { corners[0], corners[i], corners[i + 1] };
                RawTriangle tri{};
                bool needsFaceNormal = false;

                for (int k = 0; k < 3; ++k) {
                    const ObjFaceCorner& fc = triCorners[k];
                    if (fc.vIdx >= 0 && fc.vIdx < static_cast<int>(rawPositions.size())) {
                        tri.v[k].position = rawPositions[static_cast<size_t>(fc.vIdx)];
                    }
                    if (fc.vtIdx >= 0 && fc.vtIdx < static_cast<int>(rawTexCoords.size())) {
                        tri.v[k].texCoord = rawTexCoords[static_cast<size_t>(fc.vtIdx)];
                    }
                    if (fc.vnIdx >= 0 && fc.vnIdx < static_cast<int>(rawNormals.size())) {
                        tri.v[k].normal = rawNormals[static_cast<size_t>(fc.vnIdx)];
                    } else {
                        needsFaceNormal = true;
                    }
                }

                if (needsFaceNormal) {
                    const glm::vec3 e1 = tri.v[1].position - tri.v[0].position;
                    const glm::vec3 e2 = tri.v[2].position - tri.v[0].position;
                    const glm::vec3 c = glm::cross(e1, e2);
                    const glm::vec3 fn = (glm::dot(c, c) > 1e-10f) ? glm::normalize(c) : glm::vec3(0.0f, 1.0f, 0.0f);
                    for (int k = 0; k < 3; ++k) {
                        tri.v[k].normal = fn;
                    }
                }

                buckets[activeMaterial].push_back(tri);
            }
        }
    }

    if (rawPositions.empty()) {
        std::cerr << "[Aircraft Error] OBJ contained no vertex positions: " << resolvedObj << "\n";
        return false;
    }

    // Assemble packed vertex/index buffers grouped by material section
    std::vector<AircraftVertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<uint32_t> cockpitIndices;

    for (const std::string& matName : matOrder) {
        auto it = buckets.find(matName);
        if (it == buckets.end() || it->second.empty()) {
            continue;
        }

        AircraftMeshSection section;
        section.startIndex = static_cast<uint32_t>(indices.size());
        section.cockpitStartIndex = static_cast<uint32_t>(cockpitIndices.size());
        auto matIt = materials.find(matName);
        if (matIt != materials.end()) {
            section.material = matIt->second;
        } else {
            section.material.name = matName;
        }

        const bool isCanopy = (matName == "CanopyGlass");
        for (const RawTriangle& tri : it->second) {
            uint32_t triIdx[3] = { 0, 0, 0 };
            for (int k = 0; k < 3; ++k) {
                const uint32_t idx = static_cast<uint32_t>(vertices.size());
                vertices.push_back(tri.v[k]);
                indices.push_back(idx);
                triIdx[k] = idx;
            }
            if (!isCanopy) {
                const glm::vec3 p0 = tri.v[0].position;
                const glm::vec3 p1 = tri.v[1].position;
                const glm::vec3 p2 = tri.v[2].position;
                const float minZ = std::min({ p0.z, p1.z, p2.z });
                const float maxZ = std::max({ p0.z, p1.z, p2.z });
                const float maxY = std::max({ p0.y, p1.y, p2.y });
                const float minAbsX = std::min({ std::abs(p0.x), std::abs(p1.x), std::abs(p2.x) });
                const bool touchesCockpitWell =
                    (maxZ > -3.95f && minZ < -1.35f && minAbsX < 0.78f && maxY > 0.14f);
                if (!touchesCockpitWell) {
                    cockpitIndices.push_back(triIdx[0]);
                    cockpitIndices.push_back(triIdx[1]);
                    cockpitIndices.push_back(triIdx[2]);
                }
            }
        }
        section.indexCount = static_cast<uint32_t>(indices.size()) - section.startIndex;
        section.cockpitIndexCount = static_cast<uint32_t>(cockpitIndices.size()) - section.cockpitStartIndex;
        m_sections.push_back(section);
    }

    m_vertexCount = vertices.size();
    m_triangleCount = indices.size() / 3;

    // Derive conservative vertical/belly collision clearance radius from geometry
    float maxYDown = 1.0f;
    float maxSpan = 1.0f;
    for (const auto& v : vertices) {
        maxYDown = std::max(maxYDown, -v.position.y + 1.2f);
        maxSpan = std::max(maxSpan, std::abs(v.position.x));
    }
    m_boundingRadius = std::max(2.6f, std::min(maxSpan * 0.45f, maxYDown * 2.2f));

    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    glGenBuffers(1, &m_ebo);

    glBindVertexArray(m_vao);

    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(
        GL_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(vertices.size() * sizeof(AircraftVertex)),
        vertices.data(),
        GL_STATIC_DRAW
    );

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_ebo);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)),
        indices.data(),
        GL_STATIC_DRAW
    );

    const auto bindAttribs = []() {
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                              reinterpret_cast<void*>(offsetof(AircraftVertex, position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                              reinterpret_cast<void*>(offsetof(AircraftVertex, normal)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(AircraftVertex),
                              reinterpret_cast<void*>(offsetof(AircraftVertex, texCoord)));
    };
    bindAttribs();

    glGenVertexArrays(1, &m_cockpitVao);
    glGenBuffers(1, &m_cockpitEbo);
    glBindVertexArray(m_cockpitVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_cockpitEbo);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(cockpitIndices.size() * sizeof(uint32_t)),
        cockpitIndices.data(),
        GL_STATIC_DRAW
    );
    bindAttribs();

    glBindVertexArray(0);
    buildAttachedMeshes();
    return true;
}

void Aircraft::rotateLocal(float pitchDeltaRad, float yawDeltaRad, float rollDeltaRad) {
    // Incremental local-axis rotations prevent gimbal lock in 6-DOF flight:
    //   +pitch -> nose up   (around local +X)
    //   +yaw   -> nose left (around local +Y)
    //   +roll  -> bank right (around local -Z; right-hand rule moves +X toward -Y)
    const glm::quat qYaw   = glm::angleAxis(yawDeltaRad,   glm::vec3(0.0f, 1.0f,  0.0f));
    const glm::quat qPitch = glm::angleAxis(pitchDeltaRad, glm::vec3(1.0f, 0.0f,  0.0f));
    const glm::quat qRoll  = glm::angleAxis(rollDeltaRad,  glm::vec3(0.0f, 0.0f, -1.0f));

    m_orientation = glm::normalize(m_orientation * qYaw * qPitch * qRoll);
}

void Aircraft::setDamageVisualState(float scorchFactor, float enginePowerScale, bool crashedVisual) {
    m_damageScorch = std::clamp(scorchFactor, 0.0f, 1.0f);
    m_engineGlowScale = std::clamp(enginePowerScale, 0.0f, 1.0f);
    m_crashedVisual = crashedVisual;
}

void Aircraft::setGearDown(bool down, bool instant) {
    m_gearDown = down;
    if (instant) {
        m_gearDeployProgress = down ? 1.0f : 0.0f;
    }
}

void Aircraft::toggleGear() {
    setGearDown(!m_gearDown, false);
}

GearDeploymentState Aircraft::getGearDeploymentState() const {
    if (m_gearDeployProgress >= 0.985f) {
        return GearDeploymentState::Down;
    }
    if (m_gearDeployProgress <= 0.015f) {
        return GearDeploymentState::Up;
    }
    return GearDeploymentState::Moving;
}

std::array<glm::dvec3, 3> Aircraft::getLandingGearContactPoints() const {
    const float gearY = glm::mix(-0.61f, -1.12f, m_gearDeployProgress);
    const glm::dvec3 nose = m_position + glm::dvec3(m_orientation * glm::vec3(0.0f, gearY, -4.15f));
    const glm::dvec3 leftMain = m_position + glm::dvec3(m_orientation * glm::vec3(-1.85f, gearY, 0.95f));
    const glm::dvec3 rightMain = m_position + glm::dvec3(m_orientation * glm::vec3(1.85f, gearY, 0.95f));
    return { nose, leftMain, rightMain };
}

void Aircraft::setThrottle(float norm01) {
    m_throttle = std::clamp(norm01, 0.0f, 1.0f);
}

void Aircraft::setSpeed(float speed, bool syncEngine) {
    m_speed = std::clamp(speed, m_minSpeed, m_maxSpeed);
    m_velocity = getForward() * m_speed;
    if (m_speed > kGroundStopThresholdMps) {
        m_groundStoppedLatched = false;
    }
    if (syncEngine) {
        const float span = std::max(1.0f, m_maxSpeed - m_minSpeed);
        const float norm = std::clamp((m_speed - m_minSpeed) / span, 0.0f, 1.0f);
        m_throttle = norm;
        m_enginePower = norm;
        for (TwinEngineUnit& e : m_engines) {
            if (e.state == EngineLifecycleState::Running) {
                e.spool01 = norm * e.health01;
            }
        }
    }
}

void Aircraft::resetEnginesAndFuel(bool enginesRunning, float initialPower01) {
    const float clamped = std::clamp(initialPower01, 0.0f, 1.0f);
    m_fuelKg = kMaxFuelCapacityKg;
    m_fuelFlowKgPerHr = 0.0f;
    m_fuelStarved = false;
    m_throttle = enginesRunning ? clamped : 0.0f;
    m_enginePower = enginesRunning ? clamped : 0.0f;
    m_brakePressure01 = 0.0f;
    m_groundStoppedLatched = false;
    for (TwinEngineUnit& e : m_engines) {
        e.state = enginesRunning ? EngineLifecycleState::Running : EngineLifecycleState::Off;
        e.spool01 = enginesRunning ? clamped : 0.0f;
        e.health01 = 1.0f;
        e.egtCelsius = enginesRunning ? (385.0f + 465.0f * clamped) : 22.0f;
    }
}

bool Aircraft::commandEngineStart(int engineIdx) {
    if (isFuelEmpty()) {
        return false;
    }
    bool startedAny = false;
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        if (e.state != EngineLifecycleState::Failed && e.health01 > 0.15f) {
            if (e.state == EngineLifecycleState::Off || e.state == EngineLifecycleState::Shutdown) {
                e.state = EngineLifecycleState::Starting;
                startedAny = true;
            }
        }
    }
    m_fuelStarved = false;
    return startedAny;
}

void Aircraft::commandEngineShutdown(int engineIdx) {
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
            e.state = EngineLifecycleState::Shutdown;
        }
    }
}

bool Aircraft::toggleEngine(int engineIdx) {
    const int idx = std::clamp(engineIdx, 0, 1);
    const TwinEngineUnit& e = m_engines[static_cast<size_t>(idx)];
    if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
        commandEngineShutdown(idx);
        return true;
    }
    return commandEngineStart(idx);
}

void Aircraft::setEngineHealth(int engineIdx, float health01) {
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    const float h = std::clamp(health01, 0.0f, 1.0f);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        e.health01 = h;
        if (h <= 0.10f) {
            e.state = EngineLifecycleState::Failed;
            e.spool01 = 0.0f;
        }
    }
}

void Aircraft::failEngine(int engineIdx) {
    const int iStart = (engineIdx < 0) ? 0 : std::clamp(engineIdx, 0, 1);
    const int iEnd   = (engineIdx < 0) ? 1 : std::clamp(engineIdx, 0, 1);
    for (int i = iStart; i <= iEnd; ++i) {
        TwinEngineUnit& e = m_engines[static_cast<size_t>(i)];
        e.health01 = 0.0f;
        e.state = EngineLifecycleState::Failed;
        e.spool01 = 0.0f;
    }
}

const TwinEngineUnit& Aircraft::getEngine(int engineIdx) const {
    return m_engines[static_cast<size_t>(std::clamp(engineIdx, 0, 1))];
}

int Aircraft::getRunningEngineCount() const {
    int cnt = 0;
    for (const TwinEngineUnit& e : m_engines) {
        if (e.state == EngineLifecycleState::Running) {
            ++cnt;
        }
    }
    return cnt;
}

bool Aircraft::isAnyEngineRunningOrStarting() const {
    for (const TwinEngineUnit& e : m_engines) {
        if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
            return true;
        }
    }
    return false;
}

bool Aircraft::hasAnyEngineFailed() const {
    return m_engines[0].state == EngineLifecycleState::Failed ||
           m_engines[1].state == EngineLifecycleState::Failed;
}

float Aircraft::getEngineAsymmetryYawBias() const {
    const float s0 = (m_engines[0].state == EngineLifecycleState::Running) ? m_engines[0].spool01 : 0.0f;
    const float s1 = (m_engines[1].state == EngineLifecycleState::Running) ? m_engines[1].spool01 : 0.0f;
    return -(s0 - s1); // Positive if Right engine pushes nose LEFT, Negative if Left pushes nose RIGHT
}

void Aircraft::setFuelKg(float kg) {
    m_fuelKg = std::clamp(kg, 0.0f, kMaxFuelCapacityKg);
    if (m_fuelKg > 0.1f) {
        m_fuelStarved = false;
    }
}

void Aircraft::refuelFull() {
    m_fuelKg = kMaxFuelCapacityKg;
    m_fuelStarved = false;
}

const char* Aircraft::getEngineStateName(EngineLifecycleState state) {
    switch (state) {
    case EngineLifecycleState::Off:      return "OFF";
    case EngineLifecycleState::Starting: return "START";
    case EngineLifecycleState::Running:  return "RUN";
    case EngineLifecycleState::Shutdown: return "SHDN";
    case EngineLifecycleState::Failed:   return "FAIL";
    default:                             return "OFF";
    }
}

void Aircraft::setParkingBrake(bool engaged) {
    m_parkingBrake = engaged;
    if (!engaged) {
        m_groundStoppedLatched = false;
    }
}

bool Aircraft::toggleParkingBrake() {
    setParkingBrake(!m_parkingBrake);
    return m_parkingBrake;
}

float Aircraft::computeBeaconPulse(float simTimeSec) {
    const float t = std::fmod(std::max(0.0f, simTimeSec), 1.05f) / 1.05f;
    const float s = std::max(0.0f, std::sin(3.14159265f * t));
    return std::pow(s, 8.0f);
}

float Aircraft::computeStrobeFlash(float simTimeSec) {
    const float cyc = std::fmod(std::max(0.0f, simTimeSec), 1.40f);
    if (cyc < 0.055f) return 1.0f;
    if (cyc >= 0.145f && cyc < 0.200f) return 1.0f;
    return 0.0f;
}

void Aircraft::applyExteriorLightsToShader(const Shader& shader,
                                           const glm::dvec3& cameraWorldPos,
                                           float nightFactor,
                                           float weatherDarkness,
                                           float simTimeSec,
                                           bool disableSpotlights) const {
    shader.use();
    if (disableSpotlights) {
        shader.setInt("uAcLightMask", 0);
        return;
    }

    const float darkMix = std::clamp(std::max(nightFactor, weatherDarkness), 0.0f, 1.0f);
    m_cachedDarkMix = darkMix;
    const float landScale = m_extLights.landingLights ? glm::mix(0.42f, 6.40f, darkMix) : 0.0f;
    const float taxiScale = (m_extLights.taxiLights && m_gearDeployProgress > 0.70f)
        ? glm::mix(0.28f, 4.40f, darkMix)
        : 0.0f;

    glm::vec3 standCol(0.0f);
    if (m_extLights.parkingLights) {
        standCol += glm::vec3(1.00f, 0.84f, 0.56f) * glm::mix(0.14f, 1.45f, darkMix);
    }
    if (m_extLights.beaconLight) {
        standCol += glm::vec3(1.00f, 0.12f, 0.06f) * (computeBeaconPulse(simTimeSec) * glm::mix(0.08f, 1.15f, darkMix));
    }
    if (m_extLights.strobeLights) {
        standCol += glm::vec3(0.95f, 0.98f, 1.00f) * (computeStrobeFlash(simTimeSec) * glm::mix(0.05f, 0.85f, darkMix));
    }

    const bool hasLand  = (landScale > 0.001f);
    const bool hasTaxi  = (taxiScale > 0.001f);
    const bool hasStand = (glm::dot(standCol, standCol) > 1e-6f);
    const int lightMask = (hasLand ? 1 : 0) | (hasTaxi ? 2 : 0) | (hasStand ? 4 : 0);
    shader.setInt("uAcLightMask", lightMask);
    if (lightMask == 0) {
        return;
    }

    const auto toCamRel = [&](const glm::vec3& localPt) -> glm::vec3 {
        const glm::dvec3 worldPt = m_position + glm::dvec3(m_orientation * localPt);
        return glm::vec3(worldPt - cameraWorldPos);
    };

    const glm::vec3 acCenterRel = glm::vec3(m_position - cameraWorldPos);
    const glm::vec3 landDir = glm::normalize(m_orientation * glm::vec3(0.0f, -0.096f, -0.995f));
    const glm::vec3 taxiDir = glm::normalize(m_orientation * glm::vec3(0.0f, -0.145f, -0.989f));

    // Conservative tight bounding sphere enclosing active spots + omni halo for 3-ALU GPU early-out
    glm::vec4 lightBound(acCenterRel, 86.0f * 86.0f);
    if (hasLand) {
        lightBound = glm::vec4(acCenterRel + landDir * 280.0f, 415.0f * 415.0f);
    } else if (hasTaxi) {
        lightBound = glm::vec4(acCenterRel + taxiDir * 95.0f, 140.0f * 140.0f);
    }
    shader.setVec4("uAcLightBound", lightBound);

    if (hasLand) {
        shader.setVec3("uAcLandPosL", toCamRel(glm::vec3(-1.90f, -0.06f, -1.20f)));
        shader.setVec3("uAcLandPosR", toCamRel(glm::vec3(+1.90f, -0.06f, -1.20f)));
        shader.setVec3("uAcLandDir", landDir);
        shader.setVec3("uAcLandColor", glm::vec3(0.98f, 0.99f, 1.00f) * landScale);
    }
    if (hasTaxi) {
        shader.setVec3("uAcTaxiPos", toCamRel(glm::vec3(0.0f, -0.66f, -4.24f)));
        shader.setVec3("uAcTaxiDir", taxiDir);
        shader.setVec3("uAcTaxiColor", glm::vec3(1.00f, 0.93f, 0.78f) * taxiScale);
    }
    if (hasStand) {
        shader.setVec3("uAcStandPos", toCamRel(glm::vec3(0.0f, 0.80f, 0.15f)));
        shader.setVec3("uAcStandColor", standCol);
    }
}

float Aircraft::getFlapMaxSafeSpeedMps(int notch) {
    constexpr std::array<float, 4> kMaxSafeMps{ 250.0f, 150.0f, 128.0f, 112.0f };
    return kMaxSafeMps[std::clamp(notch, 0, 3)];
}

float Aircraft::getTargetFlapDegrees() const {
    constexpr std::array<float, 4> kNotchDegrees{ 0.0f, 10.0f, 20.0f, 30.0f };
    return kNotchDegrees[std::clamp(m_flapNotch, 0, 3)];
}

bool Aircraft::setFlapNotch(int notch, bool bypassSpeedCheck, bool instant) {
    const int clamped = std::clamp(notch, 0, 3);
    if (!bypassSpeedCheck && clamped > m_flapNotch) {
        if (m_speed > getFlapMaxSafeSpeedMps(clamped) + 0.5f) {
            m_flapOverspeedTimer = 2.2f;
            return false;
        }
    }
    m_flapNotch = clamped;
    if (instant) {
        m_flapAngleDeg = getTargetFlapDegrees();
    }
    return true;
}

bool Aircraft::stepFlaps(int deltaNotch) {
    return setFlapNotch(m_flapNotch + deltaNotch, false);
}

void Aircraft::update(const FlightControlInput& input,
                      float deltaTime,
                      const glm::vec3& windVector,
                      const glm::vec3& turbulenceAngular,
                      float turbulenceVertical,
                      const FlightDamageModifiers& damageMods) {
    const float dt = std::clamp(deltaTime, 0.0f, 0.05f);
    if (dt <= 0.0f) return;

    m_flapOverspeedTimer = std::max(0.0f, m_flapOverspeedTimer - dt);

    // Smoothly deploy or retract landing gear over ~2.2 seconds
    constexpr float kGearRate = 1.0f / 2.2f;
    if (m_gearDown) {
        m_gearDeployProgress = std::min(1.0f, m_gearDeployProgress + kGearRate * dt);
    } else {
        m_gearDeployProgress = std::max(0.0f, m_gearDeployProgress - kGearRate * dt);
    }

    // Smooth hydraulic flap transition toward commanded 0/10/20/30 deg notch
    if (m_flapNotch > 0 && m_speed > getFlapMaxSafeSpeedMps(m_flapNotch) + 12.0f) {
        m_flapNotch = std::max(0, m_flapNotch - 1);
        m_flapOverspeedTimer = 1.8f;
    }
    const float targetFlapDeg = getTargetFlapDegrees();
    const float flapAlpha = 1.0f - std::exp(-5.2f * dt);
    m_flapAngleDeg += (targetFlapDeg - m_flapAngleDeg) * flapAlpha;
    if (std::abs(targetFlapDeg - m_flapAngleDeg) < 0.05f) {
        m_flapAngleDeg = targetFlapDeg;
    }

    const float surfAlpha = 1.0f - std::exp(-12.0f * dt);
    if (damageMods.controlsLocked) {
        // Post-crash arrest: disable pilot controls & bring wreckage cleanly to rest
        const float stopAlpha = 1.0f - std::exp(-6.5f * dt);
        m_pitchRate += (0.0f - m_pitchRate) * stopAlpha;
        m_rollRate  += (0.0f - m_rollRate)  * stopAlpha;
        m_yawRate   += (0.0f - m_yawRate)   * stopAlpha;
        m_verticalVel += (0.0f - m_verticalVel) * stopAlpha;
        m_throttle = 0.0f;
        m_enginePower += (0.0f - m_enginePower) * stopAlpha;
        m_fuelFlowKgPerHr = 0.0f;
        for (TwinEngineUnit& e : m_engines) {
            e.state = EngineLifecycleState::Failed;
            e.spool01 += (0.0f - e.spool01) * stopAlpha;
            e.egtCelsius += (22.0f - e.egtCelsius) * stopAlpha;
        }
        m_aileronDeflectionDeg += (0.0f - m_aileronDeflectionDeg) * surfAlpha;
        m_elevatorDeflectionDeg += (0.0f - m_elevatorDeflectionDeg) * surfAlpha;
        m_rudderDeflectionDeg += (0.0f - m_rudderDeflectionDeg) * surfAlpha;
        m_speed = std::max(0.0f, m_speed - 140.0f * dt);
        if (m_speed > 0.25f) {
            const glm::vec3 fwdFlat = glm::normalize(glm::vec3(getForward().x, 0.0f, getForward().z) + glm::vec3(0.0f, 0.0f, -1e-4f));
            m_velocity = fwdFlat * m_speed;
            m_position += glm::dvec3(m_velocity) * static_cast<double>(dt);
        } else {
            m_speed = 0.0f;
            m_velocity = glm::vec3(0.0f);
        }
        return;
    }

    // Flap aerodynamic stability & drag influence (0..1 fraction)
    const float flapFrac = std::clamp(m_flapAngleDeg / 30.0f, 0.0f, 1.0f);
    const float flapHandleScale = 1.0f - 0.22f * flapFrac; // Slower, steadier approach control feel
    const float flapDragScale = 1.0f - 0.34f * flapFrac;   // 30 deg landing flaps lower cruise/approach speed
    const float gearDragScale = 1.0f - 0.05f * m_gearDeployProgress;

    // Maximum rotational rates (radians/sec) and acceleration constants
    constexpr float kMaxPitchRate = glm::radians(58.0f);
    constexpr float kMaxRollRate  = glm::radians(115.0f);
    constexpr float kMaxYawRate   = glm::radians(46.0f);
    constexpr float kAngularBlend = 9.0f;

    constexpr float kThrottleRate = 0.68f;   // 0% -> 100% throttle travel in ~1.47s
    constexpr float kEngineSpool = 2.8f;     // Turbine spool lag rate (1/s)
    constexpr float kVerticalSpeed = 72.0f;
    constexpr float kVerticalBlend = 8.0f;

    const float auth = std::clamp(damageMods.controlAuthority, 0.1f, 1.0f);

    // Smooth animated deflections of ailerons, elevator, and rudder
    m_aileronDeflectionDeg  += (input.roll  * 20.0f * auth - m_aileronDeflectionDeg)  * surfAlpha;
    m_elevatorDeflectionDeg += (input.pitch * 22.0f * auth - m_elevatorDeflectionDeg) * surfAlpha;
    m_rudderDeflectionDeg   += (input.yaw   * 24.0f * auth - m_rudderDeflectionDeg)   * surfAlpha;

    // Smooth exponential approach toward commanded control rates (scaled by structural health & flap damping)
    const float angAlpha = 1.0f - std::exp(-kAngularBlend * dt);
    m_pitchRate += (input.pitch * kMaxPitchRate * auth * flapHandleScale - m_pitchRate) * angAlpha;
    if (damageMods.onGround) {
        // Keep wings level on tricycle main gear and prevent burying the nosewheel on ground taxi/rollout
        const float levelRollRate = -glm::radians(getRollDegrees()) * 5.0f;
        m_rollRate += (levelRollRate - m_rollRate) * angAlpha;
        if (getPitchDegrees() <= -1.5f && m_pitchRate < 0.0f) {
            m_pitchRate = 0.0f;
        }
    } else {
        m_rollRate += (input.roll * kMaxRollRate * auth * flapHandleScale - m_rollRate) * angAlpha;
    }
    m_yawRate   += (input.yaw   * kMaxYawRate   * auth * flapHandleScale - m_yawRate) * angAlpha;

    // Continuous throttle (0..1) -> Twin-engine turbine spool + Jet-A1 fuel consumption
    m_throttle = std::clamp(m_throttle + input.throttle * kThrottleRate * dt, 0.0f, 1.0f);
    const float dmgSpeedScale = std::clamp(damageMods.maxSpeedScale, 0.05f, 1.0f);
    const float engineAlpha = 1.0f - std::exp(-kEngineSpool * dt);

    if (m_fuelKg <= 0.005f) {
        m_fuelKg = 0.0f;
        m_fuelStarved = true;
        for (TwinEngineUnit& e : m_engines) {
            if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
                e.state = EngineLifecycleState::Shutdown;
            }
        }
    }

    float totalFuelBurnKgPerSec = 0.0f;
    int runningCount = 0;
    float sumRunningPower = 0.0f;
    for (TwinEngineUnit& e : m_engines) {
        const float maxAllowed = std::min(e.health01, dmgSpeedScale);
        if (e.state == EngineLifecycleState::Starting) {
            e.spool01 = std::min(maxAllowed * 0.26f, e.spool01 + dt * 0.18f);
            e.egtCelsius += (610.0f - e.egtCelsius) * std::min(1.0f, dt * 1.6f);
            totalFuelBurnKgPerSec += 0.12f;
            if (e.spool01 >= std::min(0.24f, maxAllowed * 0.25f)) {
                e.state = EngineLifecycleState::Running;
            }
        } else if (e.state == EngineLifecycleState::Running) {
            ++runningCount;
            const float targetSp = m_throttle * maxAllowed;
            e.spool01 += (targetSp - e.spool01) * engineAlpha;
            const float targetEgt = 385.0f + 465.0f * e.spool01 + (1.0f - e.health01) * 145.0f;
            e.egtCelsius += (targetEgt - e.egtCelsius) * std::min(1.0f, dt * 2.5f);
            totalFuelBurnKgPerSec += 0.09f + 0.56f * e.spool01;
            sumRunningPower += e.spool01;
        } else if (e.state == EngineLifecycleState::Shutdown) {
            e.spool01 = std::max(0.0f, e.spool01 - dt * 0.22f);
            e.egtCelsius += (24.0f - e.egtCelsius) * std::min(1.0f, dt * 0.85f);
            if (e.spool01 <= 0.01f) {
                e.spool01 = 0.0f;
                e.state = EngineLifecycleState::Off;
            }
        } else if (e.state == EngineLifecycleState::Failed) {
            e.spool01 = std::max(0.0f, e.spool01 - dt * 0.55f);
            e.egtCelsius += (26.0f - e.egtCelsius) * std::min(1.0f, dt * 1.1f);
        } else {
            e.spool01 = 0.0f;
            e.egtCelsius += (22.0f - e.egtCelsius) * std::min(1.0f, dt * 0.8f);
        }
    }

    if (totalFuelBurnKgPerSec > 0.0f && m_fuelKg > 0.0f) {
        const float consumed = std::min(m_fuelKg, totalFuelBurnKgPerSec * dt);
        m_fuelKg -= consumed;
        m_fuelFlowKgPerHr = totalFuelBurnKgPerSec * 3600.0f;
        if (m_fuelKg <= 0.005f) {
            m_fuelKg = 0.0f;
            m_fuelStarved = true;
            for (TwinEngineUnit& e : m_engines) {
                if (e.state == EngineLifecycleState::Running || e.state == EngineLifecycleState::Starting) {
                    e.state = EngineLifecycleState::Shutdown;
                }
            }
        }
    } else {
        m_fuelFlowKgPerHr = 0.0f;
    }

    // Effective thrust capacity: 2 engines = 1.0x average spool; 1 engine = 0.56x thrust; 0 engines = 0 thrust glide
    if (runningCount == 2) {
        m_enginePower = 0.5f * sumRunningPower;
    } else if (runningCount == 1) {
        m_enginePower = 0.56f * sumRunningPower;
    } else {
        m_enginePower = 0.0f;
    }

    // Asymmetric thrust yaw/roll torque when Left and Right engines produce unequal thrust
    const float thrustDiff = ((m_engines[0].state == EngineLifecycleState::Running) ? m_engines[0].spool01 : 0.0f) -
                             ((m_engines[1].state == EngineLifecycleState::Running) ? m_engines[1].spool01 : 0.0f);
    const float asymYawRate  = -thrustDiff * glm::radians(3.4f);
    const float asymRollRate =  thrustDiff * glm::radians(2.8f);

    // Apply pilot control rotations plus damaged structural asymmetry, engine-out yaw & storm buffeting
    rotateLocal(
        (m_pitchRate + turbulenceAngular.x + damageMods.damagedTorqueBias.x) * dt,
        (m_yawRate   + turbulenceAngular.y + damageMods.damagedTorqueBias.y + asymYawRate) * dt,
        (m_rollRate  + turbulenceAngular.z + damageMods.damagedTorqueBias.z + asymRollRate) * dt
    );

    const float targetBrakeCmd = std::clamp(input.brake, 0.0f, 1.0f);
    if (targetBrakeCmd > 0.01f) {
        m_brakePressure01 = std::min(1.0f, m_brakePressure01 + targetBrakeCmd * 3.6f * dt);
    } else {
        m_brakePressure01 = std::max(0.0f, m_brakePressure01 - 4.8f * dt);
    }

    if (damageMods.onGround) {
        // Real longitudinal ground rollout, wheel braking, parking brake hold & static friction latch
        const float aeroDrag = (0.00048f + 0.00038f * flapFrac) * m_speed * m_speed + 0.75f * flapFrac;
        const float rollDrag = std::max(0.35f, damageMods.groundRollingDrag);
        const float wheelBrakeDecel = 13.5f * m_brakePressure01;
        const float driveAccel = (runningCount == 0)
            ? 0.0f
            : ((m_throttle < 0.05f)
                ? (0.65f * m_enginePower)
                : (m_enginePower * 52.0f * dmgSpeedScale + std::max(0.0f, input.throttle) * 10.0f * dmgSpeedScale));

        float slopeAccel = 0.0f;
        if (!m_parkingBrake && m_brakePressure01 < 0.05f && std::abs(damageMods.groundSlopeSin) > 0.025f) {
            slopeAccel = 9.81f * (damageMods.groundSlopeSin - std::copysign(0.025f, damageMods.groundSlopeSin));
        }
        const float forwardDrive = driveAccel + slopeAccel;

        if (m_parkingBrake) {
            float nextSpeed = std::max(0.0f, m_speed - (34.0f + aeroDrag + rollDrag) * dt);
            if (nextSpeed <= 0.55f) {
                nextSpeed = 0.0f;
                m_groundStoppedLatched = true;
            }
            m_speed = nextSpeed;
        } else if (m_groundStoppedLatched) {
            const float breakawayThresh = rollDrag + wheelBrakeDecel + 0.35f;
            if (forwardDrive > breakawayThresh && m_brakePressure01 < 0.20f) {
                m_groundStoppedLatched = false;
                m_speed = std::clamp((forwardDrive - rollDrag - wheelBrakeDecel) * dt, 0.0f, m_maxSpeed);
            } else {
                m_speed = 0.0f;
            }
        } else {
            const float netAccel = forwardDrive - (rollDrag + aeroDrag + wheelBrakeDecel);
            float nextSpeed = std::clamp(m_speed + netAccel * dt, 0.0f, m_maxSpeed);
            if (nextSpeed <= kGroundStopThresholdMps && (m_brakePressure01 > 0.08f || forwardDrive <= rollDrag)) {
                nextSpeed = 0.0f;
                m_groundStoppedLatched = true;
            }
            m_speed = nextSpeed;
        }
    } else {
        m_groundStoppedLatched = false;
        const float unpoweredMinTarget = (runningCount == 0) ? 0.0f : 38.0f;
        const float effectiveMaxSpeed = (runningCount == 0)
            ? 0.0f
            : std::max(unpoweredMinTarget, m_maxSpeed * dmgSpeedScale * flapDragScale * gearDragScale);
        const float targetSpeed = (runningCount == 0)
            ? 0.0f
            : std::clamp(m_enginePower * m_maxSpeed * flapDragScale * gearDragScale, m_minSpeed, effectiveMaxSpeed);
        const float speedDiff = targetSpeed - m_speed;
        const float accelRate = (runningCount == 0)
            ? (8.5f + 16.0f * flapFrac + 6.0f * m_gearDeployProgress)
            : ((speedDiff >= 0.0f)
                ? (28.0f + 44.0f * m_enginePower)
                : (24.0f + 28.0f * flapFrac + 8.0f * m_gearDeployProgress));
        const float maxStep = accelRate * dt;
        float nextSpeed = (std::abs(speedDiff) <= maxStep)
            ? targetSpeed
            : (m_speed + std::copysign(maxStep, speedDiff));
        if (runningCount > 0 && std::abs(input.throttle) > 0.01f) {
            nextSpeed += input.throttle * 12.0f * dmgSpeedScale * dt;
        }
        m_speed = std::clamp(nextSpeed, m_minSpeed, m_maxSpeed);
    }

    // Direct vertical thruster control (R = climb, F = descend) + flap gust damping + airborne unpowered glide sink
    const float vertAlpha = 1.0f - std::exp(-kVerticalBlend * dt);
    const float unpoweredSinkBias = (!damageMods.onGround && runningCount == 0 && std::abs(input.vertical) < 0.05f && m_speed < 65.0f) ? -4.8f : 0.0f;
    m_verticalVel += (input.vertical * kVerticalSpeed * auth + unpoweredSinkBias - m_verticalVel) * vertAlpha;
    if (damageMods.onGround && input.vertical >= -0.05f && m_verticalVel < 0.0f) {
        m_verticalVel = 0.0f;
    }
    const float dampedTurbVert = damageMods.onGround ? 0.0f : turbulenceVertical * (1.0f - 0.30f * flapFrac);

    // Integrate 6-DOF displacement; on ground, tires resist wind drift and settle strictly to zero when stopped
    const glm::vec3 forwardVec = getForward();
    if (damageMods.onGround) {
        if (m_speed <= 0.001f && input.vertical <= 0.01f && std::abs(m_verticalVel) < 0.01f) {
            m_velocity = glm::vec3(0.0f);
        } else {
            glm::vec3 moveFwd = (forwardVec.y > 0.015f)
                ? forwardVec
                : glm::normalize(glm::vec3(forwardVec.x, 0.0f, forwardVec.z) + glm::vec3(0.0f, 0.0f, -1e-5f));
            m_velocity = moveFwd * m_speed + glm::vec3(0.0f, std::max(0.0f, m_verticalVel), 0.0f);
            m_position += glm::dvec3(m_velocity) * static_cast<double>(dt);
        }
    } else {
        const glm::vec3 windDrift = windVector * 0.42f;
        m_velocity = forwardVec * m_speed + windDrift + glm::vec3(0.0f, m_verticalVel + dampedTurbVert, 0.0f);
        m_position += glm::dvec3(m_velocity) * static_cast<double>(dt);
    }
    m_position.y = std::clamp(m_position.y, -10.0, static_cast<double>(m_maxAltitude));
}

glm::mat4 Aircraft::getModelMatrix(const glm::dvec3& cameraWorldPos) const {
    const glm::vec3 relPos(
        static_cast<float>(m_position.x - cameraWorldPos.x),
        static_cast<float>(m_position.y),
        static_cast<float>(m_position.z - cameraWorldPos.z)
    );
    const glm::mat4 translation = glm::translate(glm::mat4(1.0f), relPos);
    const glm::mat4 rotation = glm::mat4_cast(m_orientation);
    return translation * rotation;
}

void Aircraft::buildAttachedMeshes() {
    releaseAttachedMeshes();
    m_flapMesh         = createBeveledSurfaceMesh(1.075f, 0.48f, 0.048f, 0.012f);
    m_aileronMesh      = createBeveledSurfaceMesh(1.025f, 0.36f, 0.036f, 0.010f);
    m_elevatorMesh     = createBeveledSurfaceMesh(1.050f, 0.36f, 0.032f, 0.009f);
    m_rudderMesh       = createVerticalRudderMesh(1.36f, 0.44f, 0.30f, 0.038f);
    m_gearStrutMesh    = createStrutMesh();
    m_gearTireMesh     = createTireMesh();
    m_gearWheelRimMesh = createWheelRimMesh();
    m_gearDoorMesh     = createBoxMesh(glm::vec3(0.22f, 0.022f, 0.28f));
    m_lightBulbMesh    = createBulbSphereMesh();
    m_lightBezelMesh   = createBezelRingMesh();
    m_flapTrackMesh    = createFlapTrackMesh();
    m_beamConeMesh     = createBeamConeMesh();
}

void Aircraft::releaseAttachedMeshes() {
    destroyAttachMesh(m_flapMesh);
    destroyAttachMesh(m_aileronMesh);
    destroyAttachMesh(m_elevatorMesh);
    destroyAttachMesh(m_rudderMesh);
    destroyAttachMesh(m_gearStrutMesh);
    destroyAttachMesh(m_gearTireMesh);
    destroyAttachMesh(m_gearWheelRimMesh);
    destroyAttachMesh(m_gearDoorMesh);
    destroyAttachMesh(m_lightBulbMesh);
    destroyAttachMesh(m_lightBezelMesh);
    destroyAttachMesh(m_flapTrackMesh);
    destroyAttachMesh(m_beamConeMesh);
}

namespace {

struct AttachDrawSpec {
    const AircraftAttachMesh* mesh = nullptr;
    glm::mat4 localMtx{ 1.0f };
    glm::vec3 diffuse{ 0.75f };
    glm::vec3 specular{ 0.45f };
    glm::vec3 emissive{ 0.0f };
    float shininess = 48.0f;
    bool castShadow = true;
    int matKind = 0;
};

void buildAttachDrawList(const AircraftAttachMesh& flapMesh,
                         const AircraftAttachMesh& aileronMesh,
                         const AircraftAttachMesh& elevatorMesh,
                         const AircraftAttachMesh& rudderMesh,
                         const AircraftAttachMesh& strutMesh,
                         const AircraftAttachMesh& tireMesh,
                         const AircraftAttachMesh& rimMesh,
                         const AircraftAttachMesh& doorMesh,
                         const AircraftAttachMesh& trackMesh,
                         const AircraftAttachMesh& bulbMesh,
                         const AircraftAttachMesh& bezelMesh,
                         float flapDeg,
                         float aileronDeg,
                         float elevatorDeg,
                         float rudderDeg,
                         float gearProg,
                         const AircraftExteriorLights& lights,
                         float simTimeSec,
                         float nightFactor,
                         std::vector<AttachDrawSpec>& outDraws) {
    outDraws.clear();
    outDraws.reserve(44);

    const auto makeHingedSurface = [](const glm::vec3& pos, float dihedralZDeg, float sweepYDeg, float deflectXDeg) {
        glm::mat4 m = glm::translate(glm::mat4(1.0f), pos);
        m = glm::rotate(m, glm::radians(dihedralZDeg), glm::vec3(0.0f, 0.0f, 1.0f));
        m = glm::rotate(m, glm::radians(sweepYDeg),    glm::vec3(0.0f, 1.0f, 0.0f));
        m = glm::rotate(m, glm::radians(deflectXDeg),  glm::vec3(1.0f, 0.0f, 0.0f));
        return m;
    };

    const glm::vec3 kFlapColor(0.88f, 0.36f, 0.11f);
    const glm::vec3 kSurfColor(0.11f, 0.36f, 0.78f);
    const glm::vec3 kStrutColor(0.76f, 0.78f, 0.82f);
    const glm::vec3 kRimColor(0.68f, 0.71f, 0.76f);
    const glm::vec3 kBezelColor(0.28f, 0.31f, 0.36f);
    const glm::vec3 kTireColor(0.10f, 0.11f, 0.12f);
    const glm::vec3 kDoorColor(0.88f, 0.90f, 0.94f);
    const glm::vec3 kTrackColor(0.84f, 0.86f, 0.90f);

    // 1. Inboard Flaps (both deflect downward +X rotation on deployment) + Under-Wing Flap Track Fairings
    outDraws.push_back({ &flapMesh, makeHingedSurface(glm::vec3(-2.825f, -0.01f, 1.88f), -3.5f, +4.5f, +flapDeg), kFlapColor, glm::vec3(0.60f), glm::vec3(0.0f), 78.0f, true, 7 });
    outDraws.push_back({ &flapMesh, makeHingedSurface(glm::vec3(+2.825f, -0.01f, 1.88f), +3.5f, -4.5f, +flapDeg), kFlapColor, glm::vec3(0.60f), glm::vec3(0.0f), 78.0f, true, 7 });
    for (float tx : { -3.45f, -2.18f, +2.18f, +3.45f }) {
        const float ty = (std::abs(tx) > 3.0f) ? -0.045f : -0.025f;
        outDraws.push_back({ &trackMesh, glm::translate(glm::mat4(1.0f), glm::vec3(tx, ty, 1.80f)), kTrackColor, glm::vec3(0.55f), glm::vec3(0.0f), 64.0f, true, 6 });
    }

    // 2. Outboard Ailerons (+roll => right wing down: right aileron UP (-deg), left aileron DOWN (+deg))
    outDraws.push_back({ &aileronMesh, makeHingedSurface(glm::vec3(-5.075f, +0.13f, 2.08f), -3.3f, +5.0f, +aileronDeg), kSurfColor, glm::vec3(0.62f), glm::vec3(0.0f), 84.0f, true, 7 });
    outDraws.push_back({ &aileronMesh, makeHingedSurface(glm::vec3(+5.075f, +0.13f, 2.08f), +3.3f, -5.0f, -aileronDeg), kSurfColor, glm::vec3(0.62f), glm::vec3(0.0f), 84.0f, true, 7 });

    // 3. T-tail Elevators (+pitch => nose up: trailing edge UP (-deg))
    outDraws.push_back({ &elevatorMesh, makeHingedSurface(glm::vec3(-1.29f, 2.64f, 6.46f), -1.5f, +5.5f, -elevatorDeg), kSurfColor, glm::vec3(0.62f), glm::vec3(0.0f), 84.0f, true, 7 });
    outDraws.push_back({ &elevatorMesh, makeHingedSurface(glm::vec3(+1.29f, 2.64f, 6.46f), +1.5f, -5.5f, -elevatorDeg), kSurfColor, glm::vec3(0.62f), glm::vec3(0.0f), 84.0f, true, 7 });

    // 4. Swept Vertical Fin Rudder (+yaw => nose left: trailing edge LEFT (-rot around 16 deg hinge))
    {
        const glm::vec3 hingeAxis = glm::normalize(glm::vec3(0.0f, std::cos(glm::radians(16.0f)), std::sin(glm::radians(16.0f))));
        glm::mat4 m = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.12f, 5.75f));
        m = glm::rotate(m, glm::radians(-rudderDeg), hingeAxis);
        outDraws.push_back({ &rudderMesh, m, kSurfColor, glm::vec3(0.62f), glm::vec3(0.0f), 84.0f, true, 7 });
    }

    // 5. Retractable Tricycle Landing Gear + Wheel Hubs + Wheel Well Doors
    const float deployT = glm::smoothstep(0.10f, 0.96f, gearProg);
    const float retractFrac = 1.0f - deployT;
    const float doorOpen = glm::smoothstep(0.02f, 0.36f, gearProg);
    const float hideScale = glm::smoothstep(0.02f, 0.14f, gearProg);

    {
        glm::mat4 noseDoor = glm::translate(glm::mat4(1.0f), glm::vec3(0.22f, -0.46f, -4.15f));
        noseDoor = glm::rotate(noseDoor, glm::radians(-84.0f * doorOpen), glm::vec3(0.0f, 0.0f, 1.0f));
        noseDoor = glm::translate(noseDoor, glm::vec3(-0.22f, 0.0f, 0.0f));
        outDraws.push_back({ &doorMesh, noseDoor, kDoorColor, glm::vec3(0.50f), glm::vec3(0.0f), 64.0f, true, 6 });

        for (int side : { -1, 1 }) {
            const float sx = static_cast<float>(side);
            glm::mat4 mainDoor = glm::translate(glm::mat4(1.0f), glm::vec3(sx * 1.48f, -0.09f, 0.95f));
            mainDoor = glm::rotate(mainDoor, glm::radians(sx * 82.0f * doorOpen), glm::vec3(0.0f, 0.0f, 1.0f));
            mainDoor = glm::scale(mainDoor, glm::vec3(1.25f, 1.0f, 1.05f));
            outDraws.push_back({ &doorMesh, mainDoor, kDoorColor, glm::vec3(0.50f), glm::vec3(0.0f), 64.0f, true, 6 });
        }
    }

    if (hideScale > 0.02f) {
        // Nose gear: retract aft (+Z) around +X into nose fuselage bay (bottom touches Y = -1.12m)
        {
            const float strutLen = 0.75f * hideScale;
            const float tireR = 0.17f * hideScale;
            glm::mat4 leg = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -0.20f, -4.15f));
            leg = glm::rotate(leg, glm::radians(-88.0f * retractFrac), glm::vec3(1.0f, 0.0f, 0.0f));
            glm::mat4 strutM = glm::scale(leg, glm::vec3(1.05f, strutLen, 1.05f));
            glm::mat4 wheelM = glm::scale(glm::translate(leg, glm::vec3(0.0f, -strutLen, 0.0f)),
                                          glm::vec3(0.14f * hideScale, tireR, tireR));
            outDraws.push_back({ &strutMesh, strutM, kStrutColor, glm::vec3(0.85f), glm::vec3(0.0f), 128.0f, true, 1 });
            outDraws.push_back({ &tireMesh,  wheelM, kTireColor,  glm::vec3(0.15f), glm::vec3(0.0f), 22.0f,  true, 4 });
            outDraws.push_back({ &rimMesh,   wheelM, kRimColor,   glm::vec3(0.88f), glm::vec3(0.0f), 132.0f, false, 1 });

            // Physical nose-gear taxi light housing bezel + lens mounted on lower nose oleo strut
            const bool taxiActive = lights.taxiLights && (gearProg > 0.70f);
            glm::mat4 taxiBezelM = glm::scale(glm::translate(leg, glm::vec3(0.0f, -strutLen * 0.62f, -0.09f)),
                                              glm::vec3(0.10f * hideScale, 0.10f * hideScale, 0.08f * hideScale));
            outDraws.push_back({ &bezelMesh, taxiBezelM, kBezelColor, glm::vec3(0.86f), glm::vec3(0.0f), 120.0f, false, 1 });

            glm::mat4 taxiLensM = glm::scale(glm::translate(leg, glm::vec3(0.0f, -strutLen * 0.62f, -0.095f)),
                                             glm::vec3(0.082f * hideScale, 0.082f * hideScale, 0.055f * hideScale));
            outDraws.push_back({
                &bulbMesh,
                taxiLensM,
                taxiActive ? glm::vec3(1.0f, 0.96f, 0.85f) : glm::vec3(0.18f, 0.20f, 0.22f),
                glm::vec3(0.8f),
                taxiActive ? glm::vec3(1.00f, 0.92f, 0.76f) * (1.6f + 1.9f * nightFactor) : glm::vec3(0.0f),
                160.0f,
                false,
                5
            });
        }

        // Left & Right Main gear outboard of rear nacelles (|X|=1.85m, bottom touches Y = -1.12m)
        for (int side : { -1, 1 }) {
            const float sx = static_cast<float>(side);
            const float strutLen = 0.80f * hideScale;
            const float tireR = 0.22f * hideScale;
            glm::mat4 leg = glm::translate(glm::mat4(1.0f), glm::vec3(sx * 1.85f, -0.10f, 0.95f));
            leg = glm::rotate(leg, glm::radians(-sx * 85.0f * retractFrac), glm::vec3(0.0f, 0.0f, 1.0f));
            glm::mat4 strutM = glm::scale(leg, glm::vec3(1.25f, strutLen, 1.25f));
            glm::mat4 wheelM = glm::scale(glm::translate(leg, glm::vec3(0.0f, -strutLen, 0.0f)),
                                          glm::vec3(0.19f * hideScale, tireR, tireR));
            outDraws.push_back({ &strutMesh, strutM, kStrutColor, glm::vec3(0.85f), glm::vec3(0.0f), 128.0f, true, 1 });
            outDraws.push_back({ &tireMesh,  wheelM, kTireColor,  glm::vec3(0.15f), glm::vec3(0.0f), 22.0f,  true, 4 });
            outDraws.push_back({ &rimMesh,   wheelM, kRimColor,   glm::vec3(0.88f), glm::vec3(0.0f), 132.0f, false, 1 });
        }
    }

    // 6. Exterior Aircraft Lighting Housings & Emitters
    const auto makeBulbMtx = [](const glm::vec3& pos, const glm::vec3& rad) {
        return glm::scale(glm::translate(glm::mat4(1.0f), pos), rad);
    };
    const float hdrBoost = 1.0f + 1.45f * nightFactor;

    // 6a. Dual Wing-Root Leading-Edge Landing Light Parabolic Bezels + High-Output Lenses
    const glm::vec3 landEmis = lights.landingLights ? glm::vec3(1.0f, 0.99f, 0.95f) * (2.2f * hdrBoost) : glm::vec3(0.0f);
    for (float sx : { -1.90f, +1.90f }) {
        outDraws.push_back({
            &bezelMesh,
            makeBulbMtx(glm::vec3(sx, -0.06f, -1.14f), glm::vec3(0.135f, 0.105f, 0.09f)),
            kBezelColor, glm::vec3(0.86f), glm::vec3(0.0f), 120.0f, false, 1
        });
        outDraws.push_back({
            &bulbMesh,
            makeBulbMtx(glm::vec3(sx, -0.06f, -1.14f), glm::vec3(0.115f, 0.088f, 0.068f)),
            lights.landingLights ? glm::vec3(1.0f) : glm::vec3(0.18f, 0.20f, 0.22f),
            glm::vec3(0.9f),
            landEmis,
            160.0f,
            false,
            5
        });
    }

    // 6b. Continuous Navigation Lights (Left Wingtip Red, Right Wingtip Green, T-Tail White)
    const glm::vec3 navRed   = lights.navLights ? glm::vec3(1.0f, 0.08f, 0.06f) * (1.85f * hdrBoost) : glm::vec3(0.0f);
    const glm::vec3 navGreen = lights.navLights ? glm::vec3(0.08f, 1.0f, 0.24f) * (1.85f * hdrBoost) : glm::vec3(0.0f);
    const glm::vec3 navWhite = lights.navLights ? glm::vec3(0.95f, 0.98f, 1.0f) * (1.45f * hdrBoost) : glm::vec3(0.0f);
    outDraws.push_back({ &bulbMesh, makeBulbMtx(glm::vec3(-6.86f, 1.08f, 2.02f), glm::vec3(0.048f)),
                         lights.navLights ? glm::vec3(0.95f, 0.14f, 0.10f) : glm::vec3(0.26f, 0.08f, 0.08f),
                         glm::vec3(0.8f), navRed, 140.0f, false, 5 });
    outDraws.push_back({ &bulbMesh, makeBulbMtx(glm::vec3(+6.86f, 1.08f, 2.02f), glm::vec3(0.048f)),
                         lights.navLights ? glm::vec3(0.12f, 0.95f, 0.28f) : glm::vec3(0.08f, 0.26f, 0.10f),
                         glm::vec3(0.8f), navGreen, 140.0f, false, 5 });
    outDraws.push_back({ &bulbMesh, makeBulbMtx(glm::vec3(0.0f, 2.68f, 6.38f), glm::vec3(0.044f)),
                         lights.navLights ? glm::vec3(0.98f) : glm::vec3(0.24f),
                         glm::vec3(0.8f), navWhite, 140.0f, false, 5 });

    // 6c. High-Intensity Flashing Strobe Lights (Wingtips + Tail Cone)
    const float strobeVal = lights.strobeLights ? Aircraft::computeStrobeFlash(simTimeSec) : 0.0f;
    const glm::vec3 strobeEmis = glm::vec3(1.0f, 0.99f, 1.0f) * (strobeVal * (2.8f * hdrBoost));
    for (const glm::vec3& sp : { glm::vec3(-6.86f, 1.05f, 2.13f), glm::vec3(+6.86f, 1.05f, 2.13f), glm::vec3(0.0f, 2.68f, 6.44f) }) {
        outDraws.push_back({ &bulbMesh, makeBulbMtx(sp, glm::vec3(0.040f)),
                             (strobeVal > 0.1f) ? glm::vec3(1.0f) : glm::vec3(0.45f),
                             glm::vec3(0.9f), strobeEmis, 160.0f, false, 5 });
    }

    // 6d. Top Dorsal & Bottom Belly Red Anti-Collision Beacons
    const float bPulse = lights.beaconLight ? Aircraft::computeBeaconPulse(simTimeSec) : 0.0f;
    const glm::vec3 bEmis = lights.beaconLight
        ? glm::vec3(1.0f, 0.10f, 0.06f) * ((0.22f + 2.50f * bPulse) * hdrBoost)
        : glm::vec3(0.0f);
    for (const glm::vec3& bp : { glm::vec3(0.0f, 1.00f, -0.35f), glm::vec3(0.0f, -0.62f, 0.20f) }) {
        outDraws.push_back({ &bulbMesh, makeBulbMtx(bp, glm::vec3(0.054f, 0.042f, 0.054f)),
                             lights.beaconLight ? glm::vec3(0.95f, 0.14f, 0.10f) : glm::vec3(0.25f, 0.08f, 0.08f),
                             glm::vec3(0.8f), bEmis, 140.0f, false, 5 });
    }

    // 6e. Parking / Stand Inspection & Vertical Fin Logo Illumination (flush housings)
    if (lights.parkingLights) {
        const glm::vec3 parkEmis = glm::vec3(1.0f, 0.86f, 0.60f) * (1.00f * hdrBoost);
        for (const glm::vec3& pp : { glm::vec3(-1.72f, -0.10f, -0.35f), glm::vec3(+1.72f, -0.10f, -0.35f),
                                     glm::vec3(-0.38f, 1.24f, 5.20f), glm::vec3(+0.38f, 1.24f, 5.20f) }) {
            outDraws.push_back({ &bulbMesh, makeBulbMtx(pp, glm::vec3(0.034f)),
                                 glm::vec3(1.0f, 0.90f, 0.65f), glm::vec3(0.7f), parkEmis, 100.0f, false, 5 });
        }
    }
}

} // namespace

void Aircraft::renderAttachedParts(const Shader& shader,
                                   const glm::mat4& modelBase,
                                   float simTimeSec,
                                   float nightFactor) const {
    if (m_flapMesh.vao == 0) return;

    std::vector<AttachDrawSpec> draws;
    buildAttachDrawList(m_flapMesh, m_aileronMesh, m_elevatorMesh, m_rudderMesh,
                        m_gearStrutMesh, m_gearTireMesh, m_gearWheelRimMesh, m_gearDoorMesh,
                        m_flapTrackMesh, m_lightBulbMesh, m_lightBezelMesh,
                        m_flapAngleDeg, m_aileronDeflectionDeg, m_elevatorDeflectionDeg,
                        m_rudderDeflectionDeg, m_gearDeployProgress, m_extLights,
                        simTimeSec, nightFactor, draws);

    shader.setBool("uHasTexture", false);

    for (const AttachDrawSpec& d : draws) {
        const glm::mat4 partModel = modelBase * d.localMtx;
        shader.setMat4("uModel", partModel);
        shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(partModel))));

        glm::vec3 diffuse = d.diffuse;
        if (m_damageScorch > 0.01f && d.castShadow) {
            const glm::vec3 charTint = m_crashedVisual ? glm::vec3(0.14f, 0.12f, 0.11f) : glm::vec3(0.28f, 0.25f, 0.22f);
            diffuse = glm::mix(diffuse, charTint, m_damageScorch * 0.65f);
        }
        shader.setVec3("uMatDiffuse", diffuse);
        shader.setVec3("uMatSpecular", d.specular * (d.castShadow ? (1.0f - m_damageScorch * 0.65f) : 1.0f));
        shader.setVec3("uMatEmissive", m_crashedVisual ? glm::vec3(0.0f) : d.emissive);
        shader.setFloat("uMatShininess", d.shininess);
        shader.setInt("uAcMatKind", d.matKind);
        drawAttachMesh(*d.mesh);
    }
    glBindVertexArray(0);
}

void Aircraft::renderVolumetricBeams(const Shader& shader,
                                     const glm::mat4& modelBase,
                                     float nightFactor,
                                     float weatherWetness) const {
    if (m_beamConeMesh.vao == 0 || m_crashedVisual) return;
    const float darkBoost = std::max({ nightFactor, weatherWetness * 0.85f, m_cachedDarkMix });
    if (darkBoost <= 0.12f) return;

    const bool hasLand = m_extLights.landingLights;
    const bool hasTaxi = isTaxiBeamActive();
    if (!hasLand && !hasTaxi) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    shader.setBool("uHasTexture", false);
    shader.setInt("uAcMatKind", 0);
    shader.setVec3("uMatDiffuse", glm::vec3(0.0f));
    shader.setVec3("uMatSpecular", glm::vec3(0.0f));
    shader.setFloat("uMatShininess", 8.0f);

    if (hasLand) {
        const float landAlpha = glm::mix(0.018f, 0.088f, darkBoost);
        shader.setFloat("uAcBeamAlpha", landAlpha);
        shader.setVec3("uMatEmissive", glm::vec3(0.95f, 0.98f, 1.00f));
        for (float sx : { -1.90f, +1.90f }) {
            glm::mat4 bm = glm::translate(modelBase, glm::vec3(sx, -0.06f, -1.16f));
            bm = glm::rotate(bm, glm::radians(-5.5f), glm::vec3(1.0f, 0.0f, 0.0f));
            bm = glm::scale(bm, glm::vec3(4.2f, 3.6f, 26.0f));
            shader.setMat4("uModel", bm);
            shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(bm))));
            drawAttachMesh(m_beamConeMesh);
        }
    }
    if (hasTaxi) {
        const float taxiAlpha = glm::mix(0.015f, 0.072f, darkBoost);
        shader.setFloat("uAcBeamAlpha", taxiAlpha);
        shader.setVec3("uMatEmissive", glm::vec3(1.00f, 0.90f, 0.72f));
        glm::mat4 bm = glm::translate(modelBase, glm::vec3(0.0f, -0.66f, -4.24f));
        bm = glm::rotate(bm, glm::radians(-8.2f), glm::vec3(1.0f, 0.0f, 0.0f));
        bm = glm::scale(bm, glm::vec3(3.2f, 2.5f, 14.5f));
        shader.setMat4("uModel", bm);
        shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(bm))));
        drawAttachMesh(m_beamConeMesh);
    }

    shader.setFloat("uAcBeamAlpha", 0.0f);
    glBindVertexArray(0);
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

void Aircraft::renderAttachedPartsShadow(const Shader& shadowShader, const glm::mat4& modelBase) const {
    if (m_flapMesh.vao == 0) return;

    std::vector<AttachDrawSpec> draws;
    buildAttachDrawList(m_flapMesh, m_aileronMesh, m_elevatorMesh, m_rudderMesh,
                        m_gearStrutMesh, m_gearTireMesh, m_gearWheelRimMesh, m_gearDoorMesh,
                        m_flapTrackMesh, m_lightBulbMesh, m_lightBezelMesh,
                        m_flapAngleDeg, m_aileronDeflectionDeg, m_elevatorDeflectionDeg,
                        m_rudderDeflectionDeg, m_gearDeployProgress, m_extLights,
                        0.0f, 0.0f, draws);

    for (const AttachDrawSpec& d : draws) {
        if (!d.castShadow) continue;
        shadowShader.setMat4("uModel", modelBase * d.localMtx);
        drawAttachMesh(*d.mesh);
    }
    glBindVertexArray(0);
}

void Aircraft::render(const Shader& shader,
                      const glm::dvec3& cameraWorldPos,
                      bool cockpitView,
                      float simTimeSec,
                      float nightFactor) const {
    if (m_vao == 0) return;

    shader.use();
    shader.setFloat("uNightFactor", nightFactor);
    shader.setFloat("uAcBeamAlpha", 0.0f);

    const glm::mat4 model = getModelMatrix(cameraWorldPos);
    shader.setMat4("uModel", model);
    shader.setMat3("uNormalMatrix", glm::mat3(glm::transpose(glm::inverse(model))));

    // Scale jet exhaust glow dynamically with engine turbine spool power & airspeed
    const float speedRatio = std::abs(m_speed) / m_maxSpeed;
    const float throttleRatio = glm::clamp(std::max(m_enginePower, speedRatio * 0.55f), 0.10f, 1.0f);

    glBindVertexArray(cockpitView ? m_cockpitVao : m_vao);
    for (const auto& sec : m_sections) {
        const uint32_t drawCount = cockpitView ? sec.cockpitIndexCount : sec.indexCount;
        const uint32_t drawStart = cockpitView ? sec.cockpitStartIndex : sec.startIndex;
        if (drawCount == 0) {
            continue;
        }
        glm::vec3 diffuse = sec.material.diffuse;
        if (m_damageScorch > 0.01f) {
            const glm::vec3 charTint = m_crashedVisual ? glm::vec3(0.14f, 0.12f, 0.11f) : glm::vec3(0.28f, 0.25f, 0.22f);
            diffuse = glm::mix(diffuse, charTint, m_damageScorch * 0.65f);
        }
        shader.setVec3("uMatDiffuse", diffuse);
        shader.setVec3("uMatSpecular", sec.material.specular * (1.0f - m_damageScorch * 0.65f));
        shader.setFloat("uMatShininess", sec.material.shininess);

        int matKind = 6; // Airframe fuselage/wing/tail painted clearcoat
        if (sec.material.name == "DarkMetal") {
            matKind = 1;
        } else if (sec.material.name == "CanopyGlass") {
            matKind = 2;
        } else if (sec.material.name == "EngineGlow") {
            matKind = 3;
        } else if (sec.material.name == "NavLightRed" || sec.material.name == "NavLightGreen") {
            matKind = 5;
        }
        shader.setInt("uAcMatKind", matKind);

        glm::vec3 emissive = sec.material.emissive;
        if (sec.material.name == "EngineGlow") {
            const float activeGlow = isAnyEngineRunningOrStarting() ? 1.0f : 0.04f;
            emissive *= (0.35f + 1.40f * throttleRatio) * (m_crashedVisual ? 0.0f : (m_engineGlowScale * activeGlow));
        }
        shader.setVec3("uMatEmissive", emissive);

        shader.setBool("uHasTexture", sec.material.hasTexture);
        if (sec.material.hasTexture) {
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, sec.material.diffuseTex);
            shader.setInt("uDiffuseTex", 0);
        }

        glDrawElements(
            GL_TRIANGLES,
            static_cast<GLsizei>(drawCount),
            GL_UNSIGNED_INT,
            reinterpret_cast<void*>(static_cast<uintptr_t>(drawStart) * sizeof(uint32_t))
        );
    }
    glBindVertexArray(0);

    // Keep moving wing ailerons/flaps & exterior lights visible when looking out cockpit windows
    renderAttachedParts(shader, model, simTimeSec, nightFactor);

    // Volumetric atmospheric light shafts in exterior camera under night / rain / fog
    if (!cockpitView) {
        renderVolumetricBeams(shader, model, nightFactor, m_cachedDarkMix);
    }

    // Leave shader state clean for subsequent Cockpit::render pass
    shader.setInt("uAcMatKind", 0);
    shader.setFloat("uAcBeamAlpha", 0.0f);
}

void Aircraft::renderShadow(const Shader& shadowShader, const glm::dvec3& cameraWorldPos) const {
    if (m_vao == 0) return;
    const glm::mat4 model = getModelMatrix(cameraWorldPos);
    shadowShader.setMat4("uModel", model);
    glBindVertexArray(m_vao);
    for (const auto& sec : m_sections) {
        glDrawElements(
            GL_TRIANGLES,
            static_cast<GLsizei>(sec.indexCount),
            GL_UNSIGNED_INT,
            reinterpret_cast<void*>(static_cast<uintptr_t>(sec.startIndex) * sizeof(uint32_t))
        );
    }
    glBindVertexArray(0);
    renderAttachedPartsShadow(shadowShader, model);
}

float Aircraft::getHeadingDegrees() const {
    const glm::vec3 fwd = getForward();
    float heading = glm::degrees(std::atan2(fwd.x, -fwd.z));
    if (heading < 0.0f) heading += 360.0f;
    return heading;
}

float Aircraft::getPitchDegrees() const {
    const glm::vec3 fwd = getForward();
    return glm::degrees(std::asin(glm::clamp(fwd.y, -1.0f, 1.0f)));
}

float Aircraft::getRollDegrees() const {
    const glm::vec3 fwd = getForward();
    const glm::vec3 rightVec = getRight();
    const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);

    // Project onto the horizontal frame perpendicular to forward so roll stays accurate at steep pitch
    glm::vec3 horizonRight = glm::cross(fwd, worldUp);
    const float lenSq = glm::dot(horizonRight, horizonRight);
    if (lenSq < 1e-6f) {
        return 0.0f;
    }
    horizonRight /= std::sqrt(lenSq);
    const glm::vec3 horizonUp = glm::cross(horizonRight, fwd);

    const float cosRoll = glm::dot(rightVec, horizonRight);
    const float sinRoll = -glm::dot(rightVec, horizonUp);
    return glm::degrees(std::atan2(sinRoll, cosRoll));
}

glm::dvec3 Aircraft::getCockpitWorldPosition() const {
    // Positioned at the seated pilot's eye looking forward over the cockpit panel & nose cone
    const glm::vec3 localCockpitEye(0.0f, 1.00f, -2.55f);
    return m_position + glm::dvec3(m_orientation * localCockpitEye);
}
