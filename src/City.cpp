#include "City.h"
#include "MacroRegionPlan.h"

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <utility>

namespace {

using MacroRegionMath::floorDiv;
using MacroRegionMath::hashCoord;
using MacroRegionMath::hashToUnitFloat;

int mod6(int64_t v) {
    int r = static_cast<int>(v % 6LL);
    return (r < 0) ? (r + 6) : r;
}

// Extract 6 normalized Gribb-Hartmann frustum planes for chunk AABB culling
std::array<glm::vec4, 6> extractCityFrustumPlanes(const glm::mat4& vp) {
    std::array<glm::vec4, 6> planes;
    const glm::vec4 row0(vp[0][0], vp[1][0], vp[2][0], vp[3][0]);
    const glm::vec4 row1(vp[0][1], vp[1][1], vp[2][1], vp[3][1]);
    const glm::vec4 row2(vp[0][2], vp[1][2], vp[2][2], vp[3][2]);
    const glm::vec4 row3(vp[0][3], vp[1][3], vp[2][3], vp[3][3]);

    planes[0] = row3 + row0;
    planes[1] = row3 - row0;
    planes[2] = row3 + row1;
    planes[3] = row3 - row1;
    planes[4] = row3 + row2;
    planes[5] = row3 - row2;

    for (glm::vec4& p : planes) {
        const float len = glm::length(glm::vec3(p));
        if (len > 1e-6f) {
            p /= len;
        }
    }
    return planes;
}

bool isAabbInCityFrustum(const std::array<glm::vec4, 6>& planes,
                         const glm::vec3& minPt,
                         const glm::vec3& maxPt) {
    for (const glm::vec4& plane : planes) {
        const glm::vec3 pVertex(
            (plane.x >= 0.0f) ? maxPt.x : minPt.x,
            (plane.y >= 0.0f) ? maxPt.y : minPt.y,
            (plane.z >= 0.0f) ? maxPt.z : minPt.z
        );
        if (glm::dot(glm::vec3(plane), pVertex) + plane.w < 0.0f) {
            return false;
        }
    }
    return true;
}

inline bool isSphereInCityFrustum(const std::array<glm::vec4, 6>& planes,
                                  float cx, float cy, float cz, float radius) {
    for (const glm::vec4& p : planes) {
        if (p.x * cx + p.y * cy + p.z * cz + p.w < -radius) {
            return false;
        }
    }
    return true;
}

// Appends a strictly CCW-oriented quad whose normal is derived via cross(p1 - p0, p3 - p0)
void appendQuadCCW(std::vector<CityStaticVertex>& verts,
                   std::vector<uint32_t>& indices,
                   const glm::vec3& p0,
                   const glm::vec3& p1,
                   const glm::vec3& p2,
                   const glm::vec3& p3,
                   const glm::vec2& uv0,
                   const glm::vec2& uv1,
                   const glm::vec2& uv2,
                   const glm::vec2& uv3,
                   float partId) {
    glm::vec3 n = glm::cross(p1 - p0, p3 - p0);
    const float len = glm::length(n);
    n = (len > 1e-6f) ? (n / len) : glm::vec3(0.0f, 1.0f, 0.0f);

    const uint32_t base = static_cast<uint32_t>(verts.size());
    verts.push_back({ p0, n, uv0, partId });
    verts.push_back({ p1, n, uv1, partId });
    verts.push_back({ p2, n, uv2, partId });
    verts.push_back({ p3, n, uv3, partId });

    indices.push_back(base + 0);
    indices.push_back(base + 1);
    indices.push_back(base + 2);
    indices.push_back(base + 0);
    indices.push_back(base + 2);
    indices.push_back(base + 3);
}

void appendTriCCW(std::vector<CityStaticVertex>& verts,
                  std::vector<uint32_t>& indices,
                  const glm::vec3& p0,
                  const glm::vec3& p1,
                  const glm::vec3& p2,
                  const glm::vec2& uv0,
                  const glm::vec2& uv1,
                  const glm::vec2& uv2,
                  float partId) {
    glm::vec3 n = glm::cross(p1 - p0, p2 - p0);
    const float len = glm::length(n);
    n = (len > 1e-6f) ? (n / len) : glm::vec3(0.0f, 1.0f, 0.0f);

    const uint32_t base = static_cast<uint32_t>(verts.size());
    verts.push_back({ p0, n, uv0, partId });
    verts.push_back({ p1, n, uv1, partId });
    verts.push_back({ p2, n, uv2, partId });

    indices.push_back(base + 0);
    indices.push_back(base + 1);
    indices.push_back(base + 2);
}

void appendBox(std::vector<CityStaticVertex>& verts,
               std::vector<uint32_t>& indices,
               float minX, float minY, float minZ,
               float maxX, float maxY, float maxZ,
               float wallPartId,
               float roofPartId,
               bool includeBottom = false) {
    const glm::vec2 uv00(0.0f, 0.0f), uv10(1.0f, 0.0f), uv11(1.0f, 1.0f), uv01(0.0f, 1.0f);

    // +Z front
    appendQuadCCW(verts, indices,
        {minX, minY, maxZ}, {maxX, minY, maxZ}, {maxX, maxY, maxZ}, {minX, maxY, maxZ},
        uv00, uv10, uv11, uv01, wallPartId);
    // -Z back
    appendQuadCCW(verts, indices,
        {maxX, minY, minZ}, {minX, minY, minZ}, {minX, maxY, minZ}, {maxX, maxY, minZ},
        uv00, uv10, uv11, uv01, wallPartId);
    // +X right
    appendQuadCCW(verts, indices,
        {maxX, minY, maxZ}, {maxX, minY, minZ}, {maxX, maxY, minZ}, {maxX, maxY, maxZ},
        uv00, uv10, uv11, uv01, wallPartId);
    // -X left
    appendQuadCCW(verts, indices,
        {minX, minY, minZ}, {minX, minY, maxZ}, {minX, maxY, maxZ}, {minX, maxY, minZ},
        uv00, uv10, uv11, uv01, wallPartId);
    // +Y roof
    appendQuadCCW(verts, indices,
        {minX, maxY, maxZ}, {maxX, maxY, maxZ}, {maxX, maxY, minZ}, {minX, maxY, minZ},
        uv00, uv10, uv11, uv01, roofPartId);

    if (includeBottom) {
        appendQuadCCW(verts, indices,
            {minX, minY, minZ}, {maxX, minY, minZ}, {maxX, minY, maxZ}, {minX, minY, maxZ},
            uv00, uv10, uv11, uv01, wallPartId);
    }
}

void appendTaperedCylinder(std::vector<CityStaticVertex>& verts,
                           std::vector<uint32_t>& indices,
                           const glm::vec3& baseCenter,
                           const glm::vec3& topCenter,
                           float rBot,
                           float rTop,
                           int sides,
                           float partId,
                           bool capTop = false) {
    const glm::vec3 axis = topCenter - baseCenter;
    const float len = glm::length(axis);
    if (len < 1e-5f) return;
    const glm::vec3 upDir = axis / len;
    const glm::vec3 ref = (std::abs(upDir.y) < 0.94f) ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
    const glm::vec3 tangent = glm::normalize(glm::cross(ref, upDir));
    const glm::vec3 bitangent = glm::cross(upDir, tangent);

    const float step = glm::two_pi<float>() / static_cast<float>(sides);
    const uint32_t ringBase = static_cast<uint32_t>(verts.size());
    for (int i = 0; i <= sides; ++i) {
        const float a = static_cast<float>(i % sides) * step;
        const glm::vec3 radial = std::sin(a) * tangent + std::cos(a) * bitangent;
        const float u = static_cast<float>(i) / static_cast<float>(sides);
        const glm::vec3 nrm = glm::normalize(radial + upDir * ((rBot - rTop) / std::max(len, 0.05f) * 0.45f));
        verts.push_back({ baseCenter + radial * rBot, nrm, {u, 0.0f}, partId });
        verts.push_back({ topCenter  + radial * rTop, nrm, {u, 1.0f}, partId });
    }
    for (int i = 0; i < sides; ++i) {
        const uint32_t i0 = ringBase + static_cast<uint32_t>(i * 2);
        indices.push_back(i0 + 0);
        indices.push_back(i0 + 2);
        indices.push_back(i0 + 3);
        indices.push_back(i0 + 0);
        indices.push_back(i0 + 3);
        indices.push_back(i0 + 1);
    }
    if (capTop && rTop > 0.002f) {
        const uint32_t cIdx = static_cast<uint32_t>(verts.size());
        verts.push_back({ topCenter, upDir, {0.5f, 0.5f}, partId });
        for (int i = 0; i < sides; ++i) {
            const uint32_t i0 = ringBase + static_cast<uint32_t>(i * 2);
            indices.push_back(cIdx);
            indices.push_back(i0 + 1);
            indices.push_back(i0 + 3);
        }
    }
}

void appendSmoothFoliageLobe(std::vector<CityStaticVertex>& verts,
                             std::vector<uint32_t>& indices,
                             const glm::vec3& center,
                             float rx,
                             float ry,
                             float rz,
                             int sides,
                             float partId) {
    // 5 latitude rings (bottom cup, lower belly, mid crown, upper crown, apex) with smooth radial normals
    static constexpr float kLatFrac[4]  = { -0.72f, -0.22f, 0.35f, 0.78f };
    static constexpr float kRadScale[4] = {  0.58f,  0.98f, 0.90f, 0.50f };
    const float step = glm::two_pi<float>() / static_cast<float>(sides);

    uint32_t ringStart[4]{};
    for (int r = 0; r < 4; ++r) {
        ringStart[r] = static_cast<uint32_t>(verts.size());
        const float yOff = kLatFrac[r] * ry;
        const float rad = kRadScale[r];
        const float vCoord = (kLatFrac[r] + 1.0f) * 0.5f;
        for (int i = 0; i <= sides; ++i) {
            const float a = static_cast<float>(i % sides) * step;
            const float sx = std::sin(a), cz = std::cos(a);
            const float waveA = std::sin(a * 3.0f + center.x * 11.3f + center.y * 5.7f + static_cast<float>(r) * 1.4f);
            const float waveB = std::cos(a * 5.0f - center.z * 9.7f + static_cast<float>(r) * 2.1f);
            const float crag  = 1.0f + 0.17f * waveA + 0.10f * waveB;
            const float yJit  = (0.06f * waveA - 0.04f * waveB) * ry;
            const glm::vec3 localPt(sx * rx * rad * crag, yOff + yJit, cz * rz * rad * crag);
            const glm::vec3 pos = center + localPt;
            const glm::vec3 nrm = glm::normalize(glm::vec3(localPt.x / std::max(rx, 0.01f) + 0.12f * waveA * sx,
                                                           localPt.y / std::max(ry, 0.01f) * 0.85f + 0.14f,
                                                           localPt.z / std::max(rz, 0.01f) + 0.12f * waveB * cz));
            verts.push_back({ pos, nrm, {static_cast<float>(i) / sides, vCoord}, partId });
        }
    }

    const int stride = sides + 1;
    for (int r = 0; r < 3; ++r) {
        for (int i = 0; i < sides; ++i) {
            const uint32_t b0 = ringStart[r]     + static_cast<uint32_t>(i);
            const uint32_t b1 = b0 + 1;
            const uint32_t t0 = ringStart[r + 1] + static_cast<uint32_t>(i);
            const uint32_t t1 = t0 + 1;
            indices.push_back(b0);
            indices.push_back(b1);
            indices.push_back(t1);
            indices.push_back(b0);
            indices.push_back(t1);
            indices.push_back(t0);
        }
    }

    // Bottom & top polar caps
    const uint32_t botIdx = static_cast<uint32_t>(verts.size());
    verts.push_back({ center + glm::vec3(0.0f, -ry * 0.92f, 0.0f), {0.0f, -1.0f, 0.0f}, {0.5f, 0.0f}, partId });
    const uint32_t topIdx = static_cast<uint32_t>(verts.size());
    verts.push_back({ center + glm::vec3(0.0f,  ry * 1.00f, 0.0f), {0.0f,  1.0f, 0.0f}, {0.5f, 1.0f}, partId });
    (void)stride;
    for (int i = 0; i < sides; ++i) {
        const uint32_t u0 = ringStart[0] + static_cast<uint32_t>(i);
        indices.push_back(botIdx);
        indices.push_back(u0 + 1);
        indices.push_back(u0);

        const uint32_t uTop = ringStart[3] + static_cast<uint32_t>(i);
        indices.push_back(uTop);
        indices.push_back(uTop + 1);
        indices.push_back(topIdx);
    }
}

void appendOctPyramid(std::vector<CityStaticVertex>& verts,
                      std::vector<uint32_t>& indices,
                      float minY,
                      float maxY,
                      float rBottom,
                      float rTop,
                      float partId) {
    constexpr int sides = 6;
    const float step = glm::two_pi<float>() / static_cast<float>(sides);
    for (int i = 0; i < sides; ++i) {
        const float a0 = static_cast<float>(i) * step;
        const float a1 = static_cast<float>(i + 1) * step;
        const float c0 = std::cos(a0), s0 = std::sin(a0);
        const float c1 = std::cos(a1), s1 = std::sin(a1);

        // CCW viewed from outside: +angle decreases Z when X=cos,Z=sin -> check (p1-p0)x(p3-p0)
        // Use X=sin, Z=cos so increasing angle moves CCW (+X toward +Z) from outside
        const glm::vec3 b0(std::sin(a0) * rBottom, minY, std::cos(a0) * rBottom);
        const glm::vec3 b1(std::sin(a1) * rBottom, minY, std::cos(a1) * rBottom);
        const glm::vec3 t1(std::sin(a1) * rTop,    maxY, std::cos(a1) * rTop);
        const glm::vec3 t0(std::sin(a0) * rTop,    maxY, std::cos(a0) * rTop);

        if (rTop > 0.002f) {
            appendQuadCCW(verts, indices, b0, b1, t1, t0,
                          {0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}, partId);
        } else {
            appendTriCCW(verts, indices, b0, b1, glm::vec3(0.0f, maxY, 0.0f),
                         {0.0f, 0.0f}, {1.0f, 0.0f}, {0.5f, 1.0f}, partId);
        }
        (void)c0;
        (void)s0;
        (void)c1;
        (void)s1;
    }
}

void buildGroundQuadFromEnds(std::vector<CityStaticVertex>& verts,
                             std::vector<uint32_t>& indices,
                             const glm::vec3& leftA,
                             const glm::vec3& rightA,
                             const glm::vec3& rightB,
                             const glm::vec3& leftB,
                             const glm::vec2& uvLA,
                             const glm::vec2& uvRA,
                             const glm::vec2& uvRB,
                             const glm::vec2& uvLB,
                             float partId) {
    // Ensure upward-facing normal (+Y): cross(rightA - leftA, leftB - leftA) points toward +Y
    const glm::vec3 testN = glm::cross(rightA - leftA, leftB - leftA);
    if (testN.y >= 0.0f) {
        appendQuadCCW(verts, indices, leftA, rightA, rightB, leftB, uvLA, uvRA, uvRB, uvLB, partId);
    } else {
        appendQuadCCW(verts, indices, rightA, leftA, leftB, rightB, uvRA, uvLA, uvLB, uvRB, partId);
    }
}

} // namespace

City::City(uint32_t seed, float chunkWorldSize)
    : m_seed(seed),
      m_chunkWorldSize(chunkWorldSize) {
}

City::~City() {
    releaseAllGL();
}

void City::destroyChunk(CityChunk& chunk) {
    if (chunk.roadEbo != 0) { glDeleteBuffers(1, &chunk.roadEbo); chunk.roadEbo = 0; }
    if (chunk.roadVbo != 0) { glDeleteBuffers(1, &chunk.roadVbo); chunk.roadVbo = 0; }
    if (chunk.roadVao != 0) { glDeleteVertexArrays(1, &chunk.roadVao); chunk.roadVao = 0; }
}

void City::releaseAllGL() {
    for (auto& kv : m_chunks) {
        destroyChunk(kv.second);
    }
    m_chunks.clear();

    for (size_t i = 0; i < MESH_COUNT; ++i) {
        if (m_meshes[i].instanceVbo != 0) { glDeleteBuffers(1, &m_meshes[i].instanceVbo); m_meshes[i].instanceVbo = 0; }
        if (m_meshes[i].ebo != 0) { glDeleteBuffers(1, &m_meshes[i].ebo); m_meshes[i].ebo = 0; }
        if (m_meshes[i].vbo != 0) { glDeleteBuffers(1, &m_meshes[i].vbo); m_meshes[i].vbo = 0; }
        if (m_meshes[i].vao != 0) { glDeleteVertexArrays(1, &m_meshes[i].vao); m_meshes[i].vao = 0; }
        m_meshes[i].instanceCapacityBytes = 0;
        m_meshes[i].indexCount = 0;
    }
}

bool City::initialize(const Terrain& terrain) {
    releaseAllGL();
    m_waterLevel = terrain.getWaterLevel();

    buildSharedUnitMeshes();
    initAirTraffic();

    update(0.0, 220.0, glm::vec3(0.0f, 0.0f, -1.0f), terrain, 0.0f, true);
    return true;
}

void City::initAirTraffic() {
    m_airTraffic.clear();
    m_airTraffic.reserve(3);

    AirTrafficAgent a1;
    a1.centerX = 1850.0;
    a1.centerZ = -420.0;
    a1.orbitRadius = 1150.0f;
    a1.altitude = 365.0f;
    a1.angularSpeed = 0.045f;
    a1.angleRad = 0.6f;
    a1.livery = glm::vec3(0.10f, 0.52f, 0.24f);
    a1.span = 46.0f;
    a1.height = 13.8f;
    a1.length = 50.0f;
    m_airTraffic.push_back(a1);

    AirTrafficAgent a2;
    a2.centerX = 350.0;
    a2.centerZ = -580.0;
    a2.orbitRadius = 920.0f;
    a2.altitude = 415.0f;
    a2.angularSpeed = -0.052f;
    a2.angleRad = 2.4f;
    a2.livery = glm::vec3(0.16f, 0.36f, 0.74f);
    a2.span = 40.0f;
    a2.height = 12.2f;
    a2.length = 44.0f;
    m_airTraffic.push_back(a2);

    AirTrafficAgent a3;
    a3.centerX = 1950.0;
    a3.centerZ = -240.0;
    a3.orbitRadius = 1550.0f;
    a3.altitude = 460.0f;
    a3.angularSpeed = 0.036f;
    a3.angleRad = 4.2f;
    a3.livery = glm::vec3(0.76f, 0.20f, 0.18f);
    a3.span = 52.0f;
    a3.height = 15.2f;
    a3.length = 56.0f;
    m_airTraffic.push_back(a3);
}

void City::applyGraphicsSettings(int loadRadius, int unloadRadius, float lodDistanceScale, float vegetationScale) {
    m_loadRadius = std::clamp(loadRadius, 2, 7);
    m_unloadRadius = std::clamp(unloadRadius, m_loadRadius + 1, 9);
    m_lodDistScale = std::clamp(lodDistanceScale, 0.50f, 1.60f);
    m_vegetationScale = std::clamp(vegetationScale, 0.25f, 1.50f);
}

void City::reseed(uint32_t newSeed, const Terrain& terrain) {
    for (auto& kv : m_chunks) {
        destroyChunk(kv.second);
    }
    m_chunks.clear();
    m_seed = newSeed;
    update(0.0, 220.0, glm::vec3(0.0f, 0.0f, -1.0f), terrain, 0.0f, true);
}

void City::buildSharedUnitMeshes() {
    auto uploadMesh = [&](MeshId id,
                          const std::vector<CityStaticVertex>& verts,
                          const std::vector<uint32_t>& indices) {
        SharedMeshGL& mesh = m_meshes[id];
        glGenVertexArrays(1, &mesh.vao);
        glGenBuffers(1, &mesh.vbo);
        glGenBuffers(1, &mesh.ebo);
        glGenBuffers(1, &mesh.instanceVbo);
        mesh.instanceCapacityBytes = 512 * sizeof(CityInstanceGPU);

        glBindVertexArray(mesh.vao);

        glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
        glBufferData(GL_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(verts.size() * sizeof(CityStaticVertex)),
                     verts.data(),
                     GL_STATIC_DRAW);

        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.ebo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)),
                     indices.data(),
                     GL_STATIC_DRAW);

        // Per-vertex attributes (locations 0..3)
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, pos)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, normal)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, texCoord)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, partId)));

        // Dedicated per-mesh instance VBO (locations 4..6) prevents offset-0 driver ghosting across draws
        glBindBuffer(GL_ARRAY_BUFFER, mesh.instanceVbo);
        glBufferData(GL_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(mesh.instanceCapacityBytes),
                     nullptr,
                     GL_STREAM_DRAW);

        glEnableVertexAttribArray(4);
        glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, sizeof(CityInstanceGPU),
                              reinterpret_cast<const void*>(offsetof(CityInstanceGPU, posYaw)));
        glVertexAttribDivisor(4, 1);

        glEnableVertexAttribArray(5);
        glVertexAttribPointer(5, 4, GL_FLOAT, GL_FALSE, sizeof(CityInstanceGPU),
                              reinterpret_cast<const void*>(offsetof(CityInstanceGPU, scaleMat)));
        glVertexAttribDivisor(5, 1);

        glEnableVertexAttribArray(6);
        glVertexAttribPointer(6, 4, GL_FLOAT, GL_FALSE, sizeof(CityInstanceGPU),
                              reinterpret_cast<const void*>(offsetof(CityInstanceGPU, colorSeed)));
        glVertexAttribDivisor(6, 1);

        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        mesh.indexCount = static_cast<GLsizei>(indices.size());
    };

    // 0: Detailed Modern Building / Office Core (lobby podium, entrance awning, corner mullions, belt trim & HVAC roof)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        // Ground stone lobby podium
        appendBox(v, idx, -0.50f, 0.00f, -0.50f, 0.50f, 0.14f, 0.50f, 5.0f, 5.0f, true);
        // Street-facing (+Z) ground storefront glass band + projecting entrance canopy
        appendQuadCCW(v, idx, {-0.40f, 0.02f, 0.504f}, {0.40f, 0.02f, 0.504f}, {0.40f, 0.125f, 0.504f}, {-0.40f, 0.125f, 0.504f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 6.0f);
        appendBox(v, idx, -0.24f, 0.11f, 0.46f, 0.24f, 0.135f, 0.60f, 5.0f, 5.0f, true);
        // Main glazed / windowed shaft slightly inset behind vertical corner pilasters
        appendBox(v, idx, -0.46f, 0.14f, -0.46f, 0.46f, 0.92f, 0.46f, 0.0f, 1.0f, false);
        // 4 Vertical Corner Structural Fins & Mid-Height Cornice Belt
        for (float cx : { -0.475f, 0.475f }) {
            for (float cz : { -0.475f, 0.475f }) {
                appendBox(v, idx, cx - 0.03f, 0.14f, cz - 0.03f, cx + 0.03f, 0.93f, cz + 0.03f, 5.0f, 5.0f, false);
            }
        }
        appendBox(v, idx, -0.485f, 0.52f, -0.485f, 0.485f, 0.545f, 0.485f, 5.0f, 5.0f, false);
        // Roof Parapet Rim, Twin HVAC Chillers & Elevator Penthouse
        appendBox(v, idx, -0.49f, 0.92f, -0.49f, 0.49f, 0.955f, 0.49f, 5.0f, 1.0f, false);
        appendBox(v, idx, -0.22f, 0.95f, -0.22f, 0.16f, 1.00f,  0.18f, 5.0f, 5.0f, false);
        appendBox(v, idx,  0.22f, 0.945f,-0.24f, 0.38f, 0.985f,-0.04f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.22f, 0.945f, 0.06f, 0.38f, 0.980f, 0.24f, 4.0f, 4.0f, false);
        uploadMesh(MESH_BOX, v, idx);
    }

    // 1: Stepped Iconic Skyscraper (Podium + Storefront + Buttressed Shafts + Glowing Crown Ring + Penthouse)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.50f, 0.00f, -0.50f, 0.50f, 0.24f, 0.50f, 0.0f, 5.0f, true);
        appendQuadCCW(v, idx, {-0.42f, 0.02f, 0.504f}, {0.42f, 0.02f, 0.504f}, {0.42f, 0.105f, 0.504f}, {-0.42f, 0.105f, 0.504f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 6.0f);
        appendBox(v, idx, -0.22f, 0.09f, 0.46f, 0.22f, 0.115f, 0.61f, 5.0f, 5.0f, true);
        // Mid Setback Belt + Lower Shaft + Corner Columns
        appendBox(v, idx, -0.51f, 0.23f, -0.51f, 0.51f, 0.255f, 0.51f, 5.0f, 5.0f, false);
        appendBox(v, idx, -0.39f, 0.25f, -0.39f, 0.39f, 0.66f, 0.39f, 0.0f, 1.0f, false);
        for (float cx : { -0.39f, 0.39f }) {
            for (float cz : { -0.39f, 0.39f }) {
                appendBox(v, idx, cx - 0.03f, 0.25f, cz - 0.03f, cx + 0.03f, 0.67f, cz + 0.03f, 5.0f, 5.0f, false);
            }
        }
        // Upper Sky Shaft, Illuminated Diplomatic / Banking Crown & Slim Rooftop Spire
        appendBox(v, idx, -0.28f, 0.66f, -0.28f, 0.28f, 0.87f, 0.28f, 0.0f, 1.0f, false);
        appendBox(v, idx, -0.295f, 0.855f, -0.295f, 0.295f, 0.88f, 0.295f, 2.0f, 5.0f, false);
        appendBox(v, idx, -0.15f, 0.88f, -0.15f, 0.15f, 0.95f, 0.15f, 5.0f, 5.0f, false);
        appendBox(v, idx, -0.025f, 0.95f, -0.025f, 0.025f, 1.00f, 0.025f, 4.0f, 4.0f, false);
        uploadMesh(MESH_TIERED_TOWER, v, idx);
    }

    // 2: Ethiopian Villa / Traditional-Modern House (Plinth, Porch Veranda, Front Door, Eaves & Water Tank)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        // Stucco main house walls
        appendBox(v, idx, -0.44f, 0.00f, -0.44f, 0.44f, 0.64f, 0.44f, 0.0f, 0.0f, false);
        // Solid stone foundation skirt (absorbs downhill slope gracefully)
        appendBox(v, idx, -0.46f, 0.00f, -0.46f, 0.46f, 0.24f, 0.46f, 5.0f, 5.0f, true);
        // Street-facing (+Z) Front Porch Veranda Deck, Columns, Overhang & Timber Front Door
        appendBox(v, idx, -0.26f, 0.00f, 0.43f, 0.26f, 0.25f, 0.58f, 5.0f, 5.0f, false);
        appendBox(v, idx, -0.27f, 0.54f, 0.43f, 0.27f, 0.59f, 0.60f, 5.0f, 1.0f, true);
        appendBox(v, idx, -0.25f, 0.25f, 0.53f, -0.21f, 0.55f, 0.57f, 5.0f, 5.0f, false);
        appendBox(v, idx,  0.21f, 0.25f, 0.53f,  0.25f, 0.55f, 0.57f, 5.0f, 5.0f, false);
        appendBox(v, idx, -0.11f, 0.25f, 0.435f, 0.11f, 0.52f, 0.46f, 4.0f, 4.0f, false);
        // Pitched corrugated/terracotta roof with overhanging eaves
        const glm::vec3 eFL(-0.53f, 0.61f,  0.52f);
        const glm::vec3 eFR( 0.53f, 0.61f,  0.52f);
        const glm::vec3 eBL(-0.53f, 0.61f, -0.52f);
        const glm::vec3 eBR( 0.53f, 0.61f, -0.52f);
        const glm::vec3 rF(  0.00f, 1.00f,  0.52f);
        const glm::vec3 rB(  0.00f, 1.00f, -0.52f);
        appendQuadCCW(v, idx, eFL, rF, rB, eBL, {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendQuadCCW(v, idx, rF, eFR, eBR, rB, {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendTriCCW(v, idx, {-0.44f, 0.64f, 0.44f}, {0.44f, 0.64f, 0.44f}, {0.0f, 0.99f, 0.44f},
                     {0,0}, {1,0}, {0.5f, 1}, 0.0f);
        appendTriCCW(v, idx, {0.44f, 0.64f, -0.44f}, {-0.44f, 0.64f, -0.44f}, {0.0f, 0.99f, -0.44f},
                     {0,0}, {1,0}, {0.5f, 1}, 0.0f);
        // Rooftop solar/water tank unit on rear wing
        appendBox(v, idx, 0.12f, 0.72f, -0.32f, 0.30f, 0.89f, -0.14f, 5.0f, 5.0f, false);
        uploadMesh(MESH_GABLED_HOUSE, v, idx);
    }

    // 3: Industrial Warehouse / Aviation Hangar (Loading Bays, Steel Buttresses & Skylight Monitor)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.49f, 0.0f, -0.49f, 0.49f, 0.74f, 0.49f, 0.0f, 0.0f, true);
        // Side structural buttress columns
        for (float bx : { -0.495f, 0.0f, 0.495f }) {
            appendBox(v, idx, bx - 0.03f, 0.0f, -0.51f, bx + 0.03f, 0.75f, 0.51f, 5.0f, 5.0f, false);
        }
        // Street-facing (+Z) loading roll-up bays & loading canopy
        appendBox(v, idx, -0.34f, 0.04f, 0.485f, -0.10f, 0.48f, 0.505f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.10f, 0.04f, 0.485f,  0.34f, 0.48f, 0.505f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.40f, 0.50f, 0.48f,   0.40f, 0.55f, 0.58f,  5.0f, 5.0f, true);
        const glm::vec3 eFL(-0.52f, 0.74f,  0.52f);
        const glm::vec3 eFR( 0.52f, 0.74f,  0.52f);
        const glm::vec3 eBL(-0.52f, 0.74f, -0.52f);
        const glm::vec3 eBR( 0.52f, 0.74f, -0.52f);
        const glm::vec3 rF(  0.00f, 0.94f,  0.52f);
        const glm::vec3 rB(  0.00f, 0.94f, -0.52f);
        appendQuadCCW(v, idx, eFL, rF, rB, eBL, {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendQuadCCW(v, idx, rF, eFR, eBR, rB, {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendTriCCW(v, idx, {-0.49f, 0.74f, 0.49f}, {0.49f, 0.74f, 0.49f}, {0.0f, 0.94f, 0.49f},
                     {0,0}, {1,0}, {0.5f, 1}, 0.0f);
        appendTriCCW(v, idx, {0.49f, 0.74f, -0.49f}, {-0.49f, 0.74f, -0.49f}, {0.0f, 0.94f, -0.49f},
                     {0,0}, {1,0}, {0.5f, 1}, 0.0f);
        // Central roof ventilation monitor ridge
        appendBox(v, idx, -0.14f, 0.85f, -0.36f, 0.14f, 1.00f, 0.36f, 6.0f, 5.0f, false);
        uploadMesh(MESH_WAREHOUSE, v, idx);
    }

    // 4: Rooftop Penthouse Mast + Pulsing Aviation Warning Beacon
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.50f, 0.0f, -0.50f, 0.50f, 0.16f, 0.50f, 5.0f, 1.0f, false);
        appendBox(v, idx, -0.10f, 0.16f, -0.10f, 0.10f, 0.88f, 0.10f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.18f, 0.88f, -0.18f, 0.18f, 1.00f, 0.18f, 2.0f, 2.0f, true);
        uploadMesh(MESH_ANTENNA, v, idx);
    }

    // 5: Sculpted Highland Eucalyptus / Conifer Tree (Smooth tapered trunk, visible boughs & smooth multi-lobe crown)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendTaperedCylinder(v, idx, {0.0f, -0.16f, 0.0f}, {0.0f, 0.56f, 0.0f}, 0.085f, 0.042f, 8, 4.0f, false);
        appendTaperedCylinder(v, idx, {0.0f, 0.36f, 0.0f}, {-0.14f, 0.58f, 0.11f}, 0.036f, 0.018f, 6, 4.0f, false);
        appendTaperedCylinder(v, idx, {0.0f, 0.42f, 0.0f}, { 0.13f, 0.66f,-0.10f}, 0.034f, 0.016f, 6, 4.0f, false);

        appendSmoothFoliageLobe(v, idx, { 0.00f, 0.48f,  0.00f}, 0.45f, 0.21f, 0.44f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, {-0.17f, 0.62f,  0.14f}, 0.34f, 0.17f, 0.31f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.18f, 0.65f, -0.13f}, 0.32f, 0.17f, 0.33f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, {-0.08f, 0.78f, -0.10f}, 0.28f, 0.16f, 0.27f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.11f, 0.82f,  0.12f}, 0.25f, 0.15f, 0.25f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.00f, 0.94f,  0.00f}, 0.19f, 0.13f, 0.19f, 10, 1.0f);
        uploadMesh(MESH_TREE, v, idx);
    }

    // 6: Tapered Urban Streetlight (pole + arm + reflector housing + warm luminaire)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.13f, 0.0f, -0.13f, 0.13f, 0.96f, 0.13f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.09f, 0.88f, 0.04f, 0.09f, 0.96f, 1.48f, 4.0f, 4.0f, true);
        appendBox(v, idx, -0.42f, 0.81f, 0.80f, 0.42f, 0.94f, 1.56f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.38f, 0.74f, 0.82f, 0.38f, 0.81f, 1.54f, 2.0f, 2.0f, true);
        uploadMesh(MESH_STREETLIGHT, v, idx);
    }

    // 7: Sedan / Blue-White Addis Taxi (+Z forward)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.46f, 0.16f, -0.49f, 0.46f, 0.56f, 0.49f, 0.0f, 0.0f, true);
        appendBox(v, idx, -0.40f, 0.56f, -0.24f, 0.40f, 0.94f, 0.24f, 1.0f, 0.0f, false);
        appendBox(v, idx, -0.48f, 0.14f,  0.46f, 0.48f, 0.28f, 0.51f, 4.0f, 4.0f, false); // Front bumper
        appendBox(v, idx, -0.50f, 0.00f,  0.18f, -0.42f, 0.30f,  0.38f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.42f, 0.00f,  0.18f,  0.50f, 0.30f,  0.38f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.50f, 0.00f, -0.38f, -0.42f, 0.30f, -0.18f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.42f, 0.00f, -0.38f,  0.50f, 0.30f, -0.18f, 4.0f, 4.0f, false);
        appendQuadCCW(v, idx, {-0.40f, 0.28f, 0.515f}, {-0.18f, 0.28f, 0.515f}, {-0.18f, 0.44f, 0.515f}, {-0.40f, 0.44f, 0.515f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 2.0f);
        appendQuadCCW(v, idx, { 0.18f, 0.28f, 0.515f}, { 0.40f, 0.28f, 0.515f}, { 0.40f, 0.44f, 0.515f}, { 0.18f, 0.44f, 0.515f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 2.0f);
        appendQuadCCW(v, idx, {-0.18f, 0.30f, -0.495f}, {-0.40f, 0.30f, -0.495f}, {-0.40f, 0.45f, -0.495f}, {-0.18f, 0.45f, -0.495f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
        appendQuadCCW(v, idx, { 0.40f, 0.30f, -0.495f}, { 0.18f, 0.30f, -0.495f}, { 0.18f, 0.45f, -0.495f}, { 0.40f, 0.45f, -0.495f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
        uploadMesh(MESH_CAR, v, idx);
    }

    // 8: Anbessa / Sheger City Transit Bus (+Z forward)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.48f, 0.16f, -0.49f, 0.48f, 0.56f, 0.49f, 0.0f, 0.0f, true);
        appendBox(v, idx, -0.47f, 0.56f, -0.48f, 0.47f, 0.88f, 0.48f, 1.0f, 0.0f, false);
        appendBox(v, idx, -0.48f, 0.88f, -0.49f, 0.48f, 0.96f, 0.49f, 0.0f, 5.0f, false);
        appendBox(v, idx, -0.24f, 0.95f, -0.22f, 0.24f, 1.00f, 0.22f, 5.0f, 5.0f, false); // Roof AC unit
        appendBox(v, idx, -0.50f, 0.00f,  0.22f, -0.44f, 0.28f,  0.38f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.44f, 0.00f,  0.22f,  0.50f, 0.28f,  0.38f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.50f, 0.00f, -0.38f, -0.44f, 0.28f, -0.22f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.44f, 0.00f, -0.38f,  0.50f, 0.28f, -0.22f, 4.0f, 4.0f, false);
        appendQuadCCW(v, idx, {-0.40f, 0.24f, 0.495f}, {-0.20f, 0.24f, 0.495f}, {-0.20f, 0.40f, 0.495f}, {-0.40f, 0.40f, 0.495f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 2.0f);
        appendQuadCCW(v, idx, { 0.20f, 0.24f, 0.495f}, { 0.40f, 0.24f, 0.495f}, { 0.40f, 0.40f, 0.495f}, { 0.20f, 0.40f, 0.495f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 2.0f);
        appendQuadCCW(v, idx, {-0.20f, 0.26f, -0.495f}, {-0.40f, 0.26f, -0.495f}, {-0.40f, 0.42f, -0.495f}, {-0.20f, 0.42f, -0.495f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
        appendQuadCCW(v, idx, { 0.40f, 0.26f, -0.495f}, { 0.20f, 0.26f, -0.495f}, { 0.20f, 0.42f, -0.495f}, { 0.40f, 0.42f, -0.495f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
        uploadMesh(MESH_BUS, v, idx);
    }

    // 9: Octagonal Rotunda / AU Dome / Entoto Sanctuary / Bole Terminal Concourse
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        constexpr int sides = 8;
        const float step = glm::two_pi<float>() / static_cast<float>(sides);
        auto appendRing = [&](float yB, float yT, float rB, float rT, float partId) {
            for (int i = 0; i < sides; ++i) {
                const float a0 = static_cast<float>(i) * step;
                const float a1 = static_cast<float>(i + 1) * step;
                const glm::vec3 b0(std::sin(a0) * rB, yB, std::cos(a0) * rB);
                const glm::vec3 b1(std::sin(a1) * rB, yB, std::cos(a1) * rB);
                const glm::vec3 t1(std::sin(a1) * rT, yT, std::cos(a1) * rT);
                const glm::vec3 t0(std::sin(a0) * rT, yT, std::cos(a0) * rT);
                if (rT > 0.005f) {
                    appendQuadCCW(v, idx, b0, b1, t1, t0, {0,0}, {1,0}, {1,1}, {0,1}, partId);
                } else {
                    appendTriCCW(v, idx, b0, b1, {0.0f, yT, 0.0f}, {0,0}, {1,0}, {0.5f, 1}, partId);
                }
            }
        };
        appendRing(0.00f, 0.14f, 0.51f, 0.50f, 5.0f); // Stone podium base
        appendRing(0.14f, 0.47f, 0.47f, 0.47f, 0.0f); // Travertine colonnade wall drum
        appendRing(0.47f, 0.55f, 0.50f, 0.49f, 5.0f); // Projecting cornice trim
        appendRing(0.55f, 0.78f, 0.47f, 0.24f, 1.0f); // Lower dome
        appendRing(0.78f, 0.90f, 0.24f, 0.07f, 1.0f); // Upper crown dome
        appendRing(0.90f, 1.00f, 0.06f, 0.00f, 2.0f); // Illuminated finial lantern
        uploadMesh(MESH_DOME_HALL, v, idx);
    }

    // 10: Condominium Apartment / Hotel Block with Real 3D Balconies, Stair Core, Porte-Cochere & Roof Tanks
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.49f, 0.00f, -0.47f, 0.49f, 0.16f, 0.47f, 5.0f, 5.0f, true);
        // Street-facing (+Z) entrance canopy & lobby glazing
        appendQuadCCW(v, idx, {-0.26f, 0.03f, 0.474f}, {0.26f, 0.03f, 0.474f}, {0.26f, 0.14f, 0.474f}, {-0.26f, 0.14f, 0.474f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 6.0f);
        appendBox(v, idx, -0.22f, 0.13f, 0.45f, 0.22f, 0.16f, 0.59f, 5.0f, 5.0f, true);
        // Main facade wings + central protruding vertical stairwell atrium
        appendBox(v, idx, -0.45f, 0.16f, -0.43f, 0.45f, 0.92f, 0.43f, 0.0f, 1.0f, false);
        appendBox(v, idx, -0.10f, 0.16f, -0.46f, 0.10f, 0.95f, 0.46f, 6.0f, 5.0f, false);
        // 4 tiers of 3D Concrete Projecting Balconies + Railings on Front (+Z) & Rear (-Z) wings
        for (float by : { 0.31f, 0.46f, 0.61f, 0.76f }) {
            for (float bx0 : { -0.41f, 0.15f }) {
                const float bx1 = bx0 + 0.26f;
                appendBox(v, idx, bx0, by,        0.43f, bx1, by + 0.030f, 0.52f, 5.0f, 5.0f, true);
                appendBox(v, idx, bx0, by + 0.03f, 0.50f, bx1, by + 0.065f, 0.52f, 4.0f, 4.0f, false);
                appendBox(v, idx, bx0, by,       -0.52f, bx1, by + 0.030f,-0.43f, 5.0f, 5.0f, true);
                appendBox(v, idx, bx0, by + 0.03f,-0.52f, bx1, by + 0.065f,-0.50f, 4.0f, 4.0f, false);
            }
        }
        // Roof parapet, water tank drums, solar water heater & penthouse stair exit
        appendBox(v, idx, -0.47f, 0.92f, -0.45f, 0.47f, 0.95f, 0.45f, 5.0f, 1.0f, false);
        appendBox(v, idx,  0.18f, 0.94f, -0.22f, 0.34f, 1.00f,-0.04f, 5.0f, 5.0f, false);
        appendBox(v, idx, -0.34f, 0.945f, 0.10f,-0.18f, 0.99f, 0.26f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.36f, 0.945f,-0.28f,-0.16f, 0.975f,-0.10f, 6.0f, 5.0f, false);
        uploadMesh(MESH_APARTMENT, v, idx);
    }

    // 11: Commercial Shopping Center / Civic Hall (Porte-Cochere, Shopfront Glazing, Fascia Sign & Skylight Atrium)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.50f, 0.00f, -0.48f, 0.50f, 0.44f, 0.48f, 0.0f, 5.0f, true);
        // Full-width street-facing showroom shopfront & grand drop-off porte-cochere canopy
        appendQuadCCW(v, idx, {-0.44f, 0.04f, 0.484f}, {0.44f, 0.04f, 0.484f}, {0.44f, 0.30f, 0.484f}, {-0.44f, 0.30f, 0.484f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 6.0f);
        appendBox(v, idx, -0.34f, 0.31f, 0.46f, 0.34f, 0.37f, 0.62f, 5.0f, 5.0f, true);
        appendBox(v, idx, -0.28f, 0.37f, 0.59f, 0.28f, 0.46f, 0.625f, 3.0f, 5.0f, false); // Commercial lit sign band
        // Upper commercial gallery volume + vaulted glass skylight atrium
        appendBox(v, idx, -0.44f, 0.44f, -0.42f, 0.44f, 0.80f, 0.42f, 0.0f, 5.0f, false);
        appendBox(v, idx, -0.46f, 0.78f, -0.44f, 0.46f, 0.84f, 0.44f, 5.0f, 1.0f, false);
        // Pitched glass skylight ridge
        const glm::vec3 sFL(-0.30f, 0.84f,  0.32f);
        const glm::vec3 sFR( 0.30f, 0.84f,  0.32f);
        const glm::vec3 sBL(-0.30f, 0.84f, -0.32f);
        const glm::vec3 sBR( 0.30f, 0.84f, -0.32f);
        const glm::vec3 sTF( 0.00f, 1.00f,  0.32f);
        const glm::vec3 sTB( 0.00f, 1.00f, -0.32f);
        appendQuadCCW(v, idx, sFL, sTF, sTB, sBL, {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendQuadCCW(v, idx, sTF, sFR, sBR, sTB, {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendTriCCW(v, idx, sFL, sFR, sTF, {0,0}, {1,0}, {0.5f, 1}, 1.0f);
        appendTriCCW(v, idx, sBR, sBL, sTB, {0,0}, {1,0}, {0.5f, 1}, 1.0f);
        uploadMesh(MESH_SHOPPING_MALL, v, idx);
    }

    // 12: Cantilever Mast-Arm Traffic Signal (Animated Red/Amber/Green Faces along +Z and -Z)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.07f, -0.25f, -0.07f, 0.07f, 0.96f, 0.07f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.00f,  0.89f, -0.045f, 0.90f, 0.95f, 0.045f, 4.0f, 4.0f, true);
        // Dual signal housings over traffic lanes with bold animated LED lens panels
        for (float sx : { 0.42f, 0.78f }) {
            appendBox(v, idx, sx - 0.09f, 0.70f, -0.07f, sx + 0.09f, 0.95f, 0.07f, 4.0f, 4.0f, false);
            appendQuadCCW(v, idx, {sx - 0.065f, 0.84f, 0.075f}, {sx + 0.065f, 0.84f, 0.075f}, {sx + 0.065f, 0.93f, 0.075f}, {sx - 0.065f, 0.93f, 0.075f},
                          {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
            appendQuadCCW(v, idx, {sx + 0.065f, 0.84f,-0.075f}, {sx - 0.065f, 0.84f,-0.075f}, {sx - 0.065f, 0.93f,-0.075f}, {sx + 0.065f, 0.93f,-0.075f},
                          {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
            appendQuadCCW(v, idx, {sx - 0.065f, 0.72f, 0.075f}, {sx + 0.065f, 0.72f, 0.075f}, {sx + 0.065f, 0.81f, 0.075f}, {sx - 0.065f, 0.81f, 0.075f},
                          {0,0}, {1,0}, {1,1}, {0,1}, 2.0f);
            appendQuadCCW(v, idx, {sx + 0.065f, 0.72f,-0.075f}, {sx - 0.065f, 0.72f,-0.075f}, {sx - 0.065f, 0.81f,-0.075f}, {sx + 0.065f, 0.81f,-0.075f},
                          {0,0}, {1,0}, {1,1}, {0,1}, 2.0f);
        }
        uploadMesh(MESH_TRAFFIC_SIGNAL, v, idx);
    }

    // 13: Addis Ababa Anbessa / Sheger Bus Stop Shelter (Deep Skirt, Canopy, Glazed Back, Sign Strip & Bench)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.50f, -0.35f, -0.42f, 0.50f, 0.08f, 0.42f, 5.0f, 5.0f, true);
        appendBox(v, idx, -0.45f, 0.08f, -0.34f, -0.41f, 0.88f, -0.28f, 4.0f, 4.0f, false);
        appendBox(v, idx,  0.41f, 0.08f, -0.34f,  0.45f, 0.88f, -0.28f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.41f, 0.14f, -0.33f,  0.41f, 0.82f, -0.29f, 6.0f, 6.0f, false);
        appendBox(v, idx, -0.36f, 0.22f, -0.24f,  0.36f, 0.29f, -0.02f, 4.0f, 5.0f, false);
        appendBox(v, idx, -0.52f, 0.86f, -0.38f,  0.52f, 0.96f,  0.46f, 5.0f, 5.0f, true);
        appendBox(v, idx, -0.48f, 0.90f,  0.45f,  0.48f, 1.00f,  0.485f, 3.0f, 3.0f, false);
        uploadMesh(MESH_BUS_SHELTER, v, idx);
    }

    // 14: Roadside Wayfinding & Regulatory Traffic Sign
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.07f, 0.00f, -0.07f, 0.07f, 0.96f, 0.07f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.50f, 0.62f, -0.06f, 0.50f, 1.00f, 0.06f, 3.0f, 4.0f, true);
        uploadMesh(MESH_ROAD_SIGN, v, idx);
    }

    // 15: Residential Compound Masonry Perimeter Wall (Coping Cap + Pillars)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.50f, 0.00f, -0.46f, 0.50f, 0.88f, 0.46f, 5.0f, 5.0f, true);
        appendBox(v, idx, -0.51f, 0.88f, -0.52f, 0.51f, 1.00f, 0.52f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.50f, 0.00f, -0.54f, -0.42f, 1.00f, 0.54f, 5.0f, 4.0f, false);
        appendBox(v, idx,  0.42f, 0.00f, -0.54f,  0.50f, 1.00f, 0.54f, 5.0f, 4.0f, false);
        uploadMesh(MESH_COMPOUND_WALL, v, idx);
    }

    // 16: Broad Spreading Ethiopian Acacia / Jacaranda Canopy Tree (Forked smooth trunk & smooth layered canopy pads)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendTaperedCylinder(v, idx, {0.0f, -0.16f, 0.0f}, {0.0f, 0.48f, 0.0f}, 0.072f, 0.044f, 8, 4.0f, false);
        appendTaperedCylinder(v, idx, {0.0f, 0.40f, 0.0f}, { 0.22f, 0.66f,  0.14f}, 0.040f, 0.018f, 6, 4.0f, false);
        appendTaperedCylinder(v, idx, {0.0f, 0.40f, 0.0f}, {-0.22f, 0.65f, -0.14f}, 0.040f, 0.018f, 6, 4.0f, false);
        appendTaperedCylinder(v, idx, {0.0f, 0.43f, 0.0f}, {-0.16f, 0.69f,  0.20f}, 0.036f, 0.016f, 6, 4.0f, false);
        appendTaperedCylinder(v, idx, {0.0f, 0.43f, 0.0f}, { 0.16f, 0.70f, -0.20f}, 0.036f, 0.016f, 6, 4.0f, false);

        appendSmoothFoliageLobe(v, idx, { 0.00f, 0.65f,  0.00f}, 0.38f, 0.16f, 0.36f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.28f, 0.73f,  0.16f}, 0.31f, 0.14f, 0.28f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, {-0.28f, 0.71f, -0.15f}, 0.32f, 0.14f, 0.28f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, {-0.21f, 0.77f,  0.24f}, 0.28f, 0.13f, 0.26f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.20f, 0.79f, -0.24f}, 0.27f, 0.13f, 0.26f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.02f, 0.83f,  0.03f}, 0.30f, 0.14f, 0.29f, 10, 1.0f);
        uploadMesh(MESH_TREE_BROAD, v, idx);
    }

    // 17: Traditional Ethiopian Circular Tukul Roundhouse (Adobe Drum, Stone Plinth, Door & Overhanging Thatch Cone)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        constexpr int sides = 10;
        const float step = glm::two_pi<float>() / static_cast<float>(sides);
        auto appendDrum = [&](float yB, float yT, float rB, float rT, float partId) {
            for (int i = 0; i < sides; ++i) {
                const float a0 = static_cast<float>(i) * step;
                const float a1 = static_cast<float>(i + 1) * step;
                const glm::vec3 b0(std::sin(a0) * rB, yB, std::cos(a0) * rB);
                const glm::vec3 b1(std::sin(a1) * rB, yB, std::cos(a1) * rB);
                const glm::vec3 t1(std::sin(a1) * rT, yT, std::cos(a1) * rT);
                const glm::vec3 t0(std::sin(a0) * rT, yT, std::cos(a0) * rT);
                if (rT > 0.01f) {
                    appendQuadCCW(v, idx, b0, b1, t1, t0, {0,0}, {1,0}, {1,1}, {0,1}, partId);
                } else {
                    appendTriCCW(v, idx, b0, b1, {0.0f, yT, 0.0f}, {0,0}, {1,0}, {0.5f, 1}, partId);
                }
            }
        };
        appendDrum(-0.10f, 0.14f, 0.44f, 0.43f, 5.0f); // Fieldstone plinth base
        appendDrum( 0.14f, 0.56f, 0.41f, 0.41f, 0.0f); // Warm adobe/plaster wall drum
        appendDrum( 0.54f, 0.72f, 0.53f, 0.34f, 1.0f); // Lower overhanging thatch eaves
        appendDrum( 0.72f, 0.96f, 0.34f, 0.04f, 1.0f); // Upper conical woven thatch roof
        appendBox(v, idx, -0.05f, 0.94f, -0.05f, 0.05f, 1.00f, 0.05f, 4.0f, 4.0f, false); // Crown finial
        appendBox(v, idx, -0.10f, 0.00f,  0.39f, 0.10f, 0.44f, 0.44f, 4.0f, 5.0f, false); // Recessed timber door frame
        uploadMesh(MESH_TUKUL_HOUSE, v, idx);
    }

    // 18: Grand Civic Palace / University / Hospital Wing (Colonnaded Portico, Courtyard Wings, Skylight & Red-Cross / Crest Plate)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.50f, 0.00f, -0.36f, 0.50f, 0.10f, 0.38f, 5.0f, 5.0f, true); // Grand steps plinth
        appendBox(v, idx, -0.49f, 0.10f, -0.34f, 0.49f, 0.78f, 0.24f, 0.0f, 1.0f, false); // Main building body
        appendBox(v, idx, -0.50f, 0.76f, -0.35f, 0.50f, 0.82f, 0.26f, 5.0f, 1.0f, false); // Stone cornice belt
        appendBox(v, idx, -0.22f, 0.82f, -0.22f, 0.22f, 0.95f, 0.14f, 5.0f, 1.0f, false); // Central penthouse monitor
        // Twin projecting front side wings
        appendBox(v, idx, -0.49f, 0.10f,  0.22f, -0.28f, 0.72f, 0.42f, 0.0f, 1.0f, false);
        appendBox(v, idx,  0.28f, 0.10f,  0.22f,  0.49f, 0.72f, 0.42f, 0.0f, 1.0f, false);
        // Front glazed entrance atrium + colonnade pillars + overhang canopy
        appendQuadCCW(v, idx, {-0.22f, 0.12f, 0.245f}, {0.22f, 0.12f, 0.245f}, {0.22f, 0.52f, 0.245f}, {-0.22f, 0.52f, 0.245f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 6.0f);
        appendBox(v, idx, -0.24f, 0.46f, 0.22f, 0.24f, 0.52f, 0.45f, 5.0f, 5.0f, true);
        for (float px : { -0.20f, -0.07f, 0.07f, 0.20f }) {
            appendBox(v, idx, px - 0.025f, 0.10f, 0.40f, px + 0.025f, 0.47f, 0.44f, 5.0f, 5.0f, false);
        }
        // Rooftop institutional signage / Red-Cross parapet crest (+Z and top)
        appendBox(v, idx, -0.09f, 0.86f, 0.14f, 0.09f, 0.91f, 0.17f, 7.0f, 7.0f, false);
        appendBox(v, idx, -0.025f, 0.81f, 0.14f, 0.025f, 0.96f, 0.17f, 7.0f, 7.0f, false);
        uploadMesh(MESH_CIVIC_PALACE, v, idx);
    }

    // 19: Active Construction Tower Crane (Ballast Base, Tall Tower Mast, Cab, Wide Cantilever Jib, Trolley & Aviation Strobe)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.14f, 0.00f, -0.14f, 0.14f, 0.07f, 0.14f, 5.0f, 5.0f, true); // Concrete base
        appendBox(v, idx, -0.055f, 0.07f, -0.055f, 0.055f, 0.84f, 0.055f, 0.0f, 0.0f, false); // Lattice vertical mast
        appendBox(v, idx, -0.09f, 0.78f,  0.02f, 0.09f, 0.85f, 0.14f, 6.0f, 6.0f, false); // Operator glass cab
        appendBox(v, idx, -0.045f, 0.85f, -0.34f, 0.045f, 0.90f, 0.88f, 0.0f, 0.0f, true); // Full boom + counterjib (+Z forward)
        appendBox(v, idx, -0.085f, 0.82f, -0.33f, 0.085f, 0.91f, -0.21f, 5.0f, 5.0f, true); // Concrete counterweight blocks
        appendBox(v, idx, -0.035f, 0.90f, -0.035f, 0.035f, 0.99f, 0.035f, 0.0f, 0.0f, false); // Top A-frame apex
        appendBox(v, idx, -0.025f, 0.985f, -0.025f, 0.025f, 1.00f, 0.025f, 2.0f, 2.0f, true); // Aviation warning beacon
        appendBox(v, idx, -0.04f, 0.56f, 0.44f, 0.04f, 0.85f, 0.48f, 4.0f, 4.0f, false); // Suspended hoist cable & hook block
        uploadMesh(MESH_TOWER_CRANE, v, idx);
    }

    // 20: Park Timber & Wrought-Iron Bench
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.46f, -0.10f, -0.28f, -0.38f, 0.55f,  0.28f, 4.0f, 4.0f, false); // Left frame
        appendBox(v, idx,  0.38f, -0.10f, -0.28f,  0.46f, 0.55f,  0.28f, 4.0f, 4.0f, false); // Right frame
        appendBox(v, idx, -0.48f,  0.42f, -0.24f,  0.48f, 0.50f,  0.28f, 5.0f, 5.0f, true);  // Timber seat slats
        appendBox(v, idx, -0.48f,  0.54f, -0.28f,  0.48f, 0.96f, -0.18f, 5.0f, 5.0f, false); // Timber backrest
        uploadMesh(MESH_PARK_BENCH, v, idx);
    }

    // 21: Highway & Commercial Elevated Illuminated Billboard
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.28f, -0.15f, -0.06f, -0.20f, 0.62f, 0.06f, 4.0f, 4.0f, false); // Left steel pylon
        appendBox(v, idx,  0.20f, -0.15f, -0.06f,  0.28f, 0.62f, 0.06f, 4.0f, 4.0f, false); // Right steel pylon
        appendBox(v, idx, -0.50f,  0.58f, -0.06f,  0.50f, 1.00f, 0.06f, 4.0f, 4.0f, true);  // Structural steel frame
        appendQuadCCW(v, idx, {-0.47f, 0.61f, 0.065f}, {0.47f, 0.61f, 0.065f}, {0.47f, 0.97f, 0.065f}, {-0.47f, 0.97f, 0.065f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
        appendQuadCCW(v, idx, {0.47f, 0.61f, -0.065f}, {-0.47f, 0.61f, -0.065f}, {-0.47f, 0.97f, -0.065f}, {0.47f, 0.97f, -0.065f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 3.0f);
        uploadMesh(MESH_BILLBOARD, v, idx);
    }

    // 22: Parked Commercial Passenger / Regional / Cargo Aircraft (Smooth 14-sided fuselage, cylindrical nacelles & bogies)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        constexpr int sides = 14;
        const float step = glm::two_pi<float>() / static_cast<float>(sides);
        auto appendFuselageSection = [&](float zB, float zT, float rB, float rT, float yCB, float yCT, float partId) {
            const uint32_t base = static_cast<uint32_t>(v.size());
            const float dz = std::max(zT - zB, 0.01f);
            for (int i = 0; i <= sides; ++i) {
                const float a = static_cast<float>(i % sides) * step;
                const float ca = std::cos(a), sa = std::sin(a);
                const glm::vec3 pB(ca * rB, yCB + sa * rB * 1.08f, zB);
                const glm::vec3 pT(ca * rT, yCT + sa * rT * 1.08f, zT);
                const glm::vec3 nrm = glm::normalize(glm::vec3(ca, sa * 0.94f, (rB - rT) / dz * 0.5f));
                const float u = static_cast<float>(i) / static_cast<float>(sides);
                v.push_back({ pB, nrm, {u, 0.0f}, partId });
                v.push_back({ pT, nrm, {u, 1.0f}, partId });
            }
            for (int i = 0; i < sides; ++i) {
                const uint32_t k0 = base + static_cast<uint32_t>(i * 2);
                idx.push_back(k0 + 0); idx.push_back(k0 + 2); idx.push_back(k0 + 3);
                idx.push_back(k0 + 0); idx.push_back(k0 + 3); idx.push_back(k0 + 1);
            }
        };
        // Main Fuselage Sections (14-sided smooth cross-section, nose to APU tailcone)
        appendFuselageSection(-0.48f, -0.28f, 0.024f, 0.090f, 0.37f, 0.34f, 0.0f); // Aft APU tailcone taper
        appendFuselageSection(-0.28f,  0.30f, 0.090f, 0.090f, 0.34f, 0.34f, 0.0f); // Main passenger cabin tube
        appendFuselageSection( 0.30f,  0.42f, 0.090f, 0.056f, 0.34f, 0.33f, 0.0f); // Forward cockpit taper
        appendFuselageSection( 0.42f,  0.50f, 0.056f, 0.002f, 0.33f, 0.30f, 0.0f); // Contoured nose radome

        // Flush wrap-around 4-panel flight-deck windscreen & aerodynamic aluminum belly wing-root fairing
        appendQuadCCW(v, idx, {-0.044f, 0.362f, 0.398f}, { 0.000f, 0.354f, 0.424f}, { 0.000f, 0.386f, 0.398f}, {-0.042f, 0.388f, 0.374f},
                      {0,0},{1,0},{1,1},{0,1}, 6.0f);
        appendQuadCCW(v, idx, { 0.000f, 0.354f, 0.424f}, { 0.044f, 0.362f, 0.398f}, { 0.042f, 0.388f, 0.374f}, { 0.000f, 0.386f, 0.398f},
                      {0,0},{1,0},{1,1},{0,1}, 6.0f);
        appendQuadCCW(v, idx, {-0.068f, 0.352f, 0.342f}, {-0.044f, 0.362f, 0.398f}, {-0.042f, 0.388f, 0.374f}, {-0.064f, 0.386f, 0.338f},
                      {0,0},{1,0},{1,1},{0,1}, 6.0f);
        appendQuadCCW(v, idx, { 0.044f, 0.362f, 0.398f}, { 0.068f, 0.352f, 0.342f}, { 0.064f, 0.386f, 0.338f}, { 0.042f, 0.388f, 0.374f},
                      {0,0},{1,0},{1,1},{0,1}, 6.0f);
        appendBox(v, idx, -0.092f, 0.242f, -0.14f,  0.092f, 0.278f, 0.14f,  1.0f, 1.0f, true); // Aerodynamic belly fairing

        // Swept tapering main wings + upward dihedral tips + aerodynamic winglets
        appendQuadCCW(v, idx, { 0.06f, 0.265f, -0.08f}, { 0.49f, 0.31f, -0.22f}, { 0.49f, 0.31f, -0.14f}, { 0.06f, 0.265f, 0.14f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendQuadCCW(v, idx, {-0.49f, 0.31f, -0.22f}, {-0.06f, 0.265f, -0.08f}, {-0.06f, 0.265f, 0.14f}, {-0.49f, 0.31f, -0.14f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        // Underside wing thickness + leading/trailing taper
        appendQuadCCW(v, idx, { 0.06f, 0.245f, 0.14f}, { 0.49f, 0.295f, -0.14f}, { 0.49f, 0.295f, -0.22f}, { 0.06f, 0.245f, -0.08f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendQuadCCW(v, idx, {-0.06f, 0.245f, 0.14f}, {-0.06f, 0.245f, -0.08f}, {-0.49f, 0.295f, -0.22f}, {-0.49f, 0.295f, -0.14f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 1.0f);
        appendBox(v, idx,  0.484f, 0.30f, -0.22f,  0.50f, 0.42f, -0.15f, 3.0f, 3.0f, false);
        appendBox(v, idx, -0.50f,  0.30f, -0.22f, -0.484f, 0.42f, -0.15f, 3.0f, 3.0f, false);

        // Smooth Cylindrical Turbofan Jet Engines + Polished Chrome Intake Lip + Dark Fan Blades + Hot Core Nozzle
        for (float sideX : { -0.21f, 0.21f }) {
            appendTaperedCylinder(v, idx, {sideX, 0.205f, -0.02f}, {sideX, 0.205f, 0.095f}, 0.044f, 0.048f, 12, 1.0f, true);  // Gloss cowling
            appendTaperedCylinder(v, idx, {sideX, 0.205f,  0.095f}, {sideX, 0.205f, 0.128f}, 0.048f, 0.046f, 12, 7.0f, true);  // Polished intake ring
            appendTaperedCylinder(v, idx, {sideX, 0.205f,  0.104f}, {sideX, 0.205f, 0.118f}, 0.040f, 0.012f, 10, 4.0f, true);  // Fan blades & spinner
            appendTaperedCylinder(v, idx, {sideX, 0.205f, -0.042f}, {sideX, 0.205f, -0.02f}, 0.028f, 0.036f, 10, 4.0f, true);  // Exhaust cone
            appendBox(v, idx, sideX - 0.012f, 0.23f, 0.01f, sideX + 0.012f, 0.278f, 0.10f, 1.0f, 1.0f, false); // Engine pylon
        }

        // Swept Horizontal Stabilizers + Contoured Airline Tailfin
        appendQuadCCW(v, idx, { 0.02f, 0.355f, -0.46f}, { 0.20f, 0.375f, -0.50f}, { 0.20f, 0.375f, -0.44f}, { 0.02f, 0.355f, -0.35f},
                      {0,0},{1,0},{1,1},{0,1}, 1.0f);
        appendQuadCCW(v, idx, {-0.20f, 0.375f, -0.50f}, {-0.02f, 0.355f, -0.46f}, {-0.02f, 0.355f, -0.35f}, {-0.20f, 0.375f, -0.44f},
                      {0,0},{1,0},{1,1},{0,1}, 1.0f);
        appendQuadCCW(v, idx, { 0.016f, 0.38f, -0.48f}, { 0.016f, 0.38f, -0.32f}, { 0.014f, 0.88f, -0.41f}, { 0.014f, 0.88f, -0.50f},
                      {0,0},{1,0},{1,1},{0,1}, 3.0f);
        appendQuadCCW(v, idx, {-0.016f, 0.38f, -0.32f}, {-0.016f, 0.38f, -0.48f}, {-0.014f, 0.88f, -0.50f}, {-0.014f, 0.88f, -0.41f},
                      {0,0},{1,0},{1,1},{0,1}, 3.0f);
        appendBox(v, idx, -0.015f, 0.38f, -0.495f, 0.015f, 0.88f, -0.41f, 3.0f, 3.0f, false);

        // Realistic 3-Point Tricycle Landing Gear: Chrome Oleos + Twin Round Cylindrical Bogie Tires resting on y = 0.000
        // Nose gear strut & dual nose wheels
        appendTaperedCylinder(v, idx, {0.0f, 0.042f, 0.355f}, {0.0f, 0.26f, 0.355f}, 0.010f, 0.012f, 8, 7.0f, false);
        appendTaperedCylinder(v, idx, {-0.022f, 0.042f, 0.355f}, {-0.007f, 0.042f, 0.355f}, 0.042f, 0.042f, 12, 4.0f, true);
        appendTaperedCylinder(v, idx, { 0.007f, 0.042f, 0.355f}, { 0.022f, 0.042f, 0.355f}, 0.042f, 0.042f, 12, 4.0f, true);
        // Left & right main gear struts & twin main tires (fore & aft dual bogie)
        for (float mx : { -0.078f, 0.078f }) {
            appendTaperedCylinder(v, idx, {mx, 0.052f, -0.065f}, {mx, 0.255f, -0.065f}, 0.014f, 0.016f, 8, 7.0f, false);
            appendTaperedCylinder(v, idx, {mx - 0.022f, 0.052f, -0.088f}, {mx + 0.022f, 0.052f, -0.088f}, 0.052f, 0.052f, 12, 4.0f, true);
            appendTaperedCylinder(v, idx, {mx - 0.022f, 0.052f, -0.042f}, {mx + 0.022f, 0.052f, -0.042f}, 0.052f, 0.052f, 12, 4.0f, true);
        }
        appendBox(v, idx, -0.50f,  0.39f, -0.20f, -0.47f,  0.43f, -0.16f,  2.0f, 2.0f, true);
        appendBox(v, idx,  0.47f,  0.39f, -0.20f,  0.50f,  0.43f, -0.16f,  2.0f, 2.0f, true);
        uploadMesh(MESH_AIRCRAFT_JET, v, idx);
    }

    // 23: Bole Intl Airport Panoramic ATC Control Tower (Fluted Concrete Shaft, Mullioned Cab, Observation Deck & ASR Radar)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.48f, 0.00f, -0.48f, 0.48f, 0.14f, 0.48f, 5.0f, 5.0f, true);
        appendTaperedCylinder(v, idx, {0.0f, 0.14f, 0.0f}, {0.0f, 0.72f, 0.0f}, 0.22f, 0.16f, 12, 5.0f, false);
        appendBox(v, idx, -0.33f, 0.72f, -0.33f, 0.33f, 0.77f, 0.33f, 5.0f, 5.0f, true);
        appendBox(v, idx, -0.34f, 0.77f, -0.34f, 0.34f, 0.89f, 0.34f, 6.0f, 6.0f, false);
        appendBox(v, idx, -0.40f, 0.89f, -0.40f, 0.40f, 0.93f, 0.40f, 5.0f, 1.0f, true);
        // Surveillance radar bar + radome cap + aviation red beacon
        appendBox(v, idx, -0.25f, 0.94f, -0.05f, 0.25f, 0.98f, 0.05f, 4.0f, 4.0f, false);
        appendTaperedCylinder(v, idx, {0.0f, 0.93f, 0.0f}, {0.0f, 0.97f, 0.0f}, 0.12f, 0.08f, 8, 5.0f, true);
        appendBox(v, idx, -0.035f, 0.97f, -0.035f, 0.035f, 1.00f, 0.035f, 2.0f, 2.0f, true);
        uploadMesh(MESH_ATC_TOWER, v, idx);
    }

    // 24: Terminal Passenger Jetway Boarding Bridge (Ribbed Glass Tunnel + Rotunda + Dual-Wheel Bogies)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.42f, 0.56f, -0.50f,  0.42f, 0.96f,  0.44f, 6.0f, 5.0f, true);
        for (float rz = -0.35f; rz <= 0.30f; rz += 0.22f) {
            appendBox(v, idx, -0.44f, 0.55f, rz, 0.44f, 0.98f, rz + 0.04f, 5.0f, 5.0f, true);
        }
        appendBox(v, idx, -0.46f, 0.52f,  0.42f,  0.46f, 1.00f,  0.50f, 4.0f, 5.0f, true);
        appendTaperedCylinder(v, idx, {-0.18f, 0.00f, -0.40f}, {-0.18f, 0.56f, -0.40f}, 0.14f, 0.12f, 8, 5.0f, false);
        appendBox(v, idx,  0.10f, 0.00f,  0.22f,  0.26f, 0.56f,  0.34f, 4.0f, 4.0f, false);
        appendBox(v, idx, -0.26f, 0.00f,  0.22f, -0.10f, 0.56f,  0.34f, 4.0f, 4.0f, false);
        uploadMesh(MESH_JETWAY, v, idx);
    }

    // 25: Airport Ground Support Vehicle (Fuel Tanker / Catering Truck + Cylindrical Wheels + Rotating Amber Strobe)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendBox(v, idx, -0.44f, 0.18f, -0.49f,  0.44f, 0.30f,  0.49f, 4.0f, 4.0f, true);
        appendBox(v, idx, -0.43f, 0.30f,  0.16f,  0.43f, 0.88f,  0.49f, 0.0f, 0.0f, false);
        appendBox(v, idx, -0.39f, 0.56f,  0.34f,  0.39f, 0.80f,  0.50f, 6.0f, 6.0f, false); // Tinted windshield glass
        appendBox(v, idx, -0.46f, 0.30f, -0.49f,  0.46f, 0.94f,  0.12f, 0.0f, 5.0f, false);
        // 4 cylindrical tires resting flush on y = 0.000
        for (float wz : { -0.30f, 0.30f }) {
            appendTaperedCylinder(v, idx, {-0.50f, 0.16f, wz}, {-0.40f, 0.16f, wz}, 0.16f, 0.16f, 10, 4.0f, true);
            appendTaperedCylinder(v, idx, { 0.40f, 0.16f, wz}, { 0.50f, 0.16f, wz}, 0.16f, 0.16f, 10, 4.0f, true);
        }
        appendBox(v, idx, -0.10f, 0.90f,  0.26f,  0.10f, 1.00f,  0.40f, 2.0f, 2.0f, true);
        uploadMesh(MESH_GSE_TRUCK, v, idx);
    }

    // 26: Modern Octagonal Chamfered Curtain-Wall Tower (Breaks up rectilinear box skyline silhouettes)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        constexpr int oct = 8;
        const float step = glm::two_pi<float>() / static_cast<float>(oct);
        auto appendOctSection = [&](float yB, float yT, float rad, float wallPart, float topPart) {
            for (int i = 0; i < oct; ++i) {
                const float a0 = (static_cast<float>(i) + 0.5f) * step;
                const float a1 = (static_cast<float>(i + 1) + 0.5f) * step;
                const glm::vec3 b0(std::sin(a0) * rad, yB, std::cos(a0) * rad);
                const glm::vec3 b1(std::sin(a1) * rad, yB, std::cos(a1) * rad);
                const glm::vec3 t1(std::sin(a1) * rad, yT, std::cos(a1) * rad);
                const glm::vec3 t0(std::sin(a0) * rad, yT, std::cos(a0) * rad);
                appendQuadCCW(v, idx, b0, b1, t1, t0, {0,0},{1,0},{1,1},{0,1}, wallPart);
                if (topPart >= 0.0f) {
                    appendTriCCW(v, idx, t0, t1, {0.0f, yT, 0.0f}, {0,0},{1,0},{0.5f,0.5f}, topPart);
                }
            }
        };
        appendBox(v, idx, -0.50f, 0.00f, -0.50f, 0.50f, 0.14f, 0.50f, 5.0f, 5.0f, true); // Base stone podium
        appendQuadCCW(v, idx, {-0.40f, 0.02f, 0.504f}, {0.40f, 0.02f, 0.504f}, {0.40f, 0.125f, 0.504f}, {-0.40f, 0.125f, 0.504f},
                      {0,0}, {1,0}, {1,1}, {0,1}, 6.0f);
        appendOctSection(0.14f, 0.72f, 0.49f, 0.0f, 5.0f); // Lower octagonal tower
        appendOctSection(0.70f, 0.73f, 0.505f, 5.0f, -1.0f); // Belt parapet
        appendOctSection(0.73f, 0.93f, 0.36f, 0.0f, 5.0f); // Tapered crown module
        appendBox(v, idx, -0.16f, 0.93f, -0.16f, 0.16f, 0.985f, 0.16f, 5.0f, 5.0f, false);
        appendBox(v, idx, -0.025f, 0.985f, -0.025f, 0.025f, 1.00f, 0.025f, 4.0f, 4.0f, false);
        uploadMesh(MESH_CHAMFER_TOWER, v, idx);
    }

    // 27: Slender Highland Ethiopian Juniper / Cypress Tree (Craggy layered conical tiers)
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendTaperedCylinder(v, idx, {0.0f, -0.16f, 0.0f}, {0.0f, 0.45f, 0.0f}, 0.075f, 0.030f, 8, 4.0f, false);
        appendSmoothFoliageLobe(v, idx, { 0.02f, 0.38f, -0.01f}, 0.28f, 0.22f, 0.26f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, {-0.03f, 0.56f,  0.02f}, 0.24f, 0.20f, 0.23f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.02f, 0.74f,  0.01f}, 0.19f, 0.19f, 0.18f, 10, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.00f, 0.90f, -0.01f}, 0.13f, 0.15f, 0.13f, 10, 1.0f);
        uploadMesh(MESH_TREE_CYPRESS, v, idx);
    }

    // 28: Highland Undergrowth Shrub & Multi-Blade Savanna Grass Cluster
    {
        std::vector<CityStaticVertex> v;
        std::vector<uint32_t> idx;
        appendSmoothFoliageLobe(v, idx, {-0.18f, 0.34f,  0.10f}, 0.33f, 0.30f, 0.30f, 8, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.17f, 0.38f, -0.08f}, 0.32f, 0.33f, 0.29f, 8, 1.0f);
        appendSmoothFoliageLobe(v, idx, {-0.06f, 0.42f, -0.15f}, 0.28f, 0.32f, 0.27f, 8, 1.0f);
        appendSmoothFoliageLobe(v, idx, { 0.04f, 0.47f,  0.14f}, 0.27f, 0.35f, 0.26f, 8, 1.0f);
        uploadMesh(MESH_SHRUB_GRASS, v, idx);
    }
}

City::MacroRegionPlan City::getMacroRegionPlan(int64_t rx, int64_t rz) const {
    const MacroRegionMath::MacroRegionSeedInfo seedInfo =
        MacroRegionMath::computeMacroRegionSeedInfo(m_seed, rx, rz);

    MacroRegionPlan plan;
    plan.rx = rx;
    plan.rz = rz;
    plan.hubCx = seedInfo.hubCx;
    plan.hubCz = seedInfo.hubCz;
    plan.airportCx = seedInfo.airportCx;
    plan.airportCz = seedInfo.airportCz;

    if (seedInfo.isAddisCapital || !seedInfo.hasSatelliteHub) {
        plan.regionName = (m_seed == 1337u)
            ? std::string("ADDIS ABABA METRO")
            : ("ADDIS METRO S-" + std::to_string(m_seed % 100u));
        plan.airportCode = "HAAB";
        return plan;
    }

    static const char* kRegionCities[] = {
        "ADAMA", "BISHOFTU", "HAWASSA", "BAHIR DAR", "GONDAR", "MEKELLE",
        "DIRE DAWA", "JIMMA", "SULULTA", "DEBRE BERHAN", "AMBO", "ARBA MINCH"
    };
    static const char* kSuffixes[] = {
        " METRO", " VALLEY", " HIGHLANDS", " BASIN"
    };
    static const char* kIcaoMid[] = {
        "AL", "BS", "AW", "BD", "GN", "MK", "DR", "JM", "SU", "DB", "AM", "AR"
    };

    plan.regionName = std::string(kRegionCities[seedInfo.cityIndex]) + kSuffixes[seedInfo.suffixIndex];

    char codeBuf[8];
    codeBuf[0] = 'H';
    codeBuf[1] = 'A';
    codeBuf[2] = kIcaoMid[seedInfo.cityIndex][0];
    codeBuf[3] = seedInfo.icaoSuffix;
    codeBuf[4] = '\0';
    plan.airportCode = codeBuf;
    return plan;
}

void appendVerticalWall(std::vector<CityStaticVertex>& verts,
                        std::vector<uint32_t>& indices,
                        const glm::vec2& xz0,
                        const glm::vec2& xz1,
                        float yBot0, float yTop0,
                        float yBot1, float yTop1,
                        const glm::vec3& outwardHintXZ,
                        float partId) {
    const glm::vec3 b0(xz0.x, yBot0, xz0.y);
    const glm::vec3 b1(xz1.x, yBot1, xz1.y);
    const glm::vec3 t0(xz0.x, yTop0, xz0.y);
    const glm::vec3 t1(xz1.x, yTop1, xz1.y);
    const glm::vec3 testN = glm::cross(b1 - b0, t0 - b0);
    const glm::vec2 u0(xz0.x, yBot0), u1(xz1.x, yBot1), u2(xz1.x, yTop1), u3(xz0.x, yTop0);
    if (glm::dot(testN, outwardHintXZ) >= 0.0f) {
        appendQuadCCW(verts, indices, b0, b1, t1, t0, u0, u1, u2, u3, partId);
    } else {
        appendQuadCCW(verts, indices, b1, b0, t0, t1, u1, u0, u3, u2, partId);
    }
}

void buildUndersideQuadFromEnds(std::vector<CityStaticVertex>& verts,
                                std::vector<uint32_t>& indices,
                                const glm::vec3& leftA,
                                const glm::vec3& rightA,
                                const glm::vec3& rightB,
                                const glm::vec3& leftB,
                                const glm::vec2& uvLA,
                                const glm::vec2& uvRA,
                                const glm::vec2& uvRB,
                                const glm::vec2& uvLB,
                                float partId) {
    const glm::vec3 testN = glm::cross(rightA - leftA, leftB - leftA);
    if (testN.y <= 0.0f) {
        appendQuadCCW(verts, indices, leftA, rightA, rightB, leftB, uvLA, uvRA, uvRB, uvLB, partId);
    } else {
        appendQuadCCW(verts, indices, rightA, leftA, leftB, rightB, uvRA, uvLA, uvLB, uvRB, partId);
    }
}

bool City::isAirportChunk(int64_t cx, int64_t cz) const {
    // Expand Addis Ababa Bole International Airport (HAAB) cleanly across BOTH (1, -1) and (2, -1)
    if ((cx == 1 || cx == 2) && cz == -1) {
        return true;
    }
    const int64_t rx = floorDiv(cx, 4);
    const int64_t rz = floorDiv(cz, 4);
    const MacroRegionPlan plan = getMacroRegionPlan(rx, rz);
    return (plan.airportCx == cx && plan.airportCz == cz);
}

City::MacroEnvZone City::classifyWorldZone(double worldX, double worldZ, const Terrain& terrain) const {
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
    const int64_t rx = floorDiv(cx, 4);
    const int64_t rz = floorDiv(cz, 4);

    // Check Greater Addis Ababa Region
    if (rx >= -2 && rx <= 1 && rz >= -2 && rz <= 1 && std::hypot(worldX - 400.0, worldZ + 550.0) < 4600.0) {
        // 1. Flat Bole International Airport Plateau (HAAB spans chunks (1,-1) & (2,-1))
        if ((cx == 1 || cx == 2) && cz == -1 && worldX >= 1140.0 && worldX <= 2860.0 && worldZ >= -860.0 && worldZ <= -45.0) {
            return MacroEnvZone::Airport;
        }
        // Check legacy HAAB boundary on (1, -1) if approached from west taxi/apron edge
        if (cx == 1 && cz == -1 && worldX >= 1140.0 && worldZ >= -880.0 && worldZ <= -20.0) {
            return MacroEnvZone::Airport;
        }
        // 2. Central Civic Landmarks: Meskel Square & Addis Ababa Stadium
        if (worldZ > -925.0 && worldZ < -675.0 && worldX > -620.0 && worldX < -180.0) {
            return MacroEnvZone::MeskelStadium;
        }
        // 3. Separate Entoto Mountain & Dense Natural Forest Range (North of z = -1060 or elevated ridges)
        const float th = terrain.getHeightAt(worldX, worldZ);
        if (worldZ < -1060.0 || (worldZ < -780.0 && th > 96.0f)) {
            return (th > 185.0f) ? MacroEnvZone::MountainWilds : MacroEnvZone::EntotoForest;
        }
        // 4. Downtown Urban Core (Dense Skyline)
        if (worldX >= -940.0 && worldX < -110.0 && worldZ >= -980.0 && worldZ <= 20.0) {
            return MacroEnvZone::Downtown;
        }
        // 5. Bole Modern Commercial, Hotels & Diplomatic Corridor
        if (worldX >= -110.0 && worldX < 1140.0 && worldZ >= -980.0 && worldZ <= 220.0) {
            return MacroEnvZone::Bole;
        }
        // 6. Inner Urban Residential Belt & Southern/Western Suburbs
        if (worldX >= -1540.0 && worldX <= 1220.0 && worldZ >= -1060.0 && worldZ <= 660.0) {
            return MacroEnvZone::Residential;
        }
        // 7. Smooth Rural Countryside Transition Zone (Farms, Open Pastures, Sparse Tukuls)
        if (th > 135.0f) {
            return MacroEnvZone::EntotoForest;
        }
        return MacroEnvZone::Countryside;
    }

    if (isAirportChunk(cx, cz)) {
        return MacroEnvZone::Airport;
    }
    const float th = terrain.getHeightAt(worldX, worldZ);
    if (th > 180.0f) return MacroEnvZone::MountainWilds;
    const float density = computeUrbanDensityAtWorld(worldX, worldZ);
    if (density > 0.62f) return MacroEnvZone::Downtown;
    if (density > 0.34f) return MacroEnvZone::Bole;
    if (density > 0.14f) return MacroEnvZone::Residential;
    if (th > 88.0f) return MacroEnvZone::EntotoForest;
    return MacroEnvZone::Countryside;
}

float City::computeUrbanDensity(int64_t cx, int64_t cz) const {
    return computeUrbanDensityAtWorld(
        (static_cast<double>(cx) + 0.5) * static_cast<double>(m_chunkWorldSize),
        (static_cast<double>(cz) + 0.5) * static_cast<double>(m_chunkWorldSize)
    );
}

float City::computeUrbanDensityAtWorld(double worldX, double worldZ) const {
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
    const int64_t rx = floorDiv(cx, 4);
    const int64_t rz = floorDiv(cz, 4);
    const double fx = worldX / chunkSize;
    const double fz = worldZ / chunkSize;
    float maxDensity = 0.0f;

    // Suppress artificial urban sprawl in the northern Entoto mountain/forest range & countryside outer belts
    const bool inAddisBasin = (std::hypot(worldX - 400.0, worldZ + 550.0) < 4200.0);
    if (inAddisBasin) {
        if (worldZ < -1040.0) {
            return 0.0f; // Separate Forest & Mountain Environment: no city blocks!
        }
        // Smooth Addis Urban Core & Residential falloff around (-100, -450)
        const double dCore = std::hypot((worldX + 80.0) / 1550.0, (worldZ + 380.0) / 960.0);
        const float basinDensity = std::clamp(static_cast<float>(1.18 - dCore * 0.85), 0.0f, 1.0f);
        maxDensity = std::max(maxDensity, basinDensity);
        if ((cx == 1 || cx == 2) && cz == -1) {
            maxDensity = std::max(maxDensity, 0.42f);
        }
        return maxDensity;
    }

    for (int64_t dz = -1; dz <= 1; ++dz) {
        for (int64_t dx = -1; dx <= 1; ++dx) {
            const MacroRegionMath::MacroRegionSeedInfo seedInfo =
                MacroRegionMath::computeMacroRegionSeedInfo(m_seed, rx + dx, rz + dz);
            if (!seedInfo.hasSatelliteHub) continue;
            const double centerX = static_cast<double>(seedInfo.hubCx) + 0.5;
            const double centerZ = static_cast<double>(seedInfo.hubCz) + 0.5;
            const double radius = 2.05;

            const double dc = std::hypot(fx - centerX, fz - centerZ);
            const float falloff = std::clamp(static_cast<float>(1.0 - dc / radius), 0.0f, 1.0f);
            maxDensity = std::max(maxDensity, falloff);
        }
    }
    if (isAirportChunk(cx, cz)) {
        maxDensity = std::max(maxDensity, 0.45f);
    }
    return maxDensity;
}

std::string City::classifyAddisDistrict(double worldX, double worldZ, const Terrain& terrain) const {
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
    const int64_t rx = floorDiv(cx, 4);
    const int64_t rz = floorDiv(cz, 4);

    // Greater Addis Ababa specific districts & distinct surrounding environments
    if (rx >= -2 && rx <= 1 && rz >= -2 && rz <= 1 && std::hypot(worldX - 400.0, worldZ + 550.0) < 4600.0) {
        if ((cx == 1 || cx == 2) && cz == -1 && worldZ >= -940.0 && worldZ <= 20.0) {
            return "BOLE INTL AIRPORT";
        }
        if (worldX < -400.0 && std::hypot(worldX + 480.0, worldZ + 800.0) < 155.0) {
            return "MESKEL SQUARE";
        }
        if (worldX >= -400.0 && std::hypot(worldX + 320.0, worldZ + 800.0) < 155.0) {
            return "ADDIS ABABA STADIUM";
        }
        const float th = terrain.getHeightAt(worldX, worldZ);
        if (worldZ < -1020.0 || (worldZ < -720.0 && th > 96.0f)) {
            if (worldZ > -1440.0 && std::abs(worldX + 480.0) < 460.0) {
                return "ENTOTO HILLS";
            }
            return (th > 185.0f) ? "MOUNTAIN REGION" : "FOREST REGION";
        }
        const MacroEnvZone zone = classifyWorldZone(worldX, worldZ, terrain);
        switch (zone) {
            case MacroEnvZone::Airport:        return "BOLE INTL AIRPORT";
            case MacroEnvZone::Bole:           return "BOLE COMMERCIAL";
            case MacroEnvZone::Downtown:       return "DOWNTOWN ADDIS";
            case MacroEnvZone::Residential:    return "RESIDENTIAL DIST.";
            case MacroEnvZone::Countryside:    return "COUNTRYSIDE";
            case MacroEnvZone::EntotoForest:   return "FOREST REGION";
            case MacroEnvZone::MountainWilds:  return "MOUNTAIN REGION";
            default:                           return "RESIDENTIAL DIST.";
        }
    }

    if (isAirportChunk(cx, cz)) {
        return "REGIONAL AIRPORT";
    }
    const float th = terrain.getHeightAt(worldX, worldZ);
    if (th > 180.0f) {
        return "MOUNTAIN REGION";
    }
    const float density = computeUrbanDensityAtWorld(worldX, worldZ);
    if (density > 0.65f) return "DOWNTOWN DISTRICT";
    if (density > 0.36f) return "COMMERCIAL & URBAN";
    if (density > 0.14f) return "RESIDENTIAL DIST.";
    if (th > 88.0f) return "FOREST REGION";
    return "COUNTRYSIDE";
}

bool City::isPointInAirportReserve(int64_t cx, int64_t cz, float localX, float localZ) const {
    if (!isAirportChunk(cx, cz)) return false;
    if (cz == -1 && cx == 1) {
        // Reserve Airport Plateau west of runway up to x=1140 (lx >= 180) so Bole Expressway Interchange (lx ~ 80) stays outside
        return (localX >= 220.0f && localZ >= 95.0f && localZ <= 915.0f);
    }
    if (cz == -1 && cx == 2) {
        return (localX <= 935.0f && localZ >= 95.0f && localZ <= 915.0f);
    }
    // Satellite regional airports keep clean compact single-chunk reserve
    return (localX > 426.0f && localX < 708.0f && localZ > 426.0f && localZ < 938.0f);
}

glm::vec2 City::getGlobalNodeOffset(int64_t gx, int64_t gz, const Terrain& terrain) const {
    // Keep chunk border ring (mod6 == 0 or 5) strictly aligned to grid so cross-chunk seams stay 100% crack-free
    const int mx = mod6(gx);
    const int mz = mod6(gz);
    if (mx == 0 || mx == 5 || mz == 0 || mz == 5) {
        return glm::vec2(0.0f);
    }
    // Keep main planned expressway arteries & Meskel/Stadium/Airport square hubs clean
    if (isHighwayGlobalIndex(gx) && isHighwayGlobalIndex(gz)) {
        return glm::vec2(0.0f);
    }
    const double baseWx = static_cast<double>(gx) * 160.0 + 80.0;
    const double baseWz = static_cast<double>(gz) * 160.0 + 80.0;
    const MacroEnvZone zone = classifyWorldZone(baseWx, baseWz, terrain);
    if (zone == MacroEnvZone::Airport || zone == MacroEnvZone::MeskelStadium) {
        return glm::vec2(0.0f);
    }

    float maxShift = 10.0f;
    if (zone == MacroEnvZone::Downtown || zone == MacroEnvZone::Bole) {
        if (isHighwayGlobalIndex(gx) || isHighwayGlobalIndex(gz)) {
            return glm::vec2(0.0f);
        }
        maxShift = 7.5f;
    } else if (zone == MacroEnvZone::Residential) {
        if (isHighwayGlobalIndex(gx) || isHighwayGlobalIndex(gz)) {
            maxShift = 4.0f;
        } else {
            maxShift = 12.0f;
        }
    } else {
        // Gentle alignment for rural/foothill connectors; avoid erratic squiggly zigzags
        maxShift = 10.0f;
    }

    uint32_t h = hashCoord(m_seed, gx, gz, 901u);
    const float rx = (hashToUnitFloat(h) * 2.0f - 1.0f) * maxShift;
    const float rz = (hashToUnitFloat(h) * 2.0f - 1.0f) * maxShift;
    return glm::vec2(isHighwayGlobalIndex(gx) ? 0.0f : rx,
                     isHighwayGlobalIndex(gz) ? 0.0f : rz);
}

void City::evalSegmentCenter(const CityRoadSegmentData& seg,
                             float localAlong,
                             float& outCross,
                             float& outDeriv) {
    const float spanAlong = std::max(seg.endAlong - seg.startAlong, 0.01f);
    const float localT = std::clamp((localAlong - seg.startAlong) / spanAlong, 0.0f, 1.0f);
    const float spanU = seg.edgeUEnd - seg.edgeUStart;
    const float u = seg.edgeUStart + localT * spanU;
    constexpr float kPi = glm::pi<float>();
    constexpr float kTwoPi = glm::two_pi<float>();

    const float linearOff = seg.offStart + (seg.offEnd - seg.offStart) * u;
    const float bendOff = seg.curveAmp * std::sin(kPi * u)
                        + seg.sCurveAmp * std::sin(kTwoPi * u);
    outCross = seg.baseCross + linearOff + bendOff;

    // dCross / dAlong = (dCross / dU) * (dU / dAlong)
    const float dCrossDu = (seg.offEnd - seg.offStart)
                         + seg.curveAmp * kPi * std::cos(kPi * u)
                         + seg.sCurveAmp * kTwoPi * std::cos(kTwoPi * u);
    const float dUdAlong = spanU / spanAlong;
    outDeriv = dCrossDu * dUdAlong;
}

bool City::isHighwayGlobalIndex(int64_t gridIdx) const {
    return (mod6(gridIdx) == 2);
}

bool City::isPinnedAirportRoadEdge(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB) const {
    const int64_t lxA = std::min(gxA, gxB);
    const int64_t lzA = std::min(gzA, gzB);
    const int64_t lxB = std::max(gxA, gxB);
    const int64_t lzB = std::max(gzA, gzB);
    const bool alongZ = (lxA == lxB);

    // Preserve Bole-Airport Flyover Overpass & N-S Underpass Interchange (x=1040, z=-560)
    if (!alongZ && lzA == -4 && (lxA == 5 || lxA == 6)) {
        return true;
    }
    if (alongZ && lxA == 6 && lzA >= -5 && lzA <= -3) {
        return true;
    }

    // Preserve connected Kebena River Bridge highway crossing in Bole/Downtown Addis (x=400, z=-40)
    if (alongZ && lxA == 2 && lzA == -1 && lzB == 0) {
        return true;
    }

    return false;
}

void City::computeEdgeCurveParams(int64_t gxA,
                                  int64_t gzA,
                                  int64_t gxB,
                                  int64_t gzB,
                                  bool isBorderHalfEdge,
                                  const Terrain& terrain,
                                  float& outCurveAmp,
                                  float& outSCurveAmp) const {
    outCurveAmp = 0.0f;
    outSCurveAmp = 0.0f;
    if (isBorderHalfEdge) {
        return;
    }
    const int64_t sxA = std::min(gxA, gxB);
    const int64_t szA = std::min(gzA, gzB);
    const int64_t sxB = std::max(gxA, gxB);
    const int64_t szB = std::max(gzA, gzB);
    const bool alongZ = (sxA == sxB);
    const bool highway = alongZ ? isHighwayGlobalIndex(sxA) : isHighwayGlobalIndex(szA);

    const double midWx = 0.5 * (static_cast<double>(sxA) + static_cast<double>(sxB)) * 160.0 + 80.0;
    const double midWz = 0.5 * (static_cast<double>(szA) + static_cast<double>(szB)) * 160.0 + 80.0;
    const MacroEnvZone zoneMid = classifyWorldZone(midWx, midWz, terrain);
    if (zoneMid == MacroEnvZone::MeskelStadium || zoneMid == MacroEnvZone::Airport) {
        return;
    }

    uint32_t edgeRng = hashCoord(m_seed, sxA * 37LL + sxB, szA * 37LL + szB, alongZ ? 401u : 409u);
    const float r1 = hashToUnitFloat(edgeRng) * 2.0f - 1.0f;
    const float r2 = hashToUnitFloat(edgeRng) * 2.0f - 1.0f;
    if (zoneMid == MacroEnvZone::Countryside || zoneMid == MacroEnvZone::EntotoForest) {
        // Gentle sweeping connector curve; avoid wild S-curve zigzags
        outCurveAmp = r1 * 10.5f;
        outSCurveAmp = 0.0f;
    } else if (zoneMid == MacroEnvZone::Residential) {
        outCurveAmp = r1 * (highway ? 6.5f : 9.5f);
        outSCurveAmp = highway ? 0.0f : (r2 * 4.0f);
    } else if (!highway) {
        outCurveAmp = r1 * 5.0f;
    }
}

bool City::isBaseRoadCandidate(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB, const Terrain& terrain) const {
    const int64_t sGxA = std::min(gxA, gxB);
    const int64_t sGzA = std::min(gzA, gzB);
    const int64_t sGxB = std::max(gxA, gxB);
    const int64_t sGzB = std::max(gzA, gzB);
    if (std::abs(sGxB - sGxA) + std::abs(sGzB - sGzA) != 1) {
        return false;
    }

    const bool alongZ = (sGxA == sGxB);
    const bool highway = alongZ ? isHighwayGlobalIndex(sGxA) : isHighwayGlobalIndex(sGzA);
    const int lineMod = alongZ ? mod6(sGxA) : mod6(sGzA);

    const double ax = static_cast<double>(sGxA) * 160.0 + 80.0;
    const double az = static_cast<double>(sGzA) * 160.0 + 80.0;
    const double bx = static_cast<double>(sGxB) * 160.0 + 80.0;
    const double bz = static_cast<double>(sGzB) * 160.0 + 80.0;

    // 1. Protect Bole & Regional Airport Runways/Aprons; keep West HAAB Overpass entry intact
    for (int s = 0; s <= 4; ++s) {
        const double t = static_cast<double>(s) * 0.25;
        const double sx = ax + (bx - ax) * t;
        const double sz = az + (bz - az) * t;
        const int64_t scx = static_cast<int64_t>(std::floor(sx / static_cast<double>(m_chunkWorldSize)));
        const int64_t scz = static_cast<int64_t>(std::floor(sz / static_cast<double>(m_chunkWorldSize)));
        const float lx = static_cast<float>(sx - static_cast<double>(scx) * static_cast<double>(m_chunkWorldSize));
        const float lz = static_cast<float>(sz - static_cast<double>(scz) * static_cast<double>(m_chunkWorldSize));
        if (isPointInAirportReserve(scx, scz, lx, lz)) {
            return false;
        }
    }
    if (!alongZ && sGxA == 6 && sGxB == 7 && sGzA >= -6 && sGzA <= -1) {
        return (sGzA == -4);
    }
    if (isPinnedAirportRoadEdge(sGxA, sGzA, sGxB, sGzB)) {
        return true;
    }

    const double midX = 0.5 * (ax + bx);
    const double midZ = 0.5 * (az + bz);
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t midCx = static_cast<int64_t>(std::floor(midX / chunkSize));
    const int64_t midCz = static_cast<int64_t>(std::floor(midZ / chunkSize));
    const int64_t midRx = floorDiv(midCx, 4);
    const int64_t midRz = floorDiv(midCz, 4);
    const float densityMid = computeUrbanDensityAtWorld(midX, midZ);
    const MacroEnvZone zoneMid = classifyWorldZone(midX, midZ, terrain);

    const bool inAddisBasinCoords = (std::hypot(midX - 400.0, midZ + 550.0) < 4200.0);
    const bool isAddisUrbanCore = inAddisBasinCoords && (midZ >= -1040.0 && midZ <= 740.0 && midX >= -1160.0 && midX <= 1220.0);
    const bool isAddisEntotoFoothill = inAddisBasinCoords && (midZ >= -1220.0 && midZ < -1040.0);

    // Check satellite hub / regional airport valley corridor membership
    bool nearSatCorridor = false;
    bool inAptPerimeter = false;
    if (!inAddisBasinCoords) {
        const MacroRegionMath::MacroRegionSeedInfo satInfo =
            MacroRegionMath::computeMacroRegionSeedInfo(m_seed, midRx, midRz);
        if (satInfo.hasSatelliteHub) {
            const double hubX = (static_cast<double>(satInfo.hubCx) + 0.5) * chunkSize;
            const double hubZ = (static_cast<double>(satInfo.hubCz) + 0.5) * chunkSize;
            const double aptX = static_cast<double>(satInfo.airportCx) * chunkSize + 560.0;
            const double aptZ = static_cast<double>(satInfo.airportCz) * chunkSize + 682.0;
            const double dHub = std::hypot(midX - hubX, midZ - hubZ);
            const double dApt = std::hypot(midX - aptX, midZ - aptZ);
            inAptPerimeter = (midCx == satInfo.airportCx && midCz == satInfo.airportCz) || (dApt < 820.0);
            const bool betweenHubAndApt =
                (midX >= std::min(hubX, aptX) - 420.0 && midX <= std::max(hubX, aptX) + 420.0 &&
                 midZ >= std::min(hubZ, aptZ) - 420.0 && midZ <= std::max(hubZ, aptZ) + 420.0);
            nearSatCorridor = (dHub < 1760.0) || inAptPerimeter || betweenHubAndApt;
        }
    }

    // 2. Environment layout filtering BEFORE expensive multi-point terrain sampling
    if (zoneMid == MacroEnvZone::MountainWilds) {
        return false; // Always keep mountain landscapes wild and road-free
    }

    float maxAlongGrade = m_roadConfig.urbanMaxAlongGrade;
    float maxStepGrade  = m_roadConfig.urbanMaxStepGrade;
    float maxCrossGrade = m_roadConfig.urbanMaxCrossGrade;
    float maxElevM      = m_roadConfig.urbanMaxElevM;

    if (zoneMid == MacroEnvZone::EntotoForest) {
        // Keep natural forests wild; allow only justified foothill loop road in lower Addis Entoto
        if (!isAddisEntotoFoothill || !highway) {
            return false;
        }
        if (std::abs(midX + 80.0) > 680.0) {
            return false;
        }
        maxAlongGrade = m_roadConfig.mountainMaxAlongGrade;
        maxStepGrade  = m_roadConfig.mountainMaxStepGrade;
        maxCrossGrade = m_roadConfig.mountainMaxCrossGrade;
        maxElevM      = m_roadConfig.mountainMaxElevM;
    } else if (densityMid < m_roadConfig.suburbanMinDensity && !inAptPerimeter) {
        // Rural / Countryside: NO random rural grids or wandering secondary hill roads!
        // Allow only main highway corridors connecting meaningful hub/airport zones.
        if (!highway) {
            return false;
        }
        // Only connect Addis metro edge to Bole HAAB airport corridor; avoid dangling countryside tentacles
        const bool inValidAddisConnector = inAddisBasinCoords &&
            (midX >= 800.0 && midX <= 1220.0 && midZ >= -760.0 && midZ <= -120.0);
        if (!inValidAddisConnector && !nearSatCorridor) {
            return false;
        }
        maxAlongGrade = m_roadConfig.ruralMaxAlongGrade;
        maxStepGrade  = m_roadConfig.ruralMaxStepGrade;
        maxCrossGrade = m_roadConfig.ruralMaxCrossGrade;
        maxElevM      = m_roadConfig.ruralMaxElevM;
    } else if (densityMid < m_roadConfig.urbanGridMinDensity || zoneMid == MacroEnvZone::Residential) {
        // Suburban neighborhood: organized lower-density street grid (every 2nd street: 0, 2, 4 -> 320m blocks)
        if ((lineMod % 2) != 0 && !inAptPerimeter) {
            return false;
        }
        if (inAddisBasinCoords && !isAddisUrbanCore) {
            return false;
        }
        maxAlongGrade = m_roadConfig.suburbanMaxAlongGrade;
        maxStepGrade  = m_roadConfig.suburbanMaxStepGrade;
        maxCrossGrade = m_roadConfig.suburbanMaxCrossGrade;
        maxElevM      = m_roadConfig.suburbanMaxElevM;
    } else {
        // Urban Core / Downtown / Bole / Airport Plateau: dense connected urban road grid
        if (inAddisBasinCoords && !isAddisUrbanCore && zoneMid != MacroEnvZone::Airport) {
            return false;
        }
    }

    // 3. Multi-point terrain height, normal slope, and cross-slope validation along ACTUAL curved path
    const glm::vec2 nOffA = getGlobalNodeOffset(sGxA, sGzA, terrain);
    const glm::vec2 nOffB = getGlobalNodeOffset(sGxB, sGzB, terrain);
    float curveAmp = 0.0f, sCurveAmp = 0.0f;
    computeEdgeCurveParams(sGxA, sGzA, sGxB, sGzB, false, terrain, curveAmp, sCurveAmp);

    const double baseStartAlong = alongZ ? (az + nOffA.y) : (ax + nOffA.x);
    const double baseEndAlong   = alongZ ? (bz + nOffB.y) : (bx + nOffB.x);
    const double baseCross      = alongZ ? ax : az;
    const float offStart        = alongZ ? nOffA.x : nOffA.y;
    const float offEnd          = alongZ ? nOffB.x : nOffB.y;
    const float latProbeHalfW   = (highway ? 10.5f : 6.0f) + 2.5f;
    const float crossSpanM      = 2.0f * latProbeHalfW;
    const float maxPtGrade      = maxStepGrade * 1.35f;

    constexpr int kSamples = 16;
    constexpr float kPi = glm::pi<float>();
    constexpr float kTwoPi = glm::two_pi<float>();

    float prevSurfY = 0.0f;
    double prevWx = 0.0, prevWz = 0.0;
    float firstSurfY = 0.0f, lastSurfY = 0.0f;
    float firstRawG = 0.0f, lastRawG = 0.0f;
    bool anyBridge = false;
    bool prevBridge = false;

    for (int k = 0; k <= kSamples; ++k) {
        const float u = static_cast<float>(k) / static_cast<float>(kSamples);
        const double along = baseStartAlong + (baseEndAlong - baseStartAlong) * static_cast<double>(u);
        const double cross = baseCross + static_cast<double>(
            offStart + (offEnd - offStart) * u + curveAmp * std::sin(kPi * u) + sCurveAmp * std::sin(kTwoPi * u));
        const double wx = alongZ ? cross : along;
        const double wz = alongZ ? along : cross;

        bool isBr = false;
        const float surfY = evalRoadSurfacePointY(wx, wz, highway, terrain, isBr);
        const float g = terrain.getHeightAt(wx, wz);

        if (k == 0) { firstSurfY = surfY; firstRawG = g; }
        if (k == kSamples) { lastSurfY = surfY; lastRawG = g; }

        const bool isViaductSpan = isBr || (highway && std::abs(surfY - (g + 0.55f)) > 0.35f);
        if (isViaductSpan) {
            if (!highway) return false;
            anyBridge = true;
        } else {
            if (g < m_waterLevel + 0.45f || g > maxElevM) {
                return false;
            }
            const float gL = alongZ ? terrain.getHeightAt(wx - latProbeHalfW, wz) : terrain.getHeightAt(wx, wz - latProbeHalfW);
            const float gR = alongZ ? terrain.getHeightAt(wx + latProbeHalfW, wz) : terrain.getHeightAt(wx, wz + latProbeHalfW);
            const float crossGrade = std::abs(gR - gL) / crossSpanM;
            if (crossGrade > maxCrossGrade) {
                return false;
            }
            const glm::vec3 nrm = terrain.getNormalAt(wx, wz);
            const float horizN = std::sqrt(std::max(0.0f, 1.0f - nrm.y * nrm.y));
            const float ptGrade = horizN / std::max(0.05f, nrm.y);
            if (ptGrade > maxPtGrade) {
                return false;
            }
        }

        if (k > 0) {
            const float segStepM = std::max(8.0f, static_cast<float>(std::hypot(wx - prevWx, wz - prevWz)));
            const float stepGrade = std::abs(surfY - prevSurfY) / segStepM;
            const float allowedStep = (isBr || prevBridge) ? m_roadConfig.urbanBridgeMaxAlongGrade : maxStepGrade;
            if (stepGrade > allowedStep) {
                return false;
            }
        }
        prevSurfY = surfY;
        prevWx = wx;
        prevWz = wz;
        prevBridge = isBr;
    }

    // Bridges must anchor onto dry terrain at both ends
    if (anyBridge && (firstRawG < m_waterLevel + 0.45f || lastRawG < m_waterLevel + 0.45f)) {
        return false;
    }

    const float alongLenM = std::max(40.0f, static_cast<float>(std::abs(baseEndAlong - baseStartAlong)));
    const float totalAlongGrade = std::abs(lastSurfY - firstSurfY) / alongLenM;
    const float allowedAlong = anyBridge ? m_roadConfig.urbanBridgeMaxAlongGrade : maxAlongGrade;
    if (totalAlongGrade > allowedAlong) {
        return false;
    }

    return true;
}

namespace {

// Deterministic padded road graph solver: peels dangling degree-1 dead-ends (K=3 passes)
// and removes tiny isolated hill islands (< 5 edges) cleanly while keeping chunk seams identical.
struct LocalRoadGraph {
    int64_t minGx = 0;
    int64_t minGz = 0;
    int nx = 0;
    int nz = 0;
    std::vector<uint8_t> hEdge; // E-W: [gzOff * (nx - 1) + gxOff] connecting (gx,gz)-(gx+1,gz)
    std::vector<uint8_t> vEdge; // N-S: [gzOff * nx + gxOff]       connecting (gx,gz)-(gx,gz+1)
    std::vector<uint8_t> pinnedNode;

    bool hasH(int x, int z) const {
        if (x < 0 || x >= nx - 1 || z < 0 || z >= nz) return false;
        return hEdge[static_cast<size_t>(z) * (nx - 1) + x] != 0;
    }
    bool hasV(int x, int z) const {
        if (x < 0 || x >= nx || z < 0 || z >= nz - 1) return false;
        return vEdge[static_cast<size_t>(z) * nx + x] != 0;
    }
    bool isBoundaryNode(int x, int z) const {
        return (x == 0 || x == nx - 1 || z == 0 || z == nz - 1);
    }
    int nodeDegree(int x, int z) const {
        int d = 0;
        if (hasH(x - 1, z)) ++d;
        if (hasH(x, z))     ++d;
        if (hasV(x, z - 1)) ++d;
        if (hasV(x, z))     ++d;
        return d;
    }
    bool queryEdge(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB) const {
        const int64_t sGxA = std::min(gxA, gxB);
        const int64_t sGzA = std::min(gzA, gzB);
        const int64_t sGxB = std::max(gxA, gxB);
        const int64_t sGzB = std::max(gzA, gzB);
        const int lx = static_cast<int>(sGxA - minGx);
        const int lz = static_cast<int>(sGzA - minGz);
        if (sGxA == sGxB && sGzB == sGzA + 1) return hasV(lx, lz);
        if (sGzA == sGzB && sGxB == sGxA + 1) return hasH(lx, lz);
        return false;
    }
};

template <typename CandidateFn, typename PinFn>
LocalRoadGraph buildSolvedRoadGraph(int64_t originGx,
                                    int64_t originGz,
                                    int gridNodesX,
                                    int gridNodesZ,
                                    CandidateFn&& candidateFn,
                                    PinFn&& pinFn) {
    LocalRoadGraph g;
    g.minGx = originGx;
    g.minGz = originGz;
    g.nx = gridNodesX;
    g.nz = gridNodesZ;
    g.hEdge.assign(static_cast<size_t>(gridNodesZ) * (gridNodesX - 1), 0);
    g.vEdge.assign(static_cast<size_t>(gridNodesZ - 1) * gridNodesX, 0);
    g.pinnedNode.assign(static_cast<size_t>(gridNodesZ) * gridNodesX, 0);

    for (int z = 0; z < gridNodesZ; ++z) {
        const int64_t gz = originGz + z;
        for (int x = 0; x < gridNodesX; ++x) {
            const int64_t gx = originGx + x;
            if (x < gridNodesX - 1 && candidateFn(gx, gz, gx + 1, gz)) {
                g.hEdge[static_cast<size_t>(z) * (gridNodesX - 1) + x] = 1;
                if (pinFn(gx, gz, gx + 1, gz)) {
                    g.pinnedNode[static_cast<size_t>(z) * gridNodesX + x] = 1;
                    g.pinnedNode[static_cast<size_t>(z) * gridNodesX + (x + 1)] = 1;
                }
            }
            if (z < gridNodesZ - 1 && candidateFn(gx, gz, gx, gz + 1)) {
                g.vEdge[static_cast<size_t>(z) * gridNodesX + x] = 1;
                if (pinFn(gx, gz, gx, gz + 1)) {
                    g.pinnedNode[static_cast<size_t>(z) * gridNodesX + x] = 1;
                    g.pinnedNode[static_cast<size_t>(z + 1) * gridNodesX + x] = 1;
                }
            }
        }
    }

    // Pass 1: Peel dangling degree-1 dead-end chains (K = 8 passes, Halo margin >= 9 -> seam-identical)
    for (int pass = 0; pass < 8; ++pass) {
        std::vector<std::pair<bool, size_t>> removeList;
        for (int z = 1; z < gridNodesZ - 1; ++z) {
            for (int x = 1; x < gridNodesX - 1; ++x) {
                if (g.pinnedNode[static_cast<size_t>(z) * gridNodesX + x] != 0) continue;
                if (g.nodeDegree(x, z) != 1) continue;
                if (g.hasH(x - 1, z))      removeList.push_back({ true,  static_cast<size_t>(z) * (gridNodesX - 1) + (x - 1) });
                else if (g.hasH(x, z))     removeList.push_back({ true,  static_cast<size_t>(z) * (gridNodesX - 1) + x });
                else if (g.hasV(x, z - 1)) removeList.push_back({ false, static_cast<size_t>(z - 1) * gridNodesX + x });
                else if (g.hasV(x, z))     removeList.push_back({ false, static_cast<size_t>(z) * gridNodesX + x });
            }
        }
        if (removeList.empty()) break;
        for (const auto& item : removeList) {
            if (item.first) g.hEdge[item.second] = 0;
            else            g.vEdge[item.second] = 0;
        }
    }

    // Pass 2: Cull tiny isolated disconnected road islands (< 5 edges and away from boundary/pinned nodes)
    std::vector<uint8_t> visited(static_cast<size_t>(gridNodesZ) * gridNodesX, 0);
    std::vector<int> stack;
    std::vector<int> compNodes;
    for (int sz = 1; sz < gridNodesZ - 1; ++sz) {
        for (int sx = 1; sx < gridNodesX - 1; ++sx) {
            const size_t sIdx = static_cast<size_t>(sz) * gridNodesX + sx;
            if (visited[sIdx] || g.nodeDegree(sx, sz) == 0) continue;
            stack.clear();
            compNodes.clear();
            stack.push_back(static_cast<int>(sIdx));
            visited[sIdx] = 1;
            bool touchesBoundaryOrPin = false;
            int edgeSum = 0;
            while (!stack.empty()) {
                const int cur = stack.back();
                stack.pop_back();
                compNodes.push_back(cur);
                const int cx = cur % gridNodesX;
                const int cz = cur / gridNodesX;
                if (g.isBoundaryNode(cx, cz) || g.pinnedNode[static_cast<size_t>(cur)] != 0) {
                    touchesBoundaryOrPin = true;
                }
                edgeSum += g.nodeDegree(cx, cz);
                auto tryPush = [&](int nxPos, int nzPos) {
                    if (nxPos < 0 || nxPos >= gridNodesX || nzPos < 0 || nzPos >= gridNodesZ) return;
                    const size_t nIdx = static_cast<size_t>(nzPos) * gridNodesX + nxPos;
                    if (!visited[nIdx]) {
                        visited[nIdx] = 1;
                        stack.push_back(static_cast<int>(nIdx));
                    }
                };
                if (g.hasH(cx - 1, cz)) tryPush(cx - 1, cz);
                if (g.hasH(cx, cz))     tryPush(cx + 1, cz);
                if (g.hasV(cx, cz - 1)) tryPush(cx, cz - 1);
                if (g.hasV(cx, cz))     tryPush(cx, cz + 1);
            }
            const int compEdges = edgeSum / 2;
            if (!touchesBoundaryOrPin && compEdges < 5) {
                for (int cur : compNodes) {
                    const int cx = cur % gridNodesX;
                    const int cz = cur / gridNodesX;
                    if (g.hasH(cx - 1, cz)) g.hEdge[static_cast<size_t>(cz) * (gridNodesX - 1) + (cx - 1)] = 0;
                    if (g.hasH(cx, cz))     g.hEdge[static_cast<size_t>(cz) * (gridNodesX - 1) + cx] = 0;
                    if (g.hasV(cx, cz - 1)) g.vEdge[static_cast<size_t>(cz - 1) * gridNodesX + cx] = 0;
                    if (g.hasV(cx, cz))     g.vEdge[static_cast<size_t>(cz) * gridNodesX + cx] = 0;
                }
            }
        }
    }

    return g;
}

} // namespace

bool City::isRoadSegmentActive(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB, const Terrain& terrain) const {
    if (!isBaseRoadCandidate(gxA, gzA, gxB, gzB, terrain)) {
        return false;
    }
    const int64_t minX = std::min(gxA, gxB) - 9;
    const int64_t minZ = std::min(gzA, gzB) - 9;
    const LocalRoadGraph graph = buildSolvedRoadGraph(
        minX, minZ, 20, 20,
        [&](int64_t x0, int64_t z0, int64_t x1, int64_t z1) {
            return isBaseRoadCandidate(x0, z0, x1, z1, terrain);
        },
        [&](int64_t x0, int64_t z0, int64_t x1, int64_t z1) {
            return isPinnedAirportRoadEdge(x0, z0, x1, z1);
        }
    );
    return graph.queryEdge(gxA, gzA, gxB, gzB);
}

float City::evalRoadSurfacePointY(double worldX,
                                   double worldZ,
                                   bool isHighwayAxis,
                                   const Terrain& terrain,
                                   bool& outIsBridge) const {
    const float g = terrain.getHeightAt(worldX, worldZ);
    constexpr float kRoadClearance = 0.55f;
    const float landY = g + kRoadClearance;

    if (!isHighwayAxis) {
        outIsBridge = false;
        return landY;
    }

    // Measure proximity to low valley lakes/rivers for smooth bridge approach grading
    const float minWaterNear = std::min({
        g,
        terrain.getHeightAt(worldX - 28.0, worldZ),
        terrain.getHeightAt(worldX + 28.0, worldZ),
        terrain.getHeightAt(worldX, worldZ - 28.0),
        terrain.getHeightAt(worldX, worldZ + 28.0),
        terrain.getHeightAt(worldX - 64.0, worldZ),
        terrain.getHeightAt(worldX + 64.0, worldZ),
        terrain.getHeightAt(worldX, worldZ - 64.0),
        terrain.getHeightAt(worldX, worldZ + 64.0),
        terrain.getHeightAt(worldX - 104.0, worldZ),
        terrain.getHeightAt(worldX + 104.0, worldZ),
        terrain.getHeightAt(worldX, worldZ - 104.0),
        terrain.getHeightAt(worldX, worldZ + 104.0),
        terrain.getHeightAt(worldX - 144.0, worldZ),
        terrain.getHeightAt(worldX + 144.0, worldZ),
        terrain.getHeightAt(worldX, worldZ - 144.0),
        terrain.getHeightAt(worldX, worldZ + 144.0)
    });

    const float rawBlend = std::clamp((m_waterLevel + 15.5f - minWaterNear) / 14.5f, 0.0f, 1.0f);
    const float bridgeBlend = rawBlend * rawBlend * (3.0f - 2.0f * rawBlend);
    float deckTarget = std::max(landY, m_waterLevel + 11.2f);
    if (bridgeBlend > 0.001f) {
        const float bankHighN = std::max(terrain.getHeightAt(worldX, worldZ - 165.0), terrain.getHeightAt(worldX, worldZ - 310.0));
        const float bankHighS = std::max(terrain.getHeightAt(worldX, worldZ + 165.0), terrain.getHeightAt(worldX, worldZ + 310.0));
        const float bankHighW = std::max(terrain.getHeightAt(worldX - 165.0, worldZ), terrain.getHeightAt(worldX - 310.0, worldZ));
        const float bankHighE = std::max(terrain.getHeightAt(worldX + 165.0, worldZ), terrain.getHeightAt(worldX + 310.0, worldZ));
        const float spanBankY = std::max(std::min(bankHighN, bankHighS), std::min(bankHighW, bankHighE));
        const float viaductTarget = std::min(std::max(m_waterLevel + 11.2f, spanBankY - 1.2f), 41.8f);
        deckTarget = std::max(deckTarget, viaductTarget);
    }
    const float resultY = landY + bridgeBlend * (deckTarget - landY);

    outIsBridge = (resultY - g > 1.75f);
    return resultY;
}

bool City::isRoundaboutNode(int64_t gx, int64_t gz, const Terrain& terrain) const {
    const glm::vec2 nOff = getGlobalNodeOffset(gx, gz, terrain);
    const double wxC = static_cast<double>(gx) * 160.0 + 80.0 + static_cast<double>(nOff.x);
    const double wzC = static_cast<double>(gz) * 160.0 + 80.0 + static_cast<double>(nOff.y);
    // Keep the Bole-Airport Flyover Overpass Interchange (gx=6, gz=-4) free of roundabouts
    if (gx == 6 && gz == -4) return false;

    const float density = computeUrbanDensityAtWorld(wxC, wzC);
    if (density <= 0.34f) return false;

    const bool hX = isHighwayGlobalIndex(gx);
    const bool hZ = isHighwayGlobalIndex(gz);
    // Signature urban roundabouts at highway crossings & key Bole / Downtown avenue intersections
    const bool candidate = (hX && hZ) || (hX && mod6(gz) == 4) || (hZ && mod6(gx) == 4);
    if (!candidate) return false;

    // Require all 4 road arms active so roundabouts serve full 4-way urban plazas cleanly
    if (!isRoadSegmentActive(gx, gz, gx, gz - 1, terrain) ||
        !isRoadSegmentActive(gx, gz, gx, gz + 1, terrain) ||
        !isRoadSegmentActive(gx, gz, gx - 1, gz, terrain) ||
        !isRoadSegmentActive(gx, gz, gx + 1, gz, terrain)) {
        return false;
    }

    // Must sit on dry terrain cleanly clear of bridges and airport reserve
    float minH = std::numeric_limits<float>::max();
    float maxH = -std::numeric_limits<float>::max();
    for (float ox : { -18.0f, 0.0f, 18.0f }) {
        for (float oz : { -18.0f, 0.0f, 18.0f }) {
            const float h = terrain.getHeightAt(wxC + ox, wzC + oz);
            minH = std::min(minH, h);
            maxH = std::max(maxH, h);
            bool br = false;
            evalRoadSurfacePointY(wxC + ox, wzC + oz, true, terrain, br);
            if (br) return false;
        }
    }
    if (minH < m_waterLevel + 1.0f || (maxH - minH) > 6.5f) {
        return false;
    }

    const int64_t cx = static_cast<int64_t>(std::floor(wxC / static_cast<double>(m_chunkWorldSize)));
    const int64_t cz = static_cast<int64_t>(std::floor(wzC / static_cast<double>(m_chunkWorldSize)));
    const float lx = static_cast<float>(wxC - static_cast<double>(cx) * static_cast<double>(m_chunkWorldSize));
    const float lz = static_cast<float>(wzC - static_cast<double>(cz) * static_cast<double>(m_chunkWorldSize));
    if (isPointInAirportReserve(cx, cz, lx, lz)) {
        return false;
    }
    return true;
}

void City::computeIntersectionGridY(int64_t gx,
                                    int64_t gz,
                                    float halfW,
                                    float halfD,
                                    const Terrain& terrain,
                                    CityIntersectionNodeData& outNode) const {
    const glm::vec2 nOff = getGlobalNodeOffset(gx, gz, terrain);
    const double wxC = static_cast<double>(gx) * 160.0 + 80.0 + static_cast<double>(nOff.x);
    const double wzC = static_cast<double>(gz) * 160.0 + 80.0 + static_cast<double>(nOff.y);
    const bool isHwyNode = isHighwayGlobalIndex(gx) || isHighwayGlobalIndex(gz);

    const float xOffs[3] = { -halfW, 0.0f, halfW };
    const float zOffs[3] = { -halfD, 0.0f, halfD };

    bool anyBridge = false;
    float maxDeck = -std::numeric_limits<float>::max();

    for (int izSub = 0; izSub < 3; ++izSub) {
        for (int ixSub = 0; ixSub < 3; ++ixSub) {
            bool br = false;
            const float yVal = evalRoadSurfacePointY(
                wxC + static_cast<double>(xOffs[ixSub]),
                wzC + static_cast<double>(zOffs[izSub]),
                isHwyNode,
                terrain,
                br
            );
            outNode.gridY[izSub][ixSub] = yVal;
            if (br) {
                anyBridge = true;
            }
            maxDeck = std::max(maxDeck, yVal);
        }
    }

    // Keep bridge junctions strictly level across water crossings
    if (anyBridge) {
        for (int izSub = 0; izSub < 3; ++izSub) {
            for (int ixSub = 0; ixSub < 3; ++ixSub) {
                outNode.gridY[izSub][ixSub] = std::max(outNode.gridY[izSub][ixSub], maxDeck);
            }
        }
    }

    outNode.centerY = outNode.gridY[1][1];
    outNode.isBridge = anyBridge;
}

void City::createCityChunk(const ChunkCoord& coord, const Terrain& terrain) {
    CityChunk chunk;
    chunk.coord = coord;
    chunk.originX = static_cast<double>(coord.cx) * static_cast<double>(m_chunkWorldSize);
    chunk.originZ = static_cast<double>(coord.cz) * static_cast<double>(m_chunkWorldSize);

    const int64_t rx = floorDiv(coord.cx, 4);
    const int64_t rz = floorDiv(coord.cz, 4);
    const MacroRegionPlan plan = getMacroRegionPlan(rx, rz);
    const double chunkCenterX = chunk.originX + static_cast<double>(m_chunkWorldSize) * 0.5;
    const double chunkCenterZ = chunk.originZ + static_cast<double>(m_chunkWorldSize) * 0.5;
    const bool inAddisMetro = (rx >= -1 && rx <= 0 && rz >= -1 && rz <= 0 &&
                               std::hypot(chunkCenterX, chunkCenterZ + 480.0) < 3400.0);
    chunk.regionName = inAddisMetro ? getMacroRegionPlan(0, -1).regionName : plan.regionName;

    const float density = computeUrbanDensity(coord.cx, coord.cz);
    const bool airportHere = (plan.airportCx == coord.cx && plan.airportCz == coord.cz);
    const bool isAddisHaabChunk = (coord.cz == -1 && (coord.cx == 1 || coord.cx == 2));
    chunk.hasAirport = isAddisHaabChunk || airportHere;

    chunk.zoneLabel = classifyAddisDistrict(
        chunkCenterX,
        chunkCenterZ,
        terrain
    );

    float minChunkY = std::numeric_limits<float>::max();
    float maxChunkY = -std::numeric_limits<float>::max();

    auto trackY = [&](float y) {
        minChunkY = std::min(minChunkY, y);
        maxChunkY = std::max(maxChunkY, y);
    };

    std::vector<CityStaticVertex> staticVerts;
    std::vector<uint32_t> staticIndices;

    // Helper: append painted block digits/markings on flat ground
    auto emitPavementRect = [&](float wx0, float wx1, float wz0, float wz1, float y, float partId) {
        const float cxMin = static_cast<float>(chunk.originX);
        const float cxMax = static_cast<float>(chunk.originX + m_chunkWorldSize);
        const float czMin = static_cast<float>(chunk.originZ);
        const float czMax = static_cast<float>(chunk.originZ + m_chunkWorldSize);
        const float cw0 = std::max(wx0, cxMin) - cxMin;
        const float cw1 = std::min(wx1, cxMax) - cxMin;
        const float ch0 = std::max(wz0, czMin) - czMin;
        const float ch1 = std::min(wz1, czMax) - czMin;
        if (cw1 <= cw0 + 0.02f || ch1 <= ch0 + 0.02f) return;
        const float uScale = std::max(1.0f, (cw1 - cw0) / 14.0f);
        const float vScale = std::max(1.0f, (ch1 - ch0) / 14.0f);
        buildGroundQuadFromEnds(staticVerts, staticIndices,
            {cw0, y, ch0}, {cw1, y, ch0}, {cw1, y, ch1}, {cw0, y, ch1},
            {0, 0}, {uScale, 0}, {uScale, vScale}, {0, vScale}, partId);
    };

    float airportPadY = m_waterLevel + 5.0f;
    float airportMinTerrainY = std::numeric_limits<float>::max();
    float airportMaxTerrainY = -std::numeric_limits<float>::max();
    if (isAddisHaabChunk) {
        // Seated directly on the strictly flat y=42.0m Addis Bole International plateau
        airportMinTerrainY = 41.8f;
        airportMaxTerrainY = 42.1f;
        airportPadY = 42.15f;
        chunk.airportPadY = airportPadY;
    } else if (airportHere) {
        for (double lx = 442.0; lx <= 696.0; lx += 28.0) {
            for (double lz = 440.0; lz <= 926.0; lz += 34.0) {
                const float th = terrain.getHeightAt(chunk.originX + lx, chunk.originZ + lz);
                airportMinTerrainY = std::min(airportMinTerrainY, th);
                airportMaxTerrainY = std::max(airportMaxTerrainY, th);
            }
        }
        // Keep runway & concrete apron flush atop the leveled regional airport plateau (never buried by hills!)
        airportPadY = std::max({ airportMaxTerrainY + 0.25f, m_waterLevel + 5.0f });
        chunk.airportPadY = airportPadY;
    }

    auto insideAirportReserve = [&](float lx, float lz) -> bool {
        return isPointInAirportReserve(coord.cx, coord.cz, lx, lz);
    };

    // ------------------------------------------------------------------------
    // 1A. Build Bole International Airport (HAAB) across chunks (1,-1) & (2,-1)
    // ------------------------------------------------------------------------
    if (isAddisHaabChunk) {
        const float rwY = airportPadY + 0.10f; // 42.25 m deck
        const float mkY = rwY + 0.05f;
        const float ltY = rwY + 0.09f;

        // Main Airport Plateau Embankment Pad ([1180..2850] x [-810..-85])
        const float padX0 = (coord.cx == 1) ? 220.0f : 0.0f;
        const float padX1 = (coord.cx == 1) ? 960.0f : 930.0f;
        appendBox(staticVerts, staticIndices,
                  padX0, 39.2f, 150.0f,
                  padX1, airportPadY, 875.0f,
                  15.0f, 14.0f, false); // Crisp grass & stone airport field border
        trackY(39.0f);
        trackY(airportPadY + 75.0f);

        // Dual Parallel Grooved Asphalt Runways (East-West 07R/25L & 07L/25R)
        emitPavementRect(1210.0f, 2790.0f, -268.0f, -212.0f, rwY, 16.0f); // Main Runway 07R/25L (1,580 m x 56 m)
        emitPavementRect(1310.0f, 2690.0f, -162.0f, -118.0f, rwY, 16.0f); // Secondary Runway 07L/25R (1,380 m x 44 m)

        // Parallel High-Speed Taxiway Alpha & Bravo + Cross-Exits + Huge Apron Concrete Slabs
        emitPavementRect(1210.0f, 2790.0f, -352.0f, -326.0f, rwY, 16.0f); // Parallel Taxiway Alpha
        for (float cxConn : { 1340.0f, 1545.0f, 1810.0f, 2090.0f, 2390.0f, 2740.0f }) {
            emitPavementRect(cxConn - 12.0f, cxConn + 12.0f, -364.0f, -158.0f, rwY - 0.01f, 16.0f);
            // Yellow double runway holding bars before 07R/25L
            emitPavementRect(cxConn - 11.0f, cxConn + 11.0f, -278.0f, -276.8f, mkY, 11.0f);
            emitPavementRect(cxConn - 11.0f, cxConn + 11.0f, -275.2f, -274.2f, mkY, 11.0f);
        }
        // Main Terminal Concrete Apron Deck & Cargo Ramp (gType=25 slab bays)
        emitPavementRect(1300.0f, 2770.0f, -650.0f, -360.0f, rwY - 0.01f, 25.0f);
        // Terminal Curbside Access Road Loop & Passenger Parking Lots (-775..-712) cleanly inside plateau
        emitPavementRect(1180.0f, 2480.0f, -775.0f, -714.0f, rwY - 0.02f, 22.0f);
        emitPavementRect(1180.0f, 1340.0f, -720.0f, -545.0f, rwY - 0.02f, 10.0f); // Seamless entry from Overpass loop!

        // Continuous Yellow Taxiway Centerlines, Apron Gate Lead-In Markings, Stand 4B & Airside Service Lanes
        emitPavementRect(1224.0f, 2776.0f, -339.6f, -338.4f, mkY, 11.0f);
        // Painted East-West Airside GSE Service Corridors along T1 & T2 Apron Frontage (-515 and -392)
        for (float laneZ : { -515.0f, -392.0f }) {
            emitPavementRect(1310.0f, 2760.0f, laneZ - 4.4f, laneZ - 4.1f, mkY, 12.0f);
            emitPavementRect(1310.0f, 2760.0f, laneZ + 4.1f, laneZ + 4.4f, mkY, 12.0f);
            for (float dx = 1320.0f; dx <= 2740.0f; dx += 18.0f) {
                emitPavementRect(dx, dx + 8.0f, laneZ - 0.25f, laneZ + 0.25f, mkY, 12.0f);
            }
        }
        // Player Cold-Start Apron Stand 4B around (1800, -450): lead-in, nose-gear T-bar & safety box
        emitPavementRect(1799.45f, 1800.55f, -476.0f, -340.0f, mkY, 11.0f);
        emitPavementRect(1793.5f, 1806.5f, -456.8f, -455.7f, mkY, 11.0f);
        emitPavementRect(1781.0f, 1819.0f, -478.0f, -477.1f, mkY, 11.0f);
        emitPavementRect(1781.0f, 1781.9f, -478.0f, -424.0f, mkY, 11.0f);
        emitPavementRect(1818.1f, 1819.0f, -478.0f, -424.0f, mkY, 11.0f);

        for (float gateX : { 1370.0f, 1435.0f, 1520.0f, 1585.0f, 1650.0f, 1715.0f,
                             1975.0f, 2040.0f, 2115.0f, 2190.0f, 2265.0f, 2365.0f, 2435.0f,
                             2560.0f, 2670.0f }) {
            emitPavementRect(gateX - 0.55f, gateX + 0.55f, -622.0f, -340.0f, mkY, 11.0f);
            emitPavementRect(gateX - 5.5f, gateX + 5.5f, -606.0f, -605.0f, mkY, 11.0f); // Nose gear stop bar
            // Apron stand boundary box & GSE staging rectangle
            emitPavementRect(gateX - 18.0f, gateX - 17.4f, -622.0f, -568.0f, mkY, 11.0f);
            emitPavementRect(gateX + 17.4f, gateX + 18.0f, -622.0f, -568.0f, mkY, 11.0f);
            emitPavementRect(gateX + 10.0f, gateX + 16.5f, -588.0f, -587.4f, mkY, 12.0f);
        }

        // Main Runway 07R/25L Markings: Side Edge Stripes, Centerline Dashes, Threshold Piano Keys, Aimpoints & Numbers
        emitPavementRect(1214.0f, 2786.0f, -266.2f, -265.2f, mkY, 12.0f);
        emitPavementRect(1214.0f, 2786.0f, -214.8f, -213.8f, mkY, 12.0f);
        for (float mx = 1320.0f; mx <= 2655.0f; mx += 44.0f) {
            emitPavementRect(mx, mx + 24.0f, -240.6f, -239.4f, mkY, 12.0f);
        }
        // Secondary Runway 07L/25R Side Edges & Centerline Dashes
        emitPavementRect(1314.0f, 2686.0f, -160.2f, -159.4f, mkY, 12.0f);
        emitPavementRect(1314.0f, 2686.0f, -120.6f, -119.8f, mkY, 12.0f);
        for (float mx = 1405.0f; mx <= 2575.0f; mx += 44.0f) {
            emitPavementRect(mx, mx + 24.0f, -140.5f, -139.5f, mkY, 12.0f);
        }
        // Threshold Piano Keys on Both Runways (East & West ends)
        for (float rzOff = -262.0f; rzOff <= -218.0f; rzOff += 5.4f) {
            emitPavementRect(1218.0f, 1252.0f, rzOff, rzOff + 2.8f, mkY, 12.0f);
            emitPavementRect(2748.0f, 2782.0f, rzOff, rzOff + 2.8f, mkY, 12.0f);
        }
        for (float rzOff = -157.0f; rzOff <= -123.0f; rzOff += 5.4f) {
            emitPavementRect(1318.0f, 1346.0f, rzOff, rzOff + 2.6f, mkY, 12.0f);
            emitPavementRect(2654.0f, 2682.0f, rzOff, rzOff + 2.6f, mkY, 12.0f);
        }
        // Aimpoint Fixed-Distance Bars (300 m from ends) & Touchdown Zones
        for (float td : { -253.0f, -227.0f }) {
            emitPavementRect(1485.0f, 1530.0f, td - 3.2f, td + 3.2f, mkY, 12.0f);
            emitPavementRect(2470.0f, 2515.0f, td - 3.2f, td + 3.2f, mkY, 12.0f);
            for (float tzOff : { 1390.0f, 1440.0f, 2560.0f, 2610.0f }) {
                emitPavementRect(tzOff, tzOff + 18.0f, td - 1.6f, td + 1.6f, mkY, 12.0f);
            }
        }
        // Crisp ICAO Runway Designator Numerals & Letters ("07 R" / "25 L" on Main, "07 L" / "25 R" on Secondary)
        auto paintRunwayDigitEast = [&](float x0, float x1, float z0, float z1, int d) {
            const float st = 2.4f;
            if (d == 0) {
                emitPavementRect(x0, x0 + st, z0, z1, mkY, 12.0f);
                emitPavementRect(x1 - st, x1, z0, z1, mkY, 12.0f);
                emitPavementRect(x0, x1, z0, z0 + st, mkY, 12.0f);
                emitPavementRect(x0, x1, z1 - st, z1, mkY, 12.0f);
            } else if (d == 7) {
                emitPavementRect(x1 - st, x1, z0, z1, mkY, 12.0f);
                emitPavementRect(x0, x1, z1 - st, z1, mkY, 12.0f);
            } else if (d == 'R') {
                const float xm = (x0 + x1) * 0.5f;
                emitPavementRect(x0, x1, z0, z0 + st, mkY, 12.0f);         // Left vertical spine
                emitPavementRect(x1 - st, x1, z0, z1, mkY, 12.0f);         // Top horizontal
                emitPavementRect(xm - st * 0.5f, xm + st * 0.5f, z0, z1, mkY, 12.0f); // Middle bar
                emitPavementRect(xm, x1, z1 - st, z1, mkY, 12.0f);         // Right bowl
                emitPavementRect(x0, xm, z1 - st * 1.4f, z1, mkY, 12.0f);  // Right lower leg
            } else if (d == 'L') {
                emitPavementRect(x0, x1, z0, z0 + st, mkY, 12.0f);
                emitPavementRect(x0, x0 + st, z0, z1, mkY, 12.0f);
            }
        };
        auto paintRunwayDigitWest = [&](float x0, float x1, float z0, float z1, int d) {
            const float st = 2.4f;
            const float xm = (x0 + x1) * 0.5f;
            if (d == 2) {
                emitPavementRect(x0, x0 + st, z0, z1, mkY, 12.0f);         // Top bar (-X side)
                emitPavementRect(xm - st * 0.5f, xm + st * 0.5f, z0, z1, mkY, 12.0f); // Mid bar
                emitPavementRect(x1 - st, x1, z0, z1, mkY, 12.0f);         // Bottom bar
                emitPavementRect(x0, xm, z0, z0 + st, mkY, 12.0f);         // Upper right leg (-Z for West facing)
                emitPavementRect(xm, x1, z1 - st, z1, mkY, 12.0f);         // Lower left leg (+Z for West facing)
            } else if (d == 5) {
                emitPavementRect(x0, x0 + st, z0, z1, mkY, 12.0f);
                emitPavementRect(xm - st * 0.5f, xm + st * 0.5f, z0, z1, mkY, 12.0f);
                emitPavementRect(x1 - st, x1, z0, z1, mkY, 12.0f);
                emitPavementRect(x0, xm, z1 - st, z1, mkY, 12.0f);         // Upper left
                emitPavementRect(xm, x1, z0, z0 + st, mkY, 12.0f);         // Lower right
            } else if (d == 'L') {
                emitPavementRect(x0, x1, z1 - st, z1, mkY, 12.0f);         // Left vertical spine (+Z)
                emitPavementRect(x1 - st, x1, z0, z1, mkY, 12.0f);         // Bottom foot
            } else if (d == 'R') {
                emitPavementRect(x0, x1, z1 - st, z1, mkY, 12.0f);         // Left vertical spine (+Z)
                emitPavementRect(x0, x0 + st, z0, z1, mkY, 12.0f);         // Top bar
                emitPavementRect(xm - st * 0.5f, xm + st * 0.5f, z0, z1, mkY, 12.0f);
                emitPavementRect(x0, xm, z0, z0 + st, mkY, 12.0f);         // Upper right bowl
                emitPavementRect(xm, x1, z0, z0 + st * 1.4f, mkY, 12.0f);  // Lower right leg
            }
        };
        // Main 07R / 25L numerals + R/L suffix
        paintRunwayDigitEast(1257.0f, 1271.0f, -245.5f, -234.5f, 'R');
        paintRunwayDigitEast(1277.0f, 1301.0f, -254.0f, -243.0f, 0);
        paintRunwayDigitEast(1277.0f, 1301.0f, -237.0f, -226.0f, 7);
        paintRunwayDigitWest(2699.0f, 2723.0f, -237.0f, -226.0f, 2);
        paintRunwayDigitWest(2699.0f, 2723.0f, -254.0f, -243.0f, 5);
        paintRunwayDigitWest(2729.0f, 2743.0f, -245.5f, -234.5f, 'L');
        // Secondary 07L / 25R numerals + L/R suffix
        paintRunwayDigitEast(1351.0f, 1363.0f, -144.5f, -135.5f, 'L');
        paintRunwayDigitEast(1368.0f, 1388.0f, -151.0f, -142.0f, 0);
        paintRunwayDigitEast(1368.0f, 1388.0f, -138.0f, -129.0f, 7);
        paintRunwayDigitWest(2612.0f, 2632.0f, -138.0f, -129.0f, 2);
        paintRunwayDigitWest(2612.0f, 2632.0f, -151.0f, -142.0f, 5);
        paintRunwayDigitWest(2637.0f, 2649.0f, -144.5f, -135.5f, 'R');

        // Helper for elevated 3D static HAAB fixtures cleanly partitioned across chunk (1,-1) / (2,-1) seam
        const float chX0 = static_cast<float>(chunk.originX);
        const float chX1 = chX0 + m_chunkWorldSize;
        const float chZ0 = static_cast<float>(chunk.originZ);
        auto inThisChunkX = [&](float wx) -> bool { return wx >= chX0 && wx < chX1; };
        auto appendLocalStaticBox = [&](float wx0, float wy0, float wz0, float wx1, float wy1, float wz1, float partId) {
            appendBox(staticVerts, staticIndices,
                      wx0 - chX0, wy0, wz0 - chZ0,
                      wx1 - chX0, wy1, wz1 - chZ0,
                      partId, partId, true);
        };
        // 4-Box PAPI Glidepath Unit (gType=27 lens facing approaching aircraft at 3.0 deg glideslope)
        auto emitPapiBank = [&](float wx, float innerZ, float zOutStep, bool faceWest) {
            if (!inThisChunkX(wx)) return;
            const float threshDeg[4] = { 3.50f, 3.17f, 2.83f, 2.50f };
            for (int b = 0; b < 4; ++b) {
                const float bz = innerZ + zOutStep * static_cast<float>(b);
                appendLocalStaticBox(wx - 0.65f, rwY, bz - 0.85f, wx + 0.65f, rwY + 0.95f, bz + 0.85f, 15.0f);
                const float lensX = (faceWest ? wx - 0.67f : wx + 0.67f) - chX0;
                const float zA = (bz - 0.72f) - chZ0;
                const float zB = (bz + 0.72f) - chZ0;
                const float yA = rwY + 0.22f;
                const float yB = rwY + 0.86f;
                const float th = threshDeg[b];
                if (faceWest) {
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {lensX, yA, zB}, {lensX, yA, zA}, {lensX, yB, zA}, {lensX, yB, zB},
                        {1.0f, th}, {1.0f, th}, {1.0f, th}, {1.0f, th}, 27.0f);
                } else {
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {lensX, yA, zA}, {lensX, yA, zB}, {lensX, yB, zB}, {lensX, yB, zA},
                        {-1.0f, th}, {-1.0f, th}, {-1.0f, th}, {-1.0f, th}, 27.0f);
                }
            }
        };
        emitPapiBank(1506.0f, -273.0f, -3.2f, true);   // RWY 07R PAPI-L (left side flying East +X)
        emitPapiBank(2492.0f, -206.0f,  3.2f, false);  // RWY 25L PAPI-L (left side flying West -X)
        emitPapiBank(1586.0f, -168.0f, -3.2f, true);   // RWY 07L PAPI-L
        emitPapiBank(2414.0f, -112.0f,  3.2f, false);  // RWY 25R PAPI-L

        // Illuminated Mandatory Runway Hold Signs & Taxiway Alpha Signs beside Cross-Exits (gType=28)
        for (float cxConn : { 1340.0f, 1545.0f, 1810.0f, 2090.0f, 2390.0f, 2740.0f }) {
            const float sx = cxConn - 15.5f;
            if (inThisChunkX(sx)) {
                appendLocalStaticBox(sx - 2.6f, rwY, -280.6f, sx + 2.6f, rwY + 1.05f, -279.9f, 15.0f);
                const float lz = -279.85f - chZ0;
                const float xA = (sx - 2.4f) - chX0;
                const float xB = (sx + 2.4f) - chX0;
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    {xA, rwY + 0.25f, lz}, {xB, rwY + 0.25f, lz}, {xB, rwY + 0.98f, lz}, {xA, rwY + 0.98f, lz},
                    {0.05f, 0.0f}, {0.45f, 0.0f}, {0.45f, 1.0f}, {0.05f, 1.0f}, 28.0f); // Red Hold Sign
                // Yellow Taxiway Guide Sign on Taxiway Alpha junction
                appendLocalStaticBox(sx - 2.2f, rwY, -356.2f, sx + 2.2f, rwY + 0.98f, -355.5f, 15.0f);
                const float az = -355.45f - chZ0;
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    {xA + 0.3f, rwY + 0.22f, az}, {xB - 0.3f, rwY + 0.22f, az}, {xB - 0.3f, rwY + 0.92f, az}, {xA + 0.3f, rwY + 0.92f, az},
                    {0.55f, 0.0f}, {0.95f, 0.0f}, {0.95f, 1.0f}, {0.55f, 1.0f}, 28.0f); // Yellow TWY Sign
            }
        }

        // Runway Edge Lights + Elevated 3D Taxiway Blue Light Bollards + ALS Approach Crossbars
        for (float lxRun = 1220.0f; lxRun <= 2780.0f; lxRun += 36.0f) {
            emitPavementRect(lxRun, lxRun + 2.8f, -267.8f, -265.8f, ltY, 17.0f);
            emitPavementRect(lxRun, lxRun + 2.8f, -214.2f, -212.2f, ltY, 17.0f);
            if (inThisChunkX(lxRun + 1.4f)) {
                appendLocalStaticBox(lxRun + 1.0f, rwY, -353.3f, lxRun + 1.8f, rwY + 0.32f, -352.5f, 29.0f);
                appendLocalStaticBox(lxRun + 1.0f, rwY, -325.5f, lxRun + 1.8f, rwY + 0.32f, -324.7f, 29.0f);
            }
        }
        for (float lxRun = 1320.0f; lxRun <= 2680.0f; lxRun += 40.0f) {
            emitPavementRect(lxRun, lxRun + 2.5f, -161.8f, -160.2f, ltY, 17.0f);
            emitPavementRect(lxRun, lxRun + 2.5f, -119.8f, -118.2f, ltY, 17.0f);
        }
        // Threshold Green Runway End Lights (07R & 07L)
        emitPavementRect(1214.0f, 1217.5f, -265.0f, -215.0f, ltY + 0.04f, 20.0f);
        emitPavementRect(2782.5f, 2786.0f, -265.0f, -215.0f, ltY + 0.04f, 20.0f);
        // Extended Approach Lighting System (West ALS x=1040..1208 & East ALS x=2792..2875)
        for (float ax = 1045.0f; ax <= 1205.0f; ax += 26.0f) {
            emitPavementRect(ax, ax + 3.2f, -241.5f, -238.5f, ltY + 0.15f, 26.0f); // Sequential strobe
            emitPavementRect(ax + 1.0f, ax + 2.2f, -250.0f, -230.0f, ltY + 0.08f, 17.0f); // Approach bar
        }
        for (float ax = 2795.0f; ax <= 2875.0f; ax += 26.0f) {
            emitPavementRect(ax, ax + 3.2f, -241.5f, -238.5f, ltY + 0.15f, 26.0f);
            emitPavementRect(ax + 1.0f, ax + 2.2f, -250.0f, -230.0f, ltY + 0.08f, 17.0f);
        }

        // Helper: Place world-coordinate HAAB airport building/aircraft only if primary center sits inside this chunk!
        auto placeHaabInstance = [&](double wx, double wz, float baseY, float w, float h, float d,
                                     float yaw, MeshId mId, float mType, const glm::vec3& col,
                                     bool addCollider, BuildingCategory cat = BuildingCategory::AirportStructure,
                                     float seedP = 0.42f, uint8_t lodTier = 2) {
            if (wx < chunk.originX || wx >= chunk.originX + static_cast<double>(m_chunkWorldSize)) {
                return;
            }
            CityInstanceRecord rec;
            rec.worldX = wx;
            rec.baseY = baseY;
            rec.worldZ = wz;
            rec.yawRad = yaw;
            rec.scale = glm::vec3(w, h, d);
            rec.matType = mType;
            rec.colorTint = col;
            rec.seedPhase = seedP;
            rec.meshId = static_cast<uint8_t>(mId);
            rec.minLodTier = lodTier;
            chunk.instances.push_back(rec);

            if (addCollider) {
                BuildingCollider bc;
                bc.centerX = wx;
                bc.centerZ = wz;
                bc.minY = baseY;
                bc.maxY = baseY + h;
                bc.halfWidth = w * 0.5f;
                bc.halfDepth = d * 0.5f;
                bc.cosYaw = std::cos(yaw);
                bc.sinYaw = std::sin(yaw);
                bc.category = cat;
                chunk.colliders.push_back(bc);
            }
        };

        // Terminal 1 Hall (in 1,-1) & Modern Glass International Terminal 2 Complex + Rotunda (in 2,-1)
        placeHaabInstance(1620.0, -678.0, airportPadY - 1.0f, 240.0f, 18.0f, 52.0f, 0.0f,
                          MESH_CIVIC_PALACE, 1.0f, {0.74f, 0.78f, 0.82f}, true);
        placeHaabInstance(1620.0, -648.0, airportPadY - 1.0f, 180.0f, 14.0f, 22.0f, 0.0f,
                          MESH_BOX, 10.0f, {0.52f, 0.68f, 0.78f}, true);
        placeHaabInstance(2150.0, -682.0, airportPadY - 1.0f, 290.0f, 21.0f, 56.0f, 0.0f,
                          MESH_CIVIC_PALACE, 0.0f, {0.62f, 0.72f, 0.82f}, true);
        placeHaabInstance(2150.0, -682.0, airportPadY - 1.0f, 56.0f, 28.0f, 56.0f, 0.0f,
                          MESH_DOME_HALL, 11.0f, {0.72f, 0.76f, 0.80f}, true);
        placeHaabInstance(2150.0, -646.0, airportPadY - 1.0f, 230.0f, 15.0f, 20.0f, 0.0f,
                          MESH_BOX, 10.0f, {0.48f, 0.66f, 0.78f}, true);

        // Panoramic Airport ATC Control Tower (68 m tall at 1835, -675 overlooking runways & gates)
        placeHaabInstance(1835.0, -675.0, airportPadY - 1.0f, 18.0f, 68.0f, 18.0f, 0.0f,
                          MESH_ATC_TOWER, 19.0f, {0.76f, 0.75f, 0.70f}, true, BuildingCategory::AirportStructure, 0.1f, 2);
        // Airport Primary/Secondary Radar Station & Weather Radome beside ATC complex
        placeHaabInstance(1902.0, -686.0, airportPadY - 1.0f, 16.0f, 26.0f, 16.0f, 0.0f,
                          MESH_DOME_HALL, 11.0f, {0.90f, 0.92f, 0.94f}, true, BuildingCategory::AirportStructure, 0.2f, 1);
        placeHaabInstance(1902.0, -686.0, airportPadY + 24.0f, 4.5f, 14.0f, 4.5f, 0.0f,
                          MESH_ANTENNA, 5.0f, {0.82f, 0.22f, 0.16f}, false, BuildingCategory::AirportStructure, 0.4f, 1);
        // Terminal Architectural Canopies along T1 & T2 Concourse Curbside Frontage
        placeHaabInstance(1620.0, -642.0, airportPadY + 12.0f, 190.0f, 2.2f, 12.0f, 0.0f,
                          MESH_BOX, 10.0f, {0.78f, 0.82f, 0.86f}, false, BuildingCategory::AirportStructure, 0.2f, 1);
        placeHaabInstance(2150.0, -640.0, airportPadY + 13.0f, 240.0f, 2.5f, 14.0f, 0.0f,
                          MESH_BOX, 10.0f, {0.78f, 0.82f, 0.86f}, false, BuildingCategory::AirportStructure, 0.3f, 1);
        // Runway Threshold Windsocks / Weather Stations on grass infield (clear of runways)
        placeHaabInstance(1390.0, -288.0, airportPadY, 1.4f, 7.5f, 1.4f, 0.0f,
                          MESH_ANTENNA, 21.0f, {0.96f, 0.42f, 0.08f}, false, BuildingCategory::AirportStructure, 0.2f, 1);
        placeHaabInstance(2610.0, -288.0, airportPadY, 1.4f, 7.5f, 1.4f, 0.0f,
                          MESH_ANTENNA, 21.0f, {0.96f, 0.42f, 0.08f}, false, BuildingCategory::AirportStructure, 0.3f, 1);

        // Heavy Cargo & Aircraft Maintenance Hangars + Fuel Storage Tanks
        for (double hx : { 2565.0, 2665.0, 2765.0 }) {
            placeHaabInstance(hx, -645.0, airportPadY - 1.0f, 68.0f, 19.5f, 52.0f, 0.0f,
                              MESH_WAREHOUSE, 4.0f, {0.58f, 0.62f, 0.66f}, true, BuildingCategory::AirportStructure, 0.5f, 1);
        }
        for (double fx : { 1265.0, 1300.0, 1335.0 }) {
            placeHaabInstance(fx, -690.0, airportPadY - 1.0f, 22.0f, 14.0f, 22.0f, 0.0f,
                              MESH_DOME_HALL, 5.0f, {0.86f, 0.86f, 0.88f}, true, BuildingCategory::AirportStructure, 0.3f, 1);
        }
        // High-Mast Airport Terminal Apron Floodlights illuminating parked aircraft & GSE at night
        for (double flx : { 1490.0, 1620.0, 1750.0, 2005.0, 2150.0, 2295.0, 2510.0, 2710.0 }) {
            placeHaabInstance(flx, -636.0, airportPadY, 1.8f, 20.0f, 1.8f, 0.0f,
                              MESH_STREETLIGHT, 7.0f, {0.36f, 0.38f, 0.42f}, false, BuildingCategory::AirportStructure, 0.4f, 1);
        }

        // 8 Articulated Passenger Jetways + 8 Parked International Widebody / Narrowbody Jets at Terminal Gates!
        struct GateStand { double x; double z; float span; float h; float len; glm::vec3 livery; bool jetway; float yaw; };
        const GateStand gateFleet[] = {
            {1520.0, -606.0, 40.0f, 12.5f, 44.0f, {0.10f, 0.52f, 0.24f}, true,  glm::pi<float>()}, // Ethiopian green/gold gate 1
            {1585.0, -603.0, 48.0f, 14.2f, 52.0f, {0.12f, 0.54f, 0.26f}, true,  glm::pi<float>()}, // Widebody gate 2
            {1650.0, -606.0, 38.0f, 12.0f, 41.0f, {0.14f, 0.34f, 0.72f}, true,  glm::pi<float>()}, // Blue star partner gate 3
            {1715.0, -603.0, 46.0f, 13.8f, 50.0f, {0.10f, 0.52f, 0.24f}, true,  glm::pi<float>()}, // Gate 4
            {2040.0, -602.0, 56.0f, 16.5f, 60.0f, {0.10f, 0.54f, 0.25f}, true,  glm::pi<float>()}, // T2 Heavy B777/A350 gate 5
            {2115.0, -602.0, 54.0f, 16.0f, 58.0f, {0.76f, 0.16f, 0.18f}, true,  glm::pi<float>()}, // T2 Red/gold gate 6
            {2190.0, -603.0, 44.0f, 13.5f, 48.0f, {0.10f, 0.52f, 0.24f}, true,  glm::pi<float>()}, // T2 Gate 7
            {2265.0, -602.0, 52.0f, 15.5f, 56.0f, {0.18f, 0.38f, 0.76f}, true,  glm::pi<float>()}, // T2 Gate 8
            // Remote hardstand Regional Jets & Heavy Freighters on Cargo Ramp
            {1370.0, -565.0, 30.0f, 10.2f, 34.0f, {0.16f, 0.52f, 0.28f}, false, glm::pi<float>() * 0.88f},
            {1435.0, -565.0, 32.0f, 10.5f, 35.0f, {0.82f, 0.62f, 0.18f}, false, glm::pi<float>() * 0.92f},
            {2365.0, -565.0, 34.0f, 11.0f, 38.0f, {0.16f, 0.52f, 0.28f}, false, -glm::pi<float>() * 0.90f},
            {2435.0, -565.0, 32.0f, 10.6f, 36.0f, {0.24f, 0.42f, 0.72f}, false, -glm::pi<float>() * 0.94f},
            {2560.0, -525.0, 58.0f, 17.0f, 64.0f, {0.14f, 0.52f, 0.26f}, false, glm::pi<float>()},        // Cargo Freighter 1
            {2670.0, -525.0, 58.0f, 17.0f, 64.0f, {0.72f, 0.74f, 0.78f}, false, glm::pi<float>()}         // Cargo Freighter 2
        };
        int standIdx = 0;
        for (const GateStand& gs : gateFleet) {
            if (gs.jetway) {
                placeHaabInstance(gs.x - 4.0, -636.0, airportPadY + 0.05f, 4.6f, 7.6f, 24.0f, 0.0f,
                                  MESH_JETWAY, 19.0f, {0.72f, 0.76f, 0.80f}, false, BuildingCategory::AirportStructure, 0.2f, 1);
            }
            placeHaabInstance(gs.x, gs.z, rwY - 0.02f, gs.span, gs.h, gs.len, gs.yaw,
                              MESH_AIRCRAFT_JET, 18.0f, gs.livery, true, BuildingCategory::ParkedAircraft,
                              static_cast<float>(standIdx) * 0.13f, 2);

            // Ground Support Vehicles parked beside every stand (Fuel tanker, catering, baggage truck / airport bus)
            const glm::vec3 gseCols[4] = {
                {0.92f, 0.72f, 0.14f}, {0.90f, 0.92f, 0.94f}, {0.18f, 0.46f, 0.78f}, {0.76f, 0.22f, 0.18f}
            };
            placeHaabInstance(gs.x + 14.0, gs.z + 12.0, rwY, 2.7f, 3.2f, 7.2f, (standIdx % 2 == 0) ? 0.35f : -2.6f,
                              MESH_GSE_TRUCK, 20.0f, gseCols[standIdx % 4], false, BuildingCategory::AirportStructure,
                              static_cast<float>(standIdx) * 0.21f, 0);
            if ((standIdx % 2) == 0) {
                placeHaabInstance(gs.x - 13.0, gs.z + 18.0, rwY, 2.8f, 3.3f, 10.2f, glm::half_pi<float>(),
                                  MESH_BUS, 9.0f, {0.16f, 0.44f, 0.78f}, false, BuildingCategory::AirportStructure,
                                  static_cast<float>(standIdx) * 0.19f, 0);
            }
            ++standIdx;
        }

        // Terminal Curbside Passenger Taxis & Parked Cars along Entrance Parking Plaza (-760..-726)
        for (double px = 1480.0; px <= 2380.0; px += 12.0) {
            if (std::abs(px - 1835.0) < 40.0) continue; // Keep tower driveway open
            placeHaabInstance(px, -748.0, rwY, 2.1f, 1.55f, 4.6f, (static_cast<int>(px) % 24 == 0) ? 0.0f : glm::pi<float>(),
                              MESH_CAR, 8.0f, (static_cast<int>(px) % 36 == 0) ? glm::vec3(0.18f, 0.45f, 0.82f) : glm::vec3(0.84f, 0.86f, 0.88f),
                              false, BuildingCategory::AirportStructure, 0.4f, 0);
        }

        // Active Moving HAAB Airside GSE Fleet patrolling T1 & T2 apron service corridors (-515 and -392)
        // Kept clear of Cold-Start Stand 4B lead-in (x=1760..1845) & yields to nearby aircraft like real ramp marshals!
        struct AirsideGseInit { float localCrossZ; float minX; float maxX; float startX; float speed; bool dir; bool bus; glm::vec3 col; };
        const AirsideGseInit airsideFleet[] = {
            { 445.0f, 1340.0f, 1745.0f, 1460.0f, 7.2f, true,  false, {0.92f, 0.72f, 0.14f} },
            { 445.0f, 1340.0f, 1745.0f, 1690.0f, 6.4f, false, true,  {0.16f, 0.44f, 0.78f} },
            { 568.0f, 1340.0f, 1745.0f, 1580.0f, 8.0f, true,  false, {0.90f, 0.92f, 0.94f} },
            { 445.0f, 1950.0f, 2720.0f, 2120.0f, 7.4f, true,  false, {0.92f, 0.72f, 0.14f} },
            { 445.0f, 1950.0f, 2720.0f, 2520.0f, 6.8f, false, true,  {0.16f, 0.44f, 0.78f} },
            { 568.0f, 1950.0f, 2720.0f, 2320.0f, 7.6f, false, false, {0.76f, 0.22f, 0.18f} }
        };
        for (size_t gi = 0; gi < sizeof(airsideFleet) / sizeof(airsideFleet[0]); ++gi) {
            const AirsideGseInit& g = airsideFleet[gi];
            if (g.startX < static_cast<float>(chunk.originX) || g.startX >= static_cast<float>(chunk.originX) + m_chunkWorldSize) {
                continue;
            }
            CityVehicleAgent gse;
            gse.segmentIdx = -2; // Dedicated HAAB Airside Service Corridor mode
            gse.minAlong = std::max(25.0f, g.minX - static_cast<float>(chunk.originX));
            gse.maxAlong = std::min(m_chunkWorldSize - 25.0f, g.maxX - static_cast<float>(chunk.originX));
            gse.wrapsChunk = false;
            gse.gridLineIndex = 0;
            gse.alongZ = false;
            gse.posAlongChunk = g.startX - static_cast<float>(chunk.originX);
            gse.currentY = rwY + 0.04f;
            gse.speedMps = g.speed;
            gse.laneOffset = g.localCrossZ; // Chunk-local Z center (455 -> -505, 568 -> -392)
            gse.positiveDir = g.dir;
            gse.isBus = g.bus;
            gse.isTruck = !g.bus;
            gse.bodyColor = g.col;
            gse.seedPhase = 0.11f * static_cast<float>(gi + 1);
            chunk.vehicles.push_back(gse);
        }
    } else if (airportHere) {
        // Regional Satellite Airport (other 4x4 macro regions beyond Addis basin)
        const float padBaseY = airportMinTerrainY - 4.0f;
        appendBox(staticVerts, staticIndices,
                  446.0f, padBaseY, 444.0f,
                  692.0f, airportPadY, 922.0f,
                  15.0f, 15.0f, false);
        trackY(padBaseY);
        trackY(airportPadY + 60.0f);

        const float rwY = airportPadY + 0.08f;
        buildGroundQuadFromEnds(staticVerts, staticIndices,
            {477.0f, rwY, 458.0f}, {523.0f, rwY, 458.0f},
            {523.0f, rwY, 906.0f}, {477.0f, rwY, 906.0f},
            {0, 0}, {4, 0}, {4, 48}, {0, 48}, 16.0f);
        buildGroundQuadFromEnds(staticVerts, staticIndices,
            {554.0f, rwY, 470.0f}, {572.0f, rwY, 470.0f},
            {572.0f, rwY, 892.0f}, {554.0f, rwY, 892.0f},
            {0, 0}, {1, 0}, {1, 36}, {0, 36}, 16.0f);
        for (float czPos : {484.0f, 682.0f, 876.0f}) {
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {521.0f, rwY, czPos - 9.0f}, {618.0f, rwY, czPos - 9.0f},
                {618.0f, rwY, czPos + 9.0f}, {521.0f, rwY, czPos + 9.0f},
                {0, 0}, {4, 0}, {4, 1}, {0, 1}, 16.0f);
        }
        buildGroundQuadFromEnds(staticVerts, staticIndices,
            {594.0f, rwY - 0.02f, 516.0f}, {682.0f, rwY - 0.02f, 516.0f},
            {682.0f, rwY - 0.02f, 848.0f}, {594.0f, rwY - 0.02f, 848.0f},
            {0, 0}, {4, 0}, {4, 18}, {0, 18}, 25.0f);

        const float mkY = rwY + 0.05f;
        for (float mz = 486.0f; mz <= 874.0f; mz += 22.0f) {
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {499.2f, mkY, mz}, {500.8f, mkY, mz},
                {500.8f, mkY, mz + 11.0f}, {499.2f, mkY, mz + 11.0f},
                {0, 0}, {1, 0}, {1, 1}, {0, 1}, 12.0f);
        }
        for (float px = 482.0f; px <= 516.0f; px += 5.5f) {
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {px, mkY, 464.0f}, {px + 3.0f, mkY, 464.0f},
                {px + 3.0f, mkY, 480.0f}, {px, mkY, 480.0f},
                {0, 0}, {1, 0}, {1, 1}, {0, 1}, 12.0f);
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {px, mkY, 884.0f}, {px + 3.0f, mkY, 884.0f},
                {px + 3.0f, mkY, 900.0f}, {px, mkY, 900.0f},
                {0, 0}, {1, 0}, {1, 1}, {0, 1}, 12.0f);
        }
        for (float lz = 466.0f; lz <= 898.0f; lz += 28.0f) {
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {477.8f, mkY + 0.04f, lz}, {479.2f, mkY + 0.04f, lz},
                {479.2f, mkY + 0.04f, lz + 2.2f}, {477.8f, mkY + 0.04f, lz + 2.2f},
                {0, 0}, {1, 0}, {1, 1}, {0, 1}, 17.0f);
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {520.8f, mkY + 0.04f, lz}, {522.2f, mkY + 0.04f, lz},
                {522.2f, mkY + 0.04f, lz + 2.2f}, {520.8f, mkY + 0.04f, lz + 2.2f},
                {0, 0}, {1, 0}, {1, 1}, {0, 1}, 17.0f);
        }

        auto addRegStruct = [&](float lx, float lz, float w, float h, float d,
                                MeshId mId, float mType, const glm::vec3& col, float yaw = 0.0f) {
            const double wx = chunk.originX + lx;
            const double wz = chunk.originZ + lz;
            CityInstanceRecord rec;
            rec.worldX = wx;
            rec.baseY = airportPadY - 1.0f;
            rec.worldZ = wz;
            rec.yawRad = yaw;
            rec.scale = glm::vec3(w, h + 1.0f, d);
            rec.matType = mType;
            rec.colorTint = col;
            rec.seedPhase = 0.42f;
            rec.meshId = static_cast<uint8_t>(mId);
            rec.minLodTier = 2;
            chunk.instances.push_back(rec);

            BuildingCollider bc;
            bc.centerX = wx;
            bc.centerZ = wz;
            bc.minY = airportPadY - 1.0f;
            bc.maxY = airportPadY + h;
            bc.halfWidth = w * 0.5f;
            bc.halfDepth = d * 0.5f;
            bc.cosYaw = std::cos(yaw);
            bc.sinYaw = std::sin(yaw);
            bc.category = BuildingCategory::AirportStructure;
            chunk.colliders.push_back(bc);
        };

        addRegStruct(648.0f, 682.0f, 34.0f, 18.0f, 96.0f, MESH_CIVIC_PALACE, 0.0f, {0.64f, 0.72f, 0.78f});
        addRegStruct(644.0f, 524.0f, 38.0f, 15.0f, 44.0f, MESH_WAREHOUSE, 4.0f, {0.58f, 0.62f, 0.68f});
        addRegStruct(636.0f, 608.0f, 16.0f, 52.0f, 16.0f, MESH_ATC_TOWER, 19.0f, {0.74f, 0.70f, 0.62f});
        addRegStruct(612.0f, 646.0f, 34.0f, 10.5f, 38.0f, MESH_AIRCRAFT_JET, 18.0f, {0.10f, 0.52f, 0.24f}, glm::half_pi<float>());
        addRegStruct(612.0f, 718.0f, 34.0f, 10.5f, 38.0f, MESH_AIRCRAFT_JET, 18.0f, {0.18f, 0.36f, 0.74f}, glm::half_pi<float>());
        // Mark the two parked regional aircraft cleanly as ParkedAircraft colliders
        const size_t nCols = chunk.colliders.size();
        if (nCols >= 2) {
            chunk.colliders[nCols - 2].category = BuildingCategory::ParkedAircraft;
            chunk.colliders[nCols - 1].category = BuildingCategory::ParkedAircraft;
        }
    }

    // ------------------------------------------------------------------------
    // 1B. Entoto Cascade Waterfall & Animated Mountain Stream Gorge (chunk -1, -2)
    // ------------------------------------------------------------------------
    if (coord.cx == -1 && coord.cz == -2) {
        float lz = 40.0f;
        while (lz <= 820.0f) {
            const float stepZ = (lz >= 280.0f && lz <= 540.0f) ? 6.0f : 16.0f;
            const float lzNext = lz + stepZ;
            const double wzA = chunk.originZ + lz;
            const double wzB = chunk.originZ + lzNext;
            const double streamXA = -820.0 + 75.0 * std::sin((wzA + 1500.0) * 0.0042);
            const double streamXB = -820.0 + 75.0 * std::sin((wzB + 1500.0) * 0.0042);
            const float lxA = static_cast<float>(streamXA - chunk.originX);
            const float lxB = static_cast<float>(streamXB - chunk.originX);
            if (lxA >= 30.0f && lxA <= 930.0f && lxB >= 30.0f && lxB <= 930.0f) {
                const bool isPoolA = (std::abs(wzA + 1445.0) < 38.0);
                const bool isPoolB = (std::abs(wzB + 1445.0) < 38.0);
                const bool isFallA = (wzA > -1560.0 && wzA < -1465.0);
                const bool isFallB = (wzB > -1560.0 && wzB < -1465.0);
                const float halfW_A = isPoolA ? 14.0f : (isFallA ? 8.5f : 5.2f);
                const float halfW_B = isPoolB ? 14.0f : (isFallB ? 8.5f : 5.2f);

                const float gCA = terrain.getHeightAt(streamXA, wzA);
                const float gLA = terrain.getHeightAt(streamXA - halfW_A, wzA);
                const float gRA = terrain.getHeightAt(streamXA + halfW_A, wzA);
                const float gCB = terrain.getHeightAt(streamXB, wzB);
                const float gLB = terrain.getHeightAt(streamXB - halfW_B, wzB);
                const float gRB = terrain.getHeightAt(streamXB + halfW_B, wzB);
                const float padA = isPoolA ? 0.45f : (isFallA ? 0.35f : 0.16f);
                const float padB = isPoolB ? 0.45f : (isFallB ? 0.35f : 0.16f);
                const float hC_A = std::min({ gCA + padA, gLA + 0.06f, gRA + 0.06f });
                const float hC_B = std::min({ gCB + padB, gLB + 0.06f, gRB + 0.06f });
                trackY(hC_A);
                trackY(hC_B);

                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    {lxA - halfW_A, hC_A, lz},
                    {lxA + halfW_A, hC_A, lz},
                    {lxB + halfW_B, hC_B, lzNext},
                    {lxB - halfW_B, hC_B, lzNext},
                    {lxA - halfW_A, hC_A + lz}, {lxA + halfW_A, hC_A + lz},
                    {lxB + halfW_B, hC_B + lzNext}, {lxB - halfW_B, hC_B + lzNext}, 24.0f);
            }
            lz = lzNext;
        }
        // Plant rich multi-species waterfall gorge forest & bank trees naturally instead of boxy walls
        uint32_t gorgeRng = hashCoord(m_seed, -1, -2, 777u);
        for (int gt = 0; gt < 36; ++gt) {
            const float gz = 260.0f + hashToUnitFloat(gorgeRng) * 320.0f;
            const double wz = chunk.originZ + gz;
            const double sX = -820.0 + 75.0 * std::sin((wz + 1500.0) * 0.0042);
            const float side = (gt % 2 == 0) ? -1.0f : 1.0f;
            const double wx = sX + side * (22.0 + hashToUnitFloat(gorgeRng) * 38.0);
            const float ty = terrain.getHeightAt(wx, wz);
            if (ty < m_waterLevel + 2.0f) continue;
            CityInstanceRecord tree;
            tree.worldX = wx;
            tree.baseY = ty - 0.65f;
            tree.worldZ = wz;
            tree.yawRad = hashToUnitFloat(gorgeRng) * glm::two_pi<float>();
            const float sh = 9.0f + hashToUnitFloat(gorgeRng) * 8.5f;
            tree.scale = glm::vec3(sh * 0.90f, sh, sh * 0.90f);
            tree.matType = 6.0f;
            tree.colorTint = glm::mix(glm::vec3(0.14f, 0.36f, 0.16f), glm::vec3(0.24f, 0.48f, 0.24f), hashToUnitFloat(gorgeRng));
            tree.seedPhase = hashToUnitFloat(gorgeRng);
            tree.meshId = ((gt % 3) == 0) ? MESH_TREE : MESH_TREE_BROAD;
            tree.minLodTier = 1;
            chunk.instances.push_back(tree);
        }
    }

    // ------------------------------------------------------------------------
    // 2. Seamless Non-Grid Curved Road Network, Guardrails, Bridges & Flyover Interchange
    // ------------------------------------------------------------------------
    constexpr int kRoadLines = 6;
    constexpr float kLineCenters[kRoadLines] = { 80.0f, 240.0f, 400.0f, 560.0f, 720.0f, 880.0f };
    constexpr float kSidewalkWidth = 2.4f;
    static constexpr int kSegSteps = 16; // Midpoint k=8 aligns bit-for-bit on chunk borders!

    uint32_t chunkRng = hashCoord(m_seed, coord.cx, coord.cz, 55u);
    const int64_t baseGx = coord.cx * 6LL;
    const int64_t baseGz = coord.cz * 6LL;

    // Solve deterministic padded road graph ONCE per chunk so all interior edges, seams,
    // roundabouts, and dead-end peeling match standalone queries bit-for-bit at high speed.
    const LocalRoadGraph chunkRoadGraph = buildSolvedRoadGraph(
        baseGx - 10, baseGz - 10, 26, 26,
        [&](int64_t x0, int64_t z0, int64_t x1, int64_t z1) {
            return isBaseRoadCandidate(x0, z0, x1, z1, terrain);
        },
        [&](int64_t x0, int64_t z0, int64_t x1, int64_t z1) {
            return isPinnedAirportRoadEdge(x0, z0, x1, z1);
        }
    );
    auto queryChunkEdge = [&](int64_t gxa, int64_t gza, int64_t gxb, int64_t gzb) -> bool {
        return chunkRoadGraph.queryEdge(gxa, gza, gxb, gzb);
    };
    auto isRoundaboutLocal = [&](int64_t gx, int64_t gz) -> bool {
        if (gx == 6 && gz == -4) return false;
        const bool hX = isHighwayGlobalIndex(gx);
        const bool hZ = isHighwayGlobalIndex(gz);
        if (!((hX && hZ) || (hX && mod6(gz) == 4) || (hZ && mod6(gx) == 4))) return false;
        if (!queryChunkEdge(gx, gz, gx, gz - 1) ||
            !queryChunkEdge(gx, gz, gx, gz + 1) ||
            !queryChunkEdge(gx, gz, gx - 1, gz) ||
            !queryChunkEdge(gx, gz, gx + 1, gz)) {
            return false;
        }
        const glm::vec2 nOff = getGlobalNodeOffset(gx, gz, terrain);
        const double wxC = static_cast<double>(gx) * 160.0 + 80.0 + static_cast<double>(nOff.x);
        const double wzC = static_cast<double>(gz) * 160.0 + 80.0 + static_cast<double>(nOff.y);
        if (computeUrbanDensityAtWorld(wxC, wzC) <= 0.34f) return false;
        float minH = std::numeric_limits<float>::max();
        float maxH = -std::numeric_limits<float>::max();
        for (float ox : { -18.0f, 0.0f, 18.0f }) {
            for (float oz : { -18.0f, 0.0f, 18.0f }) {
                const float h = terrain.getHeightAt(wxC + ox, wzC + oz);
                minH = std::min(minH, h);
                maxH = std::max(maxH, h);
                bool br = false;
                evalRoadSurfacePointY(wxC + ox, wzC + oz, true, terrain, br);
                if (br) return false;
            }
        }
        if (minH < m_waterLevel + 1.0f || (maxH - minH) > 6.5f) return false;
        const int64_t rcx = static_cast<int64_t>(std::floor(wxC / static_cast<double>(m_chunkWorldSize)));
        const int64_t rcz = static_cast<int64_t>(std::floor(wzC / static_cast<double>(m_chunkWorldSize)));
        const float lx = static_cast<float>(wxC - static_cast<double>(rcx) * static_cast<double>(m_chunkWorldSize));
        const float lz = static_cast<float>(wzC - static_cast<double>(rcz) * static_cast<double>(m_chunkWorldSize));
        return !isPointInAirportReserve(rcx, rcz, lx, lz);
    };

    // 2A. Evaluate deterministic curved-network node positions and elevations
    CityIntersectionNodeData nodes[6][6];
    for (int iz = 0; iz < 6; ++iz) {
        for (int ix = 0; ix < 6; ++ix) {
            const int64_t gx = baseGx + ix;
            const int64_t gz = baseGz + iz;
            const glm::vec2 nOff = getGlobalNodeOffset(gx, gz, terrain);
            CityIntersectionNodeData& n = nodes[iz][ix];
            n.ix = ix;
            n.iz = iz;
            n.centerX = kLineCenters[ix] + nOff.x;
            n.centerZ = kLineCenters[iz] + nOff.y;
            n.hasN = queryChunkEdge(gx, gz, gx, gz - 1);
            n.hasS = queryChunkEdge(gx, gz, gx, gz + 1);
            n.hasW = queryChunkEdge(gx, gz, gx - 1, gz);
            n.hasE = queryChunkEdge(gx, gz, gx + 1, gz);
            // At Airport Overpass Underpass node (gx=6, gz=-4), E-W flies overhead on a separated viaduct!
            if (coord.cx == 1 && coord.cz == -1 && gx == 6 && gz == -4) {
                n.hasW = false;
                n.hasE = false;
            }
            n.isRoundabout = isRoundaboutLocal(gx, gz);
            n.halfW = n.isRoundabout ? 18.0f : (isHighwayGlobalIndex(gx) ? 10.5f : 6.0f);
            n.halfD = n.isRoundabout ? 18.0f : (isHighwayGlobalIndex(gz) ? 10.5f : 6.0f);
            computeIntersectionGridY(gx, gz, n.halfW, n.halfD, terrain, n);
            if (n.isBridge) {
                n.isRoundabout = false;
            }
        }
    }

    auto sampleNodeLatY = [](const CityIntersectionNodeData& node, bool alongZ, bool portalA, float latOffset) -> float {
        const float halfSpan = alongZ ? node.halfW : node.halfD;
        const float u = std::clamp((latOffset / std::max(halfSpan, 0.1f)) + 1.0f, 0.0f, 2.0f);
        const int i0 = std::min(1, static_cast<int>(std::floor(u)));
        const float f = u - static_cast<float>(i0);
        if (alongZ) {
            const int row = portalA ? 2 : 0;
            return node.gridY[row][i0] + f * (node.gridY[row][i0 + 1] - node.gridY[row][i0]);
        } else {
            const int col = portalA ? 2 : 0;
            return node.gridY[i0][col] + f * (node.gridY[i0 + 1][col] - node.gridY[i0][col]);
        }
    };

    auto emitRoadSegmentSpan = [&](int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB,
                                   size_t emitStartStep, size_t emitEndStep) {
        const bool alongZ = (gxA == gxB);
        // E-W Highway segments spanning gx=5..6..7 at gz=-4 in (1,-1) are replaced by the dedicated Overpass Flyover!
        if (coord.cx == 1 && coord.cz == -1 && !alongZ && gzA == -4 && (gxA == 5 || gxA == 6)) {
            return;
        }
        if (!queryChunkEdge(gxA, gzA, gxB, gzB)) {
            return;
        }
        const bool highway = alongZ ? isHighwayGlobalIndex(gxA) : isHighwayGlobalIndex(gzA);
        const float halfRoad = highway ? 10.5f : 6.0f;

        const bool roundA = isRoundaboutLocal(gxA, gzA);
        const bool roundB = isRoundaboutLocal(gxB, gzB);

        const glm::vec2 nOffA = getGlobalNodeOffset(gxA, gzA, terrain);
        const glm::vec2 nOffB = getGlobalNodeOffset(gxB, gzB, terrain);

        CityIntersectionNodeData nodeA, nodeB;
        nodeA.isRoundabout = roundA;
        nodeB.isRoundabout = roundB;
        nodeA.halfW = roundA ? 18.0f : (isHighwayGlobalIndex(gxA) ? 10.5f : 6.0f);
        nodeA.halfD = roundA ? 18.0f : (isHighwayGlobalIndex(gzA) ? 10.5f : 6.0f);
        nodeB.halfW = roundB ? 18.0f : (isHighwayGlobalIndex(gxB) ? 10.5f : 6.0f);
        nodeB.halfD = roundB ? 18.0f : (isHighwayGlobalIndex(gzB) ? 10.5f : 6.0f);
        computeIntersectionGridY(gxA, gzA, nodeA.halfW, nodeA.halfD, terrain, nodeA);
        computeIntersectionGridY(gxB, gzB, nodeB.halfW, nodeB.halfD, terrain, nodeB);

        const float portalA = alongZ ? nodeA.halfD : nodeA.halfW;
        const float portalB = alongZ ? nodeB.halfD : nodeB.halfW;

        const double nomAx = static_cast<double>(gxA) * 160.0 + 80.0;
        const double nomAz = static_cast<double>(gzA) * 160.0 + 80.0;
        const double nomBx = static_cast<double>(gxB) * 160.0 + 80.0;
        const double nomBz = static_cast<double>(gzB) * 160.0 + 80.0;

        const double startAlongWx = alongZ ? (nomAz + nOffA.y + portalA) : (nomAx + nOffA.x + portalA);
        const double endAlongWx   = alongZ ? (nomBz + nOffB.y - portalB) : (nomBx + nOffB.x - portalB);
        if (endAlongWx <= startAlongWx + 4.0) return;

        const double midWx = alongZ ? (nomAx + 0.5 * (nOffA.x + nOffB.x)) : (0.5 * (startAlongWx + endAlongWx));
        const double midWz = alongZ ? (0.5 * (startAlongWx + endAlongWx)) : (nomAz + 0.5 * (nOffA.y + nOffB.y));
        const MacroEnvZone zoneMid = classifyWorldZone(midWx, midWz, terrain);
        const float segDensity = computeUrbanDensityAtWorld(midWx, midWz);
        const bool isMtn = (zoneMid == MacroEnvZone::EntotoForest || zoneMid == MacroEnvZone::MountainWilds);
        const bool isRuralShoulder = (zoneMid == MacroEnvZone::Countryside || isMtn || segDensity < m_roadConfig.suburbanMinDensity);
        const float effectiveSidewalkW = isRuralShoulder ? 0.65f : kSidewalkWidth;

        const bool isBorderEdge = (emitStartStep > 0 || emitEndStep < static_cast<size_t>(kSegSteps));
        float curveAmp = 0.0f;
        float sCurveAmp = 0.0f;
        computeEdgeCurveParams(gxA, gzA, gxB, gzB, isBorderEdge, terrain, curveAmp, sCurveAmp);

        const double axisOrigin = alongZ ? chunk.originZ : chunk.originX;
        const float roadCenterBase = static_cast<float>(alongZ ? (nomAx - chunk.originX) : (nomAz - chunk.originZ));

        CityRoadSegmentData segRec;
        segRec.lineIdx = alongZ ? mod6(gxA) : mod6(gzA);
        segRec.alongZ = alongZ;
        segRec.highway = highway;
        segRec.dividedMedian = highway && !isRuralShoulder && (segDensity > 0.22f);
        segRec.isMountainRoad = isMtn;
        segRec.isOverpass = false;
        segRec.isPinnedConnector = isPinnedAirportRoadEdge(gxA, gzA, gxB, gzB);
        segRec.halfWidth = halfRoad;
        segRec.sidewalkWidth = effectiveSidewalkW;
        segRec.baseCross = roadCenterBase;
        segRec.offStart = isBorderEdge ? 0.0f : (alongZ ? nOffA.x : nOffA.y);
        segRec.offEnd   = isBorderEdge ? 0.0f : (alongZ ? nOffB.x : nOffB.y);
        segRec.curveAmp = curveAmp;
        segRec.sCurveAmp = sCurveAmp;
        segRec.edgeUStart = static_cast<float>(emitStartStep) / static_cast<float>(kSegSteps);
        segRec.edgeUEnd   = static_cast<float>(emitEndStep) / static_cast<float>(kSegSteps);
        segRec.startAlong = static_cast<float>(
            startAlongWx + (endAlongWx - startAlongWx) * static_cast<double>(segRec.edgeUStart) - axisOrigin
        );
        segRec.endAlong = static_cast<float>(
            startAlongWx + (endAlongWx - startAlongWx) * static_cast<double>(segRec.edgeUEnd) - axisOrigin
        );

        std::array<float, kSegSteps + 1> leftY{};
        std::array<float, kSegSteps + 1> centerY{};
        std::array<float, kSegSteps + 1> rightY{};
        std::array<float, kSegSteps + 1> minGroundY{};
        std::array<float, kSegSteps + 1> crossCenters{};
        std::array<float, kSegSteps + 1> latScales{};
        std::array<uint8_t, kSegSteps + 1> stepBridge{};

        const float outerW = halfRoad + effectiveSidewalkW;
        for (int k = 0; k <= kSegSteps; ++k) {
            const float uFull = static_cast<float>(k) / static_cast<float>(kSegSteps);
            const float localAlong = static_cast<float>(startAlongWx + (endAlongWx - startAlongWx) * static_cast<double>(uFull) - axisOrigin);

            // Evaluate full-edge centerline using global parameter uFull for consistency across curve & seam
            constexpr float kPi = glm::pi<float>();
            constexpr float kTwoPi = glm::two_pi<float>();
            const float fullSpan = static_cast<float>(endAlongWx - startAlongWx);
            const float curCross = roadCenterBase
                + segRec.offStart + (segRec.offEnd - segRec.offStart) * uFull
                + curveAmp * std::sin(kPi * uFull)
                + sCurveAmp * std::sin(kTwoPi * uFull);
            const float dCrossDu = (segRec.offEnd - segRec.offStart)
                + curveAmp * kPi * std::cos(kPi * uFull)
                + sCurveAmp * kTwoPi * std::cos(kTwoPi * uFull);
            const float deriv = dCrossDu / std::max(fullSpan, 1.0f);
            const float scaleW = (k > 0 && k < kSegSteps) ? std::min(1.42f, std::sqrt(1.0f + deriv * deriv)) : 1.0f;
            crossCenters[k] = curCross;
            latScales[k] = scaleW;

            const double wxC = chunk.originX + (alongZ ? static_cast<double>(curCross) : static_cast<double>(localAlong));
            const double wzC = chunk.originZ + (alongZ ? static_cast<double>(localAlong) : static_cast<double>(curCross));

            const float latSpan = halfRoad * scaleW;
            const double wxL = alongZ ? (wxC - static_cast<double>(latSpan)) : wxC;
            const double wzL = alongZ ? wzC : (wzC - static_cast<double>(latSpan));
            const double wxR = alongZ ? (wxC + static_cast<double>(latSpan)) : wxC;
            const double wzR = alongZ ? wzC : (wzC + static_cast<double>(latSpan));

            const float hC = terrain.getHeightAt(wxC, wzC);
            const float outerSpan = outerW * scaleW;
            const float hOuterL = alongZ
                ? terrain.getHeightAt(wxC - outerSpan, wzC)
                : terrain.getHeightAt(wxC, wzC - outerSpan);
            const float hOuterR = alongZ
                ? terrain.getHeightAt(wxC + outerSpan, wzC)
                : terrain.getHeightAt(wxC, wzC + outerSpan);

            minGroundY[k] = std::min({ hC, hOuterL, hOuterR });

            bool brC = false, brL = false, brR = false;
            float yC = evalRoadSurfacePointY(wxC, wzC, highway, terrain, brC);
            float yL = evalRoadSurfacePointY(wxL, wzL, highway, terrain, brL);
            float yR = evalRoadSurfacePointY(wxR, wzR, highway, terrain, brR);

            const bool isBr = brC || brL || brR;
            if (isBr) {
                const float levelDeck = std::max({ yL, yC, yR });
                yL = yC = yR = levelDeck;
            } else {
                const float midLC = 0.5f * (yL + yC);
                const float hMidL = terrain.getHeightAt(0.5 * (wxL + wxC), 0.5 * (wzL + wzC)) + 0.55f;
                const float midRC = 0.5f * (yC + yR);
                const float hMidR = terrain.getHeightAt(0.5 * (wxC + wxR), 0.5 * (wzC + wzR)) + 0.55f;
                yC = std::max({ yC, midLC < hMidL ? (2.0f * hMidL - yL) : yC, midRC < hMidR ? (2.0f * hMidR - yR) : yC });
            }

            leftY[k] = yL;
            centerY[k] = yC;
            rightY[k] = yR;
            stepBridge[k] = isBr ? 1u : 0u;
        }

        // Lock both segment endpoints bit-for-bit to adjacent intersection / roundabout portals
        leftY[0]            = sampleNodeLatY(nodeA, alongZ, true,  -halfRoad);
        centerY[0]          = sampleNodeLatY(nodeA, alongZ, true,   0.0f);
        rightY[0]           = sampleNodeLatY(nodeA, alongZ, true,   halfRoad);
        leftY[kSegSteps]    = sampleNodeLatY(nodeB, alongZ, false, -halfRoad);
        centerY[kSegSteps]  = sampleNodeLatY(nodeB, alongZ, false,  0.0f);
        rightY[kSegSteps]   = sampleNodeLatY(nodeB, alongZ, false,  halfRoad);

        auto smoothLane = [&](std::array<float, kSegSteps + 1>& arr) {
            std::array<float, kSegSteps + 1> floorCopy = arr;
            for (int pass = 0; pass < 4; ++pass) {
                std::array<float, kSegSteps + 1> next = arr;
                for (int k = 1; k < kSegSteps; ++k) {
                    next[k] = std::max(floorCopy[k], arr[k] * 0.45f + 0.275f * (arr[k - 1] + arr[k + 1]));
                }
                arr = next;
            }
        };
        smoothLane(leftY);
        smoothLane(centerY);
        smoothLane(rightY);

        for (size_t k = emitStartStep; k <= emitEndStep; ++k) {
            segRec.leftY.push_back(leftY[k]);
            segRec.centerY.push_back(centerY[k]);
            segRec.rightY.push_back(rightY[k]);
            segRec.isBridgeStep.push_back(stepBridge[k]);
        }
        chunk.roadSegments.push_back(std::move(segRec));

        auto stepPt = [&](size_t kIdx, float alongPos, float latOff, float yVal) -> glm::vec3 {
            const float cxPos = crossCenters[kIdx] + latOff * latScales[kIdx];
            return alongZ ? glm::vec3(cxPos, yVal, alongPos) : glm::vec3(alongPos, yVal, cxPos);
        };
        auto stepPtBlend = [&](size_t kIdx, float subT, float alongPos, float latOff, float yVal) -> glm::vec3 {
            const float cxMid = crossCenters[kIdx] + subT * (crossCenters[kIdx + 1] - crossCenters[kIdx]);
            const float scMid = latScales[kIdx] + subT * (latScales[kIdx + 1] - latScales[kIdx]);
            const float cxPos = cxMid + latOff * scMid;
            return alongZ ? glm::vec3(cxPos, yVal, alongPos) : glm::vec3(alongPos, yVal, cxPos);
        };
        auto stepVec2 = [&](size_t kIdx, float alongPos, float latOff) -> glm::vec2 {
            const float cxPos = crossCenters[kIdx] + latOff * latScales[kIdx];
            return alongZ ? glm::vec2(cxPos, alongPos) : glm::vec2(alongPos, cxPos);
        };
        auto uvAt = [&](size_t kIdx, float alongPos, float latOff) -> glm::vec2 {
            const float cxPos = crossCenters[kIdx] + latOff * latScales[kIdx];
            return alongZ ? glm::vec2(cxPos, alongPos) : glm::vec2(alongPos, cxPos);
        };
        auto uvAtBlend = [&](size_t kIdx, float subT, float alongPos, float latOff) -> glm::vec2 {
            const float cxMid = crossCenters[kIdx] + subT * (crossCenters[kIdx + 1] - crossCenters[kIdx]);
            const float cxPos = cxMid + latOff;
            return alongZ ? glm::vec2(cxPos, alongPos) : glm::vec2(alongPos, cxPos);
        };
        auto evalQuadSurfaceY = [&](size_t stepK, float tStep, float latOff) -> float {
            const float yL = leftY[stepK]   + tStep * (leftY[stepK + 1]   - leftY[stepK]);
            const float yC = centerY[stepK] + tStep * (centerY[stepK + 1] - centerY[stepK]);
            const float yR = rightY[stepK]  + tStep * (rightY[stepK + 1]  - rightY[stepK]);
            const float f  = std::clamp(std::abs(latOff) / halfRoad, 0.0f, 1.0f);
            return (latOff < 0.0f) ? (yC + f * (yL - yC)) : (yC + f * (yR - yC));
        };

        for (size_t k = emitStartStep; k < emitEndStep; ++k) {
            const double ta = static_cast<double>(k) / static_cast<double>(kSegSteps);
            const double tb = static_cast<double>(k + 1) / static_cast<double>(kSegSteps);
            const float a = static_cast<float>(startAlongWx + (endAlongWx - startAlongWx) * ta - axisOrigin);
            const float b = static_cast<float>(startAlongWx + (endAlongWx - startAlongWx) * tb - axisOrigin);
            const float yLA = leftY[k],   yCA = centerY[k],   yRA = rightY[k];
            const float yLB = leftY[k+1], yCB = centerY[k+1], yRB = rightY[k+1];
            trackY(std::min({yLA, yCA, yRA}));
            trackY(std::max({yLB, yCB, yRB}));

            const bool isBridge = (stepBridge[k] != 0u) || (stepBridge[k + 1] != 0u);

            // 1. Two Transverse Curved Asphalt Carriageway Strips
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                stepPt(k, a, -halfRoad, yLA), stepPt(k, a, 0.0f, yCA),
                stepPt(k + 1, b, 0.0f, yCB),  stepPt(k + 1, b, -halfRoad, yLB),
                uvAt(k, a, -halfRoad), uvAt(k, a, 0.0f),
                uvAt(k + 1, b, 0.0f),  uvAt(k + 1, b, -halfRoad), 10.0f);
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                stepPt(k, a, 0.0f, yCA),      stepPt(k, a, halfRoad, yRA),
                stepPt(k + 1, b, halfRoad, yRB), stepPt(k + 1, b, 0.0f, yCB),
                uvAt(k, a, 0.0f),      uvAt(k, a, halfRoad),
                uvAt(k + 1, b, halfRoad), uvAt(k + 1, b, 0.0f), 10.0f);

            // 2. Sidewalks, Guardrails (Mountain cliff protection) OR Box-Girder Bridge Deck
            if (isBridge) {
                constexpr float parapetW = 0.72f;
                constexpr float parapetTop = 1.05f;
                constexpr float deckBot = 1.15f;
                const float outerBridgeW = halfRoad + parapetW;

                buildUndersideQuadFromEnds(staticVerts, staticIndices,
                    stepPt(k, a, -outerBridgeW, yCA - deckBot), stepPt(k, a, outerBridgeW, yCA - deckBot),
                    stepPt(k + 1, b, outerBridgeW, yCB - deckBot), stepPt(k + 1, b, -outerBridgeW, yCB - deckBot),
                    uvAt(k, a, -outerBridgeW), uvAt(k, a, outerBridgeW), uvAt(k + 1, b, outerBridgeW), uvAt(k + 1, b, -outerBridgeW), 15.0f);

                for (float sideSign : { -1.0f, 1.0f }) {
                    const float yEdgeA = (sideSign < 0.0f) ? yLA : yRA;
                    const float yEdgeB = (sideSign < 0.0f) ? yLB : yRB;
                    const float xIn = sideSign * halfRoad;
                    const float xOut = sideSign * outerBridgeW;
                    const float xMin = std::min(xIn, xOut);
                    const float xMax = std::max(xIn, xOut);

                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        stepPt(k, a, xMin, yEdgeA + parapetTop), stepPt(k, a, xMax, yEdgeA + parapetTop),
                        stepPt(k + 1, b, xMax, yEdgeB + parapetTop), stepPt(k + 1, b, xMin, yEdgeB + parapetTop),
                        uvAt(k, a, xMin), uvAt(k, a, xMax), uvAt(k + 1, b, xMax), uvAt(k + 1, b, xMin), 15.0f);

                    const glm::vec3 outHint = alongZ ? glm::vec3(sideSign, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, sideSign);
                    const glm::vec3 inHint = -outHint;
                    appendVerticalWall(staticVerts, staticIndices, stepVec2(k, a, xOut), stepVec2(k + 1, b, xOut), yEdgeA - deckBot, yEdgeA + parapetTop, yEdgeB - deckBot, yEdgeB + parapetTop, outHint, 15.0f);
                    appendVerticalWall(staticVerts, staticIndices, stepVec2(k, a, xIn),  stepVec2(k + 1, b, xIn),  yEdgeA,           yEdgeA + parapetTop, yEdgeB,           yEdgeB + parapetTop, inHint,  15.0f);
                }

                if ((k % 4) == 2) {
                    const float midAlong = 0.5f * (a + b);
                    const float midCross = 0.5f * (crossCenters[k] + crossCenters[k + 1]);
                    const float pierTop = 0.5f * (yCA + yCB) - 1.0f;
                    const float pierBot = std::min(minGroundY[k], minGroundY[k + 1]) - 3.0f;
                    if (pierTop > pierBot + 1.0f) {
                        const float px = alongZ ? midCross : midAlong;
                        const float pz = alongZ ? midAlong : midCross;
                        appendBox(staticVerts, staticIndices,
                                  px - 2.3f, pierBot, pz - 2.3f,
                                  px + 2.3f, pierTop, pz + 2.3f,
                                  15.0f, 15.0f, false);
                        trackY(pierBot);
                    }
                }
            } else {
                constexpr float swTop = 0.16f;
                for (float sideSign : { -1.0f, 1.0f }) {
                    const float yInA = (sideSign < 0.0f) ? yLA : yRA;
                    const float yInB = (sideSign < 0.0f) ? yLB : yRB;
                    const float xIn = sideSign * halfRoad;
                    const float xOut = sideSign * outerW;
                    const float xMin = std::min(xIn, xOut);
                    const float xMax = std::max(xIn, xOut);

                    const glm::vec2 outVecA = stepVec2(k, a, xOut);
                    const glm::vec2 outVecB = stepVec2(k + 1, b, xOut);
                    const float gOutA = terrain.getHeightAt(chunk.originX + outVecA.x, chunk.originZ + outVecA.y);
                    const float gOutB = terrain.getHeightAt(chunk.originX + outVecB.x, chunk.originZ + outVecB.y);
                    const float yOutA = std::max(gOutA + 0.55f + swTop, yInA + swTop - 0.55f);
                    const float yOutB = std::max(gOutB + 0.55f + swTop, yInB + swTop - 0.55f);
                    const float skirtBotA = std::min(gOutA, yOutA) - 1.25f;
                    const float skirtBotB = std::min(gOutB, yOutB) - 1.25f;

                    const float yMinSideA = (sideSign < 0.0f) ? yOutA : (yInA + swTop);
                    const float yMaxSideA = (sideSign < 0.0f) ? (yInA + swTop) : yOutA;
                    const float yMinSideB = (sideSign < 0.0f) ? yOutB : (yInB + swTop);
                    const float yMaxSideB = (sideSign < 0.0f) ? (yInB + swTop) : yOutB;

                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        stepPt(k, a, xMin, yMinSideA), stepPt(k, a, xMax, yMaxSideA),
                        stepPt(k + 1, b, xMax, yMaxSideB), stepPt(k + 1, b, xMin, yMinSideB),
                        uvAt(k, a, xMin), uvAt(k, a, xMax), uvAt(k + 1, b, xMax), uvAt(k + 1, b, xMin), 13.0f);

                    const glm::vec3 outHint = alongZ ? glm::vec3(sideSign, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, sideSign);
                    const glm::vec3 inHint = -outHint;
                    appendVerticalWall(staticVerts, staticIndices, stepVec2(k, a, xIn),  stepVec2(k + 1, b, xIn),  yInA - 0.05f, yInA + swTop, yInB - 0.05f, yInB + swTop, inHint, 15.0f);
                    appendVerticalWall(staticVerts, staticIndices, outVecA, outVecB, skirtBotA, yOutA, skirtBotB, yOutB, outHint, 15.0f);

                    // Steel W-Beam Mountain Road Guardrail along exposed Entoto hillside curves!
                    if (isMtn) {
                        const float grOff = sideSign * (halfRoad + 0.45f);
                        const glm::vec2 grA = stepVec2(k, a, grOff);
                        const glm::vec2 grB = stepVec2(k + 1, b, grOff);
                        appendVerticalWall(staticVerts, staticIndices, grA, grB, yInA + 0.42f, yInA + 0.86f, yInB + 0.42f, yInB + 0.86f, inHint, 15.0f);
                        appendVerticalWall(staticVerts, staticIndices, grA, grB, yInA + 0.42f, yInA + 0.86f, yInB + 0.42f, yInB + 0.86f, outHint, 15.0f);
                        buildGroundQuadFromEnds(staticVerts, staticIndices,
                            stepPt(k, a, grOff - 0.14f, yInA + 0.86f), stepPt(k, a, grOff + 0.14f, yInA + 0.86f),
                            stepPt(k + 1, b, grOff + 0.14f, yInB + 0.86f), stepPt(k + 1, b, grOff - 0.14f, yInB + 0.86f),
                            {0,0},{1,0},{1,1},{0,1}, 15.0f);
                    }
                }
            }

            // 3. Divided Highway Raised Median Island OR Curved Yellow Centerlines & White Lane Dividers
            const float markOff = 0.045f;
            if (highway) {
                const bool drawMedianHere = (!isBridge && !isRuralShoulder && k >= 1 && k + 1 < kSegSteps && segDensity > 0.24f);
                if (drawMedianHere) {
                    constexpr float medHalf = 1.22f;
                    constexpr float medH = 0.30f;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        stepPt(k, a, -medHalf, yCA + medH), stepPt(k, a, medHalf, yCA + medH),
                        stepPt(k + 1, b, medHalf, yCB + medH), stepPt(k + 1, b, -medHalf, yCB + medH),
                        uvAt(k, a, -medHalf), uvAt(k, a, medHalf), uvAt(k + 1, b, medHalf), uvAt(k + 1, b, -medHalf),
                        (segDensity > 0.35f) ? 14.0f : 15.0f);
                    for (float sgn : { -1.0f, 1.0f }) {
                        const glm::vec3 mHint = alongZ ? glm::vec3(sgn, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, sgn);
                        appendVerticalWall(staticVerts, staticIndices, stepVec2(k, a, sgn * medHalf), stepVec2(k + 1, b, sgn * medHalf), yCA - 0.04f, yCA + medH, yCB - 0.04f, yCB + medH, mHint, 15.0f);
                        const float stripeOff = sgn * (medHalf + 0.22f);
                        buildGroundQuadFromEnds(staticVerts, staticIndices,
                            stepPt(k, a, stripeOff - 0.09f, evalQuadSurfaceY(k, 0.0f, stripeOff) + markOff),
                            stepPt(k, a, stripeOff + 0.09f, evalQuadSurfaceY(k, 0.0f, stripeOff) + markOff),
                            stepPt(k + 1, b, stripeOff + 0.09f, evalQuadSurfaceY(k, 1.0f, stripeOff) + markOff),
                            stepPt(k + 1, b, stripeOff - 0.09f, evalQuadSurfaceY(k, 1.0f, stripeOff) + markOff),
                            {0,0}, {1,0}, {1,1}, {0,1}, 11.0f);
                    }
                    if ((k == 4 || k == 11) && segDensity > 0.38f) {
                        const float midM = 0.5f * (a + b);
                        const float midC = 0.5f * (crossCenters[k] + crossCenters[k + 1]);
                        const double wxM = chunk.originX + (alongZ ? midC : midM);
                        const double wzM = chunk.originZ + (alongZ ? midM : midC);
                        if (terrain.getHeightAt(wxM, wzM) > m_waterLevel + 1.5f) {
                            CityInstanceRecord medTree;
                            medTree.worldX = wxM;
                            medTree.baseY = 0.5f * (yCA + yCB) + medH - 0.1f;
                            medTree.worldZ = wzM;
                            medTree.yawRad = hashToUnitFloat(chunkRng) * glm::two_pi<float>();
                            medTree.scale = glm::vec3(4.6f, 6.2f, 4.6f);
                            medTree.matType = 6.0f;
                            medTree.colorTint = ((k + gxA + gzA) % 2 == 0)
                                ? glm::vec3(0.48f, 0.30f, 0.70f)
                                : glm::vec3(0.18f, 0.44f, 0.18f);
                            medTree.seedPhase = hashToUnitFloat(chunkRng);
                            medTree.meshId = MESH_TREE_BROAD;
                            medTree.minLodTier = 0;
                            chunk.instances.push_back(medTree);
                        }
                    }
                } else {
                    for (float yOff : { -0.22f, 0.22f }) {
                        buildGroundQuadFromEnds(staticVerts, staticIndices,
                            stepPt(k, a, yOff - 0.11f, yCA + markOff), stepPt(k, a, yOff + 0.11f, yCA + markOff),
                            stepPt(k + 1, b, yOff + 0.11f, yCB + markOff), stepPt(k + 1, b, yOff - 0.11f, yCB + markOff),
                            {0, 0}, {1, 0}, {1, 1}, {0, 1}, 11.0f);
                    }
                }
                if ((k % 2) == 1) {
                    const float aM = a + (b - a) * 0.2f;
                    const float bM = a + (b - a) * 0.8f;
                    for (float dOff : { -5.4f, 5.4f }) {
                        const float ymA = evalQuadSurfaceY(k, 0.2f, dOff) + markOff;
                        const float ymB = evalQuadSurfaceY(k, 0.8f, dOff) + markOff;
                        buildGroundQuadFromEnds(staticVerts, staticIndices,
                            stepPtBlend(k, 0.2f, aM, dOff - 0.11f, ymA), stepPtBlend(k, 0.2f, aM, dOff + 0.11f, ymA),
                            stepPtBlend(k, 0.8f, bM, dOff + 0.11f, ymB), stepPtBlend(k, 0.8f, bM, dOff - 0.11f, ymB),
                            {0, 0}, {1, 0}, {1, 1}, {0, 1}, 12.0f);
                    }
                }
            } else if ((k % 2) == 1) {
                const float aM = a + (b - a) * 0.2f;
                const float bM = a + (b - a) * 0.8f;
                const float ymA = yCA + (yCB - yCA) * 0.2f + markOff;
                const float ymB = yCA + (yCB - yCA) * 0.8f + markOff;
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    stepPtBlend(k, 0.2f, aM, -0.13f, ymA), stepPtBlend(k, 0.2f, aM, 0.13f, ymA),
                    stepPtBlend(k, 0.8f, bM,  0.13f, ymB), stepPtBlend(k, 0.8f, bM, -0.13f, ymB),
                    {0, 0}, {1, 0}, {1, 1}, {0, 1}, 11.0f);
            }

            // 3b. Painted White Stop Bars & Directional Lane Arrows Approaching Urban Junctions
            if (!isBridge && !isMtn && segDensity > 0.28f && (k == 0 || k == static_cast<size_t>(kSegSteps - 1))) {
                const bool approachingA = (k == 0);
                const float stopT0 = approachingA ? 0.14f : 0.79f;
                const float stopT1 = approachingA ? 0.21f : 0.86f;
                const float s0 = a + (b - a) * stopT0;
                const float s1 = a + (b - a) * stopT1;
                const float laneIn = approachingA ? -halfRoad + 0.45f : 0.35f;
                const float laneOut = approachingA ? -0.35f : halfRoad - 0.45f;
                const float ys0L = evalQuadSurfaceY(k, stopT0, laneIn)  + markOff + 0.005f;
                const float ys0R = evalQuadSurfaceY(k, stopT0, laneOut) + markOff + 0.005f;
                const float ys1L = evalQuadSurfaceY(k, stopT1, laneIn)  + markOff + 0.005f;
                const float ys1R = evalQuadSurfaceY(k, stopT1, laneOut) + markOff + 0.005f;
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    stepPtBlend(k, stopT0, s0, laneIn, ys0L),  stepPtBlend(k, stopT0, s0, laneOut, ys0R),
                    stepPtBlend(k, stopT1, s1, laneOut, ys1R), stepPtBlend(k, stopT1, s1, laneIn, ys1L),
                    {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);

                const float laneMid = approachingA ? (highway ? -5.5f : -2.9f) : (highway ? 5.5f : 2.9f);
                const float tailT = approachingA ? 0.68f : 0.32f;
                const float baseT = approachingA ? 0.44f : 0.56f;
                const float tipT  = approachingA ? 0.28f : 0.72f;
                const float aTail = a + (b - a) * tailT;
                const float aBase = a + (b - a) * baseT;
                const float aTip  = a + (b - a) * tipT;
                const float ytT = evalQuadSurfaceY(k, tailT, laneMid) + markOff + 0.005f;
                const float ybT = evalQuadSurfaceY(k, baseT, laneMid) + markOff + 0.005f;
                const float ypT = evalQuadSurfaceY(k, tipT,  laneMid) + markOff + 0.005f;
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    stepPtBlend(k, tailT, aTail, laneMid - 0.24f, ytT), stepPtBlend(k, tailT, aTail, laneMid + 0.24f, ytT),
                    stepPtBlend(k, baseT, aBase, laneMid + 0.24f, ybT), stepPtBlend(k, baseT, aBase, laneMid - 0.24f, ybT),
                    {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);
                const glm::vec3 pL = stepPtBlend(k, baseT, aBase, laneMid - 0.68f, ybT);
                const glm::vec3 pR = stepPtBlend(k, baseT, aBase, laneMid + 0.68f, ybT);
                const glm::vec3 pTip = stepPtBlend(k, tipT, aTip, laneMid, ypT);
                const glm::vec3 triN = glm::cross(pR - pL, pTip - pL);
                if (triN.y >= 0.0f) {
                    appendTriCCW(staticVerts, staticIndices, pL, pR, pTip, {0,0}, {1,0}, {0.5f,1}, 12.0f);
                } else {
                    appendTriCCW(staticVerts, staticIndices, pR, pL, pTip, {1,0}, {0,0}, {0.5f,1}, 12.0f);
                }
            }

            // 4. Streetlights, Road Signs, Commercial Highway Billboards & Bus Shelters along Urban/Suburban Curves
            const float worldCenterOffset = 0.5f * (a + b);
            const float midCrossPos = 0.5f * (crossCenters[k] + crossCenters[k + 1]);
            const float segTanAngle = std::atan((crossCenters[k + 1] - crossCenters[k]) / std::max(b - a, 1.0f));
            const bool okLight = (k % 4 == 2) && (segDensity > 0.20f || isBridge) && !isMtn;
            if (okLight) {
                const float sideSign = ((k / 4) % 2 == 0) ? -1.0f : 1.0f;
                const float yEdgeMid = 0.5f * ((sideSign < 0.0f) ? (yLA + yLB) : (yRA + yRB));
                const float lampOffset = sideSign * (halfRoad + (isBridge ? 0.42f : 1.1f)) * (0.5f * (latScales[k] + latScales[k + 1]));
                const float lampBaseY = yEdgeMid + (isBridge ? 0.90f : 0.08f);
                const double lxW = chunk.originX + (alongZ ? (midCrossPos + lampOffset) : worldCenterOffset);
                const double lzW = chunk.originZ + (alongZ ? worldCenterOffset : (midCrossPos + lampOffset));
                if (terrain.getHeightAt(lxW, lzW) < 195.0f) {
                    CityInstanceRecord lightRec;
                    lightRec.worldX = lxW;
                    lightRec.baseY = lampBaseY;
                    lightRec.worldZ = lzW;
                    if (alongZ) {
                        lightRec.yawRad = ((sideSign < 0.0f) ? glm::half_pi<float>() : -glm::half_pi<float>()) + segTanAngle;
                    } else {
                        lightRec.yawRad = ((sideSign < 0.0f) ? 0.0f : glm::pi<float>()) - segTanAngle;
                    }
                    lightRec.scale = glm::vec3(1.1f, 8.8f, 1.1f);
                    lightRec.matType = 7.0f;
                    lightRec.colorTint = glm::vec3(0.28f, 0.30f, 0.33f);
                    lightRec.seedPhase = hashToUnitFloat(chunkRng);
                    lightRec.meshId = MESH_STREETLIGHT;
                    lightRec.minLodTier = 0;
                    chunk.instances.push_back(lightRec);

                    BuildingCollider lc;
                    lc.centerX = lxW;
                    lc.centerZ = lzW;
                    lc.minY = lampBaseY;
                    lc.maxY = lampBaseY + 8.8f;
                    lc.halfWidth = 0.45f;
                    lc.halfDepth = 0.45f;
                    lc.cosYaw = 1.0f;
                    lc.sinYaw = 0.0f;
                    lc.category = BuildingCategory::StreetObstacle;
                    chunk.colliders.push_back(lc);
                }
            }

            if (!isBridge && (k == 1 || k == static_cast<size_t>(kSegSteps - 2)) && segDensity > 0.26f) {
                const float sideSign = (k == 1) ? -1.0f : 1.0f;
                const float sOff = sideSign * (halfRoad + 1.35f) * (0.5f * (latScales[k] + latScales[k + 1]));
                const float sY = 0.5f * ((sideSign < 0.0f) ? (yLA + yLB) : (yRA + yRB)) + 0.14f;
                const double sxW = chunk.originX + (alongZ ? (midCrossPos + sOff) : worldCenterOffset);
                const double szW = chunk.originZ + (alongZ ? worldCenterOffset : (midCrossPos + sOff));
                if (terrain.getHeightAt(sxW, szW) > m_waterLevel + 1.0f) {
                    CityInstanceRecord signRec;
                    signRec.worldX = sxW;
                    signRec.baseY = sY;
                    signRec.worldZ = szW;
                    signRec.yawRad = alongZ ? segTanAngle : (glm::half_pi<float>() - segTanAngle);
                    signRec.scale = glm::vec3(1.6f, 3.6f, 1.0f);
                    signRec.matType = 14.0f;
                    signRec.colorTint = glm::vec3(0.12f, 0.48f, 0.25f);
                    signRec.seedPhase = hashToUnitFloat(chunkRng);
                    signRec.meshId = MESH_ROAD_SIGN;
                    signRec.minLodTier = 0;
                    chunk.instances.push_back(signRec);
                }
            }

            // Highway Illuminated Commercial Billboards along Bole / Airport / Downtown Arteries
            if (!isBridge && !isMtn && highway && segDensity > 0.35f && k == 6 && ((gxA + gzA) % 2 == 0)) {
                const float bSide = ((gxA & 1) == 0) ? -1.0f : 1.0f;
                const float bbOff = bSide * (halfRoad + 4.4f);
                const double bbx = chunk.originX + (alongZ ? (midCrossPos + bbOff) : worldCenterOffset);
                const double bbz = chunk.originZ + (alongZ ? worldCenterOffset : (midCrossPos + bbOff));
                const float bbGround = terrain.getHeightAt(bbx, bbz);
                if (bbGround > m_waterLevel + 1.2f) {
                    CityInstanceRecord bb;
                    bb.worldX = bbx;
                    bb.baseY = bbGround - 0.5f;
                    bb.worldZ = bbz;
                    bb.yawRad = alongZ ? (glm::half_pi<float>() * 0.85f) : 0.25f;
                    bb.scale = glm::vec3(12.5f, 9.2f, 1.6f);
                    bb.matType = 17.0f;
                    const glm::vec3 adPalette[3] = {
                        {0.10f, 0.48f, 0.26f}, {0.16f, 0.36f, 0.72f}, {0.72f, 0.22f, 0.16f}
                    };
                    bb.colorTint = adPalette[std::abs(gxA + gzA) % 3];
                    bb.seedPhase = hashToUnitFloat(chunkRng);
                    bb.meshId = MESH_BILLBOARD;
                    bb.minLodTier = 1;
                    chunk.instances.push_back(bb);

                    BuildingCollider bbc;
                    bbc.centerX = bbx;
                    bbc.centerZ = bbz;
                    bbc.minY = bbGround - 0.5f;
                    bbc.maxY = bbGround + 8.7f;
                    bbc.halfWidth = 6.25f;
                    bbc.halfDepth = 0.85f;
                    bbc.cosYaw = std::cos(bb.yawRad);
                    bbc.sinYaw = std::sin(bb.yawRad);
                    bbc.category = BuildingCategory::StreetObstacle;
                    chunk.colliders.push_back(bbc);
                }
            }

            if (!isBridge && !isMtn && k == 8 && segDensity > 0.36f && ((mod6(gxA + gzA) % 2) == 0)) {
                const float sideSign = highway ? 1.0f : -1.0f;
                const float bOff = sideSign * (halfRoad + 1.38f) * (0.5f * (latScales[k] + latScales[k + 1]));
                const float edgeY = 0.5f * ((sideSign < 0.0f) ? (yLA + yLB) : (yRA + yRB));
                const double bxW = chunk.originX + (alongZ ? (midCrossPos + bOff) : worldCenterOffset);
                const double bzW = chunk.originZ + (alongZ ? worldCenterOffset : (midCrossPos + bOff));
                const float gTerr = terrain.getHeightAt(bxW, bzW);
                if (gTerr > m_waterLevel + 1.2f && std::abs(gTerr - edgeY) < 1.1f) {
                    CityInstanceRecord busStop;
                    busStop.worldX = bxW;
                    busStop.baseY = std::max(edgeY + 0.14f, gTerr + 0.15f);
                    busStop.worldZ = bzW;
                    if (alongZ) {
                        busStop.yawRad = ((sideSign < 0.0f) ? glm::half_pi<float>() : -glm::half_pi<float>()) + segTanAngle;
                    } else {
                        busStop.yawRad = ((sideSign < 0.0f) ? 0.0f : glm::pi<float>()) - segTanAngle;
                    }
                    busStop.scale = glm::vec3(5.2f, 2.6f, 1.45f);
                    busStop.matType = 13.0f;
                    busStop.colorTint = glm::vec3(0.76f, 0.78f, 0.80f);
                    busStop.seedPhase = hashToUnitFloat(chunkRng);
                    busStop.meshId = MESH_BUS_SHELTER;
                    busStop.minLodTier = 0;
                    chunk.instances.push_back(busStop);
                }
            }
        }
    };

    // Build Interior & Seam-Locked Segments across the chunk
    for (int iz = 0; iz < 6; ++iz) {
        emitRoadSegmentSpan(baseGx - 1, baseGz + iz, baseGx, baseGz + iz, kSegSteps / 2, kSegSteps);
        for (int ix = 0; ix < 5; ++ix) {
            emitRoadSegmentSpan(baseGx + ix, baseGz + iz, baseGx + ix + 1, baseGz + iz, 0, kSegSteps);
        }
        emitRoadSegmentSpan(baseGx + 5, baseGz + iz, baseGx + 6, baseGz + iz, 0, kSegSteps / 2);
    }

    for (int ix = 0; ix < 6; ++ix) {
        emitRoadSegmentSpan(baseGx + ix, baseGz - 1, baseGx + ix, baseGz, kSegSteps / 2, kSegSteps);
        for (int iz = 0; iz < 5; ++iz) {
            emitRoadSegmentSpan(baseGx + ix, baseGz + iz, baseGx + ix, baseGz + iz + 1, 0, kSegSteps);
        }
        emitRoadSegmentSpan(baseGx + ix, baseGz + 5, baseGx + ix, baseGz + 6, 0, kSegSteps / 2);
    }

    // ------------------------------------------------------------------------
    // 2A-bis. Bole-Airport Flyover Overpass & Underpass Interchange in chunk (1,-1)
    // Spans x=0..225 along lz=400 (worldZ=-560), arching +7.6 m over the N-S Highway x=80 (worldX=1040)!
    // ------------------------------------------------------------------------
    if (coord.cx == 1 && coord.cz == -1) {
        constexpr int kOvSteps = 22;
        constexpr float ovStart = 0.0f;
        constexpr float ovEnd = 240.0f;
        constexpr float ovCrossZ = 400.0f;
        constexpr float ovHalfW = 10.5f;

        CityRoadSegmentData ovSeg;
        ovSeg.lineIdx = 2;
        ovSeg.alongZ = false;
        ovSeg.highway = true;
        ovSeg.dividedMedian = false;
        ovSeg.isMountainRoad = false;
        ovSeg.isOverpass = true;
        ovSeg.halfWidth = ovHalfW;
        ovSeg.sidewalkWidth = kSidewalkWidth;
        ovSeg.baseCross = ovCrossZ;
        ovSeg.startAlong = ovStart;
        ovSeg.endAlong = ovEnd;

        auto evalOverpassY = [&](float xLoc) -> float {
            const float g = terrain.getHeightAt(chunk.originX + xLoc, chunk.originZ + ovCrossZ);
            const float riseIn = std::clamp(xLoc / 68.0f, 0.0f, 1.0f);
            const float dropOut = std::clamp((205.0f - xLoc) / 88.0f, 0.0f, 1.0f);
            const float arch = riseIn * riseIn * (3.0f - 2.0f * riseIn) * dropOut * dropOut * (3.0f - 2.0f * dropOut);
            const float baseRoad = (xLoc > 218.0f) ? (42.23f) : (g + 0.55f);
            return baseRoad + arch * 12.2f;
        };

        std::array<float, kOvSteps + 1> ovY{};
        for (int k = 0; k <= kOvSteps; ++k) {
            const float xLoc = ovStart + (ovEnd - ovStart) * (static_cast<float>(k) / static_cast<float>(kOvSteps));
            const float g = terrain.getHeightAt(chunk.originX + xLoc, chunk.originZ + ovCrossZ);
            const float yDeck = evalOverpassY(xLoc);
            ovY[k] = yDeck;
            ovSeg.leftY.push_back(yDeck);
            ovSeg.centerY.push_back(yDeck);
            ovSeg.rightY.push_back(yDeck);
            ovSeg.isBridgeStep.push_back((yDeck - g > 2.2f) ? 1u : 0u);
            trackY(yDeck + 4.0f);
        }
        chunk.roadSegments.push_back(std::move(ovSeg));

        for (int k = 0; k < kOvSteps; ++k) {
            const float a = ovStart + (ovEnd - ovStart) * (static_cast<float>(k) / static_cast<float>(kOvSteps));
            const float b = ovStart + (ovEnd - ovStart) * (static_cast<float>(k + 1) / static_cast<float>(kOvSteps));
            const float ya = ovY[k], yb = ovY[k + 1];
            const bool elevated = (ya - terrain.getHeightAt(chunk.originX + a, chunk.originZ + ovCrossZ) > 1.4f);

            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {a, ya, ovCrossZ - ovHalfW}, {a, ya, ovCrossZ + ovHalfW},
                {b, yb, ovCrossZ + ovHalfW}, {b, yb, ovCrossZ - ovHalfW},
                {a, ovCrossZ - ovHalfW}, {a, ovCrossZ + ovHalfW}, {b, ovCrossZ + ovHalfW}, {b, ovCrossZ - ovHalfW}, 10.0f);
            for (float dy : { -0.22f, 0.22f }) {
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    {a, ya + 0.045f, ovCrossZ + dy - 0.11f}, {a, ya + 0.045f, ovCrossZ + dy + 0.11f},
                    {b, yb + 0.045f, ovCrossZ + dy + 0.11f}, {b, yb + 0.045f, ovCrossZ + dy - 0.11f},
                    {0,0},{1,0},{1,1},{0,1}, 11.0f);
            }
            if ((k & 1) == 1) {
                for (float dOff : { -5.4f, 5.4f }) {
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {a + 2.0f, ya + 0.045f, ovCrossZ + dOff - 0.11f}, {a + 2.0f, ya + 0.045f, ovCrossZ + dOff + 0.11f},
                        {b - 2.0f, yb + 0.045f, ovCrossZ + dOff + 0.11f}, {b - 2.0f, yb + 0.045f, ovCrossZ + dOff - 0.11f},
                        {0,0},{1,0},{1,1},{0,1}, 12.0f);
                }
            }
            const float botA = elevated ? (ya - 1.15f) : (terrain.getHeightAt(chunk.originX + a, chunk.originZ + ovCrossZ) - 1.2f);
            const float botB = elevated ? (yb - 1.15f) : (terrain.getHeightAt(chunk.originX + b, chunk.originZ + ovCrossZ) - 1.2f);
            if (elevated) {
                buildUndersideQuadFromEnds(staticVerts, staticIndices,
                    {a, ya - 1.15f, ovCrossZ - (ovHalfW + 0.72f)}, {a, ya - 1.15f, ovCrossZ + (ovHalfW + 0.72f)},
                    {b, yb - 1.15f, ovCrossZ + (ovHalfW + 0.72f)}, {b, yb - 1.15f, ovCrossZ - (ovHalfW + 0.72f)},
                    {0,0},{1,0},{1,1},{0,1}, 15.0f);
            }
            for (float sgn : { -1.0f, 1.0f }) {
                const float zIn = ovCrossZ + sgn * ovHalfW;
                const float zOut = ovCrossZ + sgn * (ovHalfW + 0.72f);
                const float zMin = std::min(zIn, zOut), zMax = std::max(zIn, zOut);
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    {a, ya + 1.0f, zMin}, {a, ya + 1.0f, zMax},
                    {b, yb + 1.0f, zMax}, {b, yb + 1.0f, zMin},
                    {0,0},{1,0},{1,1},{0,1}, 15.0f);
                appendVerticalWall(staticVerts, staticIndices, {a, zOut}, {b, zOut}, botA, ya + 1.0f, botB, yb + 1.0f, {0, 0, sgn}, 15.0f);
                appendVerticalWall(staticVerts, staticIndices, {a, zIn},  {b, zIn},  ya,   ya + 1.0f, yb,   yb + 1.0f, {0, 0,-sgn}, 15.0f);
            }
        }
        // Heavy concrete bridge piers strictly capped below deck soffit (never poking above parapet!)
        for (float px : { 63.0f, 97.0f }) {
            const float pierTop = evalOverpassY(px) - 1.10f;
            for (float pzOff : { -7.0f, 7.0f }) {
                const float pg = terrain.getHeightAt(chunk.originX + px, chunk.originZ + ovCrossZ + pzOff);
                if (pierTop > pg + 1.0f) {
                    appendBox(staticVerts, staticIndices, px - 1.7f, pg - 1.5f, ovCrossZ + pzOff - 1.7f,
                              px + 1.7f, pierTop, ovCrossZ + pzOff + 1.7f, 15.0f, 15.0f, false);
                }
            }
        }
        // Clean Interchange Slip-Ramps connecting N-S Highway (lx=80) to Airport Blvd outside bridge walls
        for (float sSign : { -1.0f, 1.0f }) {
            const float rz0 = ovCrossZ + sSign * 66.0f;
            const float rz1 = ovCrossZ + sSign * 16.0f;
            const float ya0 = terrain.getHeightAt(chunk.originX + 90.0, chunk.originZ + rz0) + 0.52f;
            const float yb0 = terrain.getHeightAt(chunk.originX + 205.0, chunk.originZ + rz1) + 0.52f;
            buildGroundQuadFromEnds(staticVerts, staticIndices,
                {88.0f, ya0, rz0 - 5.5f}, {205.0f, yb0, rz1 - 5.5f},
                {205.0f, yb0, rz1 + 5.5f}, {88.0f, ya0, rz0 + 5.5f},
                {0,0},{4,0},{4,1},{0,1}, 10.0f);
        }
    }

    // 2B. Build Terrain-Conforming Intersections, Curved Roundabouts & Cantilever Traffic Signals
    for (int iz = 0; iz < 6; ++iz) {
        for (int ix = 0; ix < 6; ++ix) {
            const CityIntersectionNodeData& n = nodes[iz][ix];
            if (!n.hasN && !n.hasS && !n.hasW && !n.hasE) {
                continue;
            }
            chunk.intersections.push_back(n);

            const int64_t gx = baseGx + ix;
            const int64_t gz = baseGz + iz;
            const float armHalfX = isHighwayGlobalIndex(gx) ? 10.5f : 6.0f;
            const float armHalfZ = isHighwayGlobalIndex(gz) ? 10.5f : 6.0f;

            const float xs[3] = { n.centerX - n.halfW, n.centerX, n.centerX + n.halfW };
            const float zs[3] = { n.centerZ - n.halfD, n.centerZ, n.centerZ + n.halfD };

            // 2x2 Quad Grid matching adjacent left/center/right road cross-sections bit-for-bit
            for (int qz = 0; qz < 2; ++qz) {
                for (int qx = 0; qx < 2; ++qx) {
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {xs[qx],   n.gridY[qz][qx],     zs[qz]},
                        {xs[qx+1], n.gridY[qz][qx+1],   zs[qz]},
                        {xs[qx+1], n.gridY[qz+1][qx+1], zs[qz+1]},
                        {xs[qx],   n.gridY[qz+1][qx],   zs[qz+1]},
                        {xs[qx], zs[qz]}, {xs[qx+1], zs[qz]}, {xs[qx+1], zs[qz+1]}, {xs[qx], zs[qz+1]}, 10.0f);
                }
            }
            trackY(n.centerY);

            auto sampleNodeHeight = [&](float lx, float lz) -> float {
                const float u = std::clamp((lx - xs[0]) / (2.0f * n.halfW), 0.0f, 1.0f) * 2.0f;
                const float v = std::clamp((lz - zs[0]) / (2.0f * n.halfD), 0.0f, 1.0f) * 2.0f;
                const int cxI = std::min(1, static_cast<int>(std::floor(u)));
                const int czI = std::min(1, static_cast<int>(std::floor(v)));
                const float fu = u - static_cast<float>(cxI);
                const float fv = v - static_cast<float>(czI);
                const float y00 = n.gridY[czI][cxI];
                const float y10 = n.gridY[czI][cxI + 1];
                const float y01 = n.gridY[czI + 1][cxI];
                const float y11 = n.gridY[czI + 1][cxI + 1];
                return y00 * (1 - fu) * (1 - fv) + y10 * fu * (1 - fv) + y01 * (1 - fu) * fv + y11 * fu * fv;
            };

            const float padHeight = n.isBridge ? 1.05f : 0.16f;
            const float padPart   = n.isBridge ? 15.0f : 13.0f;
            const float padW      = n.isBridge ? 0.72f : kSidewalkWidth;

            if (n.isBridge) {
                constexpr float deckBot = 1.15f;
                buildUndersideQuadFromEnds(staticVerts, staticIndices,
                    {xs[0] - padW, n.centerY - deckBot, zs[0] - padW},
                    {xs[2] + padW, n.centerY - deckBot, zs[0] - padW},
                    {xs[2] + padW, n.centerY - deckBot, zs[2] + padW},
                    {xs[0] - padW, n.centerY - deckBot, zs[2] + padW},
                    {0, 0}, {1, 0}, {1, 1}, {0, 1}, 15.0f);
            }

            // Sidewalk Apron helper conforming smoothly to terrain across closed arms
            auto emitApronQuad = [&](float ax0, float ax1, float az0, float az1, float yIn0, float yIn1, const glm::vec3& outHint, bool alongX) {
                const float g0 = terrain.getHeightAt(chunk.originX + ax0, chunk.originZ + (alongX ? ((outHint.z < 0) ? az0 : az1) : az0));
                const float g1 = terrain.getHeightAt(chunk.originX + ax1, chunk.originZ + (alongX ? ((outHint.z < 0) ? az0 : az1) : az1));
                const float yo0 = n.isBridge ? (yIn0 + padHeight) : std::max(g0 + 0.55f + padHeight, yIn0 + padHeight - 0.55f);
                const float yo1 = n.isBridge ? (yIn1 + padHeight) : std::max(g1 + 0.55f + padHeight, yIn1 + padHeight - 0.55f);
                const float yi0 = yIn0 + padHeight;
                const float yi1 = yIn1 + padHeight;
                const float sb0 = (n.isBridge ? (yIn0 - 1.15f) : (std::min(g0, yo0) - 1.25f));
                const float sb1 = (n.isBridge ? (yIn1 - 1.15f) : (std::min(g1, yo1) - 1.25f));

                if (alongX) {
                    const float inZ  = (outHint.z < 0.0f) ? az1 : az0;
                    const float outZ = (outHint.z < 0.0f) ? az0 : az1;
                    const float yZ0A = (outHint.z < 0.0f) ? yo0 : yi0;
                    const float yZ0B = (outHint.z < 0.0f) ? yo1 : yi1;
                    const float yZ1A = (outHint.z < 0.0f) ? yi0 : yo0;
                    const float yZ1B = (outHint.z < 0.0f) ? yi1 : yo1;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {ax0, yZ0A, az0}, {ax1, yZ0B, az0},
                        {ax1, yZ1B, az1}, {ax0, yZ1A, az1},
                        {ax0, az0}, {ax1, az0}, {ax1, az1}, {ax0, az1}, padPart);
                    appendVerticalWall(staticVerts, staticIndices, {ax0, inZ},  {ax1, inZ},  yIn0 - 0.05f, yi0, yIn1 - 0.05f, yi1, -outHint, 15.0f);
                    appendVerticalWall(staticVerts, staticIndices, {ax0, outZ}, {ax1, outZ}, sb0, yo0, sb1, yo1, outHint, 15.0f);
                } else {
                    const float inX  = (outHint.x < 0.0f) ? ax1 : ax0;
                    const float outX = (outHint.x < 0.0f) ? ax0 : ax1;
                    const float yX0A = (outHint.x < 0.0f) ? yo0 : yi0;
                    const float yX0B = (outHint.x < 0.0f) ? yo1 : yi1;
                    const float yX1A = (outHint.x < 0.0f) ? yi0 : yo0;
                    const float yX1B = (outHint.x < 0.0f) ? yi1 : yo1;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {ax0, yX0A, az0}, {ax1, yX1A, az0},
                        {ax1, yX1B, az1}, {ax0, yX0B, az1},
                        {ax0, az0}, {ax1, az0}, {ax1, az1}, {ax0, az1}, padPart);
                    appendVerticalWall(staticVerts, staticIndices, {inX, az0},  {inX, az1},  yIn0 - 0.05f, yi0, yIn1 - 0.05f, yi1, -outHint, 15.0f);
                    appendVerticalWall(staticVerts, staticIndices, {outX, az0}, {outX, az1}, sb0, yo0, sb1, yo1, outHint, 15.0f);
                }
            };

            const int armCount = (n.hasN ? 1 : 0) + (n.hasS ? 1 : 0) + (n.hasW ? 1 : 0) + (n.hasE ? 1 : 0);
            const bool drawCrosswalks = (density > 0.25f) && (armCount >= 2);
            const float cwOff = 0.045f;
            const float cwMinX = n.centerX - armHalfX + 1.4f;
            const float cwMaxX = n.centerX + armHalfX - 1.4f;
            const float cwMinZ = n.centerZ - armHalfZ + 1.4f;
            const float cwMaxZ = n.centerZ + armHalfZ - 1.4f;

            // North Arm (-Z)
            if (!n.hasN) {
                emitApronQuad(xs[0], xs[1], zs[0] - padW, zs[0], n.gridY[0][0], n.gridY[0][1], {0,0,-1}, true);
                emitApronQuad(xs[1], xs[2], zs[0] - padW, zs[0], n.gridY[0][1], n.gridY[0][2], {0,0,-1}, true);
            } else if (drawCrosswalks) {
                for (float kx = cwMinX; kx <= cwMaxX; kx += 2.5f) {
                    const float ym0 = sampleNodeHeight(kx, zs[0] + 0.4f) + cwOff;
                    const float ym1 = sampleNodeHeight(kx, zs[0] + 2.4f) + cwOff;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {kx - 0.42f, ym0, zs[0] + 0.4f}, {kx + 0.42f, ym0, zs[0] + 0.4f},
                        {kx + 0.42f, ym1, zs[0] + 2.4f}, {kx - 0.42f, ym1, zs[0] + 2.4f},
                        {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);
                }
            }
            // South Arm (+Z)
            if (!n.hasS) {
                emitApronQuad(xs[0], xs[1], zs[2], zs[2] + padW, n.gridY[2][0], n.gridY[2][1], {0,0,1}, true);
                emitApronQuad(xs[1], xs[2], zs[2], zs[2] + padW, n.gridY[2][1], n.gridY[2][2], {0,0,1}, true);
            } else if (drawCrosswalks) {
                for (float kx = cwMinX; kx <= cwMaxX; kx += 2.5f) {
                    const float ym0 = sampleNodeHeight(kx, zs[2] - 2.4f) + cwOff;
                    const float ym1 = sampleNodeHeight(kx, zs[2] - 0.4f) + cwOff;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {kx - 0.42f, ym0, zs[2] - 2.4f}, {kx + 0.42f, ym0, zs[2] - 2.4f},
                        {kx + 0.42f, ym1, zs[2] - 0.4f}, {kx - 0.42f, ym1, zs[2] - 0.4f},
                        {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);
                }
            }
            // West Arm (-X)
            if (!n.hasW) {
                emitApronQuad(xs[0] - padW, xs[0], zs[0], zs[1], n.gridY[0][0], n.gridY[1][0], {-1,0,0}, false);
                emitApronQuad(xs[0] - padW, xs[0], zs[1], zs[2], n.gridY[1][0], n.gridY[2][0], {-1,0,0}, false);
            } else if (drawCrosswalks) {
                for (float kz = cwMinZ; kz <= cwMaxZ; kz += 2.5f) {
                    const float ym0 = sampleNodeHeight(xs[0] + 0.4f, kz) + cwOff;
                    const float ym1 = sampleNodeHeight(xs[0] + 2.4f, kz) + cwOff;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {xs[0] + 0.4f, ym0, kz - 0.42f}, {xs[0] + 2.4f, ym1, kz - 0.42f},
                        {xs[0] + 2.4f, ym1, kz + 0.42f}, {xs[0] + 0.4f, ym0, kz + 0.42f},
                        {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);
                }
            }
            // East Arm (+X)
            if (!n.hasE) {
                emitApronQuad(xs[2], xs[2] + padW, zs[0], zs[1], n.gridY[0][2], n.gridY[1][2], {1,0,0}, false);
                emitApronQuad(xs[2], xs[2] + padW, zs[1], zs[2], n.gridY[1][2], n.gridY[2][2], {1,0,0}, false);
            } else if (drawCrosswalks) {
                for (float kz = cwMinZ; kz <= cwMaxZ; kz += 2.5f) {
                    const float ym0 = sampleNodeHeight(xs[2] - 2.4f, kz) + cwOff;
                    const float ym1 = sampleNodeHeight(xs[2] - 0.4f, kz) + cwOff;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {xs[2] - 2.4f, ym0, kz - 0.42f}, {xs[2] - 0.4f, ym1, kz - 0.42f},
                        {xs[2] - 0.4f, ym1, kz + 0.42f}, {xs[2] - 2.4f, ym0, kz + 0.42f},
                        {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);
                }
            }

            if (n.isRoundabout) {
                // Roundabout Plaza: Central Raised Monument Island + Circulating White Ring + Seamless Curved Outer Sidewalk Aprons
                constexpr int rSectors = 16;
                const float rStep = glm::two_pi<float>() / static_cast<float>(rSectors);
                constexpr float islandR = 6.8f;
                constexpr float islandTopOff = 0.28f;
                constexpr float laneRingR = 11.8f;

                // 1) Central Raised Turf & Stone Curb Island
                for (int s = 0; s < rSectors; ++s) {
                    const float a0 = static_cast<float>(s) * rStep;
                    const float a1 = static_cast<float>(s + 1) * rStep;
                    const glm::vec2 p0(n.centerX + std::sin(a0) * islandR, n.centerZ + std::cos(a0) * islandR);
                    const glm::vec2 p1(n.centerX + std::sin(a1) * islandR, n.centerZ + std::cos(a1) * islandR);
                    const float yC = n.centerY + islandTopOff;
                    const float y0 = sampleNodeHeight(p0.x, p0.y);
                    const float y1 = sampleNodeHeight(p1.x, p1.y);
                    const glm::vec3 cPt(n.centerX, yC, n.centerZ);
                    const glm::vec3 rim0(p0.x, y0 + islandTopOff, p0.y);
                    const glm::vec3 rim1(p1.x, y1 + islandTopOff, p1.y);
                    const glm::vec3 triN = glm::cross(rim0 - cPt, rim1 - cPt);
                    if (triN.y >= 0.0f) {
                        appendTriCCW(staticVerts, staticIndices, cPt, rim0, rim1, {0.5f,0.5f}, {p0.x, p0.y}, {p1.x, p1.y}, 14.0f);
                    } else {
                        appendTriCCW(staticVerts, staticIndices, cPt, rim1, rim0, {0.5f,0.5f}, {p1.x, p1.y}, {p0.x, p0.y}, 14.0f);
                    }
                    const glm::vec3 outDir(std::sin(0.5f * (a0 + a1)), 0.0f, std::cos(0.5f * (a0 + a1)));
                    appendVerticalWall(staticVerts, staticIndices, p0, p1, y0 - 0.06f, y0 + islandTopOff, y1 - 0.06f, y1 + islandTopOff, outDir, 15.0f);
                }

                // Stone central pedestal + commemorative monument obelisk & green-gold ring on plaza center
                const float pedR = 3.2f;
                appendBox(staticVerts, staticIndices,
                          n.centerX - pedR, n.centerY, n.centerZ - pedR,
                          n.centerX + pedR, n.centerY + 0.48f, n.centerZ + pedR,
                          15.0f, 19.0f, false);
                CityInstanceRecord mon;
                mon.worldX = chunk.originX + n.centerX;
                mon.baseY = n.centerY - 1.0f;
                mon.worldZ = chunk.originZ + n.centerZ;
                mon.scale = glm::vec3(3.4f, 14.5f, 3.4f);
                mon.matType = 1.0f;
                mon.colorTint = glm::vec3(0.84f, 0.76f, 0.58f);
                mon.seedPhase = hashToUnitFloat(chunkRng);
                mon.meshId = MESH_TIERED_TOWER;
                mon.minLodTier = 1;
                chunk.instances.push_back(mon);

                // 2) Circulating Dashed White Lane Guide Circle (radius ~11.8 m)
                for (int s = 0; s < rSectors; ++s) {
                    if ((s & 1) == 1) continue;
                    const float a0 = static_cast<float>(s) * rStep;
                    const float a1 = a0 + rStep * 0.75f;
                    const glm::vec2 i0(n.centerX + std::sin(a0) * (laneRingR - 0.16f), n.centerZ + std::cos(a0) * (laneRingR - 0.16f));
                    const glm::vec2 o0(n.centerX + std::sin(a0) * (laneRingR + 0.16f), n.centerZ + std::cos(a0) * (laneRingR + 0.16f));
                    const glm::vec2 o1(n.centerX + std::sin(a1) * (laneRingR + 0.16f), n.centerZ + std::cos(a1) * (laneRingR + 0.16f));
                    const glm::vec2 i1(n.centerX + std::sin(a1) * (laneRingR - 0.16f), n.centerZ + std::cos(a1) * (laneRingR - 0.16f));
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {i0.x, sampleNodeHeight(i0.x, i0.y) + cwOff, i0.y},
                        {o0.x, sampleNodeHeight(o0.x, o0.y) + cwOff, o0.y},
                        {o1.x, sampleNodeHeight(o1.x, o1.y) + cwOff, o1.y},
                        {i1.x, sampleNodeHeight(i1.x, i1.y) + cwOff, i1.y},
                        {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);
                }

                // 3) Four Seamless Corner Curb Sidewalk Spandrels meeting incoming road sidewalks bit-for-bit
                constexpr int cornerSteps = 5;
                for (float sx : { -1.0f, 1.0f }) {
                    for (float sz : { -1.0f, 1.0f }) {
                        const glm::vec2 pInStart(n.centerX + sx * armHalfX, n.centerZ + sz * n.halfD);
                        const glm::vec2 pInCtrl(n.centerX + sx * 12.2f,     n.centerZ + sz * 12.2f);
                        const glm::vec2 pInEnd(n.centerX + sx * n.halfW,    n.centerZ + sz * armHalfZ);

                        const glm::vec2 pOutStart(n.centerX + sx * (armHalfX + padW), n.centerZ + sz * n.halfD);
                        const glm::vec2 pOutCtrl(n.centerX + sx * n.halfW,           n.centerZ + sz * n.halfD);
                        const glm::vec2 pOutEnd(n.centerX + sx * n.halfW,            n.centerZ + sz * (armHalfZ + padW));

                        auto evalBez = [](const glm::vec2& a, const glm::vec2& b, const glm::vec2& c, float t) -> glm::vec2 {
                            const float u = 1.0f - t;
                            return a * (u * u) + b * (2.0f * u * t) + c * (t * t);
                        };
                        for (int cs = 0; cs < cornerSteps; ++cs) {
                            const float t0 = static_cast<float>(cs) / static_cast<float>(cornerSteps);
                            const float t1 = static_cast<float>(cs + 1) / static_cast<float>(cornerSteps);
                            const glm::vec2 in0 = evalBez(pInStart, pInCtrl, pInEnd, t0);
                            const glm::vec2 in1 = evalBez(pInStart, pInCtrl, pInEnd, t1);
                            const glm::vec2 out0 = evalBez(pOutStart, pOutCtrl, pOutEnd, t0);
                            const glm::vec2 out1 = evalBez(pOutStart, pOutCtrl, pOutEnd, t1);

                            const float yi0 = sampleNodeHeight(in0.x, in0.y) + 0.16f;
                            const float yi1 = sampleNodeHeight(in1.x, in1.y) + 0.16f;
                            const float yo0 = sampleNodeHeight(out0.x, out0.y) + 0.16f;
                            const float yo1 = sampleNodeHeight(out1.x, out1.y) + 0.16f;
                            buildGroundQuadFromEnds(staticVerts, staticIndices,
                                {in0.x, yi0, in0.y}, {out0.x, yo0, out0.y},
                                {out1.x, yo1, out1.y}, {in1.x, yi1, in1.y},
                                {in0.x, in0.y}, {out0.x, out0.y}, {out1.x, out1.y}, {in1.x, in1.y}, 13.0f);
                            const glm::vec2 edgeDir = glm::normalize(in1 - in0);
                            glm::vec3 curbNormal(-edgeDir.y, 0.0f, edgeDir.x);
                            if (curbNormal.x * sx + curbNormal.z * sz > 0.0f) {
                                curbNormal = -curbNormal;
                            }
                            appendVerticalWall(staticVerts, staticIndices, in0, in1, yi0 - 0.22f, yi0, yi1 - 0.22f, yi1, curbNormal, 15.0f);
                            appendVerticalWall(staticVerts, staticIndices, out0, out1, yo0 - 1.25f, yo0, yo1 - 1.25f, yo1, -curbNormal, 15.0f);
                        }
                    }
                }
            } else {
                // 4 Sidewalk Corner Quadrants conforming vertex-for-vertex with adjacent road sidewalks
                const float cornerBounds[4][4] = {
                    { xs[0] - padW, xs[0], zs[0] - padW, zs[0] },
                    { xs[2], xs[2] + padW, zs[0] - padW, zs[0] },
                    { xs[2], xs[2] + padW, zs[2], zs[2] + padW },
                    { xs[0] - padW, xs[0], zs[2], zs[2] + padW }
                };
                const float cornerRefY[4] = {
                    n.gridY[0][0], n.gridY[0][2], n.gridY[2][2], n.gridY[2][0]
                };
                for (int ci = 0; ci < 4; ++ci) {
                    const auto& cBox = cornerBounds[ci];
                    const float yc = cornerRefY[ci] + padHeight;
                    const float sb = n.isBridge ? (cornerRefY[ci] - 1.15f)
                                                : (terrain.getHeightAt(chunk.originX + 0.5f * (cBox[0] + cBox[1]),
                                                                       chunk.originZ + 0.5f * (cBox[2] + cBox[3])) - 1.25f);
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {cBox[0], yc, cBox[2]}, {cBox[1], yc, cBox[2]},
                        {cBox[1], yc, cBox[3]}, {cBox[0], yc, cBox[3]},
                        {cBox[0], cBox[2]}, {cBox[1], cBox[2]}, {cBox[1], cBox[3]}, {cBox[0], cBox[3]}, padPart);
                    appendVerticalWall(staticVerts, staticIndices, {cBox[0], cBox[2]}, {cBox[1], cBox[2]}, sb, yc, sb, yc, {0,0,-1}, 15.0f);
                    appendVerticalWall(staticVerts, staticIndices, {cBox[1], cBox[2]}, {cBox[1], cBox[3]}, sb, yc, sb, yc, {1,0,0}, 15.0f);
                    appendVerticalWall(staticVerts, staticIndices, {cBox[1], cBox[3]}, {cBox[0], cBox[3]}, sb, yc, sb, yc, {0,0,1}, 15.0f);
                    appendVerticalWall(staticVerts, staticIndices, {cBox[0], cBox[3]}, {cBox[0], cBox[2]}, sb, yc, sb, yc, {-1,0,0}, 15.0f);
                }

                // Cantilever Traffic Signals at busy urban 3-way & 4-way non-bridge intersections
                if (!n.isBridge && armCount >= 3 && density > 0.34f) {
                    struct SignalCorner { float lx, lz, yaw, phase; };
                    const SignalCorner sigCorners[4] = {
                        { xs[0] - 0.9f, zs[2] + 0.9f,  0.0f,               0.00f },
                        { xs[2] + 0.9f, zs[0] - 0.9f,  glm::pi<float>(),   0.00f },
                        { xs[0] - 0.9f, zs[0] - 0.9f, -glm::half_pi<float>(), 0.52f },
                        { xs[2] + 0.9f, zs[2] + 0.9f,  glm::half_pi<float>(), 0.52f }
                    };
                    for (int sci = 0; sci < 4; ++sci) {
                        const SignalCorner& sc = sigCorners[sci];
                        CityInstanceRecord sig;
                        sig.worldX = chunk.originX + sc.lx;
                        sig.baseY = sampleNodeHeight(sc.lx, sc.lz) + 0.14f;
                        sig.worldZ = chunk.originZ + sc.lz;
                        sig.yawRad = sc.yaw;
                        sig.scale = glm::vec3(7.4f, 6.8f, 1.4f);
                        sig.matType = 12.0f;
                        sig.colorTint = glm::vec3(0.24f, 0.26f, 0.28f);
                        sig.seedPhase = sc.phase;
                        sig.meshId = MESH_TRAFFIC_SIGNAL;
                        sig.minLodTier = 0;
                        chunk.instances.push_back(sig);
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // 3. Populate City Blocks (Skyscrapers, Commercial, Apartments, Houses, Warehouses, Parks)
    // ------------------------------------------------------------------------
    struct BlockBounds {
        float x0, x1, z0, z1;
    };
    std::vector<BlockBounds> blocks;
    blocks.reserve(49);
    // 5 interior blocks between 6 road lines (80..880), each 160x160 m with generous 18 m road setback
    constexpr float kEdgeSetback = 18.0f;
    for (int bz = 0; bz < 5; ++bz) {
        for (int bx = 0; bx < 5; ++bx) {
            blocks.push_back({
                kLineCenters[bx] + kEdgeSetback, kLineCenters[bx + 1] - kEdgeSetback,
                kLineCenters[bz] + kEdgeSetback, kLineCenters[bz + 1] - kEdgeSetback
            });
        }
    }
    // Plus 4 outer perimeter strips (avoiding chunk seams x=0, 960 -> safe 14 m inset from edge & 18 m from road)
    for (int bi = 0; bi < 5; ++bi) {
        blocks.push_back({ 12.0f, 62.0f, kLineCenters[bi] + kEdgeSetback, kLineCenters[bi + 1] - kEdgeSetback });
        blocks.push_back({ 898.0f, 948.0f, kLineCenters[bi] + kEdgeSetback, kLineCenters[bi + 1] - kEdgeSetback });
    }

    struct FootprintRect {
        float x0, x1, z0, z1;
    };
    std::vector<FootprintRect> placedFootprints;
    placedFootprints.reserve(96);

    auto alignsToRoadOrRoundabout = [&](float lx, float lz, float rx, float rz) -> bool {
        // Check strictly against ALL actual curved road segments in this chunk
        for (const CityRoadSegmentData& seg : chunk.roadSegments) {
            const float along = seg.alongZ ? lz : lx;
            const float across = seg.alongZ ? lx : lz;
            const float halfSpanAlong = seg.alongZ ? rz : rx;
            const float halfSpanAcross = seg.alongZ ? rx : rz;
            if (along + halfSpanAlong < seg.startAlong - 4.0f ||
                along - halfSpanAlong > seg.endAlong + 4.0f) {
                continue;
            }
            float segCenter = seg.baseCross;
            float segDeriv = 0.0f;
            evalSegmentCenter(seg, std::clamp(along, seg.startAlong, seg.endAlong), segCenter, segDeriv);
            const float latBoost = std::min(1.42f, std::sqrt(1.0f + segDeriv * segDeriv));
            const float margin = seg.halfWidth * latBoost + seg.sidewalkWidth + 3.2f;
            if (std::abs(across - segCenter) < (margin + halfSpanAcross)) {
                return true;
            }
        }
        // Check strictly against ALL actual shifted intersections & roundabout corners in this chunk
        for (const CityIntersectionNodeData& n : chunk.intersections) {
            const float dx = std::max(0.0f, std::abs(lx - n.centerX) - rx);
            const float dz = std::max(0.0f, std::abs(lz - n.centerZ) - rz);
            const float padR = std::max(n.halfW, n.halfD) + (n.isRoundabout ? 4.2f : 3.0f);
            if (dx * dx + dz * dz < padR * padR) {
                return true;
            }
        }
        // Keep Airport Runway Approach Glidepaths & Bole Overpass Interchange 100% obstacle-free (including half-extents!)
        const double wx = chunk.originX + lx;
        const double wz = chunk.originZ + lz;
        if (wz + rz > -430.0 && wz - rz < -30.0 &&
            ((wx + rx > 860.0 && wx - rx < 1260.0) || (wx + rx > 2700.0 && wx - rx < 3260.0))) {
            return true;
        }
        if (wx + rx > 940.0 && wx - rx < 1260.0 && wz + rz > -880.0 && wz - rz < -40.0) {
            return true; // Entire HAAB Airport West Buffer, Glidepaths & Flyover Interchange Parkland
        }
        return false;
    };

    auto canPlaceFootprint = [&](float lx, float lz, float w, float d, float yawRad, float pad = 1.6f) -> bool {
        const float cy = std::abs(std::cos(yawRad));
        const float sy = std::abs(std::sin(yawRad));
        const float rx = 0.5f * (w * cy + d * sy);
        const float rz = 0.5f * (w * sy + d * cy);
        if (lx - rx < 4.0f || lx + rx > m_chunkWorldSize - 4.0f ||
            lz - rz < 4.0f || lz + rz > m_chunkWorldSize - 4.0f) {
            return false;
        }
        if (insideAirportReserve(lx, lz) || alignsToRoadOrRoundabout(lx, lz, rx, rz)) {
            return false;
        }
        for (const FootprintRect& r : placedFootprints) {
            if ((lx + rx + pad) > r.x0 && (lx - rx - pad) < r.x1 &&
                (lz + rz + pad) > r.z0 && (lz - rz - pad) < r.z1) {
                return false;
            }
        }
        return true;
    };

    auto recordFootprint = [&](float lx, float lz, float w, float d, float yawRad) {
        const float cy = std::abs(std::cos(yawRad));
        const float sy = std::abs(std::sin(yawRad));
        const float rx = 0.5f * (w * cy + d * sy);
        const float rz = 0.5f * (w * sy + d * cy);
        placedFootprints.push_back({ lx - rx, lx + rx, lz - rz, lz + rz });
    };

    auto alignYawToStreet = [](const BlockBounds& blk, float lx, float lz) -> float {
        const float dS = std::abs(blk.z1 - lz);
        const float dN = std::abs(lz - blk.z0);
        const float dE = std::abs(blk.x1 - lx);
        const float dW = std::abs(lx - blk.x0);
        const float m = std::min({ dS, dN, dE, dW });
        if (m == dS) return 0.0f;
        if (m == dN) return glm::pi<float>();
        if (m == dE) return glm::half_pi<float>();
        return -glm::half_pi<float>();
    };

    auto tryPlaceBuilding = [&](float lx, float lz, float w, float d, float heightAboveGround,
                                float yawRad, MeshId meshId, float matType,
                                const glm::vec3& tint, BuildingCategory cat,
                                uint8_t minLod, float seedPhase, float maxAllowedSlope) -> bool {
        if (!canPlaceFootprint(lx, lz, w, d, yawRad)) {
            return false;
        }

        const float hw = w * 0.5f;
        const float hd = d * 0.5f;
        const float cy = std::cos(yawRad);
        const float sy = std::sin(yawRad);

        auto cornerH = [&](float ox, float oz) -> float {
            const double wx = chunk.originX + lx + static_cast<double>(ox * cy + oz * sy);
            const double wz = chunk.originZ + lz + static_cast<double>(-ox * sy + oz * cy);
            return terrain.getHeightAt(wx, wz);
        };

        const float hC = cornerH(0.0f, 0.0f);
        const float h0 = cornerH(-hw, -hd);
        const float h1 = cornerH( hw, -hd);
        const float h2 = cornerH( hw,  hd);
        const float h3 = cornerH(-hw,  hd);

        const float minGround = std::min({ hC, h0, h1, h2, h3 });
        const float maxGround = std::max({ hC, h0, h1, h2, h3 });
        const float groundSpan = maxGround - minGround;
        const float effectiveSlopeCap = std::min(maxAllowedSlope, (cat == BuildingCategory::Skyscraper) ? 12.0f : 9.5f);

        if (minGround < m_waterLevel + 1.0f || maxGround > 138.0f || groundSpan > effectiveSlopeCap) {
            return false;
        }

        // Enforce realistic ICAO HAAB Bole approach corridor height limit along extended 07R/25L & 07L/25R axes
        // so tall Bole/Downtown towers flank north/south while leaving the 3.0 deg ILS glidepath obstacle-free.
        float effectiveHeightAbove = heightAboveGround;
        const double bwx = chunk.originX + lx;
        const double bwz = chunk.originZ + lz;
        if (bwz + hd > -355.0 && bwz - hd < -35.0) {
            double approachDistThr = -1.0;
            if (bwx < 1210.0 && bwx > -2200.0) {
                approachDistThr = 1210.0 - bwx;
            } else if (bwx > 2790.0 && bwx < 6200.0) {
                approachDistThr = bwx - 2790.0;
            }
            if (approachDistThr >= 0.0) {
                const float olsCeilingY = 44.0f + static_cast<float>(approachDistThr) * 0.032f;
                if (maxGround + 6.5f > olsCeilingY) {
                    return false;
                }
                effectiveHeightAbove = std::min(effectiveHeightAbove, olsCeilingY - maxGround);
            }
        }

        // Extend solid foundation skirt cleanly below lowest downhill footprint corner -> ZERO gap!
        const float foundationBaseY = minGround - 2.5f;
        const float roofWorldY = maxGround + effectiveHeightAbove;
        const float totalScaleY = roofWorldY - foundationBaseY;

        trackY(foundationBaseY);
        trackY(roofWorldY);

        CityInstanceRecord rec;
        rec.worldX = chunk.originX + lx;
        rec.baseY = foundationBaseY;
        rec.worldZ = chunk.originZ + lz;
        rec.yawRad = yawRad;
        rec.scale = glm::vec3(w, totalScaleY, d);
        rec.matType = matType;
        rec.colorTint = tint;
        rec.seedPhase = seedPhase;
        rec.meshId = static_cast<uint8_t>(meshId);
        rec.minLodTier = minLod;
        chunk.instances.push_back(rec);

        recordFootprint(lx, lz, w, d, yawRad);

        BuildingCollider bc;
        bc.centerX = rec.worldX;
        bc.centerZ = rec.worldZ;
        bc.minY = foundationBaseY;
        bc.maxY = roofWorldY;
        bc.halfWidth = hw;
        bc.halfDepth = hd;
        bc.cosYaw = cy;
        bc.sinYaw = sy;
        bc.category = cat;
        chunk.colliders.push_back(bc);

        // Tall Skyscrapers get rooftop antennas & pulsing aviation obstacle lights
        if (cat == BuildingCategory::Skyscraper && effectiveHeightAbove > 70.0f && seedPhase > 0.35f) {
            CityInstanceRecord ant;
            ant.worldX = rec.worldX;
            ant.baseY = roofWorldY - 0.4f;
            ant.worldZ = rec.worldZ;
            ant.yawRad = yawRad;
            ant.scale = glm::vec3(4.5f, 12.0f + seedPhase * 14.0f, 4.5f);
            ant.matType = 5.0f;
            ant.colorTint = glm::vec3(0.75f, 0.78f, 0.82f);
            ant.seedPhase = seedPhase;
            ant.meshId = MESH_ANTENNA;
            ant.minLodTier = 1;
            chunk.instances.push_back(ant);
            trackY(ant.baseY + ant.scale.y);
        }
        return true;
    };

    enum class TreeSpecies : uint8_t {
        BroadAcacia = 0,
        Jacaranda = 1,
        HighlandPine = 2,
        Cypress = 3
    };

    auto plantTree = [&](float lx, float lz, float scaleH, uint8_t minLod, float tintSeed,
                         TreeSpecies species = TreeSpecies::BroadAcacia) {
        if (insideAirportReserve(lx, lz) || alignsToRoadOrRoundabout(lx, lz, 4.8f, 4.8f)) return;
        const double wx = chunk.originX + lx;
        const double wz = chunk.originZ + lz;
        const float ty = terrain.getHeightAt(wx, wz);
        if (ty < m_waterLevel + 1.0f || ty > 320.0f) return;
        // Keep sheer granite/basalt cliff escarpments natural: reject steep bare terrain slopes
        const float hx = std::abs(terrain.getHeightAt(wx + 4.0, wz) - terrain.getHeightAt(wx - 4.0, wz)) / 8.0f;
        const float hz = std::abs(terrain.getHeightAt(wx, wz + 4.0) - terrain.getHeightAt(wx, wz - 4.0)) / 8.0f;
        if (std::max(hx, hz) > 0.48f) return;
        for (const BuildingCollider& bc : chunk.colliders) {
            if (bc.category == BuildingCategory::StreetObstacle) continue;
            if (std::abs(wx - bc.centerX) < static_cast<double>(bc.halfWidth) + 2.2 &&
                std::abs(wz - bc.centerZ) < static_cast<double>(bc.halfDepth) + 2.2) {
                return;
            }
        }
        if (coord.cx == -1 && coord.cz == -2) {
            const double streamX = -820.0 + 75.0 * std::sin((wz + 1500.0) * 0.0042);
            if (std::abs(wx - streamX) < 34.0) return;
        }

        CityInstanceRecord tree;
        tree.worldX = wx;
        tree.baseY = ty - 0.55f;
        tree.worldZ = wz;
        tree.yawRad = tintSeed * glm::two_pi<float>();
        tree.matType = 6.0f;
        const float elevTint = std::clamp((ty - 55.0f) / 140.0f, 0.0f, 1.0f);
        if (species == TreeSpecies::Jacaranda) {
            tree.scale = glm::vec3(scaleH * 0.92f, scaleH * 0.88f, scaleH * 0.92f);
            tree.colorTint = glm::mix(glm::vec3(0.34f, 0.22f, 0.46f), glm::vec3(0.46f, 0.30f, 0.56f), tintSeed);
            tree.meshId = MESH_TREE_BROAD;
        } else if (species == TreeSpecies::BroadAcacia) {
            tree.scale = glm::vec3(scaleH * 0.98f, scaleH * 0.84f, scaleH * 0.98f);
            const glm::vec3 lowAcacia = glm::mix(glm::vec3(0.14f, 0.31f, 0.13f), glm::vec3(0.24f, 0.40f, 0.18f), tintSeed);
            const glm::vec3 highOlive = glm::mix(glm::vec3(0.13f, 0.26f, 0.13f), glm::vec3(0.25f, 0.34f, 0.16f), tintSeed);
            tree.colorTint = glm::mix(lowAcacia, highOlive, elevTint);
            tree.meshId = MESH_TREE_BROAD;
        } else if (species == TreeSpecies::Cypress) {
            tree.scale = glm::vec3(scaleH * 0.56f, scaleH * 1.18f, scaleH * 0.56f);
            tree.colorTint = glm::mix(glm::vec3(0.08f, 0.22f, 0.12f), glm::vec3(0.16f, 0.30f, 0.17f), tintSeed);
            tree.meshId = MESH_TREE_CYPRESS;
        } else {
            tree.scale = glm::vec3(scaleH * 0.68f, scaleH, scaleH * 0.68f);
            tree.colorTint = glm::mix(glm::vec3(0.10f, 0.25f, 0.14f), glm::vec3(0.19f, 0.34f, 0.20f), tintSeed);
            tree.meshId = MESH_TREE;
        }
        tree.seedPhase = tintSeed;
        tree.minLodTier = minLod;
        chunk.instances.push_back(tree);
        chunk.treeColliders.push_back(TreeCollider{
            wx,
            wz,
            tree.baseY,
            tree.baseY + tree.scale.y,
            std::max(1.6f, tree.scale.x * 0.42f)
        });
        trackY(tree.baseY);
        trackY(tree.baseY + tree.scale.y);
    };

    auto plantUnderstory = [&](float lx, float lz, float scaleXZ, float scaleH, float tintSeed) {
        if (insideAirportReserve(lx, lz) || alignsToRoadOrRoundabout(lx, lz, 2.4f, 2.4f)) return;
        const double wx = chunk.originX + lx;
        const double wz = chunk.originZ + lz;
        const float ty = terrain.getHeightAt(wx, wz);
        if (ty < m_waterLevel + 0.8f || ty > 250.0f) return;
        const float hx = std::abs(terrain.getHeightAt(wx + 4.0, wz) - terrain.getHeightAt(wx - 4.0, wz)) / 8.0f;
        const float hz = std::abs(terrain.getHeightAt(wx, wz + 4.0) - terrain.getHeightAt(wx, wz - 4.0)) / 8.0f;
        if (std::max(hx, hz) > 0.58f) return;
        if (coord.cx == -1 && coord.cz == -2) {
            const double streamX = -820.0 + 75.0 * std::sin((wz + 1500.0) * 0.0042);
            if (std::abs(wx - streamX) < 28.0) return;
        }
        CityInstanceRecord shrub;
        shrub.worldX = wx;
        shrub.baseY = ty - 0.18f;
        shrub.worldZ = wz;
        shrub.yawRad = tintSeed * glm::two_pi<float>();
        shrub.scale = glm::vec3(scaleXZ, scaleH, scaleXZ);
        shrub.matType = 6.0f;
        shrub.colorTint = glm::mix(glm::vec3(0.18f, 0.38f, 0.14f), glm::vec3(0.32f, 0.46f, 0.18f), tintSeed);
        shrub.seedPhase = tintSeed;
        shrub.meshId = MESH_SHRUB_GRASS;
        shrub.minLodTier = 0;
        chunk.instances.push_back(shrub);
    };

    // Helper: Evaluate block terrain floor & ceiling for plinth-mounted landmarks
    auto computeBlockSpan = [&](const BlockBounds& blk, float& outMinH, float& outMaxH) {
        outMinH = std::numeric_limits<float>::max();
        outMaxH = -std::numeric_limits<float>::max();
        for (float px : { blk.x0, 0.5f * (blk.x0 + blk.x1), blk.x1 }) {
            for (float pz : { blk.z0, 0.5f * (blk.z0 + blk.z1), blk.z1 }) {
                const float h = terrain.getHeightAt(chunk.originX + px, chunk.originZ + pz);
                outMinH = std::min(outMinH, h);
                outMaxH = std::max(outMaxH, h);
            }
        }
    };

    // Helper: Emit terrain-hugging farmland patch safely clear of roads & rivers
    auto emitFarmlandPatch = [&](float fx0, float fx1, float fz0, float fz1) {
        if (alignsToRoadOrRoundabout(0.5f * (fx0 + fx1), 0.5f * (fz0 + fz1),
                                     0.5f * (fx1 - fx0) + 2.0f, 0.5f * (fz1 - fz0) + 2.0f)) {
            return;
        }
        constexpr int fGrid = 5;
        for (int gzF = 0; gzF < fGrid; ++gzF) {
            for (int gxF = 0; gxF < fGrid; ++gxF) {
                const float u0 = static_cast<float>(gxF) / fGrid;
                const float u1 = static_cast<float>(gxF + 1) / fGrid;
                const float v0 = static_cast<float>(gzF) / fGrid;
                const float v1 = static_cast<float>(gzF + 1) / fGrid;
                const float xA = fx0 + u0 * (fx1 - fx0), xB = fx0 + u1 * (fx1 - fx0);
                const float zA = fz0 + v0 * (fz1 - fz0), zB = fz0 + v1 * (fz1 - fz0);
                const float y00 = terrain.getHeightAt(chunk.originX + xA, chunk.originZ + zA) + 0.14f;
                const float y10 = terrain.getHeightAt(chunk.originX + xB, chunk.originZ + zA) + 0.14f;
                const float y11 = terrain.getHeightAt(chunk.originX + xB, chunk.originZ + zB) + 0.14f;
                const float y01 = terrain.getHeightAt(chunk.originX + xA, chunk.originZ + zB) + 0.14f;
                if (std::min({ y00, y10, y11, y01 }) < m_waterLevel + 0.8f) continue;
                buildGroundQuadFromEnds(staticVerts, staticIndices,
                    {xA, y00, zA}, {xB, y10, zA}, {xB, y11, zB}, {xA, y01, zB},
                    {xA, zA}, {xB, zA}, {xB, zB}, {xA, zB}, 23.0f);
            }
        }
    };

    const MacroEnvZone chunkMainZone = classifyWorldZone(chunkCenterX, chunkCenterZ, terrain);
    const bool isPureWildsChunk = (density <= 0.14f) ||
                                  (chunkMainZone == MacroEnvZone::EntotoForest) ||
                                  (chunkMainZone == MacroEnvZone::MountainWilds);

    auto blockHasAdjacentRoad = [&](size_t blockIdx) -> bool {
        if (blockIdx < 25u) {
            const int bx = static_cast<int>(blockIdx % 5u);
            const int bz = static_cast<int>(blockIdx / 5u);
            return queryChunkEdge(baseGx + bx,     baseGz + bz,     baseGx + bx + 1, baseGz + bz) ||
                   queryChunkEdge(baseGx + bx,     baseGz + bz + 1, baseGx + bx + 1, baseGz + bz + 1) ||
                   queryChunkEdge(baseGx + bx,     baseGz + bz,     baseGx + bx,     baseGz + bz + 1) ||
                   queryChunkEdge(baseGx + bx + 1, baseGz + bz,     baseGx + bx + 1, baseGz + bz + 1);
        }
        const size_t stripOff = blockIdx - 25u;
        const int bz = static_cast<int>(stripOff / 2u);
        const bool westSide = (stripOff % 2u) == 0u;
        const int gxEdge = westSide ? 0 : 5;
        return queryChunkEdge(baseGx + gxEdge, baseGz + bz, baseGx + gxEdge, baseGz + bz + 1);
    };

    if (!isPureWildsChunk || (coord.cx == -1 && coord.cz == -2)) {
        for (size_t bi = 0; bi < blocks.size(); ++bi) {
            const BlockBounds& blk = blocks[bi];
            const float bw = blk.x1 - blk.x0;
            const float bd = blk.z1 - blk.z0;
            const float bcx = (blk.x0 + blk.x1) * 0.5f;
            const float bcz = (blk.z0 + blk.z1) * 0.5f;
            if (insideAirportReserve(bcx, bcz)) continue;
            if (coord.cx == 1 && coord.cz == -1 && bcx < 245.0f) continue; // Keep HAAB West glidepath & Interchange landscaped/clear

            const float blockRoll = hashToUnitFloat(chunkRng);
            const bool isEdgeStrip = (bw < 65.0f);

            const double blkWorldX = chunk.originX + bcx;
            const double blkWorldZ = chunk.originZ + bcz;
            const MacroEnvZone blkZone = classifyWorldZone(blkWorldX, blkWorldZ, terrain);
            const bool isBoleDistrict = (blkZone == MacroEnvZone::Bole);

            // Keep neighborhoods anchored cleanly to connected flat roads; convert unroaded hill/rural blocks to nature
            const bool isHeroBlock = (!isEdgeStrip && coord.cx == -1 && coord.cz == -1 && (bi == 2u || bi == 3u));
            const bool hasRoadAccess = isHeroBlock || blockHasAdjacentRoad(bi);
            if (!hasRoadAccess || blkZone == MacroEnvZone::EntotoForest || blkZone == MacroEnvZone::MountainWilds ||
                blkZone == MacroEnvZone::Countryside) {
                float blkMinH = 0.0f, blkMaxH = 0.0f;
                computeBlockSpan(blk, blkMinH, blkMaxH);
                if (!isEdgeStrip && blkZone == MacroEnvZone::Countryside && (blkMaxH - blkMinH) < 4.5f && blockRoll < 0.34f) {
                    emitFarmlandPatch(blk.x0 + 12.0f, blk.x1 - 12.0f, blk.z0 + 12.0f, blk.z1 - 12.0f);
                }
                const bool isForestFoothill = (blkZone == MacroEnvZone::EntotoForest);
                const float organicBias = 0.5f + 0.5f * std::sin(static_cast<float>(blkWorldX * 0.0042 + blkWorldZ * 0.0031));
                const int treeCount = isForestFoothill
                    ? static_cast<int>(18.0f + organicBias * 26.0f)
                    : static_cast<int>(5.0f + organicBias * 6.0f);
                for (int t = 0; t < treeCount; ++t) {
                    const float tx = blk.x0 + 6.0f + hashToUnitFloat(chunkRng) * std::max(8.0f, bw - 12.0f);
                    const float tz = blk.z0 + 6.0f + hashToUnitFloat(chunkRng) * std::max(8.0f, bd - 12.0f);
                    const TreeSpecies sp = isForestFoothill
                        ? (((t % 7) == 0) ? TreeSpecies::Cypress : (((t % 3) == 0) ? TreeSpecies::HighlandPine : TreeSpecies::BroadAcacia))
                        : TreeSpecies::BroadAcacia;
                    plantTree(tx, tz, 8.2f + hashToUnitFloat(chunkRng) * 9.5f, (t % 2 == 0) ? 1 : 0, hashToUnitFloat(chunkRng), sp);
                }
                if (isForestFoothill) {
                    for (int b = 0; b < 12; ++b) {
                        const float bx = blk.x0 + 6.0f + hashToUnitFloat(chunkRng) * std::max(8.0f, bw - 12.0f);
                        const float bz = blk.z0 + 6.0f + hashToUnitFloat(chunkRng) * std::max(8.0f, bd - 12.0f);
                        plantUnderstory(bx, bz, 3.0f + hashToUnitFloat(chunkRng) * 2.5f,
                                        1.6f + hashToUnitFloat(chunkRng) * 1.5f, hashToUnitFloat(chunkRng));
                    }
                }
                continue;
            }

            const double hubWorldX = (static_cast<double>(plan.hubCx) + 0.5) * static_cast<double>(m_chunkWorldSize);
            const double hubWorldZ = (static_cast<double>(plan.hubCz) + 0.5) * static_cast<double>(m_chunkWorldSize);
            const float distToHubKm = static_cast<float>(std::hypot(blkWorldX - hubWorldX, blkWorldZ - hubWorldZ)) / 1000.0f;
            const float localIntensity = std::clamp(1.0f - distToHubKm / 2.6f, 0.08f, 1.0f);

            // ----------------------------------------------------------------
            // Signature Addis Ababa Hero Landmarks (strictly organized by block)
            // ----------------------------------------------------------------
            if (!isEdgeStrip && coord.cx == -1 && coord.cz == -1) {
                // Landmark A: MESKEL SQUARE (block bx=2, bz=0 -> center -480, -800)
                if (bi == 2u) {
                    float minH = 0.0f, maxH = 0.0f;
                    computeBlockSpan(blk, minH, maxH);
                    const float plazaY = std::max(maxH + 0.55f, m_waterLevel + 3.0f);
                    const float baseH = minH - 3.5f;
                    appendBox(staticVerts, staticIndices, blk.x0, baseH, blk.z0, blk.x1, plazaY, blk.z1, 15.0f, 19.0f, false);
                    trackY(baseH);
                    trackY(plazaY + 28.0f);

                    const float esY = plazaY + 0.05f;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - 42.0f, esY, bcz - 24.0f}, {bcx + 42.0f, esY, bcz - 24.0f},
                        {bcx + 42.0f, esY, bcz + 46.0f}, {bcx - 42.0f, esY, bcz + 46.0f},
                        {0,0}, {6,0}, {6,6}, {0,6}, 14.0f);
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - 28.0f, esY + 0.04f, bcz - 12.0f}, {bcx + 28.0f, esY + 0.04f, bcz - 12.0f},
                        {bcx + 28.0f, esY + 0.04f, bcz + 34.0f}, {bcx - 28.0f, esY + 0.04f, bcz + 34.0f},
                        {0,0}, {4,0}, {4,4}, {0,4}, 19.0f);
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - 14.0f, esY + 0.08f, bcz}, {bcx + 14.0f, esY + 0.08f, bcz},
                        {bcx + 14.0f, esY + 0.08f, bcz + 22.0f}, {bcx - 14.0f, esY + 0.08f, bcz + 22.0f},
                        {0,0}, {2,0}, {2,2}, {0,2}, 20.0f);

                    for (int step = 0; step < 6; ++step) {
                        const float f = static_cast<float>(step);
                        const float spanX = 56.0f - f * 2.5f;
                        const float zFront = bcz - 26.0f - f * 5.2f;
                        const float zBack = zFront - 5.0f;
                        const float stepTopY = plazaY + 1.4f + f * 1.45f;
                        appendBox(staticVerts, staticIndices,
                                  bcx - spanX, plazaY, zBack,
                                  bcx + spanX, stepTopY, zFront,
                                  15.0f, 19.0f, false);
                    }

                    CityInstanceRecord obelisk;
                    obelisk.worldX = blkWorldX;
                    obelisk.baseY = baseH;
                    obelisk.worldZ = blkWorldZ - 46.0;
                    obelisk.scale = glm::vec3(9.5f, (plazaY + 34.0f) - baseH, 9.5f);
                    obelisk.matType = 1.0f;
                    obelisk.colorTint = glm::vec3(0.84f, 0.74f, 0.54f);
                    obelisk.seedPhase = 0.25f;
                    obelisk.meshId = MESH_TIERED_TOWER;
                    obelisk.minLodTier = 2;
                    chunk.instances.push_back(obelisk);

                    BuildingCollider obCol;
                    obCol.centerX = obelisk.worldX;
                    obCol.centerZ = obelisk.worldZ;
                    obCol.minY = baseH;
                    obCol.maxY = plazaY + 34.0f;
                    obCol.halfWidth = 4.8f;
                    obCol.halfDepth = 4.8f;
                    chunk.colliders.push_back(obCol);

                    for (float mx : { -46.0f, 46.0f }) {
                        CityInstanceRecord lamp;
                        lamp.worldX = blkWorldX + static_cast<double>(mx);
                        lamp.baseY = plazaY;
                        lamp.worldZ = blkWorldZ + 28.0;
                        lamp.yawRad = (mx < 0.0f) ? glm::half_pi<float>() : -glm::half_pi<float>();
                        lamp.scale = glm::vec3(1.8f, 18.0f, 1.8f);
                        lamp.matType = 7.0f;
                        lamp.colorTint = glm::vec3(0.32f, 0.34f, 0.36f);
                        lamp.seedPhase = 0.5f;
                        lamp.meshId = MESH_STREETLIGHT;
                        lamp.minLodTier = 1;
                        chunk.instances.push_back(lamp);
                    }
                    continue;
                }

                // Landmark B: ADDIS ABABA STADIUM (block bx=3, bz=0 -> center -320, -800)
                if (bi == 3u) {
                    float minH = 0.0f, maxH = 0.0f;
                    computeBlockSpan(blk, minH, maxH);
                    const float stadY = std::max(maxH + 0.55f, m_waterLevel + 3.0f);
                    const float baseH = minH - 3.5f;
                    appendBox(staticVerts, staticIndices, blk.x0, baseH, blk.z0, blk.x1, stadY, blk.z1, 15.0f, 19.0f, false);
                    trackY(baseH);
                    trackY(stadY + 38.0f);

                    const float trY = stadY + 0.06f;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - 52.0f, trY, bcz - 34.0f}, {bcx + 52.0f, trY, bcz - 34.0f},
                        {bcx + 52.0f, trY, bcz + 34.0f}, {bcx - 52.0f, trY, bcz + 34.0f},
                        {0,0}, {8,0}, {8,6}, {0,6}, 18.0f);

                    const float pfY = stadY + 0.12f;
                    const float pw = 38.0f, pd = 23.0f;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - pw, pfY, bcz - pd}, {bcx + pw, pfY, bcz - pd},
                        {bcx + pw, pfY, bcz + pd}, {bcx - pw, pfY, bcz + pd},
                        {0,0}, {8,0}, {8,5}, {0,5}, 21.0f);

                    const float lnY = pfY + 0.04f;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - pw + 1.5f, lnY, bcz - pd + 1.5f}, {bcx + pw - 1.5f, lnY, bcz - pd + 1.5f},
                        {bcx + pw - 1.5f, lnY, bcz - pd + 2.3f}, {bcx - pw + 1.5f, lnY, bcz - pd + 2.3f},
                        {0,0},{1,0},{1,1},{0,1}, 12.0f);
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - pw + 1.5f, lnY, bcz + pd - 2.3f}, {bcx + pw - 1.5f, lnY, bcz + pd - 2.3f},
                        {bcx + pw - 1.5f, lnY, bcz + pd - 1.5f}, {bcx - pw + 1.5f, lnY, bcz + pd - 1.5f},
                        {0,0},{1,0},{1,1},{0,1}, 12.0f);
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - 0.45f, lnY, bcz - pd + 1.5f}, {bcx + 0.45f, lnY, bcz - pd + 1.5f},
                        {bcx + 0.45f, lnY, bcz + pd - 1.5f}, {bcx - 0.45f, lnY, bcz + pd - 1.5f},
                        {0,0},{1,0},{1,1},{0,1}, 12.0f);
                    for (float bxSign : { -1.0f, 1.0f }) {
                        const float goalX = bcx + bxSign * (pw - 2.0f);
                        const float boxX  = bcx + bxSign * (pw - 11.0f);
                        buildGroundQuadFromEnds(staticVerts, staticIndices,
                            {std::min(goalX, boxX), lnY, bcz - 10.0f}, {std::max(goalX, boxX), lnY, bcz - 10.0f},
                            {std::max(goalX, boxX), lnY, bcz - 9.2f},  {std::min(goalX, boxX), lnY, bcz - 9.2f},
                            {0,0},{1,0},{1,1},{0,1}, 12.0f);
                        buildGroundQuadFromEnds(staticVerts, staticIndices,
                            {std::min(goalX, boxX), lnY, bcz + 9.2f},  {std::max(goalX, boxX), lnY, bcz + 9.2f},
                            {std::max(goalX, boxX), lnY, bcz + 10.0f}, {std::min(goalX, boxX), lnY, bcz + 10.0f},
                            {0,0},{1,0},{1,1},{0,1}, 12.0f);
                    }

                    for (int tier = 0; tier < 3; ++tier) {
                        const float tf = static_cast<float>(tier);
                        const float th = stadY + 3.2f + tf * 3.4f;
                        const float d = 4.2f;
                        const float zInN = bcz - 35.0f - tf * d;
                        const float zInS = bcz + 35.0f + tf * d;
                        const float xInW = bcx - 53.0f - tf * d;
                        const float xInE = bcx + 53.0f + tf * d;
                        appendBox(staticVerts, staticIndices, bcx - 53.0f, stadY, zInN - d, bcx + 53.0f, th, zInN, 15.0f, 13.0f, false);
                        appendBox(staticVerts, staticIndices, bcx - 53.0f, stadY, zInS, bcx + 53.0f, th, zInS + d, 15.0f, 13.0f, false);
                        appendBox(staticVerts, staticIndices, xInW - d, stadY, bcz - 35.0f, xInW, th, bcz + 35.0f, 15.0f, 13.0f, false);
                        appendBox(staticVerts, staticIndices, xInE, stadY, bcz - 35.0f, xInE + d, th, bcz + 35.0f, 15.0f, 13.0f, false);
                    }
                    appendBox(staticVerts, staticIndices, bcx - 62.0f, stadY + 13.8f, bcz - 36.0f, bcx - 49.0f, stadY + 15.0f, bcz + 36.0f, 15.0f, 15.0f, true);
                    appendBox(staticVerts, staticIndices, bcx - 60.0f, stadY + 15.0f, bcz - 32.0f, bcx - 59.0f, stadY + 15.6f, bcz + 32.0f, 17.0f, 17.0f, false);

                    BuildingCollider stCol;
                    stCol.centerX = blkWorldX;
                    stCol.centerZ = blkWorldZ;
                    stCol.minY = baseH;
                    stCol.maxY = stadY + 15.5f;
                    stCol.halfWidth = 60.0f;
                    stCol.halfDepth = 45.0f;
                    chunk.colliders.push_back(stCol);

                    for (float fx : { -54.0f, 54.0f }) {
                        for (float fz : { -38.0f, 38.0f }) {
                            CityInstanceRecord flood;
                            flood.worldX = blkWorldX + static_cast<double>(fx);
                            flood.baseY = stadY + 8.0f;
                            flood.worldZ = blkWorldZ + static_cast<double>(fz);
                            flood.yawRad = std::atan2(-fx, -fz);
                            flood.scale = glm::vec3(2.4f, 26.0f, 2.4f);
                            flood.matType = 7.0f;
                            flood.colorTint = glm::vec3(0.45f, 0.48f, 0.52f);
                            flood.seedPhase = 0.2f;
                            flood.meshId = MESH_STREETLIGHT;
                            flood.minLodTier = 2;
                            chunk.instances.push_back(flood);
                        }
                    }
                    continue;
                }

                // Landmark C: CBE-INSPIRED DOWNTOWN HQ TOWER (block bx=1, bz=1 -> -640, -640)
                if (bi == 6u) {
                    tryPlaceBuilding(bcx, bcz, 42.0f, 42.0f, 212.0f, 0.0f, MESH_TIERED_TOWER, 0.0f,
                                     {0.46f, 0.62f, 0.78f}, BuildingCategory::Skyscraper, 2, 0.72f, 15.0f);
                    for (float dx : { -38.0f, 38.0f }) {
                        for (float dz : { -38.0f, 38.0f }) {
                            plantTree(bcx + dx, bcz + dz, 11.5f, 1, 0.4f, TreeSpecies::BroadAcacia);
                        }
                    }
                    continue;
                }

                // Landmark D: AFRICAN UNION (AU) CONFERENCE DOME & TOWER (block bx=1, bz=2 -> -640, -480)
                if (bi == 11u) {
                    float minH = 0.0f, maxH = 0.0f;
                    computeBlockSpan(blk, minH, maxH);
                    const float auY = std::max(maxH + 0.4f, m_waterLevel + 2.5f);
                    const float baseH = minH - 3.5f;
                    appendBox(staticVerts, staticIndices, blk.x0, baseH, blk.z0, blk.x1, auY, blk.z1, 15.0f, 19.0f, false);
                    trackY(baseH);

                    CityInstanceRecord auDome;
                    auDome.worldX = blkWorldX - 24.0;
                    auDome.baseY = baseH;
                    auDome.worldZ = blkWorldZ;
                    auDome.scale = glm::vec3(54.0f, (auY + 34.0f) - baseH, 54.0f);
                    auDome.matType = 1.0f;
                    auDome.colorTint = glm::vec3(0.84f, 0.74f, 0.52f);
                    auDome.seedPhase = 0.62f;
                    auDome.meshId = MESH_DOME_HALL;
                    auDome.minLodTier = 2;
                    chunk.instances.push_back(auDome);

                    BuildingCollider dCol;
                    dCol.centerX = auDome.worldX;
                    dCol.centerZ = auDome.worldZ;
                    dCol.minY = baseH;
                    dCol.maxY = auY + 34.0f;
                    dCol.halfWidth = 26.0f;
                    dCol.halfDepth = 26.0f;
                    chunk.colliders.push_back(dCol);

                    tryPlaceBuilding(bcx + 30.0f, bcz, 32.0f, 28.0f, 146.0f, 0.0f, MESH_TIERED_TOWER, 0.0f,
                                     {0.76f, 0.68f, 0.52f}, BuildingCategory::Skyscraper, 2, 0.88f, 15.0f);
                    continue;
                }
            }

            // Landmark E: ENTOTO SANCTUARY & LOOKOUT COMPLEX (-480, -1280)
            if (!isEdgeStrip && coord.cx == -1 && coord.cz == -2 && bi == 17u) {
                float minH = 0.0f, maxH = 0.0f;
                computeBlockSpan(blk, minH, maxH);
                if (maxH > m_waterLevel + 2.0f) {
                    const float entY = maxH + 0.45f;
                    const float baseH = minH - 3.5f;
                    appendBox(staticVerts, staticIndices, blk.x0, baseH, blk.z0, blk.x1, entY, blk.z1, 15.0f, 19.0f, false);

                    CityInstanceRecord sanctuary;
                    sanctuary.worldX = blkWorldX;
                    sanctuary.baseY = baseH;
                    sanctuary.worldZ = blkWorldZ;
                    sanctuary.scale = glm::vec3(38.0f, (entY + 26.0f) - baseH, 38.0f);
                    sanctuary.matType = 2.0f;
                    sanctuary.colorTint = glm::vec3(0.88f, 0.82f, 0.68f);
                    sanctuary.seedPhase = 0.15f;
                    sanctuary.meshId = MESH_DOME_HALL;
                    sanctuary.minLodTier = 2;
                    chunk.instances.push_back(sanctuary);

                    BuildingCollider sCol;
                    sCol.centerX = sanctuary.worldX;
                    sCol.centerZ = sanctuary.worldZ;
                    sCol.minY = baseH;
                    sCol.maxY = entY + 26.0f;
                    sCol.halfWidth = 18.0f;
                    sCol.halfDepth = 18.0f;
                    chunk.colliders.push_back(sCol);

                    for (int t = 0; t < 24; ++t) {
                        const float tx = blk.x0 + 8.0f + hashToUnitFloat(chunkRng) * (bw - 16.0f);
                        const float tz = blk.z0 + 8.0f + hashToUnitFloat(chunkRng) * (bd - 16.0f);
                        if (std::hypot(tx - bcx, tz - bcz) < 25.0f) continue;
                        plantTree(tx, tz, 11.0f + hashToUnitFloat(chunkRng) * 7.0f, 1, hashToUnitFloat(chunkRng),
                                  (t % 2 == 0) ? TreeSpecies::BroadAcacia : TreeSpecies::HighlandPine);
                    }
                    continue;
                }
            }

            // Helper: Build paved commercial parking pad + painted parking bays + stationary cars
            auto buildParkingBayArea = [&](float px0, float px1, float pz0, float pz1, bool orientZ) {
                float pMin = std::numeric_limits<float>::max();
                float pMax = -std::numeric_limits<float>::max();
                for (float sx : { px0, px1 }) {
                    for (float sz : { pz0, pz1 }) {
                        const float h = terrain.getHeightAt(chunk.originX + sx, chunk.originZ + sz);
                        pMin = std::min(pMin, h);
                        pMax = std::max(pMax, h);
                    }
                }
                if (pMin < m_waterLevel + 1.2f || (pMax - pMin) > 8.5f) return;

                const float padY = pMax + 0.32f;
                const float floorY = pMin - 1.8f;
                appendBox(staticVerts, staticIndices, px0, floorY, pz0, px1, padY, pz1, 15.0f, 22.0f, false);
                recordFootprint(0.5f * (px0 + px1), 0.5f * (pz0 + pz1), (px1 - px0), (pz1 - pz0), 0.0f);

                const float lineY = padY + 0.04f;
                int slotIdx = 0;
                for (float sx = px0 + 4.0f; sx <= px1 - 4.0f; sx += 4.2f) {
                    const float zMid = 0.5f * (pz0 + pz1);
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {sx - 0.12f, lineY, zMid - 6.0f}, {sx + 0.12f, lineY, zMid - 6.0f},
                        {sx + 0.12f, lineY, zMid + 6.0f}, {sx - 0.12f, lineY, zMid + 6.0f},
                        {0,0}, {1,0}, {1,1}, {0,1}, 12.0f);
                    if ((slotIdx % 2 == 0) && (hashToUnitFloat(chunkRng) > 0.35f)) {
                        CityInstanceRecord pCar;
                        pCar.worldX = chunk.originX + sx + 2.1f;
                        pCar.baseY = padY + 0.02f;
                        pCar.worldZ = chunk.originZ + zMid + ((slotIdx % 4 == 0) ? -2.8f : 2.8f);
                        pCar.yawRad = orientZ ? ((slotIdx % 4 == 0) ? 0.0f : glm::pi<float>()) : glm::half_pi<float>();
                        pCar.scale = glm::vec3(2.1f, 1.55f, 4.5f);
                        pCar.matType = 8.0f;
                        pCar.colorTint = (slotIdx % 3 == 0) ? glm::vec3(0.18f, 0.45f, 0.82f) : glm::vec3(0.82f, 0.84f, 0.88f);
                        pCar.seedPhase = hashToUnitFloat(chunkRng);
                        pCar.meshId = MESH_CAR;
                        pCar.minLodTier = 0;
                        chunk.instances.push_back(pCar);
                    }
                    ++slotIdx;
                }
            };

            // ----------------------------------------------------------------
            // ENVIRONMENT 1: Separate Forest & Entoto Mountains (no city blocks!)
            // ----------------------------------------------------------------
            if (blkZone == MacroEnvZone::EntotoForest || blkZone == MacroEnvZone::MountainWilds) {
                if (!isEdgeStrip) {
                    // Coherent grove density wave creates natural forest copses & open highland meadows
                    const float groveWave = 0.5f + 0.5f *
                        std::sin(static_cast<float>(chunk.originX + bcx) * 0.0085f + 0.7f) *
                        std::cos(static_cast<float>(chunk.originZ + bcz) * 0.0092f - 1.1f);
                    const int baseCount = (blkZone == MacroEnvZone::EntotoForest) ? 76 : 30;
                    const int treeCount = std::max(8, static_cast<int>(std::round(baseCount * (0.35f + 0.95f * groveWave))));
                    const float groveCenterX = blk.x0 + bw * (0.25f + 0.5f * hashToUnitFloat(chunkRng));
                    const float groveCenterZ = blk.z0 + bd * (0.25f + 0.5f * hashToUnitFloat(chunkRng));
                    for (int t = 0; t < treeCount; ++t) {
                        float tx = blk.x0 + 4.0f + hashToUnitFloat(chunkRng) * (bw - 8.0f);
                        float tz = blk.z0 + 4.0f + hashToUnitFloat(chunkRng) * (bd - 8.0f);
                        if ((t % 3) != 0) {
                            // Cluster two-thirds of saplings naturally into copses around focal grove pockets
                            tx = std::clamp(tx * 0.45f + groveCenterX * 0.55f + (hashToUnitFloat(chunkRng) - 0.5f) * 32.0f, blk.x0 + 4.0f, blk.x1 - 4.0f);
                            tz = std::clamp(tz * 0.45f + groveCenterZ * 0.55f + (hashToUnitFloat(chunkRng) - 0.5f) * 32.0f, blk.z0 + 4.0f, blk.z1 - 4.0f);
                        }
                        const float ts = 8.5f + hashToUnitFloat(chunkRng) * 11.5f;
                        const TreeSpecies sp = ((t % 6) == 0)
                            ? TreeSpecies::Cypress
                            : (((t % 5) < 3) ? TreeSpecies::BroadAcacia : TreeSpecies::HighlandPine);
                        plantTree(tx, tz, ts, (t % 2 == 0) ? 1 : 0, hashToUnitFloat(chunkRng), sp);
                    }
                    for (int s = 0; s < 18; ++s) {
                        const float sx = blk.x0 + 4.0f + hashToUnitFloat(chunkRng) * (bw - 8.0f);
                        const float sz = blk.z0 + 4.0f + hashToUnitFloat(chunkRng) * (bd - 8.0f);
                        plantUnderstory(sx, sz, 2.8f + hashToUnitFloat(chunkRng) * 2.2f,
                                        1.6f + hashToUnitFloat(chunkRng) * 1.4f, hashToUnitFloat(chunkRng));
                    }
                }
                continue;
            }

            // ----------------------------------------------------------------
            // ENVIRONMENT 2: Countryside Transition (Agricultural fields, Tukuls & Farms)
            // ----------------------------------------------------------------
            if (blkZone == MacroEnvZone::Countryside) {
                if (!isEdgeStrip) {
                    emitFarmlandPatch(blk.x0 + 4.0f, blk.x1 - 4.0f, blk.z0 + 4.0f, blk.z1 - 4.0f);
                    if (blockRoll < 0.45f) {
                        // Cluster of traditional Ethiopian countryside Tukul homesteads + small barn
                        for (int ti = 0; ti < 3; ++ti) {
                            const float tx = bcx - 28.0f + static_cast<float>(ti) * 28.0f;
                            const float tz = bcz + ((ti == 1) ? -22.0f : 18.0f);
                            tryPlaceBuilding(tx, tz, 11.5f, 11.5f, 7.6f, alignYawToStreet(blk, tx, tz),
                                             MESH_TUKUL_HOUSE, 22.0f, {0.82f, 0.72f, 0.58f},
                                             BuildingCategory::Residential, 0, hashToUnitFloat(chunkRng), 9.5f);
                        }
                    }
                    for (int t = 0; t < 10; ++t) {
                        const float tx = blk.x0 + 6.0f + hashToUnitFloat(chunkRng) * (bw - 12.0f);
                        const float tz = blk.z0 + 6.0f + hashToUnitFloat(chunkRng) * (bd - 12.0f);
                        plantTree(tx, tz, 9.0f + hashToUnitFloat(chunkRng) * 5.0f, 1, hashToUnitFloat(chunkRng),
                                  (t % 4 == 0) ? TreeSpecies::Cypress : TreeSpecies::BroadAcacia);
                    }
                    for (int s = 0; s < 10; ++s) {
                        const float sx = blk.x0 + 6.0f + hashToUnitFloat(chunkRng) * (bw - 12.0f);
                        const float sz = blk.z0 + 6.0f + hashToUnitFloat(chunkRng) * (bd - 12.0f);
                        plantUnderstory(sx, sz, 2.5f + hashToUnitFloat(chunkRng) * 2.0f,
                                        1.4f + hashToUnitFloat(chunkRng) * 1.2f, hashToUnitFloat(chunkRng));
                    }
                }
                continue;
            }

            // ----------------------------------------------------------------
            // ENVIRONMENT 3: Urban Blocks (Downtown / Bole / Residential)
            // Keep urban high-rises & compounds strictly in roaded, gentle valley blocks
            // ----------------------------------------------------------------
            if (chunk.roadSegments.empty() || terrain.getHeightAt(blkWorldX, blkWorldZ) > 132.0f) {
                if (!isEdgeStrip) {
                    for (int t = 0; t < 18; ++t) {
                        const float tx = blk.x0 + 8.0f + hashToUnitFloat(chunkRng) * (bw - 16.0f);
                        const float tz = blk.z0 + 8.0f + hashToUnitFloat(chunkRng) * (bd - 16.0f);
                        plantTree(tx, tz, 9.0f + hashToUnitFloat(chunkRng) * 8.0f, 1, hashToUnitFloat(chunkRng),
                                  (t % 3 == 0) ? TreeSpecies::HighlandPine : TreeSpecies::BroadAcacia);
                    }
                }
                continue;
            }

            // 1) Manicured Urban Parks, Travertine Garden Plazas, Benches & Flowering Trees
            if (blockRoll < 0.13f && !isEdgeStrip) {
                const float hPark = terrain.getHeightAt(blkWorldX, blkWorldZ);
                if (hPark > m_waterLevel + 1.0f && hPark < 165.0f) {
                    constexpr int pGrid = 4;
                    for (int gzP = 0; gzP < pGrid; ++gzP) {
                        for (int gxP = 0; gxP < pGrid; ++gxP) {
                            const float u0 = static_cast<float>(gxP) / pGrid;
                            const float u1 = static_cast<float>(gxP + 1) / pGrid;
                            const float v0 = static_cast<float>(gzP) / pGrid;
                            const float v1 = static_cast<float>(gzP + 1) / pGrid;
                            const float xA = blk.x0 + u0 * bw, xB = blk.x0 + u1 * bw;
                            const float zA = blk.z0 + v0 * bd, zB = blk.z0 + v1 * bd;
                            const float y00 = terrain.getHeightAt(chunk.originX + xA, chunk.originZ + zA) + 0.22f;
                            const float y10 = terrain.getHeightAt(chunk.originX + xB, chunk.originZ + zA) + 0.22f;
                            const float y11 = terrain.getHeightAt(chunk.originX + xB, chunk.originZ + zB) + 0.22f;
                            const float y01 = terrain.getHeightAt(chunk.originX + xA, chunk.originZ + zB) + 0.22f;
                            buildGroundQuadFromEnds(staticVerts, staticIndices,
                                {xA, y00, zA}, {xB, y10, zA}, {xB, y11, zB}, {xA, y01, zB},
                                {u0 * 10.0f, v0 * 10.0f}, {u1 * 10.0f, v0 * 10.0f},
                                {u1 * 10.0f, v1 * 10.0f}, {u0 * 10.0f, v1 * 10.0f}, 14.0f);
                        }
                    }
                    // Natural Sandstone Courtyard & Cross Garden Walk (instead of stark red box)
                    const float cY = hPark + 0.26f;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - 14.0f, cY, bcz - 14.0f}, {bcx + 14.0f, cY, bcz - 14.0f},
                        {bcx + 14.0f, cY, bcz + 14.0f}, {bcx - 14.0f, cY, bcz + 14.0f},
                        {0,0},{6,0},{6,6},{0,6}, 19.0f);
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {bcx - 2.4f, cY - 0.01f, blk.z0 + 4.0f}, {bcx + 2.4f, cY - 0.01f, blk.z0 + 4.0f},
                        {bcx + 2.4f, cY - 0.01f, blk.z1 - 4.0f}, {bcx - 2.4f, cY - 0.01f, blk.z1 - 4.0f},
                        {0,0},{2,0},{2,24},{0,24}, 13.0f);
                    // Park Timber Benches lining the central garden walk
                    for (float bxOff : { -18.0f, 18.0f }) {
                        CityInstanceRecord bench;
                        bench.worldX = chunk.originX + bcx + bxOff;
                        bench.baseY = terrain.getHeightAt(bench.worldX, blkWorldZ) + 0.16f;
                        bench.worldZ = blkWorldZ;
                        bench.yawRad = (bxOff < 0.0f) ? glm::half_pi<float>() : -glm::half_pi<float>();
                        bench.scale = glm::vec3(2.8f, 1.2f, 1.0f);
                        bench.matType = 16.0f;
                        bench.colorTint = {0.58f, 0.36f, 0.18f};
                        bench.meshId = MESH_PARK_BENCH;
                        bench.minLodTier = 0;
                        chunk.instances.push_back(bench);
                    }
                    for (int t = 0; t < 18; ++t) {
                        const float tx = blk.x0 + 8.0f + hashToUnitFloat(chunkRng) * (bw - 16.0f);
                        const float tz = blk.z0 + 8.0f + hashToUnitFloat(chunkRng) * (bd - 16.0f);
                        if (std::hypot(tx - bcx, tz - bcz) < 17.0f) continue;
                        const float ts = 9.0f + hashToUnitFloat(chunkRng) * 6.0f;
                        const TreeSpecies sp = ((t % 5) == 0)
                            ? TreeSpecies::Cypress
                            : ((isBoleDistrict && (t % 2 == 0)) ? TreeSpecies::Jacaranda : TreeSpecies::BroadAcacia);
                        plantTree(tx, tz, ts, (t % 3 == 0) ? 1 : 0, hashToUnitFloat(chunkRng), sp);
                    }
                    for (int s = 0; s < 14; ++s) {
                        const float sx = blk.x0 + 6.0f + hashToUnitFloat(chunkRng) * (bw - 12.0f);
                        const float sz = blk.z0 + 6.0f + hashToUnitFloat(chunkRng) * (bd - 12.0f);
                        if (std::hypot(sx - bcx, sz - bcz) < 15.0f) continue;
                        plantUnderstory(sx, sz, 2.4f + hashToUnitFloat(chunkRng) * 1.6f,
                                        1.3f + hashToUnitFloat(chunkRng) * 0.9f, hashToUnitFloat(chunkRng));
                    }
                }
                continue;
            }

            // 2) Public Civic Institutions: Hospitals (w/ Red Cross), Schools/Universities & Government Palaces
            if (localIntensity > 0.25f && !isEdgeStrip && blockRoll >= 0.13f && blockRoll < 0.27f) {
                const int civicType = static_cast<int>(bi % 3u); // 0=Hospital, 1=University/School, 2=Gov Ministry
                const float civMat = (civicType == 0) ? 21.0f : 10.0f;
                const glm::vec3 civCol = (civicType == 0)
                    ? glm::vec3(0.92f, 0.92f, 0.90f)
                    : ((civicType == 1) ? glm::vec3(0.84f, 0.76f, 0.60f) : glm::vec3(0.76f, 0.72f, 0.64f));
                if (tryPlaceBuilding(bcx, bcz - 10.0f, 64.0f, 44.0f, 22.0f + hashToUnitFloat(chunkRng) * 10.0f,
                                     alignYawToStreet(blk, bcx, bcz), MESH_CIVIC_PALACE, civMat,
                                     civCol, BuildingCategory::PublicCivic, 2, hashToUnitFloat(chunkRng), 11.0f)) {
                    // Civic forecourt plaza or campus playground yard
                    buildParkingBayArea(bcx - 32.0f, bcx + 32.0f, bcz + 22.0f, blk.z1 - 8.0f, true);
                    for (float dx : { -42.0f, 42.0f }) {
                        plantTree(bcx + dx, bcz + 10.0f, 10.5f, 1, hashToUnitFloat(chunkRng),
                                  isBoleDistrict ? TreeSpecies::Jacaranda : TreeSpecies::BroadAcacia);
                    }
                }
                continue;
            }

            // 3) Bole & Downtown Shopping Centers / Malls + Parking Areas
            if (localIntensity > 0.30f && !isEdgeStrip && blockRoll >= 0.27f && blockRoll < 0.42f) {
                const float mallW = isBoleDistrict ? 66.0f : 58.0f;
                const float mallD = 40.0f;
                const float mallH = 19.0f + hashToUnitFloat(chunkRng) * 10.0f;
                const glm::vec3 mallCol = isBoleDistrict
                    ? glm::vec3(0.84f, 0.78f, 0.66f)
                    : glm::vec3(0.76f, 0.72f, 0.64f);
                if (tryPlaceBuilding(bcx, bcz - 20.0f, mallW, mallD, mallH, 0.0f, MESH_SHOPPING_MALL, 11.0f,
                                     mallCol, BuildingCategory::Commercial, 2, hashToUnitFloat(chunkRng), 12.0f)) {
                    buildParkingBayArea(bcx - 38.0f, bcx + 38.0f, bcz + 16.0f, blk.z1 - 8.0f, true);
                    for (float px : { blk.x0 + 8.0f, blk.x1 - 8.0f }) {
                        plantTree(px, bcz, 10.5f, 1, hashToUnitFloat(chunkRng),
                                  isBoleDistrict ? TreeSpecies::Jacaranda : TreeSpecies::BroadAcacia);
                    }
                }
                continue;
            }

            // 4) Active Urban Construction Site (High-rise structural frame + Lattice Tower Crane)
            if (localIntensity > 0.45f && !isEdgeStrip && blockRoll >= 0.42f && blockRoll < 0.49f) {
                const float coreH = 38.0f + hashToUnitFloat(chunkRng) * 32.0f;
                if (tryPlaceBuilding(bcx - 10.0f, bcz, 28.0f, 26.0f, coreH, 0.0f, MESH_BOX, 5.0f,
                                     {0.58f, 0.56f, 0.52f}, BuildingCategory::Commercial, 2, hashToUnitFloat(chunkRng), 12.0f)) {
                    const float groundC = terrain.getHeightAt(blkWorldX + 20.0, blkWorldZ);
                    if (groundC > m_waterLevel + 1.0f) {
                        CityInstanceRecord crane;
                        crane.worldX = blkWorldX + 20.0;
                        crane.baseY = groundC - 0.5f;
                        crane.worldZ = blkWorldZ;
                        crane.yawRad = hashToUnitFloat(chunkRng) * glm::two_pi<float>();
                        crane.scale = glm::vec3(26.0f, coreH + 26.0f, 32.0f);
                        crane.matType = 15.0f;
                        crane.colorTint = {0.94f, 0.70f, 0.14f};
                        crane.seedPhase = hashToUnitFloat(chunkRng);
                        crane.meshId = MESH_TOWER_CRANE;
                        crane.minLodTier = 2;
                        chunk.instances.push_back(crane);
                    }
                }
                continue;
            }

            // 5) Downtown & Bole Commercial Modern High-Rises & Boutique Hotels
            if ((blkZone == MacroEnvZone::Downtown || blkZone == MacroEnvZone::Bole) && !isEdgeStrip && blockRoll < 0.80f) {
                float bMinH = 0.0f, bMaxH = 0.0f;
                computeBlockSpan(blk, bMinH, bMaxH);
                if (bMinH > m_waterLevel + 1.0f && (bMaxH - bMinH) < 5.0f) {
                    // Grounded stone & paved commercial courtyard plaza across downtown blocks (instead of bare green grass)
                    const float py00 = terrain.getHeightAt(chunk.originX + blk.x0 + 4.0f, chunk.originZ + blk.z0 + 4.0f) + 0.16f;
                    const float py10 = terrain.getHeightAt(chunk.originX + blk.x1 - 4.0f, chunk.originZ + blk.z0 + 4.0f) + 0.16f;
                    const float py11 = terrain.getHeightAt(chunk.originX + blk.x1 - 4.0f, chunk.originZ + blk.z1 - 4.0f) + 0.16f;
                    const float py01 = terrain.getHeightAt(chunk.originX + blk.x0 + 4.0f, chunk.originZ + blk.z1 - 4.0f) + 0.16f;
                    buildGroundQuadFromEnds(staticVerts, staticIndices,
                        {blk.x0 + 4.0f, py00, blk.z0 + 4.0f}, {blk.x1 - 4.0f, py10, blk.z0 + 4.0f},
                        {blk.x1 - 4.0f, py11, blk.z1 - 4.0f}, {blk.x0 + 4.0f, py01, blk.z1 - 4.0f},
                        {0.0f, 0.0f}, {8.0f, 0.0f}, {8.0f, 8.0f}, {0.0f, 8.0f}, 19.0f);
                }
                for (int sy = 0; sy < 2; ++sy) {
                    for (int sx = 0; sx < 2; ++sx) {
                        const float jx = (hashToUnitFloat(chunkRng) - 0.5f) * 6.0f;
                        const float jz = (hashToUnitFloat(chunkRng) - 0.5f) * 6.0f;
                        const float lx = blk.x0 + 30.0f + static_cast<float>(sx) * (bw - 60.0f) + jx;
                        const float lz = blk.z0 + 30.0f + static_cast<float>(sy) * (bd - 60.0f) + jz;
                        const float baseScale = isBoleDistrict ? 34.0f : 52.0f;
                        const float hAbove = (baseScale + hashToUnitFloat(chunkRng) * (isBoleDistrict ? 72.0f : 122.0f))
                                             * (0.50f + 0.58f * localIntensity);
                        const float w = (isBoleDistrict ? 27.0f : 24.0f) + hashToUnitFloat(chunkRng) * 14.0f;
                        const float d = (isBoleDistrict ? 26.0f : 24.0f) + hashToUnitFloat(chunkRng) * 14.0f;

                        const float styleRoll = hashToUnitFloat(chunkRng);
                        MeshId mId = MESH_BOX;
                        float matId = isBoleDistrict ? 1.0f : 0.0f;
                        if (isBoleDistrict && styleRoll > 0.72f) {
                            mId = MESH_APARTMENT;
                            matId = 10.0f;
                        } else if (styleRoll > 0.48f) {
                            mId = MESH_TIERED_TOWER;
                        } else if (styleRoll > 0.24f) {
                            mId = MESH_CHAMFER_TOWER;
                        }
                        const float cMix = hashToUnitFloat(chunkRng);
                        const glm::vec3 glassTint = (cMix < 0.34f)
                            ? glm::mix(glm::vec3(0.56f, 0.58f, 0.60f), glm::vec3(0.74f, 0.72f, 0.67f), hashToUnitFloat(chunkRng))
                            : ((cMix < 0.70f)
                                ? glm::mix(glm::vec3(0.68f, 0.61f, 0.50f), glm::vec3(0.80f, 0.74f, 0.64f), hashToUnitFloat(chunkRng))
                                : glm::mix(glm::vec3(0.52f, 0.56f, 0.59f), glm::vec3(0.66f, 0.64f, 0.60f), hashToUnitFloat(chunkRng)));
                        const float yaw = alignYawToStreet(blk, lx, lz);
                        tryPlaceBuilding(lx, lz, w, d, hAbove, yaw, mId, matId, glassTint,
                                         isBoleDistrict ? BuildingCategory::Commercial : BuildingCategory::Skyscraper,
                                         2, hashToUnitFloat(chunkRng), 15.0f);
                    }
                }
                plantTree(bcx, bcz, 10.5f, 1, hashToUnitFloat(chunkRng),
                          isBoleDistrict ? TreeSpecies::Jacaranda : TreeSpecies::BroadAcacia);
                continue;
            }

            // 6) Industrial Warehouses & Kaliti / Airport Logistics Depots (southern & airport perimeter corridors)
            if (!isEdgeStrip && localIntensity < 0.45f && (coord.cz >= 0 || isAirportChunk(coord.cx, coord.cz)) && blockRoll > 0.76f) {
                for (int wi = 0; wi < 2; ++wi) {
                    const float lx = bcx;
                    const float lz = blk.z0 + 30.0f + static_cast<float>(wi) * (bd - 60.0f);
                    const float w = 52.0f + hashToUnitFloat(chunkRng) * 24.0f;
                    const float d = 26.0f + hashToUnitFloat(chunkRng) * 12.0f;
                    const float h = 13.0f + hashToUnitFloat(chunkRng) * 11.0f;
                    const glm::vec3 indTint = glm::mix(glm::vec3(0.62f, 0.58f, 0.54f),
                                                       glm::vec3(0.72f, 0.50f, 0.40f), hashToUnitFloat(chunkRng));
                    tryPlaceBuilding(lx, lz, w, d, h, alignYawToStreet(blk, lx, lz), MESH_WAREHOUSE, 4.0f, indTint,
                                     BuildingCategory::Warehouse, 1, hashToUnitFloat(chunkRng), 10.0f);
                }
                continue;
            }

            // 7) Ethiopian Condominium / Apartment Complexes (3D Balconies!)
            if ((localIntensity > 0.34f && blockRoll < 0.78f) || (isEdgeStrip && localIntensity > 0.42f)) {
                const int cols = isEdgeStrip ? 1 : 2;
                const int rows = 2;
                for (int r = 0; r < rows; ++r) {
                    for (int c = 0; c < cols; ++c) {
                        const float lx = isEdgeStrip ? bcx : (blk.x0 + 30.0f + static_cast<float>(c) * (bw - 60.0f));
                        const float lz = blk.z0 + 30.0f + static_cast<float>(r) * (bd - 60.0f);
                        const bool isHotelOrComm = isBoleDistrict || (hashToUnitFloat(chunkRng) > 0.62f);
                        const float w = 22.0f + hashToUnitFloat(chunkRng) * 12.0f;
                        const float d = 20.0f + hashToUnitFloat(chunkRng) * 10.0f;
                        const float h = (isHotelOrComm ? 26.0f : 20.0f) + hashToUnitFloat(chunkRng) * 24.0f;
                        const MeshId mId = (hashToUnitFloat(chunkRng) > 0.28f) ? MESH_APARTMENT : MESH_BOX;
                        const float matId = isHotelOrComm ? ((mId == MESH_APARTMENT) ? 10.0f : 1.0f) : 2.0f;
                        const glm::vec3 tint = isHotelOrComm
                            ? glm::mix(glm::vec3(0.68f, 0.66f, 0.62f), glm::vec3(0.82f, 0.74f, 0.62f), hashToUnitFloat(chunkRng))
                            : glm::mix(glm::vec3(0.78f, 0.61f, 0.48f), glm::vec3(0.86f, 0.79f, 0.67f), hashToUnitFloat(chunkRng));
                        tryPlaceBuilding(lx, lz, w, d, h, alignYawToStreet(blk, lx, lz), mId, matId, tint,
                                         isHotelOrComm ? BuildingCategory::Commercial : BuildingCategory::Apartment,
                                         2, hashToUnitFloat(chunkRng), 10.5f);
                    }
                }
                plantTree(bcx, bcz, 10.0f + hashToUnitFloat(chunkRng) * 4.0f, 1, hashToUnitFloat(chunkRng),
                          isBoleDistrict ? TreeSpecies::Jacaranda : TreeSpecies::BroadAcacia);
                continue;
            }

            // 8) Ethiopian Residential Compounds (Modern Villas + Traditional Tukuls + Courtyard Walls)
            for (int r = 0; r < 2; ++r) {
                for (int c = 0; c < 2; ++c) {
                    const float cxPlot = blk.x0 + 31.0f + static_cast<float>(c) * (bw - 62.0f);
                    const float czPlot = blk.z0 + 31.0f + static_cast<float>(r) * (bd - 62.0f);
                    const bool isTukulPlot = (localIntensity < 0.36f && hashToUnitFloat(chunkRng) > 0.65f);
                    const float w = isTukulPlot ? 11.5f : (15.0f + hashToUnitFloat(chunkRng) * 5.0f);
                    const float d = isTukulPlot ? 11.5f : (14.0f + hashToUnitFloat(chunkRng) * 4.5f);
                    const float h = isTukulPlot ? 7.8f : (9.0f + hashToUnitFloat(chunkRng) * 4.5f);
                    const glm::vec3 houseTint = glm::mix(glm::vec3(0.89f, 0.81f, 0.69f),
                                                         glm::vec3(0.78f, 0.56f, 0.44f), hashToUnitFloat(chunkRng));
                    const float yaw = alignYawToStreet(blk, cxPlot, czPlot);
                    if (tryPlaceBuilding(cxPlot, czPlot, w, d, h, yaw,
                                         isTukulPlot ? MESH_TUKUL_HOUSE : MESH_GABLED_HOUSE,
                                         isTukulPlot ? 22.0f : 3.0f, houseTint,
                                         BuildingCategory::Residential, 0, hashToUnitFloat(chunkRng), 8.5f)) {
                        const float span = 22.0f;
                        const float hPlot = terrain.getHeightAt(chunk.originX + cxPlot, chunk.originZ + czPlot);
                        const float hRear = terrain.getHeightAt(chunk.originX + cxPlot, chunk.originZ + czPlot - span);
                        if (!isTukulPlot && std::abs(hRear - hPlot) < 5.0f) {
                            auto emitCompoundWall = [&](float wxLocal, float wzLocal, float wLen, float wYaw) {
                                const float cYaw = std::cos(wYaw), sYaw = std::sin(wYaw);
                                const float hx = (0.5f * wLen) * cYaw;
                                const float hz = -(0.5f * wLen) * sYaw;
                                const float wyC = terrain.getHeightAt(chunk.originX + wxLocal, chunk.originZ + wzLocal);
                                const float wyA = terrain.getHeightAt(chunk.originX + wxLocal - hx, chunk.originZ + wzLocal - hz);
                                const float wyB = terrain.getHeightAt(chunk.originX + wxLocal + hx, chunk.originZ + wzLocal + hz);
                                const float wMin = std::min({ wyC, wyA, wyB });
                                const float wMax = std::max({ wyC, wyA, wyB });
                                if (wMin < m_waterLevel + 1.0f || (wMax - wMin) > 4.5f) return;

                                CityInstanceRecord wall;
                                wall.worldX = chunk.originX + wxLocal;
                                wall.baseY = wMin - 1.2f;
                                wall.worldZ = chunk.originZ + wzLocal;
                                wall.yawRad = wYaw;
                                wall.scale = glm::vec3(wLen, (wMax + 2.3f) - wall.baseY, 0.9f);
                                wall.matType = 15.0f;
                                wall.colorTint = glm::mix(houseTint, glm::vec3(0.76f, 0.72f, 0.64f), 0.5f);
                                wall.seedPhase = 0.3f;
                                wall.meshId = MESH_COMPOUND_WALL;
                                wall.minLodTier = 0;
                                chunk.instances.push_back(wall);
                            };
                            const float cy = std::cos(yaw), sy = std::sin(yaw);
                            auto rotOff = [&](float ox, float oz, float& rxOut, float& rzOut) {
                                rxOut = cxPlot + ox * cy + oz * sy;
                                rzOut = czPlot - ox * sy + oz * cy;
                            };
                            float rxW = 0.0f, rzW = 0.0f;
                            rotOff(0.0f, -span * 0.85f, rxW, rzW);
                            emitCompoundWall(rxW, rzW, span * 1.6f, yaw);
                            rotOff(-span * 0.82f, 0.0f, rxW, rzW);
                            emitCompoundWall(rxW, rzW, span * 1.55f, yaw + glm::half_pi<float>());
                            rotOff( span * 0.82f, 0.0f, rxW, rzW);
                            emitCompoundWall(rxW, rzW, span * 1.55f, yaw + glm::half_pi<float>());

                            rotOff(span * 0.48f, span * 0.45f, rxW, rzW);
                            plantTree(rxW, rzW, 8.8f + hashToUnitFloat(chunkRng) * 4.2f, 0, hashToUnitFloat(chunkRng),
                                      TreeSpecies::BroadAcacia);
                            if (hashToUnitFloat(chunkRng) > 0.35f) {
                                rotOff(-span * 0.52f, span * 0.42f, rxW, rzW);
                                plantTree(rxW, rzW, 7.5f + hashToUnitFloat(chunkRng) * 4.5f, 0, hashToUnitFloat(chunkRng),
                                          (hashToUnitFloat(chunkRng) > 0.65f) ? TreeSpecies::Cypress : TreeSpecies::BroadAcacia);
                            }
                            rotOff(span * 0.18f, span * 0.52f, rxW, rzW);
                            plantUnderstory(rxW, rzW, 2.8f, 1.5f, hashToUnitFloat(chunkRng));
                        }
                    }
                }
            }
            if (!isEdgeStrip) {
                for (int gt = 0; gt < 4; ++gt) {
                    const float tx = blk.x0 + 12.0f + hashToUnitFloat(chunkRng) * std::max(8.0f, bw - 24.0f);
                    const float tz = blk.z0 + 12.0f + hashToUnitFloat(chunkRng) * std::max(8.0f, bd - 24.0f);
                    plantTree(tx, tz, 7.8f + hashToUnitFloat(chunkRng) * 5.2f, 0, hashToUnitFloat(chunkRng),
                              (isBoleDistrict && gt == 0) ? TreeSpecies::Jacaranda : TreeSpecies::BroadAcacia);
                }
            }
        }
    } else if (chunkMainZone == MacroEnvZone::Countryside) {
        // Outer Transition Countryside Chunks: Cultivated Fields, Rural Tukuls & Scattered Savanna Acacias
        for (int gzC = 0; gzC < 4; ++gzC) {
            for (int gxC = 0; gxC < 4; ++gxC) {
                const float cxF = 110.0f + static_cast<float>(gxC) * 240.0f;
                const float czF = 110.0f + static_cast<float>(gzC) * 240.0f;
                const float roll = hashToUnitFloat(chunkRng);
                if (roll < 0.65f) {
                    emitFarmlandPatch(cxF - 70.0f, cxF + 70.0f, czF - 70.0f, czF + 70.0f);
                }
                if (roll > 0.70f) {
                    tryPlaceBuilding(cxF, czF, 11.0f, 11.0f, 7.2f, hashToUnitFloat(chunkRng) * 6.28f,
                                     MESH_TUKUL_HOUSE, 22.0f, {0.82f, 0.72f, 0.58f},
                                     BuildingCategory::Residential, 0, hashToUnitFloat(chunkRng), 9.0f);
                }
                for (int t = 0; t < 4; ++t) {
                    const float tx = cxF - 85.0f + hashToUnitFloat(chunkRng) * 170.0f;
                    const float tz = czF - 85.0f + hashToUnitFloat(chunkRng) * 170.0f;
                    plantTree(tx, tz, 9.0f + hashToUnitFloat(chunkRng) * 6.0f, 1, hashToUnitFloat(chunkRng),
                              TreeSpecies::BroadAcacia);
                }
            }
        }
    } else {
        // Separate Dense Natural Forest & Entoto Mountain Range (Multi-species Acacia, Juniper/Cypress, Pine & Undergrowth)
        const bool isEntotoBelt = (coord.cz <= -2 && coord.cx >= -4 && coord.cx <= 4);
        const int groveClusters = isEntotoBelt ? 56 : 24;
        for (int g = 0; g < groveClusters; ++g) {
            const float gx0 = 20.0f + hashToUnitFloat(chunkRng) * (m_chunkWorldSize - 40.0f);
            const float gz0 = 20.0f + hashToUnitFloat(chunkRng) * (m_chunkWorldSize - 40.0f);
            // Continuous world-space organic meadow glades vs dense ridge woods
            const double gwX = chunk.originX + gx0;
            const double gwZ = chunk.originZ + gz0;
            const float gladeNoise = 0.5f + 0.5f * std::sin(static_cast<float>(gwX * 0.0029 + std::cos(gwZ * 0.0023) * 1.4));
            if (!isEntotoBelt && gladeNoise < 0.28f) continue;
            const int perGrove = isEntotoBelt ? (16 + static_cast<int>(gladeNoise * 16.0f)) : (10 + static_cast<int>(gladeNoise * 10.0f));
            for (int t = 0; t < perGrove; ++t) {
                const float angle = hashToUnitFloat(chunkRng) * glm::two_pi<float>();
                const float dist = 3.0f + std::sqrt(hashToUnitFloat(chunkRng)) * 88.0f;
                const float tx = std::clamp(gx0 + std::cos(angle) * dist, 10.0f, m_chunkWorldSize - 10.0f);
                const float tz = std::clamp(gz0 + std::sin(angle) * dist, 10.0f, m_chunkWorldSize - 10.0f);
                const float hLocal = terrain.getHeightAt(chunk.originX + tx, chunk.originZ + tz);
                if (hLocal > 255.0f) continue; // Keep upper alpine volcanic peaks & bare rocky crests natural
                const float ts = 7.0f + hashToUnitFloat(chunkRng) * 13.5f;
                const TreeSpecies sp = ((t % 6) == 0)
                    ? TreeSpecies::Cypress
                    : (((t % 5) < 3) ? TreeSpecies::BroadAcacia : TreeSpecies::HighlandPine);
                plantTree(tx, tz, ts, (t % 2 == 0) ? 1 : 0, hashToUnitFloat(chunkRng), sp);
            }
            const int brushCount = isEntotoBelt ? 12 : 6;
            for (int b = 0; b < brushCount; ++b) {
                const float angle = hashToUnitFloat(chunkRng) * glm::two_pi<float>();
                const float dist = 3.0f + std::sqrt(hashToUnitFloat(chunkRng)) * 78.0f;
                const float bx = std::clamp(gx0 + std::cos(angle) * dist, 10.0f, m_chunkWorldSize - 10.0f);
                const float bz = std::clamp(gz0 + std::sin(angle) * dist, 10.0f, m_chunkWorldSize - 10.0f);
                plantUnderstory(bx, bz, 3.2f + hashToUnitFloat(chunkRng) * 2.8f,
                                1.6f + hashToUnitFloat(chunkRng) * 1.7f, hashToUnitFloat(chunkRng));
            }
        }
    }

    // Natural Kebena / Akaki Riparian Riverbank Woods (follows river curves without encroaching road/bridge lanes)
    if (chunk.originX > -1650.0 && chunk.originX < 1260.0 && chunk.originZ > -420.0 && chunk.originZ < 1150.0) {
        for (int rt = 0; rt < 68; ++rt) {
            const float lxR = 14.0f + hashToUnitFloat(chunkRng) * (m_chunkWorldSize - 28.0f);
            const double wxR = chunk.originX + lxR;
            double riverZ = -40.0 + 36.0 * std::sin((wxR - 400.0) * 0.0042);
            if (wxR > 760.0) {
                const double tBend = std::clamp((wxR - 760.0) / 320.0, 0.0, 1.0);
                const double sBend = tBend * tBend * tBend * (tBend * (tBend * 6.0 - 15.0) + 10.0);
                riverZ += sBend * (wxR - 760.0) * 1.45;
            }
            const float sideSign = ((rt % 2) == 0) ? -1.0f : 1.0f;
            const double wzR = riverZ + sideSign * (24.0 + hashToUnitFloat(chunkRng) * 62.0);
            const float lzR = static_cast<float>(wzR - chunk.originZ);
            if (lzR < 10.0f || lzR > m_chunkWorldSize - 10.0f) continue;
            plantTree(lxR, lzR, 7.5f + hashToUnitFloat(chunkRng) * 7.5f, (rt % 2 == 0) ? 1 : 0,
                      hashToUnitFloat(chunkRng), (rt % 4 == 0) ? TreeSpecies::Cypress : TreeSpecies::BroadAcacia);
            if ((rt % 2) == 0) {
                plantUnderstory(lxR + (hashToUnitFloat(chunkRng) - 0.5f) * 8.0f,
                                lzR + (hashToUnitFloat(chunkRng) - 0.5f) * 8.0f,
                                3.0f + hashToUnitFloat(chunkRng) * 2.0f,
                                1.5f + hashToUnitFloat(chunkRng) * 1.2f, hashToUnitFloat(chunkRng));
            }
        }
    }
    (void)inAddisMetro;

    // ------------------------------------------------------------------------
    // 4. Spawn Animated Cars, Buses & Cargo Trucks Strictly Along Curved Roads & Bridges
    // ------------------------------------------------------------------------
    auto isLineContinuousThroughChunk = [&](bool alongZ, int lineIdx) -> bool {
        if (coord.cx == 1 && coord.cz == -1 && !alongZ && lineIdx == 2) {
            return false; // Interrupted cleanly by Overpass + Airport Entry Plaza
        }
        if (alongZ) {
            return queryChunkEdge(baseGx + lineIdx, baseGz - 1, baseGx + lineIdx, baseGz) &&
                   queryChunkEdge(baseGx + lineIdx, baseGz + 0, baseGx + lineIdx, baseGz + 1) &&
                   queryChunkEdge(baseGx + lineIdx, baseGz + 1, baseGx + lineIdx, baseGz + 2) &&
                   queryChunkEdge(baseGx + lineIdx, baseGz + 2, baseGx + lineIdx, baseGz + 3) &&
                   queryChunkEdge(baseGx + lineIdx, baseGz + 3, baseGx + lineIdx, baseGz + 4) &&
                   queryChunkEdge(baseGx + lineIdx, baseGz + 4, baseGx + lineIdx, baseGz + 5) &&
                   queryChunkEdge(baseGx + lineIdx, baseGz + 5, baseGx + lineIdx, baseGz + 6);
        }
        return queryChunkEdge(baseGx - 1, baseGz + lineIdx, baseGx, baseGz + lineIdx) &&
               queryChunkEdge(baseGx + 0, baseGz + lineIdx, baseGx + 1, baseGz + lineIdx) &&
               queryChunkEdge(baseGx + 1, baseGz + lineIdx, baseGx + 2, baseGz + lineIdx) &&
               queryChunkEdge(baseGx + 2, baseGz + lineIdx, baseGx + 3, baseGz + lineIdx) &&
               queryChunkEdge(baseGx + 3, baseGz + lineIdx, baseGx + 4, baseGz + lineIdx) &&
               queryChunkEdge(baseGx + 4, baseGz + lineIdx, baseGx + 5, baseGz + lineIdx) &&
               queryChunkEdge(baseGx + 5, baseGz + lineIdx, baseGx + 6, baseGz + lineIdx);
    };

    if (!chunk.roadSegments.empty()) {
        const int targetVehicles = (density > 0.3f) ? 20 : ((density > 0.1f) ? 10 : 5);
        for (int vi = 0; vi < targetVehicles; ++vi) {
            const size_t segPick = static_cast<size_t>(hashToUnitFloat(chunkRng) * static_cast<float>(chunk.roadSegments.size()))
                                   % chunk.roadSegments.size();
            const CityRoadSegmentData& seg = chunk.roadSegments[segPick];
            const float segLen = seg.endAlong - seg.startAlong;
            if (segLen < 35.0f) continue;

            // Keep curved/mountain segments non-wrapping so cars glide accurately along their exact road spline
            const bool isCurved = (std::abs(seg.curveAmp) > 0.5f || std::abs(seg.sCurveAmp) > 0.5f ||
                                   std::abs(seg.offStart) > 0.5f || std::abs(seg.offEnd) > 0.5f || seg.isOverpass);
            const bool continuous = !isCurved && isLineContinuousThroughChunk(seg.alongZ, seg.lineIdx);

            CityVehicleAgent veh;
            veh.segmentIdx = static_cast<int>(segPick);
            veh.gridLineIndex = seg.lineIdx;
            veh.alongZ = seg.alongZ;
            veh.wrapsChunk = continuous;
            veh.minAlong = continuous ? 0.0f : (seg.startAlong + 4.0f);
            veh.maxAlong = continuous ? m_chunkWorldSize : (seg.endAlong - 4.0f);
            veh.posAlongChunk = veh.minAlong + hashToUnitFloat(chunkRng) * std::max(1.0f, veh.maxAlong - veh.minAlong);
            veh.positiveDir = (hashToUnitFloat(chunkRng) > 0.5f);
            const float typeRoll = hashToUnitFloat(chunkRng);
            veh.isBus = (typeRoll > 0.84f);
            veh.isTruck = (!veh.isBus && typeRoll > 0.68f && (seg.highway || seg.isMountainRoad || coord.cz >= 0));

            const float laneMag = seg.highway ? (3.6f + (vi % 2) * 3.8f) : 2.8f;
            veh.laneOffset = veh.positiveDir ? laneMag : -laneMag;
            veh.speedMps = (veh.isBus || veh.isTruck ? 12.0f : 16.5f) + hashToUnitFloat(chunkRng) * (seg.highway ? 14.0f : 6.0f);
            veh.seedPhase = hashToUnitFloat(chunkRng);

            if (veh.isBus) {
                veh.bodyColor = glm::mix(glm::vec3(0.18f, 0.42f, 0.78f), glm::vec3(0.86f, 0.62f, 0.16f), hashToUnitFloat(chunkRng));
            } else if (veh.isTruck) {
                veh.bodyColor = (vi % 2 == 0) ? glm::vec3(0.86f, 0.86f, 0.88f) : glm::vec3(0.24f, 0.42f, 0.62f);
            } else {
                const float cPick = hashToUnitFloat(chunkRng);
                if (cPick < 0.25f)      veh.bodyColor = glm::vec3(0.78f, 0.16f, 0.16f);
                else if (cPick < 0.50f) veh.bodyColor = glm::vec3(0.18f, 0.34f, 0.72f);
                else if (cPick < 0.75f) veh.bodyColor = glm::vec3(0.84f, 0.85f, 0.88f);
                else                    veh.bodyColor = glm::vec3(0.24f, 0.26f, 0.30f);
            }

            const float frac = std::clamp((veh.posAlongChunk - seg.startAlong) / std::max(segLen, 0.1f), 0.0f, 1.0f);
            const float fIdx = frac * static_cast<float>(std::max<size_t>(1, seg.centerY.size()) - 1);
            const size_t i0 = static_cast<size_t>(std::floor(fIdx));
            const size_t i1 = std::min(i0 + 1, seg.centerY.size() - 1);
            const float t = fIdx - static_cast<float>(i0);
            veh.currentY = seg.centerY[i0] + t * (seg.centerY[i1] - seg.centerY[i0]) + 0.04f;
            chunk.vehicles.push_back(veh);
        }
    }

    if (minChunkY > maxChunkY) {
        minChunkY = terrain.getHeightAt(chunk.originX + m_chunkWorldSize * 0.5, chunk.originZ + m_chunkWorldSize * 0.5);
        maxChunkY = minChunkY + 10.0f;
    }
    chunk.minY = minChunkY - 4.0f;
    chunk.maxY = maxChunkY + 8.0f;

    // Upload static chunk road/bridge/park/runway VAO
    if (!staticVerts.empty() && !staticIndices.empty()) {
        glGenVertexArrays(1, &chunk.roadVao);
        glGenBuffers(1, &chunk.roadVbo);
        glGenBuffers(1, &chunk.roadEbo);

        glBindVertexArray(chunk.roadVao);
        glBindBuffer(GL_ARRAY_BUFFER, chunk.roadVbo);
        glBufferData(GL_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(staticVerts.size() * sizeof(CityStaticVertex)),
                     staticVerts.data(),
                     GL_STATIC_DRAW);

        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, chunk.roadEbo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(staticIndices.size() * sizeof(uint32_t)),
                     staticIndices.data(),
                     GL_STATIC_DRAW);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, pos)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, normal)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, texCoord)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(CityStaticVertex),
                              reinterpret_cast<const void*>(offsetof(CityStaticVertex, partId)));

        glBindVertexArray(0);
        chunk.roadIndexCount = static_cast<GLsizei>(staticIndices.size());
    }

    m_chunks.emplace(coord, std::move(chunk));
}

void City::update(double playerX,
                  double playerZ,
                  const glm::vec3& forwardDir,
                  const Terrain& terrain,
                  float deltaTime,
                  bool synchronousLoad) {
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t playerCx = static_cast<int64_t>(std::floor(playerX / chunkSize));
    const int64_t playerCz = static_cast<int64_t>(std::floor(playerZ / chunkSize));

    const glm::vec2 horizFwd(forwardDir.x, forwardDir.z);
    const float hLen = glm::length(horizFwd);
    const glm::vec2 fwdNorm = (hLen > 1e-4f) ? (horizFwd / hLen) : glm::vec2(0.0f, -1.0f);
    const double lookAheadX = playerX + static_cast<double>(fwdNorm.x) * chunkSize * 1.1;
    const double lookAheadZ = playerZ + static_cast<double>(fwdNorm.y) * chunkSize * 1.1;

    // 1. Unload distant city chunks beyond m_unloadRadius to cap memory on 8 GB systems
    const int64_t unloadRadius = static_cast<int64_t>(m_unloadRadius);
    for (auto it = m_chunks.begin(); it != m_chunks.end(); ) {
        const int64_t dx = std::abs(it->first.cx - playerCx);
        const int64_t dz = std::abs(it->first.cz - playerCz);
        if (dx > unloadRadius || dz > unloadRadius) {
            destroyChunk(it->second);
            it = m_chunks.erase(it);
        } else {
            ++it;
        }
    }

    // 2. Collect missing city chunks within active streaming m_loadRadius (priority sorted by forward bias)
    const int64_t loadRadius = static_cast<int64_t>(m_loadRadius);
    struct PendingCityChunk {
        ChunkCoord coord;
        double prioritySq;
    };
    std::vector<PendingCityChunk> missing;
    missing.reserve(64);

    for (int64_t dz = -loadRadius; dz <= loadRadius; ++dz) {
        for (int64_t dx = -loadRadius; dx <= loadRadius; ++dx) {
            const ChunkCoord cc{ playerCx + dx, playerCz + dz };
            if (m_chunks.find(cc) != m_chunks.end()) continue;

            const double centerX = (static_cast<double>(cc.cx) + 0.5) * chunkSize;
            const double centerZ = (static_cast<double>(cc.cz) + 0.5) * chunkSize;
            const double ddx = centerX - lookAheadX;
            const double ddz = centerZ - lookAheadZ;
            missing.push_back({ cc, ddx * ddx + ddz * ddz });
        }
    }

    if (!missing.empty()) {
        std::sort(missing.begin(), missing.end(), [](const PendingCityChunk& a, const PendingCityChunk& b) {
            return a.prioritySq < b.prioritySq;
        });
        // Stream one chunk per frame while flying: spreads the generation cost over
        // several frames so crossing a chunk border causes a smaller frame-time spike.
        const size_t maxPerFrame = synchronousLoad ? missing.size() : size_t(1);
        const size_t count = std::min(missing.size(), maxPerFrame);
        for (size_t i = 0; i < count; ++i) {
            createCityChunk(missing[i].coord, terrain);
        }
    }

    // Helper: Resolve active curved road segment and centerline pose for a vehicle
    auto findVehicleSegment = [&](const CityChunk& ch, const CityVehicleAgent& v) -> const CityRoadSegmentData* {
        if (!v.wrapsChunk && v.segmentIdx >= 0 && v.segmentIdx < static_cast<int>(ch.roadSegments.size())) {
            return &ch.roadSegments[static_cast<size_t>(v.segmentIdx)];
        }
        const CityRoadSegmentData* best = nullptr;
        float bestDist = std::numeric_limits<float>::max();
        for (const CityRoadSegmentData& s : ch.roadSegments) {
            if (s.alongZ != v.alongZ || s.lineIdx != v.gridLineIndex || s.isOverpass) continue;
            const float d = (v.posAlongChunk < s.startAlong)
                ? (s.startAlong - v.posAlongChunk)
                : ((v.posAlongChunk > s.endAlong) ? (v.posAlongChunk - s.endAlong) : 0.0f);
            if (d < bestDist) {
                bestDist = d;
                best = &s;
                if (d <= 0.001f) break;
            }
        }
        return best;
    };

    // 3. Advance moving cars, buses & cargo trucks inside nearby chunks seamlessly along curves & overpasses
    constexpr int64_t simTrafficRadius = 2;
    for (auto& kv : m_chunks) {
        const int64_t dx = std::abs(kv.first.cx - playerCx);
        const int64_t dz = std::abs(kv.first.cz - playerCz);
        if (dx > simTrafficRadius || dz > simTrafficRadius) continue;

        CityChunk& ch = kv.second;
        for (CityVehicleAgent& v : ch.vehicles) {
            if (deltaTime > 0.0f) {
                bool gseYield = false;
                if (v.segmentIdx == -2) {
                    const double gx = ch.originX + v.posAlongChunk;
                    const double gz = ch.originZ + v.laneOffset;
                    if (std::hypot(gx - playerX, gz - playerZ) < 62.0) {
                        gseYield = true;
                    }
                }
                const float dirSign = v.positiveDir ? 1.0f : -1.0f;
                if (!gseYield) {
                    v.posAlongChunk += dirSign * v.speedMps * deltaTime;
                }
                if (v.wrapsChunk) {
                    if (v.posAlongChunk >= m_chunkWorldSize) {
                        v.posAlongChunk -= m_chunkWorldSize;
                    } else if (v.posAlongChunk < 0.0f) {
                        v.posAlongChunk += m_chunkWorldSize;
                    }
                } else {
                    if (v.posAlongChunk >= v.maxAlong) {
                        v.posAlongChunk = v.maxAlong;
                        v.positiveDir = false;
                        if (v.segmentIdx != -2) v.laneOffset = -std::abs(v.laneOffset);
                    } else if (v.posAlongChunk <= v.minAlong) {
                        v.posAlongChunk = v.minAlong;
                        v.positiveDir = true;
                        if (v.segmentIdx != -2) v.laneOffset = std::abs(v.laneOffset);
                    }
                }
            }
            if (v.segmentIdx == -2) {
                v.currentY = (ch.airportPadY > 1.0f ? ch.airportPadY + 0.14f : 42.29f);
                continue;
            }
            const CityRoadSegmentData* seg = findVehicleSegment(ch, v);
            float crossCenter = 80.0f + static_cast<float>(v.gridLineIndex) * 160.0f;
            float deriv = 0.0f;
            if (seg != nullptr) {
                const float clampedAlong = std::clamp(v.posAlongChunk, seg->startAlong, seg->endAlong);
                evalSegmentCenter(*seg, clampedAlong, crossCenter, deriv);
                const float latScale = std::min(1.42f, std::sqrt(1.0f + deriv * deriv));
                crossCenter += v.laneOffset * latScale;
                if (seg->isOverpass || !seg->centerY.empty()) {
                    const float span = std::max(seg->endAlong - seg->startAlong, 0.01f);
                    const float frac = std::clamp((clampedAlong - seg->startAlong) / span, 0.0f, 1.0f);
                    const float fIdx = frac * static_cast<float>(std::max<size_t>(1, seg->centerY.size()) - 1);
                    const size_t i0 = static_cast<size_t>(std::floor(fIdx));
                    const size_t i1 = std::min(i0 + 1, seg->centerY.size() - 1);
                    const float t = fIdx - static_cast<float>(i0);
                    v.currentY = seg->centerY[i0] + t * (seg->centerY[i1] - seg->centerY[i0]) + 0.04f;
                    continue;
                }
            } else {
                crossCenter += v.laneOffset;
            }
            const double wx = ch.originX + (v.alongZ ? crossCenter : v.posAlongChunk);
            const double wz = ch.originZ + (v.alongZ ? v.posAlongChunk : crossCenter);
            float roadY = 0.0f;
            bool onBridge = false;
            if (sampleRoadSurfaceAt(wx, wz, roadY, onBridge)) {
                v.currentY = roadY + 0.04f;
            } else {
                v.currentY = terrain.getHeightAt(wx, wz) + 0.28f;
            }
        }
    }

    // 4. Advance ambient orbiting AI aircraft around Addis & HAAB flight patterns
    for (AirTrafficAgent& air : m_airTraffic) {
        if (!air.alive) {
            if (deltaTime > 0.0f) {
                air.respawnTimer -= deltaTime;
                if (air.respawnTimer <= 0.0f) {
                    air.alive = true;
                    air.respawnTimer = 0.0f;
                }
            }
            continue;
        }
        if (deltaTime > 0.0f) {
            air.angleRad += air.angularSpeed * deltaTime;
            if (air.angleRad > glm::two_pi<float>()) air.angleRad -= glm::two_pi<float>();
            if (air.angleRad < 0.0f) air.angleRad += glm::two_pi<float>();
        }
        const float cosA = std::cos(air.angleRad);
        const float sinA = std::sin(air.angleRad);
        air.worldX = air.centerX + static_cast<double>(cosA * air.orbitRadius);
        air.worldZ = air.centerZ + static_cast<double>(sinA * air.orbitRadius);
        const float dirSign = (air.angularSpeed >= 0.0f) ? 1.0f : -1.0f;
        const float vx = -sinA * dirSign;
        const float vz =  cosA * dirSign;
        air.yawRad = std::atan2(vx, vz);
    }
}

void City::render(const Shader& shader,
                  const glm::dvec3& cameraWorldPos,
                  const glm::mat4& viewProjMatrix,
                  float nightFactor,
                  float timeSeconds) {
    shader.use();
    shader.setFloat("uNightFactor", nightFactor);
    shader.setFloat("uTime", timeSeconds);
    constexpr double kWorldWrapPeriod = 8192.0;
    const double wrapX = cameraWorldPos.x - std::floor(cameraWorldPos.x / kWorldWrapPeriod) * kWorldWrapPeriod;
    const double wrapZ = cameraWorldPos.z - std::floor(cameraWorldPos.z / kWorldWrapPeriod) * kWorldWrapPeriod;
    shader.setVec2("uCityWorldOffset", glm::vec2(static_cast<float>(wrapX), static_cast<float>(wrapZ)));

    const std::array<glm::vec4, 6> frustumPlanes = extractCityFrustumPlanes(viewProjMatrix);
    for (size_t i = 0; i < MESH_COUNT; ++i) {
        m_stagingPerMesh[i].clear();
    }

    size_t visibleChunkCount = 0;

    // Pass 1: Collect, distance-sort front-to-back & render static roads/bridges/airports, then gather visible instances
    m_visibleChunks.clear();
    if (m_visibleChunks.capacity() < m_chunks.size()) {
        m_visibleChunks.reserve(m_chunks.size());
    }
    const float halfChunk = m_chunkWorldSize * 0.5f;
    for (const auto& kv : m_chunks) {
        const CityChunk& ch = kv.second;
        const float relX = static_cast<float>(ch.originX - cameraWorldPos.x);
        const float relZ = static_cast<float>(ch.originZ - cameraWorldPos.z);

        const glm::vec3 minPt(relX - 10.0f, ch.minY, relZ - 10.0f);
        const glm::vec3 maxPt(relX + m_chunkWorldSize + 10.0f, ch.maxY, relZ + m_chunkWorldSize + 10.0f);
        if (!isAabbInCityFrustum(frustumPlanes, minPt, maxPt)) {
            continue;
        }
        const float cx = relX + halfChunk;
        const float cz = relZ + halfChunk;
        m_visibleChunks.push_back({ cx * cx + cz * cz, &ch });
    }

    std::sort(m_visibleChunks.begin(), m_visibleChunks.end(), [](const auto& a, const auto& b) {
        return a.first < b.first;
    });

    visibleChunkCount = m_visibleChunks.size();
    shader.setBool("uIsInstanced", false);
    for (const auto& entry : m_visibleChunks) {
        const CityChunk& ch = *entry.second;
        const float relX = static_cast<float>(ch.originX - cameraWorldPos.x);
        const float relZ = static_cast<float>(ch.originZ - cameraWorldPos.z);
        const float chunkDistSq = entry.first;

        // LOD tier selection scaled by View Distance setting
        const float nearLim = 1450.0f * m_lodDistScale;
        const float midLim  = 2900.0f * m_lodDistScale;
        const uint8_t chunkLod = (chunkDistSq < nearLim * nearLim) ? 0u : ((chunkDistSq < midLim * midLim) ? 1u : 2u);

        if (ch.roadVao != 0 && ch.roadIndexCount > 0) {
            shader.setVec3("uChunkRelOffset", glm::vec3(relX, 0.0f, relZ));
            glBindVertexArray(ch.roadVao);
            glDrawElements(GL_TRIANGLES, ch.roadIndexCount, GL_UNSIGNED_INT, nullptr);
        }

        // Gather building/prop/tree/airport instances passing distance LOD, vegetation density & sphere frustum check
        for (const CityInstanceRecord& inst : ch.instances) {
            if (inst.minLodTier < chunkLod) {
                continue;
            }
            if (inst.meshId == MESH_SHRUB_GRASS) {
                if (m_vegetationScale < 0.45f || inst.seedPhase > (m_vegetationScale * 0.74f)) {
                    continue;
                }
            } else if ((inst.meshId == MESH_TREE || inst.meshId == MESH_TREE_BROAD || inst.meshId == MESH_TREE_CYPRESS) &&
                       m_vegetationScale < 0.99f) {
                const float keepHash = std::fmod(inst.seedPhase * 7.13f, 1.0f);
                if (keepHash > m_vegetationScale) {
                    continue;
                }
            }

            const float irx = static_cast<float>(inst.worldX - cameraWorldPos.x);
            const float irz = static_cast<float>(inst.worldZ - cameraWorldPos.z);

            // Secondary fine distance reduction for individual near-tier small props & street furniture
            if (chunkLod == 0 && inst.minLodTier == 0) {
                const float instDistSq = irx * irx + irz * irz;
                const bool isMicroFurniture = (inst.meshId == MESH_TRAFFIC_SIGNAL ||
                                               inst.meshId == MESH_BUS_SHELTER ||
                                               inst.meshId == MESH_ROAD_SIGN ||
                                               inst.meshId == MESH_COMPOUND_WALL ||
                                               inst.meshId == MESH_PARK_BENCH ||
                                               inst.meshId == MESH_SHRUB_GRASS);
                const bool isTreeMesh = (inst.meshId == MESH_TREE || inst.meshId == MESH_TREE_BROAD || inst.meshId == MESH_TREE_CYPRESS);
                const float baseMaxDist = (inst.meshId == MESH_SHRUB_GRASS)
                    ? 650.0f
                    : (isMicroFurniture ? 1150.0f : (isTreeMesh ? 2250.0f : 1750.0f));
                const float maxDist = baseMaxDist * m_lodDistScale;
                if (instDistSq > maxDist * maxDist) {
                    continue;
                }
            }

            const float maxExtent = std::max(inst.scale.y, std::max(inst.scale.x, inst.scale.z));
            if (!isSphereInCityFrustum(frustumPlanes, irx, inst.baseY + inst.scale.y * 0.5f, irz, maxExtent * 1.15f + 2.5f)) {
                continue;
            }

            CityInstanceGPU gpu;
            gpu.posYaw = glm::vec4(irx, inst.baseY, irz, inst.yawRad);
            gpu.scaleMat = glm::vec4(inst.scale, inst.matType);
            gpu.colorSeed = glm::vec4(inst.colorTint, inst.seedPhase);
            m_stagingPerMesh[inst.meshId].push_back(gpu);
        }

        // Gather animated Cars, Buses & Trucks along their exact curved spline tangents (LOD 0 only)
        if (chunkLod == 0 && !ch.vehicles.empty()) {
            for (const CityVehicleAgent& veh : ch.vehicles) {
                double wx = 0.0, wz = 0.0;
                float yaw = 0.0f, vMat = 8.0f;
                glm::vec3 vScale(1.0f);
                MeshId vMesh = MESH_CAR;
                computeVehicleWorldPose(ch, veh, wx, wz, yaw, vScale, vMesh, vMat);
                const float irx = static_cast<float>(wx - cameraWorldPos.x);
                const float irz = static_cast<float>(wz - cameraWorldPos.z);
                if (irx * irx + irz * irz > 1350.0f * 1350.0f) {
                    continue;
                }
                if (!isSphereInCityFrustum(frustumPlanes, irx, veh.currentY + 1.5f, irz, 6.0f)) {
                    continue;
                }

                CityInstanceGPU gpu;
                gpu.posYaw = glm::vec4(irx, veh.currentY, irz, yaw);
                gpu.scaleMat = glm::vec4(vScale, vMat);
                gpu.colorSeed = glm::vec4(veh.bodyColor, veh.seedPhase);
                m_stagingPerMesh[vMesh].push_back(gpu);
            }
        }
    }
    glBindVertexArray(0);

    // Emit airborne ambient AI traffic jets into MESH_AIRCRAFT_JET batch
    for (size_t i = 0; i < m_airTraffic.size(); ++i) {
        const AirTrafficAgent& air = m_airTraffic[i];
        if (!air.alive) {
            continue;
        }
        const float irx = static_cast<float>(air.worldX - cameraWorldPos.x);
        const float irz = static_cast<float>(air.worldZ - cameraWorldPos.z);
        if (irx * irx + irz * irz > (4200.0f * m_lodDistScale) * (4200.0f * m_lodDistScale)) {
            continue;
        }
        CityInstanceGPU gpu;
        gpu.posYaw = glm::vec4(irx, air.altitude, irz, air.yawRad);
        gpu.scaleMat = glm::vec4(air.span, air.height, air.length, 18.0f);
        gpu.colorSeed = glm::vec4(air.livery, static_cast<float>(i) * 0.27f);
        m_stagingPerMesh[MESH_AIRCRAFT_JET].push_back(gpu);
    }

    m_lastRenderedChunks = visibleChunkCount;

    // Pass 2: Instanced draw calls using dedicated per-mesh orphaned VBOs
    size_t totalInstances = 0;
    shader.setBool("uIsInstanced", true);

    for (size_t m = 0; m < MESH_COUNT; ++m) {
        const auto& list = m_stagingPerMesh[m];
        SharedMeshGL& mesh = m_meshes[m];
        if (list.empty() || mesh.vao == 0 || mesh.instanceVbo == 0) continue;

        const size_t bytesNeeded = list.size() * sizeof(CityInstanceGPU);
        glBindBuffer(GL_ARRAY_BUFFER, mesh.instanceVbo);
        if (bytesNeeded > mesh.instanceCapacityBytes) {
            mesh.instanceCapacityBytes = bytesNeeded * 2;
        }
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(mesh.instanceCapacityBytes), nullptr, GL_STREAM_DRAW);
        glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytesNeeded), list.data());
        glBindBuffer(GL_ARRAY_BUFFER, 0);

        glBindVertexArray(mesh.vao);
        glDrawElementsInstanced(GL_TRIANGLES,
                                mesh.indexCount,
                                GL_UNSIGNED_INT,
                                nullptr,
                                static_cast<GLsizei>(list.size()));
        totalInstances += list.size();
    }
    glBindVertexArray(0);
    m_lastRenderedInstances = totalInstances;
}

void City::renderShadowCascade(const Shader& shadowShader,
                               const glm::dvec3& cameraWorldPos,
                               const glm::mat4& lightViewProj,
                               float cascadeRadius,
                               int cascadeIdx,
                               float timeSeconds) {
    shadowShader.use();
    shadowShader.setMat4("uLightViewProj", lightViewProj);
    shadowShader.setFloat("uTime", timeSeconds);

    const std::array<glm::vec4, 6> frustumPlanes = extractCityFrustumPlanes(lightViewProj);
    for (size_t i = 0; i < MESH_COUNT; ++i) {
        m_stagingPerMesh[i].clear();
    }

    const float cullRad = cascadeRadius + 160.0f;
    const float cullRadSq = cullRad * cullRad;

    // Static bridges, overpasses, terminals & stadium structures
    shadowShader.setBool("uIsInstanced", false);
    for (const auto& kv : m_chunks) {
        const CityChunk& ch = kv.second;
        const float relX = static_cast<float>(ch.originX - cameraWorldPos.x);
        const float relZ = static_cast<float>(ch.originZ - cameraWorldPos.z);
        const glm::vec3 minPt(relX - 10.0f, ch.minY, relZ - 10.0f);
        const glm::vec3 maxPt(relX + m_chunkWorldSize + 10.0f, ch.maxY, relZ + m_chunkWorldSize + 10.0f);
        if (!isAabbInCityFrustum(frustumPlanes, minPt, maxPt)) {
            continue;
        }

        if (ch.roadVao != 0 && ch.roadIndexCount > 0) {
            shadowShader.setVec3("uChunkRelOffset", glm::vec3(relX, 0.0f, relZ));
            glBindVertexArray(ch.roadVao);
            glDrawElements(GL_TRIANGLES, ch.roadIndexCount, GL_UNSIGNED_INT, nullptr);
        }

        const float centerRelX = relX + m_chunkWorldSize * 0.5f;
        const float centerRelZ = relZ + m_chunkWorldSize * 0.5f;
        const float chunkDist = std::hypot(centerRelX, centerRelZ);
        if (chunkDist > cullRad + m_chunkWorldSize * 0.72f) continue;

        for (const CityInstanceRecord& inst : ch.instances) {
            if (inst.meshId == MESH_SHRUB_GRASS) continue; // Low ground grass doesn't need directional cascade shadow maps
            if (cascadeIdx >= 1 && (inst.meshId == MESH_PARK_BENCH || inst.meshId == MESH_ROAD_SIGN ||
                                    inst.meshId == MESH_TRAFFIC_SIGNAL || inst.meshId == MESH_BUS_SHELTER)) {
                continue;
            }
            if ((inst.meshId == MESH_TREE || inst.meshId == MESH_TREE_BROAD || inst.meshId == MESH_TREE_CYPRESS) &&
                m_vegetationScale < 0.99f && std::fmod(inst.seedPhase * 7.13f, 1.0f) > m_vegetationScale) {
                continue;
            }
            if (cascadeIdx >= 2 && inst.minLodTier == 0) continue;

            const float irx = static_cast<float>(inst.worldX - cameraWorldPos.x);
            const float irz = static_cast<float>(inst.worldZ - cameraWorldPos.z);
            const float instDistSq = irx * irx + irz * irz;
            if (instDistSq > cullRadSq) continue;
            // Dense tree cover dominates far-cascade vertex load while its small canopy
            // shadows are sub-texel at range; keep only the nearer half of distant cascades.
            if (cascadeIdx >= 1 &&
                (inst.meshId == MESH_TREE || inst.meshId == MESH_TREE_BROAD || inst.meshId == MESH_TREE_CYPRESS) &&
                instDistSq > cascadeRadius * cascadeRadius * 0.36f) {
                continue;
            }
            const float maxExtent = std::max(inst.scale.y, std::max(inst.scale.x, inst.scale.z));
            if (!isSphereInCityFrustum(frustumPlanes, irx, inst.baseY + inst.scale.y * 0.5f, irz, maxExtent * 1.15f + 2.5f)) {
                continue;
            }

            CityInstanceGPU gpu;
            gpu.posYaw = glm::vec4(irx, inst.baseY, irz, inst.yawRad);
            gpu.scaleMat = glm::vec4(inst.scale, inst.matType);
            gpu.colorSeed = glm::vec4(inst.colorTint, inst.seedPhase);
            m_stagingPerMesh[inst.meshId].push_back(gpu);
        }

        if (cascadeIdx == 0 && !ch.vehicles.empty()) {
            for (const CityVehicleAgent& veh : ch.vehicles) {
                double wx = 0.0, wz = 0.0;
                float yaw = 0.0f, vMat = 8.0f;
                glm::vec3 vScale(1.0f);
                MeshId vMesh = MESH_CAR;
                computeVehicleWorldPose(ch, veh, wx, wz, yaw, vScale, vMesh, vMat);
                const float irx = static_cast<float>(wx - cameraWorldPos.x);
                const float irz = static_cast<float>(wz - cameraWorldPos.z);
                if (irx * irx + irz * irz > cullRadSq) continue;

                CityInstanceGPU gpu;
                gpu.posYaw = glm::vec4(irx, veh.currentY, irz, yaw);
                gpu.scaleMat = glm::vec4(vScale, vMat);
                gpu.colorSeed = glm::vec4(veh.bodyColor, veh.seedPhase);
                m_stagingPerMesh[vMesh].push_back(gpu);
            }
        }
    }
    glBindVertexArray(0);

    if (cascadeIdx <= 1) {
        for (size_t i = 0; i < m_airTraffic.size(); ++i) {
            const AirTrafficAgent& air = m_airTraffic[i];
            if (!air.alive) continue;
            const float irx = static_cast<float>(air.worldX - cameraWorldPos.x);
            const float irz = static_cast<float>(air.worldZ - cameraWorldPos.z);
            if (irx * irx + irz * irz > cullRadSq) continue;
            CityInstanceGPU gpu;
            gpu.posYaw = glm::vec4(irx, air.altitude, irz, air.yawRad);
            gpu.scaleMat = glm::vec4(air.span, air.height, air.length, 18.0f);
            gpu.colorSeed = glm::vec4(air.livery, static_cast<float>(i) * 0.27f);
            m_stagingPerMesh[MESH_AIRCRAFT_JET].push_back(gpu);
        }
    }

    shadowShader.setBool("uIsInstanced", true);
    for (size_t m = 0; m < MESH_COUNT; ++m) {
        const auto& list = m_stagingPerMesh[m];
        SharedMeshGL& mesh = m_meshes[m];
        if (list.empty() || mesh.vao == 0 || mesh.instanceVbo == 0) continue;

        const size_t bytesNeeded = list.size() * sizeof(CityInstanceGPU);
        glBindBuffer(GL_ARRAY_BUFFER, mesh.instanceVbo);
        if (bytesNeeded > mesh.instanceCapacityBytes) {
            mesh.instanceCapacityBytes = bytesNeeded * 2;
        }
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(mesh.instanceCapacityBytes), nullptr, GL_STREAM_DRAW);
        glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytesNeeded), list.data());
        glBindBuffer(GL_ARRAY_BUFFER, 0);

        glBindVertexArray(mesh.vao);
        glDrawElementsInstanced(GL_TRIANGLES,
                                mesh.indexCount,
                                GL_UNSIGNED_INT,
                                nullptr,
                                static_cast<GLsizei>(list.size()));
    }
    glBindVertexArray(0);
}

void City::gatherNearbyColliders(double worldX,
                                 double worldZ,
                                 float searchRadius,
                                 std::vector<BuildingCollider>& outColliders) const {
    outColliders.clear();
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t centerCx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t centerCz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
    const int64_t chunkRad = static_cast<int64_t>(std::ceil(static_cast<double>(searchRadius) / chunkSize)) + 1;
    const double maxDistSq = static_cast<double>(searchRadius) * static_cast<double>(searchRadius);

    for (int64_t dz = -chunkRad; dz <= chunkRad; ++dz) {
        for (int64_t dx = -chunkRad; dx <= chunkRad; ++dx) {
            const auto it = m_chunks.find(ChunkCoord{ centerCx + dx, centerCz + dz });
            if (it == m_chunks.end()) continue;

            for (const BuildingCollider& bc : it->second.colliders) {
                const double bx = bc.centerX - worldX;
                const double bz = bc.centerZ - worldZ;
                const double pad = static_cast<double>(std::max(bc.halfWidth, bc.halfDepth)) + 25.0;
                if (bx * bx + bz * bz <= (maxDistSq + pad * pad + 2.0 * searchRadius * pad)) {
                    outColliders.push_back(bc);
                }
            }
        }
    }
}

void City::gatherNearbyTreeColliders(double worldX,
                                     double worldZ,
                                     float searchRadius,
                                     std::vector<TreeCollider>& outTrees) const {
    outTrees.clear();
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t centerCx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t centerCz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
    const int64_t chunkRad = static_cast<int64_t>(std::ceil(static_cast<double>(searchRadius) / chunkSize)) + 1;
    const double maxDistSq = static_cast<double>(searchRadius) * static_cast<double>(searchRadius);

    for (int64_t dz = -chunkRad; dz <= chunkRad; ++dz) {
        for (int64_t dx = -chunkRad; dx <= chunkRad; ++dx) {
            const auto it = m_chunks.find(ChunkCoord{ centerCx + dx, centerCz + dz });
            if (it == m_chunks.end()) continue;

            for (const TreeCollider& tc : it->second.treeColliders) {
                const double tx = tc.x - worldX;
                const double tz = tc.z - worldZ;
                const double reach = static_cast<double>(searchRadius + tc.crownRadius);
                if (tx * tx + tz * tz <= reach * reach && (tx * tx + tz * tz <= maxDistSq + reach * 8.0)) {
                    outTrees.push_back(tc);
                }
            }
        }
    }
}

void City::computeVehicleWorldPose(const CityChunk& ch,
                                   const CityVehicleAgent& veh,
                                   double& outWorldX,
                                   double& outWorldZ,
                                   float& outYaw,
                                   glm::vec3& outScale,
                                   MeshId& outMesh,
                                   float& outMatType) {
    constexpr float kLineCenters[6] = { 80.0f, 240.0f, 400.0f, 560.0f, 720.0f, 880.0f };
    if (veh.segmentIdx == -2) {
        const float laneSep = veh.positiveDir ? 2.1f : -2.1f;
        const float crossPos = veh.laneOffset + laneSep;
        outWorldX = ch.originX + (veh.alongZ ? crossPos : veh.posAlongChunk);
        outWorldZ = ch.originZ + (veh.alongZ ? veh.posAlongChunk : crossPos);
        const float dirSign = veh.positiveDir ? 1.0f : -1.0f;
        outYaw = veh.alongZ ? (veh.positiveDir ? 0.0f : glm::pi<float>())
                            : (dirSign * glm::half_pi<float>());
        outMesh = veh.isBus ? MESH_BUS : MESH_GSE_TRUCK;
        outScale = veh.isBus ? glm::vec3(2.8f, 3.3f, 10.6f) : glm::vec3(2.6f, 3.2f, 7.6f);
        outMatType = veh.isBus ? 9.0f : 20.0f;
        return;
    }
    const CityRoadSegmentData* seg = nullptr;
    if (!veh.wrapsChunk && veh.segmentIdx >= 0 && veh.segmentIdx < static_cast<int>(ch.roadSegments.size())) {
        seg = &ch.roadSegments[static_cast<size_t>(veh.segmentIdx)];
    } else {
        for (const CityRoadSegmentData& s : ch.roadSegments) {
            if (s.alongZ == veh.alongZ && s.lineIdx == veh.gridLineIndex && !s.isOverpass &&
                veh.posAlongChunk >= s.startAlong - 12.0f && veh.posAlongChunk <= s.endAlong + 12.0f) {
                seg = &s;
                break;
            }
        }
    }

    float crossCenter = kLineCenters[veh.gridLineIndex];
    float deriv = 0.0f;
    if (seg != nullptr) {
        const float clampedAlong = std::clamp(veh.posAlongChunk, seg->startAlong, seg->endAlong);
        evalSegmentCenter(*seg, clampedAlong, crossCenter, deriv);
    }
    const float latScale = std::min(1.42f, std::sqrt(1.0f + deriv * deriv));
    const float crossPos = crossCenter + veh.laneOffset * latScale;
    outWorldX = ch.originX + (veh.alongZ ? crossPos : veh.posAlongChunk);
    outWorldZ = ch.originZ + (veh.alongZ ? veh.posAlongChunk : crossPos);

    const float dirSign = veh.positiveDir ? 1.0f : -1.0f;
    outYaw = veh.alongZ
        ? std::atan2(dirSign * deriv, dirSign)
        : std::atan2(dirSign, dirSign * deriv);

    outMesh = MESH_CAR;
    outScale = glm::vec3(2.2f, 1.65f, 4.7f);
    outMatType = 8.0f;
    if (veh.isBus) {
        outMesh = MESH_BUS;
        outScale = glm::vec3(2.8f, 3.3f, 10.6f);
        outMatType = 9.0f;
    } else if (veh.isTruck) {
        outMesh = MESH_GSE_TRUCK;
        outScale = glm::vec3(2.6f, 3.2f, 7.6f);
        outMatType = 20.0f;
    }
}

void City::gatherAirTrafficColliders(double worldX,
                                     double worldZ,
                                     float searchRadius,
                                     std::vector<BuildingCollider>& outColliders) const {
    outColliders.clear();
    for (const AirTrafficAgent& air : m_airTraffic) {
        if (!air.alive) continue;
        const double dx = air.worldX - worldX;
        const double dz = air.worldZ - worldZ;
        const float halfSpan = std::max(air.span, air.length) * 0.5f;
        const double maxDist = static_cast<double>(searchRadius + halfSpan);
        if (dx * dx + dz * dz > maxDist * maxDist) {
            continue;
        }
        BuildingCollider bc;
        bc.centerX = air.worldX;
        bc.centerZ = air.worldZ;
        bc.minY = air.altitude - 1.5f;
        bc.maxY = air.altitude + air.height;
        bc.halfWidth = air.span * 0.45f;
        bc.halfDepth = air.length * 0.45f;
        bc.cosYaw = std::cos(air.yawRad);
        bc.sinYaw = std::sin(air.yawRad);
        bc.category = BuildingCategory::ParkedAircraft;
        outColliders.push_back(bc);
    }
}

bool City::getAirTrafficPosition(int index, glm::dvec3& outPos, float& outRadius) const {
    if (index < 0 || index >= static_cast<int>(m_airTraffic.size())) return false;
    const AirTrafficAgent& air = m_airTraffic[static_cast<size_t>(index)];
    if (!air.alive) return false;
    outPos = glm::dvec3(air.worldX, static_cast<double>(air.altitude + air.height * 0.45f), air.worldZ);
    outRadius = std::max(air.span, air.length) * 0.45f;
    return true;
}

bool City::destroyAirTraffic(int index) {
    if (index < 0 || index >= static_cast<int>(m_airTraffic.size())) return false;
    AirTrafficAgent& air = m_airTraffic[static_cast<size_t>(index)];
    if (!air.alive) return false;
    air.alive = false;
    air.respawnTimer = 50.0f;
    return true;
}

void City::gatherVehicleColliders(double worldX,
                                  double worldZ,
                                  float searchRadius,
                                  std::vector<BuildingCollider>& outColliders) const {
    outColliders.clear();
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t centerCx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t centerCz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
    const int64_t chunkRad = static_cast<int64_t>(std::ceil(static_cast<double>(searchRadius) / chunkSize)) + 1;
    const double maxDistSq = static_cast<double>(searchRadius) * static_cast<double>(searchRadius);

    for (int64_t dz = -chunkRad; dz <= chunkRad; ++dz) {
        for (int64_t dx = -chunkRad; dx <= chunkRad; ++dx) {
            const auto it = m_chunks.find(ChunkCoord{ centerCx + dx, centerCz + dz });
            if (it == m_chunks.end() || it->second.vehicles.empty()) continue;

            const CityChunk& ch = it->second;
            for (const CityVehicleAgent& veh : ch.vehicles) {
                double vx = 0.0, vz = 0.0;
                float yaw = 0.0f, vMat = 8.0f;
                glm::vec3 vScale(1.0f);
                MeshId vMesh = MESH_CAR;
                computeVehicleWorldPose(ch, veh, vx, vz, yaw, vScale, vMesh, vMat);

                const double ddx = vx - worldX;
                const double ddz = vz - worldZ;
                if (ddx * ddx + ddz * ddz > maxDistSq + 140.0) {
                    continue;
                }

                BuildingCollider vc;
                vc.centerX = vx;
                vc.centerZ = vz;
                vc.minY = veh.currentY;
                vc.maxY = veh.currentY + vScale.y;
                vc.halfWidth = vScale.x * 0.5f;
                vc.halfDepth = vScale.z * 0.5f;
                vc.cosYaw = std::cos(yaw);
                vc.sinYaw = std::sin(yaw);
                vc.category = BuildingCategory::GroundVehicle;
                outColliders.push_back(vc);
            }
        }
    }
}

SurfaceType City::classifySurfaceAt(double worldX,
                                    double worldZ,
                                    const Terrain& terrain,
                                    float& outSurfaceY) const {
    const float terrainH = terrain.getHeightAt(worldX, worldZ);
    const float waterLvl = terrain.getWaterLevel();

    float roadY = 0.0f;
    bool isBridge = false;
    if (sampleRoadSurfaceAt(worldX, worldZ, roadY, isBridge)) {
        outSurfaceY = roadY;
        if (isBridge) {
            return SurfaceType::Bridge;
        }

        const double chunkSize = static_cast<double>(m_chunkWorldSize);
        const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
        const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
        const auto it = m_chunks.find(ChunkCoord{ cx, cz });
        if (it != m_chunks.end() && it->second.hasAirport) {
            const float lx = static_cast<float>(worldX - it->second.originX);
            const float lz = static_cast<float>(worldZ - it->second.originZ);

            // 1. HAAB Bole International Airport exact boundaries (chunks (1,-1) & (2,-1))
            if (cz == -1 && (cx == 1 || cx == 2) && worldX >= 1180.0 && worldX <= 2850.0 && worldZ >= -810.0 && worldZ <= -85.0) {
                // Dual grooved asphalt runways: 07R/25L [1210..2790 x -268..-212], 07L/25R [1310..2690 x -162..-118]
                const bool onPrimaryRw = (worldX >= 1210.0 && worldX <= 2790.0 && worldZ >= -268.0 && worldZ <= -212.0);
                const bool onSecondRw  = (worldX >= 1310.0 && worldX <= 2690.0 && worldZ >= -162.0 && worldZ <= -118.0);
                if (onPrimaryRw || onSecondRw) {
                    return SurfaceType::AirportRunway;
                }

                // Parallel Taxiway Alpha [1210..2790 x -352..-326] & 6 Cross-Exits [-364..-158]
                const bool onTaxiAlpha = (worldX >= 1210.0 && worldX <= 2790.0 && worldZ >= -352.0 && worldZ <= -326.0);
                bool onCrossExit = false;
                if (worldZ >= -364.0 && worldZ <= -158.0) {
                    for (double cxConn : { 1340.0, 1545.0, 1810.0, 2090.0, 2390.0, 2740.0 }) {
                        if (std::abs(worldX - cxConn) <= 12.0) {
                            onCrossExit = true;
                            break;
                        }
                    }
                }
                if (onTaxiAlpha || onCrossExit) {
                    return SurfaceType::AirportTaxiway;
                }

                // Main Terminal Concrete Apron & Cargo Ramp
                if (worldX >= 1300.0 && worldX <= 2770.0 && worldZ >= -650.0 && worldZ <= -360.0) {
                    return SurfaceType::AirportApron;
                }

                // Terminal Curbside Access Road & Entrance Loop
                if ((worldX >= 1180.0 && worldX <= 2480.0 && worldZ >= -775.0 && worldZ <= -714.0) ||
                    (worldX >= 1180.0 && worldX <= 1340.0 && worldZ >= -720.0 && worldZ <= -545.0)) {
                    return SurfaceType::Road;
                }

                // Remaining open turf inside airport perimeter plateau
                return SurfaceType::AirportGrass;
            }

            // 2. Regional Satellite Airports exact boundaries
            if (!(cz == -1 && (cx == 1 || cx == 2)) && lx >= 446.0f && lx <= 692.0f && lz >= 444.0f && lz <= 922.0f) {
                if (lx >= 477.0f && lx <= 523.0f && lz >= 458.0f && lz <= 906.0f) {
                    return SurfaceType::AirportRunway;
                }
                const bool onRegTaxi = (lx >= 554.0f && lx <= 572.0f && lz >= 470.0f && lz <= 892.0f);
                bool onRegExit = false;
                if (lx >= 521.0f && lx <= 618.0f) {
                    for (float czPos : { 484.0f, 682.0f, 876.0f }) {
                        if (std::abs(lz - czPos) <= 9.0f) {
                            onRegExit = true;
                            break;
                        }
                    }
                }
                if (onRegTaxi || onRegExit) {
                    return SurfaceType::AirportTaxiway;
                }
                if (lx >= 594.0f && lx <= 682.0f && lz >= 516.0f && lz <= 848.0f) {
                    return SurfaceType::AirportApron;
                }
                return SurfaceType::AirportGrass;
            }
        }
        return SurfaceType::Road;
    }

    if (terrainH < waterLvl - 0.05f) {
        outSurfaceY = waterLvl;
        return SurfaceType::Water;
    }

    outSurfaceY = terrainH;
    return SurfaceType::Terrain;
}

RunwayDescriptor City::queryNearestRunway(double worldX,
                                          double worldZ,
                                          const Terrain& terrain) const {
    RunwayDescriptor best;
    double bestEdgeDistSq = std::numeric_limits<double>::max();

    auto considerRunway = [&](const RunwayDescriptor& rw) {
        // Compute shortest distance from point to oriented runway rectangle
        const double dx = worldX - rw.centerX;
        const double dz = worldZ - rw.centerZ;
        const double along = dx * rw.axisDir.x + dz * rw.axisDir.z;
        const double cross = -dx * rw.axisDir.z + dz * rw.axisDir.x;
        const double ex = std::max(0.0, std::abs(along) - static_cast<double>(rw.halfLength));
        const double ez = std::max(0.0, std::abs(cross) - static_cast<double>(rw.halfWidth));
        const double distSq = ex * ex + ez * ez;
        if (distSq < bestEdgeDistSq) {
            bestEdgeDistSq = distSq;
            best = rw;
        }
    };

    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));
    const int64_t rx = floorDiv(cx, 4);
    const int64_t rz = floorDiv(cz, 4);

    // Query HAAB surface elevation from loaded airport chunks if available
    float haabY = 42.25f;
    for (int64_t haabCx : { int64_t(1), int64_t(2) }) {
        const auto hIt = m_chunks.find(ChunkCoord{ haabCx, -1 });
        if (hIt != m_chunks.end()) {
            haabY = hIt->second.airportPadY + 0.10f;
            break;
        }
    }

    // 1. Consider HAAB Bole International Airport dual runways when in or near Addis region
    const MacroRegionPlan haabPlan = getMacroRegionPlan(0, -1);
    {
        RunwayDescriptor rwMain;
        rwMain.valid = true;
        rwMain.airportCode = haabPlan.airportCode;
        rwMain.designator = "07R/25L";
        rwMain.centerX = 2000.0;
        rwMain.centerZ = -240.0;
        rwMain.surfaceY = haabY;
        rwMain.halfLength = 790.0f;
        rwMain.halfWidth = 28.0f;
        rwMain.axisDir = glm::vec3(1.0f, 0.0f, 0.0f);
        considerRunway(rwMain);

        RunwayDescriptor rwSec;
        rwSec.valid = true;
        rwSec.airportCode = haabPlan.airportCode;
        rwSec.designator = "07L/25R";
        rwSec.centerX = 2000.0;
        rwSec.centerZ = -140.0;
        rwSec.surfaceY = haabY;
        rwSec.halfLength = 690.0f;
        rwSec.halfWidth = 22.0f;
        rwSec.axisDir = glm::vec3(1.0f, 0.0f, 0.0f);
        considerRunway(rwSec);
    }

    // 2. Consider nearest satellite regional airports across the 3x3 macro-region neighborhood
    for (int64_t drz = -1; drz <= 1; ++drz) {
        for (int64_t drx = -1; drx <= 1; ++drx) {
            const MacroRegionPlan plan = getMacroRegionPlan(rx + drx, rz + drz);
            if (plan.airportCode == "HAAB") continue;

            const double origX = static_cast<double>(plan.airportCx) * chunkSize;
            const double origZ = static_cast<double>(plan.airportCz) * chunkSize;
            float regY = terrain.getHeightAt(origX + 500.0, origZ + 682.0) + 0.33f;
            const auto rIt = m_chunks.find(ChunkCoord{ plan.airportCx, plan.airportCz });
            if (rIt != m_chunks.end() && rIt->second.hasAirport) {
                regY = rIt->second.airportPadY + 0.08f;
            }

            RunwayDescriptor regRw;
            regRw.valid = true;
            regRw.airportCode = plan.airportCode;
            regRw.designator = "18/36";
            regRw.centerX = origX + 500.0;
            regRw.centerZ = origZ + 682.0;
            regRw.surfaceY = regY;
            regRw.halfLength = 224.0f;
            regRw.halfWidth = 23.0f;
            regRw.axisDir = glm::vec3(0.0f, 0.0f, 1.0f);
            considerRunway(regRw);
        }
    }

    return best;
}

bool City::sampleRoadSurfaceAt(double worldX,
                                 double worldZ,
                                 float& outSurfaceY,
                                 bool& outIsBridge) const {
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));

    const auto it = m_chunks.find(ChunkCoord{ cx, cz });
    if (it == m_chunks.end()) {
        return false;
    }

    const CityChunk& ch = it->second;
    const float lx = static_cast<float>(worldX - ch.originX);
    const float lz = static_cast<float>(worldZ - ch.originZ);

    // 1. Check Bole International Airport Dual-Chunk Plateau OR Regional Satellite Airport Pad
    if (ch.coord.cz == -1 && ch.coord.cx == 1 && lx >= 220.0f && lz >= 150.0f && lz <= 875.0f) {
        outSurfaceY = ch.airportPadY + 0.10f;
        outIsBridge = false;
        return true;
    }
    if (ch.coord.cz == -1 && ch.coord.cx == 2 && lx <= 930.0f && lz >= 150.0f && lz <= 875.0f) {
        outSurfaceY = ch.airportPadY + 0.10f;
        outIsBridge = false;
        return true;
    }
    if (ch.hasAirport && !(ch.coord.cz == -1 && (ch.coord.cx == 1 || ch.coord.cx == 2)) &&
        lx >= 446.0f && lx <= 692.0f && lz >= 444.0f && lz <= 922.0f) {
        outSurfaceY = ch.airportPadY + 0.08f;
        outIsBridge = false;
        return true;
    }

    auto sampleSegHit = [&](const CityRoadSegmentData& seg, float& hitY, bool& hitBr) -> bool {
        if (seg.centerY.empty() || seg.leftY.size() != seg.centerY.size() || seg.rightY.size() != seg.centerY.size()) {
            return false;
        }
        const float along = seg.alongZ ? lz : lx;
        if (along < seg.startAlong - 0.1f || along > seg.endAlong + 0.1f) {
            return false;
        }
        float segCenter = seg.baseCross;
        float deriv = 0.0f;
        evalSegmentCenter(seg, std::clamp(along, seg.startAlong, seg.endAlong), segCenter, deriv);
        const float latScale = std::min(1.42f, std::sqrt(1.0f + deriv * deriv));
        const float rawOffset = seg.alongZ ? (lx - segCenter) : (lz - segCenter);
        const float offset = rawOffset / latScale;
        const float perpDist = std::abs(offset);
        const float totalHalfW = seg.halfWidth + seg.sidewalkWidth;
        if (perpDist > totalHalfW) {
            return false;
        }

        const float span = std::max(seg.endAlong - seg.startAlong, 0.01f);
        const float frac = std::clamp((along - seg.startAlong) / span, 0.0f, 1.0f);
        const size_t maxIdx = seg.centerY.size() - 1;
        const float fIdx = frac * static_cast<float>(maxIdx);
        const size_t i0 = static_cast<size_t>(std::floor(fIdx));
        const size_t i1 = std::min(i0 + 1, maxIdx);
        const float t = fIdx - static_cast<float>(i0);

        const float yL = seg.leftY[i0]   + t * (seg.leftY[i1]   - seg.leftY[i0]);
        const float yC = seg.centerY[i0] + t * (seg.centerY[i1] - seg.centerY[i0]);
        const float yR = seg.rightY[i0]  + t * (seg.rightY[i1]  - seg.rightY[i0]);

        const float latT = std::clamp(std::abs(offset) / seg.halfWidth, 0.0f, 1.0f);
        const float baseY = (offset < 0.0f) ? (yC + latT * (yL - yC)) : (yC + latT * (yR - yC));
        const bool br = (seg.isBridgeStep[i0] != 0u) || (seg.isBridgeStep[i1] != 0u);
        const bool onSidewalk = (perpDist > seg.halfWidth);

        hitY = baseY + (onSidewalk ? (br ? 1.05f : 0.16f) : 0.0f);
        hitBr = br;
        return true;
    };

    // 2. Priority check for Elevated Highway Overpass Viaducts
    for (const CityRoadSegmentData& seg : ch.roadSegments) {
        if (!seg.isOverpass) continue;
        if (sampleSegHit(seg, outSurfaceY, outIsBridge)) {
            return true;
        }
    }

    // 3. Check Terrain-Conforming Road Intersections (shifted centerX/centerZ 2x2 Grid Lookup)
    for (const CityIntersectionNodeData& node : ch.intersections) {
        const float outerW = node.halfW + 2.4f;
        const float outerD = node.halfD + 2.4f;
        if (std::abs(lx - node.centerX) <= outerW && std::abs(lz - node.centerZ) <= outerD) {
            const float u = std::clamp((lx - (node.centerX - node.halfW)) / (2.0f * node.halfW), 0.0f, 1.0f) * 2.0f;
            const float v = std::clamp((lz - (node.centerZ - node.halfD)) / (2.0f * node.halfD), 0.0f, 1.0f) * 2.0f;
            const int cxI = std::min(1, static_cast<int>(std::floor(u)));
            const int czI = std::min(1, static_cast<int>(std::floor(v)));
            const float fu = u - static_cast<float>(cxI);
            const float fv = v - static_cast<float>(czI);
            const float y00 = node.gridY[czI][cxI];
            const float y10 = node.gridY[czI][cxI + 1];
            const float y01 = node.gridY[czI + 1][cxI];
            const float y11 = node.gridY[czI + 1][cxI + 1];
            const float interpY = y00 * (1 - fu) * (1 - fv) + y10 * fu * (1 - fv) + y01 * (1 - fu) * fv + y11 * fu * fv;
            const bool onSidewalk = (std::abs(lx - node.centerX) > node.halfW) || (std::abs(lz - node.centerZ) > node.halfD);
            outSurfaceY = interpY + (onSidewalk ? (node.isBridge ? 1.05f : 0.16f) : 0.0f);
            outIsBridge = node.isBridge;
            return true;
        }
    }

    // 4. Check All Curved & Straight Road Segments
    for (const CityRoadSegmentData& seg : ch.roadSegments) {
        if (seg.isOverpass) continue;
        if (sampleSegHit(seg, outSurfaceY, outIsBridge)) {
            return true;
        }
    }

    return false;
}

CityRegionTelemetry City::queryTelemetryAt(double worldX, double worldZ, const Terrain& terrain) const {
    CityRegionTelemetry tel;
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));

    const int64_t rx = floorDiv(cx, 4);
    const int64_t rz = floorDiv(cz, 4);
    const MacroRegionPlan currentPlan = getMacroRegionPlan(rx, rz);
    const bool inAddisMetro = (rx >= -2 && rx <= 1 && rz >= -2 && rz <= 1 &&
                               std::hypot(worldX - 400.0, worldZ + 550.0) < 4600.0);

    if (inAddisMetro) {
        tel.regionName = getMacroRegionPlan(0, -1).regionName;
    } else {
        const auto chunkIt = m_chunks.find(ChunkCoord{ cx, cz });
        if (chunkIt != m_chunks.end()) {
            tel.regionName = chunkIt->second.regionName;
        } else {
            tel.regionName = currentPlan.regionName;
        }
    }
    tel.zoneName = classifyAddisDistrict(worldX, worldZ, terrain);

    // Count all physical buildings within a 1.5 km radar radius around the aircraft
    int count = 0;
    const double radarSq = 1500.0 * 1500.0;
    for (int64_t dz = -2; dz <= 2; ++dz) {
        for (int64_t dx = -2; dx <= 2; ++dx) {
            const auto it = m_chunks.find(ChunkCoord{ cx + dx, cz + dz });
            if (it == m_chunks.end()) continue;
            for (const BuildingCollider& bc : it->second.colliders) {
                const double bdx = bc.centerX - worldX;
                const double bdz = bc.centerZ - worldZ;
                if (bdx * bdx + bdz * bdz <= radarSq) {
                    ++count;
                }
            }
        }
    }
    tel.nearbyBuildings = count;

    // Locate the nearest regional airport across the 3x3 macro-region neighborhood (prioritize HAAB inside Addis Metro)
    if (inAddisMetro) {
        const double aptX = 1950.0;
        const double aptZ = -240.0;
        const double ddx = aptX - worldX;
        const double ddz = aptZ - worldZ;
        const double dSq = ddx * ddx + ddz * ddz;
        tel.nearestAirport.found = true;
        tel.nearestAirport.code = getMacroRegionPlan(0, -1).airportCode;
        tel.nearestAirport.worldX = aptX;
        tel.nearestAirport.worldZ = aptZ;
        tel.nearestAirport.worldY = terrain.getHeightAt(aptX, aptZ) + 4.0f;
        tel.nearestAirport.distanceKm = static_cast<float>(std::sqrt(dSq) / 1000.0);
        float deg = glm::degrees(std::atan2(static_cast<float>(ddx), static_cast<float>(-ddz)));
        if (deg < 0.0f) deg += 360.0f;
        tel.nearestAirport.bearingDeg = deg;
        return tel;
    }

    double bestDistSq = std::numeric_limits<double>::max();
    for (int64_t drz = -1; drz <= 1; ++drz) {
        for (int64_t drx = -1; drx <= 1; ++drx) {
            const MacroRegionPlan plan = getMacroRegionPlan(rx + drx, rz + drz);
            const bool isHaab = (plan.airportCode == "HAAB");
            const double aptX = isHaab ? 1950.0 : (static_cast<double>(plan.airportCx) * chunkSize + 500.0);
            const double aptZ = isHaab ? -240.0 : (static_cast<double>(plan.airportCz) * chunkSize + 682.0);
            const double ddx = aptX - worldX;
            const double ddz = aptZ - worldZ;
            const double dSq = ddx * ddx + ddz * ddz;
            if (dSq < bestDistSq) {
                bestDistSq = dSq;
                tel.nearestAirport.found = true;
                tel.nearestAirport.code = plan.airportCode;
                tel.nearestAirport.worldX = aptX;
                tel.nearestAirport.worldZ = aptZ;
                tel.nearestAirport.worldY = terrain.getHeightAt(aptX, aptZ) + 4.0f;
                tel.nearestAirport.distanceKm = static_cast<float>(std::sqrt(dSq) / 1000.0);

                // Compass bearing in degrees (0=North/-Z, 90=East/+X, 180=South/+Z, 270=West/-X)
                float deg = glm::degrees(std::atan2(static_cast<float>(ddx), static_cast<float>(-ddz)));
                if (deg < 0.0f) deg += 360.0f;
                tel.nearestAirport.bearingDeg = deg;
            }
        }
    }

    return tel;
}

bool City::verifyRoadContinuityAcrossChunks(int64_t cx, int64_t cz, const Terrain& /*terrain*/) const {
    const auto itBase  = m_chunks.find(ChunkCoord{ cx, cz });
    const auto itEast  = m_chunks.find(ChunkCoord{ cx + 1, cz });
    const auto itSouth = m_chunks.find(ChunkCoord{ cx, cz + 1 });
    if (itBase == m_chunks.end() || itEast == m_chunks.end() || itSouth == m_chunks.end()) {
        return false;
    }

    constexpr float kLineCenters[6] = { 80.0f, 240.0f, 400.0f, 560.0f, 720.0f, 880.0f };
    const double chunkSize = static_cast<double>(m_chunkWorldSize);

    // Verify actual baked East border segments match across seam x = (cx+1)*960
    const double seamX = static_cast<double>(cx + 1) * chunkSize;
    for (int i = 0; i < 6; ++i) {
        const double rz = static_cast<double>(cz) * chunkSize + kLineCenters[i];
        float yW = 0.0f, yE = 0.0f;
        bool bW = false, bE = false;
        const bool hasW = sampleRoadSurfaceAt(seamX - 0.001, rz, yW, bW);
        const bool hasE = sampleRoadSurfaceAt(seamX + 0.001, rz, yE, bE);
        if (hasW != hasE) {
            return false; // Disconnected road ending right on chunk border!
        }
        if (hasW && std::abs(yW - yE) > 0.05f) {
            return false; // Vertical step discontinuity across seam!
        }
    }

    // Verify actual baked South border segments match across seam z = (cz+1)*960
    const double seamZ = static_cast<double>(cz + 1) * chunkSize;
    for (int i = 0; i < 6; ++i) {
        const double rx = static_cast<double>(cx) * chunkSize + kLineCenters[i];
        float yN = 0.0f, yS = 0.0f;
        bool bN = false, bS = false;
        const bool hasN = sampleRoadSurfaceAt(rx, seamZ - 0.001, yN, bN);
        const bool hasS = sampleRoadSurfaceAt(rx, seamZ + 0.001, yS, bS);
        if (hasN != hasS) {
            return false;
        }
        if (hasN && std::abs(yN - yS) > 0.05f) {
            return false;
        }
    }
    return true;
}

bool City::verifyChunkHasValidRoadNetwork(int64_t cx, int64_t cz) const {
    const auto it = m_chunks.find(ChunkCoord{ cx, cz });
    if (it == m_chunks.end()) {
        std::cerr << "[VerifyRoad] Missing chunk (" << cx << "," << cz << ")\n";
        return false;
    }

    const CityChunk& ch = it->second;
    for (const CityRoadSegmentData& seg : ch.roadSegments) {
        if (seg.centerY.size() < 2) {
            std::cerr << "[VerifyRoad] Too few vertices in segment.\n";
            return false;
        }
        for (float yVal : seg.centerY) {
            if (!std::isfinite(yVal)) {
                std::cerr << "[VerifyRoad] Non-finite Y in segment.\n";
                return false;
            }
        }
        // Check longitudinal continuity against steep terrain pitch bounds
        for (size_t k = 1; k < seg.centerY.size(); ++k) {
            const float diff = std::abs(seg.centerY[k] - seg.centerY[k - 1]);
            if (diff > 10.5f) {
                std::cerr << "[VerifyRoad] Chunk (" << cx << "," << cz << ") seg line=" << seg.lineIdx
                          << " alongZ=" << seg.alongZ << " k=" << k
                          << " yPrev=" << seg.centerY[k - 1] << " yCurr=" << seg.centerY[k]
                          << " diff=" << diff << "\n";
                return false;
            }
        }
    }
    return true;
}

bool City::verifyNoIsolatedRoadSegments(int64_t cx, int64_t cz, const Terrain& terrain) const {
    const int64_t baseGx = cx * 6LL;
    const int64_t baseGz = cz * 6LL;
    const LocalRoadGraph graph = buildSolvedRoadGraph(
        baseGx - 10, baseGz - 10, 26, 26,
        [&](int64_t x0, int64_t z0, int64_t x1, int64_t z1) {
            return isBaseRoadCandidate(x0, z0, x1, z1, terrain);
        },
        [&](int64_t x0, int64_t z0, int64_t x1, int64_t z1) {
            return isPinnedAirportRoadEdge(x0, z0, x1, z1);
        }
    );

    for (int gzOff = 10; gzOff < 16; ++gzOff) {
        for (int gxOff = 10; gxOff < 16; ++gxOff) {
            if (graph.pinnedNode[static_cast<size_t>(gzOff) * graph.nx + gxOff] != 0) continue;
            const int deg = graph.nodeDegree(gxOff, gzOff);
            if (deg == 1) {
                const int64_t ngx = graph.minGx + gxOff;
                const int64_t ngz = graph.minGz + gzOff;
                std::cerr << "[VerifyRoad] Dangling dead-end node in chunk (" << cx << "," << cz
                          << ") at gx=" << ngx << " gz=" << ngz << "\n";
                return false;
            }
        }
    }
    return true;
}

bool City::verifyRoadSlopesWithinLimits(int64_t cx, int64_t cz, const Terrain& /*terrain*/) const {
    const auto it = m_chunks.find(ChunkCoord{ cx, cz });
    if (it == m_chunks.end()) {
        return false;
    }

    const float maxAllowedStepGrade = m_roadConfig.suburbanMaxStepGrade * 1.25f;
    const float maxAllowedAlongGrade = m_roadConfig.mountainMaxAlongGrade * 1.15f;
    for (const CityRoadSegmentData& seg : it->second.roadSegments) {
        if (seg.isOverpass || seg.isPinnedConnector || seg.centerY.size() < 2) continue;
        bool hasBridge = false;
        for (uint8_t br : seg.isBridgeStep) {
            if (br != 0u) {
                hasBridge = true;
                break;
            }
        }
        if (hasBridge) continue;

        const float segLen = std::max(10.0f, seg.endAlong - seg.startAlong);
        const float alongGrade = std::abs(seg.centerY.back() - seg.centerY.front()) / segLen;
        if (alongGrade > maxAllowedAlongGrade) {
            std::cerr << "[VerifyRoad] Excessive road along-grade in chunk (" << cx << "," << cz
                      << "): alongGrade=" << alongGrade << " > " << maxAllowedAlongGrade << "\n";
            return false;
        }
        const float stepLen = segLen / static_cast<float>(seg.centerY.size() - 1);
        for (size_t k = 1; k < seg.centerY.size(); ++k) {
            const float stepGrade = std::abs(seg.centerY[k] - seg.centerY[k - 1]) / stepLen;
            if (stepGrade > maxAllowedStepGrade) {
                std::cerr << "[VerifyRoad] Excessive road step grade in chunk (" << cx << "," << cz
                          << "): grade=" << stepGrade << " > " << maxAllowedStepGrade << "\n";
                return false;
            }
        }
    }
    return true;
}

bool City::verifyBuildingsRestOnTerrain(int64_t cx, int64_t cz, const Terrain& terrain) const {
    const auto it = m_chunks.find(ChunkCoord{ cx, cz });
    if (it == m_chunks.end()) {
        return false;
    }

    // Verify every building's foundation base sits at or below terrain height at center & corners (zero floating gaps!)
    for (const BuildingCollider& bc : it->second.colliders) {
        if (bc.maxY <= bc.minY + 3.0f) {
            return false;
        }
        // Airport structures & street obstacles rest on paved pads, road curbs, or elevated bridges
        if (bc.category == BuildingCategory::AirportStructure || bc.category == BuildingCategory::StreetObstacle) {
            continue;
        }
        const float hCenter = terrain.getHeightAt(bc.centerX, bc.centerZ);
        if (bc.minY > hCenter + 0.1f) {
            return false;
        }
        for (float sx : { -bc.halfWidth, bc.halfWidth }) {
            for (float sz : { -bc.halfDepth, bc.halfDepth }) {
                const double wx = bc.centerX + static_cast<double>(sx * bc.cosYaw + sz * bc.sinYaw);
                const double wz = bc.centerZ + static_cast<double>(-sx * bc.sinYaw + sz * bc.cosYaw);
                const float hc = terrain.getHeightAt(wx, wz);
                if (bc.minY > hc + 0.25f) {
                    return false;
                }
            }
        }
    }
    return true;
}
