#include "Terrain.h"
#include "AssetPath.h"
#include "MacroRegionPlan.h"

#include <GLFW/glfw3.h>
#include <glm/gtc/matrix_transform.hpp>

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <random>

namespace {

inline double fadeQuintic(double t) {
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

inline double lerpDouble(double a, double b, double t) {
    return a + t * (b - a);
}

inline double grad2D(int hash, double x, double z) {
    switch (hash & 7) {
    case 0: return  x + z;
    case 1: return -x + z;
    case 2: return  x - z;
    case 3: return -x - z;
    case 4: return  x;
    case 5: return -x;
    case 6: return  z;
    default: return -z;
    }
}

} // namespace

Terrain::Terrain(int chunkQuads, float cellSize, uint32_t seed)
    : m_chunkQuads(chunkQuads),
      m_cellSize(cellSize),
      m_chunkWorldSize(static_cast<float>(chunkQuads) * cellSize),
      m_seed(seed) {
}

Terrain::~Terrain() {
    releaseAllGL();
}

void Terrain::destroyChunk(TerrainChunk& chunk) {
    if (chunk.vbo != 0) { glDeleteBuffers(1, &chunk.vbo); chunk.vbo = 0; }
    if (chunk.vao != 0) { glDeleteVertexArrays(1, &chunk.vao); chunk.vao = 0; }
    if (chunk.waterVbo != 0) { glDeleteBuffers(1, &chunk.waterVbo); chunk.waterVbo = 0; }
    if (chunk.waterVao != 0) { glDeleteVertexArrays(1, &chunk.waterVao); chunk.waterVao = 0; }
}

void Terrain::releaseAllGL() {
    for (auto& kv : m_chunks) {
        destroyChunk(kv.second);
    }
    m_chunks.clear();

    if (m_sharedEbo != 0) { glDeleteBuffers(1, &m_sharedEbo); m_sharedEbo = 0; }
    if (m_sharedWaterEbo != 0) { glDeleteBuffers(1, &m_sharedWaterEbo); m_sharedWaterEbo = 0; }
    if (m_sharedShadowEbo != 0) { glDeleteBuffers(1, &m_sharedShadowEbo); m_sharedShadowEbo = 0; }

    GLuint textures[4] = { m_texSand, m_texGrass, m_texRock, m_texSnow };
    glDeleteTextures(4, textures);
    m_texSand = m_texGrass = m_texRock = m_texSnow = 0;
}

bool Terrain::initialize() {
    releaseAllGL();
    m_anisoSupported = (glfwExtensionSupported("GL_EXT_texture_filter_anisotropic") == GLFW_TRUE);
    if (m_anisoSupported) {
        constexpr GLenum kMaxAnisoEnum = 0x84FF; // GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT
        glGetFloatv(kMaxAnisoEnum, &m_maxHwAnisotropy);
        m_maxHwAnisotropy = std::max(1.0f, m_maxHwAnisotropy);
    }
    initPermutationTable();
    buildSharedIndexBuffers();
    if (!loadTextures()) {
        std::cerr << "[Terrain Warning] One or more terrain textures failed to load.\n";
    }
    update(0.0, 0.0, glm::vec3(0.0f, 0.0f, -1.0f), true);
    return true;
}

void Terrain::setCitySeed(uint32_t citySeed) {
    if (m_citySeed == citySeed) {
        return;
    }
    m_citySeed = citySeed;
    for (auto& kv : m_chunks) {
        destroyChunk(kv.second);
    }
    m_chunks.clear();
}

void Terrain::applyGraphicsSettings(int textureQuality, int anisotropyLevel, int loadRadius, int unloadRadius) {
    m_loadRadius = std::clamp(loadRadius, 2, 7);
    m_unloadRadius = std::clamp(unloadRadius, m_loadRadius + 1, 9);

    const int safeTexQ = std::clamp(textureQuality, 0, 3);
    const bool needTexReload = (safeTexQ != m_textureQuality) || (m_texGrass == 0);
    m_textureQuality = safeTexQ;
    m_anisotropyLevel = std::clamp(anisotropyLevel, 1, 16);

    if (needTexReload) {
        GLuint old[4] = { m_texSand, m_texGrass, m_texRock, m_texSnow };
        glDeleteTextures(4, old);
        m_texSand = m_texGrass = m_texRock = m_texSnow = 0;
        loadTextures();
    } else {
        applyTextureAnisotropy();
    }
}

void Terrain::initPermutationTable() {
    m_perm.resize(512);
    std::vector<int> p(256);
    std::iota(p.begin(), p.end(), 0);
    std::mt19937 rng(m_seed);
    std::shuffle(p.begin(), p.end(), rng);
    for (int i = 0; i < 256; ++i) {
        m_perm[i] = p[i];
        m_perm[i + 256] = p[i];
    }
}

void Terrain::buildSharedIndexBuffers() {
    const int vertsPerSide = m_chunkQuads + 1;
    m_sharedIndices.clear();
    m_sharedIndices.reserve(static_cast<size_t>(m_chunkQuads) * m_chunkQuads * 6);

    for (int z = 0; z < m_chunkQuads; ++z) {
        for (int x = 0; x < m_chunkQuads; ++x) {
            const uint32_t tl = static_cast<uint32_t>(z * vertsPerSide + x);
            const uint32_t tr = tl + 1;
            const uint32_t bl = static_cast<uint32_t>((z + 1) * vertsPerSide + x);
            const uint32_t br = bl + 1;

            m_sharedIndices.push_back(tl);
            m_sharedIndices.push_back(bl);
            m_sharedIndices.push_back(tr);

            m_sharedIndices.push_back(tr);
            m_sharedIndices.push_back(bl);
            m_sharedIndices.push_back(br);
        }
    }

    glGenBuffers(1, &m_sharedEbo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_sharedEbo);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(m_sharedIndices.size() * sizeof(uint32_t)),
        m_sharedIndices.data(),
        GL_STATIC_DRAW
    );
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);

    // Coarse step-2 index buffer: distant shadow cascades draw every other grid vertex
    // (a quarter of the triangles) from the same chunk VBO.
    m_sharedShadowIndices.clear();
    const int coarseStep = 2;
    const int coarseQuads = m_chunkQuads / coarseStep;
    if (coarseQuads >= 1 && (m_chunkQuads % coarseStep) == 0) {
        m_sharedShadowIndices.reserve(static_cast<size_t>(coarseQuads) * coarseQuads * 6);
        for (int z = 0; z < coarseQuads; ++z) {
            for (int x = 0; x < coarseQuads; ++x) {
                const int vx = x * coarseStep;
                const int vz = z * coarseStep;
                const uint32_t tl = static_cast<uint32_t>(vz * vertsPerSide + vx);
                const uint32_t tr = static_cast<uint32_t>(vz * vertsPerSide + vx + coarseStep);
                const uint32_t bl = static_cast<uint32_t>((vz + coarseStep) * vertsPerSide + vx);
                const uint32_t br = static_cast<uint32_t>((vz + coarseStep) * vertsPerSide + vx + coarseStep);
                m_sharedShadowIndices.push_back(tl);
                m_sharedShadowIndices.push_back(bl);
                m_sharedShadowIndices.push_back(tr);
                m_sharedShadowIndices.push_back(tr);
                m_sharedShadowIndices.push_back(bl);
                m_sharedShadowIndices.push_back(br);
            }
        }
        glGenBuffers(1, &m_sharedShadowEbo);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_sharedShadowEbo);
        glBufferData(
            GL_ELEMENT_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(m_sharedShadowIndices.size() * sizeof(uint32_t)),
            m_sharedShadowIndices.data(),
            GL_STATIC_DRAW
        );
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    }

    // Lightweight 8x8 water grid index buffer shared by chunks containing valleys below water level
    constexpr int waterQuads = 8;
    const int wVerts = waterQuads + 1;
    m_sharedWaterIndices.clear();
    m_sharedWaterIndices.reserve(waterQuads * waterQuads * 6);
    for (int z = 0; z < waterQuads; ++z) {
        for (int x = 0; x < waterQuads; ++x) {
            const uint32_t tl = static_cast<uint32_t>(z * wVerts + x);
            const uint32_t tr = tl + 1;
            const uint32_t bl = static_cast<uint32_t>((z + 1) * wVerts + x);
            const uint32_t br = bl + 1;

            m_sharedWaterIndices.push_back(tl);
            m_sharedWaterIndices.push_back(bl);
            m_sharedWaterIndices.push_back(tr);

            m_sharedWaterIndices.push_back(tr);
            m_sharedWaterIndices.push_back(bl);
            m_sharedWaterIndices.push_back(br);
        }
    }

    glGenBuffers(1, &m_sharedWaterEbo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_sharedWaterEbo);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(m_sharedWaterIndices.size() * sizeof(uint32_t)),
        m_sharedWaterIndices.data(),
        GL_STATIC_DRAW
    );
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}

double Terrain::perlin2D(double x, double z) const {
    const double fx = std::floor(x);
    const double fz = std::floor(z);
    const int xi = static_cast<int>(static_cast<int64_t>(fx) & 255LL);
    const int zi = static_cast<int>(static_cast<int64_t>(fz) & 255LL);

    const double xf = x - fx;
    const double zf = z - fz;

    const double u = fadeQuintic(xf);
    const double v = fadeQuintic(zf);

    const int aa = m_perm[m_perm[xi] + zi];
    const int ab = m_perm[m_perm[xi] + zi + 1];
    const int ba = m_perm[m_perm[xi + 1] + zi];
    const int bb = m_perm[m_perm[xi + 1] + zi + 1];

    const double x1 = lerpDouble(grad2D(aa, xf, zf), grad2D(ba, xf - 1.0, zf), u);
    const double x2 = lerpDouble(grad2D(ab, xf, zf - 1.0), grad2D(bb, xf - 1.0, zf - 1.0), u);
    return lerpDouble(x1, x2, v);
}

double Terrain::fbm2D(double x, double z, int octaves, double lacunarity, double gain) const {
    double sum = 0.0;
    double amplitude = 0.5;
    double frequency = 1.0;
    double norm = 0.0;

    for (int i = 0; i < octaves; ++i) {
        sum += amplitude * perlin2D(x * frequency, z * frequency);
        norm += amplitude;
        frequency *= lacunarity;
        amplitude *= gain;
    }
    return (norm > 0.0) ? (sum / norm) : 0.0;
}

double Terrain::ridgedFbm2D(double x, double z, int octaves, double lacunarity, double gain) const {
    double sum = 0.0;
    double amplitude = 0.5;
    double frequency = 1.0;
    double weight = 1.0;
    double norm = 0.0;

    for (int i = 0; i < octaves; ++i) {
        double n = 1.0 - std::abs(perlin2D(x * frequency, z * frequency));
        n = n * n * weight;
        weight = std::clamp(n * 1.6, 0.25, 1.0);
        sum += n * amplitude;
        norm += amplitude;
        frequency *= lacunarity;
        amplitude *= gain;
    }
    return (norm > 0.0) ? (sum / norm) : 0.0;
}

namespace {

double quinticSmooth(double edge0, double edge1, double x) {
    if (edge0 == edge1) return (x >= edge1) ? 1.0 : 0.0;
    const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

double smoothBoxMask(double x, double z, double minX, double maxX, double minZ, double maxZ, double feather) {
    const double mx = quinticSmooth(minX - feather, minX, x) * (1.0 - quinticSmooth(maxX, maxX + feather, x));
    const double mz = quinticSmooth(minZ - feather, minZ, z) * (1.0 - quinticSmooth(maxZ, maxZ + feather, z));
    return mx * mz;
}

} // namespace

float Terrain::sampleProceduralHeight(double worldX, double worldZ) const {
    // Global infinite terrain noise field (continues endlessly outside the Addis basin)
    const double warpX = fbm2D(worldX * 0.00045 + 13.7, worldZ * 0.00045 - 8.2, 3, 2.0, 0.5) * 260.0;
    const double warpZ = fbm2D(worldX * 0.00045 - 21.3, worldZ * 0.00045 + 19.1, 3, 2.0, 0.5) * 260.0;
    const double wx = worldX + warpX;
    const double wz = worldZ + warpZ;

    const double biomeMask = std::clamp(fbm2D(wx * 0.00038, wz * 0.00038, 4, 2.0, 0.5) * 1.45 + 0.52, 0.0, 1.0);
    const double ridgeMask = std::pow(biomeMask, 1.45);

    const double baseHills = fbm2D(wx * 0.00105, wz * 0.00105, 5, 2.05, 0.5) * 125.0;
    const double alpineRidges = ridgedFbm2D(wx * 0.00080 + 4.2, wz * 0.00080 - 2.9, 6, 2.1, 0.52) * 560.0;
    const double gullySpurs = ridgedFbm2D(wx * 0.0022 + 9.4, wz * 0.0022 - 6.2, 4, 2.08, 0.5) * 86.0;
    const double valleyErosion = std::abs(fbm2D(wx * 0.0016 - 3.7, wz * 0.0016 + 5.1, 3, 2.0, 0.5)) * 42.0;
    const double fineDetail = fbm2D(worldX * 0.0055, worldZ * 0.0055, 3, 2.0, 0.45) * 16.0;

    double globalHeight = 24.0 + baseHills + ridgeMask * (alpineRidges + gullySpurs - valleyErosion * 0.45) + fineDetail;
    if (globalHeight < 4.0) {
        globalHeight = 4.0 + (globalHeight - 4.0) * 0.7;
    }

    // Distance from Addis Ababa metropolitan core: smoothly blend back into endless world beyond ~6.4 km
    const double dxCore = worldX - 500.0;
    const double dzCore = worldZ + 700.0;
    const double coreDist = std::sqrt(dxCore * dxCore + dzCore * dzCore);
    const double regionalWeight = 1.0 - quinticSmooth(5000.0, 6800.0, coreDist);

    // Level outer macro-region satellite city basins & regional airports so no town sits on cliffs or buried runways
    if (regionalWeight < 0.9999) {
        const double chunkSz = static_cast<double>(m_chunkWorldSize);
        const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSz));
        const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSz));
        const int64_t rx = MacroRegionMath::floorDiv(cx, 4);
        const int64_t rz = MacroRegionMath::floorDiv(cz, 4);

        for (int64_t drz = -1; drz <= 1; ++drz) {
            for (int64_t drx = -1; drx <= 1; ++drx) {
                const MacroRegionMath::MacroRegionSeedInfo info =
                    MacroRegionMath::computeMacroRegionSeedInfo(m_citySeed, rx + drx, rz + drz);
                if (!info.hasSatelliteHub) {
                    continue;
                }

                const double hcx = (static_cast<double>(info.hubCx) + 0.5) * chunkSz;
                const double hcz = (static_cast<double>(info.hubCz) + 0.5) * chunkSz;
                const double dHub = std::hypot(worldX - hcx, worldZ - hcz);

                const double aptOrigX = static_cast<double>(info.airportCx) * chunkSz;
                const double aptOrigZ = static_cast<double>(info.airportCz) * chunkSz;
                const double aptMask = smoothBoxMask(
                    worldX, worldZ,
                    aptOrigX + 415.0, aptOrigX + 725.0,
                    aptOrigZ + 410.0, aptOrigZ + 950.0,
                    185.0
                );

                if (dHub >= 2300.0 && aptMask <= 0.0001) {
                    continue;
                }

                const double rawHubElev = 44.0 + fbm2D(hcx * 0.00042 + 2.1, hcz * 0.00042 - 1.3, 2, 2.0, 0.5) * 30.0;
                const double baseHubElev = std::clamp(rawHubElev, 36.0, 74.0);

                if (dHub < 2300.0) {
                    const double hubMask = 1.0 - quinticSmooth(1350.0, 2250.0, dHub);
                    const double satUrbanH = baseHubElev
                        + fbm2D(worldX * 0.0013 + 3.1, worldZ * 0.0013 - 1.7, 3, 2.0, 0.5) * 6.5
                        + fbm2D(worldX * 0.0042, worldZ * 0.0042, 2, 2.0, 0.45) * 1.5;
                    globalHeight = globalHeight * (1.0 - hubMask) + satUrbanH * hubMask;
                }
                if (aptMask > 0.0001) {
                    globalHeight = globalHeight * (1.0 - aptMask) + baseHubElev * aptMask;
                }
            }
        }
    }

    if (regionalWeight <= 0.0001) {
        return static_cast<float>(globalHeight);
    }

    // 1. Gently rolling Addis Ababa Urban Highland Basin (~38-52 m) + Varied Countryside Foothills (~28-92 m)
    const double urbanRolling = 43.0
        + fbm2D(worldX * 0.0013 + 3.1, worldZ * 0.0013 - 1.7, 3, 2.0, 0.5) * 7.2
        + fbm2D(worldX * 0.0042, worldZ * 0.0042, 2, 2.0, 0.45) * 1.8;

    const double countryHills = fbm2D(wx * 0.00095 - 5.4, wz * 0.00095 + 7.2, 4, 2.05, 0.5) * 42.0;
    const double countryRidges = ridgedFbm2D(wx * 0.00062, wz * 0.00062, 4, 2.08, 0.5) * 58.0;
    const double haabApproachQuiet = smoothBoxMask(worldX, worldZ, 2600.0, 4100.0, -480.0, 40.0, 260.0);
    const double countryRelief = (countryHills + countryRidges) * (1.0 - haabApproachQuiet * 0.78);
    const double countryRolling = 48.0 + countryRelief + fbm2D(worldX * 0.0042, worldZ * 0.0042, 2, 2.0, 0.45) * 2.4;

    const double urbanMask = smoothBoxMask(worldX, worldZ, -1380.0, 1080.0, -1040.0, 560.0, 340.0);
    double addisHeight = countryRolling * (1.0 - urbanMask) + urbanRolling * urbanMask;

    // 2. Dramatic Entoto Mountain Range & Escarpment Ridges (North of z = -1040 + outer Ethiopian highland ring)
    const double northMountainMask = quinticSmooth(-1040.0, -1420.0, worldZ)
                                   * smoothBoxMask(worldX, worldZ, -3800.0, 4000.0, -5200.0, -980.0, 520.0);
    const double outerRingMask = quinticSmooth(2400.0, 3650.0, coreDist) * (1.0 - haabApproachQuiet * 0.85);
    const double mountainMask = std::max(northMountainMask, outerRingMask * 0.88);

    if (mountainMask > 0.001) {
        const double northClimb = quinticSmooth(-1060.0, -2550.0, worldZ);
        const double outerClimb = quinticSmooth(2400.0, 4400.0, coreDist);
        const double rangeClimb = std::max(northClimb, outerClimb * 0.90);
        const double massifMod  = 0.65 + 0.65 * std::clamp(fbm2D(wx * 0.00052 - 4.1, wz * 0.00052 + 2.8, 3, 2.0, 0.5) + 0.5, 0.0, 1.0);
        const double ridgeShape = ridgedFbm2D(wx * 0.00088 + 6.3, wz * 0.00088 - 4.8, 5, 2.10, 0.52);
        const double spurErosion = ridgedFbm2D(wx * 0.0024 + 5.1, wz * 0.0024 - 8.3, 4, 2.08, 0.50) * 54.0;
        const double drainageCut = std::abs(fbm2D(wx * 0.0018 + 11.2, wz * 0.0018 - 7.5, 3, 2.0, 0.5)) * 34.0;
        const double hillDetail = fbm2D(worldX * 0.0026 + 1.9, worldZ * 0.0026 - 3.3, 4, 2.0, 0.48) * 28.0;
        double mountainHeight = 56.0 + rangeClimb * 112.0 * massifMod
                              + (0.28 + rangeClimb * 0.82) * (ridgeShape * 235.0 * massifMod + spurErosion - drainageCut * 0.45)
                              + hillDetail;

        // Entoto Cascade Gorge & Waterfall Escarpment around x = -820, z = -1520
        const double streamCenterX = -820.0 + 75.0 * std::sin((worldZ + 1500.0) * 0.0042);
        const double streamDist = std::abs(worldX - streamCenterX);
        const double gorgeCorridor = smoothBoxMask(worldX, worldZ, streamCenterX - 115.0, streamCenterX + 115.0, -2450.0, -1140.0, 95.0);
        if (gorgeCorridor > 0.001) {
            const double channelFactor = 1.0 - quinticSmooth(16.0, 106.0, streamDist);
            const double innerBedIncision = (1.0 - quinticSmooth(9.5, 28.0, streamDist)) * 2.8;
            // Sculpted cliff cascade drop at z = -1520: highland rim (112 m) plunging to lower gorge basin (36 m)
            const double upperBench = quinticSmooth(-1475.0, -1555.0, worldZ);
            const double gorgeFloor = 36.0 + upperBench * 74.0 + quinticSmooth(-1555.0, -2300.0, worldZ) * 28.0 - innerBedIncision;
            const double poolDepression = (1.0 - quinticSmooth(0.0, 62.0, std::hypot(worldX + 820.0, worldZ + 1445.0))) * 7.5;
            const double targetGorge = gorgeFloor - poolDepression;
            mountainHeight = mountainHeight * (1.0 - gorgeCorridor * channelFactor * 0.92)
                           + targetGorge * (gorgeCorridor * channelFactor * 0.92);
        }

        addisHeight = addisHeight * (1.0 - mountainMask) + mountainHeight * mountainMask;
    }

    // 3. Kebena / Akaki Urban River Valley & Channel (crosses z = -40 at x = 400 for viaduct bridge, routes south before airport)
    if (worldX > -1650.0 && worldX < 1260.0 && worldZ > -420.0 && worldZ < 1150.0) {
        double riverZ = -40.0 + 36.0 * std::sin((worldX - 400.0) * 0.0042);
        if (worldX > 760.0) {
            const double bendT = quinticSmooth(760.0, 1080.0, worldX);
            riverZ += bendT * (worldX - 760.0) * 1.45;
        }
        const double distRiver = std::abs(worldZ - riverZ);
        const double valleySlope = 1.0 - quinticSmooth(34.0, 145.0, distRiver);
        const double channelCut  = 1.0 - quinticSmooth(12.0, 38.0, distRiver);
        if (valleySlope > 0.001) {
            const double terraceTarget = 10.5 + fbm2D(worldX * 0.004, worldZ * 0.004, 2, 2.0, 0.5) * 1.8;
            addisHeight = addisHeight * (1.0 - valleySlope) + terraceTarget * valleySlope;
        }
        if (channelCut > 0.001) {
            const double riverBed = -5.0 + fbm2D(worldX * 0.015, worldZ * 0.015, 2, 2.0, 0.5) * 1.1;
            addisHeight = addisHeight * (1.0 - channelCut) + riverBed * channelCut;
        }
    }

    // 4. Flat Bole International Airport Plateau (HAAB: spans chunks (1, -1) and (2, -1) strictly level at 42.0 m)
    const double airportMask = smoothBoxMask(worldX, worldZ, 1185.0, 2890.0, -795.0, -55.0, 200.0);
    if (airportMask > 0.0001) {
        addisHeight = addisHeight * (1.0 - airportMask) + 42.0 * airportMask;
    }

    const double finalHeight = globalHeight * (1.0 - regionalWeight) + addisHeight * regionalWeight;
    return static_cast<float>(finalHeight);
}

glm::vec3 Terrain::computeElevationColor(float height, float slopeFactor) {
    const glm::vec3 riverSilt(0.30f, 0.27f, 0.21f);
    const glm::vec3 savannaGrass(0.22f, 0.30f, 0.16f);
    const glm::vec3 highlandMeadow(0.30f, 0.33f, 0.19f);
    const glm::vec3 basaltRock(0.34f, 0.31f, 0.27f);
    const glm::vec3 peakSnow(0.92f, 0.95f, 0.99f);

    glm::vec3 color = savannaGrass;
    if (height < 4.5f) {
        const float t = std::clamp((height + 8.0f) / 12.5f, 0.0f, 1.0f);
        color = glm::mix(riverSilt, savannaGrass, t);
    } else if (height < 120.0f) {
        const float t = (height - 4.5f) / 115.5f;
        color = glm::mix(savannaGrass, highlandMeadow, t);
    } else if (height < 460.0f) {
        const float t = (height - 120.0f) / 340.0f;
        color = glm::mix(highlandMeadow, basaltRock, std::clamp(t * 1.15f, 0.0f, 1.0f));
    } else {
        const float t = std::clamp((height - 460.0f) / 130.0f, 0.0f, 1.0f);
        color = glm::mix(basaltRock, peakSnow, t);
    }

    const float rockExpose = std::clamp((slopeFactor - 0.18f) * 2.5f, 0.0f, 1.0f);
    color = glm::mix(color, basaltRock, rockExpose * 0.88f);
    return color;
}

void Terrain::createChunk(const ChunkCoord& coord) {
    TerrainChunk chunk;
    chunk.coord = coord;
    chunk.originX = static_cast<double>(coord.cx) * static_cast<double>(m_chunkWorldSize);
    chunk.originZ = static_cast<double>(coord.cz) * static_cast<double>(m_chunkWorldSize);

    const int vertsPerSide = m_chunkQuads + 1;
    const size_t totalVerts = static_cast<size_t>(vertsPerSide) * vertsPerSide;
    chunk.heights.resize(totalVerts);

    // Sample a 1-cell border around the chunk so central-difference normals match seamlessly across chunk edges
    const int padPerSide = vertsPerSide + 2;
    std::vector<float> paddedHeights(static_cast<size_t>(padPerSide) * padPerSide);

    float minH = 1e9f;
    float maxH = -1e9f;

    for (int pz = 0; pz < padPerSide; ++pz) {
        const double worldZ = chunk.originZ + static_cast<double>(pz - 1) * static_cast<double>(m_cellSize);
        for (int px = 0; px < padPerSide; ++px) {
            const double worldX = chunk.originX + static_cast<double>(px - 1) * static_cast<double>(m_cellSize);
            const float h = sampleProceduralHeight(worldX, worldZ);
            paddedHeights[static_cast<size_t>(pz) * padPerSide + px] = h;
        }
    }

    std::vector<TerrainVertex> vertices(totalVerts);
    const float invQuads = 1.0f / static_cast<float>(m_chunkQuads);
    const float twoDx = 2.0f * m_cellSize;

    for (int z = 0; z < vertsPerSide; ++z) {
        const float localZ = static_cast<float>(z) * m_cellSize;
        const int pz = z + 1;
        for (int x = 0; x < vertsPerSide; ++x) {
            const float localX = static_cast<float>(x) * m_cellSize;
            const int px = x + 1;

            const float h  = paddedHeights[static_cast<size_t>(pz) * padPerSide + px];
            const float hL = paddedHeights[static_cast<size_t>(pz) * padPerSide + (px - 1)];
            const float hR = paddedHeights[static_cast<size_t>(pz) * padPerSide + (px + 1)];
            const float hD = paddedHeights[static_cast<size_t>(pz - 1) * padPerSide + px];
            const float hU = paddedHeights[static_cast<size_t>(pz + 1) * padPerSide + px];

            const size_t idx = static_cast<size_t>(z) * vertsPerSide + x;
            chunk.heights[idx] = h;
            minH = std::min(minH, h);
            maxH = std::max(maxH, h);

            const glm::vec3 normal = glm::normalize(glm::vec3(
                -(hR - hL) / twoDx,
                1.0f,
                -(hU - hD) / twoDx
            ));
            const float slopeFactor = 1.0f - std::clamp(normal.y, 0.0f, 1.0f);

            TerrainVertex v;
            v.position = glm::vec3(localX, h, localZ);
            v.normal = normal;
            // Normalized [0..1] chunk UV tiles integer cycles seamlessly across boundaries
            v.texCoord = glm::vec2(static_cast<float>(x) * invQuads, static_cast<float>(z) * invQuads);
            v.color = computeElevationColor(h, slopeFactor);
            vertices[idx] = v;
        }
    }

    chunk.minHeight = minH;
    chunk.maxHeight = maxH;
    chunk.hasWater = (minH < m_waterLevel + 1.0f);
    chunk.indexCount = static_cast<uint32_t>(m_sharedIndices.size());
    chunk.shadowIndexCount = static_cast<uint32_t>(m_sharedShadowIndices.size());

    glGenVertexArrays(1, &chunk.vao);
    glGenBuffers(1, &chunk.vbo);

    glBindVertexArray(chunk.vao);
    glBindBuffer(GL_ARRAY_BUFFER, chunk.vbo);
    glBufferData(
        GL_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(vertices.size() * sizeof(TerrainVertex)),
        vertices.data(),
        GL_STATIC_DRAW
    );
    // Attach the shared EBO directly to this VAO
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_sharedEbo);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                          reinterpret_cast<void*>(offsetof(TerrainVertex, position)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                          reinterpret_cast<void*>(offsetof(TerrainVertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                          reinterpret_cast<void*>(offsetof(TerrainVertex, texCoord)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                          reinterpret_cast<void*>(offsetof(TerrainVertex, color)));

    glBindVertexArray(0);

    // Optional lightweight water mesh for chunks dipping below sea/lake level
    if (chunk.hasWater) {
        constexpr int waterQuads = 8;
        const int wVerts = waterQuads + 1;
        const float wStep = m_chunkWorldSize / static_cast<float>(waterQuads);
        std::vector<TerrainVertex> waterVerts(static_cast<size_t>(wVerts) * wVerts);

        for (int z = 0; z < wVerts; ++z) {
            const float lz = static_cast<float>(z) * wStep;
            for (int x = 0; x < wVerts; ++x) {
                const float lx = static_cast<float>(x) * wStep;
                TerrainVertex wv;
                wv.position = glm::vec3(lx, m_waterLevel, lz);
                wv.normal = glm::vec3(0.0f, 1.0f, 0.0f);
                wv.texCoord = glm::vec2(static_cast<float>(x) / waterQuads, static_cast<float>(z) / waterQuads);
                wv.color = glm::vec3(0.08f, 0.34f, 0.48f);
                waterVerts[static_cast<size_t>(z) * wVerts + x] = wv;
            }
        }

        chunk.waterIndexCount = static_cast<uint32_t>(m_sharedWaterIndices.size());
        glGenVertexArrays(1, &chunk.waterVao);
        glGenBuffers(1, &chunk.waterVbo);

        glBindVertexArray(chunk.waterVao);
        glBindBuffer(GL_ARRAY_BUFFER, chunk.waterVbo);
        glBufferData(
            GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(waterVerts.size() * sizeof(TerrainVertex)),
            waterVerts.data(),
            GL_STATIC_DRAW
        );
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_sharedWaterEbo);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                              reinterpret_cast<void*>(offsetof(TerrainVertex, position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                              reinterpret_cast<void*>(offsetof(TerrainVertex, normal)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                              reinterpret_cast<void*>(offsetof(TerrainVertex, texCoord)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, sizeof(TerrainVertex),
                              reinterpret_cast<void*>(offsetof(TerrainVertex, color)));
        glBindVertexArray(0);
    }

    m_chunks.emplace(coord, std::move(chunk));
}

void Terrain::update(double playerX, double playerZ, const glm::vec3& forwardDir, bool synchronousLoad) {
    const int64_t centerCx = static_cast<int64_t>(std::floor(playerX / static_cast<double>(m_chunkWorldSize)));
    const int64_t centerCz = static_cast<int64_t>(std::floor(playerZ / static_cast<double>(m_chunkWorldSize)));

    // 1. Unload distant chunks to bound RAM and VRAM usage cleanly
    for (auto it = m_chunks.begin(); it != m_chunks.end();) {
        const int64_t dx = std::abs(it->first.cx - centerCx);
        const int64_t dz = std::abs(it->first.cz - centerCz);
        if (dx > m_unloadRadius || dz > m_unloadRadius) {
            destroyChunk(it->second);
            it = m_chunks.erase(it);
        } else {
            ++it;
        }
    }

    // 2. Collect missing chunks within load radius (extended +1 ahead along flight direction)
    const int64_t lookAheadX = (forwardDir.x > 0.35f) ? 1 : (forwardDir.x < -0.35f ? -1 : 0);
    const int64_t lookAheadZ = (forwardDir.z > 0.35f) ? 1 : (forwardDir.z < -0.35f ? -1 : 0);

    struct PendingChunk {
        ChunkCoord coord;
        double score;
    };
    std::vector<PendingChunk> missing;

    const int64_t minX = centerCx - m_loadRadius + std::min<int64_t>(0, lookAheadX);
    const int64_t maxX = centerCx + m_loadRadius + std::max<int64_t>(0, lookAheadX);
    const int64_t minZ = centerCz - m_loadRadius + std::min<int64_t>(0, lookAheadZ);
    const int64_t maxZ = centerCz + m_loadRadius + std::max<int64_t>(0, lookAheadZ);

    for (int64_t cz = minZ; cz <= maxZ; ++cz) {
        for (int64_t cx = minX; cx <= maxX; ++cx) {
            const ChunkCoord cc{ cx, cz };
            if (m_chunks.find(cc) != m_chunks.end()) {
                continue;
            }
            const double dx = static_cast<double>(cx - centerCx);
            const double dz = static_cast<double>(cz - centerCz);
            const double distSq = dx * dx + dz * dz;
            // Prioritize closest chunks and chunks directly ahead of the aircraft nose
            const double aheadDot = dx * static_cast<double>(forwardDir.x) + dz * static_cast<double>(forwardDir.z);
            const double priority = distSq - std::max(0.0, aheadDot) * 1.25;
            missing.push_back({ cc, priority });
        }
    }

    if (missing.empty()) return;

    std::sort(missing.begin(), missing.end(), [](const PendingChunk& a, const PendingChunk& b) {
        return a.score < b.score;
    });

    const size_t limit = synchronousLoad
        ? missing.size()
        : std::min(missing.size(), static_cast<size_t>(m_maxChunksPerFrame));

    for (size_t i = 0; i < limit; ++i) {
        createChunk(missing[i].coord);
    }
}

std::array<glm::vec4, 6> Terrain::extractFrustumPlanes(const glm::mat4& vp) {
    // Gribb-Hartmann frustum plane extraction from column-major GLM matrix
    std::array<glm::vec4, 6> planes{};
    for (int i = 0; i < 4; ++i) planes[0][i] = vp[i][3] + vp[i][0]; // Left
    for (int i = 0; i < 4; ++i) planes[1][i] = vp[i][3] - vp[i][0]; // Right
    for (int i = 0; i < 4; ++i) planes[2][i] = vp[i][3] + vp[i][1]; // Bottom
    for (int i = 0; i < 4; ++i) planes[3][i] = vp[i][3] - vp[i][1]; // Top
    for (int i = 0; i < 4; ++i) planes[4][i] = vp[i][3] + vp[i][2]; // Near
    for (int i = 0; i < 4; ++i) planes[5][i] = vp[i][3] - vp[i][2]; // Far
    for (glm::vec4& p : planes) {
        const float len = glm::length(glm::vec3(p));
        if (len > 1e-6f) p /= len;
    }
    return planes;
}

bool Terrain::isAabbInFrustum(const std::array<glm::vec4, 6>& planes,
                              const glm::vec3& minPt,
                              const glm::vec3& maxPt) {
    for (const glm::vec4& plane : planes) {
        const glm::vec3 pVertex(
            plane.x >= 0.0f ? maxPt.x : minPt.x,
            plane.y >= 0.0f ? maxPt.y : minPt.y,
            plane.z >= 0.0f ? maxPt.z : minPt.z
        );
        if (glm::dot(glm::vec3(plane), pVertex) + plane.w < 0.0f) {
            return false;
        }
    }
    return true;
}

void Terrain::renderSolid(const Shader& shader,
                          const glm::dvec3& cameraWorldPos,
                          const glm::mat4& viewProjMatrix,
                          float timeSeconds) const {
    shader.use();
    shader.setFloat("uTime", timeSeconds);
    shader.setFloat("uWaterLevel", m_waterLevel);
    constexpr double kWorldWrapPeriod = 8192.0;
    const double wrapX = cameraWorldPos.x - std::floor(cameraWorldPos.x / kWorldWrapPeriod) * kWorldWrapPeriod;
    const double wrapZ = cameraWorldPos.z - std::floor(cameraWorldPos.z / kWorldWrapPeriod) * kWorldWrapPeriod;
    shader.setVec2("uTerrainWorldOffset", glm::vec2(static_cast<float>(wrapX), static_cast<float>(wrapZ)));

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m_texSand);
    shader.setInt("uTexSand", 0);

    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, m_texGrass);
    shader.setInt("uTexGrass", 1);

    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, m_texRock);
    shader.setInt("uTexRock", 2);

    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, m_texSnow);
    shader.setInt("uTexSnow", 3);

    const std::array<glm::vec4, 6> frustumPlanes = extractFrustumPlanes(viewProjMatrix);
    m_visibleChunks.clear();
    if (m_visibleChunks.capacity() < m_chunks.size()) {
        m_visibleChunks.reserve(m_chunks.size());
    }

    // Collect & distance-sort visible chunks front-to-back to maximize hardware Early-Z culling
    const float halfSize = m_chunkWorldSize * 0.5f;
    for (const auto& kv : m_chunks) {
        const TerrainChunk& chunk = kv.second;
        const float relX = static_cast<float>(chunk.originX - cameraWorldPos.x);
        const float relZ = static_cast<float>(chunk.originZ - cameraWorldPos.z);

        const glm::vec3 minPt(relX, chunk.minHeight - 2.0f, relZ);
        const glm::vec3 maxPt(relX + m_chunkWorldSize, std::max(chunk.maxHeight, m_waterLevel) + 2.0f, relZ + m_chunkWorldSize);
        if (!isAabbInFrustum(frustumPlanes, minPt, maxPt)) {
            continue;
        }
        const float cx = relX + halfSize;
        const float cz = relZ + halfSize;
        m_visibleChunks.push_back({ cx * cx + cz * cz, &chunk });
    }

    std::sort(m_visibleChunks.begin(), m_visibleChunks.end(), [](const auto& a, const auto& b) {
        return a.first < b.first;
    });

    // Pass 1: Solid terrain chunks in front-to-back order
    shader.setBool("uIsWater", false);
    for (const auto& entry : m_visibleChunks) {
        const TerrainChunk& chunk = *entry.second;
        const float relX = static_cast<float>(chunk.originX - cameraWorldPos.x);
        const float relZ = static_cast<float>(chunk.originZ - cameraWorldPos.z);
        const glm::mat4 model = glm::translate(glm::mat4(1.0f), glm::vec3(relX, 0.0f, relZ));
        shader.setMat4("uModel", model);

        glBindVertexArray(chunk.vao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(chunk.indexCount), GL_UNSIGNED_INT, nullptr);
    }

    m_lastRenderedChunks = m_visibleChunks.size();
    glBindVertexArray(0);
}

void Terrain::renderWater(const Shader& shader,
                          const glm::dvec3& cameraWorldPos) const {
    if (m_visibleChunks.empty()) return;

    shader.use();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    shader.setBool("uIsWater", true);

    for (const auto& entry : m_visibleChunks) {
        const TerrainChunk* chunk = entry.second;
        if (!chunk->hasWater || chunk->waterVao == 0) continue;
        const float relX = static_cast<float>(chunk->originX - cameraWorldPos.x);
        const float relZ = static_cast<float>(chunk->originZ - cameraWorldPos.z);
        const glm::mat4 model = glm::translate(glm::mat4(1.0f), glm::vec3(relX, 0.0f, relZ));
        shader.setMat4("uModel", model);

        glBindVertexArray(chunk->waterVao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(chunk->waterIndexCount), GL_UNSIGNED_INT, nullptr);
    }

    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glBindVertexArray(0);
}

void Terrain::render(const Shader& shader,
                     const glm::dvec3& cameraWorldPos,
                     const glm::mat4& viewProjMatrix,
                     float timeSeconds) const {
    renderSolid(shader, cameraWorldPos, viewProjMatrix, timeSeconds);
    renderWater(shader, cameraWorldPos);
}

void Terrain::renderShadowCascade(const Shader& shadowShader,
                                  const glm::dvec3& cameraWorldPos,
                                  const glm::mat4& lightViewProj,
                                  bool lowDetail) const {
    const std::array<glm::vec4, 6> frustumPlanes = extractFrustumPlanes(lightViewProj);
    const bool useCoarse = lowDetail && m_sharedShadowEbo != 0;
    for (const auto& kv : m_chunks) {
        const TerrainChunk& chunk = kv.second;
        const float relX = static_cast<float>(chunk.originX - cameraWorldPos.x);
        const float relZ = static_cast<float>(chunk.originZ - cameraWorldPos.z);
        const glm::vec3 minPt(relX, chunk.minHeight - 2.0f, relZ);
        const glm::vec3 maxPt(relX + m_chunkWorldSize, chunk.maxHeight + 2.0f, relZ + m_chunkWorldSize);
        if (!isAabbInFrustum(frustumPlanes, minPt, maxPt)) {
            continue;
        }
        const glm::mat4 model = glm::translate(glm::mat4(1.0f), glm::vec3(relX, 0.0f, relZ));
        shadowShader.setMat4("uModel", model);
        glBindVertexArray(chunk.vao);
        if (useCoarse && chunk.shadowIndexCount > 0) {
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_sharedShadowEbo);
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(chunk.shadowIndexCount), GL_UNSIGNED_INT, nullptr);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_sharedEbo);
        } else {
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(chunk.indexCount), GL_UNSIGNED_INT, nullptr);
        }
    }
    glBindVertexArray(0);
}

void Terrain::applyTextureAnisotropy() const {
    if (!m_anisoSupported) return;
    constexpr GLenum kTexAnisoEnum = 0x84FE; // GL_TEXTURE_MAX_ANISOTROPY_EXT
    const float targetAniso = std::min(static_cast<float>(m_anisotropyLevel), m_maxHwAnisotropy);
    for (GLuint texId : { m_texSand, m_texGrass, m_texRock, m_texSnow }) {
        if (texId == 0) continue;
        glBindTexture(GL_TEXTURE_2D, texId);
        glTexParameterf(GL_TEXTURE_2D, kTexAnisoEnum, targetAniso);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
}

GLuint Terrain::loadTexture2D(const std::string& relativePath, int targetResolution) const {
    const std::string resolved = AssetPath::resolve(relativePath);
    int width = 0, height = 0, channels = 0;
    stbi_set_flip_vertically_on_load(1);
    unsigned char* data = stbi_load(resolved.c_str(), &width, &height, &channels, 4);
    if (!data) {
        std::cerr << "[Texture Error] Failed to load texture: " << resolved << "\n";
        return 0;
    }

    int finalW = width;
    int finalH = height;
    const unsigned char* uploadPtr = data;
    std::vector<unsigned char> resizedBuf;

    // Box-downsample dynamically for Low (256) and Medium (512) texture quality presets
    if (targetResolution > 0 && (width > targetResolution || height > targetResolution)) {
        finalW = std::min(width, targetResolution);
        finalH = std::min(height, targetResolution);
        resizedBuf.resize(static_cast<size_t>(finalW) * finalH * 4);
        const int stepX = std::max(1, width / finalW);
        const int stepY = std::max(1, height / finalH);
        for (int y = 0; y < finalH; ++y) {
            for (int x = 0; x < finalW; ++x) {
                int sum[4] = { 0, 0, 0, 0 };
                int samples = 0;
                for (int sy = 0; sy < stepY; ++sy) {
                    const int srcY = std::min(height - 1, y * stepY + sy);
                    for (int sx = 0; sx < stepX; ++sx) {
                        const int srcX = std::min(width - 1, x * stepX + sx);
                        const size_t sIdx = (static_cast<size_t>(srcY) * width + srcX) * 4;
                        sum[0] += data[sIdx + 0];
                        sum[1] += data[sIdx + 1];
                        sum[2] += data[sIdx + 2];
                        sum[3] += data[sIdx + 3];
                        ++samples;
                    }
                }
                const size_t dIdx = (static_cast<size_t>(y) * finalW + x) * 4;
                resizedBuf[dIdx + 0] = static_cast<unsigned char>(sum[0] / samples);
                resizedBuf[dIdx + 1] = static_cast<unsigned char>(sum[1] / samples);
                resizedBuf[dIdx + 2] = static_cast<unsigned char>(sum[2] / samples);
                resizedBuf[dIdx + 3] = static_cast<unsigned char>(sum[3] / samples);
            }
        }
        uploadPtr = resizedBuf.data();
    }

    GLuint texId = 0;
    glGenTextures(1, &texId);
    glBindTexture(GL_TEXTURE_2D, texId);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, finalW, finalH, 0, GL_RGBA, GL_UNSIGNED_BYTE, uploadPtr);
    glGenerateMipmap(GL_TEXTURE_2D);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    if (m_anisoSupported) {
        constexpr GLenum kTexAnisoEnum = 0x84FE;
        glTexParameterf(GL_TEXTURE_2D, kTexAnisoEnum, std::min(static_cast<float>(m_anisotropyLevel), m_maxHwAnisotropy));
    }

    glBindTexture(GL_TEXTURE_2D, 0);
    stbi_image_free(data);
    return texId;
}

bool Terrain::loadTextures() {
    const int targetRes = (m_textureQuality == 0) ? 256 : ((m_textureQuality == 1) ? 512 : 1024);
    m_texSand  = loadTexture2D("textures/terrain/sand.png", targetRes);
    m_texGrass = loadTexture2D("textures/terrain/grass.png", targetRes);
    m_texRock  = loadTexture2D("textures/terrain/rock.png", targetRes);
    m_texSnow  = loadTexture2D("textures/terrain/snow.png", targetRes);
    return m_texSand != 0 && m_texGrass != 0 && m_texRock != 0 && m_texSnow != 0;
}

float Terrain::getHeightAt(double worldX, double worldZ) const {
    const double chunkSize = static_cast<double>(m_chunkWorldSize);
    const int64_t cx = static_cast<int64_t>(std::floor(worldX / chunkSize));
    const int64_t cz = static_cast<int64_t>(std::floor(worldZ / chunkSize));

    const auto it = m_chunks.find(ChunkCoord{ cx, cz });
    if (it == m_chunks.end()) {
        // Fallback to continuous procedural height if probing outside currently loaded radius
        return sampleProceduralHeight(worldX, worldZ);
    }

    const TerrainChunk& chunk = it->second;
    const double fx = (worldX - chunk.originX) / static_cast<double>(m_cellSize);
    const double fz = (worldZ - chunk.originZ) / static_cast<double>(m_cellSize);

    const double clampedFx = std::clamp(fx, 0.0, static_cast<double>(m_chunkQuads) - 1e-6);
    const double clampedFz = std::clamp(fz, 0.0, static_cast<double>(m_chunkQuads) - 1e-6);

    const int x0 = static_cast<int>(std::floor(clampedFx));
    const int z0 = static_cast<int>(std::floor(clampedFz));
    const float u = static_cast<float>(clampedFx - static_cast<double>(x0));
    const float v = static_cast<float>(clampedFz - static_cast<double>(z0));

    const int vertsPerSide = m_chunkQuads + 1;
    const float hTL = chunk.heights[static_cast<size_t>(z0) * vertsPerSide + x0];
    const float hTR = chunk.heights[static_cast<size_t>(z0) * vertsPerSide + (x0 + 1)];
    const float hBL = chunk.heights[static_cast<size_t>(z0 + 1) * vertsPerSide + x0];
    const float hBR = chunk.heights[static_cast<size_t>(z0 + 1) * vertsPerSide + (x0 + 1)];

    if (u + v <= 1.0f) {
        return hTL + u * (hTR - hTL) + v * (hBL - hTL);
    }
    return hBR + (1.0f - u) * (hBL - hBR) + (1.0f - v) * (hTR - hBR);
}

glm::vec3 Terrain::getNormalAt(double worldX, double worldZ) const {
    const double eps = static_cast<double>(m_cellSize) * 0.5;
    const float hL = getHeightAt(worldX - eps, worldZ);
    const float hR = getHeightAt(worldX + eps, worldZ);
    const float hD = getHeightAt(worldX, worldZ - eps);
    const float hU = getHeightAt(worldX, worldZ + eps);
    return glm::normalize(glm::vec3(
        -(hR - hL) / static_cast<float>(2.0 * eps),
        1.0f,
        -(hU - hD) / static_cast<float>(2.0 * eps)
    ));
}

size_t Terrain::getTotalLoadedTriangles() const {
    size_t total = 0;
    for (const auto& kv : m_chunks) {
        total += kv.second.indexCount / 3;
    }
    return total;
}

bool Terrain::verifyChunkBoundaryContinuity(int64_t cx, int64_t cz) const {
    const auto itA = m_chunks.find(ChunkCoord{ cx, cz });
    const auto itB = m_chunks.find(ChunkCoord{ cx + 1, cz });
    const auto itC = m_chunks.find(ChunkCoord{ cx, cz + 1 });
    if (itA == m_chunks.end() || itB == m_chunks.end() || itC == m_chunks.end()) {
        return false;
    }

    const TerrainChunk& a = itA->second;
    const TerrainChunk& b = itB->second;
    const TerrainChunk& c = itC->second;
    const int vSide = m_chunkQuads + 1;

    // Check shared east-west seam (a right edge x=chunkQuads vs b left edge x=0)
    for (int z = 0; z < vSide; ++z) {
        const float hA = a.heights[static_cast<size_t>(z) * vSide + m_chunkQuads];
        const float hB = b.heights[static_cast<size_t>(z) * vSide + 0];
        if (std::abs(hA - hB) > 1e-4f) return false;
    }

    // Check shared north-south seam (a bottom edge z=chunkQuads vs c top edge z=0)
    for (int x = 0; x < vSide; ++x) {
        const float hA = a.heights[static_cast<size_t>(m_chunkQuads) * vSide + x];
        const float hC = c.heights[0 * vSide + x];
        if (std::abs(hA - hC) > 1e-4f) return false;
    }

    return true;
}
