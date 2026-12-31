#pragma once

#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

struct TerrainVertex {
    glm::vec3 position;  // Chunk-local coordinates [0..chunkWorldSize] for rock-solid float precision
    glm::vec3 normal;
    glm::vec2 texCoord;  // [0..1] across chunk so multi-scale textures & water waves tile seamlessly
    glm::vec3 color;
};

struct ChunkCoord {
    int64_t cx = 0;
    int64_t cz = 0;

    bool operator==(const ChunkCoord& other) const {
        return cx == other.cx && cz == other.cz;
    }
};

struct ChunkCoordHash {
    size_t operator()(const ChunkCoord& c) const noexcept {
        const uint64_t hx = static_cast<uint64_t>(c.cx) * 0x9E3779B97F4A7C15ULL;
        const uint64_t hz = static_cast<uint64_t>(c.cz) * 0xBF58476D1CE4E5B9ULL;
        return static_cast<size_t>(hx ^ (hz >> 1) ^ (hz << 16));
    }
};

struct TerrainChunk {
    ChunkCoord coord;
    double originX = 0.0;
    double originZ = 0.0;
    float minHeight = 0.0f;
    float maxHeight = 0.0f;
    bool hasWater = false;

    // Retained on CPU (~17 KB per chunk) for fast triangle-exact collision queries
    std::vector<float> heights;

    GLuint vao = 0;
    GLuint vbo = 0;
    GLuint ebo = 0;
    uint32_t indexCount = 0;
    uint32_t shadowIndexCount = 0; // Half-resolution grid for distant shadow cascades

    GLuint waterVao = 0;
    GLuint waterVbo = 0;
    GLuint waterEbo = 0;
    uint32_t waterIndexCount = 0;
};

// Dynamically streams infinite procedural terrain chunks around the aircraft
// using double-precision noise coordinates, predictive loading, and frustum culling.
class Terrain {
public:
    Terrain(int chunkQuads = 64, float cellSize = 15.0f, uint32_t seed = 42u);
    ~Terrain();

    Terrain(const Terrain&) = delete;
    Terrain& operator=(const Terrain&) = delete;

    bool initialize();
    void setCitySeed(uint32_t citySeed);
    void applyGraphicsSettings(int textureQuality, int anisotropyLevel, int loadRadius, int unloadRadius);
    void update(double playerX, double playerZ, const glm::vec3& forwardDir, bool synchronousLoad = false);
    void render(const Shader& shader,
                const glm::dvec3& cameraWorldPos,
                const glm::mat4& viewProjMatrix,
                float timeSeconds) const;
    void renderSolid(const Shader& shader,
                     const glm::dvec3& cameraWorldPos,
                     const glm::mat4& viewProjMatrix,
                     float timeSeconds) const;
    void renderWater(const Shader& shader,
                     const glm::dvec3& cameraWorldPos) const;
    void renderShadowCascade(const Shader& shadowShader,
                             const glm::dvec3& cameraWorldPos,
                             const glm::mat4& lightViewProj,
                             bool lowDetail = false) const;

    // Exact triangle-interpolated height and normal queries across infinite chunk boundaries
    float getHeightAt(double worldX, double worldZ) const;
    glm::vec3 getNormalAt(double worldX, double worldZ) const;

    float getWaterLevel() const { return m_waterLevel; }
    float getChunkWorldSize() const { return m_chunkWorldSize; }
    size_t getLoadedChunkCount() const { return m_chunks.size(); }
    size_t getLastRenderedChunkCount() const { return m_lastRenderedChunks; }
    size_t getTotalLoadedTriangles() const;

    // Verifies seamless height & normal continuity across chunk boundaries
    bool verifyChunkBoundaryContinuity(int64_t cx, int64_t cz) const;

private:
    int m_chunkQuads = 64;          // Quads per chunk side (65x65 vertices)
    float m_cellSize = 15.0f;       // 15 m grid spacing -> 960 m per chunk
    float m_chunkWorldSize = 960.0f;
    float m_waterLevel = 0.0f;
    int m_loadRadius = 4;           // Loads 9x9+ grid (~4.3 km radius in every direction)
    int m_unloadRadius = 6;         // Unloads distant chunks beyond 6 chunk radii
    int m_maxChunksPerFrame = 2;    // Prevents frame hitches during rapid flight
    uint32_t m_seed = 42u;
    uint32_t m_citySeed = 1337u;

    std::vector<int> m_perm;
    std::vector<uint32_t> m_sharedIndices; // Shared EBO layout across all terrain chunks
    GLuint m_sharedEbo = 0;
    std::vector<uint32_t> m_sharedWaterIndices;
    GLuint m_sharedWaterEbo = 0;
    std::vector<uint32_t> m_sharedShadowIndices; // Step-2 grid reusing the same vertex buffer
    GLuint m_sharedShadowEbo = 0;

    std::unordered_map<ChunkCoord, TerrainChunk, ChunkCoordHash> m_chunks;
    mutable std::vector<std::pair<float, const TerrainChunk*>> m_visibleChunks;
    mutable size_t m_lastRenderedChunks = 0;

    GLuint m_texSand  = 0;
    GLuint m_texGrass = 0;
    GLuint m_texRock  = 0;
    GLuint m_texSnow  = 0;
    int m_textureQuality = 2;
    int m_anisotropyLevel = 8;
    float m_maxHwAnisotropy = 1.0f;
    bool m_anisoSupported = false;

    void initPermutationTable();
    void buildSharedIndexBuffers();
    double perlin2D(double x, double z) const;
    double fbm2D(double x, double z, int octaves, double lacunarity, double gain) const;
    double ridgedFbm2D(double x, double z, int octaves, double lacunarity, double gain) const;
    float sampleProceduralHeight(double worldX, double worldZ) const;

    void createChunk(const ChunkCoord& coord);
    void destroyChunk(TerrainChunk& chunk);
    void releaseAllGL();

    bool loadTextures();
    void applyTextureAnisotropy() const;
    GLuint loadTexture2D(const std::string& relativePath, int targetResolution) const;
    static glm::vec3 computeElevationColor(float height, float slopeFactor);
    static std::array<glm::vec4, 6> extractFrustumPlanes(const glm::mat4& vp);
    static bool isAabbInFrustum(const std::array<glm::vec4, 6>& planes,
                                const glm::vec3& minPt,
                                const glm::vec3& maxPt);
};
