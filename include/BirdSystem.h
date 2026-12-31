#pragma once

#include "Aircraft.h"
#include "City.h"
#include "Shader.h"
#include "Terrain.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

// Bird species used by the wildlife system. Sizes/masses drive both the rendered
// scale and the kinetic energy of a bird strike.
enum class BirdSpecies : uint8_t {
    Pigeon = 0,
    Crow = 1,
    Hawk = 2,
    Goose = 3,
    Swallow = 4,
    Count = 5
};

// Impact zone on the airframe, resolved from the bird position in aircraft space.
enum class BirdStrikeZone : uint8_t {
    None = 0,
    EngineLeft = 1,
    EngineRight = 2,
    Windshield = 3,
    Nose = 4,
    Airframe = 5
};

struct BirdStrikeEvent {
    BirdStrikeZone zone = BirdStrikeZone::None;
    glm::dvec3 worldPos{ 0.0 };
    glm::vec3 normal{ 0.0f, 0.0f, -1.0f };
    float relativeSpeedMps = 0.0f;
    float birdMassKg = 0.0f;
    float energyJ = 0.0f;
    int speciesIndex = 0;
    std::string speciesName;
};

struct Bird {
    bool active = false;
    BirdSpecies species = BirdSpecies::Pigeon;
    glm::dvec3 pos{ 0.0 };
    glm::dvec3 prevPos{ 0.0 };
    glm::vec3 vel{ 0.0f, 0.0f, -10.0f };
    glm::vec3 flockOffset{ 0.0f };
    float yawRad = 0.0f;
    float pitchRad = 0.0f;
    float rollRad = 0.0f;
    float flapPhase = 0.0f;
    float flapRateHz = 4.5f;
    float glideBias = 0.0f;
    float evadeTimer = 0.0f;
    float terrainTimer = 0.0f;
    float minClearance = 12.0f;
    float orphanLifeSec = 0.0f; // ages flock-less birds so they cannot linger forever
    int flockIdx = -1;
    glm::vec3 color{ 0.5f, 0.5f, 0.55f };
    float scale = 1.0f;
    float massKg = 0.4f;
};

struct BirdFlock {
    bool active = false;
    glm::dvec3 center{ 0.0 };
    glm::dvec3 spawnCenter{ 0.0 };
    glm::vec3 heading{ 0.0f, 0.0f, -1.0f };
    float speedMps = 12.0f;
    float headingRad = 0.0f;
    float wanderPhase = 0.0f;
    float wanderRate = 0.35f;
    float baseAltitude = 90.0f;
    float altitudeAmp = 8.0f;
    float altitudePhase = 0.0f;
    float radius = 24.0f;
    float boldness = 0.35f;
    float ageSec = 0.0f;
    float lifetimeSec = 120.0f;
    float clearanceTimer = 0.0f;
    float buildingClearY = 0.0f;
    bool nearAirport = false;
    bool overWater = false;
    BirdSpecies species = BirdSpecies::Pigeon;
    int memberCount = 0;
};

// Procedural bird populations, flocking AI, terrain/aircraft avoidance, GPU
// instanced renderer (wing flapping in the vertex shader) and swept bird-strike
// detection against the aircraft airframe.
class BirdSystem {
public:
    BirdSystem() = default;
    ~BirdSystem();

    BirdSystem(const BirdSystem&) = delete;
    BirdSystem& operator=(const BirdSystem&) = delete;

    bool initialize(uint32_t seed = 0xB1D5EEDu);
    void reset(uint32_t seed = 0xB1D5EEDu);
    void setDensity(int level) { m_density = (level < 0) ? 0 : ((level > 3) ? 3 : level); }
    int getDensity() const { return m_density; }

    void update(const Aircraft& aircraft,
                const Terrain& terrain,
                const City& city,
                float deltaTime,
                float simTimeSec,
                bool crashModeEnabled,
                std::vector<BirdStrikeEvent>& outStrikes);

    void render(const glm::dvec3& cameraWorldPos,
                const glm::vec3& cameraForward,
                const glm::mat4& view,
                const glm::mat4& projection,
                const glm::vec3& lightDirection,
                const glm::vec3& lightColor,
                const glm::vec3& ambientColor,
                const glm::vec3& fogColor,
                float fogStartMeters,
                float fogEndMeters);

    // Deterministic spawn used by tests, AI evaluation and the strike CLI flags.
    void warmStart(const Aircraft& aircraft, const Terrain& terrain, const City& city, int flocks);
    void spawnFlockAt(const glm::dvec3& center, int speciesIndex, int count, uint32_t salt = 0u);
    bool injectBirdAtZone(BirdStrikeZone zone, const Aircraft& aircraft, float offsetScale = 1.0f,
                          float leadSeconds = 0.0f);
    void detectStrikes(const Aircraft& aircraft,
                       const glm::dvec3& prevAircraftPos,
                       std::vector<BirdStrikeEvent>& outStrikes);

    size_t getActiveBirdCount() const;
    size_t getActiveFlockCount() const;
    float getLastUpdateMs() const { return m_lastUpdateMs; }
    float getLastRenderInstanceCount() const { return m_lastRenderedInstances; }
    float getLastNearestDistance() const { return m_lastNearestDistance; }
    bool isInitialized() const { return m_initialized; }
    const std::vector<Bird>& getBirds() const { return m_birds; }
    const std::vector<BirdFlock>& getFlocks() const { return m_flocks; }

    static const char* getSpeciesName(int speciesIndex);
    static const char* getZoneName(BirdStrikeZone zone);
    static bool isAirborneAircraft(const Aircraft& aircraft, const Terrain& terrain);

private:
    static constexpr int kMaxFlocks = 24;
    static constexpr int kMaxBirds = 340;
    static constexpr int kInstanceFloatCount = 12; // 3 x vec4 per bird instance

    struct SpeciesProfile {
        const char* name;
        float scale;
        float massKg;
        float cruiseSpeed;
        float flapHz;
        float glideFraction;
        glm::vec3 color;
    };

    struct InstanceRecord {
        glm::vec4 posScale;
        glm::vec4 attitude;
        glm::vec4 color;
    };

    bool m_initialized = false;
    int m_density = 2;
    uint32_t m_seed = 0xB1D5EEDu;
    uint32_t m_rng = 0xB1D5EEDu;

    std::vector<Bird> m_birds;
    std::vector<BirdFlock> m_flocks;
    std::vector<BuildingCollider> m_buildingScratch;

    float m_spawnTimer = 0.8f;
    float m_lastUpdateMs = 0.0f;
    float m_lastRenderedInstances = 0.0f;
    float m_lastNearestDistance = 0.0f;
    glm::dvec3 m_prevAircraftPos{ 0.0 };
    bool m_hasPrevAircraftPos = false;
    float m_strikeCooldown = 0.0f;

    Shader m_shader;
    GLuint m_vao = 0;
    GLuint m_vbo = 0;
    GLuint m_instanceVao = 0;
    GLuint m_instanceVbo = 0;
    GLsizei m_nearVertexCount = 0;
    GLsizei m_farVertexCount = 0;
    size_t m_instanceCapacity = 0;

    std::vector<InstanceRecord> m_nearInstances;
    std::vector<InstanceRecord> m_farInstances;

    float rand01();
    float randRange(float lo, float hi);
    uint32_t randU32();

    void buildMeshes();
    void releaseGL();
    void spawnFlock(const Aircraft& aircraft, const Terrain& terrain, const City& city);
    BirdSpecies chooseSpecies(int zoneKind, float groundY, float waterLevel);
    void removeBird(size_t birdIdx);
    void flushFlock(int flockIdx);

    static const SpeciesProfile& profile(BirdSpecies species);
};
