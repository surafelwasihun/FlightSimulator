#include "BirdSystem.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace {

constexpr float kTwoPi = 6.28318530718f;
constexpr float kDegToRad = 0.01745329252f;

// Airframe hit box in aircraft local space (nose -Z, tail +Z).
const glm::vec3 kAirframeMin(-3.0f, -1.6f, -7.0f);
const glm::vec3 kAirframeMax( 3.0f,  2.7f,  7.0f);

glm::vec3 horizontalNormalize(const glm::vec3& v, const glm::vec3& fallback) {
    const glm::vec3 flat(v.x, 0.0f, v.z);
    const float len = glm::length(flat);
    return (len > 1e-4f) ? (flat / len) : fallback;
}

// Slab test for the segment a-b against the airframe box. Returns true when the
// segment touches the box and writes the entry parameter (0..1).
bool segmentHitsAirframe(const glm::vec3& a, const glm::vec3& b, float& tEnterOut) {
    float tMin = 0.0f;
    float tMax = 1.0f;
    const glm::vec3 d = b - a;
    for (int axis = 0; axis < 3; ++axis) {
        const float lo = kAirframeMin[axis];
        const float hi = kAirframeMax[axis];
        if (std::abs(d[axis]) < 1e-6f) {
            if (a[axis] < lo || a[axis] > hi) {
                return false;
            }
            continue;
        }
        float t1 = (lo - a[axis]) / d[axis];
        float t2 = (hi - a[axis]) / d[axis];
        if (t1 > t2) {
            std::swap(t1, t2);
        }
        tMin = std::max(tMin, t1);
        tMax = std::min(tMax, t2);
        if (tMin > tMax) {
            return false;
        }
    }
    tEnterOut = tMin;
    return true;
}

// Point of the segment closest to the airframe origin: used as the contact point
// when the bird tunnels past the aircraft between two frames.
glm::vec3 closestPointToOrigin(const glm::vec3& a, const glm::vec3& b) {
    const glm::vec3 d = b - a;
    const float len2 = glm::dot(d, d);
    if (len2 < 1e-8f) {
        return a;
    }
    const float t = std::clamp(-glm::dot(a, d) / len2, 0.0f, 1.0f);
    return a + d * t;
}

} // namespace

const BirdSystem::SpeciesProfile& BirdSystem::profile(BirdSpecies species) {
    static const SpeciesProfile kProfiles[static_cast<size_t>(BirdSpecies::Count)] = {
        // name       scale  mass  cruise flap  glide  color
        { "PIGEON",  0.68f,  0.35f, 13.0f, 5.6f, 0.16f, glm::vec3(0.52f, 0.54f, 0.60f) },
        { "CROW",    1.02f,  0.55f, 12.0f, 4.7f, 0.30f, glm::vec3(0.10f, 0.10f, 0.13f) },
        { "HAWK",    1.52f,  0.90f, 14.5f, 3.1f, 0.62f, glm::vec3(0.32f, 0.24f, 0.16f) },
        { "GOOSE",   1.62f,  3.60f, 17.5f, 3.5f, 0.28f, glm::vec3(0.72f, 0.72f, 0.68f) },
        { "SWALLOW", 0.34f,  0.03f, 11.0f, 9.2f, 0.12f, glm::vec3(0.14f, 0.17f, 0.30f) }
    };
    const size_t idx = static_cast<size_t>(species);
    return kProfiles[(idx < static_cast<size_t>(BirdSpecies::Count)) ? idx : 0u];
}

const char* BirdSystem::getSpeciesName(int speciesIndex) {
    if (speciesIndex < 0 || speciesIndex >= static_cast<int>(BirdSpecies::Count)) {
        return "BIRD";
    }
    return profile(static_cast<BirdSpecies>(speciesIndex)).name;
}

const char* BirdSystem::getZoneName(BirdStrikeZone zone) {
    switch (zone) {
    case BirdStrikeZone::EngineLeft:  return "LEFT ENGINE";
    case BirdStrikeZone::EngineRight: return "RIGHT ENGINE";
    case BirdStrikeZone::Windshield:  return "WINDSHIELD";
    case BirdStrikeZone::Nose:        return "NOSE";
    case BirdStrikeZone::Airframe:    return "AIRFRAME";
    default:                          return "BIRD";
    }
}

bool BirdSystem::isAirborneAircraft(const Aircraft& aircraft, const Terrain& terrain) {
    const double agl = aircraft.getWorldPosition().y -
                       static_cast<double>(terrain.getHeightAt(aircraft.getWorldPosition().x,
                                                               aircraft.getWorldPosition().z));
    return agl > 3.0;
}

BirdSystem::~BirdSystem() {
    releaseGL();
}

float BirdSystem::rand01() {
    return static_cast<float>(randU32() & 0x00FFFFFFu) / 16777216.0f;
}

float BirdSystem::randRange(float lo, float hi) {
    return lo + (hi - lo) * rand01();
}

uint32_t BirdSystem::randU32() {
    // xorshift32: deterministic and cheap
    m_rng ^= m_rng << 13;
    m_rng ^= m_rng >> 17;
    m_rng ^= m_rng << 5;
    return m_rng;
}

bool BirdSystem::initialize(uint32_t seed) {
    if (!m_shader.loadFromFiles("shaders/bird.vert", "shaders/bird.frag")) {
        return false;
    }
    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    glGenVertexArrays(1, &m_instanceVao);
    glGenBuffers(1, &m_instanceVbo);

    m_birds.reserve(static_cast<size_t>(kMaxBirds));
    m_flocks.resize(static_cast<size_t>(kMaxFlocks));
    m_buildingScratch.reserve(256);
    m_nearInstances.reserve(static_cast<size_t>(kMaxBirds));
    m_farInstances.reserve(static_cast<size_t>(kMaxBirds));

    buildMeshes();
    m_initialized = true;
    reset(seed);
    return true;
}

void BirdSystem::releaseGL() {
    if (m_instanceVbo != 0) glDeleteBuffers(1, &m_instanceVbo);
    if (m_vbo != 0) glDeleteBuffers(1, &m_vbo);
    if (m_instanceVao != 0) glDeleteVertexArrays(1, &m_instanceVao);
    if (m_vao != 0) glDeleteVertexArrays(1, &m_vao);
    m_instanceVbo = 0;
    m_vbo = 0;
    m_instanceVao = 0;
    m_vao = 0;
}

void BirdSystem::reset(uint32_t seed) {
    m_seed = (seed != 0u) ? seed : 0xB1D5EEDu;
    m_rng = m_seed;
    m_birds.clear();
    for (BirdFlock& flock : m_flocks) {
        flock = BirdFlock{};
    }
    m_spawnTimer = 0.35f;
    m_strikeCooldown = 0.0f;
    m_hasPrevAircraftPos = false;
    m_lastRenderedInstances = 0.0f;
    m_lastUpdateMs = 0.0f;
}

void BirdSystem::buildMeshes() {
    struct WVertex {
        glm::vec3 pos;
        glm::vec3 normal;
        float wing;
    };
    std::vector<WVertex> verts;
    verts.reserve(96);

    auto addTri = [&verts](const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, float wing) {
        const glm::vec3 n = glm::normalize(glm::cross(b - a, c - a));
        verts.push_back({ a, n, wing });
        verts.push_back({ b, n, wing });
        verts.push_back({ c, n, wing });
    };

    // --- Near mesh: faceted body + two 3-section wings ---------------------
    const glm::vec3 front(0.0f, 0.0f, -0.30f);
    const glm::vec3 back(0.0f, 0.0f, 0.30f);
    const glm::vec3 top(0.0f, 0.085f, -0.02f);
    const glm::vec3 bottom(0.0f, -0.085f, -0.02f);
    const glm::vec3 left(0.085f, 0.0f, -0.02f);
    const glm::vec3 right(-0.085f, 0.0f, -0.02f);

    addTri(front, top, left, 0.0f);
    addTri(front, left, bottom, 0.0f);
    addTri(front, bottom, right, 0.0f);
    addTri(front, right, top, 0.0f);
    addTri(back, left, top, 0.0f);
    addTri(back, bottom, left, 0.0f);
    addTri(back, right, bottom, 0.0f);
    addTri(back, top, right, 0.0f);

    for (int side = -1; side <= 1; side += 2) {
        const float sx = static_cast<float>(side);
        const float wingSign = sx;
        const glm::vec3 rootF(0.07f * sx, 0.010f, -0.115f);
        const glm::vec3 rootB(0.07f * sx, 0.010f, 0.095f);
        const glm::vec3 midF(0.30f * sx, 0.035f, -0.095f);
        const glm::vec3 midB(0.30f * sx, 0.035f, 0.075f);
        const glm::vec3 tipF(0.52f * sx, 0.070f, -0.045f);
        const glm::vec3 tipB(0.52f * sx, 0.070f, 0.030f);
        addTri(rootF, rootB, midB, wingSign);
        addTri(rootF, midB, midF, wingSign);
        addTri(midF, midB, tipB, wingSign);
        addTri(midF, tipB, tipF, wingSign);
    }

    m_nearVertexCount = static_cast<GLsizei>(verts.size());

    // --- Far mesh: two silhouette triangles ---------------------------------
    addTri(glm::vec3(0.0f, 0.0f, 0.07f), glm::vec3(0.0f, 0.0f, -0.07f),
           glm::vec3(0.55f, 0.06f, 0.0f), 1.0f);
    addTri(glm::vec3(0.0f, 0.0f, 0.07f), glm::vec3(-0.55f, 0.06f, 0.0f),
           glm::vec3(0.0f, 0.0f, -0.07f), -1.0f);
    m_farVertexCount = static_cast<GLsizei>(verts.size()) - m_nearVertexCount;

    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(verts.size() * sizeof(WVertex)),
                 verts.data(),
                 GL_STATIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(WVertex),
                          reinterpret_cast<void*>(offsetof(WVertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(WVertex),
                          reinterpret_cast<void*>(offsetof(WVertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(WVertex),
                          reinterpret_cast<void*>(offsetof(WVertex, wing)));

    glBindVertexArray(m_instanceVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(WVertex),
                          reinterpret_cast<void*>(offsetof(WVertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(WVertex),
                          reinterpret_cast<void*>(offsetof(WVertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(WVertex),
                          reinterpret_cast<void*>(offsetof(WVertex, wing)));

    glBindBuffer(GL_ARRAY_BUFFER, m_instanceVbo);
    const GLsizei stride = static_cast<GLsizei>(sizeof(InstanceRecord));
    for (int attr = 0; attr < 3; ++attr) {
        const GLuint loc = static_cast<GLuint>(3 + attr);
        glEnableVertexAttribArray(loc);
        glVertexAttribPointer(loc, 4, GL_FLOAT, GL_FALSE, stride,
                              reinterpret_cast<void*>(static_cast<size_t>(attr) * sizeof(glm::vec4)));
        glVertexAttribDivisor(loc, 1);
    }
    m_instanceCapacity = 256;
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(m_instanceCapacity * sizeof(InstanceRecord)),
                 nullptr,
                 GL_STREAM_DRAW);

    glBindVertexArray(0);
}

BirdSpecies BirdSystem::chooseSpecies(int zoneKind, float /*groundY*/, float /*waterLevel*/) {
    // 0 = water, 1 = airport, 2 = mountain, 3 = forest, 4 = urban, 5 = rural
    const float roll = rand01();
    switch (zoneKind) {
    case 0:
        return (roll < 0.72f) ? BirdSpecies::Goose : BirdSpecies::Crow;
    case 1:
        return (roll < 0.68f) ? BirdSpecies::Pigeon : BirdSpecies::Crow;
    case 2:
        return (roll < 0.62f) ? BirdSpecies::Hawk : BirdSpecies::Crow;
    case 3:
        return (roll < 0.62f) ? BirdSpecies::Crow : BirdSpecies::Hawk;
    case 4:
        return (roll < 0.74f) ? BirdSpecies::Pigeon : BirdSpecies::Crow;
    default:
        if (roll < 0.42f) return BirdSpecies::Swallow;
        if (roll < 0.78f) return BirdSpecies::Crow;
        return BirdSpecies::Hawk;
    }
}

void BirdSystem::spawnFlock(const Aircraft& aircraft, const Terrain& terrain, const City& city) {
    int freeFlock = -1;
    for (int i = 0; i < kMaxFlocks; ++i) {
        if (!m_flocks[static_cast<size_t>(i)].active) {
            freeFlock = i;
            break;
        }
    }
    if (freeFlock < 0) {
        return;
    }

    const glm::vec3 acPos = glm::vec3(aircraft.getWorldPosition());
    const glm::vec3 acFwd = horizontalNormalize(aircraft.getForward(), glm::vec3(0.0f, 0.0f, -1.0f));

    // Bias most flocks ahead of the aircraft, keep the rest scattered around.
    float bearing = 0.0f;
    if (rand01() < 0.68f) {
        const float baseBearing = std::atan2(acFwd.x, acFwd.z);
        bearing = baseBearing + randRange(-1.25f, 1.25f);
    } else {
        bearing = randRange(0.0f, kTwoPi);
    }
    const float distance = randRange(520.0f, 2300.0f);
    const double x = static_cast<double>(acPos.x) + static_cast<double>(std::sin(bearing) * distance);
    const double z = static_cast<double>(acPos.z) + static_cast<double>(std::cos(bearing) * distance);

    const float groundY = terrain.getHeightAt(x, z);
    const float waterLevel = terrain.getWaterLevel();
    const double dAirport = std::hypot(x - 2000.0, z + 240.0);
    const CityRegionTelemetry tel = city.queryTelemetryAt(x, z, terrain);

    const bool water = (groundY <= waterLevel + 2.5f);
    const bool nearAirport = (dAirport < 6500.0);
    const bool forest = (tel.zoneName.find("FOREST") != std::string::npos) ||
                        (tel.zoneName.find("ENTOTO") != std::string::npos);
    const bool urban = (tel.nearbyBuildings > 18);
    const bool mountain = (groundY > 230.0f);

    int zoneKind = 5;
    if (water) zoneKind = 0;
    if (nearAirport) zoneKind = 1;
    if (mountain) zoneKind = 2;
    if (forest) zoneKind = 3;
    if (urban && !nearAirport) zoneKind = 4;

    const BirdSpecies species = chooseSpecies(zoneKind, groundY, waterLevel);
    const SpeciesProfile& sp = profile(species);

    float aglMin = 20.0f;
    float aglMax = 120.0f;
    float countMin = 6.0f;
    float countMax = 20.0f;
    switch (species) {
    case BirdSpecies::Goose:   aglMin = 8.0f;   aglMax = 55.0f;  countMin = 5.0f;  countMax = 14.0f; break;
    case BirdSpecies::Pigeon:  aglMin = 18.0f;  aglMax = 115.0f; countMin = 8.0f;  countMax = 26.0f; break;
    case BirdSpecies::Crow:    aglMin = 26.0f;  aglMax = 155.0f; countMin = 6.0f;  countMax = 20.0f; break;
    case BirdSpecies::Hawk:    aglMin = 90.0f;  aglMax = 260.0f; countMin = 1.0f;  countMax = 4.0f;  break;
    case BirdSpecies::Swallow: aglMin = 8.0f;   aglMax = 60.0f;  countMin = 6.0f;  countMax = 18.0f; break;
    default: break;
    }

    BirdFlock& flock = m_flocks[static_cast<size_t>(freeFlock)];
    flock = BirdFlock{};
    flock.active = true;
    flock.species = species;
    flock.center = glm::dvec3(x, 0.0, z);
    flock.spawnCenter = flock.center;
    flock.headingRad = randRange(0.0f, kTwoPi);
    flock.heading = glm::vec3(-std::sin(flock.headingRad), 0.0f, -std::cos(flock.headingRad));
    flock.speedMps = sp.cruiseSpeed * randRange(0.82f, 1.22f);
    flock.wanderPhase = randRange(0.0f, kTwoPi);
    flock.wanderRate = randRange(0.10f, 0.35f);
    const float agl = randRange(aglMin, aglMax);
    flock.baseAltitude = std::max(groundY + agl, waterLevel + agl);
    flock.altitudeAmp = randRange(2.0f, 9.0f);
    flock.altitudePhase = randRange(0.0f, kTwoPi);
    flock.radius = (species == BirdSpecies::Hawk) ? 55.0f : randRange(16.0f, 42.0f);
    flock.boldness = randRange(0.12f, 0.95f);
    flock.ageSec = 0.0f;
    flock.lifetimeSec = randRange(80.0f, 200.0f);
    flock.clearanceTimer = 0.0f;
    flock.buildingClearY = groundY;
    flock.nearAirport = nearAirport;
    flock.overWater = water;
    flock.center.y = flock.baseAltitude;

    const int count = std::max(1, static_cast<int>(randRange(countMin, countMax + 0.99f)));
    int spawned = 0;
    for (int i = 0; i < count; ++i) {
        if (static_cast<int>(m_birds.size()) >= kMaxBirds) {
            break;
        }
        Bird bird;
        bird.active = true;
        bird.species = species;
        bird.flockIdx = freeFlock;
        bird.flapPhase = randRange(0.0f, kTwoPi);
        bird.glideBias = (rand01() < sp.glideFraction) ? 1.0f : 0.0f;
        bird.flapRateHz = sp.flapHz * randRange(0.88f, 1.14f) * (1.0f - 0.55f * bird.glideBias);
        bird.minClearance = (species == BirdSpecies::Hawk) ? 45.0f : randRange(8.0f, 26.0f);
        bird.terrainTimer = randRange(0.0f, 0.25f);
        bird.color = sp.color * randRange(0.82f, 1.12f);
        bird.scale = sp.scale * randRange(0.92f, 1.08f);
        bird.massKg = sp.massKg * randRange(0.85f, 1.15f);

        const float ang = randRange(0.0f, kTwoPi);
        const float rr = std::sqrt(rand01()) * flock.radius;
        bird.flockOffset = glm::vec3(std::cos(ang) * rr, randRange(-4.0f, 4.0f), std::sin(ang) * rr);
        bird.pos = flock.center + glm::dvec3(bird.flockOffset);
        // A flock can straddle a slope; lift any bird that would start inside the
        // hill so no bird is ever visible below the ground.
        const float spawnGroundY = terrain.getHeightAt(bird.pos.x, bird.pos.z);
        const double spawnFloor = static_cast<double>(std::max(spawnGroundY, waterLevel)) + 4.0;
        if (bird.pos.y < spawnFloor) {
            bird.pos.y = spawnFloor;
        }
        bird.prevPos = bird.pos;
        bird.vel = glm::vec3(0.0f, 0.0f, 0.0f);
        bird.yawRad = std::atan2(-flock.heading.x, -flock.heading.z);
        m_birds.push_back(bird);
        ++spawned;
    }
    flock.memberCount = spawned;
    if (spawned == 0) {
        flock.active = false;
    }
}

void BirdSystem::warmStart(const Aircraft& aircraft, const Terrain& terrain, const City& city, int flocks) {
    for (int i = 0; i < flocks; ++i) {
        spawnFlock(aircraft, terrain, city);
    }
}

void BirdSystem::spawnFlockAt(const glm::dvec3& center, int speciesIndex, int count, uint32_t salt) {
    int freeFlock = -1;
    for (int i = 0; i < kMaxFlocks; ++i) {
        if (!m_flocks[static_cast<size_t>(i)].active) {
            freeFlock = i;
            break;
        }
    }
    if (freeFlock < 0) {
        return;
    }
    if (salt != 0u) {
        m_rng ^= salt * 2654435761u;
    }
    const BirdSpecies species = (speciesIndex >= 0 && speciesIndex < static_cast<int>(BirdSpecies::Count))
        ? static_cast<BirdSpecies>(speciesIndex)
        : BirdSpecies::Pigeon;
    const SpeciesProfile& sp = profile(species);

    BirdFlock& flock = m_flocks[static_cast<size_t>(freeFlock)];
    flock = BirdFlock{};
    flock.active = true;
    flock.species = species;
    flock.center = center;
    flock.spawnCenter = center;
    flock.headingRad = randRange(0.0f, kTwoPi);
    flock.heading = glm::vec3(-std::sin(flock.headingRad), 0.0f, -std::cos(flock.headingRad));
    flock.speedMps = sp.cruiseSpeed;
    flock.baseAltitude = static_cast<float>(center.y);
    flock.altitudeAmp = 3.0f;
    flock.radius = 24.0f;
    flock.boldness = 0.3f;
    flock.lifetimeSec = 90.0f;
    flock.buildingClearY = 0.0f;

    int spawned = 0;
    for (int i = 0; i < count; ++i) {
        if (static_cast<int>(m_birds.size()) >= kMaxBirds) {
            break;
        }
        Bird bird;
        bird.active = true;
        bird.species = species;
        bird.flockIdx = freeFlock;
        bird.flapPhase = randRange(0.0f, kTwoPi);
        bird.flapRateHz = sp.flapHz;
        bird.minClearance = 8.0f;
        bird.color = sp.color;
        bird.scale = sp.scale;
        bird.massKg = sp.massKg;
        const float ang = randRange(0.0f, kTwoPi);
        const float rr = std::sqrt(rand01()) * flock.radius;
        bird.flockOffset = glm::vec3(std::cos(ang) * rr, randRange(-2.0f, 2.0f), std::sin(ang) * rr);
        bird.pos = center + glm::dvec3(bird.flockOffset);
        bird.prevPos = bird.pos;
        bird.yawRad = std::atan2(-flock.heading.x, -flock.heading.z);
        m_birds.push_back(bird);
        ++spawned;
    }
    flock.memberCount = spawned;
    if (spawned == 0) {
        flock.active = false;
    }
}

bool BirdSystem::injectBirdAtZone(BirdStrikeZone zone, const Aircraft& aircraft, float offsetScale,
                                  float leadSeconds) {
    glm::vec3 local(0.0f, 0.0f, 0.0f);
    switch (zone) {
    case BirdStrikeZone::EngineLeft:  local = glm::vec3(-2.0f, 0.0f, 0.8f); break;
    case BirdStrikeZone::EngineRight: local = glm::vec3(2.0f, 0.0f, 0.8f); break;
    case BirdStrikeZone::Windshield:  local = glm::vec3(0.0f, 0.95f, -3.5f); break;
    case BirdStrikeZone::Nose:        local = glm::vec3(0.0f, 0.15f, -6.2f); break;
    case BirdStrikeZone::Airframe:    local = glm::vec3(0.0f, 0.55f, 2.6f); break;
    default: return false;
    }
    local *= offsetScale;

    Bird bird;
    bird.active = true;
    bird.species = BirdSpecies::Crow;
    bird.flockIdx = -1;
    bird.scale = profile(BirdSpecies::Crow).scale;
    bird.massKg = profile(BirdSpecies::Crow).massKg;
    bird.color = profile(BirdSpecies::Crow).color;
    bird.pos = aircraft.getWorldPosition() + glm::dvec3(aircraft.getOrientation() * local) +
               glm::dvec3(aircraft.getVelocity()) * static_cast<double>(leadSeconds);
    bird.prevPos = bird.pos - glm::dvec3(aircraft.getVelocity() * 0.016f);
    bird.vel = glm::vec3(0.0f, 0.0f, 0.0f);
    bird.yawRad = 0.0f;
    bird.flapRateHz = 5.0f;
    bird.minClearance = 5.0f;
    if (static_cast<int>(m_birds.size()) >= kMaxBirds) {
        return false;
    }
    m_birds.push_back(bird);
    return true;
}

void BirdSystem::removeBird(size_t birdIdx) {
    if (birdIdx >= m_birds.size()) {
        return;
    }
    m_birds[birdIdx].active = false;
}

void BirdSystem::flushFlock(int flockIdx) {
    if (flockIdx < 0 || flockIdx >= kMaxFlocks) {
        return;
    }
    m_flocks[static_cast<size_t>(flockIdx)] = BirdFlock{};
    for (Bird& bird : m_birds) {
        if (bird.active && bird.flockIdx == flockIdx) {
            bird.active = false;
        }
    }
}

void BirdSystem::update(const Aircraft& aircraft,
                        const Terrain& terrain,
                        const City& city,
                        float deltaTime,
                        float simTimeSec,
                        bool crashModeEnabled,
                        std::vector<BirdStrikeEvent>& outStrikes) {
    using Clock = std::chrono::steady_clock;
    const Clock::time_point t0 = Clock::now();

    const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
    const glm::dvec3 acPos = aircraft.getWorldPosition();
    if (!m_hasPrevAircraftPos) {
        m_prevAircraftPos = acPos;
        m_hasPrevAircraftPos = true;
    }
    if (m_strikeCooldown > 0.0f) {
        m_strikeCooldown = std::max(0.0f, m_strikeCooldown - dt);
    }

    // ---- 1. Population management ----------------------------------------
    static const int kFlockLimit[4] = { 0, 7, 15, 24 };
    static const int kBirdLimit[4] = { 0, 90, 210, 340 };
    const int maxFlocks = kFlockLimit[std::clamp(m_density, 0, 3)];
    const int maxBirds = kBirdLimit[std::clamp(m_density, 0, 3)];

    if (m_density > 0) {
        m_spawnTimer -= dt;
        if (m_spawnTimer <= 0.0f) {
            if (static_cast<int>(getActiveFlockCount()) < maxFlocks &&
                static_cast<int>(getActiveBirdCount()) < maxBirds) {
                spawnFlock(aircraft, terrain, city);
            }
            m_spawnTimer = (m_density >= 3) ? 0.55f : 1.15f;
        }
    }

    for (int f = 0; f < kMaxFlocks; ++f) {
        BirdFlock& flock = m_flocks[static_cast<size_t>(f)];
        if (!flock.active) {
            continue;
        }
        flock.ageSec += dt;
        const double distFromSpawn = std::hypot(flock.center.x - flock.spawnCenter.x,
                                                flock.center.z - flock.spawnCenter.z);
        const double distFromAircraft = std::hypot(flock.center.x - acPos.x, flock.center.z - acPos.z);
        if (flock.ageSec > flock.lifetimeSec || distFromAircraft > 6200.0 || distFromSpawn > 4200.0) {
            flushFlock(f);
            continue;
        }

        // Gentle wandering heading and altitude oscillation.
        flock.wanderPhase += dt;
        flock.headingRad += std::sin(flock.wanderPhase * flock.wanderRate * kTwoPi) * 0.12f * dt;
        flock.heading = glm::vec3(-std::sin(flock.headingRad), 0.0f, -std::cos(flock.headingRad));
        flock.center += glm::dvec3(flock.heading) * static_cast<double>(flock.speedMps * dt);
        flock.center.y = static_cast<double>(flock.baseAltitude +
                         std::sin(flock.ageSec * 0.24f + flock.altitudePhase) * flock.altitudeAmp);

        // Building/terrain clearance is sampled a few times per second per flock.
        flock.clearanceTimer -= dt;
        if (flock.clearanceTimer <= 0.0f) {
            flock.clearanceTimer = 0.45f + rand01() * 0.2f;
            const double ax = flock.center.x;
            const double az = flock.center.z;
            const float groundY = terrain.getHeightAt(ax, az);
            float top = groundY;
            m_buildingScratch.clear();
            city.gatherNearbyColliders(ax, az, 220.0f, m_buildingScratch);
            for (const BuildingCollider& bc : m_buildingScratch) {
                if (std::hypot(bc.centerX - ax, bc.centerZ - az) < 150.0) {
                    top = std::max(top, bc.maxY);
                }
            }
            flock.buildingClearY = top;
        }
    }

    // Reclaim struck / departed birds so the pool can keep spawning.
    m_birds.erase(std::remove_if(m_birds.begin(), m_birds.end(),
                                 [](const Bird& b) { return !b.active; }),
                  m_birds.end());

    // ---- 2. Per-bird movement, flocking, avoidance ------------------------
    for (size_t i = 0; i < m_birds.size(); ++i) {
        Bird& bird = m_birds[i];
        if (!bird.active) {
            continue;
        }
        if (bird.flockIdx < 0 || bird.flockIdx >= kMaxFlocks) {
            // Flock-less birds (CLI strike tests) have no AI to move or retire them.
            // Expire them so a miss cannot leave a frozen bird in the sky forever.
            bird.orphanLifeSec += dt;
            if (bird.orphanLifeSec > 2.5f) {
                bird.active = false;
            }
            continue;
        }
        BirdFlock& flock = m_flocks[static_cast<size_t>(bird.flockIdx)];
        if (!flock.active) {
            bird.active = false;
            continue;
        }

        // Individual offset drift inside the flock volume.
        const float drift = std::sin(simTimeSec * 0.7f + bird.flapPhase * 0.31f) * 1.4f * dt;
        bird.flockOffset.x += drift;
        bird.flockOffset.z += std::cos(simTimeSec * 0.61f + bird.flapPhase * 0.27f) * 1.2f * dt;
        bird.flockOffset.y += std::sin(simTimeSec * 0.5f + bird.flapPhase) * 0.5f * dt;
        const float offLen = glm::length(glm::vec2(bird.flockOffset.x, bird.flockOffset.z));
        if (offLen > flock.radius) {
            const float k = flock.radius / std::max(offLen, 1e-3f);
            bird.flockOffset.x *= k;
            bird.flockOffset.z *= k;
        }

        glm::dvec3 target = flock.center + glm::dvec3(bird.flockOffset);

        // Flock spacing: push away from crowding neighbours in the same flock.
        for (size_t j = i + 1; j < m_birds.size(); ++j) {
            Bird& other = m_birds[j];
            if (!other.active || other.flockIdx != bird.flockIdx) {
                continue;
            }
            glm::dvec3 delta = bird.pos - other.pos;
            const double d = glm::length(delta);
            const double minSep = 1.6 + 0.9 * static_cast<double>(bird.scale);
            if (d > 1e-4 && d < minSep) {
                const glm::dvec3 push = (delta / d) * ((minSep - d) * 0.35);
                bird.pos += push * 0.5;
                other.pos -= push * 0.5;
            }
        }

        // Aircraft avoidance: most flocks flee, bold flocks keep their line so
        // some birds naturally cross the flight path.
        const glm::dvec3 toAircraft = acPos - bird.pos;
        const double acDist = glm::length(toAircraft);
        const bool airborne = aircraft.getSpeed() > 12.0f;
        if (airborne && acDist < 340.0 && flock.boldness < 0.72) {
            bird.evadeTimer = std::max(bird.evadeTimer, 1.6f);
        }
        if (bird.evadeTimer > 0.0f) {
            bird.evadeTimer = std::max(0.0f, bird.evadeTimer - dt);
            const glm::dvec3 away = (acDist > 1e-3) ? (-toAircraft / acDist) : glm::dvec3(1.0, 0.0, 0.0);
            const float urgency = std::clamp(static_cast<float>(1.0 - acDist / 340.0), 0.15f, 1.0f);
            target += glm::dvec3(away.x * 45.0 * urgency, 12.0 * urgency, away.z * 45.0 * urgency);
        }

        // Terrain and building avoidance (staggered to limit queries).
        bird.terrainTimer -= dt;
        if (bird.terrainTimer <= 0.0f) {
            bird.terrainTimer = 0.18f;
            const float groundY = terrain.getHeightAt(target.x, target.z);
            const float minY = std::max(groundY + bird.minClearance, flock.buildingClearY + 12.0f);
            if (target.y < static_cast<double>(minY)) {
                target.y = static_cast<double>(minY);
            }
            if (bird.pos.y < static_cast<double>(groundY + 3.0f)) {
                bird.pos.y = static_cast<double>(groundY + 3.0f);
            }
        }

        const double follow = 1.0 - std::exp(-2.6 * static_cast<double>(dt));
        const glm::dvec3 newPos = glm::mix(bird.pos, target, follow);
        bird.prevPos = bird.pos;
        bird.pos = newPos;

        if (dt > 1e-5f) {
            const glm::vec3 vel = glm::vec3((bird.pos - bird.prevPos) / static_cast<double>(dt));
            if (glm::length(vel) > 0.2f) {
                bird.vel = vel;
            }
        }
        const glm::vec3 dir = glm::normalize(bird.vel + glm::vec3(0.0f, 0.0001f, 0.0f));
        const float yaw = std::atan2(-dir.x, -dir.z);
        float dyaw = yaw - bird.yawRad;
        while (dyaw > 3.14159265f) dyaw -= kTwoPi;
        while (dyaw < -3.14159265f) dyaw += kTwoPi;
        bird.yawRad = yaw;
        bird.pitchRad = std::clamp(std::asin(std::clamp(dir.y, -1.0f, 1.0f)), -0.9f, 0.9f);
        const float bankTarget = std::clamp(-dyaw * 3.2f / std::max(dt, 1e-3f) * 0.08f, -0.75f, 0.75f);
        bird.rollRad += (bankTarget - bird.rollRad) * (1.0f - std::exp(-4.0f * dt));

        const float glideFactor = (bird.glideBias > 0.5f)
            ? (0.35f + 0.65f * std::clamp(std::abs(bird.rollRad) * 2.0f, 0.0f, 1.0f))
            : 1.0f;
        bird.flapPhase += kTwoPi * bird.flapRateHz * glideFactor * dt;
        if (bird.flapPhase > kTwoPi) bird.flapPhase -= kTwoPi;
    }

    // ---- 3. Bird strike detection ----------------------------------------
    if (crashModeEnabled && m_strikeCooldown <= 0.0f) {
        detectStrikes(aircraft, m_prevAircraftPos, outStrikes);
    }
    m_prevAircraftPos = acPos;

    const Clock::time_point t1 = Clock::now();
    m_lastUpdateMs = std::chrono::duration<float, std::milli>(t1 - t0).count();
}

void BirdSystem::detectStrikes(const Aircraft& aircraft,
                               const glm::dvec3& prevAircraftPos,
                               std::vector<BirdStrikeEvent>& outStrikes) {
    if (m_strikeCooldown > 0.0f) {
        return;
    }
    const glm::dvec3 acPos = aircraft.getWorldPosition();
    const glm::quat orientation = aircraft.getOrientation();
    const glm::quat invOrientation = glm::inverse(orientation);
    const glm::dvec3 acVel(aircraft.getVelocity());

    for (size_t i = 0; i < m_birds.size(); ++i) {
        Bird& bird = m_birds[i];
        if (!bird.active) {
            continue;
        }
        // Swept relative motion across the frame: a fast jet can move further in
        // one frame than the airframe is long, so test the whole segment.
        const glm::dvec3 prevRel = bird.prevPos - prevAircraftPos;
        const glm::dvec3 curRel = bird.pos - acPos;
        if (glm::length(curRel) > 40.0 && glm::length(prevRel) > 40.0) {
            continue;
        }

        const glm::vec3 prevLocal = invOrientation * glm::vec3(prevRel);
        const glm::vec3 curLocal = invOrientation * glm::vec3(curRel);
        float tEnter = 0.0f;
        if (!segmentHitsAirframe(prevLocal, curLocal, tEnter)) {
            continue;
        }

        // Contact point: the bird's own position when it is inside the box, else
        // the closest point of the swept segment (a tunnelled pass-through).
        const bool curInside = curLocal.x >= kAirframeMin.x && curLocal.x <= kAirframeMax.x &&
                               curLocal.y >= kAirframeMin.y && curLocal.y <= kAirframeMax.y &&
                               curLocal.z >= kAirframeMin.z && curLocal.z <= kAirframeMax.z;
        glm::vec3 localHit = curInside ? curLocal : closestPointToOrigin(prevLocal, curLocal);
        localHit.x = std::clamp(localHit.x, kAirframeMin.x, kAirframeMax.x);
        localHit.y = std::clamp(localHit.y, kAirframeMin.y, kAirframeMax.y);
        localHit.z = std::clamp(localHit.z, kAirframeMin.z, kAirframeMax.z);

        BirdStrikeZone zone = BirdStrikeZone::Airframe;
        const float az = std::abs(localHit.x);
        if (az > 0.9f && az < 3.4f && localHit.y > -1.2f && localHit.y < 0.8f &&
            localHit.z > -1.9f && localHit.z < 3.5f) {
            zone = (localHit.x < 0.0f) ? BirdStrikeZone::EngineLeft : BirdStrikeZone::EngineRight;
        } else if (localHit.z < -2.5f && localHit.z > -4.9f && localHit.y > 0.25f && localHit.y < 1.9f) {
            zone = BirdStrikeZone::Windshield;
        } else if (localHit.z < -4.6f) {
            zone = BirdStrikeZone::Nose;
        }

        BirdStrikeEvent evt;
        evt.zone = zone;
        evt.worldPos = acPos + glm::dvec3(orientation * localHit);
        const glm::vec3 hitDir = localHit;
        evt.normal = (glm::length(hitDir) > 1e-4f)
            ? glm::normalize(glm::vec3(orientation * glm::normalize(hitDir)))
            : glm::vec3(0.0f, 0.0f, -1.0f);
        evt.relativeSpeedMps = static_cast<float>(glm::length(acVel - glm::dvec3(bird.vel)));
        evt.birdMassKg = bird.massKg;
        evt.energyJ = 0.5f * bird.massKg * evt.relativeSpeedMps * evt.relativeSpeedMps;
        evt.speciesIndex = static_cast<int>(bird.species);
        evt.speciesName = getSpeciesName(evt.speciesIndex);
        outStrikes.push_back(evt);

        bird.active = false;
        m_strikeCooldown = 0.5f;
        break; // one strike per frame keeps damage and audio from stacking
    }
}

void BirdSystem::render(const glm::dvec3& cameraWorldPos,
                        const glm::vec3& cameraForward,
                        const glm::mat4& view,
                        const glm::mat4& projection,
                        const glm::vec3& lightDirection,
                        const glm::vec3& lightColor,
                        const glm::vec3& ambientColor,
                        const glm::vec3& fogColor,
                        float fogStartMeters,
                        float fogEndMeters) {
    if (!m_initialized) {
        return;
    }
    m_nearInstances.clear();
    m_farInstances.clear();
    m_lastNearestDistance = 1e9f;

    for (const Bird& bird : m_birds) {
        if (!bird.active) {
            continue;
        }
        const glm::vec3 rel = glm::vec3(bird.pos - cameraWorldPos);
        const float dist = glm::length(rel);
        if (dist > 4200.0f) {
            continue;
        }
        if (dist > 45.0f && glm::dot(rel, cameraForward) < -dist * 0.35f) {
            continue; // clearly behind the camera
        }
        // The renderer keeps absolute world Y and camera-relative X/Z (like terrain/city).
        m_lastNearestDistance = std::min(m_lastNearestDistance, dist);
        InstanceRecord rec;
        rec.posScale = glm::vec4(rel.x, static_cast<float>(bird.pos.y), rel.z, bird.scale);
        rec.attitude = glm::vec4(bird.yawRad, bird.pitchRad, bird.rollRad, bird.flapPhase);
        rec.color = glm::vec4(bird.color, dist);
        if (dist < 780.0f) {
            m_nearInstances.push_back(rec);
        } else {
            m_farInstances.push_back(rec);
        }
    }

    m_lastRenderedInstances = static_cast<float>(m_nearInstances.size() + m_farInstances.size());
    if (m_nearInstances.empty() && m_farInstances.empty()) {
        return;
    }

    m_shader.use();
    m_shader.setMat4("uProjection", projection);
    m_shader.setMat4("uView", view);
    m_shader.setFloat("uFlapAmplitude", 0.85f);
    m_shader.setVec3("uLightDir", lightDirection);
    m_shader.setVec3("uLightColor", lightColor);
    m_shader.setVec3("uAmbientColor", ambientColor);
    m_shader.setVec3("uFogColor", fogColor);
    m_shader.setFloat("uFogStart", fogStartMeters);
    m_shader.setFloat("uFogEnd", fogEndMeters);

    glBindVertexArray(m_instanceVao);
    glBindBuffer(GL_ARRAY_BUFFER, m_instanceVbo);

    auto uploadAndDraw = [this](const std::vector<InstanceRecord>& list, GLint first, GLsizei count) {
        if (list.empty()) {
            return;
        }
        const size_t bytes = list.size() * sizeof(InstanceRecord);
        if (list.size() > m_instanceCapacity) {
            m_instanceCapacity = list.size();
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(m_instanceCapacity * sizeof(InstanceRecord)),
                         nullptr,
                         GL_STREAM_DRAW);
        }
        glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), list.data());
        glDrawArraysInstanced(GL_TRIANGLES, first, count, static_cast<GLsizei>(list.size()));
    };

    // Bird meshes are thin, two-sided surfaces; culling would remove most
    // of the silhouette at these small screen sizes.
    glDisable(GL_CULL_FACE);
    uploadAndDraw(m_nearInstances, 0, m_nearVertexCount);
    uploadAndDraw(m_farInstances, m_nearVertexCount, m_farVertexCount);
    glEnable(GL_CULL_FACE);

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

size_t BirdSystem::getActiveBirdCount() const {
    size_t n = 0;
    for (const Bird& bird : m_birds) {
        if (bird.active) {
            ++n;
        }
    }
    return n;
}

size_t BirdSystem::getActiveFlockCount() const {
    size_t n = 0;
    for (const BirdFlock& flock : m_flocks) {
        if (flock.active) {
            ++n;
        }
    }
    return n;
}
