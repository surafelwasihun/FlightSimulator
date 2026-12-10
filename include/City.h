#pragma once

#include "Shader.h"
#include "Terrain.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

enum class BuildingCategory : uint8_t {
    Skyscraper = 0,
    Commercial = 1,
    Apartment = 2,
    Residential = 3,
    Warehouse = 4,
    AirportStructure = 5,
    PublicCivic = 6,
    ParkedAircraft = 7,
    GroundVehicle = 8,
    StreetObstacle = 9
};

enum class SurfaceType : uint8_t {
    Terrain = 0,
    Water = 1,
    Road = 2,
    Bridge = 3,
    AirportRunway = 4,
    AirportTaxiway = 5,
    AirportApron = 6,
    AirportGrass = 7
};

struct RunwayDescriptor {
    bool valid = false;
    std::string airportCode = "HAAB";
    std::string designator = "07R/25L";
    double centerX = 2000.0;
    double centerZ = -240.0;
    float surfaceY = 42.25f;
    float halfLength = 790.0f;
    float halfWidth = 28.0f;
    glm::vec3 axisDir{ 1.0f, 0.0f, 0.0f };
};

struct TreeCollider {
    double x = 0.0;
    double z = 0.0;
    float minY = 0.0f;
    float maxY = 0.0f;
    float crownRadius = 2.0f;
};

struct AirTrafficAgent {
    double centerX = 0.0;
    double centerZ = 0.0;
    float orbitRadius = 1500.0f;
    float altitude = 340.0f;
    float angularSpeed = 0.042f;
    float angleRad = 0.0f;
    glm::vec3 livery{ 0.12f, 0.52f, 0.25f };
    float span = 44.0f;
    float height = 13.0f;
    float length = 48.0f;
    double worldX = 0.0;
    double worldZ = 0.0;
    float yawRad = 0.0f;
};

// Rotated-footprint building box used for smooth 3D aircraft collision resolution
struct BuildingCollider {
    double centerX = 0.0;
    double centerZ = 0.0;
    float minY = 0.0f;
    float maxY = 0.0f;
    float halfWidth = 10.0f;
    float halfDepth = 10.0f;
    float cosYaw = 1.0f;
    float sinYaw = 0.0f;
    BuildingCategory category = BuildingCategory::Commercial;
};

struct CityStaticVertex {
    glm::vec3 pos;       // Chunk-local X/Z and absolute world Y
    glm::vec3 normal;
    glm::vec2 texCoord;  // Chunk-local meters [0..960] for seamless material tiling
    float partId;        // 10=road,11=yellow,12=white,13=sidewalk,14=park,15=bridge/curb,16=runway,17=light,18=track,19=plaza,20=tri,21=pitch,22=parking
};

struct CityInstanceRecord {
    double worldX = 0.0;
    float baseY = 0.0f;
    double worldZ = 0.0;
    float yawRad = 0.0f;
    glm::vec3 scale{ 1.0f };
    float matType = 0.0f;     // 0=Skyscraper,1=Commercial,2=Apartment,3=House,4=Warehouse,5=Antenna,6=Tree,7=Light,8=Car,9=Bus,10=Trim/Wall,11=TrafficRed,12=TrafficGreen,13=Sign/Shelter
    glm::vec3 colorTint{ 1.0f };
    float seedPhase = 0.0f;
    uint8_t meshId = 0;       // Index into shared City::m_meshes
    uint8_t minLodTier = 0;   // 0=near only (<1450m), 1=mid (<2900m), 2=far skyline (always while visible)
};

// Per-frame GPU instance payload uploaded to shared streaming VBO (48 bytes)
struct CityInstanceGPU {
    glm::vec4 posYaw;         // xyz = camera-relative world pos, w = yaw
    glm::vec4 scaleMat;       // xyz = scale, w = matType
    glm::vec4 colorSeed;      // rgb = color tint, w = seedPhase
};

// Exact baked road strip profile stored per chunk for O(1) collision & vehicle alignment
struct CityRoadSegmentData {
    int lineIdx = 0;          // 0..5 (nominal line center at 80, 240, 400, 560, 720, 880 m)
    bool alongZ = true;       // true: X = baseCross + lateralOffset(along); false: Z = baseCross + lateralOffset(along)
    bool highway = false;
    bool dividedMedian = false;
    bool isMountainRoad = false;
    bool isOverpass = false;
    bool isPinnedConnector = false;
    float halfWidth = 6.0f;
    float sidewalkWidth = 2.4f;
    float startAlong = 0.0f;  // Chunk-local [0..960]
    float endAlong = 0.0f;    // Chunk-local [0..960]
    float baseCross = 80.0f;  // Nominal cross coordinate in chunk-local meters
    float offStart = 0.0f;    // Deterministic lateral offset at global edgeU=0
    float offEnd = 0.0f;      // Deterministic lateral offset at global edgeU=1
    float curveAmp = 0.0f;    // sin(pi * edgeU) curved road swing (m)
    float sCurveAmp = 0.0f;   // sin(2 * pi * edgeU) winding S-curve bend (m)
    float edgeUStart = 0.0f;  // 0.0f (or 0.5f for chunk [0..80] second half)
    float edgeUEnd = 1.0f;    // 1.0f (or 0.5f for chunk [880..960] first half)
    std::vector<float> leftY;
    std::vector<float> centerY;
    std::vector<float> rightY;
    std::vector<uint8_t> isBridgeStep;
};

struct CityIntersectionNodeData {
    int ix = 0;               // 0..5
    int iz = 0;               // 0..5
    float centerX = 80.0f;
    float centerZ = 80.0f;
    float halfW = 6.0f;
    float halfD = 6.0f;
    float centerY = 0.0f;
    float gridY[3][3]{};      // [izSub: 0=-hd,1=0,2=+hd][ixSub: 0=-hw,1=0,2=+hw]
    bool isBridge = false;
    bool isRoundabout = false;
    bool hasN = false;
    bool hasS = false;
    bool hasW = false;
    bool hasE = false;
};

struct CityVehicleAgent {
    int segmentIdx = -1;      // Index into chunk roadSegments, or -1 if fallback
    float minAlong = 0.0f;    // Active drivable corridor start in chunk-local meters
    float maxAlong = 960.0f;  // Active drivable corridor end in chunk-local meters
    bool wrapsChunk = true;   // True for continuous full-chunk roads; false oscillates cleanly
    int gridLineIndex = 0;    // 0..5
    bool alongZ = true;
    float posAlongChunk = 0.0f;
    float currentY = 0.0f;
    float speedMps = 14.0f;
    float laneOffset = 3.2f;
    bool positiveDir = true;
    bool isBus = false;
    bool isTruck = false;
    glm::vec3 bodyColor{ 0.8f, 0.2f, 0.2f };
    float seedPhase = 0.0f;
};

struct CityChunk {
    ChunkCoord coord;
    double originX = 0.0;
    double originZ = 0.0;
    float minY = 0.0f;
    float maxY = 100.0f;
    std::string regionName;
    std::string zoneLabel;
    bool hasAirport = false;
    float airportPadY = 0.0f;

    GLuint roadVao = 0;
    GLuint roadVbo = 0;
    GLuint roadEbo = 0;
    GLsizei roadIndexCount = 0;

    std::vector<CityRoadSegmentData> roadSegments;
    std::vector<CityIntersectionNodeData> intersections;
    std::vector<CityInstanceRecord> instances;
    std::vector<BuildingCollider> colliders;
    std::vector<TreeCollider> treeColliders;
    std::vector<CityVehicleAgent> vehicles;
};

struct NearestAirportInfo {
    bool found = false;
    std::string code = "NONE";
    double worldX = 0.0;
    float worldY = 0.0f;
    double worldZ = 0.0;
    float distanceKm = 0.0f;
    float bearingDeg = 0.0f;
};

struct CityRegionTelemetry {
    std::string regionName = "VALLEY SECTOR";
    std::string zoneName = "RURAL";
    int nearbyBuildings = 0;
    NearestAirportInfo nearestAirport;
};

struct RoadGenConfig {
    // Slope thresholds expressed as rise/run grade (tan(theta)) and elevation bounds (meters)
    float urbanMaxAlongGrade       = 0.105f; // ~6.0 deg max end-to-end grade for urban grids
    float urbanMaxStepGrade        = 0.155f; // ~8.8 deg max local 20 m step grade
    float urbanMaxCrossGrade       = 0.135f; // ~7.7 deg max transverse bank angle
    float urbanMaxElevM            = 115.0f;

    float suburbanMaxAlongGrade    = 0.130f; // ~7.4 deg max grade for suburban streets
    float suburbanMaxStepGrade     = 0.175f; // ~9.9 deg max local step grade
    float suburbanMaxCrossGrade    = 0.150f; // ~8.5 deg max cross-slope
    float suburbanMaxElevM         = 128.0f;

    float ruralMaxAlongGrade       = 0.115f; // ~6.6 deg max grade for connecting rural highways
    float ruralMaxStepGrade        = 0.150f; // ~8.5 deg max local step grade
    float ruralMaxCrossGrade       = 0.155f;
    float ruralMaxElevM            = 132.0f;

    float mountainMaxAlongGrade    = 0.135f; // ~7.7 deg max grade for Entoto foothill access
    float mountainMaxStepGrade     = 0.165f;
    float mountainMaxCrossGrade    = 0.155f;
    float mountainMaxElevM         = 130.0f;

    float urbanBridgeMaxAlongGrade = 0.24f;  // Valley-bank approach limit for arterial river bridges

    float urbanGridMinDensity      = 0.34f;
    float suburbanMinDensity       = 0.16f;
};

// Infinite chunk-based procedural city generator with seamless roads/junctions,
// GPU-instanced buildings, 3-tier LOD, frustum culling, moving traffic, and airports.
class City {
public:
    explicit City(uint32_t seed = 1337u, float chunkWorldSize = 960.0f);
    ~City();

    City(const City&) = delete;
    City& operator=(const City&) = delete;

    bool initialize(const Terrain& terrain);
    void reseed(uint32_t newSeed, const Terrain& terrain);
    void applyGraphicsSettings(int loadRadius, int unloadRadius, float lodDistanceScale, float vegetationScale);

    void update(double playerX,
                double playerZ,
                const glm::vec3& forwardDir,
                const Terrain& terrain,
                float deltaTime,
                bool synchronousLoad = false);

    void render(const Shader& shader,
                const glm::dvec3& cameraWorldPos,
                const glm::mat4& viewProjMatrix,
                float nightFactor,
                float timeSeconds);

    void renderShadowCascade(const Shader& shadowShader,
                             const glm::dvec3& cameraWorldPos,
                             const glm::mat4& lightViewProj,
                             float cascadeRadius,
                             int cascadeIdx,
                             float timeSeconds);

    // Spatial queries for aircraft road/building/tree/air-traffic collision, ground vehicles & HUD
    void gatherNearbyColliders(double worldX,
                               double worldZ,
                               float searchRadius,
                               std::vector<BuildingCollider>& outColliders) const;

    void gatherNearbyTreeColliders(double worldX,
                                   double worldZ,
                                   float searchRadius,
                                   std::vector<TreeCollider>& outTrees) const;

    void gatherAirTrafficColliders(double worldX,
                                   double worldZ,
                                   float searchRadius,
                                   std::vector<BuildingCollider>& outColliders) const;

    void gatherVehicleColliders(double worldX,
                                double worldZ,
                                float searchRadius,
                                std::vector<BuildingCollider>& outColliders) const;

    // Exact surface lookup along baked roads, intersections, bridges, and airport runways
    bool sampleRoadSurfaceAt(double worldX,
                             double worldZ,
                             float& outSurfaceY,
                             bool& outIsBridge) const;

    SurfaceType classifySurfaceAt(double worldX,
                                  double worldZ,
                                  const Terrain& terrain,
                                  float& outSurfaceY) const;

    RunwayDescriptor queryNearestRunway(double worldX,
                                        double worldZ,
                                        const Terrain& terrain) const;

    // Nearest runway belonging to a specific airport (pass an empty code for any airport).
    RunwayDescriptor queryNearestRunwayByAirport(double worldX,
                                                 double worldZ,
                                                 const Terrain& terrain,
                                                 const std::string& airportCode) const;

    CityRegionTelemetry queryTelemetryAt(double worldX, double worldZ, const Terrain& terrain) const;

    // Self-verification & configuration helpers
    void setRoadGenConfig(const RoadGenConfig& cfg) { m_roadConfig = cfg; }
    const RoadGenConfig& getRoadGenConfig() const { return m_roadConfig; }
    bool verifyRoadContinuityAcrossChunks(int64_t cx, int64_t cz, const Terrain& terrain) const;
    bool verifyBuildingsRestOnTerrain(int64_t cx, int64_t cz, const Terrain& terrain) const;
    bool verifyChunkHasValidRoadNetwork(int64_t cx, int64_t cz) const;
    bool verifyNoIsolatedRoadSegments(int64_t cx, int64_t cz, const Terrain& terrain) const;
    bool verifyRoadSlopesWithinLimits(int64_t cx, int64_t cz, const Terrain& terrain) const;
    size_t getLoadedCityChunkCount() const { return m_chunks.size(); }
    size_t getRenderedChunkCount() const { return m_lastRenderedChunks; }
    size_t getLastRenderedInstances() const { return m_lastRenderedInstances; }
    uint32_t getSeed() const { return m_seed; }

private:
    enum MeshId : uint8_t {
        MESH_BOX = 0,
        MESH_TIERED_TOWER = 1,
        MESH_GABLED_HOUSE = 2,
        MESH_WAREHOUSE = 3,
        MESH_ANTENNA = 4,
        MESH_TREE = 5,
        MESH_STREETLIGHT = 6,
        MESH_CAR = 7,
        MESH_BUS = 8,
        MESH_DOME_HALL = 9,
        MESH_APARTMENT = 10,
        MESH_SHOPPING_MALL = 11,
        MESH_TRAFFIC_SIGNAL = 12,
        MESH_BUS_SHELTER = 13,
        MESH_ROAD_SIGN = 14,
        MESH_COMPOUND_WALL = 15,
        MESH_TREE_BROAD = 16,
        MESH_TUKUL_HOUSE = 17,
        MESH_CIVIC_PALACE = 18,
        MESH_TOWER_CRANE = 19,
        MESH_PARK_BENCH = 20,
        MESH_BILLBOARD = 21,
        MESH_AIRCRAFT_JET = 22,
        MESH_ATC_TOWER = 23,
        MESH_JETWAY = 24,
        MESH_GSE_TRUCK = 25,
        MESH_CHAMFER_TOWER = 26,
        MESH_TREE_CYPRESS = 27,
        MESH_SHRUB_GRASS = 28,
        MESH_COUNT = 29
    };

    struct SharedMeshGL {
        GLuint vao = 0;
        GLuint vbo = 0;
        GLuint ebo = 0;
        GLuint instanceVbo = 0;
        size_t instanceCapacityBytes = 0;
        GLsizei indexCount = 0;
    };

    uint32_t m_seed = 1337u;
    float m_chunkWorldSize = 960.0f;
    float m_waterLevel = 0.0f;
    int m_loadRadius = 4;
    int m_unloadRadius = 6;
    float m_lodDistScale = 1.0f;
    float m_vegetationScale = 1.0f;
    RoadGenConfig m_roadConfig;

    SharedMeshGL m_meshes[MESH_COUNT];

    std::unordered_map<ChunkCoord, CityChunk, ChunkCoordHash> m_chunks;
    std::vector<std::pair<float, const CityChunk*>> m_visibleChunks;
    std::vector<CityInstanceGPU> m_stagingPerMesh[MESH_COUNT];
    std::vector<AirTrafficAgent> m_airTraffic;

    void initAirTraffic();

    size_t m_lastRenderedChunks = 0;
    size_t m_lastRenderedInstances = 0;

    void releaseAllGL();
    void destroyChunk(CityChunk& chunk);
    void buildSharedUnitMeshes();

    struct MacroRegionPlan {
        int64_t rx = 0;
        int64_t rz = 0;
        int64_t hubCx = 0;
        int64_t hubCz = 0;
        int64_t airportCx = 0;
        int64_t airportCz = 0;
        std::string regionName;
        std::string airportCode;
    };

    enum class MacroEnvZone : uint8_t {
        Downtown = 0,
        Bole = 1,
        MeskelStadium = 2,
        Residential = 3,
        Airport = 4,
        Countryside = 5,
        EntotoForest = 6,
        MountainWilds = 7
    };

    MacroRegionPlan getMacroRegionPlan(int64_t rx, int64_t rz) const;
    float computeUrbanDensity(int64_t cx, int64_t cz) const;
    float computeUrbanDensityAtWorld(double worldX, double worldZ) const;
    MacroEnvZone classifyWorldZone(double worldX, double worldZ, const Terrain& terrain) const;
    bool isAirportChunk(int64_t cx, int64_t cz) const;
    bool isPointInAirportReserve(int64_t cx, int64_t cz, float localX, float localZ) const;
    std::string classifyAddisDistrict(double worldX, double worldZ, const Terrain& terrain) const;

    // Deterministic non-grid curved node-and-edge road architecture
    bool isHighwayGlobalIndex(int64_t gridIdx) const;
    bool isPinnedAirportRoadEdge(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB) const;
    void computeEdgeCurveParams(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB,
                                bool isBorderHalfEdge, const Terrain& terrain,
                                float& outCurveAmp, float& outSCurveAmp) const;
    bool isBaseRoadCandidate(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB, const Terrain& terrain) const;
    bool isRoadSegmentActive(int64_t gxA, int64_t gzA, int64_t gxB, int64_t gzB, const Terrain& terrain) const;
    bool isRoundaboutNode(int64_t gx, int64_t gz, const Terrain& terrain) const;
    glm::vec2 getGlobalNodeOffset(int64_t gx, int64_t gz, const Terrain& terrain) const;
    static void evalSegmentCenter(const CityRoadSegmentData& seg,
                                  float localAlong,
                                  float& outCross,
                                  float& outDeriv);
    static void computeVehicleWorldPose(const CityChunk& ch,
                                        const CityVehicleAgent& veh,
                                        double& outWorldX,
                                        double& outWorldZ,
                                        float& outYaw,
                                        glm::vec3& outScale,
                                        MeshId& outMesh,
                                        float& outMatType);
    float evalRoadSurfacePointY(double worldX,
                                double worldZ,
                                bool isHighwayAxis,
                                const Terrain& terrain,
                                bool& outIsBridge) const;
    void computeIntersectionGridY(int64_t gx,
                                  int64_t gz,
                                  float halfW,
                                  float halfD,
                                  const Terrain& terrain,
                                  CityIntersectionNodeData& outNode) const;

    void createCityChunk(const ChunkCoord& coord, const Terrain& terrain);
};
