#pragma once

#include "Aircraft.h"
#include "City.h"
#include "GpwsTypes.h"
#include "Terrain.h"

#include <array>
#include <string>

enum class ObstacleType : uint8_t {
    None = 0,
    Terrain = 1,
    Mountain = 2,
    Water = 3,
    Road = 4,
    Bridge = 5,
    Runway = 6,
    Tree = 7,
    Building = 8,
    AirportStructure = 9,
    Aircraft = 10,
    GroundVehicle = 11,
    StreetObstacle = 12
};

struct RunwayApproachState {
    bool runwayDetected = false;
    std::string airportCode;
    std::string runwayDesignator;
    double runwayCenterX = 0.0;
    double runwayCenterZ = 0.0;
    float runwaySurfaceY = 0.0f;
    float runwayHalfLength = 790.0f;
    float runwayHalfWidth = 28.0f;
    float distanceToThresholdM = 0.0f;
    float centerlineDeviationM = 0.0f; // Signed meters: - = Left of centerline, + = Right
    float headingErrorDeg = 0.0f;      // Degrees off nearest runway heading
    float glideSlopeErrorM = 0.0f;     // + = Too high above glideslope, - = Too low
    bool onRunwayFootprintXZ = false;
    bool alignedHeading = false;
    bool alignedCenterline = false;
    bool tooHighWarning = false;
    bool tooLowWarning = false;
    bool misalignedWarning = false;
    bool offCenterlineWarning = false;
    bool excessiveSpeedWarning = false;
    bool highSinkWarning = false;
    bool highBankWarning = false;
    bool gearUpWarning = false;
};

struct CollisionResult {
    bool collided = false;
    bool buildingCollision = false;
    bool lowAltitudeWarning = false;
    bool approachingObstacleWarning = false;
    GpwsWarningType gpwsAlert = GpwsWarningType::None;
    bool sinkRateWarning = false;
    bool dontSinkWarning = false;
    bool tooLowTerrainWarning = false;

    float groundHeight = 0.0f;
    float aglAltitude = 0.0f; // Height above terrain, water, or raised road/bridge deck (meters)

    ObstacleType obstacleType = ObstacleType::None;
    ObstacleType warningObstacle = ObstacleType::None;
    SurfaceType surfaceType = SurfaceType::Terrain;
    SurfaceType primaryLandingSurface = SurfaceType::Terrain;

    int gearContactCount = 0;      // Number of tricycle gear contact points touching surface (0..3)
    int gearOnRunwayCount = 0;     // Number of touching gear points inside AirportRunway bounds
    bool allTouchdownsOnRunway = false;
    bool touchedWithGearDown = true;
    std::array<SurfaceType, 3> gearSurfaces{
        SurfaceType::Terrain, SurfaceType::Terrain, SurfaceType::Terrain
    };

    float penetrationDepth = 0.0f;
    float impactNormalSpeed = 0.0f; // Speed along inward obstacle normal (m/s)
    float verticalSinkRate = 0.0f;  // Downward vertical velocity magnitude (m/s)
    float headOnAlignment = 0.0f;   // 0=glancing side scrape, 1=direct head-on impact
    glm::dvec3 impactWorldPos{ 0.0 };
    glm::vec3 impactNormal{ 0.0f, 1.0f, 0.0f };

    RunwayApproachState approach;

    bool isAirportPavedSurface() const {
        return primaryLandingSurface == SurfaceType::AirportRunway ||
               primaryLandingSurface == SurfaceType::AirportApron ||
               primaryLandingSurface == SurfaceType::AirportTaxiway;
    }
};

// Ground-vehicle road surface contact query prepared for road-bound traffic & future vehicle physics
struct VehicleRoadContact {
    bool onRoad = false;
    bool onBridge = false;
    float surfaceY = 0.0f;
};

struct GpwsTrackerState {
    bool wasGrounded = true;
    bool postTakeoffActive = false;
    float postTakeoffTimer = 0.0f;
    float takeoffPeakAgl = 0.0f;

    void reset(bool groundedNow = true) {
        wasGrounded = groundedNow;
        postTakeoffActive = false;
        postTakeoffTimer = 0.0f;
        takeoffPeakAgl = 0.0f;
    }
};

// Performs oriented multi-point terrain, water, runway, road/bridge, tree,
// building, and other-aircraft collision detection & lookahead warning.
class Collision {
public:
    static CollisionResult resolveTerrainCollision(Aircraft& aircraft,
                                                   const Terrain& terrain,
                                                   bool crashModeEnabled = true);

    static CollisionResult resolveWorldCollision(Aircraft& aircraft,
                                                 const Terrain& terrain,
                                                 const City& city,
                                                 bool crashModeEnabled = true);

    static GpwsWarningType evaluateGpws(const Aircraft& aircraft,
                                        CollisionResult& ioCol,
                                        const Terrain& terrain,
                                        const City& city,
                                        GpwsTrackerState& ioTracker,
                                        float deltaTime);

    static VehicleRoadContact resolveGroundVehicleOnRoad(double worldX,
                                                         double worldZ,
                                                         const Terrain& terrain,
                                                         const City& city);

    static const char* getObstacleName(ObstacleType type);
};
