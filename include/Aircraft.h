#pragma once

#include "AircraftSpec.h"
#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct AircraftVertex {
    glm::vec3 position;
    glm::vec3 normal;
    glm::vec2 texCoord;
};

struct AircraftMaterial {
    std::string name = "Default";
    glm::vec3 diffuse  = glm::vec3(0.82f, 0.84f, 0.88f);
    glm::vec3 specular = glm::vec3(0.55f, 0.55f, 0.60f);
    glm::vec3 emissive = glm::vec3(0.0f);
    float shininess    = 64.0f;
    GLuint diffuseTex  = 0;
    bool hasTexture    = false;
};

struct AircraftMeshSection {
    uint32_t startIndex = 0;
    uint32_t indexCount = 0;
    uint32_t cockpitStartIndex = 0;
    uint32_t cockpitIndexCount = 0;
    AircraftMaterial material;
};

enum class GearDeploymentState : uint8_t {
    Up = 0,
    Moving = 1,
    Down = 2
};

enum class EngineLifecycleState : uint8_t {
    Off = 0,
    Starting = 1,
    Running = 2,
    Shutdown = 3,
    Failed = 4
};

struct TwinEngineUnit {
    EngineLifecycleState state = EngineLifecycleState::Running;
    float spool01 = 0.42f;
    float health01 = 1.0f;
    float egtCelsius = 520.0f;
};

struct AircraftAttachMesh {
    GLuint vao = 0;
    GLuint vbo = 0;
    GLuint ebo = 0;
    uint32_t indexCount = 0;
};

struct FlightControlInput {
    float pitch    = 0.0f; // +1 = W (nose up), -1 = S (nose down)
    float roll     = 0.0f; // -1 = A (roll left), +1 = D (roll right)
    float yaw      = 0.0f; // +1 = Q (yaw left), -1 = E (yaw right)
    float throttle = 0.0f; // +1 = PageUp/Up (increase throttle), -1 = PageDown/Down (decrease throttle)
    float vertical = 0.0f; // +1 = R (climb), -1 = F (descend)
    float brake    = 0.0f; // 0..1 = Space (progressive main-wheel brake pressure)
};

struct AircraftExteriorLights {
    bool landingLights = true;
    bool taxiLights    = false;
    bool parkingLights = false;
    bool navLights     = true;
    bool strobeLights  = true;
    bool beaconLight   = true;
};

struct FlightDamageModifiers {
    float controlAuthority = 1.0f;      // Scales responsiveness under damage (1.0=healthy, 0=locked)
    float maxSpeedScale = 1.0f;         // Caps maximum speed under engine trouble
    glm::vec3 damagedTorqueBias{ 0.0f };// Induced asymmetrical pitch/yaw/roll pull (rad/s)
    bool controlsLocked = false;        // True after confirmed crash
    bool onGround = false;              // True while landing gear rests upright on surface
    float groundRollingDrag = 1.6f;     // Surface rolling resistance deceleration (m/s^2)
    float groundSlopeSin = 0.0f;        // Longitudinal terrain slope projection (+ = downhill ahead)
};

// Loads a 3D Wavefront OBJ aircraft model and manages its transform & flight state.
class Aircraft {
public:
    Aircraft() = default;
    ~Aircraft();

    Aircraft(const Aircraft&) = delete;
    Aircraft& operator=(const Aircraft&) = delete;

    bool loadModel(const std::string& objPath);
    void unloadModel() { releaseGL(); }
    bool hasModel() const { return m_vao != 0; }

    // Data-driven airframe configuration. Applying a spec changes the real flight
    // model, fuel tank, gear geometry, cockpit eye point and system availability.
    void applySpec(const AircraftSpec& spec, bool resetState = true);
    const AircraftSpec& getSpec() const { return m_spec; }
    float getStallSpeedMps() const { return m_spec.stallSpeedMps; }
    float getCruiseSpeedMps() const { return m_spec.cruiseSpeedMps; }
    bool hasAutopilotSystem() const { return m_spec.autopilot; }
    bool hasAutothrottleSystem() const { return m_spec.autothrottle; }
    bool hasIlsSystem() const { return m_spec.ils; }
    bool hasGpwsSystem() const { return m_spec.gpws; }
    bool hasRetractableGear() const { return m_spec.retractableGear; }
    bool hasFlapSystem() const { return m_spec.flaps; }
    void update(const FlightControlInput& input,
                float deltaTime,
                const glm::vec3& windVector = glm::vec3(0.0f),
                const glm::vec3& turbulenceAngular = glm::vec3(0.0f),
                float turbulenceVertical = 0.0f,
                const FlightDamageModifiers& damageMods = FlightDamageModifiers{});
    void render(const Shader& shader,
                const glm::dvec3& cameraWorldPos,
                bool cockpitView = false,
                float simTimeSec = 0.0f,
                float nightFactor = 0.0f) const;
    void renderShadow(const Shader& shadowShader, const glm::dvec3& cameraWorldPos) const;
    // Translucent piston-propeller blur slices; call after the opaque scene pass.
    void renderPropBlur(const Shader& shader, const glm::dvec3& cameraWorldPos) const;

    // Exterior Lighting Systems (Landing, Taxi, Parking/Stand, Nav, Strobe, Anti-Collision Beacon)
    void setExteriorLights(const AircraftExteriorLights& lights) { m_extLights = lights; }
    const AircraftExteriorLights& getExteriorLights() const { return m_extLights; }
    bool toggleLandingLights() { m_extLights.landingLights = !m_extLights.landingLights; return m_extLights.landingLights; }
    bool toggleTaxiLights()    { m_extLights.taxiLights = !m_extLights.taxiLights; return m_extLights.taxiLights; }
    bool toggleParkingLights() { m_extLights.parkingLights = !m_extLights.parkingLights; return m_extLights.parkingLights; }
    bool toggleNavLights()     { m_extLights.navLights = !m_extLights.navLights; return m_extLights.navLights; }
    bool toggleStrobeLights()  { m_extLights.strobeLights = !m_extLights.strobeLights; return m_extLights.strobeLights; }
    bool toggleBeaconLight()   { m_extLights.beaconLight = !m_extLights.beaconLight; return m_extLights.beaconLight; }
    bool isLandingBeamActive() const { return m_extLights.landingLights; }
    bool isTaxiBeamActive() const { return m_extLights.taxiLights && m_gearDeployProgress > 0.70f; }
    static float computeBeaconPulse(float simTimeSec);
    static float computeStrobeFlash(float simTimeSec);

    void applyExteriorLightsToShader(const Shader& shader,
                                     const glm::dvec3& cameraWorldPos,
                                     float nightFactor,
                                     float weatherDarkness,
                                     float simTimeSec,
                                     bool disableSpotlights = false) const;

    // Ground Braking, Parking Brake & Low-Speed Complete Stop Latch
    static constexpr float kGroundStopThresholdMps = 0.40f;
    void setParkingBrake(bool engaged);
    bool toggleParkingBrake();
    bool isParkingBrakeEngaged() const { return m_parkingBrake; }
    float getBrakePressure01() const { return m_brakePressure01; }
    bool isGroundStopped() const { return m_groundStoppedLatched && m_speed <= kGroundStopThresholdMps; }

    // Visual scorching & engine dimming driven by DamageSystem
    void setDamageVisualState(float scorchFactor, float enginePowerScale, bool crashedVisual);

    // Retractable landing gear & 3-point tricycle gear contact coordinates (Nose, LeftMain, RightMain)
    void setGearDown(bool down, bool instant = true);
    void setGearTargetDown(bool down) { m_gearDown = down; }
    void toggleGear();
    bool isGearDown() const { return getGearDeploymentState() == GearDeploymentState::Down; }
    bool isGearCommandedDown() const { return m_gearDown; }
    GearDeploymentState getGearDeploymentState() const;
    float getGearDeployProgress() const { return m_gearDeployProgress; }
    std::array<glm::dvec3, 3> getLandingGearContactPoints() const;

    // Throttle (0..1) & smooth engine spool power (0..1)
    void setThrottle(float norm01);
    float getThrottle() const { return m_throttle; }
    float getThrottlePercent() const { return m_throttle * 100.0f; }
    float getEnginePower() const { return m_enginePower; }
    float getEnginePowerPercent() const { return m_enginePower * 100.0f; }

    // Twin-Engine Management (0 = Left, 1 = Right) & Jet-A1 Fuel System
    static constexpr float kMaxFuelCapacityKg = 2400.0f; // default airframe tank
    static constexpr float kLowFuelPercentThreshold = 15.0f;

    void resetEnginesAndFuel(bool enginesRunning = true, float initialPower01 = 0.42f);
    bool commandEngineStart(int engineIdx = -1);     // -1=Both, 0=Left, 1=Right
    void commandEngineShutdown(int engineIdx = -1);  // -1=Both, 0=Left, 1=Right
    bool toggleEngine(int engineIdx);
    void setEngineHealth(int engineIdx, float health01);
    void failEngine(int engineIdx);
    const TwinEngineUnit& getEngine(int engineIdx) const;
    int getRunningEngineCount() const;
    // Piston propeller RPM derived from engine state and power (0 when shut down and static).
    float getPropRpm() const;
    // Flap limit speed for this airframe (piston props use lower GA VFE speeds).
    float getFlapLimitSpeedMps(int notch) const;
    bool isAnyEngineRunningOrStarting() const;
    bool hasAnyEngineFailed() const;
    float getEngineAsymmetryYawBias() const;

    void setFuelKg(float kg);
    void refuelFull();
    float getFuelKg() const { return m_fuelKg; }
    float getMaxFuelKg() const { return m_maxFuelKg; }
    float getFuelPercent() const { return (m_fuelKg / std::max(1.0f, m_maxFuelKg)) * 100.0f; }
    float getFuelFlowKgPerHr() const { return m_fuelFlowKgPerHr; }
    bool isFuelEmpty() const { return m_fuelKg <= 0.05f; }
    bool isLowFuel() const { return getFuelPercent() <= kLowFuelPercentThreshold; }
    static const char* getEngineStateName(EngineLifecycleState state);

    // 4-notch Flaps: 0=0 deg, 1=10 deg (Takeoff), 2=20 deg (Approach), 3=30 deg (Landing)
    bool stepFlaps(int deltaNotch);
    bool setFlapNotch(int notch, bool bypassSpeedCheck = false, bool instant = false);
    int getFlapNotch() const { return m_flapNotch; }
    float getTargetFlapDegrees() const;
    float getFlapAngleDegrees() const { return m_flapAngleDeg; }
    bool isFlapOverspeedBlocked() const { return m_flapOverspeedTimer > 0.0f; }
    static float getFlapMaxSafeSpeedMps(int notch);

    // Animated flight control surface deflection angles (degrees)
    float getAileronDeflectionDeg() const { return m_aileronDeflectionDeg; }
    float getElevatorDeflectionDeg() const { return m_elevatorDeflectionDeg; }
    float getRudderDeflectionDeg() const { return m_rudderDeflectionDeg; }

    // Speed brake / spoiler panels (only on airframes with parts.spoilerCount > 0)
    bool toggleSpeedBrake() { m_speedBrakeArmed = !m_speedBrakeArmed; return m_speedBrakeArmed; }
    bool isSpeedBrakeArmed() const { return m_speedBrakeArmed; }
    float getSpoilerAngleDeg() const { return m_spoilerAngleDeg; }
    float getSpoilerDeploy01() const { return std::clamp(m_spoilerAngleDeg / 45.0f, 0.0f, 1.0f); }
    bool hasSpoilers() const { return m_spec.parts.spoilerCount > 0; }

    // Transform & flight state helpers
    void setPosition(const glm::dvec3& pos) { m_position = pos; }
    void setOrientation(const glm::quat& ori) { m_orientation = glm::normalize(ori); }
    void setSpeed(float speed, bool syncEngine = true);

    // Apply incremental local-space rotations (pitch around +X, yaw around +Y, roll around -Z)
    void rotateLocal(float pitchDeltaRad, float yawDeltaRad, float rollDeltaRad);

    glm::mat4 getModelMatrix(const glm::dvec3& cameraWorldPos) const;
    const glm::dvec3& getWorldPosition() const { return m_position; }
    glm::vec3 getPosition() const { return glm::vec3(m_position); }
    const glm::quat& getOrientation() const { return m_orientation; }
    const glm::vec3& getVelocity() const { return m_velocity; }
    float getSpeed() const { return m_speed; }
    float getMinSpeed() const { return m_minSpeed; }
    float getMaxSpeed() const { return m_maxSpeed; }
    float getBoundingRadius() const { return m_boundingRadius; }
    // Axis-aligned local-space mesh bounds (metres). Used by the hangar preview
    // to frame every airframe consistently; zero-sized before a model is loaded.
    const glm::vec3& getLocalBoundsMin() const { return m_localBoundsMin; }
    const glm::vec3& getLocalBoundsMax() const { return m_localBoundsMax; }
    float getPitchRate() const { return m_pitchRate; }
    float getRollRate() const { return m_rollRate; }
    float getYawRate() const { return m_yawRate; }

    // Local basis vectors in world space
    glm::vec3 getForward() const { return glm::normalize(m_orientation * glm::vec3(0.0f, 0.0f, -1.0f)); }
    glm::vec3 getRight() const   { return glm::normalize(m_orientation * glm::vec3(1.0f, 0.0f,  0.0f)); }
    glm::vec3 getUp() const      { return glm::normalize(m_orientation * glm::vec3(0.0f, 1.0f,  0.0f)); }

    // Navigation angles in degrees for HUD telemetry
    float getHeadingDegrees() const;
    float getPitchDegrees() const;
    float getRollDegrees() const;

    // Cockpit eye position in world space (double precision for infinite terrain)
    glm::dvec3 getCockpitWorldPosition() const;

    size_t getVertexCount() const { return m_vertexCount; }
    size_t getTriangleCount() const { return m_triangleCount; }
    size_t getSectionCount() const { return m_sections.size(); }

private:
    glm::dvec3 m_position{0.0, 180.0, 0.0};
    glm::quat m_orientation{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 m_velocity{0.0f, 0.0f, -95.0f};
    float m_speed = 95.0f;
    float m_minSpeed = 0.0f;    // Prevent unrealistic negative reverse airspeed on jet HUD
    float m_maxSpeed = 240.0f;
    float m_maxAltitude = 1600.0f;
    float m_boundingRadius = 3.2f;
    glm::vec3 m_localBoundsMin{ 0.0f };
    glm::vec3 m_localBoundsMax{ 0.0f };

    AircraftSpec m_spec{};
    float m_maxFuelKg = kMaxFuelCapacityKg;

    // Smoothed angular & vertical velocities (radians/sec, meters/sec)
    float m_pitchRate = 0.0f;
    float m_rollRate  = 0.0f;
    float m_yawRate   = 0.0f;
    float m_verticalVel = 0.0f;

    float m_damageScorch = 0.0f;
    float m_engineGlowScale = 1.0f;
    bool  m_crashedVisual = false;

    // Realistic control systems: throttle, twin engine spool/fuel, flaps, retractable gear & surface deflections
    float m_throttle = 0.42f;             // 0..1 commanded pilot throttle
    float m_enginePower = 0.42f;          // 0..1 combined twin-engine thrust response
    std::array<TwinEngineUnit, 2> m_engines{};
    float m_fuelKg = kMaxFuelCapacityKg;
    float m_fuelFlowKgPerHr = 0.0f;
    bool  m_fuelStarved = false;
    int   m_flapNotch = 0;                // 0=0 deg, 1=10 deg, 2=20 deg, 3=30 deg
    float m_flapAngleDeg = 0.0f;          // Smoothed hydraulic flap extension (deg)
    float m_flapOverspeedTimer = 0.0f;    // HUD warning countdown when flap notch blocked by Vfe
    bool  m_gearDown = true;              // Commanded target gear position
    float m_gearDeployProgress = 1.0f;    // 0.0=UP (retracted), 1.0=DOWN (extended & locked)
    float m_aileronDeflectionDeg = 0.0f;  // +roll => right aileron UP / left aileron DOWN
    float m_elevatorDeflectionDeg = 0.0f; // +pitch => elevator trailing edge UP
    float m_rudderDeflectionDeg = 0.0f;   // +yaw => rudder trailing edge LEFT
    bool  m_speedBrakeArmed = false;      // cockpit speed brake lever armed
    float m_spoilerAngleDeg = 0.0f;       // smoothed spoiler panel deflection (0..45 deg)

    GLuint m_vao = 0;
    GLuint m_vbo = 0;
    GLuint m_ebo = 0;
    GLuint m_cockpitVao = 0;
    GLuint m_cockpitEbo = 0;
    std::vector<AircraftMeshSection> m_sections;
    size_t m_vertexCount = 0;
    size_t m_triangleCount = 0;

    // Lightweight procedurally-built movable aircraft components (attached cleanly in model space)
    AircraftAttachMesh m_flapMesh;         // Span=2.15m, chord=0.48m hinged along Z=0
    AircraftAttachMesh m_aileronMesh;      // Span=2.05m, chord=0.36m hinged along Z=0
    AircraftAttachMesh m_flapOutMesh;      // Outboard trailing-edge flap panel
    AircraftAttachMesh m_slatMesh;         // Leading-edge slat strip
    AircraftAttachMesh m_spoilerMesh;      // Inboard spoiler / speed brake panel
    AircraftAttachMesh m_spoilerOutMesh;   // Outboard spoiler / speed brake panel
    AircraftAttachMesh m_elevatorMesh;     // Span=2.10m, chord=0.36m hinged along Z=0
    AircraftAttachMesh m_rudderMesh;       // Vertical fin rudder height=1.36m, chord=0.44m hinged along Z=0
    AircraftAttachMesh m_gearStrutMesh;    // Metallic oleo strut, torque link & collar extending along -Y
    AircraftAttachMesh m_gearTireMesh;     // Dual cylindrical rubber tires & center axle around local X
    AircraftAttachMesh m_gearWheelRimMesh; // Machined alloy wheel hub rims paired with gear tires
    AircraftAttachMesh m_gearDoorMesh;     // Flush fuselage bay cover panel
    AircraftAttachMesh m_gearFairingNoseMesh; // Streamlined nose wheel fairing (light GA gear)
    AircraftAttachMesh m_gearFairingMainMesh; // Streamlined main wheel fairings (light GA gear)
    AircraftAttachMesh m_lightBulbMesh;    // Optical dome lens emitter for nav, strobe, beacon & flood lights
    AircraftAttachMesh m_lightBezelMesh;   // Parabolic metal reflector bezel ring for landing/taxi housings
    AircraftAttachMesh m_flapTrackMesh;    // Under-wing aerodynamic flap track fairing canoes
    AircraftAttachMesh m_beamConeMesh;     // Volumetric additive haze cone for landing/taxi beams
    AircraftAttachMesh m_fanMesh;          // Rotating turbofan fan: spinner cone + blades
    AircraftAttachMesh m_propMesh;         // Rotating tractor propeller: two twisted blades (piston)
    AircraftAttachMesh m_propSpinnerMesh;  // Polished aluminium propeller spinner (piston)
    AircraftAttachMesh m_propTipMesh;      // Yellow painted blade tip markings (piston)
    AircraftAttachMesh m_propSmearMesh;    // r.p.m.-driven blade smear wedges (piston)
    AircraftAttachMesh m_propBlurMesh;     // High-power propeller blur disc (piston, blended)
    mutable std::array<float, 2> m_fanAngleRad{ 0.0f, 0.0f }; // per-engine fan / propeller rotation angle

    AircraftExteriorLights m_extLights{};
    mutable float m_cachedDarkMix = 0.0f;
    bool  m_parkingBrake = false;
    float m_brakePressure01 = 0.0f;
    bool  m_groundStoppedLatched = false;

    void buildAttachedMeshes();
    void renderAttachedParts(const Shader& shader,
                             const glm::mat4& modelBase,
                             float simTimeSec,
                             float nightFactor) const;
    void renderVolumetricBeams(const Shader& shader,
                               const glm::mat4& modelBase,
                               float nightFactor,
                               float weatherWetness) const;
    void renderAttachedPartsShadow(const Shader& shadowShader, const glm::mat4& modelBase) const;
    void releaseAttachedMeshes();

    static std::unordered_map<std::string, AircraftMaterial> loadMtlFile(const std::string& mtlPath);
    static GLuint loadTexture2D(const std::string& path);
    void releaseGL();
};
