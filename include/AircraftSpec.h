#pragma once

#include <glm/glm.hpp>

#include <array>
#include <string>
#include <vector>

enum class AircraftCategory : int {
    BusinessJet = 0,
    Airliner = 1,
    GeneralAviation = 2,
    Fighter = 3
};

enum class EngineKind : int {
    Turbofan = 0,
    Turbojet = 1,
    PistonProp = 2
};

// Per-airframe engine sound character used by SoundSystem's procedural synthesis.
enum class EngineSoundProfile : int {
    BizjetTurbofan = 0, // twin small tail-mounted turbofans: smooth, high-pitched whine, quiet
    Airliner737 = 1,    // twin large high-bypass turbofans: deep rumble, buzzy fan growl
    AirlinerA320 = 2,   // twin large high-bypass turbofans: brighter, smoother fan whine
    PistonProp = 3,     // single 4-cylinder piston engine + propeller (Cessna 172)
    FighterJet = 4      // single afterburning turbofan: strong whine, roar and afterburner kick
};

// Interior style used by Cockpit to build the 3D flight deck and the avionics suite.
enum class CockpitStyle : int {
    BusinessJet = 0,
    Boeing = 1,
    Airbus = 2,
    Fighter = 3,
    Cessna = 4
};

// One animated hinged control surface (flap, aileron, elevator or rudder).
// pos is the hinge centre at mid-span (rudder: hinge base point).
struct AircraftHingedPartDef {
    bool enabled = true;
    glm::vec3 pos{ 0.0f };
    float halfSpan = 1.0f;   // half span in metres
    float chord = 0.45f;     // surface chord in metres
    float thickness = 0.04f; // half thickness at the hinge line
    float dihedralDeg = 0.0f;
    float sweepDeg = 0.0f;   // signed per side: right wing negative, left wing positive
    float height = 1.36f;    // used by the vertical rudder only
};

// One landing gear leg. The tire bottom sits at anchor.y - strutLen - tireRadius.
// lateralOffset moves the wheel centre outboard of the anchor so a canted
// spring-steel leg (Cessna 172) can attach to the fuselage and reach its wheel.
struct AircraftGearLegDef {
    glm::vec3 anchor{ 0.0f };
    float strutLen = 0.75f;
    float tireRadius = 0.17f;
    float tireWidthScale = 0.14f;
    float strutThickScale = 1.05f;
    float lateralOffset = 0.0f;
    int retractAxis = 0;          // 0 = around X (fore/aft retraction), 1 = around Z (sideways)
    float retractAngleDeg = -88.0f; // signed rotation applied at full retraction
    bool nose = true;
    bool hasDoor = true;
};

// All per-airframe geometry hooks used by the procedural attached parts
// (movable control surfaces, gear, lights). Defaults match the original twinjet.
struct AircraftPartLayout {
    std::array<AircraftHingedPartDef, 2> flaps{};    // [0] = left, [1] = right
    std::array<AircraftHingedPartDef, 2> ailerons{}; // [0] = left, [1] = right
    std::array<AircraftHingedPartDef, 2> elevators{};// [0] = left, [1] = right
    AircraftHingedPartDef rudder{};

    // Optional extra wing high-lift / drag devices (disabled for legacy airframes).
    std::array<AircraftHingedPartDef, 2> flapsOutboard{}; // outboard trailing-edge flaps
    bool flapsOutboardEnabled = false;
    std::array<AircraftHingedPartDef, 4> slats{};         // 0/1 = left inboard/outboard, 2/3 = right inboard/outboard
    bool slatsEnabled = false;
    std::array<AircraftHingedPartDef, 4> spoilers{};      // 0=L inboard,1=L outboard,2=R inboard,3=R outboard
    int spoilerCount = 0;

    // Premium exterior gear set: rounded treaded tires, detailed hubs and struts,
    // twin nose-gear doors and rudder-linked nose-wheel steering (737-800 upgrade).
    bool detailedGear = false;
    // Light general-aviation gear: one wheel per leg on a simple oleo strut (C172).
    bool singleWheelGear = false;
    // Airfoil-section movable surfaces (slats, flaps, ailerons, spoilers, elevators, rudder)
    // instead of the legacy beveled slab panels.
    bool detailedSurfaces = false;

    std::array<glm::vec3, 4> flapTracks{};
    int flapTrackCount = 4;

    std::array<AircraftGearLegDef, 3> gear{}; // 0 = nose, 1 = left main, 2 = right main
    glm::vec3 noseDoorHalf{ 0.22f, 0.022f, 0.28f };
    glm::vec3 mainDoorHalf{ 0.275f, 0.022f, 0.294f };

    glm::vec3 landingPosL{ -1.90f, -0.06f, -1.14f };
    glm::vec3 landingPosR{ +1.90f, -0.06f, -1.14f };
    glm::vec3 landingDir{ 0.0f, -0.096f, -0.995f };
    glm::vec3 taxiPos{ 0.0f, -0.66f, -4.24f };
    glm::vec3 taxiDir{ 0.0f, -0.145f, -0.989f };

    glm::vec3 navL{ -6.86f, 1.08f, 2.02f };
    glm::vec3 navR{ +6.86f, 1.08f, 2.02f };
    glm::vec3 navTail{ 0.0f, 2.68f, 6.38f };
    glm::vec3 strobeL{ -6.86f, 1.05f, 2.13f };
    glm::vec3 strobeR{ +6.86f, 1.05f, 2.13f };
    glm::vec3 strobeTail{ 0.0f, 2.68f, 6.44f };
    glm::vec3 beaconTop{ 0.0f, 1.00f, -0.35f };
    glm::vec3 beaconBottom{ 0.0f, -0.62f, 0.20f };
    std::array<glm::vec3, 4> parkPos{};
    int parkCount = 4;

    glm::vec3 flapColor{ 0.88f, 0.36f, 0.11f };
    glm::vec3 surfaceColor{ 0.11f, 0.36f, 0.78f };
    // Optional rudder paint (all zero = use surfaceColor, keeps legacy airframes unchanged).
    glm::vec3 rudderColor{ 0.0f };
    // Optional elevator paint (all zero = use surfaceColor).
    glm::vec3 elevatorColor{ 0.0f };
    float lightScale = 1.0f;

    // Rotating turbofan fans (spinner + blades) drawn inside the nacelles when fanCount > 0.
    int fanCount = 0;
    std::array<glm::vec3, 2> fanPos{}; // fan disc centre in the inlet plane
    float fanRadius = 0.28f;
    float fanHubRadius = 0.085f;
    float fanSpinSpeed = 46.0f; // rad/s at full spool

    // Single nose-mounted tractor propeller (piston aircraft): two twisted blades and a
    // spinner drawn as one rotating mesh at propPos, spun about the Z axis.
    int propCount = 0;
    glm::vec3 propPos{ 0.0f };
    float propRadius = 0.95f;
    float propBladeWidth = 0.115f;
    float propSpinSpeed = 62.0f; // rad/s at full piston power
};

// Data-driven aircraft description. FlightModel reads these values every frame,
// so two aircraft with different specs really fly differently.
struct AircraftSpec {
    std::string id = "default";
    std::string displayName = "Existing Aircraft";
    std::string manufacturer = "IN HOUSE";
    AircraftCategory category = AircraftCategory::BusinessJet;
    std::string categoryLabel = "BUSINESS JET";
    std::string modelPath = "models/aircraft.obj";
    std::string description;

    // --- Performance (SI units) ---
    float maxSpeedMps = 240.0f;
    float cruiseSpeedMps = 200.0f;
    float stallSpeedMps = 0.0f;       // 0 disables the stall model
    float maxAltitudeM = 1600.0f;
    float spawnSpeedMps = 95.0f;
    float thrustAccelMps2 = 28.0f;    // airborne acceleration at 0% thrust
    float coastDecelMps2 = 24.0f;     // airborne deceleration at idle
    float groundAccelMps2 = 52.0f;    // ground roll acceleration at full power
    float pitchRateDegPerSec = 58.0f;
    float rollRateDegPerSec = 115.0f;
    float yawRateDegPerSec = 46.0f;
    float angularBlend = 9.0f;
    float verticalSpeedMps = 72.0f;
    float throttleRatePerSec = 0.68f;
    float engineSpoolRate = 2.8f;

    // --- Mass, fuel and engines ---
    float massKg = 7600.0f;
    float maxFuelKg = 2400.0f;
    float fuelFlowScale = 1.0f;
    int engineCount = 2;
    EngineKind engineKind = EngineKind::Turbofan;
    float engineSoundPitchScale = 1.0f;
    EngineSoundProfile engineSoundProfile = EngineSoundProfile::BizjetTurbofan;

    // --- Systems that differ per aircraft ---
    bool retractableGear = true;
    bool flaps = true;
    bool autopilot = true;
    bool autothrottle = true;
    bool ils = true;
    bool gpws = true;
    bool cockpitInterior = true;
    CockpitStyle cockpitStyle = CockpitStyle::BusinessJet;

    // --- Geometry / collision dimensions (aircraft local space) ---
    glm::vec3 cockpitEyeLocal{ 0.0f, 1.00f, -2.55f };
    float boundingRadiusOverride = 0.0f;  // <= 0 keeps the mesh-derived radius
    std::array<glm::vec3, 3> gearContactLocal{
        glm::vec3(0.0f, -1.12f, -4.15f),
        glm::vec3(-1.85f, -1.12f, 0.95f),
        glm::vec3(1.85f, -1.12f, 0.95f)
    };
    float gearRetractedY = -0.61f;
    // Cockpit well cutout: exterior hull triangles inside this box are hidden in
    // cockpit view so the pilot can see out of the flight deck windows.
    float cockpitCutoutFrontZ = -3.95f;
    float cockpitCutoutRearZ = -1.35f;
    float cockpitCutoutHalfWidth = 0.78f;
    float cockpitCutoutMinY = 0.14f;
    // When true, the exterior cockpit glazing (CanopyGlass / CockpitFrame) is left out of
    // the cockpit-view hull so the pilot looks out through the interior frames and glass
    // effect layer instead of opaque painted window patches (set for the 737-800).
    bool hideCanopyGlassInCockpitView = false;
    // 7-point airframe probe extents used by collision detection.
    float probeNoseForwardM = 6.75f;
    float probeTailAftM = 6.50f;
    float probeTailTopM = 2.55f;
    float probeWingHalfSpanM = 6.75f;
    float probeWingHeightM = 0.25f;
    float bellyClearanceM = 0.94f;

    float lengthM = 13.5f;
    float wingspanM = 13.7f;
    float heightM = 4.2f;

    // Attached (procedural) parts: control surfaces, gear legs and exterior lights.
    AircraftPartLayout parts{};
};

struct AircraftEntry {
    AircraftSpec spec;
    bool modelAvailable = false;
};

// Fixed catalog of airframes. A model is only reported available when its OBJ
// file really exists on disk with usable geometry; the selection menu never
// invents an aircraft.
class AircraftCatalog {
public:
    static const std::vector<AircraftEntry>& entries();
    static void refreshModelAvailability();
    static void markModelUnavailable(const std::string& id);
    static const AircraftEntry* find(const std::string& id);
    static const AircraftEntry& defaultEntry();
    static int indexOf(const std::string& id);
    static std::string resolveModelPath(const std::string& relativePath);
};
