#include "AircraftSpec.h"
#include "AssetPath.h"

#include <filesystem>
#include <fstream>
#include <string>

namespace {

AircraftHingedPartDef hinged(const glm::vec3& pos, float halfSpan, float chord, float thickness,
                             float dihedralDeg, float sweepDeg, bool enabled = true) {
    AircraftHingedPartDef d;
    d.enabled = enabled;
    d.pos = pos;
    d.halfSpan = halfSpan;
    d.chord = chord;
    d.thickness = thickness;
    d.dihedralDeg = dihedralDeg;
    d.sweepDeg = sweepDeg;
    return d;
}

AircraftPartLayout defaultBusinessJetLayout() {
    AircraftPartLayout L;
    L.flaps[0] = hinged({ -2.825f, -0.01f, 1.88f }, 1.075f, 0.48f, 0.048f, -3.5f, +4.5f);
    L.flaps[1] = hinged({ +2.825f, -0.01f, 1.88f }, 1.075f, 0.48f, 0.048f, +3.5f, -4.5f);
    L.ailerons[0] = hinged({ -5.075f, 0.13f, 2.08f }, 1.025f, 0.36f, 0.036f, -3.3f, +5.0f);
    L.ailerons[1] = hinged({ +5.075f, 0.13f, 2.08f }, 1.025f, 0.36f, 0.036f, +3.3f, -5.0f);
    L.elevators[0] = hinged({ -1.29f, 2.64f, 6.46f }, 1.05f, 0.36f, 0.032f, -1.5f, +5.5f);
    L.elevators[1] = hinged({ +1.29f, 2.64f, 6.46f }, 1.05f, 0.36f, 0.032f, +1.5f, -5.5f);
    L.rudder = hinged({ 0.0f, 1.12f, 5.75f }, 0.0f, 0.44f, 0.038f, 0.0f, 16.0f);
    L.flapTracks = { glm::vec3(-3.45f, -0.045f, 1.80f), glm::vec3(-2.18f, -0.025f, 1.80f),
                     glm::vec3(+2.18f, -0.025f, 1.80f), glm::vec3(+3.45f, -0.045f, 1.80f) };
    L.flapTrackCount = 4;

    AircraftGearLegDef nose;
    nose.anchor = { 0.0f, -0.20f, -4.15f };
    nose.strutLen = 0.75f; nose.tireRadius = 0.17f; nose.tireWidthScale = 0.14f; nose.strutThickScale = 1.05f;
    nose.retractAxis = 0; nose.retractAngleDeg = -88.0f; nose.nose = true; nose.hasDoor = true;
    AircraftGearLegDef left;
    left.anchor = { -1.85f, -0.10f, 0.95f };
    left.strutLen = 0.80f; left.tireRadius = 0.22f; left.tireWidthScale = 0.19f; left.strutThickScale = 1.25f;
    left.retractAxis = 1; left.retractAngleDeg = +85.0f; left.nose = false; left.hasDoor = true;
    AircraftGearLegDef right = left;
    right.anchor = { +1.85f, -0.10f, 0.95f };
    right.retractAngleDeg = -85.0f;
    L.gear = { nose, left, right };
    L.parkPos = { glm::vec3(-3.00f, -0.058f, -0.50f), glm::vec3(+3.00f, -0.058f, -0.50f),
                  glm::vec3(-4.80f, 0.068f, 0.19f), glm::vec3(+4.80f, 0.068f, 0.19f) };
    L.parkCount = 4;
    // Polished navy livery matching models/aircraft.obj (flaps light grey, navy surfaces).
    L.flapColor = { 0.87f, 0.89f, 0.92f };
    L.surfaceColor = { 0.045f, 0.115f, 0.320f };
    // Winglet tip lights, tail lights and crown / belly beacons matching the lens fixtures.
    L.navL = { -6.905f, 1.062f, 1.870f };
    L.navR = { +6.905f, 1.062f, 1.870f };
    L.strobeL = { -6.905f, 1.056f, 2.035f };
    L.strobeR = { +6.905f, 1.056f, 2.035f };
    L.navTail = { 0.0f, 2.716f, 6.655f };
    L.strobeTail = { 0.0f, 2.716f, 6.705f };
    L.beaconTop = { 0.0f, 0.735f, 0.10f };
    L.beaconBottom = { 0.0f, -0.710f, 0.30f };
    // Two rear-fuselage turbofans with spinning fans inside the inlets.
    L.fanCount = 2;
    L.fanPos[0] = { -1.30f, 0.36f, 2.22f };
    L.fanPos[1] = { +1.30f, 0.36f, 2.22f };
    L.fanRadius = 0.286f;
    L.fanHubRadius = 0.085f;
    L.fanSpinSpeed = 46.0f;
    return L;
}

AircraftSpec makeBusinessJet() {
    AircraftSpec s;
    s.id = "bizjet";
    s.displayName = "Twinjet Business Aircraft";
    s.manufacturer = "IN HOUSE";
    s.category = AircraftCategory::BusinessJet;
    s.categoryLabel = "BUSINESS JET";
    s.modelPath = "models/aircraft.obj";
    s.description =
        "The default twin-engine business jet of this simulator. A T-tail airframe in the "
        "white-and-navy TWINJET livery (N350TJ) with sea-point winglets, two rear-fuselage "
        "turbofans on swept pylons, five framed cockpit panes, rounded cabin windows, "
        "retractable tricycle gear and a fully modelled glass cockpit. Balanced handling "
        "makes it the reference aircraft for the valley and HAAB circuits.";
    s.maxSpeedMps = 240.0f;
    s.cruiseSpeedMps = 200.0f;
    s.stallSpeedMps = 42.0f;
    s.maxAltitudeM = 15500.0f;
    s.spawnSpeedMps = 95.0f;
    s.thrustAccelMps2 = 28.0f;
    s.coastDecelMps2 = 24.0f;
    s.groundAccelMps2 = 52.0f;
    s.pitchRateDegPerSec = 22.0f;
    s.rollRateDegPerSec = 115.0f;
    s.yawRateDegPerSec = 46.0f;
    s.angularBlend = 9.0f;
    s.verticalSpeedMps = 72.0f;
    s.throttleRatePerSec = 0.68f;
    s.engineSpoolRate = 2.8f;
    s.massKg = 7600.0f;
    s.maxFuelKg = 2400.0f;
    s.fuelFlowScale = 1.0f;
    s.engineCount = 2;
    s.engineKind = EngineKind::Turbofan;
    s.engineSoundPitchScale = 1.0f;
    s.engineSoundProfile = EngineSoundProfile::BizjetTurbofan;
    s.retractableGear = true;
    s.flaps = true;
    s.autopilot = true;
    s.autothrottle = true;
    s.ils = true;
    s.gpws = true;
    s.cockpitInterior = true;
    s.cockpitStyle = CockpitStyle::BusinessJet;
    s.cockpitEyeLocal = glm::vec3(-0.37f, 0.86f, -2.55f);
    s.gearContactLocal = {
        glm::vec3(0.0f, -1.12f, -4.15f),
        glm::vec3(-1.85f, -1.12f, 0.95f),
        glm::vec3(1.85f, -1.12f, 0.95f)
    };
    s.gearRetractedY = -0.61f;
    s.probeNoseForwardM = 6.85f;
    s.probeTailAftM = 6.90f;
    s.probeTailTopM = 2.78f;
    s.probeWingHalfSpanM = 6.94f;
    s.probeWingHeightM = 0.22f;
    s.bellyClearanceM = 0.94f;
    s.lengthM = 13.6f;
    s.wingspanM = 13.9f;
    s.heightM = 3.9f;
    s.parts = defaultBusinessJetLayout();
    return s;
}

AircraftSpec makeBoeing737() {
    AircraftSpec s;
    s.id = "b737";
    s.displayName = "Boeing 737-800";
    s.manufacturer = "BOEING";
    s.category = AircraftCategory::Airliner;
    s.categoryLabel = "NARROWBODY AIRLINER";
    s.modelPath = "models/b737.obj";
    s.description =
        "Short to medium range twin-jet airliner. 39.5 m narrow-body airframe with the "
        "classic 737 nose, six-pane flight deck, low 25-degree swept wings with blended "
        "winglets, two flattened-bottom CFM56-7B turbofans, full passenger cabin, dual-crew "
        "glass flight deck with overhead panel and centre pedestal, retractable gear, "
        "flaps/slats/spoilers, autopilot, autothrottle, ILS and full GPWS.";
    // Reference values (737-800 approximations scaled to the simulator's arcade-clean
    // flight model): MTOW 79,015 kg; fuel 20,894 kg; VMO ~ Mach 0.82 (250 m/s here);
    // cruise ~ Mach 0.785 (232 m/s); stall ~ 110 kt; ceiling 41,000 ft (12,500 m).
    s.maxSpeedMps = 252.0f;
    s.cruiseSpeedMps = 232.0f;
    s.stallSpeedMps = 57.0f;
    s.maxAltitudeM = 12500.0f;
    s.spawnSpeedMps = 128.0f;
    s.thrustAccelMps2 = 14.0f;
    s.coastDecelMps2 = 11.0f;
    s.groundAccelMps2 = 7.5f;
    s.pitchRateDegPerSec = 13.0f;
    s.rollRateDegPerSec = 42.0f;
    s.yawRateDegPerSec = 20.0f;
    s.angularBlend = 3.6f;
    s.verticalSpeedMps = 20.0f;
    s.throttleRatePerSec = 0.55f;
    s.engineSpoolRate = 1.45f;
    s.massKg = 79015.0f;
    s.maxFuelKg = 20894.0f;
    s.fuelFlowScale = 1.15f;
    s.engineCount = 2;
    s.engineKind = EngineKind::Turbofan;
    s.engineSoundPitchScale = 0.72f;
    s.engineSoundProfile = EngineSoundProfile::Airliner737;
    s.retractableGear = true;
    s.flaps = true;
    s.autopilot = true;
    s.autothrottle = true;
    s.ils = true;
    s.gpws = true;
    s.cockpitInterior = true;
    s.cockpitStyle = CockpitStyle::Boeing;
    s.cockpitEyeLocal = glm::vec3(-0.55f, 1.32f, -16.35f);
    s.cockpitCutoutFrontZ = -17.95f;
    s.cockpitCutoutRearZ = -14.95f;
    s.cockpitCutoutHalfWidth = 1.25f;
    s.cockpitCutoutMinY = 0.05f;
    s.hideCanopyGlassInCockpitView = true;
    s.gearContactLocal = {
        glm::vec3(0.0f, -2.55f, -13.0f),
        glm::vec3(-2.90f, -2.55f, 2.30f),
        glm::vec3(2.90f, -2.55f, 2.30f)
    };
    s.gearRetractedY = -1.70f;
    s.boundingRadiusOverride = 20.0f;
    s.probeNoseForwardM = 19.75f;
    s.probeTailAftM = 19.86f;
    s.probeTailTopM = 9.65f;
    s.probeWingHalfSpanM = 17.60f;
    s.probeWingHeightM = 0.85f;
    s.bellyClearanceM = 1.96f;
    s.lengthM = 39.5f;
    s.wingspanM = 35.8f;
    s.heightM = 12.2f;

    AircraftPartLayout& L = s.parts;
    L = AircraftPartLayout{};
    // Wing trailing-edge devices: inboard flap, outboard flap and aileron per side.
    // Wing: 25 deg LE sweep, 8.66 deg hinge-line sweep, 6 deg dihedral, hinge root z=1.75.
    L.flaps[0] = hinged({ -4.60f, -0.456f, 2.176f }, 2.40f, 1.85f, 0.100f, -6.0f, +8.66f);
    L.flaps[1] = hinged({ +4.60f, -0.456f, 2.176f }, 2.40f, 1.85f, 0.100f, +6.0f, -8.66f);
    L.flapsOutboardEnabled = true;
    // Wing tip is at x = 17.16 m (34.32 m bare span, 35.8 m with blended winglets).
    // Outboard flaps cover 7.0-12.4 m, ailerons 12.4-16.4 m; all hinge lines keep
    // the 8.66 deg sweep, 6 deg dihedral of the generator's wing.
    L.flapsOutboard[0] = hinged({ -9.70f, 0.080f, 2.953f }, 2.70f, 1.50f, 0.080f, -6.0f, +8.66f);
    L.flapsOutboard[1] = hinged({ +9.70f, 0.080f, 2.953f }, 2.70f, 1.50f, 0.080f, +6.0f, -8.66f);
    L.ailerons[0] = hinged({ -14.40f, 0.574f, 3.668f }, 2.00f, 0.82f, 0.060f, -6.0f, +8.66f);
    L.ailerons[1] = hinged({ +14.40f, 0.574f, 3.668f }, 2.00f, 0.82f, 0.060f, -6.0f, -8.66f);
    // Leading-edge slats: inboard and outboard segments per wing.
    L.slatsEnabled = true;
    L.slats[0] = hinged({ -5.20f, -0.393f, -2.665f }, 3.00f, 0.58f, 0.070f, -6.0f, +25.0f);
    L.slats[1] = hinged({ +5.20f, -0.393f, -2.665f }, 3.00f, 0.58f, 0.070f, +6.0f, -25.0f);
    L.slats[2] = hinged({ -12.40f, 0.364f, 0.693f }, 4.00f, 0.50f, 0.052f, -6.0f, +25.0f);
    L.slats[3] = hinged({ +12.40f, 0.364f, 0.693f }, 4.00f, 0.50f, 0.052f, +6.0f, -25.0f);
    // Spoiler / speed brake panels on the upper wing ahead of the flap hinge line.
    L.spoilerCount = 4;
    // Spoiler hinges sit just under the upper wing skin so they are flush when stowed
    // and rise cleanly above the wing when deflected.
    L.spoilers[0] = hinged({ -4.60f, -0.415f, 1.256f }, 1.35f, 0.90f, 0.030f, -6.0f, +8.66f);
    L.spoilers[1] = hinged({ -8.50f, -0.013f, 1.990f }, 1.85f, 0.78f, 0.026f, -6.0f, +8.66f);
    L.spoilers[2] = hinged({ +4.60f, -0.415f, 1.256f }, 1.35f, 0.90f, 0.030f, +6.0f, -8.66f);
    L.spoilers[3] = hinged({ +8.50f, -0.013f, 1.990f }, 1.85f, 0.78f, 0.026f, +6.0f, -8.66f);
    L.elevators[0] = hinged({ -4.20f, 2.558f, 18.320f }, 3.20f, 0.85f, 0.060f, -6.5f, +8.7f);
    L.elevators[1] = hinged({ +4.20f, 2.558f, 18.320f }, 3.20f, 0.85f, 0.060f, +6.5f, -8.7f);
    L.rudder = hinged({ 0.0f, 2.00f, 17.00f }, 0.0f, 1.15f, 0.085f, 0.0f, 18.5f);
    L.rudder.height = 7.60f;
    // Flap-track canoe fairings are part of the static 737 exterior model (8 canoes).
    L.flapTracks = { glm::vec3(-3.35f, -0.60f, 1.90f), glm::vec3(-5.80f, -0.44f, 2.22f),
                     glm::vec3(+7.65f, -0.25f, 2.55f), glm::vec3(+10.20f, 0.08f, 2.85f) };
    L.flapTrackCount = 0;
    L.detailedGear = true;
    L.detailedSurfaces = true;

    AircraftGearLegDef nose;
    nose.anchor = { 0.0f, -1.15f, -13.0f };
    nose.strutLen = 1.08f; nose.tireRadius = 0.32f; nose.tireWidthScale = 0.34f; nose.strutThickScale = 1.70f;
    nose.retractAxis = 0; nose.retractAngleDeg = -88.0f; nose.nose = true; nose.hasDoor = true;
    AircraftGearLegDef left;
    left.anchor = { -2.90f, -1.10f, 2.30f };
    left.strutLen = 0.90f; left.tireRadius = 0.55f; left.tireWidthScale = 0.40f; left.strutThickScale = 2.00f;
    left.retractAxis = 1; left.retractAngleDeg = +86.0f; left.nose = false; left.hasDoor = true;
    AircraftGearLegDef right = left;
    right.anchor = { +2.90f, -1.10f, 2.30f };
    right.retractAngleDeg = -86.0f;
    L.gear = { nose, left, right };
    L.noseDoorHalf = { 0.24f, 0.025f, 0.38f };
    L.mainDoorHalf = { 0.46f, 0.030f, 0.42f };
    // Wing-root landing lights recessed in the wing leading edge, nose-gear taxi light
    L.landingPosL = { -2.62f, -0.86f, -3.96f };
    L.landingPosR = { +2.62f, -0.86f, -3.96f };
    L.landingDir = { 0.0f, -0.10f, -0.995f };
    L.taxiPos = { 0.0f, -1.92f, -13.12f };
    // Winglet navigation lights, wingtip and tail strobes, fuselage beacons
    L.navL = { -17.37f, 1.42f, 3.57f };
    L.navR = { +17.37f, 1.42f, 3.57f };
    L.navTail = { 0.0f, 9.72f, 19.62f };
    L.strobeL = { -17.22f, 0.90f, 3.99f };
    L.strobeR = { +17.22f, 0.90f, 3.99f };
    L.strobeTail = { 0.0f, 9.74f, 19.66f };
    L.beaconTop = { 0.0f, 2.10f, -5.0f };
    L.beaconBottom = { 0.0f, -1.99f, -4.6f };
    // Stand / logo lights sit on the outer winglet faces and the fin trailing edge
    L.parkPos = { glm::vec3(-17.80f, 3.16f, 4.35f), glm::vec3(+17.80f, 3.16f, 4.35f),
                  glm::vec3(0.0f, 9.58f, 19.58f), glm::vec3(0.0f, 0.0f, 0.0f) };
    L.parkCount = 3;
    // Ethiopian white livery: white/lght-grey control surfaces and rudder match
    // the white fin and wings in models/b737.obj.
    L.flapColor = { 0.86f, 0.88f, 0.91f };
    L.surfaceColor = { 0.86f, 0.88f, 0.91f };
    L.elevatorColor = { 0.84f, 0.86f, 0.89f };
    L.rudderColor = { 0.90f, 0.91f, 0.93f };
    L.lightScale = 1.25f;
    // Two CFM56-7B fans inside the flattened nacelles
    L.fanCount = 2;
    L.fanPos[0] = { -5.70f, -1.36f, -2.42f };
    L.fanPos[1] = { +5.70f, -1.36f, -2.42f };
    L.fanRadius = 0.69f;
    L.fanHubRadius = 0.22f;
    L.fanSpinSpeed = 38.0f;
    return s;
}

AircraftSpec makeAirbusA320() {
    AircraftSpec s;
    s.id = "a320";
    s.displayName = "Airbus A320neo";
    s.manufacturer = "AIRBUS";
    s.category = AircraftCategory::Airliner;
    s.categoryLabel = "NARROWBODY AIRLINER";
    s.modelPath = "models/a320.obj";
    s.description =
        "Fly-by-wire narrowbody airliner with LEAP-1A high-bypass turbofans and tall "
        "sharklet wingtips. Slightly lighter and more responsive than the 737, with "
        "Airbus-style side-stick flight deck, PFD/ND and ECAM displays. Full airliner "
        "systems: autopilot, autothrottle, ILS, flaps and retractable gear.";
    s.maxSpeedMps = 248.0f;
    s.cruiseSpeedMps = 228.0f;
    s.stallSpeedMps = 55.0f;
    s.maxAltitudeM = 12000.0f;
    s.spawnSpeedMps = 118.0f;
    s.thrustAccelMps2 = 18.5f;
    s.coastDecelMps2 = 15.5f;
    s.groundAccelMps2 = 36.0f;
    s.pitchRateDegPerSec = 17.0f;
    s.rollRateDegPerSec = 57.0f;
    s.yawRateDegPerSec = 29.0f;
    s.angularBlend = 5.0f;
    s.verticalSpeedMps = 41.0f;
    s.throttleRatePerSec = 0.50f;
    s.engineSpoolRate = 2.0f;
    s.massKg = 70000.0f;
    s.maxFuelKg = 18729.0f;
    s.fuelFlowScale = 1.9f;
    s.engineCount = 2;
    s.engineKind = EngineKind::Turbofan;
    s.engineSoundPitchScale = 0.76f;
    s.engineSoundProfile = EngineSoundProfile::AirlinerA320;
    s.retractableGear = true;
    s.flaps = true;
    s.autopilot = true;
    s.autothrottle = true;
    s.ils = true;
    s.gpws = true;
    s.cockpitInterior = true;
    s.cockpitStyle = CockpitStyle::Airbus;
    s.cockpitEyeLocal = glm::vec3(-0.55f, 1.35f, -15.90f);
    s.cockpitCutoutFrontZ = -17.45f;
    s.cockpitCutoutRearZ = -14.55f;
    s.cockpitCutoutHalfWidth = 2.60f; // full fuselage width: no exterior skin panels hang inside the flight deck
    s.cockpitCutoutMinY = 0.05f;
    s.hideCanopyGlassInCockpitView = true;
    s.gearContactLocal = {
        glm::vec3(0.0f, -2.60f, -12.5f),
        glm::vec3(-3.80f, -2.60f, 2.30f),
        glm::vec3(3.80f, -2.60f, 2.30f)
    };
    s.gearRetractedY = -1.75f;
    s.boundingRadiusOverride = 20.0f;
    s.probeNoseForwardM = 18.80f;
    s.probeTailAftM = 19.10f;
    s.probeTailTopM = 9.15f;
    s.probeWingHalfSpanM = 17.90f;
    s.probeWingHeightM = 0.60f;
    s.bellyClearanceM = 1.98f;
    s.lengthM = 37.6f;
    s.wingspanM = 35.8f;
    s.heightM = 11.8f;

    AircraftPartLayout& L = s.parts;
    L = AircraftPartLayout{};
    // Wing reference (matches tools/generate_a320_model.js): root x=1.9, tip x=17.05
    // (34.10 m bare wing), sharklet tips x=17.90 (35.80 m span), 25 deg leading-edge
    // sweep, 10.96 deg hinge-line sweep, 5.75 deg dihedral, root y=-0.98, tip y=+0.545.
    // Hinge line: zTE=1.95+0.19369*(x-1.9); leading edge: zLE=-3.35+0.46631*(x-1.9).
    // Trailing-edge devices: inboard flap, outboard flap and aileron per side.
    L.flaps[0] = hinged({ -5.40f, -0.628f, 2.628f }, 1.50f, 1.75f, 0.085f, -5.75f, +10.96f);
    L.flaps[1] = hinged({ +5.40f, -0.628f, 2.628f }, 1.50f, 1.75f, 0.085f, +5.75f, -10.96f);
    L.flapsOutboardEnabled = true;
    L.flapsOutboard[0] = hinged({ -10.00f, -0.165f, 3.519f }, 1.80f, 1.50f, 0.075f, -5.75f, +10.96f);
    L.flapsOutboard[1] = hinged({ +10.00f, -0.165f, 3.519f }, 1.80f, 1.50f, 0.075f, +5.75f, -10.96f);
    L.ailerons[0] = hinged({ -14.30f, 0.268f, 4.352f }, 2.00f, 0.86f, 0.055f, -5.75f, +10.96f);
    L.ailerons[1] = hinged({ +14.30f, 0.268f, 4.352f }, 2.00f, 0.86f, 0.055f, +5.75f, -10.96f);
    // Leading-edge slats: inboard and outboard segments per wing (droop when extended).
    L.slatsEnabled = true;
    L.slats[0] = hinged({ -5.40f, -0.628f, -1.718f }, 2.00f, 0.58f, 0.062f, -5.75f, +25.0f);
    L.slats[1] = hinged({ +5.40f, -0.628f, -1.718f }, 2.00f, 0.58f, 0.062f, +5.75f, -25.0f);
    L.slats[2] = hinged({ -11.80f, 0.016f, 1.266f }, 3.70f, 0.50f, 0.050f, -5.75f, +25.0f);
    L.slats[3] = hinged({ +11.80f, 0.016f, 1.266f }, 3.70f, 0.50f, 0.050f, +5.75f, -25.0f);
    // Five spoiler / speed-brake panels per wing: four animated (inboard + outboard
    // on each side, sitting flush in the upper skin ahead of the flap hinge line).
    L.spoilerCount = 4;
    L.spoilers[0] = hinged({ -3.90f, -0.694f, 1.387f }, 1.00f, 0.82f, 0.028f, -5.75f, +10.96f);
    L.spoilers[1] = hinged({ -6.90f, -0.388f, 1.969f }, 1.70f, 0.80f, 0.026f, -5.75f, +10.96f);
    L.spoilers[2] = hinged({ +3.90f, -0.694f, 1.387f }, 1.00f, 0.82f, 0.028f, +5.75f, -10.96f);
    L.spoilers[3] = hinged({ +6.90f, -0.388f, 1.969f }, 1.70f, 0.80f, 0.026f, +5.75f, -10.96f);
    // Horizontal stabiliser: root x=0.5 y=0.95 -> tip x=6.225 y=1.738 (7.84 deg dihedral,
    // 12.45 m span), LE 14.60 -> 17.35, hinge 17.35 -> 18.50 (11.92 deg sweep).
    L.elevators[0] = hinged({ -4.35f, 1.480f, 18.123f }, 1.75f, 0.86f, 0.050f, -7.84f, +11.92f);
    L.elevators[1] = hinged({ +4.35f, 1.480f, 18.123f }, 1.75f, 0.86f, 0.050f, +7.84f, -11.92f);
    // Vertical fin: root LE 11.40, TE 16.55 at y=2.0 -> LE 17.45, TE 18.88 at y=9.15;
    // the rudder hinge line runs 15.45 (root) -> 18.15 (top) at 20.70 deg sweep.
    L.rudder = hinged({ 0.0f, 2.00f, 15.45f }, 0.0f, 1.10f, 0.080f, 0.0f, 20.70f);
    L.rudder.height = 7.15f;
    // Four flap-track canoe fairings per wing are static geometry in the OBJ.
    L.flapTrackCount = 0;
    L.detailedGear = true;
    L.detailedSurfaces = true;

    AircraftGearLegDef nose;
    nose.anchor = { 0.0f, -1.25f, -12.5f };
    nose.strutLen = 1.03f; nose.tireRadius = 0.32f; nose.tireWidthScale = 0.30f; nose.strutThickScale = 1.70f;
    nose.retractAxis = 0; nose.retractAngleDeg = -88.0f; nose.nose = true; nose.hasDoor = true;
    AircraftGearLegDef left;
    left.anchor = { -3.80f, -1.18f, 2.30f };
    left.strutLen = 0.86f; left.tireRadius = 0.56f; left.tireWidthScale = 0.36f; left.strutThickScale = 2.00f;
    left.retractAxis = 1; left.retractAngleDeg = +86.0f; left.nose = false; left.hasDoor = true;
    AircraftGearLegDef right = left;
    right.anchor = { +3.80f, -1.18f, 2.30f };
    right.retractAngleDeg = -86.0f;
    L.gear = { nose, left, right };
    L.noseDoorHalf = { 0.22f, 0.025f, 0.34f };
    L.mainDoorHalf = { 0.48f, 0.030f, 0.42f };
    // Wing-root landing lights recessed in the leading-edge fairing pods,
    // taxi light on the nose-gear strut.
    L.landingPosL = { -3.55f, -0.875f, -2.79f };
    L.landingPosR = { +3.55f, -0.875f, -2.79f };
    L.landingDir = { 0.0f, -0.12f, -0.993f };
    L.taxiPos = { 0.0f, -1.90f, -12.75f };
    // Sharklet navigation lights on the outer faces, wingtip and tail strobes,
    // fuselage beacons on the crown and belly.
    L.navL = { -17.62f, 2.10f, 5.16f };
    L.navR = { +17.62f, 2.10f, 5.16f };
    L.navTail = { 0.0f, 9.16f, 18.95f };
    L.strobeL = { -17.12f, 0.60f, 4.92f };
    L.strobeR = { +17.12f, 0.60f, 4.92f };
    L.strobeTail = { 0.0f, 9.18f, 18.90f };
    L.beaconTop = { 0.0f, 2.088f, -5.5f };
    L.beaconBottom = { 0.0f, -2.03f, -5.0f };
    // Stand / logo lights on the sharklet faces and the fin trailing edge
    L.parkPos = { glm::vec3(-17.60f, 2.14f, 5.16f), glm::vec3(+17.60f, 2.14f, 5.16f),
                  glm::vec3(0.0f, 8.90f, 18.84f), glm::vec3(0.0f, 0.0f, 0.0f) };
    L.parkCount = 3;
    L.flapColor = { 0.74f, 0.77f, 0.81f };
    L.surfaceColor = { 0.72f, 0.75f, 0.80f };
    L.rudderColor = { 0.035f, 0.075f, 0.270f }; // deep blue fin paint (matches SkinNavy)
    L.lightScale = 1.15f;
    // Two CFM LEAP-1A fans inside the round nacelles
    L.fanCount = 2;
    L.fanPos[0] = { -5.75f, -1.14f, -2.30f };
    L.fanPos[1] = { +5.75f, -1.14f, -2.30f };
    L.fanRadius = 1.00f;
    L.fanHubRadius = 0.26f;
    L.fanSpinSpeed = 38.0f;
    return s;
}

AircraftSpec makeCessna172() {
    AircraftSpec s;
    s.id = "c172";
    s.displayName = "Cessna 172 Skyhawk";
    s.manufacturer = "CESSNA";
    s.category = AircraftCategory::GeneralAviation;
    s.categoryLabel = "TRAINER / LIGHT AIRCRAFT";
    s.modelPath = "models/cessna172.obj";
    s.description =
        "Classic high-wing piston trainer. Slow, light and very responsive at low speed, "
        "with fixed gear and no autopilot or ILS. A short field aircraft for learning "
        "the valley and the pattern.";
    s.maxSpeedMps = 66.0f;
    s.cruiseSpeedMps = 59.0f;
    s.stallSpeedMps = 24.0f;
    s.maxAltitudeM = 4100.0f;
    s.spawnSpeedMps = 48.0f;
    s.thrustAccelMps2 = 7.0f;
    s.coastDecelMps2 = 9.0f;
    s.groundAccelMps2 = 12.0f;
    s.pitchRateDegPerSec = 30.0f;
    s.rollRateDegPerSec = 95.0f;
    s.yawRateDegPerSec = 42.0f;
    s.angularBlend = 11.0f;
    s.verticalSpeedMps = 19.0f;
    s.throttleRatePerSec = 0.90f;
    s.engineSpoolRate = 4.2f;
    s.massKg = 1111.0f;
    s.maxFuelKg = 212.0f;
    s.fuelFlowScale = 0.085f;
    s.engineCount = 1;
    s.engineKind = EngineKind::PistonProp;
    s.engineSoundPitchScale = 2.35f;
    s.engineSoundProfile = EngineSoundProfile::PistonProp;
    s.retractableGear = false;
    s.flaps = true;
    s.autopilot = false;
    s.autothrottle = false;
    s.ils = false;
    s.gpws = true;
    s.cockpitInterior = true;
    s.cockpitStyle = CockpitStyle::Cessna;
    s.cockpitEyeLocal = glm::vec3(-0.33f, 0.86f, -1.05f); // left (pilot) seat of the high-wing cabin
    s.cockpitCutoutFrontZ = -2.45f;
    s.cockpitCutoutRearZ = 1.00f;
    s.cockpitCutoutHalfWidth = 0.85f;
    s.cockpitCutoutMinY = 0.05f;
    s.hideCanopyGlassInCockpitView = true;
    s.gearContactLocal = {
        glm::vec3(0.0f, -1.32f, -2.60f),
        glm::vec3(-1.26f, -1.32f, 0.40f),
        glm::vec3(1.26f, -1.32f, 0.40f)
    };
    s.gearRetractedY = -1.32f;
    s.boundingRadiusOverride = 3.2f;
    s.probeNoseForwardM = 4.30f;
    s.probeTailAftM = 4.30f;
    s.probeTailTopM = 2.10f;
    s.probeWingHalfSpanM = 5.55f;
    s.probeWingHeightM = 0.95f;
    s.bellyClearanceM = 0.75f;
    s.lengthM = 8.3f;
    s.wingspanM = 11.0f;
    s.heightM = 2.7f;

    AircraftPartLayout& L = s.parts;
    L = AircraftPartLayout{};
    // Wing trailing-edge hinge line: z = -0.620 + 0.02909 |x| (dihedral 1.32 deg).
    // Horizontal stabilizer / elevator hinge line: straight at z = 4.00.
    L.flaps[0] = hinged({ -2.20f, 0.9028f, -0.556f }, 1.32f, 0.34f, 0.042f, -1.32f, +1.67f);
    L.flaps[1] = hinged({ +2.20f, 0.9028f, -0.556f }, 1.32f, 0.34f, 0.042f, +1.32f, -1.67f);
    L.ailerons[0] = hinged({ -4.42f, 0.9541f, -0.4915f }, 0.84f, 0.32f, 0.036f, -1.32f, +1.67f);
    L.ailerons[1] = hinged({ +4.42f, 0.9541f, -0.4915f }, 0.84f, 0.32f, 0.036f, +1.32f, -1.67f);
    L.elevators[0] = hinged({ -0.86f, 0.640f, 4.000f }, 0.82f, 0.30f, 0.026f, 0.0f, 0.0f);
    L.elevators[1] = hinged({ +0.86f, 0.640f, 4.000f }, 0.82f, 0.30f, 0.026f, 0.0f, 0.0f);
    L.rudder = hinged({ 0.0f, 0.55f, 3.82f }, 0.0f, 0.35f, 0.045f, 0.0f, 9.5f);
    L.rudder.height = 1.55f;
    L.flapTrackCount = 0;
    L.detailedGear = true;      // nose-wheel steering + detailed hubs, one wheel per leg
    L.singleWheelGear = true;
    L.detailedSurfaces = true;  // airfoil-section flaps, ailerons, elevators and rudder

    AircraftGearLegDef nose;
    nose.anchor = { 0.0f, -0.50f, -2.60f };
    nose.strutLen = 0.60f; nose.tireRadius = 0.22f; nose.tireWidthScale = 0.14f; nose.strutThickScale = 1.05f;
    nose.retractAxis = 0; nose.retractAngleDeg = 0.0f; nose.nose = true; nose.hasDoor = false;
    // Main gear: canted spring-steel legs start at the lower fuselage sides and
    // reach outboard to the wheels, so the tires stay connected to the airframe.
    AircraftGearLegDef left;
    left.anchor = { -0.58f, -0.42f, 0.40f };
    left.strutLen = 0.64f; left.tireRadius = 0.26f; left.tireWidthScale = 0.19f; left.strutThickScale = 1.15f;
    left.lateralOffset = 0.68f;
    left.retractAxis = 1; left.retractAngleDeg = 0.0f; left.nose = false; left.hasDoor = false;
    AircraftGearLegDef right = left;
    right.anchor = { +0.58f, -0.42f, 0.40f };
    L.gear = { nose, left, right };
    // Nose-mounted tractor propeller: spinner + two blades at the cowl nose
    L.propCount = 1;
    L.propPos = { 0.0f, 0.06f, -4.44f };
    L.propRadius = 0.95f;
    L.propBladeWidth = 0.115f;
    L.propSpinSpeed = 62.0f;
    L.landingPosL = { -0.128f, 0.205f, -4.385f };
    L.landingPosR = { +0.128f, 0.205f, -4.385f };
    L.landingDir = { 0.0f, -0.12f, -0.993f };
    L.taxiPos = { +0.128f, 0.205f, -4.392f };
    // Wingtip lamp pods, tail cone tip lamp, roof and belly beacons.
    L.navL = { -5.452f, 0.985f, -1.490f };
    L.navR = { +5.452f, 0.985f, -1.490f };
    L.navTail = { 0.0f, 0.700f, 4.268f };
    L.strobeL = { -5.470f, 0.985f, -1.125f };
    L.strobeR = { +5.470f, 0.985f, -1.125f };
    L.strobeTail = { 0.0f, 0.735f, 4.270f };
    L.beaconTop = { 0.0f, 1.005f, 0.86f };
    L.beaconBottom = { 0.0f, -0.63f, 0.30f };
    L.parkPos = { glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f) };
    L.parkCount = 0;
    // White flaps, ailerons and elevators on the white wing and tail; navy rudder on
    // the navy fin.
    L.flapColor = { 0.90f, 0.91f, 0.93f };
    L.surfaceColor = { 0.90f, 0.91f, 0.93f };
    L.elevatorColor = { 0.90f, 0.91f, 0.93f };
    L.rudderColor = { 0.020f, 0.068f, 0.205f };
    L.lightScale = 0.55f;
    return s;
}

AircraftSpec makeF16() {
    AircraftSpec s;
    s.id = "f16";
    s.displayName = "F-16C Fighting Falcon";
    s.manufacturer = "GENERAL DYNAMICS";
    s.category = AircraftCategory::Fighter;
    s.categoryLabel = "MULTIROLE FIGHTER";
    s.modelPath = "models/f16.obj";
    s.description =
        "Single-engine multirole fighter. Very high thrust, roll rate and climb rate, "
        "with a high stall speed and short range. Bubble canopy, single vertical tail, "
        "chin intake, blended leading-edge root extensions, swept cropped-delta wings "
        "with wingtip missiles and a compact fighter cockpit with HUD. "
        "Retractable gear and single-engine handling.";
    s.maxSpeedMps = 400.0f;
    s.cruiseSpeedMps = 250.0f;
    s.stallSpeedMps = 62.0f;
    s.maxAltitudeM = 15240.0f;
    s.spawnSpeedMps = 160.0f;
    s.thrustAccelMps2 = 44.0f;
    s.coastDecelMps2 = 30.0f;
    s.groundAccelMps2 = 70.0f;
    s.pitchRateDegPerSec = 40.0f;
    s.rollRateDegPerSec = 200.0f;
    s.yawRateDegPerSec = 55.0f;
    s.angularBlend = 12.0f;
    s.verticalSpeedMps = 115.0f;
    s.throttleRatePerSec = 0.85f;
    s.engineSpoolRate = 3.4f;
    s.massKg = 12000.0f;
    s.maxFuelKg = 3200.0f;
    s.fuelFlowScale = 0.95f;
    s.engineCount = 1;
    s.engineKind = EngineKind::Turbojet;
    s.engineSoundPitchScale = 1.18f;
    s.engineSoundProfile = EngineSoundProfile::FighterJet;
    s.retractableGear = true;
    s.flaps = true;
    s.autopilot = true;
    s.autothrottle = true;
    s.ils = true;
    s.gpws = true;
    s.cockpitInterior = true;
    s.cockpitStyle = CockpitStyle::Fighter;
    s.cockpitEyeLocal = glm::vec3(0.0f, 1.05f, -4.15f);
    s.cockpitCutoutFrontZ = -5.75f;
    s.cockpitCutoutRearZ = -2.85f;
    s.cockpitCutoutHalfWidth = 0.80f;
    s.cockpitCutoutMinY = 0.05f;
    // Scale landing gear: 2.36 m track, 4.0 m wheelbase; tyre contact plane y = -1.60.
    s.gearContactLocal = {
        glm::vec3(0.0f, -1.60f, -3.65f),
        glm::vec3(-1.18f, -1.60f, 0.35f),
        glm::vec3(1.18f, -1.60f, 0.35f)
    };
    s.gearRetractedY = -0.95f;
    s.boundingRadiusOverride = 5.0f;
    s.probeNoseForwardM = 8.08f;
    s.probeTailAftM = 8.05f;
    s.probeTailTopM = 3.32f;
    s.probeWingHalfSpanM = 4.90f;
    s.probeWingHeightM = -0.03f;
    s.bellyClearanceM = 0.70f;
    s.lengthM = 15.06f;
    s.wingspanM = 9.96f;
    s.heightM = 4.9f;

    AircraftPartLayout& L = s.parts;
    L = AircraftPartLayout{};
    // Models the cropped-delta wing (straight hinge line z = 1.80, total chord to 2.30)
    // and the all-moving stabilator (hinge line z = 6.88, total chord to 7.38).
    L.flaps[0] = hinged({ -1.85f, 0.011f, 1.80f }, 0.72f, 0.50f, 0.045f, +0.84f, 0.0f);
    L.flaps[1] = hinged({ +1.85f, 0.011f, 1.80f }, 0.72f, 0.50f, 0.045f, -0.84f, 0.0f);
    L.ailerons[0] = hinged({ -3.55f, -0.014f, 1.80f }, 0.98f, 0.50f, 0.040f, +0.84f, 0.0f);
    L.ailerons[1] = hinged({ +3.55f, -0.014f, 1.80f }, 0.98f, 0.50f, 0.040f, -0.84f, 0.0f);
    L.elevators[0] = hinged({ -1.60f, 0.050f, 6.88f }, 1.20f, 0.50f, 0.065f, 0.0f, 0.0f);
    L.elevators[1] = hinged({ +1.60f, 0.050f, 6.88f }, 1.20f, 0.50f, 0.065f, 0.0f, 0.0f);
    L.rudder = hinged({ 0.0f, 0.35f, 6.55f }, 0.0f, 0.42f, 0.060f, 0.0f, 19.0f);
    L.rudder.height = 2.90f;
    L.flapTrackCount = 0;
    L.detailedSurfaces = true;

    AircraftGearLegDef nose;
    nose.anchor = { 0.0f, -0.88f, -3.65f };
    nose.strutLen = 0.47f; nose.tireRadius = 0.25f; nose.tireWidthScale = 0.15f; nose.strutThickScale = 1.00f;
    nose.retractAxis = 0; nose.retractAngleDeg = -88.0f; nose.nose = true; nose.hasDoor = true;
    AircraftGearLegDef left;
    left.anchor = { -1.18f, -0.50f, 0.35f };
    left.strutLen = 0.77f; left.tireRadius = 0.33f; left.tireWidthScale = 0.21f; left.strutThickScale = 1.25f;
    left.retractAxis = 1; left.retractAngleDeg = +86.0f; left.nose = false; left.hasDoor = true;
    AircraftGearLegDef right = left;
    right.anchor = { +1.18f, -0.50f, 0.35f };
    right.retractAngleDeg = -86.0f;
    L.gear = { nose, left, right };
    L.noseDoorHalf = { 0.10f, 0.018f, 0.18f };
    L.mainDoorHalf = { 0.13f, 0.018f, 0.22f };
    // Landing and taxi lamps sit on the nose gear leg behind the intake.
    L.landingPosL = { -0.12f, -1.20f, -3.69f };
    L.landingPosR = { +0.12f, -1.20f, -3.69f };
    L.landingDir = { 0.0f, -0.10f, -0.995f };
    L.taxiPos = { 0.0f, -1.36f, -3.78f };
    L.navL = { -4.84f, -0.045f, 1.25f };
    L.navR = { +4.84f, -0.045f, 1.25f };
    L.navTail = { 0.0f, 3.17f, 8.02f };
    L.strobeL = { -4.84f, -0.045f, 2.52f };
    L.strobeR = { +4.84f, -0.045f, 2.52f };
    L.strobeTail = { 0.0f, 3.17f, 8.06f };
    L.beaconTop = { 0.0f, 0.79f, -1.15f };
    L.beaconBottom = { 0.0f, -0.70f, 0.35f };
    L.parkPos = { glm::vec3(-0.50f, 0.20f, -4.85f), glm::vec3(+0.50f, 0.20f, -4.85f),
                  glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, 0.0f) };
    L.parkCount = 2;
    // Two-tone gunship gray upper / neutral gray lower paint.
    L.flapColor = { 0.290f, 0.305f, 0.328f };
    L.surfaceColor = { 0.290f, 0.305f, 0.328f };
    L.elevatorColor = { 0.290f, 0.305f, 0.328f };
    L.rudderColor = { 0.212f, 0.225f, 0.247f };
    L.lightScale = 0.75f;
    return s;
}

std::vector<AircraftEntry>& mutableEntries() {
    static std::vector<AircraftEntry> entries = []() {
        std::vector<AircraftEntry> v;
        v.push_back({ makeBusinessJet(), false });
        v.push_back({ makeBoeing737(), false });
        v.push_back({ makeAirbusA320(), false });
        v.push_back({ makeCessna172(), false });
        v.push_back({ makeF16(), false });
        return v;
    }();
    return entries;
}

// A model counts as available only when the file exists, is readable, and holds
// real geometry (vertex + face records) plus the material library it needs.
bool modelFileUsable(const AircraftSpec& spec) {
    namespace fs = std::filesystem;
    if (spec.modelPath.empty()) return false;
    if (spec.engineCount < 1 || spec.engineCount > 2) return false;
    if (spec.maxSpeedMps < 10.0f || spec.maxFuelKg <= 0.0f) return false;
    if (spec.cockpitInterior && spec.lengthM <= 0.0f) return false;

    std::error_code ec;
    const std::string resolved = AssetPath::resolve(spec.modelPath);
    if (!fs::exists(resolved, ec) || ec || !fs::is_regular_file(resolved, ec) || ec) {
        return false;
    }
    const auto size = fs::file_size(resolved, ec);
    if (ec || size < 512) return false;

    std::ifstream file(resolved);
    if (!file.is_open()) return false;
    int vertices = 0;
    int faces = 0;
    std::string mtllib;
    std::string line;
    int scanned = 0;
    while (std::getline(file, line) && scanned < 200000) {
        ++scanned;
        if (line.size() >= 2 && line[0] == 'v' && line[1] == ' ') ++vertices;
        else if (line.size() >= 2 && line[0] == 'f' && line[1] == ' ') ++faces;
        else if (line.rfind("mtllib ", 0) == 0) mtllib = line.substr(7);
    }
    if (vertices < 32 || faces < 16) return false;
    if (!mtllib.empty()) {
        const fs::path mtlPath = fs::path(resolved).parent_path() / mtllib;
        if (!fs::exists(mtlPath, ec) || ec) return false;
    }
    return true;
}

} // namespace

std::string AircraftCatalog::resolveModelPath(const std::string& relativePath) {
    return AssetPath::resolve(relativePath);
}

const std::vector<AircraftEntry>& AircraftCatalog::entries() {
    // Availability is refreshed at startup and when the menu opens, never per frame.
    return mutableEntries();
}

void AircraftCatalog::refreshModelAvailability() {
    for (AircraftEntry& e : mutableEntries()) {
        e.modelAvailable = modelFileUsable(e.spec);
    }
}

void AircraftCatalog::markModelUnavailable(const std::string& id) {
    for (AircraftEntry& e : mutableEntries()) {
        if (e.spec.id == id) {
            e.modelAvailable = false;
        }
    }
}

const AircraftEntry* AircraftCatalog::find(const std::string& id) {
    refreshModelAvailability();
    for (const AircraftEntry& e : mutableEntries()) {
        if (e.spec.id == id) {
            return &e;
        }
    }
    return nullptr;
}

const AircraftEntry& AircraftCatalog::defaultEntry() {
    refreshModelAvailability();
    return mutableEntries().front();
}

int AircraftCatalog::indexOf(const std::string& id) {
    refreshModelAvailability();
    const auto& all = mutableEntries();
    for (size_t i = 0; i < all.size(); ++i) {
        if (all[i].spec.id == id) {
            return static_cast<int>(i);
        }
    }
    return -1;
}
