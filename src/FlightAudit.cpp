#include "FlightAudit.h"

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <glm/gtc/matrix_transform.hpp>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifdef APIENTRY
#undef APIENTRY
#endif
#include <windows.h>
#include <psapi.h>
#endif

#ifndef GL_GPU_MEMORY_INFO_TOTAL_AVAILABLE_MEMORY_NVX
#define GL_GPU_MEMORY_INFO_TOTAL_AVAILABLE_MEMORY_NVX 0x9048
#endif
#ifndef GL_GPU_MEMORY_INFO_CURRENT_AVAILABLE_VIDMEM_NVX
#define GL_GPU_MEMORY_INFO_CURRENT_AVAILABLE_VIDMEM_NVX 0x9049
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <vector>

namespace {

float angularDiffDeg(float a, float b) {
    return std::abs(std::fmod(a - b + 540.0f, 360.0f) - 180.0f);
}

float signedHeadingErrorDeg(float targetDeg, float currentDeg) {
    return std::fmod(targetDeg - currentDeg + 540.0f, 360.0f) - 180.0f;
}

float bearingDegXZ(double fromX, double fromZ, double toX, double toZ) {
    const double dx = toX - fromX;
    const double dz = toZ - fromZ;
    if (dx * dx + dz * dz < 1e-6) return 0.0f;
    float deg = glm::degrees(std::atan2(static_cast<float>(dx), static_cast<float>(-dz)));
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

void queryProcessMemoryMb(double& outWorkingSetMb, double& outPrivateMb) {
    outWorkingSetMb = 0.0;
    outPrivateMb = 0.0;
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    if (K32GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&pmc), sizeof(pmc))) {
        outWorkingSetMb = static_cast<double>(pmc.WorkingSetSize) / (1024.0 * 1024.0);
        outPrivateMb    = static_cast<double>(pmc.PrivateUsage)   / (1024.0 * 1024.0);
    }
#endif
}

void queryGpuVramMb(double& outTotalMb, double& outUsedMb) {
    outTotalMb = 0.0;
    outUsedMb = 0.0;
    GLint totalKb = 0;
    GLint availKb = 0;
    glGetIntegerv(GL_GPU_MEMORY_INFO_TOTAL_AVAILABLE_MEMORY_NVX, &totalKb);
    const GLenum err1 = glGetError();
    glGetIntegerv(GL_GPU_MEMORY_INFO_CURRENT_AVAILABLE_VIDMEM_NVX, &availKb);
    const GLenum err2 = glGetError();
    if (err1 == GL_NO_ERROR && err2 == GL_NO_ERROR && totalKb > 0 && availKb >= 0 && availKb <= totalKb) {
        outTotalMb = static_cast<double>(totalKb) / 1024.0;
        outUsedMb  = static_cast<double>(totalKb - availKb) / 1024.0;
    }
}

struct AuditLog {
    int passed = 0;
    int failed = 0;

    bool record(const std::string& id, bool ok, const std::string& detail) {
        if (ok) {
            ++passed;
            std::cout << "  [PASS] " << id << " | " << detail << "\n";
        } else {
            ++failed;
            std::cerr << "  [FAIL] " << id << " | " << detail << "\n";
        }
        return ok;
    }
};

} // namespace

namespace FlightAudit {

bool runFullIntegrationAudit(Terrain& terrain, City& city, const std::string& /*screenshotDir*/) {
    AuditLog log;
    std::cout << "\n==================== FLIGHTSIMULATOR INTEGRATION & REALISM AUDIT ====================\n";

    // =========================================================================
    // PART A: Continuous 15-Step Full HAAB Flight Scenario (Single Aircraft State)
    // =========================================================================
    std::cout << "[AUDIT A] Continuous 15-Step Cold-Start to Shutdown Flight Scenario (HAAB)\n";

    terrain.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);

    float apronY = 42.0f;
    const SurfaceType apronSurf = city.classifySurfaceAt(1800.0, -450.0, terrain, apronY);
    const RunwayDescriptor haabRw = city.queryNearestRunway(2000.0, -240.0, terrain);
    const float rwY = haabRw.valid ? haabRw.surfaceY : (terrain.getHeightAt(1800.0, -240.0) + 0.10f);

    Aircraft jet;
    DamageSystem dmg;
    Autopilot ap;
    NavigationSystem nav;
    IlsSystem ils;
    Weather weather;
    Lighting lighting;
    SoundSystem sound;

    weather.initialize();
    sound.initialize(true);
    sound.setMuted(true);
    nav.initializeDefaultRoute(terrain, city);
    ils.setPreset(1); // HAAB RWY 07R

    // Step 1: Cold-and-dark start at HAAB Apron (both engines OFF, gear down, parked)
    jet.resetEnginesAndFuel(false, 0.0f);
    jet.setGearDown(true, true);
    jet.setFlapNotch(0, true, true);
    jet.setSpeed(0.0f, false);
    jet.setOrientation(glm::angleAxis(-glm::radians(180.0f), glm::vec3(0.0f, 1.0f, 0.0f))); // Facing South toward taxiway
    jet.setPosition(glm::dvec3(1800.0, static_cast<double>(apronY) + 1.12, -450.0));
    dmg.markParkedOnGround();
    ap.reset(jet);

    bool step1ZeroSinkOk = true;
    for (int i = 0; i < 40; ++i) {
        const float dt = 0.05f;
        const FlightDamageModifiers mods = dmg.getFlightModifiers();
        jet.update(FlightControlInput{}, dt, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, mods);
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        if (col.verticalSinkRate > 0.25f) step1ZeroSinkOk = false;
        dmg.processFrame(col, jet, true, dt);
        terrain.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), false);
        city.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), terrain, dt, false);
    }
    log.record("A01-ColdStart",
               apronSurf == SurfaceType::AirportApron && step1ZeroSinkOk &&
                   jet.getRunningEngineCount() == 0 && jet.getSpeed() < 0.1f &&
                   dmg.getHealthPercent() >= 99.9f && dmg.isGrounded() &&
                   dmg.getLandingOutcome() == LandingOutcome::None,
               "Apron parked 2.0s: 0% dmg, 0 running engines, 0 phantom sink");

    // Step 2: Independent Left then Right Engine Startup
    const bool leftStarted = jet.commandEngineStart(0);
    sound.triggerEngineStart(0);
    for (int i = 0; i < 45; ++i) {
        jet.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
    }
    const bool singleRunningOk = leftStarted &&
                                 (jet.getEngine(0).state == EngineLifecycleState::Running) &&
                                 (jet.getEngine(1).state == EngineLifecycleState::Off) &&
                                 (jet.getRunningEngineCount() == 1);

    const bool rightStarted = jet.commandEngineStart(1);
    sound.triggerEngineStart(1);
    for (int i = 0; i < 45; ++i) {
        jet.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
    }
    log.record("A02-EngineStart",
               singleRunningOk && rightStarted && jet.getRunningEngineCount() == 2 && dmg.getHealthPercent() >= 99.9f,
               "Left then Right engine spooled to RUN independently while parked safely");

    // Step 3: Ground Taxi from HAAB Apron -> Taxiway Alpha (-339) -> West Entry (-240) -> RWY 07R Threshold
    auto taxiToTarget = [&](double tx, double tz, float targetSpdMps, int maxSteps) {
        for (int i = 0; i < maxSteps; ++i) {
            const glm::dvec3 p = jet.getWorldPosition();
            const double dist = std::hypot(tx - p.x, tz - p.z);
            if (dist < 14.0) return true;

            const float brg = bearingDegXZ(p.x, p.z, tx, tz);
            const float err = signedHeadingErrorDeg(brg, jet.getHeadingDegrees());
            FlightControlInput in;
            // +Q = yaw left (heading decreases), -E = yaw right (heading increases)
            in.yaw = std::clamp(-err * 0.05f, -0.85f, 0.85f);
            const float tgtThr = (jet.getSpeed() < targetSpdMps - 1.5f) ? 0.14f : ((jet.getSpeed() > targetSpdMps + 1.5f) ? 0.02f : 0.07f);
            in.throttle = std::clamp((tgtThr - jet.getThrottle()) * 4.0f, -1.0f, 1.0f);

            jet.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
            dmg.processFrame(col, jet, true, 0.05f);
            terrain.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), false);
            city.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), terrain, 0.05f, false);
        }
        return false;
    };

    bool sawTaxiway = false;
    bool hitWay1 = false, hitWay2 = false, hitWay3 = false;
    // Taxi south onto Taxiway Alpha (1800, -339)
    for (int i = 0; i < 400; ++i) {
        const glm::dvec3 p = jet.getWorldPosition();
        float tmpY = 0.0f;
        if (city.classifySurfaceAt(p.x, p.z, terrain, tmpY) == SurfaceType::AirportTaxiway) sawTaxiway = true;
        if (std::hypot(1800.0 - p.x, -339.0 - p.z) < 15.0) { hitWay1 = true; break; }
        FlightControlInput in;
        const float brg = bearingDegXZ(p.x, p.z, 1800.0, -339.0);
        const float err = signedHeadingErrorDeg(brg, jet.getHeadingDegrees());
        in.yaw = std::clamp(-err * 0.05f, -0.85f, 0.85f);
        const float tgtThr = (jet.getSpeed() < 11.0f) ? 0.14f : 0.065f;
        in.throttle = std::clamp((tgtThr - jet.getThrottle()) * 4.0f, -1.0f, 1.0f);
        jet.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
    }
    hitWay2 = taxiToTarget(1320.0, -339.0, 16.0f, 1200);
    hitWay3 = taxiToTarget(1320.0, -240.0, 12.0f, 450);
    // Align east heading 090 deg on HAAB RWY 07R and slow briefly
    for (int i = 0; i < 120; ++i) {
        const float err = signedHeadingErrorDeg(90.0f, jet.getHeadingDegrees());
        FlightControlInput in;
        in.yaw = std::clamp(-err * 0.06f, -0.85f, 0.85f);
        in.throttle = (jet.getThrottle() > 0.0f) ? -1.0f : 0.0f;
        jet.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
        if (angularDiffDeg(jet.getHeadingDegrees(), 90.0f) < 2.0f && jet.getSpeed() < 6.0f) break;
    }
    float checkRwY = 0.0f;
    const SurfaceType lineUpSurf = city.classifySurfaceAt(jet.getWorldPosition().x, jet.getWorldPosition().z, terrain, checkRwY);
    log.record("A03-GroundTaxi",
               hitWay1 && sawTaxiway && hitWay2 && hitWay3 &&
                   lineUpSurf == SurfaceType::AirportRunway &&
                   dmg.getHealthPercent() >= 99.9f &&
                   dmg.getLandingOutcome() == LandingOutcome::None,
               "Taxied HAAB Apron -> Taxiway Alpha -> RWY 07R lineup with 100% health & clean nosewheel steering");

    // Step 4: Flap 10 deg + Takeoff Roll + Rotation + Liftoff on HAAB RWY 07R
    const bool flapTakeoffOk = jet.setFlapNotch(1, false, false);
    float peakGroundSpd = 0.0f;
    bool liftedOff = false;
    for (int i = 0; i < 320; ++i) {
        const glm::dvec3 p = jet.getWorldPosition();
        FlightControlInput in;
        in.throttle = 1.0f;
        // Hold centerline z = -240 subtly with rudder before airborne
        if (dmg.isGrounded()) {
            const float zCorr = std::clamp(static_cast<float>(-240.0 - p.z) * 0.35f, -8.0f, 8.0f);
            const float err = signedHeadingErrorDeg(90.0f + zCorr, jet.getHeadingDegrees());
            in.yaw = std::clamp(-err * 0.05f, -0.45f, 0.45f);
        }
        if (jet.getSpeed() >= 72.0f && jet.getPitchDegrees() < 11.5f) {
            in.pitch = 0.55f; // Gentle Vr nose-up rotation
        }
        jet.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
        terrain.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), false);
        city.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), terrain, 0.05f, false);
        peakGroundSpd = std::max(peakGroundSpd, jet.getSpeed());
        if (!dmg.isGrounded() && col.aglAltitude > 22.0f) {
            liftedOff = true;
            break;
        }
    }
    jet.setFlapNotch(0, false, false);
    log.record("A04-FlapTakeoff",
               flapTakeoffOk && liftedOff && peakGroundSpd >= 75.0f && dmg.getHealthPercent() >= 99.9f,
               "Takeoff with Flaps 10 deg cleanly rotated and climbed off HAAB 07R (100% HP)");

    // Step 5: Gear Retraction After Takeoff
    jet.toggleGear(); // Command UP
    bool sawGearMoving = (jet.getGearDeploymentState() == GearDeploymentState::Moving);
    for (int i = 0; i < 65; ++i) {
        FlightControlInput in;
        if (jet.getPitchDegrees() > 9.0f) in.pitch = -0.2f;
        else if (jet.getPitchDegrees() < 6.0f) in.pitch = 0.2f;
        in.throttle = 0.4f;
        jet.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
        if (jet.getGearDeploymentState() == GearDeploymentState::Moving) sawGearMoving = true;
    }
    log.record("A05-GearRetract",
               sawGearMoving && jet.getGearDeploymentState() == GearDeploymentState::Up,
               "Gear transitioned Moving -> UP cleanly after liftoff");

    // Step 6: Autopilot Heading (045) + Altitude (2400 ft = 731.5 m)
    ap.reset(jet);
    ap.setMaster(true, jet);
    ap.setTargetHeadingDeg(45.0f);
    ap.setTargetAltitudeFt(2400.0f);
    ap.toggleSpeedHold(jet);
    ap.setTargetSpeedKts(215.0f);
    for (int i = 0; i < 950; ++i) {
        const float curAgl = static_cast<float>(jet.getPosition().y) - terrain.getHeightAt(jet.getWorldPosition().x, jet.getWorldPosition().z);
        bool disc = false, emerg = false;
        const FlightControlInput cmd = ap.update(jet, FlightControlInput{}, dmg, true, dmg.isGrounded(), curAgl, ApGuidanceSignals{}, 0.05f, disc, emerg);
        jet.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
        terrain.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), false);
        city.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), terrain, 0.05f, false);
    }
    log.record("A06-ApHdgAlt",
               ap.isEngaged() &&
                   angularDiffDeg(jet.getHeadingDegrees(), 45.0f) < 4.5f &&
                   std::abs(jet.getPosition().y - 2400.0f * 0.3048f) < 16.0f,
               "AP captured HDG 045 deg (got " + std::to_string(jet.getHeadingDegrees()) +
                   ") & ALT 2400 ft (got " + std::to_string(jet.getPosition().y * 3.28084f) + " ft)");

    // Step 7: GPS Route Creation + Auto-Sequencing + AP NAV Tracking
    nav.initializeDefaultRoute(terrain, city);
    nav.addCustomWaypointAhead(jet, terrain, 2400.0f); // Leg starts cleanly from ownship heading 045
    const size_t customWpCount = nav.getWaypoints().size();
    nav.update(jet, terrain, city, 0.016f);
    const std::string customId = nav.getTelemetry().activeId;
    // Also place ENTOT leg cleanly after custom fix or track toward custom fix
    const bool navArmed = ap.toggleNavMode(nav.buildNavGuidance().navValid);
    float maxXtkKm = 0.0f;
    bool navConverged = false;
    for (int i = 0; i < 400; ++i) {
        nav.update(jet, terrain, city, 0.05f);
        maxXtkKm = std::max(maxXtkKm, std::abs(nav.getTelemetry().crossTrackErrorKm));
        const float curAgl = static_cast<float>(jet.getPosition().y) - terrain.getHeightAt(jet.getWorldPosition().x, jet.getWorldPosition().z);
        bool disc = false, emerg = false;
        const FlightControlInput cmd = ap.update(jet, FlightControlInput{}, dmg, true, dmg.isGrounded(), curAgl, nav.buildNavGuidance(), 0.05f, disc, emerg);
        jet.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
        if (nav.getTelemetry().distanceKm < 0.35f) {
            navConverged = true;
            break;
        }
    }
    nav.selectWaypoint(customWpCount - 1);
    const bool customRemovedOk = nav.removeActiveCustomWaypoint();
    log.record("A07-GpsNav",
               navArmed && !customId.empty() && navConverged && maxXtkKm < 0.25f && customRemovedOk,
               "Created custom GPS fix ahead, tracked leg with AP NAV (<0.25km XTK), removed clean");

    // Step 8: Autopilot Speed (210 -> 195 kts) & Vertical-Speed (+1000 fpm) Modes
    ap.toggleHeadingHold(jet);
    ap.setTargetHeadingDeg(90.0f);
    ap.setTargetSpeedKts(195.0f);
    ap.toggleVerticalSpeedHold();
    ap.setTargetVsFpm(1000.0f);
    for (int i = 0; i < 160; ++i) {
        const float curAgl = static_cast<float>(jet.getPosition().y) - terrain.getHeightAt(jet.getWorldPosition().x, jet.getWorldPosition().z);
        bool disc = false, emerg = false;
        const FlightControlInput cmd = ap.update(jet, FlightControlInput{}, dmg, true, dmg.isGrounded(), curAgl, ApGuidanceSignals{}, 0.05f, disc, emerg);
        jet.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
    }
    const float achievedVsFpm = jet.getVelocity().y * 196.85f;
    const float achievedKts   = jet.getSpeed() * 1.94384f;
    log.record("A08-ApSpdVs",
               ap.isEngaged() && std::abs(achievedVsFpm - 1000.0f) < 260.0f && std::abs(achievedKts - 195.0f) < 12.0f,
               "AP VS +1000 fpm (got " + std::to_string(static_cast<int>(achievedVsFpm)) + ") & SPD 195 kts");

    // Step 9: Fly Through Diverse Weather Conditions (Sunny -> Rainy -> Stormy -> Foggy -> Snowy)
    bool weatherApStable = true;
    const WeatherType seqWx[5] = { WeatherType::Sunny, WeatherType::Rainy, WeatherType::Stormy, WeatherType::Foggy, WeatherType::Snowy };
    ap.toggleAltitudeHold(jet);
    ap.setTargetAltitudeFt(jet.getPosition().y * 3.28084f);
    for (WeatherType wt : seqWx) {
        weather.setAutoMode(false);
        weather.setWeather(wt, false);
        for (int i = 0; i < 40; ++i) {
            const float st = static_cast<float>(i) * 0.05f + 2.0f;
            weather.update(0.05f, jet.getWorldPosition(), st);
            lighting.update(0.05f);
            const float curAgl = static_cast<float>(jet.getPosition().y) - terrain.getHeightAt(jet.getWorldPosition().x, jet.getWorldPosition().z);
            bool disc = false, emerg = false;
            const FlightControlInput cmd = ap.update(jet, FlightControlInput{}, dmg, true, dmg.isGrounded(), curAgl, ApGuidanceSignals{}, 0.05f, disc, emerg);
            jet.update(cmd, 0.05f, weather.getWindVector(), weather.getTurbulenceAngular(st), weather.getTurbulenceVertical(st), dmg.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
            dmg.processFrame(col, jet, true, 0.05f);
            if (!ap.isEngaged() || dmg.isCrashed()) weatherApStable = false;
        }
    }
    weather.setWeather(WeatherType::Cloudy, true);
    log.record("A09-WeatherFlight",
               weatherApStable && dmg.getHealthPercent() >= 99.9f,
               "Flew through Sunny/Rainy/Stormy/Foggy/Snowy turbulence cleanly with AP stable");

    // Step 10: Cockpit Instruments Sync, Fuel Burn & 44.1 kHz Audio Mixer During Flight
    {
        nav.update(jet, terrain, city, 0.05f);
        const CockpitTelemetry ct = Cockpit::buildTelemetry(
            jet, FlightControlInput{}, dmg, 300.0f, false, false, true, lighting.getNightFactor(),
            0.0f, 0.0f, 0.55f, false);
        const CockpitWarningState cw = Cockpit::evaluateWarnings(ct);
        const bool telSynced = std::abs(ct.speedMps - jet.getSpeed()) < 0.01f &&
                               std::abs(ct.altitudeM - jet.getPosition().y) < 0.1f &&
                               std::abs(ct.headingDeg - jet.getHeadingDegrees()) < 0.05f &&
                               (jet.getFuelKg() < Aircraft::kMaxFuelCapacityKg - 15.0f) &&
                               !cw.stall && !cw.overspeed && !cw.engineOut && !cw.lowFuel;

        sound.setMuted(false);
        std::vector<float> pcm(SoundSystem::kBufferFrames * SoundSystem::kNumChannels, 0.0f);
        SoundFrameState ss;
        ss.engines[0] = { SoundEnginePhase::Running, jet.getEngine(0).spool01, 1.0f, jet.getThrottle() };
        ss.engines[1] = { SoundEnginePhase::Running, jet.getEngine(1).spool01, 1.0f, jet.getThrottle() };
        ss.airspeedMps = jet.getSpeed();
        ss.cockpitView = false;
        sound.updateFrameState(ss, 0.02f);
        AudioChannelSnapshot extAudio = sound.renderMixBlock(pcm.data(), SoundSystem::kBufferFrames);
        ss.cockpitView = true;
        AudioChannelSnapshot ckpAudio{};
        for (int k = 0; k < 10; ++k) {
            sound.updateFrameState(ss, 0.02f);
            ckpAudio = sound.renderMixBlock(pcm.data(), SoundSystem::kBufferFrames);
        }
        sound.setMuted(true);
        const bool audioOk = extAudio.engineRms > 0.01f && extAudio.airWindRms > 0.005f &&
                             ckpAudio.totalRmsL < extAudio.totalRmsL * 0.85f;
        log.record("A10-CockpitAudio",
                   telSynced && audioOk,
                   "Cockpit telemetry matched physics, fuel burned cleanly, audio active with canopy attenuation");
    }

    // Step 11 & 12 & 13: Position on HAAB 07R Final Intercept Vector, Arm APR, Capture LOC/GS, Flaps 10->20->30, Gear Down
    terrain.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    const float appStartX = -1100.0f; // 2310m West of RW07R threshold, 2610m to aimpoint
    const float appStartY = rwY + (1510.0f - appStartX) * std::tan(glm::radians(3.0f)) + 6.0f;
    jet.setPosition(glm::dvec3(static_cast<double>(appStartX), static_cast<double>(appStartY), -330.0)); // Slightly left of centerline
    jet.setOrientation(glm::angleAxis(-glm::radians(76.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
    jet.setSpeed(102.0f, true); // ~198 kts -> slow step-by-step on approach!

    ils.setPreset(1); // HAAB RWY 07R
    ils.update(jet, terrain, city, appStartY - rwY);
    ap.reset(jet);
    ap.setMaster(true, jet);
    ap.toggleSpeedHold(jet);
    ap.setTargetSpeedKts(145.0f); // Command approach deceleration (~74.6 m/s)
    const bool aprArmed = ap.toggleApproachMode(ils.buildIlsGuidance().ilsLocValid);
    log.record("A11-IlsArm",
               aprArmed && ils.getTelemetry().hasSignal && ils.getTelemetry().runwayDesignator == "07R",
               "Selected HAAB 07R ILS & armed AP APR on intercept");

    bool capturedLocAndGs = false;
    bool flapsFullDeployed = false;
    bool gearLockedDown = false;
    bool apDisconnectedOnTouch = false;
    bool touchdownReached = false;

    for (int i = 0; i < 1400; ++i) {
        const float dt = 0.05f;
        const float curAgl = static_cast<float>(jet.getPosition().y) - rwY;
        ils.update(jet, terrain, city, curAgl);
        const IlsTelemetry& it = ils.getTelemetry();
        if (it.locCaptured && it.gsCaptured) capturedLocAndGs = true;

        // Progressive realistic flap extension as airspeed bleeds below Vfe limits (10 -> 20 -> 30)
        if (jet.getFlapNotch() < 1 && jet.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(1)) jet.stepFlaps(+1);
        if (jet.getFlapNotch() < 2 && jet.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(2)) jet.stepFlaps(+1);
        if (jet.getFlapNotch() < 3 && jet.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(3)) jet.stepFlaps(+1);
        if (jet.getFlapNotch() == 3 && std::abs(jet.getFlapAngleDegrees() - 30.0f) < 0.5f) flapsFullDeployed = true;

        // Extend landing gear on approach (< 115 m AGL)
        if (!jet.isGearCommandedDown() && curAgl < 115.0f) {
            jet.toggleGear();
        }
        if (jet.getGearDeploymentState() == GearDeploymentState::Down) gearLockedDown = true;

        bool disc = false, emerg = false;
        FlightControlInput cmd = ap.update(jet, FlightControlInput{}, dmg, true,
                                           dmg.isGrounded(), curAgl, ils.buildIlsGuidance(), dt, disc, emerg);
        if (disc && dmg.isGrounded()) apDisconnectedOnTouch = true;

        jet.update(cmd, dt, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, dt);
        terrain.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), false);
        city.update(jet.getWorldPosition().x, jet.getWorldPosition().z, jet.getForward(), terrain, dt, false);

        if (dmg.isCrashed()) break;
        if (dmg.isGrounded() && i > 10) {
            touchdownReached = true;
            // Step one more frame for AP to detect grounded state if needed
            const float postAgl = col.aglAltitude;
            ap.update(jet, FlightControlInput{}, dmg, true, dmg.isGrounded(), postAgl, ils.buildIlsGuidance(), dt, disc, emerg);
            if (disc || !ap.isEngaged()) apDisconnectedOnTouch = true;
            break;
        }
    }

    log.record("A12-IlsCapture",
               capturedLocAndGs,
               "ILS LOC + 3.0 deg Glideslope captured cleanly under AP APR");
    log.record("A13-ApproachConfig",
               flapsFullDeployed && gearLockedDown && jet.getSpeed() < 86.0f,
               "Staged Flaps 10->20->30 deg & Gear DOWN locked prior to threshold");
    log.record("A14-RunwayTouchdown",
               touchdownReached && apDisconnectedOnTouch &&
                   dmg.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding,
               "Coupled autoland flare touched down INSIDE HAAB RWY 07R & disengaged AP");

    // Step 15: Rollout Braking to Complete Stop + Independent/Dual Engine Shutdown on Runway (Zero Post-Shutdown Sink Crash!)
    bool stoppedOnRunway = false;
    const float preBrakeSpeed = jet.getSpeed();
    for (int i = 0; i < 320; ++i) {
        FlightControlInput brakeIn;
        brakeIn.throttle = (jet.getThrottle() > 0.0f) ? -1.0f : 0.0f;
        brakeIn.brake = 1.0f;
        jet.update(brakeIn, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        dmg.processFrame(col, jet, true, 0.05f);
        if (jet.isGroundStopped() && jet.getSpeed() == 0.0f && col.surfaceType == SurfaceType::AirportRunway) {
            stoppedOnRunway = true;
            break;
        }
    }
    jet.commandEngineShutdown(-1);
    sound.triggerEngineShutdown(0);
    sound.triggerEngineShutdown(1);
    bool postShutdownSafe = true;
    for (int i = 0; i < 85; ++i) { // 4.25s post-shutdown parked on runway!
        jet.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, dmg.getFlightModifiers());
        const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
        if (col.verticalSinkRate > 0.25f || jet.getSpeed() > 0.001f) postShutdownSafe = false;
        dmg.processFrame(col, jet, true, 0.05f);
    }
    log.record("A15-BrakeShutdown",
               stoppedOnRunway && postShutdownSafe &&
                   jet.getEngine(0).state == EngineLifecycleState::Off &&
                   jet.getEngine(1).state == EngineLifecycleState::Off &&
                   jet.getFuelFlowKgPerHr() < 0.01f &&
                   dmg.getHealthPercent() >= 99.9f &&
                   dmg.getGearStatus() == GearStatus::Intact &&
                   dmg.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding &&
                   !dmg.isCrashed(),
               "Braked from " + std::to_string(static_cast<int>(preBrakeSpeed)) +
                   " m/s to 0.0 m/s on RWY 07R, shut down both engines to OFF with 100% HP & intact gear");

    // =========================================================================
    // PART B: Engine Failure Matrix (L/R Asymmetry, Single-Engine AP, Restart Rules)
    // =========================================================================
    std::cout << "[AUDIT B] Engine Failure, Asymmetry, AP Compensation & Restart Rules\n";

    // B1: Independent Left Engine Failure (heading pulls Left = negative delta)
    {
        Aircraft p;
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f)); // Heading 000 North
        p.setSpeed(105.0f, true);
        p.setThrottle(0.85f);
        p.failEngine(0); // Left fails, Right still running
        for (int i = 0; i < 40; ++i) p.update(FlightControlInput{}, 0.05f);
        const float dHdg = signedHeadingErrorDeg(p.getHeadingDegrees(), 0.0f);
        log.record("B01-LeftEngFail",
                   p.getEngine(0).state == EngineLifecycleState::Failed &&
                       p.getRunningEngineCount() == 1 &&
                       dHdg < -1.0f && p.getRollDegrees() < -0.5f && p.getSpeed() > 75.0f,
                   "Left fail pulled nose LEFT (" + std::to_string(dHdg) + " deg) & bank left; single-engine flyable (" +
                       std::to_string(static_cast<int>(p.getSpeed())) + " m/s)");
    }

    // B2: Independent Right Engine Failure (heading pulls Right = positive delta)
    {
        Aircraft p;
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setSpeed(105.0f, true);
        p.setThrottle(0.85f);
        p.failEngine(1);
        for (int i = 0; i < 40; ++i) p.update(FlightControlInput{}, 0.05f);
        const float dHdg = signedHeadingErrorDeg(p.getHeadingDegrees(), 0.0f);
        log.record("B02-RightEngFail",
                   p.getEngine(1).state == EngineLifecycleState::Failed &&
                       p.getRunningEngineCount() == 1 &&
                       dHdg > 1.0f && p.getRollDegrees() > 0.5f && p.getSpeed() > 75.0f,
                   "Right fail pulled nose RIGHT (+" + std::to_string(dHdg) + " deg) & bank right; single-engine flyable");
    }

    // B3: Autopilot maintains Heading, Altitude & Speed after Single-Engine Failure
    {
        Aircraft p;
        DamageSystem d;
        Autopilot a;
        p.setPosition(glm::dvec3(0.0, 600.0, 0.0));
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setSpeed(100.0f, true);
        a.reset(p);
        a.setMaster(true, p);
        a.setTargetHeadingDeg(0.0f);
        a.setTargetAltitudeFt(600.0f * 3.28084f);
        a.toggleSpeedHold(p);
        a.setTargetSpeedKts(180.0f);
        p.failEngine(1);
        bool disc = false, emerg = false;
        for (int i = 0; i < 240; ++i) {
            const FlightControlInput cmd = a.update(p, FlightControlInput{}, d, true, false, 600.0f, ApGuidanceSignals{}, 0.05f, disc, emerg);
            p.update(cmd, 0.05f);
        }
        log.record("B03-ApSingleEngine",
                   a.isEngaged() && !disc && angularDiffDeg(p.getHeadingDegrees(), 0.0f) < 4.0f &&
                       std::abs(p.getPosition().y - 600.0f) < 12.0f,
                   "AP single-eng: engaged=" + std::to_string(a.isEngaged()) + " disc=" + std::to_string(disc) +
                       " hdg=" + std::to_string(p.getHeadingDegrees()) + " alt=" + std::to_string(p.getPosition().y));
    }

    // B4 & B5: Dual Engine Out AP Disconnect & Engine Restart Rules (Shutdown YES, Failed NO, Fuel-Empty NO)
    {
        Aircraft p;
        DamageSystem d;
        Autopilot a;
        p.setPosition(glm::dvec3(0.0, 600.0, 0.0));
        p.setSpeed(95.0f, true);
        a.reset(p);
        a.setMaster(true, p);

        // Shut down Engine 0 cleanly, verify restart IS permitted when healthy & fueled
        p.commandEngineShutdown(0);
        for (int i = 0; i < 45; ++i) p.update(FlightControlInput{}, 0.05f);
        const bool restartHealthyOk = p.commandEngineStart(0);
        for (int i = 0; i < 45; ++i) p.update(FlightControlInput{}, 0.05f);
        const EngineLifecycleState e0AfterRestart = p.getEngine(0).state;

        // Fail Engine 1 permanently -> restart MUST fail; Dual failure -> AP Emergency Disconnect
        p.failEngine(1);
        const bool restartFailedBlocked = !p.commandEngineStart(1);
        p.failEngine(0);
        bool disc = false, emerg = false;
        a.update(p, FlightControlInput{}, d, true, false, 600.0f, ApGuidanceSignals{}, 0.05f, disc, emerg);

        log.record("B04-RestartAndDualFail",
                   restartHealthyOk && e0AfterRestart == EngineLifecycleState::Running &&
                       restartFailedBlocked && !a.isEngaged() && disc && emerg,
                   "restartOk=" + std::to_string(restartHealthyOk) + " e0RestartState=" + std::to_string(static_cast<int>(e0AfterRestart)) +
                       " failBlk=" + std::to_string(restartFailedBlocked) + " apEng=" + std::to_string(a.isEngaged()) +
                       " disc=" + std::to_string(disc) + " emerg=" + std::to_string(emerg));
    }

    // =========================================================================
    // PART C: Autopilot Mode Switching, ILS Edge Cases & Crash/Landing Surfaces
    // =========================================================================
    std::cout << "[AUDIT C] Autopilot Mode Switching, ILS Edge Cases & Surface Classification\n";

    // C1: Independent AP Mode Switches (HDG <-> NAV <-> LVL, ALT <-> VS <-> PIT) & Manual Stick Override
    {
        Aircraft p;
        DamageSystem d;
        Autopilot a;
        p.setPosition(glm::dvec3(0.0, 500.0, 0.0));
        p.setSpeed(105.0f, true);
        a.reset(p);
        a.setMaster(true, p);
        const bool hdgDef = (a.getState().lateral == ApLateralMode::HeadingHold && a.getState().vertical == ApVerticalMode::AltitudeHold);
        a.toggleHeadingHold(p);
        const bool lvlSwitch = (a.getState().lateral == ApLateralMode::WingLevel);
        a.toggleAltitudeHold(p);
        const bool pitSwitch = (a.getState().vertical == ApVerticalMode::PitchHold);
        a.toggleVerticalSpeedHold();
        const bool vsSwitch = (a.getState().vertical == ApVerticalMode::VerticalSpeed);

        FlightControlInput stick;
        stick.roll = 0.85f;
        bool disc = false, emerg = false;
        for (int i = 0; i < 4; ++i) {
            a.update(p, stick, d, true, false, 500.0f, ApGuidanceSignals{}, 0.03f, disc, emerg);
            if (disc) break;
        }
        log.record("C01-ApModesOverride",
                   hdgDef && lvlSwitch && pitSwitch && vsSwitch && !a.isEngaged() && disc && !emerg,
                   "hdgDef=" + std::to_string(hdgDef) + " lvl=" + std::to_string(lvlSwitch) +
                       " pit=" + std::to_string(pitSwitch) + " vs=" + std::to_string(vsSwitch) +
                       " apEng=" + std::to_string(a.isEngaged()) + " disc=" + std::to_string(disc) + " emerg=" + std::to_string(emerg));
    }

    // C2: ILS Signal Loss Mid-Approach + Misaligned + Excessive Speed + Autoland Flare
    {
        IlsSystem edgeIls;
        edgeIls.setPreset(1);
        Aircraft farPlane;
        farPlane.setPosition(glm::dvec3(-9600.0, 750.0, -240.0));
        edgeIls.update(farPlane, terrain, city, 700.0f);
        const bool sigLossOk = !edgeIls.getTelemetry().hasSignal && !edgeIls.getTelemetry().locCaptured && !edgeIls.getTelemetry().gsCaptured;

        // Check flare target sink rate & throttle retard when established on captured glideslope (< 9m AGL)
        Autopilot flareAp;
        Aircraft flPlane;
        DamageSystem flDmg;
        const float startAppX = 1100.0f; // 410m prior to aimpoint 1510, on exact 3 deg glideslope (~21.5m AGL)
        flPlane.setPosition(glm::dvec3(startAppX, static_cast<double>(rwY + 410.0f * std::tan(glm::radians(3.0f))), -240.0));
        flPlane.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        flPlane.setSpeed(74.0f, true);
        flareAp.reset(flPlane);
        flareAp.setMaster(true, flPlane);
        flareAp.toggleSpeedHold(flPlane);
        flareAp.setTargetSpeedKts(144.0f);
        flareAp.toggleApproachMode(true);
        bool flareRetardOk = false;
        for (int i = 0; i < 120; ++i) {
            const float curAgl = static_cast<float>(flPlane.getPosition().y) - rwY;
            edgeIls.update(flPlane, terrain, city, curAgl);
            bool d0 = false, e0 = false;
            const FlightControlInput flCmd = flareAp.update(flPlane, FlightControlInput{}, flDmg, true, false, curAgl,
                                                            edgeIls.buildIlsGuidance(), 0.05f, d0, e0);
            if (curAgl < 9.0f && flCmd.throttle < -0.5f) {
                flareRetardOk = true;
                break;
            }
            flPlane.update(flCmd, 0.05f);
        }
        log.record("C02-IlsEdgeFlare",
                   sigLossOk && flareRetardOk,
                   "sigLoss=" + std::to_string(sigLossOk) + " flareRetard=" + std::to_string(flareRetardOk));
    }

    // C3: Crash Mode ON -> Live Toggle OFF During Crash -> Invulnerable Pass-Through -> Resume ON
    {
        Aircraft cPlane;
        DamageSystem cDmg;
        cPlane.setPosition(glm::dvec3(1800.0, static_cast<double>(rwY) + 0.15, -240.0));
        cPlane.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)) *
                              glm::angleAxis(glm::radians(-28.0f), glm::vec3(1.0f, 0.0f, 0.0f)));
        cPlane.setSpeed(130.0f, true);
        const CollisionResult crCol = Collision::resolveWorldCollision(cPlane, terrain, city, true);
        cDmg.processFrame(crCol, cPlane, true, 0.016f);
        const bool crashedOn = cDmg.isCrashed();
        cDmg.onCrashModeChanged(false); // Live OFF toggle!
        const bool recoveredOff = !cDmg.isCrashed() && (cDmg.getLandingOutcome() == LandingOutcome::None);

        cPlane.setPosition(glm::dvec3(0.0, static_cast<double>(terrain.getHeightAt(0.0, 220.0)) - 2.0, 220.0));
        const CollisionResult passCol = Collision::resolveWorldCollision(cPlane, terrain, city, false);
        const DamageEventOutput passOut = cDmg.processFrame(passCol, cPlane, false, 0.016f);
        const bool invulnOff = !passCol.collided && !passOut.hitTriggered && !cDmg.isCrashed();

        cDmg.onCrashModeChanged(true);
        const CollisionResult resCol = Collision::resolveWorldCollision(cPlane, terrain, city, true);
        cDmg.processFrame(resCol, cPlane, true, 0.016f);
        const bool resumedOn = resCol.collided;

        log.record("C03-CrashModeToggle",
                   crashedOn && recoveredOff && invulnOff && resumedOn,
                   "crashedOn=" + std::to_string(crashedOn) + " recOff=" + std::to_string(recoveredOff) +
                       " invulnOff=" + std::to_string(invulnOff) + " resOn=" + std::to_string(resumedOn));
    }

    // =========================================================================
    // PART D: Cockpit Warning Matrix, 8 Annunciators, Audio & Persistence Check
    // =========================================================================
    std::cout << "[AUDIT D] Cockpit Warning Matrix, GPS Math, Audio Channels & Persistence\n";
    {
        CockpitTelemetry base;
        base.speedMps = 20.0f;
        base.aglAltitudeM = 80.0f;
        base.enginePower = 0.10f;
        base.gearDeployState = GearDeploymentState::Up;
        base.verticalSpeedMps = -10.5f;
        base.lowAltitudeWarning = true;
        base.flapOverspeedBlocked = true;
        base.engineStatus = EngineStatus::Degraded;
        base.lowFuelWarning = true;
        base.engineStates[0] = EngineLifecycleState::Failed;
        const CockpitWarningState wAll = Cockpit::evaluateWarnings(base);
        const bool lowWarnOk = wAll.stall && wAll.lowEnginePower && wAll.gearUp &&
                               wAll.highSinkRate && wAll.lowAltitude && wAll.flapOverspeed &&
                               wAll.engineDamage && wAll.lowFuel && wAll.engineOut;

        GraphicsSettings gs;
        gs.crashMode = false;
        gs.masterVolume = 0.55f;
        gs.engineVolume = 0.72f;
        gs.gpsTrackUp = false;
        gs.gpsZoomIndex = 2;
        const std::string tmpCfg = "audit_settings_roundtrip.cfg";
        const bool saved = gs.saveToFile(tmpCfg);
        GraphicsSettings gs2;
        const bool loaded = gs2.loadFromFile(tmpCfg) && !gs2.crashMode &&
                            std::abs(gs2.masterVolume - 0.55f) < 0.01f &&
                            std::abs(gs2.engineVolume - 0.72f) < 0.01f &&
                            !gs2.gpsTrackUp && gs2.gpsZoomIndex == 2;
        std::remove(tmpCfg.c_str());

        log.record("D01-CockpitWarnPersist",
                   lowWarnOk && saved && loaded,
                   "All cockpit warning flags & Crash Mode / Audio / GPS config round-trip verified");
    }

    // =========================================================================
    // PART E: Exterior Lighting System Verification (Section 13)
    // =========================================================================
    std::cout << "[AUDIT E] Exterior Lighting Systems, Interlocks, Strobes, Beacons & Persistence\n";
    {
        // E01: Landing lights toggle & beam activation + Night/Day scaling check
        Aircraft lp;
        AircraftExteriorLights ex{};
        ex.landingLights = false;
        lp.setExteriorLights(ex);
        const bool initiallyOff = !lp.isLandingBeamActive();
        const bool toggledOn = lp.toggleLandingLights() && lp.isLandingBeamActive();
        Lighting dayLight, nightLight;
        dayLight.setTimeHours(12.0f);
        nightLight.setTimeHours(23.0f);
        log.record("E01-LandingLights",
                   initiallyOff && toggledOn &&
                       dayLight.getNightFactor() < 0.1f && nightLight.getNightFactor() > 0.9f,
                   "Landing light toggle ON/OFF verified; nightFactor day=" +
                       std::to_string(dayLight.getNightFactor()) + " night=" +
                       std::to_string(nightLight.getNightFactor()));

        // E02: Taxi light gear deployment interlock
        Aircraft tp;
        AircraftExteriorLights tex{};
        tex.taxiLights = true;
        tp.setExteriorLights(tex);
        tp.setGearDown(true, true);
        const bool beamGearDown = tp.isTaxiBeamActive();
        tp.setGearDown(false, true);
        const bool beamGearUp = tp.isTaxiBeamActive();
        tp.toggleGear(); // Command extension from UP -> transitions smoothly > 0.70
        for (int i = 0; i < 65; ++i) tp.update(FlightControlInput{}, 0.05f);
        const bool beamReextended = tp.isTaxiBeamActive();
        log.record("E02-TaxiGearInterlock",
                   beamGearDown && !beamGearUp && beamReextended,
                   "Taxi beam active when gear DOWN, suppressed when retracted, restored on extend");

        // E03: Parking/Stand lights strictly independent from Parking Brake & never trigger Landing Lights
        Aircraft pp;
        DamageSystem pd;
        pp.resetEnginesAndFuel(false, 0.0f);
        pp.setGearDown(true, true);
        pp.setSpeed(0.0f, false);
        pp.setOrientation(glm::angleAxis(-glm::radians(180.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        pp.setPosition(glm::dvec3(1800.0, static_cast<double>(apronY) + 1.12, -450.0));
        AircraftExteriorLights pex{};
        pex.landingLights = false;
        pex.taxiLights = false;
        pex.parkingLights = true;
        pex.navLights = true;
        pex.beaconLight = true;
        pp.setExteriorLights(pex);
        pp.setParkingBrake(false);
        pd.markParkedOnGround();
        for (int i = 0; i < 50; ++i) {
            pp.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, pd.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(pp, terrain, city, true);
            pd.processFrame(col, pp, true, 0.05f);
        }
        const bool parkBrakeOffNoCascade = pp.getExteriorLights().parkingLights &&
                                           !pp.isLandingBeamActive() &&
                                           !pp.isParkingBrakeEngaged();
        pp.setParkingBrake(true);
        const bool parkBrakeOnNoLanding = pp.isParkingBrakeEngaged() &&
                                          pp.getExteriorLights().parkingLights &&
                                          !pp.isLandingBeamActive();
        log.record("E03-ParkingLightsSolo",
                   parkBrakeOffNoCascade && parkBrakeOnNoLanding,
                   "Parking/stand lights decoupled from parking brake & never turn on landing lights");

        // E04: Nav, Strobe dual-flash duty cycle & Anti-Collision Beacon sweep
        float strobeMax = 0.0f, strobeMin = 10.0f;
        int strobeBrightSamples = 0;
        float beaconMax = 0.0f, beaconMin = 10.0f;
        for (int s = 0; s < 200; ++s) {
            const float t = static_cast<float>(s) * 0.02f;
            const float sf = Aircraft::computeStrobeFlash(t);
            const float bp = Aircraft::computeBeaconPulse(t);
            strobeMax = std::max(strobeMax, sf);
            strobeMin = std::min(strobeMin, sf);
            if (sf > 0.5f) ++strobeBrightSamples;
            beaconMax = std::max(beaconMax, bp);
            beaconMin = std::min(beaconMin, bp);
        }
        Aircraft np;
        const bool navToggledOff = !np.toggleNavLights();
        const bool navToggledOn  = np.toggleNavLights();
        log.record("E04-NavStrobeBeacon",
                   navToggledOff && navToggledOn &&
                       strobeMax > 0.85f && strobeMin < 0.01f &&
                       strobeBrightSamples > 4 && strobeBrightSamples < 60 &&
                       beaconMax > 0.85f && beaconMin < 0.15f,
                   "Nav toggles cleanly; Strobe dual-flash duty=" +
                       std::to_string(strobeBrightSamples) + "/200; Beacon sweep [" +
                       std::to_string(beaconMin) + ".." + std::to_string(beaconMax) + "]");

        // E05: Cockpit MFD Ext Lights telemetry & GraphicsSettings persistence
        pp.setExteriorLights({ true, true, false, true, false, true });
        const CockpitTelemetry ct = Cockpit::buildTelemetry(
            pp, FlightControlInput{}, pd, 0.0f, false, false, true, 1.0f, 0.0f, 0.0f, 0.7f, false);
        const bool telMatch = ct.extLights.landingLights && ct.extLights.taxiLights &&
                              !ct.extLights.parkingLights && ct.extLights.navLights &&
                              !ct.extLights.strobeLights && ct.extLights.beaconLight &&
                              ct.parkingBrake == pp.isParkingBrakeEngaged() &&
                              ct.groundStopped == pp.isGroundStopped();
        GraphicsSettings gsE, gsE2;
        gsE.extLightLanding = false;
        gsE.extLightTaxi = true;
        gsE.extLightParking = true;
        gsE.extLightNav = false;
        gsE.extLightStrobe = false;
        gsE.extLightBeacon = true;
        const std::string extCfg = "audit_ext_lights_roundtrip.cfg";
        const bool extSaved = gsE.saveToFile(extCfg);
        const bool extLoaded = gsE2.loadFromFile(extCfg) &&
                               !gsE2.extLightLanding && gsE2.extLightTaxi &&
                               gsE2.extLightParking && !gsE2.extLightNav &&
                               !gsE2.extLightStrobe && gsE2.extLightBeacon;
        std::remove(extCfg.c_str());
        log.record("E05-CockpitExtPersist",
                   telMatch && extSaved && extLoaded,
                   "Cockpit MFD EXT LTS telemetry & 6-switch GraphicsSettings save/load verified");
    }

    // =========================================================================
    // PART F: Ground Rollout, Braking, Parking Brake & Stop Physics (Section 14)
    // =========================================================================
    std::cout << "[AUDIT F] Ground Rollout, Wheel Brakes, Parking Brake & Slope Stop Physics (13 Tests)\n";
    {
        float globalMinSpeed = 1e9f;

        auto initGroundedPlane = [&](Aircraft& p, double x, double y, double z, float hdgDeg, float speedMps, bool engRun) {
            p.resetEnginesAndFuel(engRun, engRun ? 0.05f : 0.0f);
            p.setGearDown(true, true);
            p.setFlapNotch(0, true, true);
            p.setParkingBrake(false);
            p.setOrientation(glm::angleAxis(-glm::radians(hdgDeg), glm::vec3(0.0f, 1.0f, 0.0f)));
            p.setPosition(glm::dvec3(x, y, z));
            p.setSpeed(speedMps, true);
        };

        auto stepGround = [&](Aircraft& p, DamageSystem& d, const FlightControlInput& in,
                              const glm::vec3& wind, int steps, float dt = 0.05f) {
            for (int i = 0; i < steps; ++i) {
                p.update(in, dt, wind, glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
                const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
                d.processFrame(col, p, true, dt);
                globalMinSpeed = std::min(globalMinSpeed, p.getSpeed());
            }
        };

        terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);

        // F01: Dry runway touchdown rollout without brakes (idle thrust)
        {
            Aircraft p;
            initGroundedPlane(p, 1350.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 52.0f, true);
            DamageSystem d;
            stepGround(p, d, FlightControlInput{}, glm::vec3(0.0f), 60); // 3.0s rollout
            const float spd3s = p.getSpeed();
            stepGround(p, d, FlightControlInput{}, glm::vec3(0.0f), 140); // +7.0s = 10s
            const float spd10s = p.getSpeed();
            log.record("F01-DryRolloutIdle",
                       !d.isCrashed() && d.isGrounded() && spd3s < 51.0f && spd10s < spd3s && spd10s >= 0.0f,
                       "52.0 -> 3s:" + std::to_string(spd3s) + " -> 10s:" + std::to_string(spd10s) + " m/s");
        }

        // F02: Progressive wheel braking to complete 0.0 m/s stop on HAAB RWY 07R
        {
            Aircraft p;
            initGroundedPlane(p, 1350.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 56.0f, true);
            DamageSystem d;
            FlightControlInput brkIn;
            brkIn.brake = 1.0f;
            float spdAt2s = -1.0f;
            double stopDistM = 0.0;
            for (int i = 0; i < 240; ++i) {
                stepGround(p, d, brkIn, glm::vec3(0.0f), 1);
                if (i == 39) spdAt2s = p.getSpeed();
                if (p.isGroundStopped() && stopDistM <= 0.0) {
                    stopDistM = p.getWorldPosition().x - 1350.0;
                    break;
                }
            }
            const bool stillZero = p.getSpeed() == 0.0f && p.isGroundStopped() && p.getBrakePressure01() > 0.90f;
            log.record("F02-WheelBrakeStop",
                       stillZero && stopDistM > 50.0 && stopDistM < 1500.0 && !d.isCrashed(),
                       "56.0 -> 2s:" + std::to_string(spdAt2s) + " -> 0.0 m/s in " +
                           std::to_string(static_cast<int>(stopDistM)) + " m");
        }

        // F03: Strong headwind while stationary must produce ZERO backward drift or negative speed
        {
            Aircraft p;
            initGroundedPlane(p, 1800.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 0.0f, true);
            DamageSystem d;
            d.markParkedOnGround();
            const double startX = p.getWorldPosition().x;
            float maxSpd = 0.0f;
            for (int i = 0; i < 100; ++i) {
                stepGround(p, d, FlightControlInput{}, glm::vec3(-24.0f, 0.0f, 0.0f), 1);
                maxSpd = std::max(maxSpd, p.getSpeed());
            }
            const double driftM = std::abs(p.getWorldPosition().x - startX);
            log.record("F03-HeadwindZeroBack",
                       maxSpd == 0.0f && p.isGroundStopped() && driftM < 0.001,
                       "24 m/s headwind maxSpd=" + std::to_string(maxSpd) + " m/s drift=" + std::to_string(driftM) + " m");
        }

        // F04: Tailwind while stationary / braked must stay at 0.0 m/s
        {
            Aircraft p;
            initGroundedPlane(p, 1800.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 0.0f, true);
            DamageSystem d;
            d.markParkedOnGround();
            const double startX = p.getWorldPosition().x;
            float maxSpd = 0.0f;
            for (int i = 0; i < 100; ++i) {
                stepGround(p, d, FlightControlInput{}, glm::vec3(18.0f, 0.0f, 0.0f), 1);
                maxSpd = std::max(maxSpd, p.getSpeed());
            }
            const double driftM = std::abs(p.getWorldPosition().x - startX);
            log.record("F04-TailwindStationary",
                       maxSpd == 0.0f && p.isGroundStopped() && driftM < 0.001,
                       "18 m/s tailwind maxSpd=" + std::to_string(maxSpd) + " m/s drift=" + std::to_string(driftM) + " m");
        }

        // F05: Parking brake engaged prevents motion up to moderate thrust
        {
            Aircraft p;
            initGroundedPlane(p, 1800.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 0.0f, true);
            DamageSystem d;
            d.markParkedOnGround();
            p.setParkingBrake(true);
            p.setThrottle(0.55f);
            const double startX = p.getWorldPosition().x;
            stepGround(p, d, FlightControlInput{}, glm::vec3(0.0f), 80);
            const double movedM = std::abs(p.getWorldPosition().x - startX);
            log.record("F05-ParkBrakeHold",
                       p.isParkingBrakeEngaged() && p.isGroundStopped() && p.getSpeed() == 0.0f && movedM < 0.001,
                       "55% thrust with Parking Brake ON: spd=" + std::to_string(p.getSpeed()) +
                           " m/s moved=" + std::to_string(movedM) + " m");
        }

        // F06: Release parking brake -> clean smooth taxi acceleration
        {
            Aircraft p;
            initGroundedPlane(p, 1800.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 0.0f, true);
            DamageSystem d;
            d.markParkedOnGround();
            p.setParkingBrake(true);
            stepGround(p, d, FlightControlInput{}, glm::vec3(0.0f), 10);
            p.setParkingBrake(false);
            for (int i = 0; i < 80; ++i) {
                FlightControlInput taxIn;
                const float tgtThr = (p.getSpeed() < 14.0f) ? 0.14f : 0.055f;
                taxIn.throttle = std::clamp((tgtThr - p.getThrottle()) * 4.0f, -1.0f, 1.0f);
                stepGround(p, d, taxIn, glm::vec3(0.0f), 1);
            }
            log.record("F06-ParkBrakeRelease",
                       !p.isParkingBrakeEngaged() && !p.isGroundStopped() && p.getSpeed() > 6.0f && p.getSpeed() < 45.0f,
                       "Released Parking Brake & throttled -> smooth taxi at " + std::to_string(p.getSpeed()) + " m/s");
        }

        // F07: Gentle terrain slope inside deadband stays strictly at 0.0 m/s
        {
            Aircraft p;
            initGroundedPlane(p, 1800.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 0.0f, false);
            FlightDamageModifiers slopeMods;
            slopeMods.onGround = true;
            slopeMods.groundRollingDrag = 4.5f;
            slopeMods.groundSlopeSin = 0.020f; // Gentle slope (1.15 deg) within 0.025 deadband
            const double startX = p.getWorldPosition().x;
            for (int i = 0; i < 100; ++i) {
                p.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, slopeMods);
                globalMinSpeed = std::min(globalMinSpeed, p.getSpeed());
            }
            const double creepM = std::abs(p.getWorldPosition().x - startX);
            log.record("F07-GentleSlopeHold",
                       p.getSpeed() == 0.0f && p.isGroundStopped() && creepM < 0.001,
                       "Gentle slope sin=0.020 for 5.0s -> spd=" + std::to_string(p.getSpeed()) + " m/s creep=" + std::to_string(creepM) + " m");
        }

        // F08: Steep slope held by parking brake, rolls realistically forward when brakes OFF
        {
            Aircraft pBraked, pFree;
            initGroundedPlane(pBraked, 1800.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 0.0f, false);
            initGroundedPlane(pFree,   1800.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 0.0f, false);
            FlightDamageModifiers steepMods;
            steepMods.onGround = true;
            steepMods.groundRollingDrag = 0.35f;
            steepMods.groundSlopeSin = 0.16f; // ~9.2 deg downslope
            pBraked.setParkingBrake(true);
            for (int i = 0; i < 100; ++i) {
                pBraked.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, steepMods);
                pFree.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, steepMods);
                globalMinSpeed = std::min(globalMinSpeed, pFree.getSpeed());
            }
            log.record("F08-SteepSlopeBehavior",
                       pBraked.getSpeed() == 0.0f && pBraked.isGroundStopped() && pFree.getSpeed() > 0.5f,
                       "9.2 deg slope: ParkBrake=0.0 m/s, FreeRoll=" + std::to_string(pFree.getSpeed()) + " m/s");
        }

        // F09: Grass emergency off-runway rollout & brake stop
        {
            const double gx = -650.0, gz = -950.0;
            terrain.update(gx, gz, glm::vec3(1.0f, 0.0f, 0.0f), true);
            city.update(gx, gz, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
            float grassY = terrain.getHeightAt(gx, gz);
            const SurfaceType gSurf = city.classifySurfaceAt(gx, gz, terrain, grassY);
            Aircraft p;
            initGroundedPlane(p, gx, static_cast<double>(grassY) + 1.12, gz, 90.0f, 40.0f, true);
            DamageSystem d;
            FlightControlInput brkIn;
            brkIn.brake = 1.0f;
            stepGround(p, d, brkIn, glm::vec3(0.0f), 200);
            log.record("F09-GrassEmergencyStop",
                       (gSurf == SurfaceType::Terrain || gSurf == SurfaceType::AirportGrass) &&
                           p.getSpeed() == 0.0f && p.isGroundStopped() &&
                           d.getLandingOutcome() == LandingOutcome::EmergencyGrassField,
                       "Off-runway grass 40->0.0 m/s clean emergency stop (surf=Terrain/Grass)");
        }

        // F10: Cold start at HAAB Apron stationary + Parking lights without landing beam
        {
            terrain.update(1800.0, -450.0, glm::vec3(0.0f, 0.0f, 1.0f), true);
            city.update(1800.0, -450.0, glm::vec3(0.0f, 0.0f, 1.0f), terrain, 0.0f, true);
            Aircraft p;
            initGroundedPlane(p, 1800.0, static_cast<double>(apronY) + 1.12, -450.0, 180.0f, 0.0f, false);
            p.setExteriorLights({ false, false, true, true, false, true });
            DamageSystem d;
            d.markParkedOnGround();
            const double sx = p.getWorldPosition().x, sz = p.getWorldPosition().z;
            stepGround(p, d, FlightControlInput{}, glm::vec3(-8.0f, 0.0f, 5.0f), 100);
            const double moved = std::hypot(p.getWorldPosition().x - sx, p.getWorldPosition().z - sz);
            log.record("F10-ApronColdStationary",
                       p.getSpeed() == 0.0f && p.isGroundStopped() && moved < 0.001 &&
                           d.getHealthPercent() >= 99.9f && !p.isLandingBeamActive() &&
                           p.getExteriorLights().parkingLights,
                       "HAAB Apron cold start 5.0s moved=" + std::to_string(moved) + " m, parkingLts=ON, landingLts=OFF");
        }

        // F11: Post-landing engine shutdown remains dead-still with zero sink glitch
        {
            terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
            city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
            Aircraft p;
            initGroundedPlane(p, 1550.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 24.0f, true);
            DamageSystem d;
            FlightControlInput brkIn;
            brkIn.brake = 1.0f;
            stepGround(p, d, brkIn, glm::vec3(0.0f), 140);
            const float stoppedBeforeShut = p.getSpeed();
            p.commandEngineShutdown(-1);
            float maxPostSpd = 0.0f;
            for (int i = 0; i < 100; ++i) {
                stepGround(p, d, FlightControlInput{}, glm::vec3(-10.0f, 0.0f, 4.0f), 1);
                maxPostSpd = std::max(maxPostSpd, p.getSpeed());
            }
            log.record("F11-ShutdownDeadStill",
                       stoppedBeforeShut == 0.0f && maxPostSpd == 0.0f &&
                           p.getEngine(0).state == EngineLifecycleState::Off &&
                           p.getEngine(1).state == EngineLifecycleState::Off && !d.isCrashed(),
                       "Stopped 24->0.0 m/s, shutdown -> 5.0s maxPostSpd=" + std::to_string(maxPostSpd) + " m/s");
        }

        // F12: Stormy crosswind touchdown braking remains positive, non-drifting after stop
        {
            Aircraft p;
            initGroundedPlane(p, 1400.0, static_cast<double>(rwY) + 1.12, -240.0, 90.0f, 54.0f, true);
            DamageSystem d;
            Weather swx;
            swx.initialize();
            swx.setAutoMode(false);
            swx.setWeather(WeatherType::Stormy, true);
            swx.update(0.05f, p.getWorldPosition(), 1.0f);
            FlightControlInput brkIn;
            brkIn.brake = 1.0f;
            for (int i = 0; i < 240; ++i) {
                swx.update(0.05f, p.getWorldPosition(), static_cast<float>(i) * 0.05f + 1.0f);
                p.update(brkIn, 0.05f, swx.getWindVector(), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
                const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
                d.processFrame(col, p, true, 0.05f);
                globalMinSpeed = std::min(globalMinSpeed, p.getSpeed());
            }
            const bool stoppedOk = p.getSpeed() == 0.0f && p.isGroundStopped();
            const glm::dvec3 stoppedPos = p.getWorldPosition();
            for (int i = 0; i < 60; ++i) {
                swx.update(0.05f, p.getWorldPosition(), static_cast<float>(i) * 0.05f + 14.0f);
                p.update(FlightControlInput{}, 0.05f, swx.getWindVector(), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
                const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
                d.processFrame(col, p, true, 0.05f);
            }
            const double stormDrift = glm::distance(p.getWorldPosition(), stoppedPos);
            log.record("F12-StormyStopHold",
                       stoppedOk && p.getSpeed() == 0.0f && stormDrift < 0.01 && !d.isCrashed(),
                       "Stormy rollout stopped cleanly; 3s wind hold drift=" + std::to_string(stormDrift) + " m");
        }

        // F13: Strictly non-negative ground speed invariant across all tests
        log.record("F13-NonNegativeSpeed",
                   !std::isnan(globalMinSpeed) && globalMinSpeed >= 0.0f,
                   "Global minimum observed ground/forward speed = " + std::to_string(globalMinSpeed) + " m/s");
    }

    // =========================================================================
    // PART G: Zero-Teleport Closed HAAB Stand-to-Stand Circuit + Final GPWS Check
    // =========================================================================
    std::cout << "[AUDIT G] Zero-Teleport HAAB Stand-to-Stand Full Circuit & GPWS Check\n";
    {
        terrain.update(1800.0, -450.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1800.0, -450.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);

        Aircraft circ;
        DamageSystem circDmg;
        Autopilot circAp;
        IlsSystem circIls;
        Weather circWx;
        GpwsTrackerState circGpws;

        circWx.initialize();
        circWx.setAutoMode(false);
        circWx.setWeather(WeatherType::Cloudy, true);
        circIls.setPreset(1); // HAAB RWY 07R

        // Frame 0 ONLY: Cold-and-dark on HAAB Stand 4B (1800, -450)
        circ.resetEnginesAndFuel(false, 0.0f);
        circ.setGearDown(true, true);
        circ.setFlapNotch(0, true, true);
        circ.setSpeed(0.0f, false);
        circ.setParkingBrake(true);
        circ.setExteriorLights({ false, false, true, true, false, true });
        circ.setOrientation(glm::angleAxis(-glm::radians(180.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        circ.setPosition(glm::dvec3(1800.0, static_cast<double>(apronY) + 1.12, -450.0));
        circDmg.markParkedOnGround();
        circAp.reset(circ);
        circGpws.reset(true);

        // Start engines 1 & 2, turn on taxi lights, release parking brake
        circ.commandEngineStart(-1);
        for (int i = 0; i < 65; ++i) {
            circ.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
            circDmg.processFrame(col, circ, true, 0.05f);
        }
        circ.setParkingBrake(false);
        circ.setExteriorLights({ false, true, false, true, true, true });

        auto groundTaxiTo = [&](double tx, double tz, float targetSpd, int maxIter) -> bool {
            for (int i = 0; i < maxIter; ++i) {
                const glm::dvec3 p = circ.getWorldPosition();
                const double dist = std::hypot(tx - p.x, tz - p.z);
                if (dist < 18.0) return true;
                const float brg = bearingDegXZ(p.x, p.z, tx, tz);
                const float err = signedHeadingErrorDeg(brg, circ.getHeadingDegrees());
                FlightControlInput in;
                in.yaw = std::clamp(-err * 0.055f, -0.95f, 0.95f);
                const float cornerSpd = (std::abs(err) > 22.0f || dist < 45.0) ? std::min(targetSpd, 5.5f) : targetSpd;
                const float tgtThr = (circ.getSpeed() < cornerSpd - 1.0f) ? 0.14f : ((circ.getSpeed() > cornerSpd + 1.0f) ? 0.0f : 0.055f);
                in.throttle = std::clamp((tgtThr - circ.getThrottle()) * 4.0f, -1.0f, 1.0f);
                if (circ.getSpeed() > cornerSpd + 2.5f) in.brake = 0.45f;
                circ.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
                CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
                Collision::evaluateGpws(circ, col, terrain, city, circGpws, 0.05f);
                circDmg.processFrame(col, circ, true, 0.05f);
                terrain.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), false);
                city.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), terrain, 0.05f, false);
            }
            return false;
        };

        // 1. Taxi out Stand 4B -> Taxiway Alpha -> RWY 07R threshold (1340, -240)
        bool taxiOutOk = groundTaxiTo(1800.0, -339.0, 12.0f, 350) &&
                         groundTaxiTo(1340.0, -339.0, 16.0f, 950) &&
                         groundTaxiTo(1340.0, -240.0, 11.0f, 450);
        for (int i = 0; i < 120; ++i) {
            const float err = signedHeadingErrorDeg(90.0f, circ.getHeadingDegrees());
            FlightControlInput in;
            in.yaw = std::clamp(-err * 0.06f, -0.85f, 0.85f);
            in.throttle = (circ.getThrottle() > 0.0f) ? -1.0f : 0.0f;
            circ.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
            CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
            circDmg.processFrame(col, circ, true, 0.05f);
            if (angularDiffDeg(circ.getHeadingDegrees(), 90.0f) < 2.0f && circ.getSpeed() < 6.0f) break;
        }

        // 2. Takeoff & climbout on RWY 07R
        circ.setExteriorLights({ true, false, false, true, true, true });
        circ.setFlapNotch(1, false, false);
        bool rotatedOff = false;
        for (int i = 0; i < 360; ++i) {
            const glm::dvec3 p = circ.getWorldPosition();
            FlightControlInput in;
            in.throttle = 1.0f;
            if (circDmg.isGrounded()) {
                const float zCorr = std::clamp(static_cast<float>(-240.0 - p.z) * 0.35f, -8.0f, 8.0f);
                const float err = signedHeadingErrorDeg(90.0f + zCorr, circ.getHeadingDegrees());
                in.yaw = std::clamp(-err * 0.05f, -0.45f, 0.45f);
            }
            if (circ.getSpeed() >= 72.0f && circ.getPitchDegrees() < 11.5f) {
                in.pitch = 0.55f;
            }
            circ.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
            CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
            Collision::evaluateGpws(circ, col, terrain, city, circGpws, 0.05f);
            circDmg.processFrame(col, circ, true, 0.05f);
            terrain.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), false);
            city.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), terrain, 0.05f, false);
            if (!circDmg.isGrounded() && col.aglAltitude > 28.0f) {
                rotatedOff = true;
                break;
            }
        }
        circ.toggleGear(); // Gear UP
        circ.setFlapNotch(0, false, false);

        // 3. Continuous Autopilot Circuit through Downwind -> Base -> Initial Final Intercept (0 teleports!)
        auto flyApLegTo = [&](double wx, double wz, float targetAltM, float targetKts, float reachDistM, int maxSteps) -> bool {
            for (int i = 0; i < maxSteps; ++i) {
                const glm::dvec3 p = circ.getWorldPosition();
                const double dist = std::hypot(wx - p.x, wz - p.z);
                const float brg = bearingDegXZ(p.x, p.z, wx, wz);
                circAp.setTargetHeadingDeg(brg);
                circAp.setTargetAltitudeFt(targetAltM * 3.28084f);
                circAp.setTargetSpeedKts(targetKts);
                const float agl = static_cast<float>(p.y) - terrain.getHeightAt(p.x, p.z);
                bool d = false, em = false;
                const FlightControlInput cmd = circAp.update(circ, FlightControlInput{}, circDmg, true, false, agl, ApGuidanceSignals{}, 0.05f, d, em);
                circ.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
                CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
                Collision::evaluateGpws(circ, col, terrain, city, circGpws, 0.05f);
                circDmg.processFrame(col, circ, true, 0.05f);
                terrain.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), false);
                city.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), terrain, 0.05f, false);
                if (circDmg.isCrashed()) return false;
                if (dist < reachDistM) return true;
            }
            return false;
        };

        circAp.reset(circ);
        circAp.setMaster(true, circ);
        circAp.toggleSpeedHold(circ);
        const bool leg1 = flyApLegTo(3600.0, -450.0, 520.0f, 195.0f, 220.0f, 950);    // Departure climb
        const bool leg2 = leg1 && flyApLegTo(3600.0, -1450.0, 520.0f, 190.0f, 220.0f, 950); // Crosswind
        const bool leg3 = leg2 && flyApLegTo(-2150.0, -1450.0, 340.0f, 175.0f, 220.0f, 2400); // Downwind past 07R IAF
        const bool leg4 = leg3 && flyApLegTo(-2150.0, -240.0, rwY + 195.0f, 152.0f, 160.0f, 1200); // Base to 07R Final IAF

        // Align East onto HAAB 07R extended centerline before arming ILS APR
        if (leg4) {
            for (int i = 0; i < 240; ++i) {
                const glm::dvec3 p = circ.getWorldPosition();
                const float zCorr = std::clamp(static_cast<float>(-240.0 - p.z) * 0.25f, -15.0f, 15.0f);
                circAp.setTargetHeadingDeg(90.0f + zCorr);
                circAp.setTargetAltitudeFt((rwY + 185.0f) * 3.28084f);
                circAp.setTargetSpeedKts(145.0f);
                const float agl = static_cast<float>(p.y) - terrain.getHeightAt(p.x, p.z);
                bool d = false, em = false;
                const FlightControlInput cmd = circAp.update(circ, FlightControlInput{}, circDmg, true, false, agl, ApGuidanceSignals{}, 0.05f, d, em);
                circ.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
                CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
                circDmg.processFrame(col, circ, true, 0.05f);
                terrain.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), false);
                city.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), terrain, 0.05f, false);
                if (angularDiffDeg(circ.getHeadingDegrees(), 90.0f) < 8.0f && std::abs(p.z + 240.0) < 35.0) break;
            }
        }

        // 4. HAAB 07R ILS Approach, Gear/Flaps, Clean GPWS-Free Stabilized Final, & Touchdown
        circIls.update(circ, terrain, city, static_cast<float>(circ.getPosition().y) - rwY);
        circAp.toggleApproachMode(circIls.buildIlsGuidance().ilsLocValid);
        bool finalGpwsFalseAlarm = false;
        bool circTouchdown = false;
        LandingOutcome touchOutcome = LandingOutcome::None;
        double touchX = 0.0, touchZ = 0.0;
        for (int i = 0; i < 1600; ++i) {
            const float curAgl = static_cast<float>(circ.getPosition().y) - rwY;
            circIls.update(circ, terrain, city, curAgl);
            if (circ.getFlapNotch() < 1 && circ.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(1)) circ.stepFlaps(+1);
            if (circ.getFlapNotch() < 2 && circ.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(2)) circ.stepFlaps(+1);
            if (circ.getFlapNotch() < 3 && circ.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(3)) circ.stepFlaps(+1);
            if (!circ.isGearCommandedDown() && curAgl < 145.0f) circ.toggleGear();

            bool d = false, em = false;
            FlightControlInput cmd = circAp.update(circ, FlightControlInput{}, circDmg, true,
                                                   circDmg.isGrounded(), curAgl, circIls.buildIlsGuidance(), 0.05f, d, em);
            circ.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
            CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
            const GpwsWarningType gAlert = Collision::evaluateGpws(circ, col, terrain, city, circGpws, 0.05f);
            if (circ.isGearDown() && circ.getFlapNotch() >= 2 && circIls.getTelemetry().locCaptured &&
                circIls.getTelemetry().gsCaptured && gAlert != GpwsWarningType::None) {
                finalGpwsFalseAlarm = true;
            }
            circDmg.processFrame(col, circ, true, 0.05f);
            terrain.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), false);
            city.update(circ.getWorldPosition().x, circ.getWorldPosition().z, circ.getForward(), terrain, 0.05f, false);
            if (circDmg.isCrashed()) break;
            if (circDmg.isGrounded() && i > 15) {
                circTouchdown = true;
                touchOutcome = circDmg.getLandingOutcome();
                touchX = circ.getWorldPosition().x;
                touchZ = circ.getWorldPosition().z;
                break;
            }
        }

        // 5. Rollout braking to taxi speed -> vacate nearest cross-exit -> Taxiway Alpha -> Stand 4B -> Park & Shutdown
        for (int i = 0; i < 220; ++i) {
            FlightControlInput brkIn;
            brkIn.throttle = (circ.getThrottle() > 0.0f) ? -1.0f : 0.0f;
            brkIn.brake = (circ.getSpeed() > 11.0f) ? 0.85f : 0.0f;
            circ.update(brkIn, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
            CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
            circDmg.processFrame(col, circ, true, 0.05f);
            if (circ.getSpeed() <= 11.0f) break;
        }
        circ.setFlapNotch(0, false, false);
        circ.setExteriorLights({ false, true, false, true, true, true });

        // Select nearest HAAB cross-exit comfortably ahead of aircraft position { 1810, 2090, 2390, 2740 }
        const double curX = circ.getWorldPosition().x;
        double exitX = 2740.0;
        for (double ex : { 1810.0, 2090.0, 2390.0, 2740.0 }) {
            if (ex >= curX + 65.0) { exitX = ex; break; }
        }
        if (curX >= 2680.0) exitX = 2740.0;
        const bool vacStep1 = groundTaxiTo(exitX, -240.0, 14.0f, 700);
        const bool vacStep2 = vacStep1 && groundTaxiTo(exitX, -339.0, 11.0f, 500);
        const bool vacStep3 = vacStep2 && groundTaxiTo(1800.0, -339.0, 16.0f, 2400);
        const bool vacStep4 = vacStep3 && groundTaxiTo(1800.0, -450.0, 9.0f, 700);
        const bool vacatedRunway = vacStep4;

        // Brake to dead stop, set Parking Brake, Parking Lights ON, Engines 1 & 2 OFF
        for (int i = 0; i < 200; ++i) {
            FlightControlInput brkIn;
            brkIn.throttle = (circ.getThrottle() > 0.0f) ? -1.0f : 0.0f;
            brkIn.brake = 1.0f;
            circ.update(brkIn, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
            CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
            circDmg.processFrame(col, circ, true, 0.05f);
            if (circ.isGroundStopped() && circ.getSpeed() == 0.0f) break;
        }
        circ.setParkingBrake(true);
        circ.setExteriorLights({ false, false, true, true, false, true });
        circ.commandEngineShutdown(-1);
        for (int i = 0; i < 85; ++i) {
            circ.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, circDmg.getFlightModifiers());
            CollisionResult col = Collision::resolveWorldCollision(circ, terrain, city, true);
            circDmg.processFrame(col, circ, true, 0.05f);
        }

        float endSurfY = 42.0f;
        const SurfaceType endSurf = city.classifySurfaceAt(circ.getWorldPosition().x, circ.getWorldPosition().z, terrain, endSurfY);
        log.record("G01-ClosedHaabCircuit",
                   taxiOutOk && rotatedOff && leg4 && circTouchdown &&
                       touchOutcome == LandingOutcome::SuccessfulRunwayLanding &&
                       circDmg.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding &&
                       circDmg.getHealthPercent() >= 99.9f,
                   "Zero-teleport Stand->07R->Circuit->ILS Landing at (" +
                       std::to_string(static_cast<int>(touchX)) + "," + std::to_string(static_cast<int>(touchZ)) +
                       ") out=" + std::to_string(static_cast<int>(touchOutcome)) + "/" +
                       std::to_string(static_cast<int>(circDmg.getLandingOutcome())) +
                       " HP=" + std::to_string(static_cast<int>(circDmg.getHealthPercent())) +
                       " cause='" + circDmg.getCrashReason() + "'");
        log.record("G02-CleanFinalGpws",
                   !finalGpwsFalseAlarm && circTouchdown,
                   "Zero false GPWS alerts during stabilized ILS 07R approach");
        log.record("G03-ReturnParkShutdown",
                   vacatedRunway && endSurf == SurfaceType::AirportApron &&
                       circ.isParkingBrakeEngaged() && circ.isGroundStopped() && circ.getSpeed() == 0.0f &&
                       circ.getEngine(0).state == EngineLifecycleState::Off &&
                       circ.getEngine(1).state == EngineLifecycleState::Off,
                   "Vacated RWY 07R (ex=" + std::to_string(static_cast<int>(exitX)) +
                       ", steps=" + std::to_string(vacStep1) + std::to_string(vacStep2) +
                       std::to_string(vacStep3) + std::to_string(vacStep4) +
                       ", end=(" + std::to_string(static_cast<int>(circ.getWorldPosition().x)) + "," +
                       std::to_string(static_cast<int>(circ.getWorldPosition().z)) +
                       "), surf=" + std::to_string(static_cast<int>(endSurf)) +
                       ", spd=" + std::to_string(circ.getSpeed()) + ")");
    }

    std::cout << "==================== AUDIT SUMMARY: " << log.passed << " PASSED, " << log.failed
              << " FAILED ====================\n\n";
    return log.failed == 0;
}

bool runA320Verification(Terrain& terrain, City& city) {
    AuditLog log;
    std::cout << "\n==================== AIRBUS A320NEO AIRCRAFT-SPECIFIC VERIFICATION ====================\n";

    const AircraftEntry* entry = AircraftCatalog::find("a320");
    if (!entry || !entry->modelAvailable) {
        std::cerr << "[A320 Verify] A320neo catalog entry or model is missing.\n";
        return false;
    }
    const AircraftSpec spec = entry->spec;
    const float rwYFallback = terrain.getHeightAt(1800.0, -240.0) + 0.10f;
    terrain.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    float apronY = 42.0f;
    const SurfaceType apronSurf = city.classifySurfaceAt(1800.0, -450.0, terrain, apronY);
    const RunwayDescriptor haabRw = city.queryNearestRunway(2000.0, -240.0, terrain);
    const float rwY = haabRw.valid ? haabRw.surfaceY : rwYFallback;

    // Step helper: optional world collision + damage processing (keeps grounded state honest).
    auto stepAir = [](Aircraft& p, const FlightControlInput& in, int steps) {
        for (int i = 0; i < steps; ++i) p.update(in, 0.05f);
    };
    auto stepWorld = [&](Aircraft& p, DamageSystem& d, const FlightControlInput& in, int steps) {
        for (int i = 0; i < steps; ++i) {
            p.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
        }
    };

    // 01. Catalog spec + real A320neo OBJ model
    {
        Aircraft p;
        p.applySpec(spec, true);
        const bool loaded = p.loadModel(spec.modelPath);
        const bool ok = loaded && p.hasModel() && p.getTriangleCount() > 40000 && p.getSectionCount() >= 18 &&
                        spec.engineCount == 2 && spec.engineKind == EngineKind::Turbofan &&
                        spec.cockpitStyle == CockpitStyle::Airbus && spec.retractableGear && spec.flaps &&
                        spec.autopilot && spec.autothrottle && spec.ils && spec.gpws &&
                        std::abs(spec.maxSpeedMps - 248.0f) < 0.1f && std::abs(spec.massKg - 70000.0f) < 1.0f;
        log.record("A320-01-SpecModel", ok,
                   "spec id='" + spec.id + "' model=" + std::to_string(p.getTriangleCount()) + " tris, " +
                       std::to_string(p.getSectionCount()) + " material sections, 2 turbofans, style=Airbus, max " +
                       std::to_string(static_cast<int>(spec.maxSpeedMps)) + " m/s, mass " +
                       std::to_string(static_cast<int>(spec.massKg)) + " kg");
    }

    // 02. Engine startup (left, then right) on the HAAB apron
    {
        Aircraft p;
        p.applySpec(spec, true);
        DamageSystem d;
        p.resetEnginesAndFuel(false, 0.0f);
        p.setGearDown(true, true);
        p.setFlapNotch(0, true, true);
        p.setSpeed(0.0f, false);
        p.setOrientation(glm::angleAxis(-glm::radians(180.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1800.0, static_cast<double>(apronY) + 1.12, -450.0));
        d.markParkedOnGround();
        const float fuel0 = p.getFuelKg();
        const bool cold = p.getRunningEngineCount() == 0 && apronSurf == SurfaceType::AirportApron;
        const bool leftCmd = p.commandEngineStart(0);
        stepWorld(p, d, FlightControlInput{}, 50);
        const bool leftOnly = leftCmd && p.getEngine(0).state == EngineLifecycleState::Running &&
                              p.getEngine(1).state == EngineLifecycleState::Off && p.getRunningEngineCount() == 1;
        const bool rightCmd = p.commandEngineStart(1);
        stepWorld(p, d, FlightControlInput{}, 50);
        const bool bothRun = rightCmd && p.getRunningEngineCount() == 2 &&
                             p.getEngine(0).state == EngineLifecycleState::Running &&
                             p.getEngine(1).state == EngineLifecycleState::Running;
        const bool fuelBurn = p.getFuelKg() < fuel0 && p.getFuelFlowKgPerHr() > 0.0f;
        log.record("A320-02-EngineStart", cold && leftOnly && bothRun && fuelBurn && d.getHealthPercent() >= 99.9f,
                   "cold=" + std::to_string(cold) + " leftOnly=" + std::to_string(leftOnly) + " bothRun=" +
                       std::to_string(bothRun) + " spool=" + std::to_string(p.getEngine(0).spool01) + " fuelBurn=" +
                       std::to_string(fuelBurn) + " fuel=" + std::to_string(static_cast<int>(p.getFuelKg())) + " kg");
    }

    // 03. Throttle response on HAAB RWY 07R
    {
        terrain.update(1400.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1400.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        p.applySpec(spec, true);
        DamageSystem d;
        p.resetEnginesAndFuel(true, 0.95f);
        p.setGearDown(true, true);
        p.setParkingBrake(false);
        p.setFlapNotch(0, true, true);
        p.setSpeed(0.0f, false);
        p.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1230.0, static_cast<double>(rwY) + 1.12, -240.0));
        d.markParkedOnGround();
        p.setThrottle(0.0f);
        stepWorld(p, d, FlightControlInput{}, 20);
        const float idleSpeed = p.getSpeed();
        const float idleFlow = p.getFuelFlowKgPerHr();
        p.setThrottle(0.55f);
        stepWorld(p, d, FlightControlInput{}, 60);
        const float halfSpeed = p.getSpeed();
        const float halfFlow = p.getFuelFlowKgPerHr();
        p.setThrottle(1.0f);
        stepWorld(p, d, FlightControlInput{}, 60);
        const float fullSpeed = p.getSpeed();
        const float fullFlow = p.getFuelFlowKgPerHr();
        const bool ok = idleSpeed < 1.0f && halfSpeed > idleSpeed + 1.0f && fullSpeed > halfSpeed + 2.0f &&
                        halfFlow > idleFlow * 1.1f && fullFlow > halfFlow * 1.2f && d.getHealthPercent() >= 99.9f;
        log.record("A320-03-Throttle", ok,
                   "idle " + std::to_string(idleSpeed) + " -> 55% " + std::to_string(halfSpeed) + " -> 100% " +
                       std::to_string(fullSpeed) + " m/s; fuel flow " + std::to_string(static_cast<int>(idleFlow)) + " / " +
                       std::to_string(static_cast<int>(halfFlow)) + " / " + std::to_string(static_cast<int>(fullFlow)) + " kg/h");
    }

    // 04. Landing gear retract + extend
    {
        Aircraft p;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.85f);
        p.setGearDown(true, true);
        p.setPosition(glm::dvec3(0.0, 900.0, 0.0));
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setSpeed(115.0f, true);
        const bool startDown = p.getGearDeploymentState() == GearDeploymentState::Down;
        p.toggleGear();
        bool sawMoving = false;
        for (int i = 0; i < 90 && p.getGearDeploymentState() != GearDeploymentState::Up; ++i) {
            if (p.getGearDeploymentState() == GearDeploymentState::Moving) sawMoving = true;
            p.update(FlightControlInput{}, 0.05f);
        }
        const bool retracted = sawMoving && p.getGearDeploymentState() == GearDeploymentState::Up && !p.isGearDown();
        p.toggleGear();
        bool sawMoving2 = false;
        for (int i = 0; i < 90 && p.getGearDeploymentState() != GearDeploymentState::Down; ++i) {
            if (p.getGearDeploymentState() == GearDeploymentState::Moving) sawMoving2 = true;
            p.update(FlightControlInput{}, 0.05f);
        }
        const bool extended = sawMoving2 && p.getGearDeploymentState() == GearDeploymentState::Down && p.isGearDown();
        log.record("A320-04-Gear", startDown && retracted && extended,
                   "down=" + std::to_string(startDown) + " retract=" + std::to_string(retracted) +
                       " extend=" + std::to_string(extended) + " progress=" + std::to_string(p.getGearDeployProgress()));
    }

    // 05. All four flap notches + overspeed protection
    {
        Aircraft p;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.80f);
        p.setGearDown(true, true);
        p.setPosition(glm::dvec3(0.0, 800.0, 0.0));
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setFlapNotch(0, true, true);
        p.setSpeed(72.0f, true);
        std::string angles = "0";
        bool flapOk = true;
        float prevAngle = 0.0f;
        for (int n = 1; n <= 3; ++n) {
            const bool accepted = p.setFlapNotch(n, false, false);
            for (int i = 0; i < 80; ++i) p.update(FlightControlInput{}, 0.05f);
            const float a = p.getFlapAngleDegrees();
            angles += " -> " + std::to_string(static_cast<int>(std::lround(a)));
            flapOk = flapOk && accepted && p.getFlapNotch() == n && a > prevAngle + 4.0f &&
                     std::abs(a - p.getTargetFlapDegrees()) < 1.5f;
            prevAngle = a;
        }
        // Overspeed block: high speed retract to 0, then request notch 3 (must be blocked)
        const float vfe3 = Aircraft::getFlapMaxSafeSpeedMps(3);
        p.setSpeed(vfe3 + 30.0f, true);
        p.setFlapNotch(0, false, false);
        for (int i = 0; i < 120; ++i) p.update(FlightControlInput{}, 0.05f);
        const bool notch0 = p.getFlapNotch() == 0;
        const bool req = p.setFlapNotch(3, false, false);
        const bool blocked = !req || p.getFlapNotch() == 0;
        for (int i = 0; i < 20; ++i) p.update(FlightControlInput{}, 0.05f);
        const bool stayed = p.getFlapNotch() == 0;
        log.record("A320-05-Flaps", flapOk && notch0 && blocked && stayed,
                   "notches 0->1->2->3 angles " + angles + " deg; VFE3=" +
                       std::to_string(static_cast<int>(vfe3)) + " m/s; overspeed block=" + std::to_string(blocked && stayed));
    }

    // 06. Ailerons, elevator and rudder response (in flight)
    {
        Aircraft e;
        e.applySpec(spec, true);
        e.resetEnginesAndFuel(true, 0.85f);
        e.setPosition(glm::dvec3(0.0, 700.0, 0.0));
        e.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        e.setSpeed(125.0f, true);
        FlightControlInput pitchIn;
        pitchIn.pitch = 0.65f;
        stepAir(e, pitchIn, 6);
        const float elevDefl = e.getElevatorDeflectionDeg();
        stepAir(e, pitchIn, 24);
        const float pitchGain = e.getPitchDegrees();
        const bool elevOk = std::abs(elevDefl) > 2.0f && pitchGain > 3.0f;

        Aircraft a;
        a.applySpec(spec, true);
        a.resetEnginesAndFuel(true, 0.85f);
        a.setPosition(glm::dvec3(0.0, 700.0, 0.0));
        a.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        a.setSpeed(125.0f, true);
        FlightControlInput rollIn;
        rollIn.roll = 0.65f;
        stepAir(a, rollIn, 6);
        const float ailDefl = a.getAileronDeflectionDeg();
        stepAir(a, rollIn, 24);
        const float rollGain = a.getRollDegrees();
        const bool aileronOk = std::abs(ailDefl) > 2.0f && std::abs(rollGain) > 6.0f;

        Aircraft r;
        r.applySpec(spec, true);
        r.resetEnginesAndFuel(true, 0.85f);
        r.setPosition(glm::dvec3(0.0, 700.0, 0.0));
        r.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        r.setSpeed(125.0f, true);
        const float hdg0 = r.getHeadingDegrees();
        FlightControlInput yawIn;
        yawIn.yaw = 0.65f;
        stepAir(r, yawIn, 6);
        const float rudDefl = r.getRudderDeflectionDeg();
        stepAir(r, yawIn, 24);
        const float yawGain = angularDiffDeg(r.getHeadingDegrees(), hdg0);
        const bool rudderOk = std::abs(rudDefl) > 2.0f && yawGain > 2.0f;

        log.record("A320-06-Elevator", elevOk, "deflection " + std::to_string(elevDefl) + " deg -> pitch " +
                                                    std::to_string(pitchGain) + " deg");
        log.record("A320-07-Aileron", aileronOk, "deflection " + std::to_string(ailDefl) + " deg -> roll " +
                                                     std::to_string(rollGain) + " deg");
        log.record("A320-08-Rudder", rudderOk, "deflection " + std::to_string(rudDefl) + " deg -> heading change " +
                                                    std::to_string(yawGain) + " deg");
    }

    // 09. Exterior + cockpit warning lights and telemetry
    {
        Aircraft p;
        p.applySpec(spec, true);
        DamageSystem d;
        p.setGearDown(true, true);
        p.resetEnginesAndFuel(true, 0.6f);
        p.setPosition(glm::dvec3(1800.0, static_cast<double>(apronY) + 1.12, -450.0));
        p.setSpeed(0.0f, false);
        d.markParkedOnGround();
        AircraftExteriorLights l{};
        l.landingLights = false;
        l.taxiLights = false;
        l.parkingLights = false;
        l.navLights = false;
        l.strobeLights = false;
        l.beaconLight = false;
        p.setExteriorLights(l);
        bool toggleOk = true;
        // toggle*() returns the NEW state, so "on" checks the state and "off" checks its negation.
        toggleOk = toggleOk && p.toggleLandingLights() && p.isLandingBeamActive();
        toggleOk = toggleOk && !p.toggleLandingLights() && !p.isLandingBeamActive();
        toggleOk = toggleOk && p.toggleLandingLights() && p.isLandingBeamActive();
        toggleOk = toggleOk && p.toggleTaxiLights() && p.isTaxiBeamActive();
        toggleOk = toggleOk && !p.toggleTaxiLights() && !p.isTaxiBeamActive();
        toggleOk = toggleOk && p.toggleParkingLights() && p.getExteriorLights().parkingLights;
        toggleOk = toggleOk && p.toggleNavLights() && p.getExteriorLights().navLights;
        toggleOk = toggleOk && p.toggleStrobeLights() && p.getExteriorLights().strobeLights;
        toggleOk = toggleOk && p.toggleBeaconLight() && p.getExteriorLights().beaconLight;
        const AircraftExteriorLights& fin = p.getExteriorLights();
        const bool finalState = fin.landingLights && !fin.taxiLights && fin.parkingLights && fin.navLights && fin.strobeLights && fin.beaconLight;
        float strobeMax = 0.0f, strobeMin = 10.0f;
        int strobeBright = 0;
        float beaconMax = 0.0f, beaconMin = 10.0f;
        for (int s = 0; s < 200; ++s) {
            const float t = static_cast<float>(s) * 0.02f;
            const float sf = Aircraft::computeStrobeFlash(t);
            const float bp = Aircraft::computeBeaconPulse(t);
            strobeMax = std::max(strobeMax, sf);
            strobeMin = std::min(strobeMin, sf);
            if (sf > 0.5f) ++strobeBright;
            beaconMax = std::max(beaconMax, bp);
            beaconMin = std::min(beaconMin, bp);
        }
        const bool pulseOk = strobeMax > 0.85f && strobeMin < 0.01f && strobeBright > 4 && strobeBright < 60 &&
                             beaconMax > 0.85f && beaconMin < 0.15f;
        CockpitTelemetry ct = Cockpit::buildTelemetry(p, FlightControlInput{}, d, 0.0f, false, false, true, 0.0f, 0.0f, 0.0f, 0.7f, false);
        const bool telOk = ct.cockpitStyle == CockpitStyle::Airbus && ct.engineCount == 2 &&
                           ct.extLights.landingLights && ct.extLights.taxiLights == fin.taxiLights &&
                           ct.extLights.parkingLights && ct.extLights.navLights && ct.extLights.strobeLights && ct.extLights.beaconLight;
        log.record("A320-09-Lights", toggleOk && finalState && pulseOk && telOk,
                   "6 light circuits toggle=" + std::to_string(toggleOk) + " final=" + std::to_string(finalState) +
                       " pulse=" + std::to_string(pulseOk) + " tel=" + std::to_string(telOk) + " [L=" +
                       std::to_string(ct.extLights.landingLights) + " T=" + std::to_string(ct.extLights.taxiLights) +
                       " P=" + std::to_string(ct.extLights.parkingLights) + " N=" + std::to_string(ct.extLights.navLights) +
                       " S=" + std::to_string(ct.extLights.strobeLights) + " B=" + std::to_string(ct.extLights.beaconLight) +
                       " engines=" + std::to_string(ct.engineCount) + " style=" + std::to_string(static_cast<int>(ct.cockpitStyle)) +
                       "]; strobe flash " + std::to_string(strobeBright) + "/200; beacon [" +
                       std::to_string(beaconMin) + ".." + std::to_string(beaconMax) + "]");
    }

    // 10. Autopilot / FCU targets: HDG + V/S + SPEED capture, ALT hold, manual override, bug adjust
    {
        Aircraft p;
        DamageSystem d;
        Autopilot ap;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.90f);
        p.setGearDown(false, true);
        p.setPosition(glm::dvec3(0.0, 700.0, 0.0));
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setSpeed(118.0f, true);
        ap.reset(p);
        ap.setMaster(true, p);
        ap.toggleSpeedHold(p);
        ap.setTargetSpeedKts(205.0f);
        ap.setTargetHeadingDeg(35.0f);
        ap.toggleVerticalSpeedHold();
        ap.setTargetVsFpm(1000.0f);
        bool disc = false, emerg = false;
        for (int i = 0; i < 500; ++i) {
            const FlightControlInput cmd = ap.update(p, FlightControlInput{}, d, true, false, 700.0f, ApGuidanceSignals{}, 0.05f, disc, emerg);
            p.update(cmd, 0.05f);
        }
        const float vsFpm = p.getVelocity().y * 196.85f;
        const float spdKts = p.getSpeed() * 1.94384f;
        const float hdgErr = angularDiffDeg(p.getHeadingDegrees(), 35.0f);
        const bool fcuTargets = ap.getState().targetSpeedKts == 205.0f && ap.getState().targetHeadingDeg == 35.0f &&
                                ap.getState().targetAltitudeFt == 3000.0f && ap.getState().targetVsFpm == 1000.0f;
        const bool capture = ap.isEngaged() && ap.getState().lateral == ApLateralMode::HeadingHold &&
                             ap.getState().vertical == ApVerticalMode::VerticalSpeed && hdgErr < 8.0f &&
                             std::abs(vsFpm - 1000.0f) < 300.0f && std::abs(spdKts - 205.0f) < 16.0f;
        log.record("A320-10-ApHdgVsSpd", capture,
                   "hdg " + std::to_string(p.getHeadingDegrees()) + " (target 035, err " + std::to_string(hdgErr) +
                       " deg), V/S " + std::to_string(static_cast<int>(vsFpm)) + " fpm, speed " +
                       std::to_string(static_cast<int>(spdKts)) + " kt");
        // Altitude hold at 3500 ft
        ap.setTargetAltitudeFt(3500.0f);
        ap.toggleAltitudeHold(p);
        ap.setTargetAltitudeFt(3500.0f);
        for (int i = 0; i < 600; ++i) {
            const FlightControlInput cmd = ap.update(p, FlightControlInput{}, d, true, false, 700.0f, ApGuidanceSignals{}, 0.05f, disc, emerg);
            p.update(cmd, 0.05f);
        }
        const float altFt = static_cast<float>(p.getPosition().y) * 3.28084f;
        const bool altHold = ap.isEngaged() && ap.getState().vertical == ApVerticalMode::AltitudeHold &&
                             std::abs(altFt - 3500.0f) < 90.0f;
        // Manual stick override disconnect + FCU bug adjustment
        FlightControlInput stick;
        stick.roll = 0.8f;
        bool overrideDisc = false, overrideEmerg = false;
        for (int i = 0; i < 4; ++i) {
            disc = false;
            emerg = false;
            ap.update(p, stick, d, true, false, 700.0f, ApGuidanceSignals{}, 0.03f, disc, emerg);
            if (disc) overrideDisc = true;
            if (emerg) overrideEmerg = true;
        }
        const bool overrideOk = !ap.isEngaged() && overrideDisc && !overrideEmerg;
        ap.reset(p);
        ap.setTargetSpeedKts(240.0f);
        ap.setTargetHeadingDeg(270.0f);
        ap.setTargetAltitudeFt(5000.0f);
        ap.setTargetVsFpm(-700.0f);
        ap.setSelectedBug(ApBugSelect::Altitude);
        ap.adjustSelectedBug(+1);
        const bool fcuStepOk = std::abs(ap.getState().targetAltitudeFt - 5200.0f) < 0.1f &&
                               ap.getState().targetSpeedKts == 240.0f && ap.getState().targetHeadingDeg == 270.0f &&
                               ap.getState().targetVsFpm == -700.0f;
        log.record("A320-11-ApAltHold", altHold, "altitude " + std::to_string(static_cast<int>(altFt)) + " ft (target 3500)");
        log.record("A320-12-ApOverrideFcu", overrideOk && fcuStepOk,
                   "manual override disconnect=" + std::to_string(overrideOk) + " FCU target set/step=" + std::to_string(fcuStepOk));
    }

    // 11. Takeoff, climb and cruise on HAAB RWY 07R
    {
        terrain.update(1600.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1600.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        DamageSystem d;
        Autopilot ap;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.97f);
        p.setGearDown(true, true);
        p.setFlapNotch(1, true, true);
        p.setParkingBrake(false);
        p.setSpeed(0.0f, false);
        p.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1225.0, static_cast<double>(rwY) + 1.12, -240.0));
        d.markParkedOnGround();
        bool lifted = false;
        float liftoffSpd = 0.0f;
        float liftoffPitch = 0.0f;
        float hGround = -1.0f;
        for (int i = 0; i < 1200; ++i) {
            const glm::dvec3 pos = p.getWorldPosition();
            FlightControlInput in;
            in.throttle = 1.0f;
            if (d.isGrounded()) {
                const float zCorr = std::clamp(static_cast<float>(-240.0 - pos.z) * 0.35f, -8.0f, 8.0f);
                const float err = signedHeadingErrorDeg(90.0f + zCorr, p.getHeadingDegrees());
                in.yaw = std::clamp(-err * 0.05f, -0.45f, 0.45f);
            }
            if (p.getSpeed() >= 0.70f * 74.0f) {
                // Rotate to 11 deg pitch with the same pitch law the autopilot uses. The rotation
                // starts shortly before Vr because the nose needs ~0.5 s to come up while the
                // aircraft still accelerates, so wheels-off happens at about Vr.
                const float cmdVs = 0.19f * p.getSpeed();
                in.pitch = std::clamp((11.0f - p.getPitchDegrees()) * 0.075f + (cmdVs - p.getVelocity().y) * 0.024f -
                                          glm::degrees(p.getPitchRate()) * 0.012f, -0.65f, 0.65f);
            }
            p.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            // Height above the runway datum; hGround is the settled ground-roll height.
            const float hAboveRwy = static_cast<float>(p.getPosition().y) - rwY;
            if (hGround < 0.0f) hGround = hAboveRwy;
            if (!lifted && hAboveRwy > hGround + 1.0f) {
                lifted = true;
                liftoffSpd = p.getSpeed();
                liftoffPitch = p.getPitchDegrees();
            }
            if (lifted && hAboveRwy > hGround + 12.0f) break;
        }
        // Gear up, flaps up, then automatic climb
        p.toggleGear();
        for (int i = 0; i < 100 && p.getGearDeploymentState() != GearDeploymentState::Up; ++i) p.update(FlightControlInput{}, 0.05f);
        const bool gearClean = p.getGearDeploymentState() == GearDeploymentState::Up;
        p.setFlapNotch(0, false, false);
        ap.reset(p);
        ap.setMaster(true, p);
        ap.toggleSpeedHold(p);
        ap.setTargetSpeedKts(205.0f);
        ap.setTargetHeadingDeg(90.0f);
        ap.toggleVerticalSpeedHold();
        ap.setTargetVsFpm(2000.0f);
        const float climbStartAlt = static_cast<float>(p.getPosition().y);
        const float cruiseAltFt = 2500.0f;
        const float cruiseAltM = cruiseAltFt * 0.3048f;
        bool ad = false, ae = false;
        float peakClimbFpm = 0.0f;
        for (int i = 0; i < 2200; ++i) {
            const float pAgl = static_cast<float>(p.getPosition().y) - static_cast<float>(terrain.getHeightAt(p.getWorldPosition().x, p.getWorldPosition().z));
            const FlightControlInput cmd = ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), pAgl, ApGuidanceSignals{}, 0.05f, ad, ae);
            p.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            peakClimbFpm = std::max(peakClimbFpm, p.getVelocity().y * 196.85f);
            if (static_cast<float>(p.getPosition().y) >= cruiseAltM - 12.0f) break;
        }
        const float climbGain = static_cast<float>(p.getPosition().y) - climbStartAlt;
        const bool climbOk = lifted && gearClean && ap.isEngaged() && !d.isCrashed() && climbGain > 500.0f &&
                             static_cast<float>(p.getPosition().y) >= cruiseAltM - 60.0f;
        // Level cruise at 2500 ft, 205 kt for 30 s
        ap.toggleAltitudeHold(p);
        ap.setTargetAltitudeFt(cruiseAltFt);
        float maxAltErr = 0.0f, minSpdKts = 999.0f, maxSpdKts = 0.0f;
        for (int i = 0; i < 600; ++i) {
            const float pAgl = static_cast<float>(p.getPosition().y) - terrain.getHeightAt(p.getWorldPosition().x, p.getWorldPosition().z);
            const FlightControlInput cmd = ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), pAgl, ApGuidanceSignals{}, 0.05f, ad, ae);
            p.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            if (i > 250) {
                maxAltErr = std::max(maxAltErr, std::abs(static_cast<float>(p.getPosition().y) * 3.28084f - cruiseAltFt));
                const float kts = p.getSpeed() * 1.94384f;
                minSpdKts = std::min(minSpdKts, kts);
                maxSpdKts = std::max(maxSpdKts, kts);
            }
        }
        const bool cruiseOk = ap.isEngaged() && !d.isCrashed() && maxAltErr < 90.0f && minSpdKts > 185.0f && maxSpdKts < 228.0f;
        log.record("A320-13-TakeoffClimb", climbOk,
                   "liftoff at " + std::to_string(liftoffSpd) + " m/s / " + std::to_string(liftoffPitch) +
                       " deg; gear up=" + std::to_string(gearClean) + "; climb " + std::to_string(static_cast<int>(climbGain)) +
                       " m at peak " + std::to_string(static_cast<int>(peakClimbFpm)) + " fpm");
        log.record("A320-14-Cruise", cruiseOk,
                   "2500 ft / 205 kt for 30 s: max alt error " + std::to_string(static_cast<int>(maxAltErr)) + " ft, speed " +
                       std::to_string(static_cast<int>(minSpdKts)) + "-" + std::to_string(static_cast<int>(maxSpdKts)) + " kt");
    }

    // 12. ILS approach, gear/flap configuration, touchdown, rollout and shutdown at HAAB RWY 07R
    {
        terrain.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        DamageSystem d;
        Autopilot ap;
        IlsSystem ils;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.70f);
        p.setGearDown(false, true);
        p.setFlapNotch(0, true, true);
        p.setOrientation(glm::angleAxis(-glm::radians(76.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        const float appStartX = -1100.0f;
        const float appStartY = rwY + (1510.0f - appStartX) * std::tan(glm::radians(3.0f)) + 6.0f;
        p.setPosition(glm::dvec3(static_cast<double>(appStartX), static_cast<double>(appStartY), -330.0));
        p.setSpeed(102.0f, true);
        ils.setPreset(1); // HAAB 07R
        ils.update(p, terrain, city, appStartY - rwY);
        ap.reset(p);
        ap.setMaster(true, p);
        ap.toggleSpeedHold(p);
        ap.setTargetSpeedKts(145.0f);
        const bool armed = ap.toggleApproachMode(ils.buildIlsGuidance().ilsLocValid);
        bool locCaptured = false, gsCaptured = false, flapsFull = false, gearDown = false, touchdown = false, discOnTouch = false;
        float touchZ = 0.0f, touchSpdKts = 0.0f;
        for (int i = 0; i < 1800; ++i) {
            const float dt = 0.05f;
            const float curAgl = static_cast<float>(p.getPosition().y) - rwY;
            ils.update(p, terrain, city, curAgl);
            const IlsTelemetry& it = ils.getTelemetry();
            if (it.locCaptured) locCaptured = true;
            if (it.gsCaptured) gsCaptured = true;
            if (p.getFlapNotch() < 1 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(1)) p.stepFlaps(+1);
            if (p.getFlapNotch() < 2 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(2)) p.stepFlaps(+1);
            if (p.getFlapNotch() < 3 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(3)) p.stepFlaps(+1);
            if (p.getFlapNotch() == 3 && std::abs(p.getFlapAngleDegrees() - 30.0f) < 0.6f) flapsFull = true;
            if (!p.isGearCommandedDown() && curAgl < 115.0f) p.toggleGear();
            if (p.getGearDeploymentState() == GearDeploymentState::Down) gearDown = true;
            bool disc = false, emerg = false;
            FlightControlInput cmd = ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), curAgl, ils.buildIlsGuidance(), dt, disc, emerg);
            if (disc && d.isGrounded()) discOnTouch = true;
            p.update(cmd, dt, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, dt);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, dt, false);
            if (d.isCrashed()) break;
            if (d.isGrounded() && i > 10) {
                touchdown = true;
                touchZ = static_cast<float>(p.getWorldPosition().z);
                touchSpdKts = d.getTouchdownSpeedKts();
                const float postAgl = col.aglAltitude;
                ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), postAgl, ils.buildIlsGuidance(), dt, disc, emerg);
                if (disc || !ap.isEngaged()) discOnTouch = true;
                break;
            }
        }
        const LandingOutcome touchOutcome = d.getLandingOutcome();
        log.record("A320-15-IlsApproach", armed && locCaptured && gsCaptured && flapsFull && gearDown,
                   "APR armed=" + std::to_string(armed) + " LOC=" + std::to_string(locCaptured) + " GS=" +
                       std::to_string(gsCaptured) + " flaps30=" + std::to_string(flapsFull) + " gearDown=" + std::to_string(gearDown));
        log.record("A320-16-Touchdown",
                   touchdown && discOnTouch && touchOutcome == LandingOutcome::SuccessfulRunwayLanding &&
                       std::abs(touchZ + 240.0f) < 22.0f,
                   "touchdown z=" + std::to_string(static_cast<int>(touchZ)) + " (centerline -240), speed " +
                       std::to_string(static_cast<int>(touchSpdKts)) + " kt, outcome=" +
                       std::to_string(static_cast<int>(touchOutcome)) + " AP disconnect on touchdown=" + std::to_string(discOnTouch));
        // Rollout braking, engine shutdown and parked stability check
        bool stoppedOnRunway = false;
        float preBrakeSpeed = 0.0f;
        for (int i = 0; i < 420; ++i) {
            FlightControlInput brk;
            brk.throttle = (p.getThrottle() > 0.0f) ? -1.0f : 0.0f;
            brk.brake = 1.0f;
            p.update(brk, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            if (preBrakeSpeed == 0.0f && p.getSpeed() > 0.0f) preBrakeSpeed = p.getSpeed();
            if (p.isGroundStopped() && p.getSpeed() == 0.0f && col.surfaceType == SurfaceType::AirportRunway) {
                stoppedOnRunway = true;
                break;
            }
        }
        p.commandEngineShutdown(-1);
        bool parkedSafe = true;
        for (int i = 0; i < 90; ++i) {
            p.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            if (col.verticalSinkRate > 0.25f || p.getSpeed() > 0.001f) parkedSafe = false;
            d.processFrame(col, p, true, 0.05f);
        }
        const bool off = p.getEngine(0).state == EngineLifecycleState::Off && p.getEngine(1).state == EngineLifecycleState::Off;
        log.record("A320-17-RolloutShutdown",
                   stoppedOnRunway && parkedSafe && off && p.getFuelFlowKgPerHr() < 0.01f &&
                       d.getHealthPercent() >= 99.9f && d.getGearStatus() == GearStatus::Intact && !d.isCrashed() &&
                       d.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding,
                   "braked " + std::to_string(static_cast<int>(preBrakeSpeed)) + " m/s to 0 on RWY 07R, engines OFF, 4.5 s parked stable, HP=" +
                       std::to_string(static_cast<int>(d.getHealthPercent())) + ", gear intact=" +
                       std::to_string(d.getGearStatus() == GearStatus::Intact));
    }

    // 13. Cockpit eye point and FCU/telemetry snapshot
    {
        Aircraft p;
        p.applySpec(spec, true);
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setPosition(glm::dvec3(0.0, 600.0, 0.0));
        const glm::dvec3 eye = p.getCockpitWorldPosition() - p.getWorldPosition();
        const bool eyeOk = std::abs(eye.x - spec.cockpitEyeLocal.x) < 0.01 &&
                           std::abs(eye.y - spec.cockpitEyeLocal.y) < 0.01 &&
                           std::abs(eye.z - spec.cockpitEyeLocal.z) < 0.01;
        DamageSystem d;
        CockpitTelemetry ct = Cockpit::buildTelemetry(p, FlightControlInput{}, d, 300.0f, false, false, true, 0.0f, 0.0f, 0.0f, 0.7f, false);
        AutopilotState st;
        st.master = true;
        st.lateral = ApLateralMode::HeadingHold;
        st.vertical = ApVerticalMode::VerticalSpeed;
        st.speedHold = true;
        st.targetSpeedKts = 250.0f;
        st.targetHeadingDeg = 90.0f;
        st.targetAltitudeFt = 5000.0f;
        st.targetVsFpm = 1000.0f;
        ct.apState = st;
        const CockpitWarningState cw = Cockpit::evaluateWarnings(ct);
        const bool fcuOk = ct.cockpitStyle == CockpitStyle::Airbus && ct.engineCount == 2 && ct.apState.master &&
                           ct.apState.targetSpeedKts == 250.0f && ct.apState.targetHeadingDeg == 90.0f &&
                           ct.apState.targetAltitudeFt == 5000.0f && ct.apState.targetVsFpm == 1000.0f;
        log.record("A320-18-CockpitEyeTelemetry", eyeOk && fcuOk,
                   "eye local (" + std::to_string(eye.x) + ", " + std::to_string(eye.y) + ", " + std::to_string(eye.z) +
                       ") = catalog; FCU targets passed to cockpit telemetry (style=" + std::to_string(static_cast<int>(ct.cockpitStyle)) +
                       "), warnings stall=" + std::to_string(cw.stall) + " overspeed=" + std::to_string(cw.overspeed));
    }

    std::cout << "==================== A320NEO VERIFY SUMMARY: " << log.passed << " PASSED, " << log.failed
              << " FAILED ====================\n\n";
    return log.failed == 0;
}

bool runC172Verification(Terrain& terrain, City& city) {
    AuditLog log;
    std::cout << "\n==================== CESSNA 172 SKYHAWK AIRCRAFT-SPECIFIC VERIFICATION ====================\n";

    const AircraftEntry* entry = AircraftCatalog::find("c172");
    if (!entry || !entry->modelAvailable) {
        std::cerr << "[C172 Verify] Cessna 172 catalog entry or model is missing.\n";
        return false;
    }
    const AircraftSpec spec = entry->spec;
    const float rwYFallback = terrain.getHeightAt(1800.0, -240.0) + 0.10f;
    terrain.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    float apronY = 42.0f;
    const SurfaceType apronSurf = city.classifySurfaceAt(1800.0, -450.0, terrain, apronY);
    const RunwayDescriptor haabRw = city.queryNearestRunway(2000.0, -240.0, terrain);
    const float rwY = haabRw.valid ? haabRw.surfaceY : rwYFallback;

    auto stepAir = [](Aircraft& p, const FlightControlInput& in, int steps) {
        for (int i = 0; i < steps; ++i) p.update(in, 0.05f);
    };
    auto stepWorld = [&](Aircraft& p, DamageSystem& d, const FlightControlInput& in, int steps) {
        for (int i = 0; i < steps; ++i) {
            p.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
        }
    };
    auto wrap360Deg = [](float deg) {
        float r = std::fmod(deg, 360.0f);
        if (r < 0.0f) r += 360.0f;
        return r;
    };
    auto wrap180Deg = [&](float deg) {
        const float r = wrap360Deg(deg);
        return (r > 180.0f) ? r - 360.0f : r;
    };
    auto manualLaw = [&](const Aircraft& p, float desiredHdgDeg, float cmdVsMps, float targetSpeedMps,
                         float feedForward) {
        FlightControlInput out;
        const float speedMps = std::max(18.0f, p.getSpeed());
        const float hdgErrDeg = wrap180Deg(desiredHdgDeg - p.getHeadingDegrees());
        const float targetRoll = std::clamp(hdgErrDeg * 0.95f, -18.0f, 18.0f);
        out.roll = std::clamp((targetRoll - p.getRollDegrees()) * 0.036f -
                                  glm::degrees(p.getRollRate()) * 0.012f, -0.65f, 0.65f);
        const float rollRad = glm::radians(p.getRollDegrees());
        out.yaw = std::clamp(0.60f * (-std::sin(rollRad) * 0.42f) +
                                 0.40f * (-std::clamp(hdgErrDeg * 0.012f, -0.35f, 0.35f)) -
                                 p.getEngineAsymmetryYawBias() * 0.08f, -0.65f, 0.65f);
        const float sinRatio = std::clamp(cmdVsMps / speedMps, -0.36f, 0.36f);
        const float targetPitch = std::clamp(glm::degrees(std::asin(sinRatio)), -12.0f, 16.0f);
        const float vsErr = cmdVsMps - p.getVelocity().y;
        out.pitch = std::clamp((targetPitch - p.getPitchDegrees()) * 0.075f + vsErr * 0.024f -
                                   glm::degrees(p.getPitchRate()) * 0.012f, -0.65f, 0.65f);
        out.throttle = (targetSpeedMps <= 0.0f)
                           ? 1.0f
                           : std::clamp(feedForward + (targetSpeedMps - p.getSpeed()) * 0.10f, -1.0f, 1.0f);
        return out;
    };

    // 01. Catalog spec + real Cessna 172 OBJ model
    {
        Aircraft p;
        p.applySpec(spec, true);
        const bool loaded = p.loadModel(spec.modelPath);
        const bool ok = loaded && p.hasModel() && p.getTriangleCount() > 2500 && p.getSectionCount() >= 6 &&
                        spec.engineCount == 1 && spec.engineKind == EngineKind::PistonProp &&
                        spec.cockpitStyle == CockpitStyle::Cessna && spec.cockpitInterior &&
                        spec.hideCanopyGlassInCockpitView && !spec.retractableGear &&
                        spec.parts.singleWheelGear && spec.flaps &&
                        !spec.autopilot && !spec.autothrottle && !spec.ils &&
                        spec.parts.propCount == 1 && std::abs(spec.parts.propRadius - 0.95f) < 0.01f &&
                        std::abs(spec.maxSpeedMps - 66.0f) < 0.1f && std::abs(spec.cruiseSpeedMps - 59.0f) < 0.1f;
        log.record("C172-01-SpecModel", ok,
                   "spec id='" + spec.id + "' model=" + std::to_string(p.getTriangleCount()) + " tris, " +
                       std::to_string(p.getSectionCount()) + " material sections, 1 piston engine, 2-blade prop r=" +
                       std::to_string(spec.parts.propRadius) + " m, style=Cessna, fixed single-wheel gear, no AP/AT/ILS");
    }

    // 02. Cold start, idle stability and shutdown on the HAAB apron
    {
        Aircraft p;
        p.applySpec(spec, true);
        DamageSystem d;
        p.resetEnginesAndFuel(false, 0.0f);
        p.setGearDown(true, true);
        p.setFlapNotch(0, true, true);
        p.setSpeed(0.0f, false);
        p.setParkingBrake(true);
        p.setOrientation(glm::angleAxis(-glm::radians(180.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1800.0, static_cast<double>(apronY) + 1.20, -450.0));
        d.markParkedOnGround();
        const float fuel0 = p.getFuelKg();
        const bool cold = p.getRunningEngineCount() == 0 && p.getPropRpm() == 0.0f &&
                          apronSurf == SurfaceType::AirportApron;
        const bool startCmd = p.commandEngineStart(0);
        bool sawStarting = false;
        for (int i = 0; i < 70; ++i) {
            p.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            if (p.getEngine(0).state == EngineLifecycleState::Starting) sawStarting = true;
            if (p.getEngine(0).state == EngineLifecycleState::Running && i > 12) break;
        }
        p.setThrottle(0.0f);
        stepWorld(p, d, FlightControlInput{}, 40);
        const bool running = startCmd && sawStarting && p.getEngine(0).state == EngineLifecycleState::Running &&
                             p.getRunningEngineCount() == 1 && p.getEngine(1).state == EngineLifecycleState::Off;
        const float idleRpm = p.getPropRpm();
        const float idleEgt = p.getEngine(0).egtCelsius;
        const float idleFlow = p.getFuelFlowKgPerHr();
        const bool idleOk = idleRpm > 680.0f && idleRpm < 780.0f && idleEgt > 400.0f && idleEgt < 800.0f &&
                            p.getSpeed() < 0.2f && p.getFuelKg() < fuel0 && idleFlow > 2.0f && idleFlow < 9.0f;
        p.commandEngineShutdown(0);
        stepWorld(p, d, FlightControlInput{}, 100);
        const bool off = p.getEngine(0).state == EngineLifecycleState::Off && p.getRunningEngineCount() == 0 &&
                         p.getPropRpm() < 5.0f && p.getFuelFlowKgPerHr() < 0.05f;
        log.record("C172-02-EngineStartStop", cold && running && idleOk && off && d.getHealthPercent() >= 99.9f,
                   "cold=" + std::to_string(cold) + " start=" + std::to_string(running) + " idle " +
                       std::to_string(static_cast<int>(idleRpm)) + " RPM, EGT " + std::to_string(static_cast<int>(idleEgt)) +
                       " C, idle fuel " + std::to_string(idleFlow) + " kg/h; shutdown OFF=" + std::to_string(off));
    }

    // 03/04. Throttle, propeller RPM response and piston fuel burn on HAAB RWY 07R
    {
        terrain.update(1400.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1400.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        p.applySpec(spec, true);
        DamageSystem d;
        p.resetEnginesAndFuel(true, 0.90f);
        p.setGearDown(true, true);
        p.setParkingBrake(false);
        p.setFlapNotch(0, true, true);
        p.setSpeed(0.0f, false);
        p.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1230.0, static_cast<double>(rwY) + 1.25, -240.0));
        d.markParkedOnGround();
        p.setThrottle(0.0f);
        stepWorld(p, d, FlightControlInput{}, 40);
        const float idleRpm = p.getPropRpm();
        const float idleSpeed = p.getSpeed();
        const float idleFlow = p.getFuelFlowKgPerHr();
        p.setThrottle(0.50f);
        stepWorld(p, d, FlightControlInput{}, 60);
        const float midRpm = p.getPropRpm();
        const float midSpeed = p.getSpeed();
        const float midFlow = p.getFuelFlowKgPerHr();
        const float fuelMid = p.getFuelKg();
        p.setThrottle(1.0f);
        stepWorld(p, d, FlightControlInput{}, 80);
        const float fullRpm = p.getPropRpm();
        const float fullSpeed = p.getSpeed();
        const float fullFlow = p.getFuelFlowKgPerHr();
        const float fuelFull = p.getFuelKg();
        const bool throttleOk = idleRpm > 680.0f && idleRpm < 780.0f && midRpm > idleRpm + 250.0f &&
                                fullRpm > midRpm + 350.0f && fullRpm > 2250.0f && fullRpm < 2500.0f &&
                                idleSpeed < 1.0f && midSpeed > 2.0f && fullSpeed > midSpeed + 3.0f &&
                                d.getHealthPercent() >= 99.9f;
        log.record("C172-03-ThrottleProp", throttleOk,
                   "RPM idle " + std::to_string(static_cast<int>(idleRpm)) + " -> 50% " + std::to_string(static_cast<int>(midRpm)) +
                       " -> 100% " + std::to_string(static_cast<int>(fullRpm)) + "; speed " + std::to_string(idleSpeed) +
                       " / " + std::to_string(midSpeed) + " / " + std::to_string(fullSpeed) + " m/s");
        const bool fuelOk = idleFlow > 2.0f && idleFlow < 9.0f && fullFlow > 20.0f && fullFlow < 36.0f &&
                            fullFlow > idleFlow * 3.0f && midFlow > idleFlow * 1.5f && fuelFull < fuelMid - 0.01f;
        log.record("C172-04-FuelBurn", fuelOk,
                   "flow idle " + std::to_string(idleFlow) + " kg/h, 50% " + std::to_string(midFlow) +
                       " kg/h, full " + std::to_string(fullFlow) + " kg/h; fuel " + std::to_string(fuelMid) + " -> " +
                       std::to_string(fuelFull) + " kg");
    }

    // 05. Flaps 0-10-20-30 deg + overspeed protection
    {
        Aircraft p;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.70f);
        p.setGearDown(true, true);
        p.setPosition(glm::dvec3(0.0, 900.0, 0.0));
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setFlapNotch(0, true, true);
        const float vFe3 = p.getFlapLimitSpeedMps(3);
        p.setSpeed(40.0f, true);
        p.setThrottle(0.35f);
        std::string angles = "0";
        bool flapOk = true;
        float prevAngle = 0.0f;
        for (int n = 1; n <= 3; ++n) {
            const bool accepted = p.setFlapNotch(n, false, false);
            for (int i = 0; i < 80; ++i) p.update(FlightControlInput{}, 0.05f);
            const float a = p.getFlapAngleDegrees();
            angles += " -> " + std::to_string(static_cast<int>(std::lround(a)));
            flapOk = flapOk && accepted && p.getFlapNotch() == n && a > prevAngle + 4.0f &&
                     std::abs(a - p.getTargetFlapDegrees()) < 1.5f;
            prevAngle = a;
        }
        p.setSpeed(vFe3 + 15.0f, true);
        p.setFlapNotch(0, false, false);
        for (int i = 0; i < 120; ++i) p.update(FlightControlInput{}, 0.05f);
        const bool notch0 = p.getFlapNotch() == 0;
        const bool req = p.setFlapNotch(3, false, false);
        const bool blocked = !req || p.getFlapNotch() == 0;
        for (int i = 0; i < 20; ++i) p.update(FlightControlInput{}, 0.05f);
        const bool stayed = p.getFlapNotch() == 0;
        log.record("C172-05-FlapsOverspeed", flapOk && notch0 && blocked && stayed,
                   "notches 0->1->2->3 angles " + angles + " deg; VFE3=" + std::to_string(static_cast<int>(vFe3)) +
                       " m/s; overspeed block=" + std::to_string(blocked && stayed));
    }

    // 06. Elevator, aileron and rudder response in flight
    {
        Aircraft e;
        e.applySpec(spec, true);
        e.resetEnginesAndFuel(true, 0.75f);
        e.setPosition(glm::dvec3(0.0, 700.0, 0.0));
        e.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        e.setSpeed(48.0f, true);
        FlightControlInput pitchIn;
        pitchIn.pitch = 0.65f;
        pitchIn.throttle = 0.75f;
        stepAir(e, pitchIn, 6);
        const float elevDefl = e.getElevatorDeflectionDeg();
        stepAir(e, pitchIn, 24);
        const float pitchGain = e.getPitchDegrees();
        const bool elevOk = std::abs(elevDefl) > 2.0f && pitchGain > 3.0f;

        Aircraft a;
        a.applySpec(spec, true);
        a.resetEnginesAndFuel(true, 0.75f);
        a.setPosition(glm::dvec3(0.0, 700.0, 0.0));
        a.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        a.setSpeed(48.0f, true);
        FlightControlInput rollIn;
        rollIn.roll = 0.65f;
        rollIn.throttle = 0.75f;
        stepAir(a, rollIn, 6);
        const float ailDefl = a.getAileronDeflectionDeg();
        stepAir(a, rollIn, 24);
        const float rollGain = a.getRollDegrees();
        const bool aileronOk = std::abs(ailDefl) > 2.0f && std::abs(rollGain) > 6.0f;

        Aircraft r;
        r.applySpec(spec, true);
        r.resetEnginesAndFuel(true, 0.75f);
        r.setPosition(glm::dvec3(0.0, 700.0, 0.0));
        r.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        r.setSpeed(48.0f, true);
        const float hdg0 = r.getHeadingDegrees();
        FlightControlInput yawIn;
        yawIn.yaw = 0.65f;
        yawIn.throttle = 0.75f;
        stepAir(r, yawIn, 6);
        const float rudDefl = r.getRudderDeflectionDeg();
        stepAir(r, yawIn, 24);
        const float yawGain = angularDiffDeg(r.getHeadingDegrees(), hdg0);
        const bool rudderOk = std::abs(rudDefl) > 2.0f && yawGain > 2.0f;

        log.record("C172-06-Elevator", elevOk, "deflection " + std::to_string(elevDefl) + " deg -> pitch " +
                                                    std::to_string(pitchGain) + " deg");
        log.record("C172-07-Aileron", aileronOk, "deflection " + std::to_string(ailDefl) + " deg -> roll " +
                                                     std::to_string(rollGain) + " deg");
        log.record("C172-08-Rudder", rudderOk, "deflection " + std::to_string(rudDefl) + " deg -> heading change " +
                                                    std::to_string(yawGain) + " deg");
    }

    // 09. Parking brake hold, ground acceleration and wheel braking on the apron
    {
        Aircraft p;
        p.applySpec(spec, true);
        DamageSystem d;
        p.resetEnginesAndFuel(true, 0.80f);
        p.setGearDown(true, true);
        p.setFlapNotch(0, true, true);
        p.setSpeed(0.0f, false);
        p.setParkingBrake(true);
        p.setOrientation(glm::angleAxis(-glm::radians(180.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1800.0, static_cast<double>(apronY) + 1.20, -450.0));
        d.markParkedOnGround();
        FlightControlInput holdIn;
        holdIn.throttle = 0.60f;
        stepWorld(p, d, holdIn, 40);
        const float heldSpeed = p.getSpeed();
        const bool heldOk = heldSpeed < 0.05f && p.isParkingBrakeEngaged();
        p.setParkingBrake(false);
        FlightControlInput goIn;
        goIn.throttle = 1.0f;
        stepWorld(p, d, goIn, 60);
        const float accelSpeed = p.getSpeed();
        float brakeSpeed = accelSpeed;
        for (int i = 0; i < 200 && brakeSpeed > 0.2f; ++i) {
            FlightControlInput brk;
            brk.throttle = -1.0f;
            brk.brake = 1.0f;
            stepWorld(p, d, brk, 1);
            brakeSpeed = p.getSpeed();
        }
        log.record("C172-09-BrakesGround", heldOk && accelSpeed > 6.0f && brakeSpeed < 0.3f && d.getHealthPercent() >= 99.9f,
                   "parking brake held at 60% power (speed " + std::to_string(heldSpeed) + " m/s); released accel to " +
                       std::to_string(accelSpeed) + " m/s; full brake to " + std::to_string(brakeSpeed) + " m/s");
    }

    // 10/11. Takeoff, climb and level cruise (manual flight, no autopilot)
    const float stallMps = std::max(spec.stallSpeedMps, 15.0f);
    const float stallKts = stallMps * 1.94384f;
    const float vRotMps = std::clamp(stallMps * 1.35f, 30.0f, 95.0f);
    const float vCruiseKts = std::clamp(stallMps * 3.7f, 65.0f, std::min(330.0f, spec.maxSpeedMps * 1.94384f * 0.80f));
    const float vAppKts = std::clamp(stallMps * 2.55f, 60.0f, 160.0f);
    const float vAppMps = vAppKts / 1.94384f;
    const float vClimbFpm = std::clamp(stallMps * 75.0f, 1200.0f, 2800.0f);
    const float cruiseAltFt = 3000.0f;
    const float cruiseAltM = cruiseAltFt * 0.3048f;
    const float vAppStartMps = std::clamp(vAppMps * 1.35f, 30.0f, 110.0f);
    {
        terrain.update(1600.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1600.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        DamageSystem d;
        Autopilot ap;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.97f);
        p.setGearDown(true, true);
        p.setFlapNotch(1, true, true);
        p.setParkingBrake(false);
        p.setSpeed(0.0f, false);
        p.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1120.0, static_cast<double>(rwY) + 1.25, -240.0));
        d.markParkedOnGround();
        float hGround = -1.0f;
        bool lifted = false;
        float liftoffSpd = 0.0f, liftoffRpm = 0.0f;
        const float vRotStart = vRotMps * std::clamp(0.70f * (17.0f / std::max(8.0f, spec.pitchRateDegPerSec)), 0.62f, 0.85f);
        for (int i = 0; i < 2000; ++i) {
            const glm::dvec3 pos = p.getWorldPosition();
            FlightControlInput in;
            in.throttle = 1.0f;
            if (p.getSpeed() >= vRotStart) in = manualLaw(p, 90.0f, 0.19f * p.getSpeed(), 0.0f, 1.0f);
            if (d.isGrounded()) {
                const float zCorr = std::clamp(static_cast<float>(-240.0 - pos.z) * 0.35f, -8.0f, 8.0f);
                const float err = signedHeadingErrorDeg(90.0f + zCorr, p.getHeadingDegrees());
                in.yaw = std::clamp(-err * 0.05f, -0.45f, 0.45f);
            }
            p.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            const float hAboveRwy = static_cast<float>(p.getPosition().y) - rwY;
            if (hGround < 0.0f) hGround = hAboveRwy;
            if (!lifted && hAboveRwy > hGround + 1.0f) {
                lifted = true;
                liftoffSpd = p.getSpeed();
                liftoffRpm = p.getPropRpm();
            }
            if (lifted && hAboveRwy > hGround + 12.0f) break;
        }
        log.record("C172-10-Takeoff",
                   lifted && !d.isCrashed() && d.getHealthPercent() >= 99.0f &&
                       liftoffSpd >= vRotMps * 0.85f && liftoffSpd <= vRotMps * 1.25f && liftoffRpm > 2000.0f,
                   "rotate target " + std::to_string(static_cast<int>(vRotMps * 1.94384f)) + " kt; liftoff at " +
                       std::to_string(static_cast<int>(liftoffSpd * 1.94384f)) + " kt, " +
                       std::to_string(static_cast<int>(liftoffRpm)) + " RPM, HP=" + std::to_string(static_cast<int>(d.getHealthPercent())));

        p.setFlapNotch(0, false, false);
        ap.reset(p);
        const float climbStartAlt = static_cast<float>(p.getPosition().y);
        float peakClimbFpm = 0.0f;
        for (int i = 0; i < 6000; ++i) {
            const float altM = static_cast<float>(p.getPosition().y);
            const float vsCmd = std::clamp((cruiseAltM - altM) * 0.08f, -2.0f, vClimbFpm / 196.8504f);
            const FlightControlInput cmd = manualLaw(p, 90.0f, vsCmd, 0.0f, 1.0f);
            p.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            peakClimbFpm = std::max(peakClimbFpm, p.getVelocity().y * 196.8504f);
            if (static_cast<float>(p.getPosition().y) >= cruiseAltM - 12.0f) break;
        }
        const float climbGain = static_cast<float>(p.getPosition().y) - climbStartAlt;
        const bool climbOk = lifted && !d.isCrashed() && climbGain > 300.0f &&
                             static_cast<float>(p.getPosition().y) >= cruiseAltM - 60.0f && p.isGearDown();
        log.record("C172-11-Climb", climbOk,
                   "manual full-power climb to " + std::to_string(static_cast<int>(cruiseAltFt)) + " ft: gain " +
                       std::to_string(static_cast<int>(climbGain)) + " m, peak climb " +
                       std::to_string(static_cast<int>(peakClimbFpm)) + " fpm, fixed gear down=" + std::to_string(p.isGearDown()));

        float maxAltErr = 0.0f, minSpdKts = 999.0f, maxSpdKts = 0.0f, cruiseRpmSum = 0.0f;
        int cruiseSamples = 0;
        for (int i = 0; i < 600; ++i) {
            const float altM = static_cast<float>(p.getPosition().y);
            const float vsCmd = std::clamp((cruiseAltM - altM) * 0.25f, -3.0f, 3.0f);
            const FlightControlInput cmd = manualLaw(p, 90.0f, vsCmd, vCruiseKts / 1.94384f, 0.30f);
            p.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            if (i > 250) {
                maxAltErr = std::max(maxAltErr, std::abs(static_cast<float>(p.getPosition().y) * 3.28084f - cruiseAltFt));
                const float kts = p.getSpeed() * 1.94384f;
                minSpdKts = std::min(minSpdKts, kts);
                maxSpdKts = std::max(maxSpdKts, kts);
                cruiseRpmSum += p.getPropRpm();
                ++cruiseSamples;
            }
        }
        const float cruiseRpm = (cruiseSamples > 0) ? (cruiseRpmSum / cruiseSamples) : 0.0f;
        const bool cruiseOk = !d.isCrashed() && maxAltErr < 90.0f && minSpdKts > vCruiseKts * 0.85f &&
                              maxSpdKts < vCruiseKts * 1.15f && cruiseRpm > 900.0f && cruiseRpm < 2600.0f;
        log.record("C172-12-Cruise", cruiseOk,
                   std::to_string(static_cast<int>(cruiseAltFt)) + " ft / ~" + std::to_string(static_cast<int>(vCruiseKts)) +
                       " kt for 30 s: max alt error " + std::to_string(static_cast<int>(maxAltErr)) + " ft, speed " +
                       std::to_string(static_cast<int>(minSpdKts)) + "-" + std::to_string(static_cast<int>(maxSpdKts)) +
                       " kt, mean RPM " + std::to_string(static_cast<int>(cruiseRpm)));

        const bool m1 = ap.toggleMaster(p, true);
        ap.setMaster(true, p);
        ap.toggleSpeedHold(p);
        const bool noApOk = (!m1 && !ap.isEngaged() && !ap.getState().speedHold && !d.isCrashed());
        log.record("C172-13-NoAutopilot", noApOk,
                   std::string("spec autopilot=") + std::to_string(spec.autopilot) + " autothrottle=" +
                       std::to_string(spec.autothrottle) + " ils=" + std::to_string(spec.ils) +
                       ": toggleMaster refused=" + std::to_string(!m1) + ", master=" + std::to_string(ap.isEngaged()) +
                       ", speedHold=" + std::to_string(ap.getState().speedHold));
    }

    // 14/15/16. Manual approach, touchdown, rollout and shutdown on HAAB RWY 07R
    {
        terrain.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        DamageSystem d;
        Autopilot ap;
        IlsSystem ils;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.70f);
        p.setGearDown(true, true);
        p.setFlapNotch(0, true, true);
        p.setOrientation(glm::angleAxis(-glm::radians(76.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        const float appStartX = -1100.0f;
        const float appStartY = rwY + (1510.0f - appStartX) * std::tan(glm::radians(3.0f)) + 6.0f;
        p.setPosition(glm::dvec3(static_cast<double>(appStartX), static_cast<double>(appStartY), -330.0));
        p.setSpeed(vAppStartMps, true);
        ils.setPreset(1);
        ils.update(p, terrain, city, appStartY - rwY);
        ap.reset(p);
        bool locCaptured = false, gsCaptured = false, flapsFull = false, gearDown = false;
        bool touchdown = false;
        float touchZ = 0.0f, touchSpdKts = 0.0f, touchSinkMps = 0.0f;
        GearStatus gearAtTouch = GearStatus::Intact;
        for (int i = 0; i < 2600; ++i) {
            const float dt = 0.05f;
            const float curAgl = static_cast<float>(p.getPosition().y) - rwY;
            ils.update(p, terrain, city, curAgl);
            const IlsTelemetry& it = ils.getTelemetry();
            const ApGuidanceSignals guid = ils.buildIlsGuidance();
            if (it.locCaptured) locCaptured = true;
            if (it.gsCaptured) gsCaptured = true;
            if (p.getFlapNotch() < 1 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(1)) p.stepFlaps(+1);
            if (p.getFlapNotch() < 2 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(2)) p.stepFlaps(+1);
            if (p.getFlapNotch() < 3 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(3)) p.stepFlaps(+1);
            if (p.getFlapNotch() == 3 && std::abs(p.getFlapAngleDegrees() - 30.0f) < 0.6f) flapsFull = true;
            if (p.getGearDeploymentState() == GearDeploymentState::Down) gearDown = true;
            const float spdMps = std::max(18.0f, p.getSpeed());
            const float hdgCmd = wrap360Deg(guid.ilsCourseDeg +
                                            std::clamp(guid.ilsLocDevDots * 24.0f, -25.0f, 25.0f));
            const float geomAlt = rwY + static_cast<float>((1510.0 - p.getWorldPosition().x) * 0.05241);
            float vsCmd;
            if (curAgl < 9.0f) {
                vsCmd = std::clamp(-0.022f * spdMps, -3.2f, -0.45f);
            } else {
                vsCmd = std::clamp(-spdMps * 0.05241f + (geomAlt - static_cast<float>(p.getPosition().y)) * 0.22f,
                                   -7.0f, 1.0f);
            }
            const float vTgt = (curAgl < 9.0f) ? std::max(stallMps * 1.05f, vAppMps * 0.85f) : vAppMps;
            const FlightControlInput cmd = manualLaw(p, hdgCmd, vsCmd, vTgt, 0.32f);
            p.update(cmd, dt, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, dt);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, dt, false);
            if (d.isCrashed()) break;
            if (d.isGrounded() && i > 10) {
                touchdown = true;
                touchZ = static_cast<float>(p.getWorldPosition().z);
                touchSpdKts = d.getTouchdownSpeedKts();
                touchSinkMps = col.verticalSinkRate;
                gearAtTouch = d.getGearStatus();
                break;
            }
        }
        const LandingOutcome touchOutcome = d.getLandingOutcome();
        log.record("C172-14-Approach",
                   locCaptured && gsCaptured && flapsFull && gearDown && touchdown && !d.isCrashed(),
                   "manual final (no ILS spec): LOC=" + std::to_string(locCaptured) + " GS=" + std::to_string(gsCaptured) +
                       " flaps30=" + std::to_string(flapsFull) + " gearDown=" + std::to_string(gearDown));
        log.record("C172-15-Touchdown",
                   touchdown && touchOutcome == LandingOutcome::SuccessfulRunwayLanding &&
                       std::abs(touchZ + 240.0f) < 25.0f && gearAtTouch == GearStatus::Intact,
                   "manual flare: touchdown z=" + std::to_string(static_cast<int>(touchZ)) +
                       " (centerline -240), sink " + std::to_string(touchSinkMps) + " m/s, speed " +
                       std::to_string(static_cast<int>(touchSpdKts)) + " kt, outcome=" + std::to_string(static_cast<int>(touchOutcome)) +
                       " (1=success), gear intact=" + std::to_string(gearAtTouch == GearStatus::Intact));
        log.record("C172-16-TouchdownSpeed",
                   touchdown && touchSpdKts >= stallKts * 1.03f && touchSpdKts <= vAppKts * 1.20f,
                   "touchdown " + std::to_string(static_cast<int>(touchSpdKts)) + " kt; stall " +
                       std::to_string(static_cast<int>(stallKts)) + " kt; allowed " +
                       std::to_string(static_cast<int>(stallKts * 1.03f)) + "-" + std::to_string(static_cast<int>(vAppKts * 1.20f)) + " kt");

        bool stoppedOnRunway = false;
        float preBrakeSpeed = 0.0f;
        for (int i = 0; i < 600; ++i) {
            FlightControlInput brk;
            brk.throttle = (p.getThrottle() > 0.0f) ? -1.0f : 0.0f;
            brk.brake = 1.0f;
            p.update(brk, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            if (preBrakeSpeed == 0.0f && p.getSpeed() > 0.0f) preBrakeSpeed = p.getSpeed();
            if (p.isGroundStopped() && p.getSpeed() == 0.0f && col.surfaceType == SurfaceType::AirportRunway) {
                stoppedOnRunway = true;
                break;
            }
        }
        p.commandEngineShutdown(-1);
        bool parkedSafe = true;
        for (int i = 0; i < 90; ++i) {
            p.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            if (col.verticalSinkRate > 0.25f || p.getSpeed() > 0.001f) parkedSafe = false;
            d.processFrame(col, p, true, 0.05f);
        }
        const bool off = p.getEngine(0).state == EngineLifecycleState::Off && p.getPropRpm() < 5.0f && p.getFuelFlowKgPerHr() < 0.01f;
        log.record("C172-17-RolloutShutdown",
                   touchdown && stoppedOnRunway && parkedSafe && off && p.getFuelFlowKgPerHr() < 0.05f &&
                       d.getHealthPercent() >= 99.0f && d.getGearStatus() == GearStatus::Intact && !d.isCrashed() &&
                       d.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding,
                   "braked " + std::to_string(static_cast<int>(preBrakeSpeed)) + " m/s to 0 on RWY 07R, engine OFF at " +
                       std::to_string(static_cast<int>(p.getPropRpm())) + " RPM, 4.5 s parked stable, HP=" +
                       std::to_string(static_cast<int>(d.getHealthPercent())) + ", gear intact=" +
                       std::to_string(d.getGearStatus() == GearStatus::Intact));
    }

    // 18. Cockpit eye point, analog GA telemetry and warning states
    {
        Aircraft p;
        DamageSystem d;
        p.applySpec(spec, true);
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setPosition(glm::dvec3(0.0, 900.0, 0.0));
        p.resetEnginesAndFuel(true, 0.80f);
        p.setSpeed(48.0f, true);
        p.update(FlightControlInput{}, 0.05f);
        const glm::dvec3 eye = p.getCockpitWorldPosition() - p.getWorldPosition();
        const bool eyeOk = std::abs(eye.x - spec.cockpitEyeLocal.x) < 0.01 &&
                           std::abs(eye.y - spec.cockpitEyeLocal.y) < 0.01 &&
                           std::abs(eye.z - spec.cockpitEyeLocal.z) < 0.01 &&
                           spec.cockpitEyeLocal.x < -0.2f; // left pilot seat, not centreline
        CockpitTelemetry ct = Cockpit::buildTelemetry(p, FlightControlInput{}, d, 300.0f, false, false, true, 0.0f, 0.0f, 0.0f, 0.7f, false);
        const bool telOk = ct.cockpitStyle == CockpitStyle::Cessna && ct.engineCount == 1 && ct.pistonProp &&
                           std::abs(ct.engineRpm - p.getPropRpm()) < 1.0f && ct.engineRpm > 1800.0f;
        CockpitTelemetry lowSpd = ct;
        lowSpd.speedMps = 12.0f;
        lowSpd.engineStates[0] = EngineLifecycleState::Off;
        lowSpd.engineSpool[0] = 0.0f;
        lowSpd.engineRpm = 0.0f;
        lowSpd.maxSpeedMps = spec.maxSpeedMps;
        const CockpitWarningState cwLow = Cockpit::evaluateWarnings(lowSpd);
        CockpitTelemetry fast = ct;
        fast.speedMps = spec.maxSpeedMps * 1.25f;
        const CockpitWarningState cwFast = Cockpit::evaluateWarnings(fast);
        log.record("C172-18-CockpitEyeTelemetry", eyeOk && telOk,
                   "eye local (" + std::to_string(eye.x) + ", " + std::to_string(eye.y) + ", " + std::to_string(eye.z) +
                       ") = catalog left seat; style=" + std::to_string(static_cast<int>(ct.cockpitStyle)) +
                       ", engines=" + std::to_string(ct.engineCount) + " piston=" + std::to_string(ct.pistonProp) +
                       ", RPM " + std::to_string(static_cast<int>(ct.engineRpm)) + " (telemetry) vs " +
                       std::to_string(static_cast<int>(p.getPropRpm())) + " (model); warnings: low-speed stall=" +
                       std::to_string(cwLow.stall) + " engineOut=" + std::to_string(cwLow.engineOut) +
                       ", overspeed=" + std::to_string(cwFast.overspeed));
    }

    // 19. Real 3D cockpit interior build (GL): Cessna GA cabin geometry
    {
        Cockpit ck;
        ck.setStyle(spec.cockpitStyle, spec.cockpitEyeLocal);
        const bool initOk = ck.initialize("fonts/ShareTechMono-Regular.ttf");
        const size_t verts = ck.getVertexCount();
        const size_t tris = ck.getTriangleCount();
        const bool ok = initOk && ck.getStyle() == CockpitStyle::Cessna && verts > 500 && tris > 300 && tris < 60000;
        log.record("C172-19-CockpitInterior", ok,
                   "Cessna style interior built: " + std::to_string(verts) + " vertices, " + std::to_string(tris) +
                       " triangles (panel, six-pack, engine cluster, avionics, seats, rear bench, trim)");
        ck.releaseGL();
    }

    // 20. Cameras: pilot eye, copilot seat, rear cabin seat, head-look and exterior orbit
    {
        Aircraft p;
        p.applySpec(spec, true);
        p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        p.setPosition(glm::dvec3(0.0, 900.0, 0.0));
        Camera cam;
        cam.setMode(CameraMode::FirstPersonCockpit);
        cam.snapToAircraft(p);
        const glm::dvec3 eyeW = p.getCockpitWorldPosition();
        const glm::dvec3 posPilot = cam.getWorldPosition();
        const bool pilotOk = glm::length(posPilot - eyeW) < 0.05;
        cam.setCockpitSeatOffset(glm::vec3(0.66f, 0.0f, 0.0f));
        cam.snapToAircraft(p);
        const glm::dvec3 posCopilot = cam.getWorldPosition();
        const bool copilotOk = std::abs((posCopilot.x - posPilot.x) - 0.66f) < 0.02 &&
                               std::abs(posCopilot.y - posPilot.y) < 0.02 && std::abs(posCopilot.z - posPilot.z) < 0.02;
        cam.setCockpitSeatOffset(glm::vec3(0.33f, -0.18f, 1.55f));
        cam.snapToAircraft(p);
        const glm::dvec3 posCabin = cam.getWorldPosition();
        const glm::vec3 cabDelta = glm::vec3(posCabin - posPilot);
        const bool cabinOk = std::abs(cabDelta.x - 0.33f) < 0.02 && std::abs(cabDelta.y + 0.18f) < 0.02 &&
                             std::abs(cabDelta.z - 1.55f) < 0.02;
        cam.setCockpitSeatOffset(glm::vec3(0.0f));
        cam.snapToAircraft(p);
        const glm::vec3 fwd0 = cam.getForward();
        const float fov0 = cam.getFovDegrees();
        cam.setCockpitLookAngles(95.0f, 0.0f, 62.0f);
        cam.snapToAircraft(p);
        const glm::vec3 fwdLeft = cam.getForward();
        const float leftAngleDeg = glm::degrees(std::acos(std::clamp(glm::dot(fwd0, fwdLeft), -1.0f, 1.0f)));
        cam.setCockpitLookAngles(0.0f, 35.0f, 62.0f);
        cam.snapToAircraft(p);
        const glm::vec3 fwdUp = cam.getForward();
        // Hold-to-look-back (over-the-shoulder view into the rear cabin)
        cam.resetCockpitView();
        cam.setCockpitLookAngles(0.0f, 0.0f, 62.0f);
        cam.setLookBackActive(true);
        cam.snapToAircraft(p);
        for (int i = 0; i < 40; ++i) cam.update(p, 0.05f);
        const glm::vec3 fwdBack = cam.getForward();
        const float lookBackBlend = cam.getLookBackBlend();
        const bool lookOk = leftAngleDeg > 70.0f && fwdUp.y > 0.35f && fwdBack.z > 0.5f && lookBackBlend > 0.85f &&
                            cam.getCockpitTargetFovDeg() > 40.0f && cam.getCockpitYawDeg() == 0.0f;
        cam.setLookBackActive(false);
        cam.resetCockpitView();
        cam.setMode(CameraMode::ExteriorOrbit);
        cam.setExteriorOrbit(205.0f, 14.0f, 13.0f, 0.4f);
        cam.snapToAircraft(p);
        const glm::dvec3 posExt = cam.getWorldPosition();
        const float extDist = static_cast<float>(glm::length(posExt - (p.getWorldPosition() + glm::dvec3(0.0, 0.4, 0.0))));
        const bool extOk = std::abs(extDist - 13.0f) < 0.6f && posExt.y > p.getWorldPosition().y;
        log.record("C172-20-Cameras", pilotOk && copilotOk && cabinOk && lookOk && extOk,
                   "pilot eye=" + std::to_string(pilotOk) + ", copilot +0.66 m=" + std::to_string(copilotOk) +
                       ", cabin seat (" + std::to_string(cabDelta.x) + ", " + std::to_string(cabDelta.y) + ", " +
                       std::to_string(cabDelta.z) + ")=" + std::to_string(cabinOk) +                        ", head-look left " +
                       std::to_string(static_cast<int>(leftAngleDeg)) + " deg / up " + std::to_string(fwdUp.y) +
                       " / look-back blend " + std::to_string(lookBackBlend) + " fwd.z " + std::to_string(fwdBack.z) +
                       "=" + std::to_string(lookOk) +
                       ", exterior orbit dist " + std::to_string(extDist) + " m=" + std::to_string(extOk));
    }

    // 21. Piston-prop audio synthesis: firing frequency and level follow prop RPM, no turbine whine
    {
        SoundSystem ss;
        const bool initOk = ss.initialize(true);
        SoundFrameState st;
        st.pistonProp = true;
        st.engines[0].phase = SoundEnginePhase::Running;
        st.engines[0].spool01 = 0.06f;
        st.engines[0].health01 = 1.0f;
        st.engines[1].phase = SoundEnginePhase::Off;
        st.engines[1].spool01 = 0.0f;
        st.cockpitView = true;
        st.grounded = true;
        st.airspeedMps = 0.0f;
        std::vector<float> buf(static_cast<size_t>(SoundSystem::kBufferFrames) * 2u, 0.0f);
        ss.updateFrameState(st, 0.05f);
        AudioChannelSnapshot snapIdle{};
        for (int b = 0; b < 12; ++b) snapIdle = ss.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        const float idleFireHz = static_cast<float>(ss.getActiveEnginePitchHz(0));
        const float idleRms = snapIdle.engineRms;
        st.engines[0].spool01 = 1.0f;
        ss.updateFrameState(st, 0.05f);
        AudioChannelSnapshot snapFull{};
        for (int b = 0; b < 16; ++b) snapFull = ss.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        const float fullFireHz = static_cast<float>(ss.getActiveEnginePitchHz(0));
        const float fullRms = snapFull.engineRms;
        ss.shutdown();
        const bool ok = initOk && idleFireHz > 20.0f && idleFireHz < 26.0f && fullFireHz > 74.0f && fullFireHz < 86.0f &&
                        fullFireHz > idleFireHz * 3.0f && idleRms > 0.005f && fullRms > idleRms * 1.3f;
        log.record("C172-21-PistonAudio", ok,
                   "firing frequency idle " + std::to_string(static_cast<int>(idleFireHz)) + " Hz -> full " +
                       std::to_string(static_cast<int>(fullFireHz)) + " Hz; engine channel level " +
                       std::to_string(idleRms) + " -> " + std::to_string(fullRms) + " (piston synthesis, no turbine whine)");
    }

    std::cout << "==================== CESSNA 172 VERIFY SUMMARY: " << log.passed << " PASSED, " << log.failed
              << " FAILED ====================\n\n";
    return log.failed == 0;
}

// Cross-aircraft autopilot / landing regression (--verify-aircraft <id>). Runs the same
// profile on one catalog airframe: takeoff on HAAB 07R, climb, level cruise, autopilot
// disengage / re-engage, ILS approach, touchdown, gear integrity and braking rollout.
// Speeds and climb rates scale with the aircraft stall speed so slow (Cessna 172) and fast
// (F-16C) types stay inside their own envelopes. An aircraft whose catalog spec has no
// autopilot / autothrottle / ILS (Cessna 172) must refuse autopilot engagement and flies the
// same profile with the manual control law below. The A320neo results are unchanged by this
// function; runA320Verification() stays the A320-specific gate.
bool runAircraftRegression(const std::string& id, Terrain& terrain, City& city) {
    AuditLog log;
    std::cout << "\n==================== CROSS-AIRCRAFT REGRESSION: " << id << " ====================\n";
    const AircraftEntry* entry = AircraftCatalog::find(id);
    if (!entry || !entry->modelAvailable) {
        std::cerr << "[Regression] Aircraft '" << id << "' not found or model missing.\n";
        return false;
    }
    const AircraftSpec spec = entry->spec;
    const bool hasAp = spec.autopilot && spec.autothrottle && spec.ils;
    const float stallMps = std::max(spec.stallSpeedMps, 15.0f);
    const float stallKts = stallMps * 1.94384f;
    const float vRotMps = std::clamp(stallMps * 1.35f, 30.0f, 95.0f);
    const float vCruiseKts = std::clamp(stallMps * 3.7f, 65.0f, std::min(330.0f, spec.maxSpeedMps * 1.94384f * 0.80f));
    const float vAppKts = std::clamp(stallMps *2.55f, 60.0f, 160.0f);
    const float vAppMps = vAppKts / 1.94384f;
    const float vClimbFpm = std::clamp(stallMps * 75.0f, 1200.0f, 2800.0f);
    const float cruiseAltFt = (stallMps < 30.0f) ? 3000.0f : 2500.0f;
    const float cruiseAltM = cruiseAltFt * 0.3048f;
    const float vAppStartMps = std::clamp(vAppMps * 1.35f, 30.0f, 110.0f);
    const std::string tag = "REG-" + spec.id + "-";

    const float rwYFallback = terrain.getHeightAt(1800.0, -240.0) + 0.10f;
    terrain.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(1800.0, -300.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    const RunwayDescriptor haabRw = city.queryNearestRunway(2000.0, -240.0, terrain);
    const float rwY = haabRw.valid ? haabRw.surfaceY : rwYFallback;

    auto wrap360Deg = [](float deg) {
        float r = std::fmod(deg, 360.0f);
        if (r < 0.0f) r += 360.0f;
        return r;
    };
    auto wrap180Deg = [&](float deg) {
        const float r = wrap360Deg(deg);
        return (r > 180.0f) ? r - 360.0f : r;
    };

    // Manual control law (same shape as Autopilot::computeControl) for manual flying.
    auto manualLaw = [&](const Aircraft& p, float desiredHdgDeg, float cmdVsMps, float targetSpeedMps,
                        float feedForward) {
        FlightControlInput out;
        const float speedMps = std::max(28.0f, p.getSpeed());
        const float hdgErrDeg = wrap180Deg(desiredHdgDeg - p.getHeadingDegrees());
        const float targetRoll = std::clamp(hdgErrDeg * 0.95f, -18.0f, 18.0f);
        out.roll = std::clamp((targetRoll - p.getRollDegrees()) * 0.036f -
                                  glm::degrees(p.getRollRate()) * 0.012f, -0.65f, 0.65f);
        const float rollRad = glm::radians(p.getRollDegrees());
        out.yaw = std::clamp(0.60f * (-std::sin(rollRad) * 0.42f) +
                                 0.40f * (-std::clamp(hdgErrDeg * 0.012f, -0.35f, 0.35f)) -
                                 p.getEngineAsymmetryYawBias() * 0.08f, -0.65f, 0.65f);
        const float sinRatio = std::clamp(cmdVsMps / speedMps, -0.36f, 0.36f);
        const float targetPitch = std::clamp(glm::degrees(std::asin(sinRatio)), -12.0f, 16.0f);
        const float vsErr = cmdVsMps - p.getVelocity().y;
        out.pitch = std::clamp((targetPitch - p.getPitchDegrees()) * 0.075f + vsErr * 0.024f -
                                   glm::degrees(p.getPitchRate()) * 0.012f, -0.65f, 0.65f);
        out.throttle = (targetSpeedMps <= 0.0f)
                           ? 1.0f
                           : std::clamp(feedForward + (targetSpeedMps - p.getSpeed()) * 0.10f, -1.0f, 1.0f);
        return out;
    };

    // ---- Phase A: takeoff, climb, cruise, autopilot engagement / disengagement ----
    bool lifted = false, gearUpOk = false, climbOk = false, cruiseOk = false, apCycleOk = false;
    float liftoffSpd = 0.0f, takeoffHp = 0.0f;
    float peakClimbFpm = 0.0f, climbGain = 0.0f;
    float maxAltErr = 0.0f, minSpdKts = 999.0f, maxSpdKts = 0.0f;
    bool apEngagedClimb = false, apEngagedCruise = false;
    {
        terrain.update(1600.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1600.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        DamageSystem d;
        Autopilot ap;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.97f);
        p.setGearDown(true, true);
        p.setFlapNotch(1, true, true);
        p.setParkingBrake(false);
        p.setSpeed(0.0f, false);
        p.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        p.setPosition(glm::dvec3(1225.0, static_cast<double>(rwY) + 1.12, -240.0));
        d.markParkedOnGround();
        bool gearCmdUp = false;
        float hGround = -1.0f;
        // Start the rotation earlier on slow-pitching airframes (737: 13 deg/s vs A320: 17 deg/s)
        // so that wheels-off still happens at about Vr.
        const float vRotStart = vRotMps * std::clamp(0.70f * (17.0f / std::max(8.0f, spec.pitchRateDegPerSec)), 0.62f, 0.85f);
        for (int i = 0; i < 1600; ++i) {
            const glm::dvec3 pos = p.getWorldPosition();
            FlightControlInput in;
            in.throttle = 1.0f;
            if (p.getSpeed() >= vRotStart) {
                // Rotate and hold ~11 deg pitch with the same pitch law the autopilot uses
                // (sinRatio = 0.19 -> 11 deg): no pitch overshoot and no tail strike. The
                // rotation starts a little before Vr because the nose takes ~0.5 s to come up
                // while the aircraft still accelerates, so wheels-off happens at about Vr.
                in = manualLaw(p, 90.0f, 0.19f * p.getSpeed(), 0.0f, 1.0f);
            }
            if (d.isGrounded()) {
                const float zCorr = std::clamp(static_cast<float>(-240.0 - pos.z) * 0.35f, -8.0f, 8.0f);
                const float err = signedHeadingErrorDeg(90.0f + zCorr, p.getHeadingDegrees());
                in.yaw = std::clamp(-err * 0.05f, -0.45f, 0.45f);
            }
            p.update(in, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            // Height above the runway surface datum. hGround is the settled ground-roll height
            // (gear compression on the runway); the aircraft has lifted off when it is 1 m above it.
            const float hAboveRwy = static_cast<float>(p.getPosition().y) - rwY;
            if (hGround < 0.0f) hGround = hAboveRwy;
            if (!lifted && hAboveRwy > hGround + 1.0f) {
                lifted = true;
                liftoffSpd = p.getSpeed();
            }
            if (lifted && !gearCmdUp && spec.retractableGear && hAboveRwy > hGround + 6.0f) {
                p.toggleGear(); // positive climb: gear up
                gearCmdUp = true;
            }
            if (lifted && hAboveRwy > hGround + 12.0f) break;
        }
        takeoffHp = d.getHealthPercent();
        log.record(tag + "01-Takeoff",
                   lifted && !d.isCrashed() && takeoffHp >= 99.0f &&
                       liftoffSpd >= vRotMps * 0.85f && liftoffSpd <= vRotMps * 1.25f,
                   "rotate target " + std::to_string(static_cast<int>(vRotMps * 1.94384f)) + " kt; liftoff at " +
                       std::to_string(static_cast<int>(liftoffSpd * 1.94384f)) + " kt (" +
                       std::to_string(static_cast<int>(liftoffSpd)) + " m/s), HP=" +
                       std::to_string(static_cast<int>(takeoffHp)));

        // Flaps up; the retractable gear continues up during the AP climb below.
        p.setFlapNotch(0, false, false);

        ap.reset(p);
        if (hasAp) {
            ap.setMaster(true, p);
            ap.toggleSpeedHold(p);
            ap.setTargetSpeedKts(vCruiseKts);
            ap.setTargetHeadingDeg(90.0f);
            ap.toggleVerticalSpeedHold();
            ap.setTargetVsFpm(vClimbFpm);
        }
        const float climbStartAlt = static_cast<float>(p.getPosition().y);
        bool ad = false, ae = false;
        for (int i = 0; i < 5000; ++i) {
            const float pAgl = static_cast<float>(p.getPosition().y) -
                               static_cast<float>(terrain.getHeightAt(p.getWorldPosition().x, p.getWorldPosition().z));
            FlightControlInput cmd;
            if (hasAp) {
                cmd = ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), pAgl, ApGuidanceSignals{}, 0.05f, ad, ae);
            } else {
                const float altM = static_cast<float>(p.getPosition().y);
                const float vsCmd = std::clamp((cruiseAltM - altM) * 0.08f, -2.0f, vClimbFpm / 196.8504f);
                cmd = manualLaw(p, 90.0f, vsCmd, 0.0f, 1.0f);
            }
            p.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            peakClimbFpm = std::max(peakClimbFpm, p.getVelocity().y * 196.8504f);
            if (static_cast<float>(p.getPosition().y) >= cruiseAltM - 12.0f) break;
        }
        climbGain = static_cast<float>(p.getPosition().y) - climbStartAlt;
        gearUpOk = spec.retractableGear ? (p.getGearDeploymentState() == GearDeploymentState::Up) : p.isGearDown();
        apEngagedClimb = hasAp ? ap.isEngaged() : true;
        climbOk = lifted && !d.isCrashed() && gearUpOk && apEngagedClimb && climbGain > 300.0f &&
                  static_cast<float>(p.getPosition().y) >= cruiseAltM - 60.0f;
        log.record(tag + "02-Climb", climbOk,
                   std::string(hasAp ? "AP VS " : "manual ") + std::to_string(static_cast<int>(vClimbFpm)) + " fpm to " +
                       std::to_string(static_cast<int>(cruiseAltFt)) + " ft: gain " + std::to_string(static_cast<int>(climbGain)) +
                       " m, peak " + std::to_string(static_cast<int>(peakClimbFpm)) + " fpm, gear up=" +
                       std::to_string(gearUpOk) + " (retractable=" + std::to_string(spec.retractableGear) + "), AP engaged=" +
                       std::to_string(apEngagedClimb));

        // Level cruise at the scaled speed for 30 s
        if (hasAp) {
            ap.toggleAltitudeHold(p);
            ap.setTargetAltitudeFt(cruiseAltFt);
            ap.setTargetSpeedKts(vCruiseKts);
        }
        for (int i = 0; i < 600; ++i) {
            const float pAgl = static_cast<float>(p.getPosition().y) -
                               static_cast<float>(terrain.getHeightAt(p.getWorldPosition().x, p.getWorldPosition().z));
            FlightControlInput cmd;
            if (hasAp) {
                cmd = ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), pAgl, ApGuidanceSignals{}, 0.05f, ad, ae);
            } else {
                const float altM = static_cast<float>(p.getPosition().y);
                const float vsCmd = std::clamp((cruiseAltM - altM) * 0.25f, -3.0f, 3.0f);
                cmd = manualLaw(p, 90.0f, vsCmd, vCruiseKts / 1.94384f, 0.30f);
            }
            p.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, 0.05f, false);
            if (d.isCrashed()) break;
            if (i > 250) {
                maxAltErr = std::max(maxAltErr, std::abs(static_cast<float>(p.getPosition().y) * 3.28084f - cruiseAltFt));
                const float kts = p.getSpeed() * 1.94384f;
                minSpdKts = std::min(minSpdKts, kts);
                maxSpdKts = std::max(maxSpdKts, kts);
            }
        }
        apEngagedCruise = hasAp ? ap.isEngaged() : true;
        cruiseOk = apEngagedCruise && !d.isCrashed() && maxAltErr < 90.0f &&
                   minSpdKts > vCruiseKts * 0.85f && maxSpdKts < vCruiseKts * 1.15f;
        log.record(tag + "03-Cruise", cruiseOk,
                   std::to_string(static_cast<int>(cruiseAltFt)) + " ft / " + std::to_string(static_cast<int>(vCruiseKts)) +
                       " kt for 30 s: max alt error " + std::to_string(static_cast<int>(maxAltErr)) + " ft, speed " +
                       std::to_string(static_cast<int>(minSpdKts)) + "-" + std::to_string(static_cast<int>(maxSpdKts)) +
                       " kt, AP engaged=" + std::to_string(apEngagedCruise));

        // Autopilot engagement / disengagement cycle
        if (hasAp) {
            const bool engagedBefore = ap.isEngaged();
            ap.setMaster(false, p, "REGRESSION DISCONNECT");
            const bool offOk = !ap.isEngaged();
            for (int i = 0; i < 40; ++i) {
                const float altM = static_cast<float>(p.getPosition().y);
                const float vsCmd = std::clamp((cruiseAltM - altM) * 0.25f, -3.0f, 3.0f);
                const FlightControlInput cmd = manualLaw(p, 90.0f, vsCmd, vCruiseKts / 1.94384f, 0.30f);
                p.update(cmd, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
                const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
                d.processFrame(col, p, true, 0.05f);
            }
            const float manualAltFt = static_cast<float>(p.getPosition().y) * 3.28084f;
            const bool onAgain = ap.toggleMaster(p, true);
            const bool reOk = ap.isEngaged();
            apCycleOk = engagedBefore && offOk && onAgain && reOk && !d.isCrashed();
            log.record(tag + "04-ApCycle", apCycleOk,
                       "engaged before=" + std::to_string(engagedBefore) + ", disengaged=" + std::to_string(offOk) +
                           ", manual 2 s at " + std::to_string(static_cast<int>(manualAltFt)) + " ft, re-engaged=" +
                           std::to_string(onAgain) + "/" + std::to_string(reOk));
        } else {
            const bool m1 = ap.toggleMaster(p, true);
            ap.setMaster(true, p);
            ap.toggleSpeedHold(p);
            apCycleOk = (!m1 && !ap.isEngaged() && !ap.getState().speedHold && !d.isCrashed());
            log.record(tag + "04-ApCycle", apCycleOk,
                       std::string("spec autopilot=") + std::to_string(spec.autopilot) + " autothrottle=" +
                           std::to_string(spec.autothrottle) + " ils=" + std::to_string(spec.ils) +
                           ": toggleMaster refused=" + std::to_string(!m1) + ", master=" + std::to_string(ap.isEngaged()) +
                           ", speedHold=" + std::to_string(ap.getState().speedHold));
        }
    }

    // ---- Phase B: approach, touchdown, gear integrity, rollout ----
    {
        terrain.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        Aircraft p;
        DamageSystem d;
        Autopilot ap;
        IlsSystem ils;
        p.applySpec(spec, true);
        p.resetEnginesAndFuel(true, 0.70f);
        p.setGearDown(!spec.retractableGear, true);
        p.setFlapNotch(0, true, true);
        p.setOrientation(glm::angleAxis(-glm::radians(76.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        const float appStartX = -1100.0f;
        const float appStartY = rwY + (1510.0f - appStartX) * std::tan(glm::radians(3.0f)) + 6.0f;
        p.setPosition(glm::dvec3(static_cast<double>(appStartX), static_cast<double>(appStartY), -330.0));
        p.setSpeed(vAppStartMps, true);
        ils.setPreset(1); // HAAB 07R
        ils.update(p, terrain, city, appStartY - rwY);
        ap.reset(p);
        bool armed = true;
        if (hasAp) {
            ap.setMaster(true, p);
            ap.toggleSpeedHold(p);
            ap.setTargetSpeedKts(vAppKts);
            armed = ap.toggleApproachMode(ils.buildIlsGuidance().ilsLocValid);
        }
        bool locCaptured = false, gsCaptured = false, flapsFull = false, gearDown = false;
        bool touchdown = false, discOnTouch = false, flareRec = false;
        float touchZ = 0.0f, touchSpdKts = 0.0f, touchSinkMps = 0.0f;
        float flareSpdKts = 0.0f, flareSinkMps = 0.0f, flareOffsetM = 0.0f, flareRollDeg = 0.0f;
        GearStatus gearAtTouch = GearStatus::Intact;
        float hpAtTouch = 100.0f;
        for (int i = 0; i < 2600; ++i) {
            const float dt = 0.05f;
            const float curAgl = static_cast<float>(p.getPosition().y) - rwY;
            ils.update(p, terrain, city, curAgl);
            const IlsTelemetry& it = ils.getTelemetry();
            const ApGuidanceSignals guid = ils.buildIlsGuidance();
            if (it.locCaptured) locCaptured = true;
            if (it.gsCaptured) gsCaptured = true;
            if (!flareRec && i > 5 && curAgl < 9.0f) {
                flareRec = true;
                flareSpdKts = p.getSpeed() * 1.94384f;
                flareSinkMps = p.getVelocity().y;
                flareOffsetM = static_cast<float>(p.getWorldPosition().z + 240.0);
                flareRollDeg = p.getRollDegrees();
            }
            if (p.getFlapNotch() < 1 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(1)) p.stepFlaps(+1);
            if (p.getFlapNotch() < 2 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(2)) p.stepFlaps(+1);
            if (p.getFlapNotch() < 3 && p.getSpeed() <= Aircraft::getFlapMaxSafeSpeedMps(3)) p.stepFlaps(+1);
            if (p.getFlapNotch() == 3 && std::abs(p.getFlapAngleDegrees() - 30.0f) < 0.6f) flapsFull = true;
            if (spec.retractableGear && !p.isGearCommandedDown() && curAgl < 115.0f) p.toggleGear();
            if (p.getGearDeploymentState() == GearDeploymentState::Down) gearDown = true;
            FlightControlInput cmd;
            bool disc = false, emerg = false;
            if (hasAp) {
                cmd = ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), curAgl, guid, dt, disc, emerg);
            } else {
                // Manual final: localizer beam steering + geometric 3 deg path + speed control
                const float spdMps = std::max(20.0f, p.getSpeed());
                const float hdgCmd = wrap360Deg(guid.ilsCourseDeg +
                                                std::clamp(guid.ilsLocDevDots * 24.0f, -25.0f, 25.0f));
                const float geomAlt = rwY + static_cast<float>((1510.0 - p.getWorldPosition().x) * 0.05241);
                float vsCmd;
                if (curAgl < 9.0f) {
                    vsCmd = std::clamp(-0.022f * spdMps, -3.2f, -0.45f);
                } else {
                    vsCmd = std::clamp(-spdMps * 0.05241f + (geomAlt - static_cast<float>(p.getPosition().y)) * 0.22f,
                                       -7.0f, 1.0f);
                }
                const float vTgt = (curAgl < 9.0f) ? std::max(stallMps * 1.05f, vAppMps * 0.85f) : vAppMps;
                cmd = manualLaw(p, hdgCmd, vsCmd, vTgt, 0.32f);
            }
            p.update(cmd, dt, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, dt);
            terrain.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), false);
            city.update(p.getWorldPosition().x, p.getWorldPosition().z, p.getForward(), terrain, dt, false);
            if (d.isCrashed()) break;
            if (d.isGrounded() && i > 10) {
                touchdown = true;
                touchZ = static_cast<float>(p.getWorldPosition().z);
                touchSpdKts = d.getTouchdownSpeedKts();
                touchSinkMps = col.verticalSinkRate;
                gearAtTouch = d.getGearStatus();
                hpAtTouch = d.getHealthPercent();
                const float postAgl = col.aglAltitude;
                if (hasAp) {
                    ap.update(p, FlightControlInput{}, d, true, d.isGrounded(), postAgl, guid, dt, disc, emerg);
                    discOnTouch = (disc || !ap.isEngaged());
                } else {
                    discOnTouch = true; // manual flight: pilot already has control
                }
                break;
            }
        }
        const LandingOutcome touchOutcome = d.getLandingOutcome();
        log.record(tag + "05-Approach",
                   armed && locCaptured && gsCaptured && flapsFull && gearDown && !d.isCrashed(),
                   std::string(hasAp ? "APPR" : "manual final (no ILS spec)") + ": armed=" + std::to_string(armed) +
                       " LOC=" + std::to_string(locCaptured) + " GS=" + std::to_string(gsCaptured) +
                       " flaps30=" + std::to_string(flapsFull) + " gearDown=" + std::to_string(gearDown));
        log.record(tag + "06-Touchdown",
                   touchdown && discOnTouch && touchOutcome == LandingOutcome::SuccessfulRunwayLanding &&
                       std::abs(touchZ + 240.0f) < 25.0f,
                   std::string(hasAp ? "AP autoland" : "manual flare") + ": touchdown z=" +
                       std::to_string(static_cast<int>(touchZ)) + " (centerline -240), sink " +
                       std::to_string(touchSinkMps) + " m/s, outcome=" + std::to_string(static_cast<int>(touchOutcome)) +
                       " (1=success), AP disconnect on touchdown=" + std::to_string(discOnTouch) +
                       "; flare@9m: spd " + std::to_string(static_cast<int>(flareSpdKts)) + " kt, sink " +
                       std::to_string(flareSinkMps) + " m/s, offset " + std::to_string(flareOffsetM) + " m, roll " +
                       std::to_string(flareRollDeg) + " deg");
        log.record(tag + "07-TouchdownSpeed",
                   touchdown && touchSpdKts >= stallKts * 1.03f && touchSpdKts <= vAppKts * 1.20f,
                   "touchdown " + std::to_string(static_cast<int>(touchSpdKts)) + " kt; stall " +
                       std::to_string(static_cast<int>(stallKts)) + " kt; VAPP target " + std::to_string(static_cast<int>(vAppKts)) +
                       " kt; allowed " + std::to_string(static_cast<int>(stallKts * 1.03f)) + "-" +
                       std::to_string(static_cast<int>(vAppKts * 1.20f)) + " kt");

        // Rollout braking, engine shutdown and parked stability check
        bool stoppedOnRunway = false;
        float preBrakeSpeed = 0.0f;
        for (int i = 0; i < 600; ++i) {
            FlightControlInput brk;
            brk.throttle = (p.getThrottle() > 0.0f) ? -1.0f : 0.0f;
            brk.brake = 1.0f;
            p.update(brk, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            d.processFrame(col, p, true, 0.05f);
            if (preBrakeSpeed == 0.0f && p.getSpeed() > 0.0f) preBrakeSpeed = p.getSpeed();
            if (p.isGroundStopped() && p.getSpeed() == 0.0f && col.surfaceType == SurfaceType::AirportRunway) {
                stoppedOnRunway = true;
                break;
            }
        }
        p.commandEngineShutdown(-1);
        bool parkedSafe = true;
        for (int i = 0; i < 90; ++i) {
            p.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, d.getFlightModifiers());
            const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
            if (col.verticalSinkRate > 0.25f || p.getSpeed() > 0.001f) parkedSafe = false;
            d.processFrame(col, p, true, 0.05f);
        }
        bool off = true;
        for (int e = 0; e < spec.engineCount; ++e) off = off && p.getEngine(e).state == EngineLifecycleState::Off;
        log.record(tag + "08-GearIntegrity",
                   touchdown && gearAtTouch == GearStatus::Intact && d.getGearStatus() == GearStatus::Intact &&
                       !d.isCrashed() && hpAtTouch >= 99.0f && d.getHealthPercent() >= 99.0f,
                   "gear at touchdown=" + std::to_string(static_cast<int>(gearAtTouch)) + " (0=intact), gear at stop=" +
                       std::to_string(static_cast<int>(d.getGearStatus())) + ", HP at touchdown " +
                       std::to_string(static_cast<int>(hpAtTouch)) + "%, HP at stop " +
                       std::to_string(static_cast<int>(d.getHealthPercent())) + "%, crashed=" + std::to_string(d.isCrashed()) +
                       ", cause='" + d.getCrashReason() + "'");
        log.record(tag + "09-Rollout",
                   touchdown && stoppedOnRunway && parkedSafe && off && p.getFuelFlowKgPerHr() < 0.01f &&
                       d.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding,
                   "braked " + std::to_string(static_cast<int>(preBrakeSpeed)) + " m/s to 0 on RWY 07R (steps ok=" +
                       std::to_string(stoppedOnRunway) + "), parked stable=" + std::to_string(parkedSafe) +
                       ", engines off=" + std::to_string(off) + ", outcome=" +
                       std::to_string(static_cast<int>(d.getLandingOutcome())));
    }

    std::cout << "==================== REGRESSION SUMMARY [" << spec.id << "]: " << log.passed << " PASSED, "
              << log.failed << " FAILED ====================\n\n";
    return log.failed == 0;
}

bool runHardwareBenchmark(BenchmarkRenderContext& ctx, int framesPerStage) {
    if (!ctx.window || !ctx.terrain || !ctx.city || !ctx.aircraft || !ctx.camera ||
        !ctx.lighting || !ctx.weather || !ctx.hud || !ctx.skybox || !ctx.shadowMap ||
        !ctx.postProcess || !ctx.gfxSettings) {
        return false;
    }

    // Disable VSync temporarily to measure raw GTX 1050 Ti Max-Q GPU frame pacing
    glfwSwapInterval(0);

    const char* rendererStr = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    const char* vendorStr   = reinterpret_cast<const char*>(glGetString(GL_VENDOR));
    double totalVramMb = 0.0, baseUsedVramMb = 0.0;
    queryGpuVramMb(totalVramMb, baseUsedVramMb);

    std::cout << "\n==================== HARDWARE PERFORMANCE BENCHMARK (GTX 1050 Ti Max-Q) ====================\n";
    std::cout << "GPU Renderer: " << (rendererStr ? rendererStr : "Unknown")
              << " (" << (vendorStr ? vendorStr : "Unknown") << ")\n";
    if (totalVramMb > 0.0) {
        std::cout << std::fixed << std::setprecision(1)
                  << "Dedicated VRAM: " << totalVramMb << " MB (baseline used: " << baseUsedVramMb << " MB)\n";
    }
#ifndef GL_TIME_ELAPSED
#define GL_TIME_ELAPSED 0x88BF
#endif

    std::cout << std::left
              << std::setw(32) << "Scenario"
              << std::setw(10) << "Res"
              << std::setw(5)  << "AA"
              << std::setw(4)  << "CM"
              << std::setw(8)  << "AvgFPS"
              << std::setw(8)  << "MinFPS"
              << std::setw(8)  << "1%Low"
              << std::setw(8)  << "AvgMs"
              << std::setw(8)  << "MaxMs"
              << std::setw(8)  << "RAM"
              << std::setw(8)  << "VRAM"
              << "\n------------------------------------------------------------------------------------------------------------\n";

    struct BenchSpec {
        std::string label;
        QualityPreset preset;
        int resIdx;
        int overrideMsaa;    // -1 keeps preset default
        int overrideShadows; // -1 keeps preset default
        float timeHours;
        WeatherType wx;
        CameraMode camMode;
        bool extLightsOn;
        double x, z, alt;
    };

    const std::vector<BenchSpec> specs = {
        { "LOW   1280x720  Day  Chase",   QualityPreset::Low,    0, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "MED   1280x720  Day  Chase",   QualityPreset::Medium, 0, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  1280x720  Day  Chase",   QualityPreset::High,   0, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "ULTRA 1280x720  Day  Chase",   QualityPreset::Ultra,  0, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  1600x900  Day  Chase",   QualityPreset::High,   1, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  1920x1080 Day  Chase",   QualityPreset::High,   2, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "ULTRA 1920x1080 Day  Chase",   QualityPreset::Ultra,  2, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  720p MSAA0x   Chase",    QualityPreset::High,   0,  0, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  720p MSAA4x   Chase",    QualityPreset::High,   0,  4, -1, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  720p Shadow0  Chase",    QualityPreset::High,   0, -1,  0, 12.0f, WeatherType::Sunny,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  720p Day      Cockpit",  QualityPreset::High,   0, -1, -1, 12.0f, WeatherType::Sunny,  CameraMode::FirstPersonCockpit, false, -100.0, -320.0, 220.0 },
        { "HIGH  720p Night    Cockpit",  QualityPreset::High,   0, -1, -1, 22.5f, WeatherType::Cloudy, CameraMode::FirstPersonCockpit, false, 1750.0, -240.0, 180.0 },
        { "HIGH  720p Night LtsOFF Chase",QualityPreset::High,   0, -1, -1, 23.0f, WeatherType::Cloudy, CameraMode::ThirdPersonChase,   false, 1500.0, -240.0,  58.0 },
        { "HIGH  720p Night LtsON  Chase",QualityPreset::High,   0, -1, -1, 23.0f, WeatherType::Cloudy, CameraMode::ThirdPersonChase,   true,  1500.0, -240.0,  58.0 },
        { "HIGH  720p Night LtsON  Ckp",  QualityPreset::High,   0, -1, -1, 23.0f, WeatherType::Cloudy, CameraMode::FirstPersonCockpit, true,  1500.0, -240.0,  58.0 },
        { "HIGH 1080p Night LtsOFF Chase",QualityPreset::High,   2, -1, -1, 23.0f, WeatherType::Cloudy, CameraMode::ThirdPersonChase,   false, 1500.0, -240.0,  58.0 },
        { "HIGH 1080p Night LtsON  Chase",QualityPreset::High,   2, -1, -1, 23.0f, WeatherType::Cloudy, CameraMode::ThirdPersonChase,   true,  1500.0, -240.0,  58.0 },
        { "HIGH  720p Rainy    Chase",    QualityPreset::High,   0, -1, -1, 14.0f, WeatherType::Rainy,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  720p Foggy    Chase",    QualityPreset::High,   0, -1, -1, 08.0f, WeatherType::Foggy,  CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  720p Stormy   Chase",    QualityPreset::High,   0, -1, -1, 16.5f, WeatherType::Stormy, CameraMode::ThirdPersonChase,   false, -100.0, -320.0, 220.0 },
        { "HIGH  720p Snowy    Chase",    QualityPreset::High,   0, -1, -1, 15.0f, WeatherType::Snowy,  CameraMode::ThirdPersonChase,   false, -480.0,-1350.0, 290.0 }
    };

    const int nFrames = std::max(10, framesPerStage);
    std::vector<double> frameMs;
    frameMs.reserve(static_cast<size_t>(nFrames));

    constexpr int kPassCount = 7; // 0:Shd, 1:Ter, 2:City, 3:Acft, 4:SkyMist, 5:WxPart, 6:Post
    GLuint gpuQueries[kPassCount] = {};
    glGenQueries(kPassCount, gpuQueries);
    auto beginGpuPass = [&](int idx, bool record) {
        if (record) glBeginQuery(GL_TIME_ELAPSED, gpuQueries[idx]);
    };
    auto endGpuPass = [&](int idx, bool record) {
        if (record) glEndQuery(GL_TIME_ELAPSED);
        (void)idx;
    };

    for (const BenchSpec& s : specs) {
        GraphicsSettings cfg = GraphicsSettings::fromPreset(s.preset, s.resIdx);
        if (s.overrideMsaa >= 0) cfg.msaaSamples = s.overrideMsaa;
        if (s.overrideShadows >= 0) cfg.shadowQuality = s.overrideShadows;
        *ctx.gfxSettings = cfg;

        const int w = cfg.getTargetWidth();
        const int h = cfg.getTargetHeight();
        glfwSetWindowSize(ctx.window, w, h);
        glfwPollEvents();
        int fbW = w, fbH = h;
        glfwGetFramebufferSize(ctx.window, &fbW, &fbH);
        fbW = std::max(1, fbW);
        fbH = std::max(1, fbH);
        glViewport(0, 0, fbW, fbH);

        ctx.terrain->applyGraphicsSettings(cfg.textureQuality, cfg.anisotropyLevel, cfg.getLoadRadius(), cfg.getUnloadRadius());
        ctx.city->applyGraphicsSettings(cfg.getLoadRadius(), cfg.getUnloadRadius(), cfg.getLodDistanceScale(), cfg.getVegetationScale());
        ctx.weather->setParticleScale(cfg.getWeatherParticleScale());
        ctx.shadowMap->configure(cfg.getShadowMapResolution(), cfg.getShadowCascadeCount());
        ctx.postProcess->ensureSizeAndSamples(fbW, fbH, cfg.msaaSamples);

        ctx.aircraft->setGearDown(s.extLightsOn, true);
        ctx.aircraft->setExteriorLights({ s.extLightsOn, s.extLightsOn, s.extLightsOn, s.extLightsOn, s.extLightsOn, s.extLightsOn });
        ctx.aircraft->setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        ctx.aircraft->setSpeed(88.0f, true);
        ctx.aircraft->setPosition(glm::dvec3(s.x, s.alt, s.z));
        ctx.terrain->update(s.x, s.z, ctx.aircraft->getForward(), true);
        ctx.city->update(s.x, s.z, ctx.aircraft->getForward(), *ctx.terrain, 0.016f, true);

        ctx.camera->setMode(s.camMode);
        ctx.camera->snapToAircraft(*ctx.aircraft);
        ctx.lighting->setTimeHours(s.timeHours);
        ctx.weather->setAutoMode(false);
        ctx.weather->setWeather(s.wx, true);
        ctx.weather->update(0.016f, ctx.camera->getWorldPosition(), 1.0f);
        ctx.navSystem->update(*ctx.aircraft, *ctx.terrain, *ctx.city, 0.016f);
        ctx.ilsSystem->update(*ctx.aircraft, *ctx.terrain, *ctx.city, static_cast<float>(s.alt) - 42.0f);

        std::array<double, kPassCount> sumGpuMs{};
        double sumCpuWxMs = 0.0, sumCpuPreDrawMs = 0.0, sumCpuSwapMs = 0.0;
        double maxCpuMs = 0.0;
        double maxGpuSumMs = 0.0;
        int worstFrameIdx = -1;
        double worstFrameVal = -1.0;
        double worstWxMs = 0.0, worstDrwMs = 0.0, worstHudMs = 0.0, worstSwpMs = 0.0, worstFinMs = 0.0;

        auto renderBenchFrame = [&](int fIdx, bool recordGpu,
                                    double* outWxMs = nullptr, double* outDrwMs = nullptr,
                                    double* outHudMs = nullptr, double* outSwpMs = nullptr) {
            const float simTime = static_cast<float>(fIdx) * 0.016f + 1.0f;
            const double tw0 = glfwGetTime();
            ctx.weather->update(0.016f, ctx.camera->getWorldPosition(), simTime);
            const double tw1 = glfwGetTime();
            if (recordGpu) sumCpuWxMs += (tw1 - tw0) * 1000.0;

            const WeatherParams& wx = ctx.weather->getCurrentParams();
            const float flash = ctx.weather->getLightningFlash();
            const glm::vec3 effHorizon = ctx.lighting->getEffectiveHorizonColor(wx, flash);
            const glm::vec3 effZenith  = ctx.lighting->getEffectiveZenithColor(wx, flash);
            const glm::vec3 effLight   = ctx.lighting->getEffectiveLightColor(wx, flash);
            const float nightFac = ctx.lighting->getNightFactor();

            const bool isCkp = (s.camMode == CameraMode::FirstPersonCockpit);
            const float aspect = static_cast<float>(fbW) / static_cast<float>(fbH);
            const glm::mat4 proj = ctx.camera->getProjectionMatrix(aspect, isCkp ? 0.08f : 0.35f, cfg.getFarPlaneMeters());
            const glm::mat4 view = ctx.camera->getViewMatrix();
            const glm::mat4 vp = proj * view;
            const glm::dvec3 camWorld = ctx.camera->getWorldPosition();
            const glm::vec3 camRel = ctx.camera->getCameraRelativeRenderPos();
            const glm::mat4 airM = ctx.aircraft->getModelMatrix(camWorld);

            CockpitTelemetry cTel = Cockpit::buildTelemetry(
                *ctx.aircraft, FlightControlInput{}, *ctx.damageSystem, static_cast<float>(s.alt) - 42.0f,
                false, false, true, nightFac, 0.0f, 0.0f, 0.65f, true);
            cTel.mfdPage = s.extLightsOn ? 3 : 1;
            cTel.apState = ctx.autopilot->getState();
            cTel.gpsTel = ctx.navSystem->getTelemetry();
            cTel.ilsTel = ctx.ilsSystem->getTelemetry();
            cTel.gpsWaypoints = &ctx.navSystem->getWaypoints();
            if (isCkp) {
                ctx.cockpit->updateGpsMovingMapTexture(*ctx.navSystem, *ctx.aircraft, *ctx.terrain, *ctx.city);
                ctx.cockpit->updateDisplayTexture(cTel, simTime);
            }
            const double tw2 = glfwGetTime();
            if (recordGpu) sumCpuPreDrawMs += (tw2 - tw1) * 1000.0;

            beginGpuPass(0, recordGpu);
            if (ctx.shadowMap->isEnabled()) {
                ctx.shadowMap->updateCascades(camRel, ctx.camera->getForward(), ctx.lighting->getActiveLightDirection(),
                                              nightFac, wx.sunAttenuation);
                for (int c = 0; c < ctx.shadowMap->getCascadeCount(); ++c) {
                    ctx.shadowMap->beginCascade(c);
                    const glm::mat4& lightVP = ctx.shadowMap->getLightViewProj(c);
                    const Shader& shT = ctx.shadowMap->getTerrainShader();
                    shT.use();
                    shT.setMat4("uLightViewProj", lightVP);
                    ctx.terrain->renderShadowCascade(shT, camWorld, lightVP, c >= 1);
                    ctx.city->renderShadowCascade(ctx.shadowMap->getCityShader(), camWorld, lightVP,
                                                  ctx.shadowMap->getCascadeRadius(c), c, simTime);
                    if (c == 0) {
                        const Shader& shA = ctx.shadowMap->getAircraftShader();
                        shA.use();
                        shA.setMat4("uLightViewProj", lightVP);
                        ctx.aircraft->renderShadow(shA, camWorld);
                    }
                }
                ctx.shadowMap->endShadowPass(fbW, fbH);
            }
            endGpuPass(0, recordGpu);

            ctx.postProcess->beginScenePass();
            glClearColor(effHorizon.r * effHorizon.r, effHorizon.g * effHorizon.g, effHorizon.b * effHorizon.b, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

            // Render foreground/occluding geometry front-to-back (Aircraft -> City -> Terrain solid -> Water)
            // while keeping GPU timer query pass indices (3=Acft, 2=City, 1=Ter) unchanged.
            beginGpuPass(3, recordGpu);
            ctx.shadowMap->applyToShader(*ctx.aircraftShader, cfg.getShadowPcfTaps());
            ctx.lighting->applyToShader(*ctx.aircraftShader, static_cast<float>(s.alt), wx, flash);
            ctx.aircraft->applyExteriorLightsToShader(*ctx.aircraftShader, camWorld, nightFac, wx.cloudDarkness, simTime, false);
            ctx.aircraftShader->setMat4("uProjection", proj);
            ctx.aircraftShader->setMat4("uView", view);
            ctx.aircraftShader->setVec3("uCameraPos", camRel);
            ctx.aircraft->render(*ctx.aircraftShader, camWorld, isCkp, simTime, nightFac);
            if (isCkp) {
                ctx.aircraft->applyExteriorLightsToShader(*ctx.aircraftShader, camWorld, nightFac, wx.cloudDarkness, simTime, true);
                ctx.cockpit->render(*ctx.aircraftShader, airM, view, proj, camRel,
                                    ctx.lighting->getActiveLightDirection(), effLight,
                                    ctx.lighting->getAmbientColor(), cTel, CockpitControlId::None);
            }
            endGpuPass(3, recordGpu);

            beginGpuPass(2, recordGpu);
            ctx.shadowMap->applyToShader(*ctx.cityShader, cfg.getShadowPcfTaps());
            ctx.lighting->applyToShader(*ctx.cityShader, static_cast<float>(s.alt), wx, flash);
            ctx.aircraft->applyExteriorLightsToShader(*ctx.cityShader, camWorld, nightFac, wx.cloudDarkness, simTime, false);
            ctx.cityShader->setMat4("uProjection", proj);
            ctx.cityShader->setMat4("uView", view);
            ctx.cityShader->setVec3("uCameraPos", camRel);
            ctx.city->render(*ctx.cityShader, camWorld, vp, nightFac, simTime);
            endGpuPass(2, recordGpu);

            beginGpuPass(1, recordGpu);
            ctx.shadowMap->applyToShader(*ctx.terrainShader, cfg.getShadowPcfTaps());
            ctx.lighting->applyToShader(*ctx.terrainShader, static_cast<float>(s.alt), wx, flash);
            ctx.aircraft->applyExteriorLightsToShader(*ctx.terrainShader, camWorld, nightFac, wx.cloudDarkness, simTime, false);
            ctx.terrainShader->setMat4("uProjection", proj);
            ctx.terrainShader->setMat4("uView", view);
            ctx.terrainShader->setVec3("uCameraPos", camRel);
            ctx.terrain->renderSolid(*ctx.terrainShader, camWorld, vp, simTime);
            ctx.terrain->renderWater(*ctx.terrainShader, camWorld);
            endGpuPass(1, recordGpu);

            beginGpuPass(4, recordGpu);
            ctx.skybox->render(*ctx.skyboxShader, view, proj, ctx.lighting->getSunDirection(),
                               ctx.lighting->getMoonDirection(), effLight, effZenith, effHorizon,
                               ctx.lighting->getStarVisibility(), nightFac,
                               wx.cloudCoverage, wx.cloudDarkness, flash, wx.visibilityMeters,
                               cfg.getCloudOctaves(), simTime);
            ctx.skybox->renderClouds(view, proj, camWorld, ctx.lighting->getSunDirection(),
                                     effLight, effZenith, effHorizon, nightFac,
                                     wx.cloudCoverage, wx.cloudDarkness, flash, wx.visibilityMeters, simTime);
            ctx.lighting->renderValleyMist(proj, view, camWorld, static_cast<float>(s.alt), wx, flash, simTime);
            endGpuPass(4, recordGpu);

            beginGpuPass(5, recordGpu);
            ctx.weather->renderParticles(view, proj, ctx.camera->getForward(), effLight, simTime);
            endGpuPass(5, recordGpu);

            beginGpuPass(6, recordGpu);
            ctx.postProcess->endAndPresent(fbW, fbH, effLight, 0.25f, cfg.isBloomEnabled(), 1.08f);
            endGpuPass(6, recordGpu);
            const double th0 = glfwGetTime();

            HudTelemetry ht;
            ht.speedMps = ctx.aircraft->getSpeed();
            ht.altitudeM = ctx.aircraft->getPosition().y;
            ht.aglAltitudeM = static_cast<float>(s.alt) - 42.0f;
            ht.headingDeg = ctx.aircraft->getHeadingDegrees();
            ht.fps = 60.0f;
            ht.weatherType = s.wx;
            ht.cameraMode = ctx.camera->getModeName();
            ht.graphics = cfg;
            ht.cockpitView = isCkp;
            ctx.hud->render(fbW, fbH, ht, simTime);
            const double ts0 = glfwGetTime();
            glfwSwapBuffers(ctx.window);
            glfwPollEvents();
            const double ts1 = glfwGetTime();
            if (recordGpu) {
                sumCpuSwapMs += (ts1 - ts0) * 1000.0;
                maxCpuMs = std::max(maxCpuMs, (ts1 - tw0) * 1000.0);
                if (outWxMs)  *outWxMs  = (tw1 - tw0) * 1000.0;
                if (outDrwMs) *outDrwMs = (th0 - tw1) * 1000.0;
                if (outHudMs) *outHudMs = (ts0 - th0) * 1000.0;
                if (outSwpMs) *outSwpMs = (ts1 - ts0) * 1000.0;
            }
        };

        // 8-frame warmup so caches/shaders/FBO reallocations stabilize before timing
        for (int wIdx = 0; wIdx < 8; ++wIdx) {
            renderBenchFrame(wIdx, false);
        }
        glFinish();

        frameMs.clear();
        for (int f = 0; f < nFrames; ++f) {
            double cWx = 0.0, cDrw = 0.0, cHud = 0.0, cSwp = 0.0;
            const double t0 = glfwGetTime();
            renderBenchFrame(f + 8, true, &cWx, &cDrw, &cHud, &cSwp);
            const double tf0 = glfwGetTime();
            glFinish();
            const double t1 = glfwGetTime();
            const double fMs = (t1 - t0) * 1000.0;
            frameMs.push_back(fMs);
            if (fMs > worstFrameVal) {
                worstFrameVal = fMs;
                worstFrameIdx = f;
                worstWxMs = cWx;
                worstDrwMs = cDrw;
                worstHudMs = cHud;
                worstSwpMs = cSwp;
                worstFinMs = (t1 - tf0) * 1000.0;
            }
            double frameGpuTotal = 0.0;
            for (int p = 0; p < kPassCount; ++p) {
                GLuint64 ns = 0;
                glGetQueryObjectui64v(gpuQueries[p], GL_QUERY_RESULT, &ns);
                const double pMs = static_cast<double>(ns) * 1e-6;
                sumGpuMs[static_cast<size_t>(p)] += pMs;
                frameGpuTotal += pMs;
            }
            maxGpuSumMs = std::max(maxGpuSumMs, frameGpuTotal);
        }

        const double avgMs = std::accumulate(frameMs.begin(), frameMs.end(), 0.0) / static_cast<double>(frameMs.size());
        std::vector<double> sorted = frameMs;
        std::sort(sorted.begin(), sorted.end()); // Ascending ms; worst frame at back!
        const double maxMs = sorted.back();
        const double p99Ms = sorted[std::min(sorted.size() - 1, static_cast<size_t>(std::floor(0.99 * (sorted.size() - 1))))];

        double ramMb = 0.0, privMb = 0.0, totVram = 0.0, usedVram = 0.0;
        queryProcessMemoryMb(ramMb, privMb);
        queryGpuVramMb(totVram, usedVram);

        std::ostringstream resStr;
        resStr << w << "x" << h;
        std::cout << std::left << std::fixed << std::setprecision(1)
                  << std::setw(32) << s.label
                  << std::setw(10) << resStr.str()
                  << std::setw(5)  << (std::to_string(cfg.msaaSamples) + "x")
                  << std::setw(4)  << cfg.getShadowCascadeCount()
                  << std::setw(8)  << (1000.0 / std::max(0.01, avgMs))
                  << std::setw(8)  << (1000.0 / std::max(0.01, maxMs))
                  << std::setw(8)  << (1000.0 / std::max(0.01, p99Ms))
                  << std::setprecision(2)
                  << std::setw(8)  << avgMs
                  << std::setw(8)  << maxMs
                  << std::setprecision(1)
                  << std::setw(8)  << ramMb
                  << std::setw(8)  << usedVram
                  << "\n";

        const double invN = 1.0 / static_cast<double>(nFrames);
        const bool showProfile = (s.label.find("HIGH  1920x1080") != std::string::npos) ||
                                 (s.label.find("HIGH  1280x720") != std::string::npos) ||
                                 (s.label.find("Night Lts") != std::string::npos) ||
                                 (s.label.find("Rainy") != std::string::npos) ||
                                 (s.label.find("Foggy") != std::string::npos) ||
                                 (s.label.find("Stormy") != std::string::npos) ||
                                 (s.label.find("Snowy") != std::string::npos);
        if (showProfile) {
            std::cout << "   -> GPUms[Shd:" << std::setprecision(2) << sumGpuMs[0] * invN
                      << " Ter:" << sumGpuMs[1] * invN
                      << " City:" << sumGpuMs[2] * invN
                      << " Acft:" << sumGpuMs[3] * invN
                      << " Sky:" << sumGpuMs[4] * invN
                      << " WxP:" << sumGpuMs[5] * invN
                      << " Post:" << sumGpuMs[6] * invN
                      << " | MaxGpu:" << maxGpuSumMs
                      << "] WorstFr#" << worstFrameIdx
                      << "[Wx:" << worstWxMs
                      << " Drw:" << worstDrwMs
                      << " Hud:" << worstHudMs
                      << " Swp:" << worstSwpMs
                      << " Fin:" << worstFinMs << "]\n";
        }
    }

    glDeleteQueries(kPassCount, gpuQueries);
    std::cout << "============================================================================================================\n\n";
    glfwSwapInterval(1);
    return glGetError() == GL_NO_ERROR;
}

} // namespace FlightAudit
