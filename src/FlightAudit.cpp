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
                    ctx.terrain->renderShadowCascade(shT, camWorld, lightVP);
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
