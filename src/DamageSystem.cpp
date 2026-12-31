#include "DamageSystem.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

std::string formatCrashReason(ObstacleType obs, bool hardLanding, bool offRunway) {
    if (hardLanding) {
        return offRunway ? "OFF-RUNWAY HARD LANDING CRASH" : "EXTREMELY HARD LANDING CRASH";
    }
    switch (obs) {
    case ObstacleType::Mountain:         return "MOUNTAIN TERRAIN COLLISION";
    case ObstacleType::Terrain:          return offRunway ? "HIGH-SPEED OFF-RUNWAY TERRAIN IMPACT" : "TERRAIN IMPACT";
    case ObstacleType::Water:            return "HIGH-SPEED WATER IMPACT";
    case ObstacleType::Road:             return "ROADWAY IMPACT CRASH";
    case ObstacleType::Bridge:           return "BRIDGE STRUCTURE COLLISION";
    case ObstacleType::Runway:           return "RUNWAY IMPACT CRASH";
    case ObstacleType::Tree:             return "TREE CANOPY / TRUNK COLLISION";
    case ObstacleType::Building:         return "BUILDING / SKYSCRAPER COLLISION";
    case ObstacleType::AirportStructure: return "AIRPORT TERMINAL / TOWER COLLISION";
    case ObstacleType::Aircraft:         return "AIRCRAFT COLLISION";
    case ObstacleType::GroundVehicle:    return "ROAD VEHICLE COLLISION";
    case ObstacleType::StreetObstacle:   return "STREETLIGHT / ROAD OBSTACLE COLLISION";
    default:                             return "CRITICAL STRUCTURAL FAILURE";
    }
}

} // namespace

void DamageSystem::reset() {
    m_health = 100.0f;
    m_severity = DamageSeverity::None;
    m_engineStatus = EngineStatus::Nominal;
    m_gearStatus = GearStatus::Intact;
    m_landingOutcome = LandingOutcome::None;
    m_crashed = false;
    m_grounded = false;
    m_announcedSafeLanding = false;
    m_airborneTimer = 0.0f;
    m_cooldownTimer = 0.0f;
    m_bannerTimer = 0.0f;
    m_crashImpactSpeedKts = 0.0f;
    m_touchdownSpeedKts = 0.0f;
    m_touchdownSinkMps = 0.0f;
    m_touchdownDevM = 0.0f;
    m_touchdownHdgErrDeg = 0.0f;
    m_damageTorqueSign = glm::vec3(1.0f, 0.0f, 1.0f);
    m_lastGroundSurface = SurfaceType::AirportRunway;
    m_lastGroundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
    m_lastForward = glm::vec3(0.0f, 0.0f, -1.0f);
    m_statusBanner.clear();
    m_crashReason.clear();
}

void DamageSystem::markParkedOnGround() {
    reset();
    m_grounded = true;
}

void DamageSystem::onCrashModeChanged(bool enabled) {
    if (!enabled) {
        m_crashed = false;
        m_landingOutcome = LandingOutcome::None;
        m_crashReason.clear();
        m_cooldownTimer = 0.0f;
        m_statusBanner = "CRASH MODE DISABLED - INVULNERABLE";
        m_bannerTimer = 2.4f;
    } else {
        m_statusBanner = "CRASH MODE ENABLED";
        m_bannerTimer = 2.4f;
    }
}

void DamageSystem::setStatusBanner(const std::string& msg, float durationSec) {
    m_statusBanner = msg;
    m_bannerTimer = durationSec;
}

std::string DamageSystem::getActiveStatusBanner() const {
    if (m_bannerTimer > 0.0f && !m_statusBanner.empty()) {
        return m_statusBanner;
    }
    return {};
}

void DamageSystem::updateDerivedStates() {
    if (m_health <= 0.0f) {
        m_health = 0.0f;
        m_severity = DamageSeverity::Critical;
        m_engineStatus = EngineStatus::Failed;
        m_gearStatus = GearStatus::Collapsed;
        return;
    }
    if (m_health < 35.0f) {
        m_severity = DamageSeverity::Severe;
        m_engineStatus = EngineStatus::Critical;
    } else if (m_health < 70.0f) {
        m_severity = DamageSeverity::Moderate;
        m_engineStatus = EngineStatus::Degraded;
    } else if (m_health < 99.9f) {
        m_severity = DamageSeverity::Minor;
        m_engineStatus = EngineStatus::Nominal;
    } else {
        m_severity = DamageSeverity::None;
        m_engineStatus = EngineStatus::Nominal;
    }
}

FlightDamageModifiers DamageSystem::getFlightModifiers() const {
    FlightDamageModifiers mods;
    mods.onGround = m_grounded;
    if (m_grounded) {
        float drag = 1.6f;
        if (m_lastGroundSurface == SurfaceType::Road || m_lastGroundSurface == SurfaceType::Bridge) {
            drag = 3.6f;
        } else if (m_lastGroundSurface == SurfaceType::AirportGrass || m_lastGroundSurface == SurfaceType::Terrain) {
            drag = 7.5f;
        }
        if (m_gearStatus == GearStatus::Collapsed) drag += 12.0f;
        else if (m_gearStatus == GearStatus::Damaged) drag += 2.5f;
        mods.groundRollingDrag = drag;

        if (m_lastGroundSurface == SurfaceType::Road || m_lastGroundSurface == SurfaceType::AirportGrass ||
            m_lastGroundSurface == SurfaceType::Terrain) {
            mods.groundSlopeSin = m_lastGroundNormal.y *
                (m_lastGroundNormal.x * m_lastForward.x + m_lastGroundNormal.z * m_lastForward.z);
        }
    }
    if (m_crashed) {
        mods.controlsLocked = true;
        mods.controlAuthority = 0.0f;
        mods.maxSpeedScale = 0.0f;
        return mods;
    }
    switch (m_severity) {
    case DamageSeverity::Minor:
        mods.controlAuthority = 0.90f;
        mods.maxSpeedScale = 0.94f;
        break;
    case DamageSeverity::Moderate:
        mods.controlAuthority = 0.68f;
        mods.maxSpeedScale = 0.72f;
        mods.damagedTorqueBias = glm::vec3(0.02f, 0.0f, 0.09f * m_damageTorqueSign.z);
        break;
    case DamageSeverity::Severe:
        mods.controlAuthority = 0.42f;
        mods.maxSpeedScale = 0.45f;
        mods.damagedTorqueBias = glm::vec3(-0.04f, 0.03f, 0.22f * m_damageTorqueSign.z);
        break;
    default:
        break;
    }
    return mods;
}

DamageEventOutput DamageSystem::processFrame(const CollisionResult& col,
                                               Aircraft& aircraft,
                                               bool crashModeEnabled,
                                               float deltaTime) {
    DamageEventOutput out;
    const float dt = std::max(0.0f, deltaTime);

    if (m_cooldownTimer > 0.0f) {
        m_cooldownTimer = std::max(0.0f, m_cooldownTimer - dt);
    }
    if (m_bannerTimer > 0.0f) {
        m_bannerTimer = std::max(0.0f, m_bannerTimer - dt);
    }

    if (!crashModeEnabled) {
        m_crashed = false;
        m_grounded = false;
        m_landingOutcome = LandingOutcome::None;
        return out;
    }

    if (m_crashed) {
        m_landingOutcome = LandingOutcome::Crashed;
        return out; // Single-crash guarantee: ignore repeated collisions once wrecked
    }

    out.cautionAlertActive = col.approachingObstacleWarning || col.lowAltitudeWarning ||
                               col.approach.gearUpWarning || col.approach.tooLowWarning;

    if (!col.collided) {
        if (col.aglAltitude > 2.2f) {
            m_airborneTimer += dt;
            if (m_airborneTimer > 0.35f) {
                m_grounded = false;
                m_announcedSafeLanding = false;
                m_landingOutcome = LandingOutcome::None;
            }
        }
        return out;
    }

    m_airborneTimer = 0.0f;
    const float speed = aircraft.getSpeed();
    const float sinkRate = col.verticalSinkRate;
    const float rollDeg = std::abs(aircraft.getRollDegrees());
    const float pitchDeg = aircraft.getPitchDegrees();
    const glm::vec3 fwd = aircraft.getForward();
    const glm::vec3 up = aircraft.getUp();
    const bool uprightAttitude = (up.y > 0.74f && fwd.y > -0.34f && rollDeg < 26.0f);

    const bool isLandingSurface = !col.buildingCollision &&
        (col.obstacleType == ObstacleType::Runway ||
         col.obstacleType == ObstacleType::Road ||
         col.obstacleType == ObstacleType::Terrain ||
         col.obstacleType == ObstacleType::Bridge);

    auto recordTouchdown = [&](LandingOutcome outcome) {
        m_landingOutcome = outcome;
        m_touchdownSpeedKts = speed * 1.94384f;
        m_touchdownSinkMps = sinkRate;
        m_touchdownDevM = col.approach.runwayDetected ? col.approach.centerlineDeviationM : 0.0f;
        m_touchdownHdgErrDeg = col.approach.runwayDetected ? col.approach.headingErrorDeg : 0.0f;
    };

    auto finalizeLandingImpact = [&](float dmg,
                                     GearStatus nextGear,
                                     LandingOutcome survivalOutcome,
                                     const std::string& survivalBanner,
                                     bool offRunwayCrashFlag,
                                     float shakeInt,
                                     float shakeDur) {
        m_health = std::max(0.0f, m_health - dmg);
        m_gearStatus = nextGear;
        m_grounded = true;
        m_cooldownTimer = 0.65f;
        updateDerivedStates();

        out.hitTriggered = true;
        out.damageApplied = dmg;
        out.impactPos = col.impactWorldPos;
        out.impactNormal = col.impactNormal;
        out.shakeIntensity = shakeInt;
        out.shakeDuration = shakeDur;

        if (m_health <= 0.0f) {
            m_gearStatus = GearStatus::Collapsed;
            m_crashed = true;
            m_crashImpactSpeedKts = speed * 1.94384f;
            m_crashReason = formatCrashReason(col.obstacleType, true, offRunwayCrashFlag);
            recordTouchdown(LandingOutcome::Crashed);
            out.newCrashConfirmed = true;
            out.shakeIntensity = 1.6f;
            out.shakeDuration = 1.1f;
        } else {
            recordTouchdown(survivalOutcome);
            setStatusBanner(survivalBanner, 4.0f);
        }
    };

    // ------------------------------------------------------------------------
    // 1. Continuous Ground Rollout Support vs Initial Touchdown Evaluation
    // ------------------------------------------------------------------------
    if (isLandingSurface && uprightAttitude && col.gearContactCount > 0) {
        const SurfaceType surf = col.primaryLandingSurface;
        m_lastGroundSurface = surf;
        m_lastGroundNormal = col.impactNormal;
        m_lastForward = fwd;
        const bool isRunwaySurf = col.allTouchdownsOnRunway;
        const bool isTaxiwaySurf = (surf == SurfaceType::AirportTaxiway);
        const bool isApronSurf = (surf == SurfaceType::AirportApron);
        const bool isRoadSurf = (surf == SurfaceType::Road || surf == SurfaceType::Bridge);
        const bool isGrassOrField = (surf == SurfaceType::AirportGrass || surf == SurfaceType::Terrain);
        (void)isTaxiwaySurf;
        (void)isApronSurf;
        (void)isRoadSurf;

        if (m_grounded && m_cooldownTimer <= 0.0f && sinkRate < 4.5f) {
            // Rollout braking, rolling friction & stop latch now execute continuously in Aircraft::update().
            // Downgrade runway roll if drifting off the runway onto grass at speed.
            if (!isRunwaySurf && isGrassOrField && speed > 18.0f &&
                (m_landingOutcome == LandingOutcome::SuccessfulRunwayLanding ||
                 m_landingOutcome == LandingOutcome::HardRunwayLanding)) {
                m_landingOutcome = LandingOutcome::OffRunwayLanding;
                setStatusBanner("OFF-RUNWAY EXCURSION", 3.2f);
            }
            // High-speed skidding on rough open terrain (> 58 m/s) wears hull/gear cleanly without killing safe slow stops
            if (isGrassOrField && speed > 58.0f) {
                m_health = std::max(0.0f, m_health - 8.0f * dt);
                if (m_gearStatus == GearStatus::Intact) {
                    m_gearStatus = GearStatus::Damaged;
                }
                updateDerivedStates();
                if (m_health <= 0.0f) {
                    m_crashed = true;
                    m_landingOutcome = LandingOutcome::Crashed;
                    m_crashImpactSpeedKts = speed * 1.94384f;
                    m_crashReason = formatCrashReason(col.obstacleType, false, true);
                    out.hitTriggered = true;
                    out.newCrashConfirmed = true;
                    out.shakeIntensity = 1.6f;
                    out.shakeDuration = 1.1f;
                    out.impactPos = col.impactWorldPos;
                    out.impactNormal = col.impactNormal;
                }
            }
            return out;
        }

        if (m_cooldownTimer > 0.0f && sinkRate < 7.5f) {
            return out;
        }

        // 1A. Designated Airport Runway Touchdown (requires aligned heading, gear down, within bounds)
        if (isRunwaySurf) {
            const float hdgErr = col.approach.runwayDetected ? col.approach.headingErrorDeg : 0.0f;
            const float clDev = col.approach.runwayDetected ? std::abs(col.approach.centerlineDeviationM) : 0.0f;
            const float clLimit = col.approach.runwayDetected ? std::max(6.0f, col.approach.runwayHalfWidth - 1.5f) : 26.5f;

            if (!col.touchedWithGearDown) {
                const float dmg = 20.0f + speed * 0.28f + sinkRate * 3.5f;
                const GearStatus ng = (dmg > 45.0f) ? GearStatus::Collapsed : GearStatus::Damaged;
                const std::string banner = (aircraft.getGearDeploymentState() == GearDeploymentState::Moving)
                    ? "GEAR NOT LOCKED - UNSAFE RUNWAY TOUCHDOWN"
                    : "GEAR UP BELLY LANDING - OFF-NOMINAL";
                finalizeLandingImpact(dmg, ng, LandingOutcome::OffRunwayLanding,
                                      banner, false, 0.85f, 0.60f);
                return out;
            }

            if (sinkRate > 9.5f || speed > 152.0f || pitchDeg < -9.5f) {
                const float dmg = 55.0f + std::max(0.0f, sinkRate - 8.5f) * 14.0f + std::max(0.0f, speed - 110.0f) * 0.65f;
                const LandingOutcome outCat = (hdgErr <= 18.0f && speed <= 135.0f)
                    ? LandingOutcome::HardRunwayLanding
                    : LandingOutcome::OffRunwayLanding;
                finalizeLandingImpact(dmg, GearStatus::Collapsed, outCat,
                                      "EXTREMELY HARD RUNWAY LANDING - SEVERE DAMAGE", false, 1.15f, 0.80f);
                return out;
            }

            if (hdgErr > 18.0f || speed > 118.0f || clDev > clLimit) {
                const float dmg = 16.0f + std::max(0.0f, speed - 118.0f) * 0.55f +
                                  std::max(0.0f, hdgErr - 18.0f) * 0.35f + sinkRate * 1.3f;
                std::string msg = "OFF-RUNWAY / SHOULDER TOUCHDOWN";
                if (hdgErr > 18.0f) {
                    msg = "MISALIGNED RUNWAY TOUCHDOWN - GEAR DAMAGED";
                } else if (speed > 118.0f) {
                    msg = "EXCESSIVE APPROACH SPEED - TIRE / GEAR DAMAGE";
                }
                finalizeLandingImpact(dmg, GearStatus::Damaged, LandingOutcome::OffRunwayLanding,
                                      msg, false, 0.65f, 0.50f);
                return out;
            }

            if (sinkRate > 4.5f || rollDeg > 14.0f || hdgErr > 12.0f || m_gearStatus == GearStatus::Collapsed) {
                const float dmg = 14.0f + std::max(0.0f, sinkRate - 4.0f) * 3.2f + std::max(0.0f, rollDeg - 12.0f) * 0.6f;
                finalizeLandingImpact(dmg, GearStatus::Damaged, LandingOutcome::HardRunwayLanding,
                                      "HARD RUNWAY LANDING - LANDING GEAR DAMAGED", false, 0.55f, 0.45f);
                return out;
            }

            // Safe, aligned, within-bounds Runway Touchdown -> 0% structural damage!
            m_grounded = true;
            out.safeLandingTriggered = !m_announcedSafeLanding;
            if (!m_announcedSafeLanding) {
                recordTouchdown(LandingOutcome::SuccessfulRunwayLanding);
                if (aircraft.getThrottle() <= 0.55f) {
                    aircraft.setThrottle(0.0f); // Auto-idle thrust on safe touchdown for wheel braking
                }
                setStatusBanner((m_gearStatus == GearStatus::Damaged)
                    ? "RUNWAY TOUCHDOWN - CAUTION: DAMAGED GEAR"
                    : "SUCCESSFUL RUNWAY LANDING", 3.8f);
                m_announcedSafeLanding = true;
            }
            m_cooldownTimer = 0.25f;
            return out;
        }

        // 1B. Airport Apron or Runway Edge Straddle -> Off-Runway Landing
        if (isApronSurf || col.gearOnRunwayCount > 0) {
            if (!col.touchedWithGearDown || sinkRate > 7.5f || speed > 96.0f) {
                const float dmg = 36.0f + std::max(0.0f, speed - 58.0f) * 0.90f + sinkRate * 6.5f;
                finalizeLandingImpact(dmg, (dmg > 45.0f) ? GearStatus::Collapsed : GearStatus::Damaged,
                                      LandingOutcome::OffRunwayLanding,
                                      "HARD OFF-RUNWAY TOUCHDOWN", true, 0.85f, 0.60f);
                return out;
            }
            const float dmg = 7.0f + std::max(0.0f, speed - 50.0f) * 0.28f + sinkRate * 1.1f;
            finalizeLandingImpact(dmg, (dmg > 14.0f) ? GearStatus::Damaged : m_gearStatus,
                                  LandingOutcome::OffRunwayLanding,
                                  "OFF-RUNWAY LANDING", false, 0.42f, 0.35f);
            return out;
        }

        // 1C. Unauthorized Taxiway Landing
        if (isTaxiwaySurf) {
            if (!col.touchedWithGearDown || sinkRate > 7.5f || speed > 102.0f) {
                const float dmg = 34.0f + std::max(0.0f, speed - 60.0f) * 0.85f + sinkRate * 6.0f;
                finalizeLandingImpact(dmg, (dmg > 45.0f) ? GearStatus::Collapsed : GearStatus::Damaged,
                                      LandingOutcome::UnauthorizedTaxiway,
                                      "HARD TAXIWAY IMPACT - GEAR DAMAGED", false, 0.80f, 0.55f);
                return out;
            }
            const float dmg = (speed <= 72.0f && sinkRate <= 4.2f) ? 4.0f : (9.0f + std::max(0.0f, speed - 60.0f) * 0.25f);
            finalizeLandingImpact(dmg, (dmg > 12.0f) ? GearStatus::Damaged : m_gearStatus,
                                  LandingOutcome::UnauthorizedTaxiway,
                                  "UNAUTHORIZED LANDING - TAXIWAY", false, 0.35f, 0.30f);
            return out;
        }

        // 1D. Paved Road / Bridge Emergency Landing
        if (isRoadSurf) {
            const bool flatRoad = (col.impactNormal.y >= 0.90f);
            if (flatRoad && col.touchedWithGearDown && speed <= 80.0f && sinkRate <= 4.8f && rollDeg <= 14.0f && m_gearStatus != GearStatus::Collapsed) {
                const float dmg = (speed <= 52.0f && sinkRate <= 3.2f)
                    ? 4.0f
                    : (9.0f + std::max(0.0f, speed - 48.0f) * 0.32f + sinkRate * 1.5f);
                const GearStatus ng = (dmg > 14.0f) ? GearStatus::Damaged : m_gearStatus;
                finalizeLandingImpact(dmg, ng, LandingOutcome::EmergencyRoad,
                                      "EMERGENCY LANDING - ROAD", true, 0.45f, 0.38f);
                return out;
            }
            const float slopePenalty = std::max(0.0f, 1.0f - col.impactNormal.y) * 180.0f;
            const float dmg = 32.0f + std::max(0.0f, speed - 45.0f) * 0.95f + sinkRate * 7.2f + slopePenalty;
            finalizeLandingImpact(dmg, (dmg > 45.0f) ? GearStatus::Collapsed : GearStatus::Damaged,
                                  LandingOutcome::EmergencyRoad,
                                  "HARD EMERGENCY ROAD LANDING - MAJOR DAMAGE", true, 0.85f, 0.65f);
            return out;
        }

        // 1E. Grass, Airport Field, or Flat Open Terrain Emergency Landing Anywhere
        const bool flatField = (col.impactNormal.y >= 0.90f);
        if (flatField && col.touchedWithGearDown && speed <= 74.0f && sinkRate <= 4.6f && rollDeg <= 15.0f && m_gearStatus != GearStatus::Collapsed) {
            const float dmg = 10.0f + std::max(0.0f, speed - 35.0f) * 0.25f + sinkRate * 1.4f;
            const GearStatus ng = (speed > 55.0f || sinkRate > 3.6f) ? GearStatus::Damaged : m_gearStatus;
            finalizeLandingImpact(dmg, ng, LandingOutcome::EmergencyGrassField,
                                  "EMERGENCY LANDING - GRASS/FIELD", true, 0.48f, 0.40f);
            return out;
        }

        if (col.impactNormal.y >= 0.86f && speed <= 94.0f && sinkRate <= 7.5f) {
            const float dmg = 30.0f + std::max(0.0f, speed - 55.0f) * 0.80f + sinkRate * 5.0f;
            finalizeLandingImpact(dmg, (dmg > 48.0f) ? GearStatus::Collapsed : GearStatus::Damaged,
                                  LandingOutcome::EmergencyGrassField,
                                  "HARD EMERGENCY LANDING - GRASS/FIELD", true, 0.80f, 0.58f);
            return out;
        }

        // High-speed or steep off-runway slam -> harsh damage or crash
        const float slopePenalty = std::max(0.0f, 1.0f - col.impactNormal.y) * 200.0f;
        const float dmg = 42.0f + std::max(0.0f, speed - 35.0f) * 0.95f + sinkRate * 7.8f + slopePenalty;
        finalizeLandingImpact(dmg, (dmg > 45.0f) ? GearStatus::Collapsed : GearStatus::Damaged,
                              LandingOutcome::OffRunwayLanding,
                              "HARD OFF-RUNWAY IMPACT - MAJOR DAMAGE", true,
                              std::clamp(0.65f + dmg * 0.01f, 0.6f, 1.6f), 0.75f);
        return out;
    }

    // ------------------------------------------------------------------------
    // 2. Obstacle / Steep Impact Evaluation (Mountains, Water, Buildings, Vehicles, Trees, Aircraft)
    // ------------------------------------------------------------------------
    if (m_cooldownTimer > 0.0f && col.headOnAlignment < 0.58f && col.impactNormalSpeed < 26.0f) {
        return out;
    }

    const glm::dvec3 toImpact = col.impactWorldPos - aircraft.getWorldPosition();
    const float rightDot = glm::dot(glm::vec3(toImpact), aircraft.getRight());
    m_damageTorqueSign.z = (rightDot >= 0.0f) ? 1.0f : -1.0f;

    float damage = 0.0f;
    const float vNorm = col.impactNormalSpeed;
    const float align = col.headOnAlignment;

    if (col.obstacleType == ObstacleType::Tree) {
        if (speed < 48.0f && align < 0.40f) {
            damage = 14.0f + speed * 0.30f;
        } else if (speed < 80.0f && align < 0.65f) {
            damage = 32.0f + speed * 0.45f;
        } else {
            damage = 70.0f + speed * 0.60f;
        }
    } else if (col.obstacleType == ObstacleType::Water) {
        if (speed < 28.0f && sinkRate < 3.5f && uprightAttitude) {
            damage = 42.0f + speed * 0.70f; // Survivable low-speed emergency water ditching
        } else {
            damage = 85.0f + speed * 0.65f;
        }
    } else {
        const bool aircraftOrBridge = (col.obstacleType == ObstacleType::Aircraft ||
                                       col.obstacleType == ObstacleType::Bridge ||
                                       col.obstacleType == ObstacleType::GroundVehicle);
        const float energyTerm = vNorm * 1.85f + speed * (0.28f + 0.72f * align);
        damage = energyTerm * (aircraftOrBridge ? 1.20f : 1.0f);
        if (align > 0.58f && speed > 45.0f) {
            damage = std::max(damage, 105.0f);
        } else {
            damage = std::clamp(damage, 12.0f, 110.0f);
        }
    }

    m_health = std::max(0.0f, m_health - damage);
    m_cooldownTimer = 0.38f;
    updateDerivedStates();

    // Propagate structural collision damage to the affected left/right turbofan unit
    if (m_health <= 0.0f) {
        aircraft.failEngine(-1);
    } else if (damage >= 16.0f) {
        const int struckSide = (rightDot >= 0.0f) ? 1 : 0;
        const float curH = aircraft.getEngine(struckSide).health01;
        aircraft.setEngineHealth(struckSide, std::max(0.0f, curH - damage * 0.015f));
        if (std::abs(rightDot) < 1.2f && damage >= 28.0f) {
            const int otherSide = 1 - struckSide;
            aircraft.setEngineHealth(otherSide, std::max(0.15f, aircraft.getEngine(otherSide).health01 - damage * 0.008f));
        }
    }

    out.hitTriggered = true;
    out.damageApplied = damage;
    out.impactPos = col.impactWorldPos;
    out.impactNormal = col.impactNormal;
    out.shakeIntensity = std::clamp(0.45f + damage * 0.012f, 0.45f, 1.6f);
    out.shakeDuration = std::clamp(0.35f + damage * 0.008f, 0.35f, 1.1f);

    if (m_health <= 0.0f) {
        m_crashed = true;
        m_landingOutcome = LandingOutcome::Crashed;
        m_crashImpactSpeedKts = speed * 1.94384f;
        m_crashReason = formatCrashReason(col.obstacleType, false, false);
        out.newCrashConfirmed = true;
        out.shakeIntensity = 1.65f;
        out.shakeDuration = 1.20f;
    } else if (col.obstacleType == ObstacleType::Water) {
        m_grounded = true;
        recordTouchdown(LandingOutcome::OffRunwayLanding);
        setStatusBanner("EMERGENCY WATER DITCHING - SEVERE DAMAGE", 3.8f);
    } else if (m_severity == DamageSeverity::Severe) {
        setStatusBanner(std::string(Collision::getObstacleName(col.obstacleType)) + " HIT - ENGINE FIRE / CRITICAL", 3.8f);
    } else if (m_severity == DamageSeverity::Moderate) {
        setStatusBanner(std::string(Collision::getObstacleName(col.obstacleType)) + " HIT - ENGINE DEGRADED / SMOKE", 3.5f);
    } else {
        setStatusBanner(std::string(Collision::getObstacleName(col.obstacleType)) + " SCRAPE - MINOR DAMAGE", 2.8f);
    }

    return out;
}

DamageEventOutput DamageSystem::applyBirdStrike(const BirdStrikeEvent& strike,
                                               Aircraft& aircraft,
                                               bool crashModeEnabled) {
    DamageEventOutput out;
    if (strike.zone == BirdStrikeZone::None) {
        return out;
    }

    out.impactPos = strike.worldPos;
    out.impactNormal = strike.normal;

    if (!crashModeEnabled) {
        // Crash Mode OFF: no damage, no warning banner, no impact feedback.
        return out;
    }

    out.hitTriggered = true;
    if (m_crashed) {
        return out;
    }

    const float energyKj = strike.energyJ / 1000.0f;
    const bool engineZone = (strike.zone == BirdStrikeZone::EngineLeft ||
                             strike.zone == BirdStrikeZone::EngineRight);
    const int engineIdx = (strike.zone == BirdStrikeZone::EngineLeft) ? 0 : 1;

    float damage = 0.0f;
    switch (strike.zone) {
    case BirdStrikeZone::EngineLeft:
    case BirdStrikeZone::EngineRight:
        damage = std::clamp(6.0f + energyKj * 1.6f, 5.0f, 34.0f);
        break;
    case BirdStrikeZone::Windshield:
        damage = std::clamp(2.0f + energyKj * 0.85f, 2.0f, 18.0f);
        break;
    case BirdStrikeZone::Nose:
        damage = std::clamp(1.5f + energyKj * 0.45f, 1.5f, 12.0f);
        break;
    default:
        damage = std::clamp(1.0f + energyKj * 0.25f, 1.0f, 8.0f);
        break;
    }

    bool engineFailed = false;
    if (engineZone) {
        // Large birds at high closing speed can take a turbofan out completely.
        engineFailed = (strike.energyJ >= 9000.0f) || (damage >= 30.0f);
        if (engineFailed) {
            aircraft.failEngine(engineIdx);
        } else {
            const float healthLoss = std::clamp(damage * 0.035f, 0.10f, 0.55f);
            aircraft.setEngineHealth(engineIdx, std::max(0.06f, aircraft.getEngine(engineIdx).health01 - healthLoss));
        }
    }

    m_health = std::max(0.0f, m_health - damage);
    m_cooldownTimer = 0.60f;
    updateDerivedStates();

    out.damageApplied = damage;
    out.shakeIntensity = std::clamp(0.35f + damage * 0.018f, 0.35f, 1.35f);
    out.shakeDuration = engineZone ? 0.55f : 0.38f;

    if (m_health <= 0.0f) {
        m_crashed = true;
        m_landingOutcome = LandingOutcome::Crashed;
        m_crashImpactSpeedKts = aircraft.getSpeed() * 1.94384f;
        m_crashReason = "BIRD STRIKE - STRUCTURAL LOSS";
        out.newCrashConfirmed = true;
        out.shakeIntensity = 1.5f;
        out.shakeDuration = 1.0f;
        return out;
    }

    if (engineZone) {
        if (engineFailed) {
            setStatusBanner(std::string("BIRD STRIKE - ") + BirdSystem::getZoneName(strike.zone) + " FAILURE", 4.2f);
        } else {
            setStatusBanner(std::string("BIRD STRIKE - ") + BirdSystem::getZoneName(strike.zone) + " DAMAGE", 3.6f);
        }
    } else if (strike.zone == BirdStrikeZone::Windshield) {
        setStatusBanner("BIRD STRIKE - WINDSHIELD IMPACT", 3.4f);
    } else if (strike.zone == BirdStrikeZone::Nose) {
        setStatusBanner("BIRD STRIKE - NOSE IMPACT", 3.0f);
    } else {
        setStatusBanner("BIRD STRIKE - AIRFRAME IMPACT", 2.8f);
    }

    return out;
}

const char* DamageSystem::getSeverityLabel(DamageSeverity sev) {
    switch (sev) {
    case DamageSeverity::None:     return "INTACT";
    case DamageSeverity::Minor:    return "MINOR";
    case DamageSeverity::Moderate: return "MODERATE";
    case DamageSeverity::Severe:   return "SEVERE";
    case DamageSeverity::Critical: return "CRITICAL";
    default:                       return "INTACT";
    }
}

const char* DamageSystem::getEngineLabel(EngineStatus eng) {
    switch (eng) {
    case EngineStatus::Nominal:  return "NOMINAL";
    case EngineStatus::Degraded: return "DEGRADED";
    case EngineStatus::Critical: return "CRITICAL";
    case EngineStatus::Failed:   return "FAILED";
    default:                     return "NOMINAL";
    }
}

const char* DamageSystem::getGearLabel(GearStatus gear) {
    switch (gear) {
    case GearStatus::Intact:    return "OK";
    case GearStatus::Damaged:   return "DAMAGED";
    case GearStatus::Collapsed: return "COLLAPSED";
    default:                    return "OK";
    }
}

const char* DamageSystem::getLandingOutcomeLabel(LandingOutcome outcome) {
    switch (outcome) {
    case LandingOutcome::SuccessfulRunwayLanding: return "SUCCESSFUL RUNWAY LANDING";
    case LandingOutcome::HardRunwayLanding:       return "HARD RUNWAY LANDING";
    case LandingOutcome::EmergencyGrassField:     return "EMERGENCY LANDING - GRASS/FIELD";
    case LandingOutcome::EmergencyRoad:           return "EMERGENCY LANDING - ROAD";
    case LandingOutcome::UnauthorizedTaxiway:     return "UNAUTHORIZED LANDING - TAXIWAY";
    case LandingOutcome::OffRunwayLanding:        return "OFF-RUNWAY LANDING";
    case LandingOutcome::Crashed:                 return "CRASHED";
    default:                                      return "NONE";
    }
}
