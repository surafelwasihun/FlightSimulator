#include "Collision.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace {

struct AirframeProbe {
    glm::dvec3 worldPos;
    double clearance;
};

// Accurate 7-point airframe envelope matching models/aircraft.obj bounds:
// Wingspan [-6.84..6.84], Vertical [-0.61..2.75], Length [-6.80..6.68]
std::array<AirframeProbe, 7> buildAirframeProbes(const Aircraft& aircraft) {
    const glm::dvec3 pos = aircraft.getWorldPosition();
    const glm::dvec3 fwd(aircraft.getForward());
    const glm::dvec3 right(aircraft.getRight());
    const glm::dvec3 up(aircraft.getUp());

    const AircraftSpec& spec = aircraft.getSpec();
    const double gearProg = static_cast<double>(aircraft.getGearDeployProgress());
    const double bellyOff = static_cast<double>(spec.bellyClearanceM - 0.36f * (1.0f - static_cast<float>(gearProg)));
    const double bellyPad = 0.04 + 0.14 * gearProg;
    const double heightScale = static_cast<double>(spec.heightM) / 4.2;
    const double cabinHeight = 0.55 * heightScale;
    const double cabinPad = std::min(1.6, 0.85 * heightScale);

    return {{
        { pos - up * bellyOff,                                         bellyPad }, // Main gear / belly bottom
        { pos + fwd * static_cast<double>(spec.probeNoseForwardM),     0.45 },     // Nose radome tip
        { pos - fwd * static_cast<double>(spec.probeTailAftM) + up * static_cast<double>(spec.probeTailTopM), 0.50 }, // Tail fin top
        { pos - fwd * static_cast<double>(spec.probeTailAftM) * 0.985 - up * 0.35 * heightScale, 0.30 }, // Aft ventral tail
        { pos - right * static_cast<double>(spec.probeWingHalfSpanM) + up * static_cast<double>(spec.probeWingHeightM), 0.38 }, // Left wingtip
        { pos + right * static_cast<double>(spec.probeWingHalfSpanM) + up * static_cast<double>(spec.probeWingHeightM), 0.38 }, // Right wingtip
        { pos + up * cabinHeight,                                      cabinPad } // Mid fuselage cabin
    }};
}

double sampleEffectiveSurfaceHeight(double worldX,
                                    double worldZ,
                                    double probeY,
                                    const Terrain& terrain,
                                    const City* city,
                                    SurfaceType& outSurfaceType) {
    const float terrainH = terrain.getHeightAt(worldX, worldZ);
    const float waterLvl = terrain.getWaterLevel();
    float groundFloor = terrainH;
    SurfaceType baseType = SurfaceType::Terrain;
    if (terrainH < waterLvl - 0.05f) {
        groundFloor = waterLvl;
        baseType = SurfaceType::Water;
    }

    if (city == nullptr) {
        outSurfaceType = baseType;
        return static_cast<double>(groundFloor);
    }

    float citySurfaceY = groundFloor;
    const SurfaceType cityType = city->classifySurfaceAt(worldX, worldZ, terrain, citySurfaceY);
    if (cityType == SurfaceType::Bridge) {
        // Allow aircraft flying cleanly below elevated viaducts/overpasses to pass unobstructed!
        if (probeY < static_cast<double>(citySurfaceY - 1.45f)) {
            outSurfaceType = baseType;
            return static_cast<double>(groundFloor);
        }
        outSurfaceType = SurfaceType::Bridge;
        return static_cast<double>(citySurfaceY);
    }

    if (citySurfaceY >= groundFloor - 0.15f && cityType != SurfaceType::Terrain) {
        outSurfaceType = cityType;
        return static_cast<double>(std::max(groundFloor, citySurfaceY));
    }

    outSurfaceType = baseType;
    return static_cast<double>(groundFloor);
}

ObstacleType classifyGroundObstacle(SurfaceType surfType, double worldX, double worldZ, const Terrain& terrain) {
    switch (surfType) {
    case SurfaceType::Water:         return ObstacleType::Water;
    case SurfaceType::Bridge:        return ObstacleType::Bridge;
    case SurfaceType::Road:          return ObstacleType::Road;
    case SurfaceType::AirportRunway:
    case SurfaceType::AirportTaxiway:
    case SurfaceType::AirportApron:  return ObstacleType::Runway;
    case SurfaceType::AirportGrass:  return ObstacleType::Terrain;
    default: {
        const float h = terrain.getHeightAt(worldX, worldZ);
        const glm::vec3 n = terrain.getNormalAt(worldX, worldZ);
        return (h > 115.0f || n.y < 0.86f) ? ObstacleType::Mountain : ObstacleType::Terrain;
    }
    }
}

void populateImpactKinematics(CollisionResult& res, const Aircraft& aircraft) {
    const glm::vec3 vel = aircraft.getVelocity();
    const glm::vec3 fwd = aircraft.getForward();
    const float intoNorm = std::max(0.0f, -glm::dot(vel, res.impactNormal));
    res.impactNormalSpeed = std::max(res.impactNormalSpeed, intoNorm);
    res.verticalSinkRate = std::max(res.verticalSinkRate, std::max(0.0f, -vel.y));
    res.headOnAlignment = std::max(res.headOnAlignment, std::clamp(-glm::dot(fwd, res.impactNormal), 0.0f, 1.0f));
}

RunwayApproachState evaluateRunwayApproach(const Aircraft& aircraft,
                                           const Terrain& terrain,
                                           const City* city,
                                           float aglAltitude) {
    RunwayApproachState ap;
    if (city == nullptr) {
        return ap;
    }

    const glm::dvec3 pos = aircraft.getWorldPosition();
    const RunwayDescriptor rw = city->queryNearestRunway(pos.x, pos.z, terrain);
    if (!rw.valid) {
        return ap;
    }

    const double distCenter = std::hypot(pos.x - rw.centerX, pos.z - rw.centerZ);
    const float heightAboveRw = static_cast<float>(pos.y) - rw.surfaceY;
    if (distCenter > 4600.0 || heightAboveRw > 900.0f) {
        return ap;
    }

    ap.runwayDetected = true;
    ap.airportCode = rw.airportCode;
    ap.runwayDesignator = rw.designator;
    ap.runwayCenterX = rw.centerX;
    ap.runwayCenterZ = rw.centerZ;
    ap.runwaySurfaceY = rw.surfaceY;
    ap.runwayHalfLength = rw.halfLength;
    ap.runwayHalfWidth = rw.halfWidth;

    const glm::vec3 fwd = aircraft.getForward();
    const glm::vec3 fwdXZ = glm::normalize(glm::vec3(fwd.x, 0.0f, fwd.z) + glm::vec3(0.0f, 0.0f, -1e-5f));
    const float axisDot = glm::dot(fwdXZ, rw.axisDir);
    const glm::vec3 alignedDir = (axisDot >= 0.0f) ? rw.axisDir : -rw.axisDir;
    const glm::vec3 rightVec(-alignedDir.z, 0.0f, alignedDir.x);

    const glm::vec3 relPos(static_cast<float>(pos.x - rw.centerX), 0.0f, static_cast<float>(pos.z - rw.centerZ));
    const float alongPos = glm::dot(relPos, alignedDir);
    const float crossDev = glm::dot(relPos, rightVec);

    ap.centerlineDeviationM = crossDev;
    ap.headingErrorDeg = glm::degrees(std::acos(glm::clamp(std::abs(axisDot), 0.0f, 1.0f)));
    ap.onRunwayFootprintXZ = (std::abs(alongPos) <= rw.halfLength) && (std::abs(crossDev) <= rw.halfWidth);

    if (alongPos < -rw.halfLength) {
        ap.distanceToThresholdM = -(alongPos + rw.halfLength);
    } else if (alongPos <= rw.halfLength) {
        ap.distanceToThresholdM = 0.0f;
    } else {
        ap.distanceToThresholdM = -(alongPos - rw.halfLength);
    }

    const float aimAlong = -std::max(0.0f, rw.halfLength - 300.0f);
    const float distToAim = std::max(50.0f, aimAlong - alongPos);
    const float idealH = distToAim * std::tan(glm::radians(3.6f));
    ap.glideSlopeErrorM = heightAboveRw - idealH;

    ap.alignedHeading = (ap.headingErrorDeg <= 12.0f);
    ap.alignedCenterline = (std::abs(crossDev) <= std::max(6.0f, rw.halfWidth - 3.0f));

    const bool relevantZone = ap.onRunwayFootprintXZ ||
                              (alongPos <= rw.halfLength && ap.distanceToThresholdM < 3400.0f);
    if (relevantZone) {
        const float sinkRate = std::max(0.0f, -aircraft.getVelocity().y);
        const float rollDeg = std::abs(aircraft.getRollDegrees());
        const float spd = aircraft.getSpeed();

        ap.misalignedWarning = (ap.headingErrorDeg > 14.0f);
        ap.offCenterlineWarning = (std::abs(crossDev) > rw.halfWidth);
        ap.tooHighWarning = (aglAltitude > 4.0f && ap.distanceToThresholdM < 2800.0f && ap.glideSlopeErrorM > 30.0f);
        ap.tooLowWarning = (aglAltitude > 5.0f && distToAim > 160.0f && ap.distanceToThresholdM > 40.0f &&
                            ap.glideSlopeErrorM < -16.0f && heightAboveRw < 95.0f);
        ap.excessiveSpeedWarning = (aglAltitude < 180.0f && spd > 108.0f);
        ap.highSinkWarning = (aglAltitude < 160.0f && sinkRate > 6.5f);
        ap.highBankWarning = (aglAltitude < 150.0f && rollDeg > 15.0f);
        ap.gearUpWarning = (aglAltitude < 220.0f && !aircraft.isGearDown());
    }
    return ap;
}

CollisionResult resolveGroundAndRoadSurface(Aircraft& aircraft,
                                            const Terrain& terrain,
                                            const City* city,
                                            bool crashModeEnabled) {
    CollisionResult result;
    const glm::dvec3 pos = aircraft.getWorldPosition();
    const glm::dvec3 fwd(aircraft.getForward());
    const glm::dvec3 up(aircraft.getUp());
    const std::array<AirframeProbe, 7> probes = buildAirframeProbes(aircraft);
    const std::array<glm::dvec3, 3> gearPts = aircraft.getLandingGearContactPoints();

    SurfaceType centerSurfaceType = SurfaceType::Terrain;
    const double centerSurfY = sampleEffectiveSurfaceHeight(pos.x, pos.z, pos.y, terrain, city, centerSurfaceType);
    result.surfaceType = centerSurfaceType;
    result.primaryLandingSurface = centerSurfaceType;
    result.groundHeight = static_cast<float>(centerSurfY);
    result.touchedWithGearDown = aircraft.isGearDown();

    double maxPenetration = 0.0;
    double minAgl = std::numeric_limits<double>::max();
    glm::dvec3 dominantProbePos = pos;
    SurfaceType dominantSurfaceType = centerSurfaceType;

    for (const AirframeProbe& probe : probes) {
        SurfaceType pSurfType = SurfaceType::Terrain;
        const double surfaceY = sampleEffectiveSurfaceHeight(probe.worldPos.x, probe.worldPos.z, probe.worldPos.y, terrain, city, pSurfType);
        const double agl = probe.worldPos.y - surfaceY;

        if (agl < minAgl) {
            minAgl = agl;
            result.groundHeight = static_cast<float>(surfaceY);
        }

        const double penetration = (surfaceY + probe.clearance) - probe.worldPos.y;
        if (penetration > maxPenetration) {
            maxPenetration = penetration;
            dominantProbePos = probe.worldPos;
            dominantSurfaceType = pSurfType;
        }
    }

    // Check individual landing gear contact points (Nose, LeftMain, RightMain)
    SurfaceType nonRunwayGearSurf = SurfaceType::AirportRunway;
    bool hasNonRunwayGear = false;
    for (size_t gi = 0; gi < 3; ++gi) {
        SurfaceType gSurf = SurfaceType::Terrain;
        const double gSurfY = sampleEffectiveSurfaceHeight(gearPts[gi].x, gearPts[gi].z, gearPts[gi].y, terrain, city, gSurf);
        result.gearSurfaces[gi] = gSurf;
        const double gAgl = gearPts[gi].y - gSurfY;
        if (gAgl < minAgl) {
            minAgl = gAgl;
            result.groundHeight = static_cast<float>(gSurfY);
        }

        const double gearTouchPad = aircraft.isGearDown() ? 0.04 : 0.02;
        const double gearPen = (gSurfY + gearTouchPad) - gearPts[gi].y;
        if (gearPen > 0.0) {
            ++result.gearContactCount;
            if (gSurf == SurfaceType::AirportRunway) {
                ++result.gearOnRunwayCount;
            } else {
                hasNonRunwayGear = true;
                nonRunwayGearSurf = gSurf;
            }
            if (gearPen > maxPenetration) {
                maxPenetration = gearPen;
                dominantProbePos = gearPts[gi];
                dominantSurfaceType = gSurf;
            }
        }
    }
    result.allTouchdownsOnRunway =
        (result.gearContactCount > 0) && (result.gearOnRunwayCount == result.gearContactCount);
    if (result.gearContactCount > 0) {
        result.primaryLandingSurface = result.allTouchdownsOnRunway
            ? SurfaceType::AirportRunway
            : (hasNonRunwayGear ? nonRunwayGearSurf : dominantSurfaceType);
    } else {
        result.primaryLandingSurface = dominantSurfaceType;
    }

    result.aglAltitude = static_cast<float>(minAgl);
    const bool gentleRunwayApproach = (centerSurfaceType == SurfaceType::AirportRunway) &&
                                      aircraft.isGearDown() &&
                                      aircraft.getVelocity().y > -7.5f && fwd.y > -0.18 && up.y > 0.85;
    result.lowAltitudeWarning = (minAgl < 24.0) && !gentleRunwayApproach && (minAgl > 1.2);

    if (!crashModeEnabled || maxPenetration <= 0.0) {
        return result;
    }

    result.collided = true;
    result.surfaceType = dominantSurfaceType;
    result.obstacleType = classifyGroundObstacle(dominantSurfaceType, dominantProbePos.x, dominantProbePos.z, terrain);
    result.penetrationDepth = static_cast<float>(maxPenetration);
    result.impactWorldPos = dominantProbePos;

    const glm::vec3 rawTerrainNormal = terrain.getNormalAt(dominantProbePos.x, dominantProbePos.z);
    result.impactNormal = (dominantSurfaceType == SurfaceType::AirportRunway ||
                           dominantSurfaceType == SurfaceType::AirportTaxiway ||
                           dominantSurfaceType == SurfaceType::AirportApron ||
                           dominantSurfaceType == SurfaceType::AirportGrass ||
                           dominantSurfaceType == SurfaceType::Bridge ||
                           dominantSurfaceType == SurfaceType::Water)
        ? glm::vec3(0.0f, 1.0f, 0.0f)
        : rawTerrainNormal;
    populateImpactKinematics(result, aircraft);

    // Push aircraft cleanly back to safe airframe clearance above surface
    glm::dvec3 correctedPos = pos;
    correctedPos.y += maxPenetration + 0.02;
    if ((result.obstacleType == ObstacleType::Mountain || result.obstacleType == ObstacleType::Terrain) &&
        !aircraft.isGroundStopped() && !aircraft.isParkingBrakeEngaged() && rawTerrainNormal.y < 0.94f) {
        correctedPos.x += static_cast<double>(rawTerrainNormal.x) * maxPenetration * 0.35;
        correctedPos.z += static_cast<double>(rawTerrainNormal.z) * maxPenetration * 0.35;
    }

    SurfaceType postType = SurfaceType::Terrain;
    const double postSurfaceY = sampleEffectiveSurfaceHeight(correctedPos.x, correctedPos.z, correctedPos.y, terrain, city, postType);
    const double minCenterRestY = postSurfaceY + (0.62 + 0.50 * static_cast<double>(aircraft.getGearDeployProgress()));
    correctedPos.y = std::max(correctedPos.y, minCenterRestY);
    aircraft.setPosition(correctedPos);

    const bool uprightRunwayOrGround = (up.y > 0.72 && fwd.y > -0.32 && result.verticalSinkRate < 8.5f);
    if (!uprightRunwayOrGround) {
        if (fwd.y < -0.08) {
            aircraft.rotateLocal(0.035f, 0.0f, 0.0f);
        }
        if (aircraft.getSpeed() > 75.0f) {
            aircraft.setSpeed(aircraft.getSpeed() * 0.94f, false);
        }
    }

    const double minCenterRestHeight = 0.62 + 0.50 * static_cast<double>(aircraft.getGearDeployProgress());
    result.aglAltitude = static_cast<float>(std::max(0.0, correctedPos.y - postSurfaceY - minCenterRestHeight));
    return result;
}

} // namespace

const char* Collision::getObstacleName(ObstacleType type) {
    switch (type) {
    case ObstacleType::Terrain:          return "TERRAIN";
    case ObstacleType::Mountain:         return "MOUNTAIN";
    case ObstacleType::Water:            return "WATER";
    case ObstacleType::Road:             return "ROAD";
    case ObstacleType::Bridge:           return "BRIDGE";
    case ObstacleType::Runway:           return "RUNWAY";
    case ObstacleType::Tree:             return "TREE";
    case ObstacleType::Building:         return "BUILDING";
    case ObstacleType::AirportStructure: return "AIRPORT STRUCTURE";
    case ObstacleType::Aircraft:         return "AIRCRAFT";
    case ObstacleType::GroundVehicle:    return "VEHICLE";
    case ObstacleType::StreetObstacle:   return "STREET OBSTACLE";
    default:                             return "NONE";
    }
}

CollisionResult Collision::resolveTerrainCollision(Aircraft& aircraft, const Terrain& terrain, bool crashModeEnabled) {
    return resolveGroundAndRoadSurface(aircraft, terrain, nullptr, crashModeEnabled);
}

CollisionResult Collision::resolveWorldCollision(Aircraft& aircraft,
                                                 const Terrain& terrain,
                                                 const City& city,
                                                 bool crashModeEnabled) {
    CollisionResult result = resolveGroundAndRoadSurface(aircraft, terrain, &city, crashModeEnabled);

    const glm::dvec3 pos = aircraft.getWorldPosition();
    const glm::dvec3 fwd(aircraft.getForward());

    std::vector<BuildingCollider> nearby;
    city.gatherNearbyColliders(pos.x, pos.z, 195.0f, nearby);

    std::vector<BuildingCollider> airTraffic;
    city.gatherAirTrafficColliders(pos.x, pos.z, 240.0f, airTraffic);
    nearby.insert(nearby.end(), airTraffic.begin(), airTraffic.end());

    std::vector<BuildingCollider> roadVehicles;
    if (result.aglAltitude < 38.0f) {
        city.gatherVehicleColliders(pos.x, pos.z, 195.0f, roadVehicles);
        nearby.insert(nearby.end(), roadVehicles.begin(), roadVehicles.end());
    }

    auto classifyBoxObstacle = [](BuildingCategory cat) -> ObstacleType {
        switch (cat) {
        case BuildingCategory::ParkedAircraft:   return ObstacleType::Aircraft;
        case BuildingCategory::AirportStructure: return ObstacleType::AirportStructure;
        case BuildingCategory::GroundVehicle:    return ObstacleType::GroundVehicle;
        case BuildingCategory::StreetObstacle:   return ObstacleType::StreetObstacle;
        default:                                 return ObstacleType::Building;
        }
    };

    std::vector<TreeCollider> nearbyTrees;
    if (result.aglAltitude < 48.0f) {
        city.gatherNearbyTreeColliders(pos.x, pos.z, 42.0f, nearbyTrees);
    }

    if (crashModeEnabled) {
        // 1. Check rotated OBBs for Buildings, Skyscrapers, Airport Structures, Vehicles, Street Obstacles & Aircraft
        for (const BuildingCollider& bc : nearby) {
            const std::array<AirframeProbe, 7> probes = buildAirframeProbes(aircraft);
            for (const AirframeProbe& probe : probes) {
                const double dx = probe.worldPos.x - bc.centerX;
                const double dz = probe.worldPos.z - bc.centerZ;
                const float lx = static_cast<float>(dx * bc.cosYaw - dz * bc.sinYaw);
                const float lz = static_cast<float>(dx * bc.sinYaw + dz * bc.cosYaw);

                const float pad = static_cast<float>(probe.clearance);
                const float ex = bc.halfWidth + pad;
                const float ez = bc.halfDepth + pad;
                const float topLimit = bc.maxY + pad;

                if (std::abs(lx) < ex && std::abs(lz) < ez &&
                    probe.worldPos.y >= static_cast<double>(bc.minY - 0.6f) &&
                    probe.worldPos.y < static_cast<double>(topLimit)) {

                    result.collided = true;
                    result.buildingCollision = true;
                    result.obstacleType = classifyBoxObstacle(bc.category);
                    result.impactWorldPos = probe.worldPos;

                    const float pushUp = topLimit - static_cast<float>(probe.worldPos.y);
                    const float pushX = ex - std::abs(lx);
                    const float pushZ = ez - std::abs(lz);

                    glm::dvec3 corrected = aircraft.getWorldPosition();
                    if ((pushUp <= 1.85f && aircraft.getVelocity().y < 3.0f) || (pushUp <= pushX && pushUp <= pushZ)) {
                        result.penetrationDepth = std::max(result.penetrationDepth, pushUp);
                        result.impactNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        corrected.y += static_cast<double>(pushUp);
                        if (fwd.y < 0.05) {
                            aircraft.rotateLocal(0.045f, 0.0f, 0.0f);
                        }
                    } else if (pushX < pushZ) {
                        result.penetrationDepth = std::max(result.penetrationDepth, pushX);
                        const float sgnX = (lx >= 0.0f) ? 1.0f : -1.0f;
                        result.impactNormal = glm::normalize(glm::vec3(sgnX * bc.cosYaw, 0.1f, -sgnX * bc.sinYaw));
                        const float localStepX = sgnX * (pushX + 0.5f);
                        corrected.x += static_cast<double>(localStepX * bc.cosYaw);
                        corrected.z += static_cast<double>(-localStepX * bc.sinYaw);
                        corrected.y += 1.0;
                    } else {
                        result.penetrationDepth = std::max(result.penetrationDepth, pushZ);
                        const float sgnZ = (lz >= 0.0f) ? 1.0f : -1.0f;
                        result.impactNormal = glm::normalize(glm::vec3(sgnZ * bc.sinYaw, 0.1f, sgnZ * bc.cosYaw));
                        const float localStepZ = sgnZ * (pushZ + 0.5f);
                        corrected.x += static_cast<double>(localStepZ * bc.sinYaw);
                        corrected.z += static_cast<double>(localStepZ * bc.cosYaw);
                        corrected.y += 1.0;
                    }

                    populateImpactKinematics(result, aircraft);

                    SurfaceType groundType = SurfaceType::Terrain;
                    const double groundFloor = sampleEffectiveSurfaceHeight(corrected.x, corrected.z, corrected.y, terrain, &city, groundType);
                    corrected.y = std::max(corrected.y, groundFloor + 0.85);
                    aircraft.setPosition(corrected);

                    if (aircraft.getSpeed() > 70.0f) {
                        aircraft.setSpeed(aircraft.getSpeed() * 0.92f);
                    }
                    result.aglAltitude = static_cast<float>(std::max(0.0, corrected.y - groundFloor));
                    break;
                }
            }
        }

        // 2. Check Trees (Trunk + Foliage Crown)
        if (!nearbyTrees.empty()) {
            const std::array<AirframeProbe, 7> probes = buildAirframeProbes(aircraft);
            for (const TreeCollider& tc : nearbyTrees) {
                for (const AirframeProbe& probe : probes) {
                    if (probe.worldPos.y < static_cast<double>(tc.minY) ||
                        probe.worldPos.y > static_cast<double>(tc.maxY) + probe.clearance) {
                        continue;
                    }
                    const double dx = probe.worldPos.x - tc.x;
                    const double dz = probe.worldPos.z - tc.z;
                    const float crownH = std::max(1.0f, tc.maxY - tc.minY);
                    const float hFrac = std::clamp((static_cast<float>(probe.worldPos.y) - tc.minY) / crownH, 0.0f, 1.0f);
                    // Narrow trunk below 0.35 height, widest canopy in upper foliage
                    const float effRadius = (hFrac < 0.32f)
                        ? std::max(0.95f, tc.crownRadius * 0.25f)
                        : (tc.crownRadius * (1.0f - std::abs(hFrac - 0.65f) * 0.45f));
                    const double hitDist = static_cast<double>(effRadius) + probe.clearance;
                    const double distSq = dx * dx + dz * dz;
                    if (distSq < hitDist * hitDist) {
                        const double dist = std::max(0.05, std::sqrt(distSq));
                        const float pushDist = static_cast<float>(hitDist - dist);
                        const glm::vec3 radN(static_cast<float>(dx / dist), 0.25f, static_cast<float>(dz / dist));

                        if (!result.collided) {
                            result.collided = true;
                            result.obstacleType = ObstacleType::Tree;
                            result.impactWorldPos = probe.worldPos;
                            result.impactNormal = glm::normalize(radN);
                            result.penetrationDepth = pushDist;
                            populateImpactKinematics(result, aircraft);
                        }

                        glm::dvec3 corrected = aircraft.getWorldPosition();
                        corrected.x += static_cast<double>(result.impactNormal.x) * (pushDist + 0.4f);
                        corrected.y += 0.65;
                        corrected.z += static_cast<double>(result.impactNormal.z) * (pushDist + 0.4f);
                        aircraft.setPosition(corrected);
                        if (aircraft.getSpeed() > 35.0f) {
                            aircraft.setSpeed(aircraft.getSpeed() * 0.92f);
                        }
                        break;
                    }
                }
            }
        }
    }

    // 3. Lightweight Lookahead Trajectory Warning (when approaching obstacles within ~1.8 s)
    const float curSpeed = aircraft.getSpeed();
    if (!result.collided && curSpeed > 18.0f && result.aglAltitude < 180.0f) {
        const glm::vec3 vel = aircraft.getVelocity();
        const float velLen = glm::length(vel);
        if (velLen > 5.0f) {
            const glm::dvec3 velDir(vel / velLen);
            const float lookHorizonSec = 1.75f;
            const std::array<float, 3> times = { 0.55f, 1.15f, lookHorizonSec };
            const bool cleanRunwayApproach =
                (result.surfaceType == SurfaceType::AirportRunway) &&
                aircraft.isGearDown() &&
                vel.y > -7.5f && fwd.y > -0.18 && aircraft.getUp().y > 0.85f;

            for (float tAhead : times) {
                const glm::dvec3 samplePt = pos + velDir * static_cast<double>(velLen * tAhead);

                SurfaceType lookSurf = SurfaceType::Terrain;
                const double surfH = sampleEffectiveSurfaceHeight(samplePt.x, samplePt.z, samplePt.y, terrain, &city, lookSurf);
                if (!cleanRunwayApproach && (samplePt.y - surfH) < 9.5) {
                    result.approachingObstacleWarning = true;
                    result.warningObstacle = classifyGroundObstacle(lookSurf, samplePt.x, samplePt.z, terrain);
                    break;
                }

                for (const BuildingCollider& bc : nearby) {
                    const double dx = samplePt.x - bc.centerX;
                    const double dz = samplePt.z - bc.centerZ;
                    const float lx = static_cast<float>(dx * bc.cosYaw - dz * bc.sinYaw);
                    const float lz = static_cast<float>(dx * bc.sinYaw + dz * bc.cosYaw);
                    const bool smallRoadProp =
                        (bc.category == BuildingCategory::GroundVehicle || bc.category == BuildingCategory::StreetObstacle);
                    const float padXZ = smallRoadProp ? 5.0f : 11.5f;
                    const float padTop = smallRoadProp ? 4.0f : 9.0f;
                    if (std::abs(lx) < (bc.halfWidth + padXZ) &&
                        std::abs(lz) < (bc.halfDepth + padXZ) &&
                        samplePt.y >= static_cast<double>(bc.minY - 2.0f) &&
                        samplePt.y <= static_cast<double>(bc.maxY + padTop)) {
                        result.approachingObstacleWarning = true;
                        result.warningObstacle = classifyBoxObstacle(bc.category);
                        break;
                    }
                }
                if (result.approachingObstacleWarning) break;

                for (const TreeCollider& tc : nearbyTrees) {
                    if (samplePt.y <= static_cast<double>(tc.maxY + 4.0f) &&
                        samplePt.y >= static_cast<double>(tc.minY)) {
                        const double tdx = samplePt.x - tc.x;
                        const double tdz = samplePt.z - tc.z;
                        const double rad = static_cast<double>(tc.crownRadius + 8.0f);
                        if (tdx * tdx + tdz * tdz < rad * rad) {
                            result.approachingObstacleWarning = true;
                            result.warningObstacle = ObstacleType::Tree;
                            break;
                        }
                    }
                }
                if (result.approachingObstacleWarning) break;
            }
        }
    }

    result.approach = evaluateRunwayApproach(aircraft, terrain, &city, result.aglAltitude);
    return result;
}

GpwsWarningType Collision::evaluateGpws(const Aircraft& aircraft,
                                        CollisionResult& ioCol,
                                        const Terrain& terrain,
                                        const City& city,
                                        GpwsTrackerState& ioTracker,
                                        float deltaTime) {
    const float agl = ioCol.aglAltitude;
    const float speed = aircraft.getSpeed();
    const glm::vec3 vel = aircraft.getVelocity();
    const float vs = vel.y;
    const float dt = std::clamp(deltaTime, 0.0f, 0.25f);

    ioCol.gpwsAlert = GpwsWarningType::None;
    ioCol.sinkRateWarning = false;
    ioCol.dontSinkWarning = false;
    ioCol.tooLowTerrainWarning = false;

    const bool onGroundNow = (agl < 1.3f) || (ioCol.gearContactCount > 0 && vs > -2.5f);
    if (onGroundNow) {
        ioTracker.wasGrounded = true;
        ioTracker.postTakeoffActive = false;
        ioTracker.postTakeoffTimer = 0.0f;
        ioTracker.takeoffPeakAgl = 0.0f;
        return GpwsWarningType::None;
    }

    // Track climb out immediately after liftoff for Mode 3 ("DON'T SINK!") detection
    if (ioTracker.wasGrounded && agl >= 3.2f && speed > 26.0f && vs > 0.2f) {
        ioTracker.wasGrounded = false;
        ioTracker.postTakeoffActive = true;
        ioTracker.postTakeoffTimer = 0.0f;
        ioTracker.takeoffPeakAgl = agl;
    } else if (!ioTracker.wasGrounded && ioTracker.postTakeoffActive) {
        ioTracker.postTakeoffTimer += dt;
        ioTracker.takeoffPeakAgl = std::max(ioTracker.takeoffPeakAgl, agl);
        if (agl > 215.0f || ioTracker.postTakeoffTimer > 35.0f) {
            ioTracker.postTakeoffActive = false;
        }
    } else if (agl > 25.0f && vs > 2.5f && ioTracker.wasGrounded) {
        // Spawned airborne
        ioTracker.wasGrounded = false;
    }

    if (speed < 19.0f) {
        return GpwsWarningType::None;
    }

    // Check forward terrain closure along velocity vector (1.5 s and 3.0 s lookahead)
    bool risingTerrainAhead = false;
    bool urgentTerrainClosure = false;
    const glm::dvec3 pos = aircraft.getWorldPosition();
    const float velLen = glm::length(vel);
    if (velLen > 5.0f && agl < 195.0f) {
        const glm::dvec3 velDir(vel / velLen);
        for (float tAhead : { 1.45f, 2.85f }) {
            const glm::dvec3 samplePt = pos + velDir * static_cast<double>(velLen * tAhead);
            SurfaceType sType = SurfaceType::Terrain;
            const double aheadH = sampleEffectiveSurfaceHeight(samplePt.x, samplePt.z, samplePt.y, terrain, &city, sType);
            if (sType == SurfaceType::AirportRunway) continue;
            const double clearAhead = samplePt.y - aheadH;
            const double riseAhead = aheadH - static_cast<double>(ioCol.groundHeight);
            if (clearAhead < 14.0 || (riseAhead > 12.0 && clearAhead < 34.0)) {
                risingTerrainAhead = true;
            }
            if (clearAhead < 6.5) {
                urgentTerrainClosure = true;
            }
        }
    }

    // False-alarm suppression on stabilized runway approach path (ILS is 3.0 deg vs 3.6 deg HUD margin)
    const bool alignedRunwayCorridor =
        ioCol.approach.runwayDetected &&
        (ioCol.approach.headingErrorDeg <= 18.0f) &&
        (std::abs(ioCol.approach.centerlineDeviationM) <= 58.0f) &&
        (agl < 240.0f) &&
        (vs > -7.2f) &&
        (ioCol.approach.glideSlopeErrorM > -34.0f);
    const bool cleanRunwayApproach =
        alignedRunwayCorridor &&
        aircraft.isGearDown() &&
        (aircraft.getFlapNotch() >= 2);

    const bool obstacleThreat =
        ioCol.approachingObstacleWarning &&
        ioCol.warningObstacle != ObstacleType::Terrain &&
        ioCol.warningObstacle != ObstacleType::Mountain &&
        ioCol.warningObstacle != ObstacleType::Water &&
        ioCol.warningObstacle != ObstacleType::Runway &&
        !ioCol.approach.onRunwayFootprintXZ;

    const bool terrainImpactThreat =
        ioCol.approachingObstacleWarning &&
        (ioCol.warningObstacle == ObstacleType::Terrain ||
         ioCol.warningObstacle == ObstacleType::Mountain ||
         ioCol.warningObstacle == ObstacleType::Water);

    const bool highSinkNow = (agl < 185.0f && vs < -9.0f);
    const bool dontSinkNow =
        ioTracker.postTakeoffActive &&
        !cleanRunwayApproach &&
        !ioCol.approach.onRunwayFootprintXZ &&
        (agl > 7.5f && agl < 180.0f) &&
        ((ioTracker.takeoffPeakAgl - agl) > 6.0f) &&
        (vs < -1.3f);
    const bool tooLowGearNow =
        !aircraft.isGearDown() &&
        (agl > 3.0f && agl < 135.0f) &&
        (vs < -1.1f || aircraft.getThrottle() < 0.45f ||
         (ioCol.approach.runwayDetected && ioCol.approach.distanceToThresholdM < 2800.0f && vs <= 0.5f));
    const bool tooLowTerrainNow =
        !cleanRunwayApproach &&
        aircraft.isGearDown() &&
        (aircraft.getFlapNotch() < 2) &&
        (agl > 4.0f && agl < 85.0f) &&
        (vs < -1.0f);
    const bool terrainCautionNow =
        !alignedRunwayCorridor &&
        ((agl < 95.0f && vs < -2.4f) || risingTerrainAhead);
    const bool pullUpNow =
        !cleanRunwayApproach &&
        ((agl < 42.0f && vs < -3.4f && !alignedRunwayCorridor) ||
         terrainImpactThreat ||
         urgentTerrainClosure ||
         (agl < 115.0f && vs < -11.5f) ||
         (ioCol.lowAltitudeWarning && vs < -2.0f && !alignedRunwayCorridor));

    ioCol.sinkRateWarning = highSinkNow;
    ioCol.dontSinkWarning = dontSinkNow;
    ioCol.tooLowTerrainWarning = tooLowTerrainNow;

    if (obstacleThreat) {
        ioCol.gpwsAlert = GpwsWarningType::ObstaclePullUp;
    } else if (pullUpNow) {
        ioCol.gpwsAlert = GpwsWarningType::PullUp;
    } else if (terrainCautionNow) {
        ioCol.gpwsAlert = GpwsWarningType::TerrainTerrain;
    } else if (tooLowGearNow) {
        ioCol.gpwsAlert = GpwsWarningType::TooLowGear;
    } else if (tooLowTerrainNow) {
        ioCol.gpwsAlert = GpwsWarningType::TooLowTerrain;
    } else if (highSinkNow) {
        ioCol.gpwsAlert = GpwsWarningType::SinkRate;
    } else if (dontSinkNow) {
        ioCol.gpwsAlert = GpwsWarningType::DontSink;
    }

    if (ioCol.gpwsAlert == GpwsWarningType::PullUp || ioCol.gpwsAlert == GpwsWarningType::TerrainTerrain) {
        ioCol.lowAltitudeWarning = true;
    }

    return ioCol.gpwsAlert;
}

VehicleRoadContact Collision::resolveGroundVehicleOnRoad(double worldX,
                                                         double worldZ,
                                                         const Terrain& terrain,
                                                         const City& city) {
    VehicleRoadContact contact;
    float roadY = 0.0f;
    bool onBridge = false;
    if (city.sampleRoadSurfaceAt(worldX, worldZ, roadY, onBridge)) {
        contact.onRoad = true;
        contact.onBridge = onBridge;
        contact.surfaceY = roadY;
        return contact;
    }

    contact.onRoad = false;
    contact.onBridge = false;
    contact.surfaceY = std::max(terrain.getHeightAt(worldX, worldZ), terrain.getWaterLevel());
    return contact;
}
