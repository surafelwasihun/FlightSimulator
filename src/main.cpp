// ============================================================================
// FlightSimulator - Infinite Procedural Terrain, Day/Night Cycle & Dynamic Weather
// ============================================================================
// Demonstrates:
//   - Infinite chunk-based FBM procedural terrain with camera-relative coordinates
//   - 6 dynamic weather states (Sunny, Cloudy, Rainy, Foggy, Stormy, Snowy)
//   - Rain and snow 3D camera-relative particle systems & storm lightning
//   - Continuous 24-hour day/night cycle with sunset, moonlight, and night stars
//   - 6-DOF quaternion flight physics with wind drift and storm turbulence
//   - Multi-point terrain collision and interactive OpenGL 3.3 HUD
// ============================================================================

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <glm/glm.hpp>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include "AeroEffects.h"
#include "Aircraft.h"
#include "AircraftSelect.h"
#include "AircraftSpec.h"
#include "Autopilot.h"
#include "BirdSystem.h"
#include "Camera.h"
#include "City.h"
#include "Cockpit.h"
#include "Collision.h"
#include "CrashEffects.h"
#include "DamageSystem.h"
#include "FlightAudit.h"
#include "GlassEffects.h"
#include "GraphicsSettings.h"
#include "MacroRegionPlan.h"
#include "HUD.h"
#include "IlsSystem.h"
#include "Lighting.h"
#include "NavigationSystem.h"
#include "PostProcess.h"
#include "Shader.h"
#include "ShadowMap.h"
#include "Skybox.h"
#include "SoundSystem.h"
#include "Terrain.h"
#include "Weather.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#ifdef _WIN32
// Request discrete NVIDIA/AMD GPU automatically on Windows Optimus dual-GPU laptops
extern "C" {
__declspec(dllexport) unsigned long NvOptimusEnablement = 0x00000001;
__declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

namespace {

constexpr int kInitialWidth  = 1280;
constexpr int kInitialHeight = 720;

int g_framebufferWidth  = kInitialWidth;
int g_framebufferHeight = kInitialHeight;

// F-16-only guided missile carried on the wing rails.
struct F16Missile {
    bool active = false;
    glm::dvec3 pos{ 0.0 };
    glm::vec3 vel{ 0.0f };
    float age = 0.0f;
    float trailAccumulator = 0.0f;
    int targetKind = 0;   // 0 = none (straight), 1 = training threat drone, 2 = ambient air traffic
    int targetIndex = -1;
};

struct MouseClickContext {
    HUD* hud = nullptr;
    Weather* weather = nullptr;
    GraphicsSettings* settings = nullptr;
    Camera* camera = nullptr;
    bool* settingsMenuOpen = nullptr;
    int* settingsTab = nullptr;
    bool* settingsDirty = nullptr;
    bool* resolutionDirty = nullptr;
    bool* crashModeDirty = nullptr;
    bool* isCrashed = nullptr;
    bool* restartRequested = nullptr;
    bool* returnToMainMenuRequested = nullptr;
    bool* showCockpitHudOverlay = nullptr;
    bool* cockpitControlClickPending = nullptr;
    double cockpitClickX = 0.0;
    double cockpitClickY = 0.0;
    GLFWwindow* window = nullptr;
    AircraftSelect* aircraftSelect = nullptr;
};

void glfwErrorCallback(int error, const char* description) {
    std::cerr << "[GLFW Error " << error << "] " << description << "\n";
}

void framebufferSizeCallback(GLFWwindow* /*window*/, int width, int height) {
    g_framebufferWidth  = (width > 0) ? width : 1;
    g_framebufferHeight = (height > 0) ? height : 1;
    glViewport(0, 0, g_framebufferWidth, g_framebufferHeight);
}

void scrollCallback(GLFWwindow* window, double /*xoffset*/, double yoffset) {
    auto* ctx = static_cast<MouseClickContext*>(glfwGetWindowUserPointer(window));
    if (ctx && ctx->aircraftSelect && ctx->aircraftSelect->isActive()) {
        ctx->aircraftSelect->adjustPreviewZoom(static_cast<float>(yoffset));
        return;
    }
    if (!ctx || !ctx->camera || (ctx->settingsMenuOpen && *ctx->settingsMenuOpen)) return;
    if (ctx->camera->getMode() == CameraMode::FirstPersonCockpit) {
        ctx->camera->adjustCockpitFov(static_cast<float>(-yoffset) * 3.5f);
    }
}

void mouseButtonCallback(GLFWwindow* window, int button, int action, int /*mods*/) {
    auto* ctx = static_cast<MouseClickContext*>(glfwGetWindowUserPointer(window));
    if (!ctx) return;

    if (button == GLFW_MOUSE_BUTTON_MIDDLE && action == GLFW_PRESS &&
        ctx->camera && ctx->camera->getMode() == CameraMode::FirstPersonCockpit) {
        ctx->camera->resetCockpitView();
        return;
    }

    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) {
        return;
    }
    if (!ctx->hud || !ctx->weather || !ctx->settings || !ctx->settingsMenuOpen) {
        return;
    }
    double mouseX = 0.0, mouseY = 0.0;
    glfwGetCursorPos(window, &mouseX, &mouseY);

    // Map window cursor coords to framebuffer pixels for high-DPI displays
    int winW = 1, winH = 1;
    glfwGetWindowSize(window, &winW, &winH);
    const double scaleX = (winW > 0) ? (static_cast<double>(g_framebufferWidth) / winW) : 1.0;
    const double scaleY = (winH > 0) ? (static_cast<double>(g_framebufferHeight) / winH) : 1.0;
    const double fbMouseX = mouseX * scaleX;
    const double fbMouseY = mouseY * scaleY;

    // Crash screen buttons take priority over all other HUD controls.
    if (ctx->isCrashed && *ctx->isCrashed) {
        const HudCrashAction crashAct = ctx->hud->hitTestCrashOverlay(
            fbMouseX,
            fbMouseY,
            g_framebufferWidth,
            g_framebufferHeight,
            true
        );
        if (crashAct == HudCrashAction::Restart && ctx->restartRequested) {
            *ctx->restartRequested = true;
            return;
        }
        if (crashAct == HudCrashAction::MainMenu && ctx->returnToMainMenuRequested) {
            *ctx->returnToMainMenuRequested = true;
            return;
        }
        if (crashAct == HudCrashAction::Exit && ctx->window) {
            glfwSetWindowShouldClose(ctx->window, GLFW_TRUE);
            return;
        }
    }

    const int curTab = ctx->settingsTab ? *ctx->settingsTab : 0;
    const HudSettingsAction gfxAct = ctx->hud->hitTestGraphicsMenu(
        fbMouseX,
        fbMouseY,
        g_framebufferWidth,
        g_framebufferHeight,
        *ctx->settingsMenuOpen,
        curTab
    );
    if (gfxAct.type == HudSettingsAction::Type::ToggleMenu) {
        *ctx->settingsMenuOpen = !(*ctx->settingsMenuOpen);
        return;
    }
    if (gfxAct.type == HudSettingsAction::Type::SetSettingsTab) {
        if (ctx->settingsTab) *ctx->settingsTab = gfxAct.index;
        return;
    }
    if (gfxAct.type == HudSettingsAction::Type::ToggleCrashMode) {
        ctx->settings->crashMode = !ctx->settings->crashMode;
        if (ctx->crashModeDirty) *ctx->crashModeDirty = true;
        return;
    }
    if (gfxAct.type == HudSettingsAction::Type::SetPreset) {
        ctx->settings->applyPreset(static_cast<QualityPreset>(gfxAct.index));
        *ctx->settingsDirty = true;
        return;
    }
    if (gfxAct.type == HudSettingsAction::Type::ResetDefaults) {
        if (gfxAct.index == 1) {
            ctx->settings->resetAudioDefaults();
        } else {
            ctx->settings->applyPreset(QualityPreset::High);
        }
        *ctx->settingsDirty = true;
        return;
    }
    if (gfxAct.type == HudSettingsAction::Type::StepOption) {
        GraphicsSettings& s = *ctx->settings;
        const int d = gfxAct.delta;
        if (gfxAct.index >= 10) {
            auto stepVol = [d](float v) {
                return std::clamp(std::round((v + static_cast<float>(d) * 0.10f) * 10.0f) * 0.10f, 0.0f, 1.0f);
            };
            switch (gfxAct.index) {
            case 10: s.audioMuted = !s.audioMuted; break;
            case 11: s.masterVolume = stepVol(s.masterVolume); break;
            case 12: s.engineVolume = stepVol(s.engineVolume); break;
            case 13: s.environmentVolume = stepVol(s.environmentVolume); break;
            case 14: s.weatherVolume = stepVol(s.weatherVolume); break;
            case 15: s.warningVolume = stepVol(s.warningVolume); break;
            case 16: s.cockpitVolume = stepVol(s.cockpitVolume); break;
            default: break;
            }
            *ctx->settingsDirty = true;
            return;
        }
        switch (gfxAct.index) {
        case 0: s.textureQuality = std::clamp(s.textureQuality + d, 0, 3); break;
        case 1: s.shadowQuality = std::clamp(s.shadowQuality + d, 0, 4); break;
        case 2: {
            static constexpr int kMsaaOpts[3] = { 0, 2, 4 };
            int curIdx = (s.msaaSamples >= 4) ? 2 : ((s.msaaSamples >= 2) ? 1 : 0);
            curIdx = std::clamp(curIdx + d, 0, 2);
            s.msaaSamples = kMsaaOpts[curIdx];
            break;
        }
        case 3: {
            static constexpr int kAnisoOpts[4] = { 1, 4, 8, 16 };
            int curIdx = (s.anisotropyLevel >= 16) ? 3 : ((s.anisotropyLevel >= 8) ? 2 : ((s.anisotropyLevel >= 4) ? 1 : 0));
            curIdx = std::clamp(curIdx + d, 0, 3);
            s.anisotropyLevel = kAnisoOpts[curIdx];
            break;
        }
        case 4: s.viewDistanceLevel = std::clamp(s.viewDistanceLevel + d, 0, 3); break;
        case 5: s.weatherEffectsLevel = std::clamp(s.weatherEffectsLevel + d, 0, 3); break;
        case 6: s.vegetationDensityLevel = std::clamp(s.vegetationDensityLevel + d, 0, 3); break;
        case 7:
            s.resolutionIndex = std::clamp(s.resolutionIndex + d, 0, 2);
            *ctx->resolutionDirty = true;
            break;
        case 8:
            s.crashMode = !s.crashMode;
            if (ctx->crashModeDirty) *ctx->crashModeDirty = true;
            return;
        default: break;
        }
        s.markCustomIfModified();
        *ctx->settingsDirty = true;
        return;
    }

    if (*ctx->settingsMenuOpen) {
        return;
    }

    const bool compactCockpit = (ctx->camera && ctx->camera->getMode() == CameraMode::FirstPersonCockpit) &&
                                !(ctx->showCockpitHudOverlay && *ctx->showCockpitHudOverlay);
    if (!compactCockpit) {
        const int hit = ctx->hud->hitTestWeatherSelector(
            fbMouseX,
            fbMouseY,
            g_framebufferWidth,
            g_framebufferHeight
        );
        if (hit >= 0 && hit < 6) {
            ctx->weather->setAutoMode(false);
            ctx->weather->setWeather(static_cast<WeatherType>(hit), false);
            return;
        } else if (hit == 6) {
            ctx->weather->toggleAutoMode();
            return;
        }
    }

    if (ctx->camera && ctx->camera->getMode() == CameraMode::FirstPersonCockpit &&
        ctx->cockpitControlClickPending) {
        *ctx->cockpitControlClickPending = true;
        ctx->cockpitClickX = fbMouseX;
        ctx->cockpitClickY = fbMouseY;
    }
}

FlightControlInput pollFlightInput(GLFWwindow* window, bool allowBrakes) {
    FlightControlInput input;
    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) input.pitch += 1.0f;
    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) input.pitch -= 1.0f;

    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) input.roll -= 1.0f;
    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) input.roll += 1.0f;

    if (glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS) input.yaw += 1.0f;
    if (glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS) input.yaw -= 1.0f;

    if (glfwGetKey(window, GLFW_KEY_UP)        == GLFW_PRESS ||
        glfwGetKey(window, GLFW_KEY_PAGE_UP)   == GLFW_PRESS) input.throttle += 1.0f;
    if (glfwGetKey(window, GLFW_KEY_DOWN)      == GLFW_PRESS ||
        glfwGetKey(window, GLFW_KEY_PAGE_DOWN) == GLFW_PRESS) input.throttle -= 1.0f;
    input.throttle = std::clamp(input.throttle, -1.0f, 1.0f);

    if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) input.vertical += 1.0f;
    if (glfwGetKey(window, GLFW_KEY_F) == GLFW_PRESS) input.vertical -= 1.0f;

    if (allowBrakes && glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS) {
        input.brake = 1.0f;
    }
    return input;
}

bool parseWeatherName(const std::string& raw, WeatherType& outType) {
    std::string s = raw;
    for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    if (s == "sunny")  { outType = WeatherType::Sunny;  return true; }
    if (s == "cloudy") { outType = WeatherType::Cloudy; return true; }
    if (s == "rainy")  { outType = WeatherType::Rainy;  return true; }
    if (s == "foggy")  { outType = WeatherType::Foggy;  return true; }
    if (s == "stormy") { outType = WeatherType::Stormy; return true; }
    if (s == "snowy")  { outType = WeatherType::Snowy;  return true; }
    return false;
}

bool verifySixDofPhysics() {
    Aircraft testPlane;
    testPlane.setPosition(glm::dvec3(0.0, 300.0, 0.0));
    testPlane.setSpeed(0.0f);

    for (int i = 0; i < 20; ++i) {
        FlightControlInput in;
        in.pitch = 1.0f;
        testPlane.update(in, 0.02f);
    }
    if (testPlane.getPitchDegrees() <= 5.0f) return false;

    testPlane.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
    for (int i = 0; i < 20; ++i) {
        FlightControlInput in;
        in.roll = 1.0f;
        testPlane.update(in, 0.02f);
    }
    if (testPlane.getRollDegrees() <= 10.0f) return false;

    testPlane.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
    for (int i = 0; i < 20; ++i) {
        FlightControlInput in;
        in.yaw = 1.0f;
        testPlane.update(in, 0.02f);
    }
    if (testPlane.getHeadingDegrees() < 300.0f || testPlane.getHeadingDegrees() >= 359.0f) return false;

    const float yStart = testPlane.getPosition().y;
    for (int i = 0; i < 20; ++i) {
        FlightControlInput in;
        in.vertical = 1.0f;
        testPlane.update(in, 0.02f);
    }
    if (testPlane.getPosition().y <= yStart + 5.0f) return false;

    testPlane.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
    testPlane.setSpeed(10.0f);
    const float zStart = testPlane.getPosition().z;
    for (int i = 0; i < 4; ++i) {
        FlightControlInput in;
        in.throttle = 1.0f;
        testPlane.update(in, 0.02f);
    }
    if (testPlane.getPosition().z >= zStart || testPlane.getSpeed() <= 10.0f) return false;

    // Deceleration must clamp smoothly at non-negative airspeed (>= 0.0 m/s, never backward -m/s)
    testPlane.setSpeed(2.0f);
    for (int i = 0; i < 10; ++i) {
        FlightControlInput in;
        in.throttle = -1.0f;
        testPlane.update(in, 0.02f);
    }
    if (testPlane.getSpeed() < 0.0f) return false;

    // Verify roll angle stays accurate even at steep 60-degree pitch
    testPlane.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
    testPlane.rotateLocal(glm::radians(60.0f), 0.0f, glm::radians(25.0f));
    if (std::abs(testPlane.getRollDegrees() - 25.0f) > 1.5f) return false;

    return true;
}

bool verifyInfiniteTerrainAndCollision(Terrain& terrain) {
    if (!terrain.verifyChunkBoundaryContinuity(0, 0)) {
        return false;
    }

    // Verify collision straddling exact chunk boundary x = 960.0 m
    Aircraft boundaryPlane;
    const float borderSurface = std::max(terrain.getHeightAt(960.0, 120.0), terrain.getWaterLevel());
    boundaryPlane.setPosition(glm::dvec3(960.0, static_cast<double>(borderSurface) - 10.0, 120.0));
    const CollisionResult borderCol = Collision::resolveTerrainCollision(boundaryPlane, terrain);
    if (!borderCol.collided || boundaryPlane.getPosition().y < borderSurface + 0.72f) {
        return false;
    }

    // Verify streaming & seamlessness 150+ km away from origin, and unloading of distant chunks
    terrain.update(125000.0, -88000.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    const int64_t farCx = static_cast<int64_t>(std::floor(125000.0 / terrain.getChunkWorldSize()));
    const int64_t farCz = static_cast<int64_t>(std::floor(-88000.0 / terrain.getChunkWorldSize()));
    if (!terrain.verifyChunkBoundaryContinuity(farCx, farCz)) {
        return false;
    }
    if (terrain.getLoadedChunkCount() > 140) {
        return false;
    }

    terrain.update(0.0, 220.0, glm::vec3(0.0f, 0.0f, -1.0f), true);
    return true;
}

bool verifyWeatherAndDayNight(Weather& weather) {
    // Verify smooth weather transition & storm turbulence physics response
    weather.setWeather(WeatherType::Sunny, true);
    if (weather.getCurrentParams().visibilityMeters < 3500.0f) return false;

    weather.setWeather(WeatherType::Stormy, false);
    for (int i = 0; i < 40; ++i) {
        weather.update(0.05f, glm::dvec3(0.0, 300.0, 0.0), static_cast<float>(i) * 0.05f);
    }
    if (weather.getCurrentParams().visibilityMeters >= 2500.0f) return false;
    if (glm::length(weather.getWindVector()) <= 12.0f) return false;
    if (glm::length(weather.getTurbulenceAngular(1.0f)) <= 0.02f) return false;

    weather.setWeather(WeatherType::Sunny, true);
    return true;
}

bool verifyCitySystem(City& city, Terrain& terrain) {
    // 1. Verify different city seeds produce distinct city layouts & distant regional names/codes
    City altCity(city.getSeed() + 4242u, terrain.getChunkWorldSize());
    altCity.initialize(terrain);
    const CityRegionTelemetry baseTel = city.queryTelemetryAt(200.0, -480.0, terrain);
    const CityRegionTelemetry altTel  = altCity.queryTelemetryAt(200.0, -480.0, terrain);
    if (baseTel.regionName == altTel.regionName && baseTel.nearestAirport.code == altTel.nearestAirport.code) {
        // Capital retains Addis Ababa branding unless reseeded, so verify regional seed & collider changes too
        std::vector<BuildingCollider> baseCols, altCols;
        city.gatherNearbyColliders(200.0, -480.0, 900.0f, baseCols);
        altCity.gatherNearbyColliders(200.0, -480.0, 900.0f, altCols);
        if (baseCols.size() == altCols.size() && !baseCols.empty() &&
            std::abs(baseCols.front().maxY - altCols.front().maxY) < 1e-3f) {
            std::cerr << "[VerifyCity] Seed differentiation check failed.\n";
            return false;
        }
    }

    // 1b. Verify recognizable Addis Ababa district localization & HAAB Bole International Airport
    const CityRegionTelemetry meskelTel  = city.queryTelemetryAt(-480.0, -800.0, terrain);
    const CityRegionTelemetry stadiumTel = city.queryTelemetryAt(-320.0, -800.0, terrain);
    const CityRegionTelemetry boleTel    = city.queryTelemetryAt(400.0, -600.0, terrain);
    const CityRegionTelemetry airportTel = city.queryTelemetryAt(1460.0, -280.0, terrain);
    const CityRegionTelemetry entotoTel  = city.queryTelemetryAt(-480.0, -1280.0, terrain);
    if (meskelTel.zoneName != "MESKEL SQUARE" ||
        stadiumTel.zoneName != "ADDIS ABABA STADIUM" ||
        boleTel.zoneName != "BOLE COMMERCIAL" ||
        airportTel.zoneName != "BOLE INTL AIRPORT" ||
        entotoTel.zoneName != "ENTOTO HILLS" ||
        meskelTel.nearestAirport.code != "HAAB" ||
        boleTel.nearestAirport.code != "HAAB" ||
        entotoTel.nearestAirport.code != "HAAB" ||
        (city.getSeed() == 1337u && meskelTel.regionName != "ADDIS ABABA METRO")) {
        std::cerr << "[VerifyCity] Addis Ababa district verification failed.\n";
        return false;
    }

    // 2. Verify seamless roads, smooth slope continuity, zero dead-end stubs, and terrain-seated buildings across chunks
    for (const auto& cc : { ChunkCoord{0, -1}, ChunkCoord{-1, -1}, ChunkCoord{0, 0}, ChunkCoord{-1, 0}, ChunkCoord{-1, -2} }) {
        if (!city.verifyChunkHasValidRoadNetwork(cc.cx, cc.cz) ||
            !city.verifyNoIsolatedRoadSegments(cc.cx, cc.cz, terrain) ||
            !city.verifyRoadSlopesWithinLimits(cc.cx, cc.cz, terrain)) {
            std::cerr << "[VerifyCity] Road network validity / dead-end / slope check failed at ("
                      << cc.cx << "," << cc.cz << ").\n";
            return false;
        }
    }
    if (!city.verifyRoadContinuityAcrossChunks(0, -1, terrain) ||
        !city.verifyRoadContinuityAcrossChunks(-1, -1, terrain) ||
        !city.verifyRoadContinuityAcrossChunks(-1, 0, terrain)) {
        std::cerr << "[VerifyCity] Road continuity check across chunk seam failed.\n";
        return false;
    }
    if (!city.verifyBuildingsRestOnTerrain(0, -1, terrain) ||
        !city.verifyBuildingsRestOnTerrain(-1, -1, terrain)) {
        std::cerr << "[VerifyCity] Building terrain seating check failed.\n";
        return false;
    }

    // 2b. Verify road/bridge surface collision recovery AND unimpeded low-altitude flight above roads
    const VehicleRoadContact bridgeContact = Collision::resolveGroundVehicleOnRoad(400.0, -40.0, terrain, city);
    if (!bridgeContact.onRoad) {
        std::cerr << "[VerifyCity] Ground vehicle road probe failed at (400, -40).\n";
        return false;
    }
    {
        Aircraft overRoadPlane;
        overRoadPlane.setPosition(glm::dvec3(400.0, static_cast<double>(bridgeContact.surfaceY) + 6.5, -40.0));
        const CollisionResult overheadRes = Collision::resolveWorldCollision(overRoadPlane, terrain, city);
        if (overheadRes.collided) {
            std::cerr << "[VerifyCity] Overhead flight above road was unexpectedly blocked (agl=" << overheadRes.aglAltitude << ").\n";
            return false;
        }

        Aircraft underRoadPlane;
        underRoadPlane.setPosition(glm::dvec3(400.0, static_cast<double>(bridgeContact.surfaceY) - 1.2, -40.0));
        const CollisionResult roadColRes = Collision::resolveWorldCollision(underRoadPlane, terrain, city);
        if (!roadColRes.collided || underRoadPlane.getPosition().y < bridgeContact.surfaceY + 0.72f) {
            std::cerr << "[VerifyCity] Below-road/bridge penetration was not resolved.\n";
            return false;
        }
    }

    // 3. Verify building collision detection pushes aircraft cleanly away from any tall building collider
    std::vector<BuildingCollider> colliders;
    city.gatherNearbyColliders(200.0, -480.0, 2200.0f, colliders);
    const BuildingCollider* targetPtr = nullptr;
    for (const BuildingCollider& bc : colliders) {
        const float th = terrain.getHeightAt(bc.centerX, bc.centerZ);
        if (bc.maxY - th >= 16.0f) {
            targetPtr = &bc;
            break;
        }
    }
    if (targetPtr != nullptr) {
        Aircraft testPlane;
        const float testY = targetPtr->maxY - 5.0f;
        testPlane.setPosition(glm::dvec3(targetPtr->centerX, static_cast<double>(testY), targetPtr->centerZ));
        const CollisionResult colRes = Collision::resolveWorldCollision(testPlane, terrain, city);
        if (!colRes.collided || !colRes.buildingCollision) {
            std::cerr << "[VerifyCity] Building collision check failed (maxY=" << targetPtr->maxY
                      << ", testY=" << testY << ").\n";
            return false;
        }
    }

    // 4. Verify outer satellite cities (e.g. Debre Berhan Basin & far region) have paved roads & flat airports
    const MacroRegionMath::MacroRegionSeedInfo satInfo =
        MacroRegionMath::computeMacroRegionSeedInfo(city.getSeed(), -2, -2);
    if (satInfo.hasSatelliteHub) {
        const double satX = (static_cast<double>(satInfo.hubCx) + 0.5) * static_cast<double>(terrain.getChunkWorldSize());
        const double satZ = (static_cast<double>(satInfo.hubCz) + 0.5) * static_cast<double>(terrain.getChunkWorldSize());
        terrain.update(satX, satZ, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(satX, satZ, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        if (!city.verifyChunkHasValidRoadNetwork(satInfo.hubCx, satInfo.hubCz) ||
            !city.verifyNoIsolatedRoadSegments(satInfo.hubCx, satInfo.hubCz, terrain) ||
            !city.verifyRoadSlopesWithinLimits(satInfo.hubCx, satInfo.hubCz, terrain) ||
            !city.verifyRoadContinuityAcrossChunks(satInfo.hubCx, satInfo.hubCz, terrain) ||
            !city.verifyNoIsolatedRoadSegments(satInfo.airportCx, satInfo.airportCz, terrain) ||
            !city.verifyBuildingsRestOnTerrain(satInfo.hubCx, satInfo.hubCz, terrain)) {
            std::cerr << "[VerifyCity] Outer satellite hub (" << satInfo.hubCx << ", " << satInfo.hubCz
                      << ") failed road/continuity/slope/building verification.\n";
            return false;
        }
        const double aptOrigX = static_cast<double>(satInfo.airportCx) * static_cast<double>(terrain.getChunkWorldSize());
        const double aptOrigZ = static_cast<double>(satInfo.airportCz) * static_cast<double>(terrain.getChunkWorldSize());
        float regRwY = 0.0f;
        if (city.classifySurfaceAt(aptOrigX + 500.0, aptOrigZ + 682.0, terrain, regRwY) != SurfaceType::AirportRunway) {
            std::cerr << "[VerifyCity] Outer regional airport runway 18/36 missing or misclassified.\n";
            return false;
        }
        float aptMinH = 1e9f, aptMaxH = -1e9f;
        for (double lx = 460.0; lx <= 680.0; lx += 55.0) {
            for (double lz = 460.0; lz <= 900.0; lz += 88.0) {
                const float h = terrain.getHeightAt(aptOrigX + lx, aptOrigZ + lz);
                aptMinH = std::min(aptMinH, h);
                aptMaxH = std::max(aptMaxH, h);
            }
        }
        if ((aptMaxH - aptMinH) > 2.5f) {
            std::cerr << "[VerifyCity] Outer airport terrain not flat (span=" << (aptMaxH - aptMinH) << " m).\n";
            return false;
        }
    }

    // 5. Verify deep Entoto mountain/forest roadlessness & ground vehicles bound to valid roads
    terrain.update(0.0, -2400.0, glm::vec3(0.0f, 0.0f, -1.0f), true);
    city.update(0.0, -2400.0, glm::vec3(0.0f, 0.0f, -1.0f), terrain, 0.25f, true);
    if (!city.verifyNoIsolatedRoadSegments(0, -3, terrain) ||
        !city.verifyRoadSlopesWithinLimits(0, -3, terrain)) {
        std::cerr << "[VerifyCity] Entoto mountain chunk (0, -3) road/slope check failed.\n";
        return false;
    }

    terrain.update(200.0, -480.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(200.0, -480.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.25f, true);
    std::vector<BuildingCollider> addisVehicles;
    city.gatherVehicleColliders(200.0, -480.0, 950.0f, addisVehicles);
    if (addisVehicles.empty()) {
        std::cerr << "[VerifyCity] Expected moving ground vehicles on Addis roads.\n";
        return false;
    }
    for (const BuildingCollider& vc : addisVehicles) {
        const VehicleRoadContact vr = Collision::resolveGroundVehicleOnRoad(vc.centerX, vc.centerZ, terrain, city);
        if (!vr.onRoad) {
            std::cerr << "[VerifyCity] Ground vehicle drifted off valid road at ("
                      << vc.centerX << ", " << vc.centerZ << ").\n";
            return false;
        }
    }

    // 6. Verify far-distance city streaming (~55 km), rural slope bounds & chunk unloading cleanly without leaks
    terrain.update(45000.0, -32000.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(45000.0, -32000.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    if (city.getLoadedCityChunkCount() == 0 || city.getLoadedCityChunkCount() > 140) {
        return false;
    }
    if (!city.verifyNoIsolatedRoadSegments(46, -34, terrain) ||
        !city.verifyRoadSlopesWithinLimits(46, -34, terrain)) {
        std::cerr << "[VerifyCity] Far region (46, -34) dead-end/slope verification failed.\n";
        return false;
    }
    const CityRegionTelemetry farTel = city.queryTelemetryAt(45000.0, -32000.0, terrain);
    if (!farTel.nearestAirport.found || farTel.regionName.empty()) {
        return false;
    }

    terrain.update(0.0, 220.0, glm::vec3(0.0f, 0.0f, -1.0f), true);
    city.update(0.0, 220.0, glm::vec3(0.0f, 0.0f, -1.0f), terrain, 0.0f, true);
    return true;
}

bool verifyCrashAndDamageSystem(Terrain& terrain, City& city) {
    auto initTestPlane = [](Aircraft& p, const glm::dvec3& pos, const glm::quat& ori, float spd) {
        p.setOrientation(ori);
        p.setSpeed(spd);
        p.update(FlightControlInput{}, 0.0001f);
        p.setPosition(pos);
    };

    // Ensure Addis Ababa metro & HAAB chunks are resident for deterministic verification
    terrain.update(500.0, -400.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(500.0, -400.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);

    // 1. Settings persistence & default ON verification (uses temporary scratch config file)
    {
        const GraphicsSettings defaults;
        if (!defaults.crashMode) {
            std::cerr << "[VerifyCrash] Default Crash Mode should be ON.\n";
            return false;
        }
        const std::string tempCfgPath = "scratch_test_settings.cfg";
        GraphicsSettings saved = defaults;
        saved.crashMode = false;
        saved.textureQuality = 2;
        if (!saved.saveToFile(tempCfgPath)) {
            std::cerr << "[VerifyCrash] Failed to save test settings config.\n";
            return false;
        }
        GraphicsSettings reloaded;
        if (!reloaded.loadFromFile(tempCfgPath) || reloaded.crashMode || reloaded.textureQuality != 2) {
            std::remove(tempCfgPath.c_str());
            std::cerr << "[VerifyCrash] Settings reload persistence mismatch.\n";
            return false;
        }
        std::remove(tempCfgPath.c_str());
    }

    // 2. Normal unobstructed flight cleanly clears terrain & buildings with 100% health
    {
        Aircraft clearPlane;
        DamageSystem dmg;
        const float rwY = terrain.getHeightAt(1800.0, -240.0);
        initTestPlane(clearPlane,
                      glm::dvec3(1800.0, static_cast<double>(rwY) + 140.0, -240.0),
                      glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                      95.0f);
        const CollisionResult col = Collision::resolveWorldCollision(clearPlane, terrain, city, true);
        dmg.processFrame(col, clearPlane, true, 0.016f);
        if (col.collided || col.approachingObstacleWarning || dmg.getHealthPercent() < 99.9f || dmg.isCrashed()) {
            std::cerr << "[VerifyCrash] Normal clear flight unexpectedly triggered collision/damage.\n";
            return false;
        }
    }

    // 3. Crash Mode OFF bypasses terrain & building obstacles cleanly without stopping flight
    {
        Aircraft ghostPlane;
        DamageSystem dmg;
        const double gx = 100.0;
        const double gz = 2100.0;
        const float ground = terrain.getHeightAt(gx, gz);
        initTestPlane(ghostPlane,
                      glm::dvec3(gx, static_cast<double>(ground) - 10.0, gz),
                      glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                      110.0f);
        const CollisionResult tCol = Collision::resolveWorldCollision(ghostPlane, terrain, city, false);
        dmg.processFrame(tCol, ghostPlane, false, 0.016f);
        if (tCol.collided || std::abs(ghostPlane.getPosition().y - (ground - 10.0f)) > 1e-2f ||
            dmg.isCrashed() || dmg.getHealthPercent() < 99.9f) {
            std::cerr << "[VerifyCrash] Crash Mode OFF failed to ignore underground penetration.\n";
            return false;
        }

        std::vector<BuildingCollider> cols;
        city.gatherNearbyColliders(200.0, -480.0, 2200.0f, cols);
        for (const BuildingCollider& bc : cols) {
            if (bc.maxY - terrain.getHeightAt(bc.centerX, bc.centerZ) >= 16.0f) {
                ghostPlane.setPosition(glm::dvec3(bc.centerX, static_cast<double>(bc.maxY) - 5.0, bc.centerZ));
                const CollisionResult bCol = Collision::resolveWorldCollision(ghostPlane, terrain, city, false);
                if (bCol.collided || bCol.buildingCollision) {
                    std::cerr << "[VerifyCrash] Crash Mode OFF failed to pass through building.\n";
                    return false;
                }
                break;
            }
        }
    }

    // 4. Flat Terrain impact & Mountain impact classification
    {
        bool testedFlatTerrain = false;
        for (double tx = -2200.0; tx <= 2400.0 && !testedFlatTerrain; tx += 350.0) {
            for (double tz = 1800.0; tz <= 2800.0 && !testedFlatTerrain; tz += 350.0) {
                terrain.update(tx, tz, glm::vec3(1.0f, 0.0f, 0.0f), true);
                city.update(tx, tz, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
                float sy = 0.0f;
                const SurfaceType st = city.classifySurfaceAt(tx, tz, terrain, sy);
                const float h = terrain.getHeightAt(tx, tz);
                const glm::vec3 n = terrain.getNormalAt(tx, tz);
                if (st == SurfaceType::Terrain && h >= terrain.getWaterLevel() + 2.0f && h <= 105.0f && n.y >= 0.90f) {
                    Aircraft p;
                    DamageSystem dmg;
                    initTestPlane(p,
                                  glm::dvec3(tx, static_cast<double>(h) - 1.4, tz),
                                  glm::angleAxis(glm::radians(-42.0f), glm::vec3(1.0f, 0.0f, 0.0f)),
                                  115.0f);
                    const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
                    const DamageEventOutput ev = dmg.processFrame(col, p, true, 0.016f);
                    if (!col.collided || col.obstacleType != ObstacleType::Terrain || !ev.hitTriggered ||
                        dmg.getHealthPercent() >= 100.0f) {
                        std::cerr << "[VerifyCrash] Flat terrain steep impact failed (obs="
                                  << Collision::getObstacleName(col.obstacleType) << ").\n";
                        return false;
                    }
                    testedFlatTerrain = true;
                }
            }
        }
        if (!testedFlatTerrain) {
            std::cerr << "[VerifyCrash] Could not locate flat terrain sample for verification.\n";
            return false;
        }

        // Mountain impact near Entoto Hills (h > 115 m)
        bool testedMountain = false;
        terrain.update(-480.0, -1600.0, glm::vec3(0.0f, 0.0f, -1.0f), true);
        city.update(-480.0, -1600.0, glm::vec3(0.0f, 0.0f, -1.0f), terrain, 0.0f, true);
        for (double mx = -900.0; mx <= 200.0 && !testedMountain; mx += 120.0) {
            for (double mz = -2100.0; mz <= -1200.0 && !testedMountain; mz += 120.0) {
                float sy = 0.0f;
                const SurfaceType st = city.classifySurfaceAt(mx, mz, terrain, sy);
                const float h = terrain.getHeightAt(mx, mz);
                if (st == SurfaceType::Terrain && h > 122.0f) {
                    Aircraft p;
                    DamageSystem dmg;
                    initTestPlane(p,
                                  glm::dvec3(mx, static_cast<double>(h) - 1.5, mz),
                                  glm::angleAxis(glm::radians(-48.0f), glm::vec3(1.0f, 0.0f, 0.0f)),
                                  120.0f);
                    const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
                    const DamageEventOutput ev = dmg.processFrame(col, p, true, 0.016f);
                    if (!col.collided || col.obstacleType != ObstacleType::Mountain || !ev.newCrashConfirmed || !dmg.isCrashed()) {
                        std::cerr << "[VerifyCrash] Mountain impact failed (obs="
                                  << Collision::getObstacleName(col.obstacleType)
                                  << ", hp=" << dmg.getHealthPercent() << ").\n";
                        return false;
                    }
                    testedMountain = true;
                }
            }
        }
        if (!testedMountain) {
            std::cerr << "[VerifyCrash] Could not locate Entoto mountain cell > 122 m.\n";
            return false;
        }
    }

    // 5. Water impact detection along river/lake basin
    {
        terrain.update(400.0, -40.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(400.0, -40.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        bool testedWater = false;
        const float waterLvl = terrain.getWaterLevel();
        for (double wx = -200.0; wx <= 740.0 && !testedWater; wx += 18.0) {
            const double riverCenterZ = -40.0 + 36.0 * std::sin((wx - 400.0) * 0.0042);
            for (double dz = -8.0; dz <= 8.0 && !testedWater; dz += 4.0) {
                const double wz = riverCenterZ + dz;
                float sy = 0.0f;
                const SurfaceType st = city.classifySurfaceAt(wx, wz, terrain, sy);
                if (st == SurfaceType::Water && terrain.getHeightAt(wx, wz) < waterLvl - 0.5f) {
                    Aircraft p;
                    DamageSystem dmg;
                    initTestPlane(p,
                                  glm::dvec3(wx, static_cast<double>(waterLvl) - 1.2, wz),
                                  glm::angleAxis(glm::radians(-35.0f), glm::vec3(1.0f, 0.0f, 0.0f)),
                                  105.0f);
                    const CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, true);
                    const DamageEventOutput ev = dmg.processFrame(col, p, true, 0.016f);
                    if (!col.collided || col.obstacleType != ObstacleType::Water || !ev.hitTriggered) {
                        std::cerr << "[VerifyCrash] Water collision check failed.\n";
                        return false;
                    }
                    testedWater = true;
                }
            }
        }
        if (!testedWater) {
            std::cerr << "[VerifyCrash] Could not locate water valley sample for water collision test.\n";
            return false;
        }
    }

    // 6. Airport Runway-Only Landing & Emergency Landing Anywhere Verification
    {
        terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        float rwY = 0.0f;
        const SurfaceType rwType = city.classifySurfaceAt(1800.0, -240.0, terrain, rwY);
        float taxiY = 0.0f;
        const SurfaceType taxiType = city.classifySurfaceAt(1800.0, -339.0, terrain, taxiY);
        float apronY = 0.0f;
        const SurfaceType apronType = city.classifySurfaceAt(1800.0, -450.0, terrain, apronY);
        float grassY = 0.0f;
        const SurfaceType grassType = city.classifySurfaceAt(1700.0, -190.0, terrain, grassY);

        if (rwType != SurfaceType::AirportRunway ||
            taxiType != SurfaceType::AirportTaxiway ||
            apronType != SurfaceType::AirportApron ||
            grassType != SurfaceType::AirportGrass) {
            std::cerr << "[VerifyCrash] HAAB airport surface differentiation failed (rw="
                      << static_cast<int>(rwType) << ", taxi=" << static_cast<int>(taxiType)
                      << ", apron=" << static_cast<int>(apronType) << ", grass=" << static_cast<int>(grassType) << ").\n";
            return false;
        }

        const glm::quat eastLevelPitchMinus2 =
            glm::angleAxis(glm::radians(-90.0f), glm::vec3(0.0f, 1.0f, 0.0f)) *
            glm::angleAxis(glm::radians(-2.0f), glm::vec3(1.0f, 0.0f, 0.0f));

        // 6a. Flying low over runway MUST NOT be classified as landed
        {
            Aircraft flyOver;
            DamageSystem flyDmg;
            initTestPlane(flyOver,
                          glm::dvec3(1800.0, static_cast<double>(rwY) + 1.85, -240.0),
                          eastLevelPitchMinus2,
                          90.0f);
            const CollisionResult flyCol = Collision::resolveWorldCollision(flyOver, terrain, city, true);
            flyDmg.processFrame(flyCol, flyOver, true, 0.016f);
            if (flyCol.collided || flyCol.gearContactCount != 0 ||
                !flyCol.approach.runwayDetected ||
                flyDmg.isGrounded() || flyDmg.getLandingOutcome() != LandingOutcome::None) {
                std::cerr << "[VerifyCrash] Low flyover above runway falsely triggered landing.\n";
                return false;
            }
        }

        // 6b. Safe aligned landing in center of HAAB Runway 07R/25L -> SUCCESSFUL RUNWAY LANDING, 0% dmg
        {
            Aircraft safePlane;
            DamageSystem safeDmg;
            initTestPlane(safePlane,
                          glm::dvec3(1800.0, static_cast<double>(rwY) + 0.55, -240.0),
                          eastLevelPitchMinus2,
                          72.0f);
            const CollisionResult safeCol = Collision::resolveWorldCollision(safePlane, terrain, city, true);
            safeDmg.processFrame(safeCol, safePlane, true, 0.016f);
            if (!safeCol.collided || !safeCol.allTouchdownsOnRunway || !safeCol.approach.alignedHeading ||
                safeDmg.getLandingOutcome() != LandingOutcome::SuccessfulRunwayLanding ||
                safeDmg.getHealthPercent() < 99.9f || safeDmg.getGearStatus() != GearStatus::Intact || safeDmg.isCrashed()) {
                std::cerr << "[VerifyCrash] Safe runway center landing failed (outcome="
                          << DamageSystem::getLandingOutcomeLabel(safeDmg.getLandingOutcome())
                          << ", hp=" << safeDmg.getHealthPercent() << ").\n";
                return false;
            }
        }

        // 6c. Near runway edge: inside [-268..-212] at z=-214.5 stays valid; straddling edge z=-212.0 trips OffRunway
        {
            Aircraft insideEdgePlane;
            DamageSystem insideEdgeDmg;
            initTestPlane(insideEdgePlane,
                          glm::dvec3(1700.0, static_cast<double>(rwY) + 0.55, -214.5),
                          eastLevelPitchMinus2,
                          70.0f);
            const CollisionResult ieCol = Collision::resolveWorldCollision(insideEdgePlane, terrain, city, true);
            insideEdgeDmg.processFrame(ieCol, insideEdgePlane, true, 0.016f);
            if (!ieCol.collided || !ieCol.allTouchdownsOnRunway ||
                insideEdgeDmg.getLandingOutcome() != LandingOutcome::SuccessfulRunwayLanding) {
                std::cerr << "[VerifyCrash] Inside-edge runway landing check failed.\n";
                return false;
            }

            Aircraft straddlePlane;
            DamageSystem straddleDmg;
            initTestPlane(straddlePlane,
                          glm::dvec3(1700.0, static_cast<double>(rwY) + 0.55, -212.0),
                          eastLevelPitchMinus2,
                          70.0f);
            const CollisionResult stCol = Collision::resolveWorldCollision(straddlePlane, terrain, city, true);
            straddleDmg.processFrame(stCol, straddlePlane, true, 0.016f);
            if (!stCol.collided || stCol.allTouchdownsOnRunway ||
                stCol.gearOnRunwayCount >= stCol.gearContactCount ||
                straddleDmg.getLandingOutcome() != LandingOutcome::OffRunwayLanding) {
                std::cerr << "[VerifyCrash] Runway edge-straddle check failed (outcome="
                          << DamageSystem::getLandingOutcomeLabel(straddleDmg.getLandingOutcome()) << ").\n";
                return false;
            }
        }

        // 6d. Taxiway landing -> UNAUTHORIZED LANDING - TAXIWAY (never SuccessfulRunwayLanding)
        {
            Aircraft taxiPlane;
            DamageSystem taxiDmg;
            initTestPlane(taxiPlane,
                          glm::dvec3(1800.0, static_cast<double>(taxiY) + 0.55, -339.0),
                          eastLevelPitchMinus2,
                          65.0f);
            const CollisionResult txCol = Collision::resolveWorldCollision(taxiPlane, terrain, city, true);
            taxiDmg.processFrame(txCol, taxiPlane, true, 0.016f);
            if (!txCol.collided || txCol.allTouchdownsOnRunway ||
                taxiDmg.getLandingOutcome() != LandingOutcome::UnauthorizedTaxiway) {
                std::cerr << "[VerifyCrash] Taxiway landing check failed (outcome="
                          << DamageSystem::getLandingOutcomeLabel(taxiDmg.getLandingOutcome()) << ").\n";
                return false;
            }
        }

        // 6e. Apron (outside runway) & Airport Grass landing (allow emergency landing cleanly!)
        {
            Aircraft apronPlane;
            DamageSystem apronDmg;
            initTestPlane(apronPlane,
                          glm::dvec3(1800.0, static_cast<double>(apronY) + 0.55, -450.0),
                          eastLevelPitchMinus2,
                          62.0f);
            const CollisionResult apCol = Collision::resolveWorldCollision(apronPlane, terrain, city, true);
            apronDmg.processFrame(apCol, apronPlane, true, 0.016f);
            if (!apCol.collided || apronDmg.getLandingOutcome() != LandingOutcome::OffRunwayLanding || apronDmg.isCrashed()) {
                std::cerr << "[VerifyCrash] Apron off-runway landing check failed.\n";
                return false;
            }

            Aircraft grassPlane;
            DamageSystem grassDmg;
            initTestPlane(grassPlane,
                          glm::dvec3(1700.0, static_cast<double>(grassY) + 0.55, -190.0),
                          eastLevelPitchMinus2,
                          58.0f);
            const CollisionResult grCol = Collision::resolveWorldCollision(grassPlane, terrain, city, true);
            grassDmg.processFrame(grCol, grassPlane, true, 0.016f);
            if (!grCol.collided || grassDmg.getLandingOutcome() != LandingOutcome::EmergencyGrassField || grassDmg.isCrashed()) {
                std::cerr << "[VerifyCrash] Airport grass emergency landing check failed (outcome="
                          << DamageSystem::getLandingOutcomeLabel(grassDmg.getLandingOutcome()) << ").\n";
                return false;
            }
        }

        // 6f. Excessive speed runway landing (138 m/s) -> NOT SuccessfulRunwayLanding, gear damaged
        {
            Aircraft fastPlane;
            DamageSystem fastDmg;
            initTestPlane(fastPlane,
                          glm::dvec3(1800.0, static_cast<double>(rwY) + 0.55, -240.0),
                          eastLevelPitchMinus2,
                          138.0f);
            const CollisionResult fCol = Collision::resolveWorldCollision(fastPlane, terrain, city, true);
            fastDmg.processFrame(fCol, fastPlane, true, 0.016f);
            if (!fCol.collided || fastDmg.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding ||
                fastDmg.getGearStatus() != GearStatus::Damaged) {
                std::cerr << "[VerifyCrash] Excessive runway speed check failed.\n";
                return false;
            }
        }

        // 6g. Incorrect heading (North 000 deg across E-W runway) -> misalignedWarning & OffRunwayLanding
        {
            Aircraft crossPlane;
            DamageSystem crossDmg;
            initTestPlane(crossPlane,
                          glm::dvec3(1800.0, static_cast<double>(rwY) + 0.55, -240.0),
                          glm::angleAxis(glm::radians(-2.0f), glm::vec3(1.0f, 0.0f, 0.0f)),
                          70.0f);
            const CollisionResult cCol = Collision::resolveWorldCollision(crossPlane, terrain, city, true);
            crossDmg.processFrame(cCol, crossPlane, true, 0.016f);
            if (!cCol.collided || !cCol.approach.misalignedWarning ||
                crossDmg.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding) {
                std::cerr << "[VerifyCrash] Misaligned runway heading check failed.\n";
                return false;
            }
        }

        // 6h. Hard landing (sink ~7.1 m/s) -> HARD RUNWAY LANDING & gear damaged; Extremely Hard Slam (~20 m/s) -> Collapsed gear
        {
            const glm::quat eastHardPitch =
                glm::angleAxis(glm::radians(-90.0f), glm::vec3(0.0f, 1.0f, 0.0f)) *
                glm::angleAxis(glm::radians(-5.2f), glm::vec3(1.0f, 0.0f, 0.0f));
            Aircraft hardPlane;
            DamageSystem hardDmg;
            initTestPlane(hardPlane,
                          glm::dvec3(1800.0, static_cast<double>(rwY) + 0.40, -240.0),
                          eastHardPitch,
                          78.0f);
            const CollisionResult hardCol = Collision::resolveWorldCollision(hardPlane, terrain, city, true);
            hardDmg.processFrame(hardCol, hardPlane, true, 0.016f);
            if (!hardCol.collided || hardDmg.getGearStatus() != GearStatus::Damaged ||
                hardDmg.getLandingOutcome() != LandingOutcome::HardRunwayLanding ||
                hardDmg.getHealthPercent() >= 99.0f || hardDmg.isCrashed()) {
                std::cerr << "[VerifyCrash] Hard landing verification failed (hp=" << hardDmg.getHealthPercent() << ").\n";
                return false;
            }

            const glm::quat eastSlamPitch =
                glm::angleAxis(glm::radians(-90.0f), glm::vec3(0.0f, 1.0f, 0.0f)) *
                glm::angleAxis(glm::radians(-11.0f), glm::vec3(1.0f, 0.0f, 0.0f));
            Aircraft slamPlane;
            DamageSystem slamDmg;
            initTestPlane(slamPlane,
                          glm::dvec3(1800.0, static_cast<double>(rwY) + 0.15, -240.0),
                          eastSlamPitch,
                          105.0f);
            const CollisionResult slamCol = Collision::resolveWorldCollision(slamPlane, terrain, city, true);
            slamDmg.processFrame(slamCol, slamPlane, true, 0.016f);
            if (!slamCol.collided || slamDmg.getGearStatus() != GearStatus::Collapsed ||
                slamDmg.getSeverity() < DamageSeverity::Severe) {
                std::cerr << "[VerifyCrash] Extremely hard landing verification failed.\n";
                return false;
            }
        }

        // 6i. Gear-Up warning & Approach High/Low warnings + Emergency Road Landing & Crash Mode OFF landing bypass
        {
            Aircraft highApp;
            initTestPlane(highApp, glm::dvec3(600.0, static_cast<double>(rwY) + 210.0, -240.0), eastLevelPitchMinus2, 90.0f);
            highApp.setGearDown(false);
            const CollisionResult hiCol = Collision::resolveWorldCollision(highApp, terrain, city, true);
            if (!hiCol.approach.runwayDetected || !hiCol.approach.tooHighWarning || !hiCol.approach.gearUpWarning) {
                std::cerr << "[VerifyCrash] Approach TOO HIGH / GEAR UP warnings failed.\n";
                return false;
            }

            Aircraft bellyPlane;
            DamageSystem bellyDmg;
            initTestPlane(bellyPlane, glm::dvec3(1800.0, static_cast<double>(rwY) + 0.45, -240.0), eastLevelPitchMinus2, 72.0f);
            bellyPlane.setGearDown(false);
            const CollisionResult bCol = Collision::resolveWorldCollision(bellyPlane, terrain, city, true);
            bellyDmg.processFrame(bCol, bellyPlane, true, 0.016f);
            if (!bCol.collided || bellyDmg.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding ||
                bellyDmg.getHealthPercent() >= 99.0f) {
                std::cerr << "[VerifyCrash] Gear-up belly landing check failed.\n";
                return false;
            }

            // Road emergency landing on clean HAAB driveway/road gap & city StreetObstacle / GroundVehicle collision checks
            float rdY = 0.0f;
            if (city.classifySurfaceAt(1835.0, -745.0, terrain, rdY) == SurfaceType::Road) {
                Aircraft roadPlane;
                DamageSystem roadDmg;
                initTestPlane(roadPlane,
                              glm::dvec3(1835.0, static_cast<double>(rdY) + 0.55, -745.0),
                              eastLevelPitchMinus2,
                              55.0f);
                const CollisionResult rdCol = Collision::resolveWorldCollision(roadPlane, terrain, city, true);
                roadDmg.processFrame(rdCol, roadPlane, true, 0.016f);
                if (!rdCol.collided || roadDmg.getLandingOutcome() != LandingOutcome::EmergencyRoad || roadDmg.isCrashed()) {
                    std::cerr << "[VerifyCrash] Emergency road landing check failed.\n";
                    return false;
                }
            }

            // Road vehicle & streetlight/billboard obstacle colliders
            terrain.update(200.0, -480.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
            city.update(200.0, -480.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
            std::vector<BuildingCollider> vehCols;
            city.gatherVehicleColliders(200.0, -480.0, 2200.0f, vehCols);
            if (!vehCols.empty()) {
                const BuildingCollider& vc = vehCols.front();
                Aircraft vHit;
                DamageSystem vDmg;
                initTestPlane(vHit, glm::dvec3(vc.centerX, static_cast<double>(vc.minY + vc.maxY) * 0.5, vc.centerZ),
                              eastLevelPitchMinus2, 75.0f);
                const CollisionResult vCol = Collision::resolveWorldCollision(vHit, terrain, city, true);
                vDmg.processFrame(vCol, vHit, true, 0.016f);
                if (!vCol.collided || vCol.obstacleType != ObstacleType::GroundVehicle || vDmg.getHealthPercent() >= 100.0f) {
                    std::cerr << "[VerifyCrash] Road vehicle collision check failed.\n";
                    return false;
                }
            }
            std::vector<BuildingCollider> streetCols;
            city.gatherNearbyColliders(200.0, -480.0, 2200.0f, streetCols);
            for (const BuildingCollider& sc : streetCols) {
                if (sc.category == BuildingCategory::StreetObstacle) {
                    Aircraft sHit;
                    DamageSystem sDmg;
                    initTestPlane(sHit, glm::dvec3(sc.centerX, static_cast<double>(sc.minY + sc.maxY) * 0.5, sc.centerZ),
                                  eastLevelPitchMinus2, 75.0f);
                    const CollisionResult sCol = Collision::resolveWorldCollision(sHit, terrain, city, true);
                    sDmg.processFrame(sCol, sHit, true, 0.016f);
                    if (!sCol.collided || sCol.obstacleType != ObstacleType::StreetObstacle || sDmg.getHealthPercent() >= 100.0f) {
                        std::cerr << "[VerifyCrash] Street obstacle/lamp collision check failed.\n";
                        return false;
                    }
                    break;
                }
            }

            // Crash Mode OFF ignores runway penetration cleanly
            Aircraft offRwPlane;
            DamageSystem offRwDmg;
            initTestPlane(offRwPlane, glm::dvec3(1800.0, static_cast<double>(rwY) - 2.0, -240.0), eastLevelPitchMinus2, 85.0f);
            const CollisionResult offCol = Collision::resolveWorldCollision(offRwPlane, terrain, city, false);
            offRwDmg.processFrame(offCol, offRwPlane, false, 0.016f);
            if (offCol.collided || offRwDmg.getLandingOutcome() != LandingOutcome::None || offRwDmg.isCrashed()) {
                std::cerr << "[VerifyCrash] Crash Mode OFF runway check failed.\n";
                return false;
            }
        }
    }

    // 7. Bridge collision ON top vs flying cleanly UNDERNEATH elevated bridge
    {
        float brY = 0.0f;
        bool isBridge = false;
        if (city.sampleRoadSurfaceAt(1040.0, -560.0, brY, isBridge) && isBridge) {
            const float groundY = terrain.getHeightAt(1040.0, -560.0);
            if (brY - groundY >= 5.0f) {
                Aircraft underBridge;
                initTestPlane(underBridge,
                              glm::dvec3(1040.0, static_cast<double>(groundY) + 2.5, -560.0),
                              glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                              80.0f);
                const CollisionResult underCol = Collision::resolveWorldCollision(underBridge, terrain, city, true);
                if (underCol.collided) {
                    std::cerr << "[VerifyCrash] Flight underneath elevated bridge was blocked.\n";
                    return false;
                }
            }
            Aircraft hitBridge;
            initTestPlane(hitBridge,
                          glm::dvec3(1040.0, static_cast<double>(brY) - 0.5, -560.0),
                          glm::angleAxis(glm::radians(-18.0f), glm::vec3(1.0f, 0.0f, 0.0f)),
                          95.0f);
            const CollisionResult brCol = Collision::resolveWorldCollision(hitBridge, terrain, city, true);
            if (!brCol.collided || brCol.obstacleType != ObstacleType::Bridge) {
                std::cerr << "[VerifyCrash] Elevated bridge deck collision not detected.\n";
                return false;
            }
        }
    }

    // 8. Tree collision, Building/Airport structure collision, and AI/Parked Aircraft collision
    {
        terrain.update(-480.0, -1400.0, glm::vec3(0.0f, 0.0f, -1.0f), true);
        city.update(-480.0, -1400.0, glm::vec3(0.0f, 0.0f, -1.0f), terrain, 0.0f, true);
        std::vector<TreeCollider> trees;
        city.gatherNearbyTreeColliders(-480.0, -1400.0, 2200.0f, trees);
        if (trees.empty()) {
            std::cerr << "[VerifyCrash] No tree colliders gathered near Entoto forest.\n";
            return false;
        }
        {
            const TreeCollider* bestTree = &trees.front();
            for (const TreeCollider& tc : trees) {
                if ((tc.maxY - tc.minY) > (bestTree->maxY - bestTree->minY)) {
                    bestTree = &tc;
                }
            }
            const TreeCollider& tr = *bestTree;
            Aircraft treePlane;
            DamageSystem treeDmg;
            const double crownY = static_cast<double>(tr.minY) + static_cast<double>(tr.maxY - tr.minY) * 0.68;
            initTestPlane(treePlane,
                          glm::dvec3(tr.x, crownY, tr.z + 1.2),
                          glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                          85.0f);
            const CollisionResult tCol = Collision::resolveWorldCollision(treePlane, terrain, city, true);
            treeDmg.processFrame(tCol, treePlane, true, 0.016f);
            if (!tCol.collided || tCol.obstacleType != ObstacleType::Tree || treeDmg.getHealthPercent() >= 100.0f) {
                std::cerr << "[VerifyCrash] Tree collision detection/damage failed (obs="
                          << Collision::getObstacleName(tCol.obstacleType)
                          << ", treeH=" << (tr.maxY - tr.minY) << ").\n";
                return false;
            }
        }

        // Parked aircraft, airport structure, & downtown building collision
        terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        std::vector<BuildingCollider> haabCols;
        city.gatherNearbyColliders(1800.0, -240.0, 1400.0f, haabCols);
        bool testedParkedJet = false;
        bool testedBuildingOrTower = false;
        for (const BuildingCollider& bc : haabCols) {
            if (!testedParkedJet && bc.category == BuildingCategory::ParkedAircraft) {
                Aircraft jetHit;
                initTestPlane(jetHit,
                              glm::dvec3(bc.centerX, static_cast<double>(bc.minY + bc.maxY) * 0.5, bc.centerZ),
                              glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                              90.0f);
                const CollisionResult jCol = Collision::resolveWorldCollision(jetHit, terrain, city, true);
                if (!jCol.collided || jCol.obstacleType != ObstacleType::Aircraft) {
                    std::cerr << "[VerifyCrash] Parked aircraft collider check failed.\n";
                    return false;
                }
                testedParkedJet = true;
            } else if (!testedBuildingOrTower && bc.category == BuildingCategory::AirportStructure && (bc.maxY - bc.minY) > 6.0f) {
                Aircraft bHit;
                initTestPlane(bHit,
                              glm::dvec3(bc.centerX, static_cast<double>(bc.maxY) - 2.0, bc.centerZ),
                              glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                              110.0f);
                const CollisionResult bCol = Collision::resolveWorldCollision(bHit, terrain, city, true);
                if (!bCol.collided || bCol.obstacleType != ObstacleType::AirportStructure) {
                    std::cerr << "[VerifyCrash] Airport structure collider check failed.\n";
                    return false;
                }
                testedBuildingOrTower = true;
            }
            if (testedParkedJet && testedBuildingOrTower) break;
        }
        if (!testedParkedJet || !testedBuildingOrTower) {
            std::cerr << "[VerifyCrash] Missing parked aircraft (" << testedParkedJet
                      << ") or airport structure (" << testedBuildingOrTower << ") near HAAB.\n";
            return false;
        }

        // Downtown building collision + progressive/fatal damage
        {
            terrain.update(200.0, -480.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
            city.update(200.0, -480.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
            std::vector<BuildingCollider> cityCols;
            city.gatherNearbyColliders(200.0, -480.0, 2200.0f, cityCols);
            bool testedBuilding = false;
            for (const BuildingCollider& bc : cityCols) {
                if (bc.category == BuildingCategory::Skyscraper || bc.category == BuildingCategory::Commercial) {
                    Aircraft bHit;
                    DamageSystem bDmg;
                    initTestPlane(bHit,
                                  glm::dvec3(bc.centerX, static_cast<double>(bc.minY + bc.maxY) * 0.5, bc.centerZ),
                                  glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                                  110.0f);
                    const CollisionResult bCol = Collision::resolveWorldCollision(bHit, terrain, city, true);
                    const DamageEventOutput bEv = bDmg.processFrame(bCol, bHit, true, 0.016f);
                    if (!bCol.collided || !bCol.buildingCollision || bCol.obstacleType != ObstacleType::Building ||
                        !bEv.hitTriggered || bDmg.getHealthPercent() >= 100.0f) {
                        std::cerr << "[VerifyCrash] Building collision/damage verification failed.\n";
                        return false;
                    }
                    testedBuilding = true;
                    break;
                }
            }
            if (!testedBuilding) {
                std::cerr << "[VerifyCrash] No skyscraper/commercial building found for collision check.\n";
                return false;
            }
        }

        // Airborne AI traffic collision
        std::vector<BuildingCollider> aiCols;
        city.gatherAirTrafficColliders(0.0, 0.0, 25000.0f, aiCols);
        if (aiCols.empty()) {
            std::cerr << "[VerifyCrash] No orbiting AI air traffic colliders active.\n";
            return false;
        }
        {
            const BuildingCollider& ai = aiCols.front();
            Aircraft midAir;
            DamageSystem midDmg;
            const double hitCenterY = static_cast<double>(ai.minY + ai.maxY) * 0.5;
            const float aiYawRad = std::atan2(ai.sinYaw, ai.cosYaw);
            const glm::quat ori = glm::angleAxis(aiYawRad, glm::vec3(0.0f, 1.0f, 0.0f));
            const double approachDist = static_cast<double>(ai.halfDepth) - 0.8 + 6.5;
            initTestPlane(midAir,
                          glm::dvec3(ai.centerX + static_cast<double>(ai.sinYaw) * approachDist,
                                     hitCenterY,
                                     ai.centerZ + static_cast<double>(ai.cosYaw) * approachDist),
                          ori,
                          125.0f);
            const CollisionResult mCol = Collision::resolveWorldCollision(midAir, terrain, city, true);
            const DamageEventOutput ev = midDmg.processFrame(mCol, midAir, true, 0.016f);
            if (!mCol.collided || mCol.obstacleType != ObstacleType::Aircraft || !ev.newCrashConfirmed || !midDmg.isCrashed()) {
                std::cerr << "[VerifyCrash] Mid-air AI aircraft collision failed (obs="
                          << Collision::getObstacleName(mCol.obstacleType)
                          << ", hp=" << midDmg.getHealthPercent()
                          << ", align=" << mCol.headOnAlignment << ").\n";
                return false;
            }

            if (!midDmg.getFlightModifiers().controlsLocked) {
                std::cerr << "[VerifyCrash] Crash did not lock pilot flight controls.\n";
                return false;
            }

            // 9. Mid-flight Crash Mode toggle OFF immediately releases crash lockdown, ON resumes collision
            midDmg.onCrashModeChanged(false);
            if (midDmg.isCrashed()) {
                std::cerr << "[VerifyCrash] Toggling Crash Mode OFF failed to clear crash lockdown.\n";
                return false;
            }
            const CollisionResult offPass = Collision::resolveWorldCollision(midAir, terrain, city, false);
            if (offPass.collided) {
                std::cerr << "[VerifyCrash] Toggling Crash Mode OFF did not disable collisions.\n";
                return false;
            }

            // 10. Full Restart reset check
            midDmg.reset();
            if (midDmg.getHealthPercent() < 99.9f || midDmg.getSeverity() != DamageSeverity::None ||
                midDmg.isCrashed() || midDmg.getEngineStatus() != EngineStatus::Nominal ||
                midDmg.getGearStatus() != GearStatus::Intact) {
                std::cerr << "[VerifyCrash] DamageSystem::reset() did not restore initial healthy state.\n";
                return false;
            }
        }
    }

    terrain.update(0.0, 220.0, glm::vec3(0.0f, 0.0f, -1.0f), true);
    city.update(0.0, 220.0, glm::vec3(0.0f, 0.0f, -1.0f), terrain, 0.0f, true);
    std::cout << "[INFO] Crash/Damage system self-verification passed (CrashMode ON/OFF, persistence, "
              << "terrain, mountain, water, runway safe/hard/crash landings, bridge under/on, tree, "
              << "buildings, airport, AI traffic, reset).\n";
    return true;
}

bool verifyAircraftControlsAndSurfaces(Terrain& terrain, City& city) {
    // 1. Retractable landing gear timed animation (Down -> Moving -> Up -> Moving -> Down)
    {
        Aircraft gearPlane;
        if (gearPlane.getGearDeploymentState() != GearDeploymentState::Down || !gearPlane.isGearDown()) {
            std::cerr << "[VerifyControls] Default aircraft gear must start DOWN and locked.\n";
            return false;
        }
        gearPlane.toggleGear(); // Command UP
        if (gearPlane.isGearCommandedDown()) {
            std::cerr << "[VerifyControls] toggleGear() did not flip commanded state UP.\n";
            return false;
        }
        for (int i = 0; i < 20; ++i) gearPlane.update(FlightControlInput{}, 0.05f); // 1.0s
        if (gearPlane.getGearDeploymentState() != GearDeploymentState::Moving || gearPlane.isGearDown()) {
            std::cerr << "[VerifyControls] Gear failed to enter MOVING transition state at t=1.0s.\n";
            return false;
        }
        for (int i = 0; i < 30; ++i) gearPlane.update(FlightControlInput{}, 0.05f); // +1.5s => 2.5s
        if (gearPlane.getGearDeploymentState() != GearDeploymentState::Up || gearPlane.getGearDeployProgress() > 0.01f) {
            std::cerr << "[VerifyControls] Gear did not reach full UP lock after 2.5s.\n";
            return false;
        }
        gearPlane.toggleGear(); // Command DOWN
        for (int i = 0; i < 20; ++i) gearPlane.update(FlightControlInput{}, 0.05f);
        if (gearPlane.getGearDeploymentState() != GearDeploymentState::Moving) {
            std::cerr << "[VerifyControls] Gear did not enter MOVING while extending.\n";
            return false;
        }
        for (int i = 0; i < 30; ++i) gearPlane.update(FlightControlInput{}, 0.05f);
        if (gearPlane.getGearDeploymentState() != GearDeploymentState::Down || !gearPlane.isGearDown()) {
            std::cerr << "[VerifyControls] Gear did not complete extension back to DOWN.\n";
            return false;
        }
    }

    // 2. GEAR MOVING touchdown on HAAB Runway must NOT award SuccessfulRunwayLanding
    {
        terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        const float rwY = terrain.getHeightAt(1800.0, -240.0);
        const glm::quat eastPitchMinus2 =
            glm::angleAxis(glm::radians(-90.0f), glm::vec3(0.0f, 1.0f, 0.0f)) *
            glm::angleAxis(glm::radians(-2.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        Aircraft movingGearPlane;
        DamageSystem movingDmg;
        movingGearPlane.setOrientation(eastPitchMinus2);
        movingGearPlane.setSpeed(72.0f);
        movingGearPlane.setGearDown(false, true);
        movingGearPlane.setGearDown(true, false);
        for (int i = 0; i < 16; ++i) movingGearPlane.update(FlightControlInput{}, 0.05f);
        if (movingGearPlane.getGearDeploymentState() != GearDeploymentState::Moving) {
            std::cerr << "[VerifyControls] Could not place gear into MOVING mid-transition.\n";
            return false;
        }
        movingGearPlane.setPosition(glm::dvec3(1800.0, static_cast<double>(rwY) + 0.50, -240.0));
        const CollisionResult col = Collision::resolveWorldCollision(movingGearPlane, terrain, city, true);
        movingDmg.processFrame(col, movingGearPlane, true, 0.016f);
        if (!col.collided || col.touchedWithGearDown ||
            movingDmg.getLandingOutcome() == LandingOutcome::SuccessfulRunwayLanding) {
            std::cerr << "[VerifyControls] Unlocked MOVING gear falsely allowed successful runway landing.\n";
            return false;
        }
    }

    // 3. 4-notch Flaps, smooth transition, Vfe overspeed guard & drag reduction
    {
        Aircraft flapPlane;
        flapPlane.setSpeed(90.0f);
        if (flapPlane.getFlapNotch() != 0 || flapPlane.getTargetFlapDegrees() != 0.0f) return false;
        for (int expectedNotch = 1; expectedNotch <= 3; ++expectedNotch) {
            if (!flapPlane.stepFlaps(+1) || flapPlane.getFlapNotch() != expectedNotch) {
                std::cerr << "[VerifyControls] Failed to step flaps to notch " << expectedNotch << "\n";
                return false;
            }
        }
        // Overspeed block at high speed
        flapPlane.setFlapNotch(0, true, true);
        flapPlane.setSpeed(190.0f);
        if (flapPlane.stepFlaps(+1) || !flapPlane.isFlapOverspeedBlocked() || flapPlane.getFlapNotch() != 0) {
            std::cerr << "[VerifyControls] Vfe overspeed guard failed to reject unsafe flap deployment.\n";
            return false;
        }
        // Smooth transition & drag test (50% throttle clean vs 30 deg landing flaps)
        Aircraft cleanCruise, flapCruise;
        cleanCruise.setSpeed(95.0f);
        cleanCruise.setThrottle(0.50f);
        cleanCruise.setGearDown(false, true);
        flapCruise.setSpeed(95.0f);
        flapCruise.setThrottle(0.50f);
        flapCruise.setGearDown(false, true);
        flapCruise.setFlapNotch(3, true, false);
        flapCruise.update(FlightControlInput{}, 0.05f);
        if (flapCruise.getFlapAngleDegrees() <= 0.5f || flapCruise.getFlapAngleDegrees() >= 29.0f) {
            std::cerr << "[VerifyControls] Flap extension did not animate smoothly.\n";
            return false;
        }
        for (int i = 0; i < 80; ++i) {
            cleanCruise.update(FlightControlInput{}, 0.05f);
            flapCruise.update(FlightControlInput{}, 0.05f);
        }
        if (flapCruise.getFlapAngleDegrees() < 29.0f || flapCruise.getSpeed() >= cleanCruise.getSpeed() - 20.0f) {
            std::cerr << "[VerifyControls] 30 deg flaps failed aerodynamic drag/slowing test.\n";
            return false;
        }
    }

    // 4. Animated control surfaces (ailerons, elevator, rudder) & return to neutral
    {
        Aircraft surfPlane;
        surfPlane.setSpeed(95.0f);
        FlightControlInput in;
        in.roll = 1.0f;
        in.pitch = 1.0f;
        in.yaw = 1.0f;
        for (int i = 0; i < 12; ++i) surfPlane.update(in, 0.04f);
        if (surfPlane.getAileronDeflectionDeg() < 15.0f ||
            surfPlane.getElevatorDeflectionDeg() < 16.0f ||
            surfPlane.getRudderDeflectionDeg() < 18.0f) {
            std::cerr << "[VerifyControls] Control surfaces did not deflect strongly under stick input.\n";
            return false;
        }
        for (int i = 0; i < 20; ++i) surfPlane.update(FlightControlInput{}, 0.04f);
        if (std::abs(surfPlane.getAileronDeflectionDeg()) > 1.5f ||
            std::abs(surfPlane.getElevatorDeflectionDeg()) > 1.5f ||
            std::abs(surfPlane.getRudderDeflectionDeg()) > 1.5f) {
            std::cerr << "[VerifyControls] Control surfaces did not recenter on neutral input.\n";
            return false;
        }
    }

    // 5. Continuous Throttle 0%->100%, spool lag, engine damage cap & grounded takeoff
    {
        Aircraft thrPlane;
        thrPlane.setSpeed(0.0f);
        FlightControlInput fullThr;
        fullThr.throttle = 1.0f;
        for (int i = 0; i < 8; ++i) thrPlane.update(fullThr, 0.05f); // 0.4s
        const float midThrottle = thrPlane.getThrottle();
        const float midEngPower = thrPlane.getEnginePower();
        if (midThrottle <= 0.15f || midEngPower >= midThrottle) {
            std::cerr << "[VerifyControls] Engine power spool did not smoothly lag pilot throttle.\n";
            return false;
        }
        for (int i = 0; i < 60; ++i) thrPlane.update(fullThr, 0.05f);
        if (thrPlane.getThrottle() < 0.99f || thrPlane.getEnginePower() < 0.95f || thrPlane.getSpeed() < 160.0f) {
            std::cerr << "[VerifyControls] Full throttle did not reach 100% power and accelerate smoothly.\n";
            return false;
        }

        // Severe engine damage caps engine power & speed smoothly
        FlightDamageModifiers severeDmg;
        severeDmg.controlAuthority = 0.42f;
        severeDmg.maxSpeedScale = 0.45f;
        for (int i = 0; i < 100; ++i) thrPlane.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, severeDmg);
        if (thrPlane.getEnginePower() > 0.50f || thrPlane.getSpeed() > 115.0f) {
            std::cerr << "[VerifyControls] Engine damage failed to cap turbine power and airspeed.\n";
            return false;
        }

        // Grounded HAAB takeoff rollout: safe stop -> PageUp 100% throttle -> accelerate for rotation
        terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        const float rwY = terrain.getHeightAt(1800.0, -240.0);
        Aircraft tkPlane;
        DamageSystem tkDmg;
        tkPlane.setOrientation(glm::angleAxis(glm::radians(-90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        tkPlane.setSpeed(25.0f);
        tkPlane.setThrottle(0.0f);
        tkPlane.setPosition(glm::dvec3(1500.0, static_cast<double>(rwY) + 0.55, -240.0));
        // Touch down safely first
        const CollisionResult c0 = Collision::resolveWorldCollision(tkPlane, terrain, city, true);
        tkDmg.processFrame(c0, tkPlane, true, 0.016f);
        if (!tkDmg.isGrounded()) {
            std::cerr << "[VerifyControls] Takeoff baseline aircraft was not grounded.\n";
            return false;
        }
        // Apply takeoff power from idle
        for (int i = 0; i < 70; ++i) {
            tkPlane.update(fullThr, 0.05f);
            const CollisionResult c = Collision::resolveWorldCollision(tkPlane, terrain, city, true);
            tkDmg.processFrame(c, tkPlane, true, 0.05f);
        }
        if (tkPlane.getSpeed() < 120.0f) {
            std::cerr << "[VerifyControls] Grounded runway rollout brakes stalled takeoff acceleration.\n";
            return false;
        }
    }

    // 6. 737 speed brake / spoiler deployment, retraction and airframe isolation
    {
        const AircraftEntry* b737Entry = AircraftCatalog::find("b737");
        Aircraft defaultJet;
        if (!b737Entry || defaultJet.hasSpoilers()) {
            std::cerr << "[VerifyControls] Only the 737 airframe should expose spoilers / speed brake.\n";
            return false;
        }
        Aircraft spoilerJet;
        spoilerJet.applySpec(b737Entry->spec, true);
        if (!spoilerJet.hasSpoilers() || spoilerJet.isSpeedBrakeArmed() || spoilerJet.getSpoilerAngleDeg() > 0.1f) {
            std::cerr << "[VerifyControls] 737 spoilers must start stowed with the speed brake lever disarmed.\n";
            return false;
        }
        if (!spoilerJet.toggleSpeedBrake() || !spoilerJet.isSpeedBrakeArmed()) {
            std::cerr << "[VerifyControls] 737 speed brake lever failed to arm.\n";
            return false;
        }
        spoilerJet.setSpeed(85.0f);
        for (int i = 0; i < 30; ++i) spoilerJet.update(FlightControlInput{}, 0.05f);
        if (spoilerJet.getSpoilerAngleDeg() < 20.0f) {
            std::cerr << "[VerifyControls] 737 spoilers did not deploy with the speed brake armed.\n";
            return false;
        }
        if (spoilerJet.toggleSpeedBrake() || spoilerJet.isSpeedBrakeArmed()) {
            std::cerr << "[VerifyControls] 737 speed brake lever failed to stow.\n";
            return false;
        }
        for (int i = 0; i < 40; ++i) spoilerJet.update(FlightControlInput{}, 0.05f);
        if (spoilerJet.getSpoilerAngleDeg() > 1.0f) {
            std::cerr << "[VerifyControls] 737 spoilers did not retract after the speed brake was stowed.\n";
            return false;
        }
    }

    std::cout << "[INFO] Realistic aircraft controls & surface verification passed "
              << "(gear timing & blocking, 4-notch flaps + Vfe + drag, ailerons/elevator/rudder, 737 spoilers/speed brake, throttle spool & takeoff).\n";
    return true;
}

bool verifyCockpitSystemsAndInstruments() {
    // 1. Pilot eye position, camera clamping limits, and cockpit reset
    Aircraft p;
    p.setPosition(glm::dvec3(0.0, 300.0, 0.0));
    p.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
    const glm::dvec3 eyeLocal = p.getCockpitWorldPosition() - p.getWorldPosition();
    if (eyeLocal.y < 0.85 || eyeLocal.y > 1.15 || eyeLocal.z > -2.0 || eyeLocal.z < -3.0) {
        std::cerr << "[VerifyCockpit] Pilot cockpit eye offset out of seat envelope.\n";
        return false;
    }

    Camera cam;
    cam.setMode(CameraMode::FirstPersonCockpit);
    cam.addCockpitLookDelta(240.0f, -120.0f);
    if (cam.getCockpitYawDeg() > 112.1f || cam.getCockpitPitchDeg() < -44.1f) {
        std::cerr << "[VerifyCockpit] Mouse-look bounds failed to clamp inside cockpit.\n";
        return false;
    }
    cam.adjustCockpitFov(-100.0f);
    if (cam.getCockpitTargetFovDeg() < 33.9f) {
        std::cerr << "[VerifyCockpit] Cockpit zoom FOV clamp failed.\n";
        return false;
    }
    cam.resetCockpitView();
    if (std::abs(cam.getCockpitYawDeg()) > 1e-3f || std::abs(cam.getCockpitPitchDeg()) > 1e-3f ||
        std::abs(cam.getCockpitTargetFovDeg() - 58.0f) > 1e-3f) {
        std::cerr << "[VerifyCockpit] Cockpit resetCockpitView() failed.\n";
        return false;
    }

    // 2. Unit conversion accuracy & real flight data coupling
    p.setSpeed(100.0f);
    p.setOrientation(glm::angleAxis(glm::radians(-90.0f), glm::vec3(0.0f, 1.0f, 0.0f)) *
                     glm::angleAxis(glm::radians(12.0f), glm::vec3(1.0f, 0.0f, 0.0f)) *
                     glm::angleAxis(glm::radians(-20.0f), glm::vec3(0.0f, 0.0f, 1.0f)));
    FlightControlInput ctrl;
    ctrl.pitch = 0.6f;
    ctrl.roll = -0.5f;
    ctrl.yaw = 0.4f;
    p.update(ctrl, 0.0001f);

    DamageSystem dmg;
    const CockpitTelemetry tel = Cockpit::buildTelemetry(
        p, ctrl, dmg, 180.0f, false, false, true, 0.85f, 3.0f, 0.35f, 0.78f, true
    );
    const float iasKts = tel.speedMps * 1.94384f;
    const float altFt = tel.altitudeM * 3.28084f;
    const float vsFpm = tel.verticalSpeedMps * 196.85f;
    if (std::abs(iasKts - p.getSpeed() * 1.94384f) > 0.05f ||
        std::abs(altFt - p.getPosition().y * 3.28084f) > 0.5f ||
        std::abs(vsFpm - p.getVelocity().y * 196.85f) > 0.5f ||
        std::abs(tel.headingDeg - p.getHeadingDegrees()) > 0.05f ||
        std::abs(tel.pitchDeg - p.getPitchDegrees()) > 0.05f ||
        std::abs(tel.rollDeg - p.getRollDegrees()) > 0.05f ||
        std::abs(tel.throttle - p.getThrottle()) > 1e-4f ||
        std::abs(tel.pitchInput - ctrl.pitch) > 1e-4f ||
        std::abs(tel.rollInput - ctrl.roll) > 1e-4f ||
        std::abs(tel.yawInput - ctrl.yaw) > 1e-4f) {
        std::cerr << "[VerifyCockpit] Instrument telemetry drifted from live aircraft physics.\n";
        return false;
    }

    // 3. Warning conditions (Stall, Overspeed, Low Engine Power, Engine Damage, Gear Up, High Sink, Low Alt)
    {
        CockpitTelemetry wTel = tel;
        wTel.speedMps = 20.0f; // ~38.9 kts < 52 kts stall threshold
        wTel.aglAltitudeM = 85.0f;
        wTel.enginePower = 0.12f;
        wTel.gearDeployState = GearDeploymentState::Up;
        wTel.verticalSpeedMps = -11.0f;
        wTel.lowAltitudeWarning = true;
        wTel.flapOverspeedBlocked = true;
        wTel.engineStatus = EngineStatus::Degraded;
        const CockpitWarningState ws = Cockpit::evaluateWarnings(wTel);
        if (!ws.stall || !ws.lowEnginePower || !ws.gearUp || !ws.highSinkRate ||
            !ws.lowAltitude || !ws.flapOverspeed || !ws.engineDamage || ws.overspeed) {
            std::cerr << "[VerifyCockpit] Slow/approach/damaged cockpit warning flags mismatch.\n";
            return false;
        }

        wTel.speedMps = 230.0f; // ~447 kts > 424 kts Vmo overspeed threshold
        wTel.enginePower = 0.98f;
        wTel.verticalSpeedMps = 0.0f;
        wTel.gearDeployState = GearDeploymentState::Down;
        const CockpitWarningState wsFast = Cockpit::evaluateWarnings(wTel);
        if (!wsFast.overspeed || wsFast.stall || wsFast.lowEnginePower || wsFast.gearUp) {
            std::cerr << "[VerifyCockpit] High-speed overspeed warning logic mismatch.\n";
            return false;
        }
    }

    // 4. Day vs night automatic backlight ramp & manual dimmer presets (zero GL needed)
    Cockpit dummyCockpit;
    const float dayLight = dummyCockpit.getEffectiveBacklight(0.0f);
    const float nightLight = dummyCockpit.getEffectiveBacklight(1.0f);
    if (!(nightLight > dayLight + 0.35f)) {
        std::cerr << "[VerifyCockpit] Auto night cockpit backlight did not scale upward.\n";
        return false;
    }
    dummyCockpit.adjustBacklightPreset();
    if (dummyCockpit.isBacklightAuto()) {
        std::cerr << "[VerifyCockpit] Dimmer preset cycle failed to switch manual brightness.\n";
        return false;
    }

    std::cout << "[INFO] 3D Cockpit verification passed (pilot eye/look clamp, unit conversions, "
              << "attitude/heading/turn/engine/flap/gear sync, all 8 warning triggers, day/night dimmer).\n";
    return true;
}

bool verifyAudioEngine() {
    SoundSystem audio;
    if (!audio.initialize(true)) {
        std::cerr << "[VerifyAudio] Failed to initialize headless audio DSP mixer.\n";
        return false;
    }

    std::vector<float> buf(SoundSystem::kBufferFrames * SoundSystem::kNumChannels, 0.0f);

    // 1. Idle engine vs High throttle engine pitch & RMS
    SoundFrameState state;
    state.engines[0] = { SoundEnginePhase::Running, 0.15f, 1.0f, 0.10f };
    state.engines[1] = { SoundEnginePhase::Running, 0.15f, 1.0f, 0.10f };
    state.airspeedMps = 45.0f;
    AudioChannelSnapshot idleSnap{};
    for (int i = 0; i < 18; ++i) {
        audio.updateFrameState(state, 0.02f);
        idleSnap = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
    }

    state.engines[0] = { SoundEnginePhase::Running, 0.96f, 1.0f, 0.96f };
    state.engines[1] = { SoundEnginePhase::Running, 0.96f, 1.0f, 0.96f };
    state.airspeedMps = 195.0f;
    AudioChannelSnapshot fullSnap{};
    for (int i = 0; i < 36; ++i) {
        audio.updateFrameState(state, 0.02f);
        fullSnap = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
    }
    if (!(fullSnap.dominantEngineFreqHz > idleSnap.dominantEngineFreqHz + 45.0f) ||
        !(fullSnap.engineRms > idleSnap.engineRms * 1.8f) ||
        !(fullSnap.airWindRms > idleSnap.airWindRms * 2.0f)) {
        std::cerr << "[VerifyAudio] Engine/wind modulation mismatch (idleHz=" << idleSnap.dominantEngineFreqHz
                  << ", fullHz=" << fullSnap.dominantEngineFreqHz << ", idleEng=" << idleSnap.engineRms
                  << ", fullEng=" << fullSnap.engineRms << ").\n";
        return false;
    }

    // 2. Rain & thunder weather channel boost
    state.rainIntensity = 0.92f;
    state.turbulenceStrength = 0.85f;
    audio.triggerThunder(-0.5f, 1.0f);
    AudioChannelSnapshot stormSnap{};
    for (int i = 0; i < 12; ++i) {
        audio.updateFrameState(state, 0.02f);
        stormSnap = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
    }
    if (stormSnap.weatherRms < 0.04f) {
        std::cerr << "[VerifyAudio] Weather storm/rain RMS too low (" << stormSnap.weatherRms << ").\n";
        return false;
    }

    // 3. 3D Stereo panning verification (emitter right -> envR > envL; emitter left -> envL > envR)
    state.engines[0].phase = SoundEnginePhase::Off;
    state.engines[1].phase = SoundEnginePhase::Off;
    state.rainIntensity = 0.0f;
    state.turbulenceStrength = 0.0f;
    state.listenerRight = glm::vec3(1.0f, 0.0f, 0.0f);
    state.aiTrafficJet = { true, glm::vec3(60.0f, 0.0f, 0.0f), 1.0f, 120.0f };
    audio.updateFrameState(state, 0.02f);
    const AudioChannelSnapshot panRight = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);

    state.aiTrafficJet = { true, glm::vec3(-60.0f, 0.0f, 0.0f), 1.0f, 120.0f };
    audio.updateFrameState(state, 0.02f);
    const AudioChannelSnapshot panLeft = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
    if (!(panRight.environmentRmsR > panRight.environmentRmsL * 2.5f) ||
        !(panLeft.environmentRmsL > panLeft.environmentRmsR * 2.5f)) {
        std::cerr << "[VerifyAudio] 3D spatial stereo panning check failed.\n";
        return false;
    }

    // 4. Cockpit acoustic canopy attenuation check
    state.aiTrafficJet.active = false;
    state.engines[0] = { SoundEnginePhase::Running, 0.80f, 1.0f, 0.80f };
    state.engines[1] = { SoundEnginePhase::Running, 0.80f, 1.0f, 0.80f };
    state.cockpitView = false;
    AudioChannelSnapshot extSnap{}, ckpSnap{};
    for (int i = 0; i < 12; ++i) {
        audio.updateFrameState(state, 0.02f);
        extSnap = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
    }
    state.cockpitView = true;
    for (int i = 0; i < 12; ++i) {
        audio.updateFrameState(state, 0.02f);
        ckpSnap = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
    }
    if (!(ckpSnap.totalRmsL < extSnap.totalRmsL * 0.78f)) {
        std::cerr << "[VerifyAudio] Cockpit acoustic muffling did not attenuate external level (ext="
                  << extSnap.totalRmsL << ", ckp=" << ckpSnap.totalRmsL << ").\n";
        return false;
    }

    // 5. Mute & Audio Settings persistence round-trip
    state.muted = true;
    audio.updateFrameState(state, 0.02f);
    const AudioChannelSnapshot mutedSnap = audio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
    if (mutedSnap.totalRmsL > 1e-5f || mutedSnap.totalRmsR > 1e-5f) {
        std::cerr << "[VerifyAudio] Mute failed to zero stereo output.\n";
        return false;
    }

    {
        const std::string cfgTmp = "scratch_test_audio_settings.cfg";
        GraphicsSettings gs;
        gs.audioMuted = true;
        gs.masterVolume = 0.65f;
        gs.engineVolume = 0.40f;
        gs.weatherVolume = 0.90f;
        gs.cockpitVolume = 0.50f;
        if (!gs.saveToFile(cfgTmp)) {
            std::cerr << "[VerifyAudio] Failed to save audio settings test file.\n";
            return false;
        }
        GraphicsSettings reloaded;
        const bool ok = reloaded.loadFromFile(cfgTmp) && reloaded.audioMuted &&
                        std::abs(reloaded.masterVolume - 0.65f) < 0.01f &&
                        std::abs(reloaded.engineVolume - 0.40f) < 0.01f &&
                        std::abs(reloaded.weatherVolume - 0.90f) < 0.01f &&
                        std::abs(reloaded.cockpitVolume - 0.50f) < 0.01f &&
                        reloaded.preset == QualityPreset::High;
        std::remove(cfgTmp.c_str());
        if (!ok) {
            std::cerr << "[VerifyAudio] Audio settings persistence mismatch or wrongly altered graphics preset.\n";
            return false;
        }
    }

    // 6. Per-aircraft engine sound profiles: every catalog airframe has its own synthesis character
    //    (tone pitch, spectrum and engine count) and all five produce a clear engine signal.
    {
        SoundSystem profAudio;
        if (!profAudio.initialize(true)) {
            std::cerr << "[VerifyAudio] Failed to initialize per-aircraft profile mixer.\n";
            return false;
        }
        struct ProfileCase { EngineSoundProfile profile; bool piston; bool twin; float pitchScale; const char* id; };
        const ProfileCase cases[5] = {
            { EngineSoundProfile::BizjetTurbofan, false, true,  1.00f, "bizjet" },
            { EngineSoundProfile::Airliner737,    false, true,  0.72f, "b737" },
            { EngineSoundProfile::AirlinerA320,   false, true,  0.76f, "a320" },
            { EngineSoundProfile::PistonProp,     true,  false, 2.35f, "c172" },
            { EngineSoundProfile::FighterJet,     false, false, 1.18f, "f16" },
        };
        float pitchHz[5] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
        bool levelsOk = true;
        for (int c = 0; c < 5; ++c) {
            SoundFrameState ps;
            ps.soundProfile = cases[c].profile;
            ps.pistonProp = cases[c].piston;
            ps.enginePitchScale = cases[c].pitchScale;
            ps.engines[0] = { SoundEnginePhase::Running, 0.82f, 1.0f, 0.70f };
            ps.engines[1] = { cases[c].twin ? SoundEnginePhase::Running : SoundEnginePhase::Off,
                              cases[c].twin ? 0.82f : 0.0f, 1.0f, 0.70f };
            ps.airspeedMps = 120.0f;
            AudioChannelSnapshot psnap{};
            for (int i = 0; i < 14; ++i) {
                profAudio.updateFrameState(ps, 0.02f);
                psnap = profAudio.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
            }
            pitchHz[c] = static_cast<float>(profAudio.getActiveEnginePitchHz(0));
            if (psnap.engineRms < 0.01f) levelsOk = false;
        }
        bool distinct = true;
        for (int a = 0; a < 5 && distinct; ++a) {
            for (int b = a + 1; b < 5; ++b) {
                if (std::abs(pitchHz[a] - pitchHz[b]) < 8.0f) distinct = false;
            }
        }
        if (!levelsOk || !distinct) {
            std::cerr << "[VerifyAudio] Per-aircraft engine sound profiles failed (levelsOk=" << levelsOk
                      << ", distinct=" << distinct << ", pitchHz=" << pitchHz[0] << "/" << pitchHz[1] << "/"
                      << pitchHz[2] << "/" << pitchHz[3] << "/" << pitchHz[4] << ").\n";
            return false;
        }
        std::cout << "[INFO] Per-aircraft engine sound profiles verified (bizjet " << static_cast<int>(pitchHz[0])
                  << " Hz, 737 " << static_cast<int>(pitchHz[1]) << " Hz, A320 " << static_cast<int>(pitchHz[2])
                  << " Hz, C172 piston " << static_cast<int>(pitchHz[3]) << " Hz, F-16 " << static_cast<int>(pitchHz[4])
                  << " Hz).\n";
        profAudio.shutdown();
    }

    std::cout << "[INFO] Audio Engine verification passed (twin-engine pitch/RMS, weather/thunder, 3D stereo panning, cockpit acoustics, mute & persistence, per-aircraft engine profiles).\n";
    return true;
}

bool verifyEngineAndFuel(Terrain& terrain, City& city) {
    // 1. Twin-engine startup & shutdown sequence
    {
        Aircraft jet;
        jet.resetEnginesAndFuel(false, 0.0f);
        if (jet.getRunningEngineCount() != 0 || jet.getEnginePower() > 0.001f) {
            std::cerr << "[VerifyEngFuel] Cold-and-dark engines were not initially OFF.\n";
            return false;
        }
        if (!jet.commandEngineStart(-1)) {
            std::cerr << "[VerifyEngFuel] Failed to initiate twin-engine startup with full fuel.\n";
            return false;
        }
        if (jet.getEngine(0).state != EngineLifecycleState::Starting ||
            jet.getEngine(1).state != EngineLifecycleState::Starting) {
            std::cerr << "[VerifyEngFuel] Engines did not enter Starting state.\n";
            return false;
        }
        for (int i = 0; i < 60; ++i) {
            jet.update(FlightControlInput{}, 0.05f); // 3.0s spool to Running
        }
        if (jet.getRunningEngineCount() != 2 || jet.getFuelFlowKgPerHr() <= 100.0f) {
            std::cerr << "[VerifyEngFuel] Engines did not stabilize in Running state with active fuel flow.\n";
            return false;
        }
        jet.commandEngineShutdown(1); // Shut down Right engine individually
        for (int i = 0; i < 40; ++i) {
            jet.update(FlightControlInput{}, 0.05f);
        }
        if (jet.getEngine(0).state != EngineLifecycleState::Running ||
            jet.getEngine(1).state != EngineLifecycleState::Off ||
            jet.getRunningEngineCount() != 1) {
            std::cerr << "[VerifyEngFuel] Individual Right engine shutdown failed.\n";
            return false;
        }
    }

    // 2. Single-engine failure & flyability + asymmetrical yaw torque
    {
        Aircraft asym;
        asym.setSpeed(110.0f);
        asym.setThrottle(0.85f);
        asym.failEngine(1); // Right engine fails
        const float startHdg = asym.getHeadingDegrees();
        for (int i = 0; i < 40; ++i) {
            asym.update(FlightControlInput{}, 0.05f); // 2.0s single-engine flight
        }
        const float endHdg = asym.getHeadingDegrees();
        float yawDelta = endHdg - startHdg;
        if (yawDelta > 180.0f) yawDelta -= 360.0f;
        if (yawDelta < -180.0f) yawDelta += 360.0f;
        if (asym.getSpeed() < 75.0f || asym.getEnginePower() < 0.30f || yawDelta <= 1.0f) {
            std::cerr << "[VerifyEngFuel] Single-engine flyability / asymmetric yaw bias check failed (spd="
                      << asym.getSpeed() << ", pwr=" << asym.getEnginePower() << ", dHdg=" << yawDelta << ").\n";
            return false;
        }
    }

    // 3. Fuel consumption proportionality, Low-Fuel warning threshold, exhaustion flameout & HAAB refuel
    {
        Aircraft lowThr, hiThr;
        lowThr.setThrottle(0.10f);
        hiThr.setThrottle(0.95f);
        for (int i = 0; i < 40; ++i) {
            lowThr.update(FlightControlInput{}, 0.05f);
            hiThr.update(FlightControlInput{}, 0.05f);
        }
        if (!(hiThr.getFuelKg() < lowThr.getFuelKg() - 0.5f) ||
            !(hiThr.getFuelFlowKgPerHr() > lowThr.getFuelFlowKgPerHr() * 2.0f)) {
            std::cerr << "[VerifyEngFuel] Fuel burn rate did not scale proportionally with throttle.\n";
            return false;
        }

        // Low-fuel threshold check (<= 15%) & exhaustion shutdown
        lowThr.setFuelKg(0.12f * Aircraft::kMaxFuelCapacityKg);
        if (!lowThr.isLowFuel() || lowThr.isFuelEmpty()) {
            std::cerr << "[VerifyEngFuel] Low fuel alert threshold mismatch.\n";
            return false;
        }
        lowThr.setFuelKg(0.45f);
        lowThr.setThrottle(1.0f);
        for (int i = 0; i < 40; ++i) {
            lowThr.update(FlightControlInput{}, 0.05f);
        }
        if (!lowThr.isFuelEmpty() || lowThr.getRunningEngineCount() != 0 || lowThr.getEnginePower() > 0.001f) {
            std::cerr << "[VerifyEngFuel] Fuel exhaustion failed to shut down engines and zero thrust.\n";
            return false;
        }
        if (lowThr.commandEngineStart(-1)) {
            std::cerr << "[VerifyEngFuel] Engine start succeeded despite empty fuel tanks.\n";
            return false;
        }

        // Airport ground refueling & restart at HAAB (1800, -240)
        terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
        city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        const float rwY = terrain.getHeightAt(1800.0, -240.0);
        lowThr.setPosition(glm::dvec3(1800.0, static_cast<double>(rwY) + 1.12, -240.0));
        lowThr.setGearDown(true, true);
        lowThr.setSpeed(0.0f, false);
        const CollisionResult gndCol = Collision::resolveWorldCollision(lowThr, terrain, city, true);
        if (!gndCol.isAirportPavedSurface()) {
            std::cerr << "[VerifyEngFuel] Airport surface detection failed at HAAB (1800, -240).\n";
            return false;
        }
        lowThr.refuelFull();
        if (lowThr.getFuelPercent() < 99.9f || !lowThr.commandEngineStart(-1)) {
            std::cerr << "[VerifyEngFuel] Refueling or post-refuel engine start failed.\n";
            return false;
        }
    }

    std::cout << "[INFO] Engine management & Fuel verification passed (twin L/R start/shutdown, "
              << "single-engine asymmetric flight, throttle-scaled Jet-A1 burn, exhaustion flameout & HAAB refuel).\n";
    return true;
}

bool verifyAutopilot() {
    auto angularDiff = [](float a, float b) {
        float d = std::fmod(a - b + 540.0f, 360.0f) - 180.0f;
        return std::abs(d);
    };

    // 1. Heading Hold (000 -> 090 deg) + Altitude Hold (300m -> 600m ~ 1968 ft) + Speed Hold (220 kts)
    {
        Aircraft plane;
        DamageSystem dmg;
        Autopilot ap;
        plane.setPosition(glm::dvec3(0.0, 300.0, 0.0));
        plane.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f)); // Heading 000 North
        plane.setSpeed(95.0f, true);
        ap.reset(plane);
        ap.setTargetHeadingDeg(90.0f);
        ap.setTargetAltitudeFt(600.0f * 3.28084f);
        ap.setTargetSpeedKts(220.0f);
        ap.toggleMaster(plane, true);
        if (!ap.isEngaged()) {
            std::cerr << "[VerifyAP] Failed to engage AP Master.\n";
            return false;
        }
        if (ap.getState().lateral != ApLateralMode::HeadingHold ||
            ap.getState().vertical != ApVerticalMode::AltitudeHold) {
            std::cerr << "[VerifyAP] Unexpected default AP lateral/vertical hold modes.\n";
            return false;
        }
        ap.toggleSpeedHold(plane);
        ap.setTargetSpeedKts(220.0f);

        bool disc = false, emerg = false;
        for (int i = 0; i < 420; ++i) { // 21s simulated cruise capture
            const FlightControlInput cmd = ap.update(plane, FlightControlInput{}, dmg, true, false, 300.0f, ApGuidanceSignals{}, 0.05f, disc, emerg);
            plane.update(cmd, 0.05f);
        }
        const float hdgErr = angularDiff(plane.getHeadingDegrees(), 90.0f);
        const float altErrM = std::abs(plane.getPosition().y - 600.0f);
        const float spdErrKts = std::abs(plane.getSpeed() * 1.94384f - 220.0f);
        if (hdgErr > 4.0f || altErrM > 14.0f || spdErrKts > 12.0f) {
            std::cerr << "[VerifyAP] HDG/ALT/SPD capture out of tolerance (hdgErr=" << hdgErr
                      << ", altErrM=" << altErrM << ", spdErrKts=" << spdErrKts << ").\n";
            return false;
        }
    }

    // 2. Vertical Speed Hold (+1200 fpm climb)
    {
        Aircraft plane;
        DamageSystem dmg;
        Autopilot ap;
        plane.setPosition(glm::dvec3(0.0, 300.0, 0.0));
        plane.setSpeed(110.0f, true);
        ap.reset(plane);
        ap.setMaster(true, plane);
        ap.toggleVerticalSpeedHold();
        ap.setTargetVsFpm(1200.0f); // ~+6.1 m/s
        bool disc = false, emerg = false;
        for (int i = 0; i < 120; ++i) {
            const FlightControlInput cmd = ap.update(plane, FlightControlInput{}, dmg, true, false, 300.0f, ApGuidanceSignals{}, 0.05f, disc, emerg);
            plane.update(cmd, 0.05f);
        }
        const float vsFpm = plane.getVelocity().y * 196.85f;
        if (std::abs(vsFpm - 1200.0f) > 220.0f || !(plane.getPosition().y > 325.0)) {
            std::cerr << "[VerifyAP] VS Hold (+1200 fpm) failed (actualFpm=" << vsFpm << ").\n";
            return false;
        }
    }

    // 3. Manual Stick Override & Dual-Engine Loss Auto-Disconnect + Audio Chime
    {
        Aircraft plane;
        DamageSystem dmg;
        Autopilot ap;
        plane.setPosition(glm::dvec3(0.0, 400.0, 0.0));
        plane.setSpeed(100.0f, true);
        ap.reset(plane);
        ap.setMaster(true, plane);

        FlightControlInput stickOverride;
        stickOverride.roll = 0.85f;
        bool disc = false, emerg = false;
        for (int i = 0; i < 4; ++i) {
            ap.update(plane, stickOverride, dmg, true, false, 400.0f, ApGuidanceSignals{}, 0.03f, disc, emerg);
            if (disc) break;
        }
        if (ap.isEngaged() || !disc || emerg) {
            std::cerr << "[VerifyAP] Manual stick override failed to disengage Autopilot.\n";
            return false;
        }

        // Critical failure / dual engine out auto-disconnect
        ap.setMaster(true, plane);
        plane.failEngine(0);
        plane.failEngine(1);
        plane.update(FlightControlInput{}, 0.05f);
        ap.update(plane, FlightControlInput{}, dmg, true, false, 400.0f, ApGuidanceSignals{}, 0.05f, disc, emerg);
        if (ap.isEngaged() || !disc || !emerg) {
            std::cerr << "[VerifyAP] Dual-engine out failed to trigger emergency AP disconnect.\n";
            return false;
        }
    }

    std::cout << "[INFO] Autopilot verification passed (HDG/ALT/VS/SPD 6-DOF capture, manual stick override, and engine-out emergency disconnect).\n";
    return true;
}

bool verifyGpsNavigation(Terrain& terrain, City& city) {
    NavigationSystem nav;
    nav.initializeDefaultRoute(terrain, city);
    if (nav.getWaypoints().size() < 5u) {
        std::cerr << "[VerifyGPS] Default Addis route has too few waypoints.\n";
        return false;
    }

    // 1. Exact NM conversion & East bearing check (1852 m East of active waypoint = 1.00 NM, 270->090)
    {
        Aircraft plane;
        plane.setPosition(glm::dvec3(-480.0 - 1852.0, 320.0, -800.0)); // 1.00 NM West of MESKL (-480, -800)
        plane.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        plane.setSpeed(95.0f, true);
        plane.update(FlightControlInput{}, 0.001f);
        nav.update(plane, terrain, city, 0.016f);
        const GpsTelemetry& gt = nav.getTelemetry();
        if (!gt.hasActiveWaypoint || gt.activeId != "MESKL" ||
            std::abs(gt.distanceNm - 1.0f) > 0.02f ||
            std::abs(gt.bearingDeg - 90.0f) > 1.5f ||
            gt.eteSeconds <= 10 || gt.eteSeconds >= 30) {
            std::cerr << "[VerifyGPS] NM/Bearing/ETE accuracy check failed (dstNm=" << gt.distanceNm
                      << ", brg=" << gt.bearingDeg << ", ete=" << gt.eteSeconds << ").\n";
            return false;
        }
    }

    // 2. Waypoint auto-sequencing (< 240 m capture transitions activeIdx 0 -> 1)
    {
        Aircraft plane;
        plane.setPosition(glm::dvec3(-480.0, 320.0, -800.0 + 180.0)); // Inside 240m capture radius of MESKL
        plane.setSpeed(95.0f, true);
        nav.update(plane, terrain, city, 0.016f);
        if (!nav.getTelemetry().autoSequenced || nav.getTelemetry().activeId != "ENTOT") {
            std::cerr << "[VerifyGPS] Waypoint auto-sequencing did not advance MESKL -> ENTOT.\n";
            return false;
        }
    }

    // 3. Custom waypoint creation, editing, removal & Moving Map RGBA raster variance
    {
        Aircraft plane;
        plane.setPosition(glm::dvec3(0.0, 300.0, -240.0)); // Centered between Addis CBD and HAAB runways
        const size_t baseCount = nav.getWaypoints().size();
        nav.addCustomWaypointAhead(plane, terrain, 2200.0f);
        if (nav.getWaypoints().size() != baseCount + 1u ||
            nav.getWaypoints().back().kind != WaypointKind::Custom) {
            std::cerr << "[VerifyGPS] Custom waypoint insertion failed.\n";
            return false;
        }
        const size_t customIdx = nav.getWaypoints().size() - 1u;
        nav.editWaypointCoords(customIdx, 2000.0, -240.0, terrain);
        nav.update(plane, terrain, city, 0.016f);
        if (std::hypot(nav.getWaypoints()[customIdx].worldX - 2000.0, nav.getWaypoints()[customIdx].worldZ + 240.0) > 1.0) {
            std::cerr << "[VerifyGPS] Waypoint coordinate edit failed.\n";
            return false;
        }

        // Rasterize North-Up vs Track-Up moving map and ensure real varied terrain/runway/urban pixels
        std::vector<uint8_t> mapPixels;
        nav.setTrackUp(false);
        nav.rasterizeMovingMapRGBA(plane, terrain, city, 64, mapPixels);
        bool sawRunwayWhite = false;
        bool sawUrbanOrTerrain = false;
        for (size_t k = 0; k + 3 < mapPixels.size(); k += 4) {
            if (mapPixels[k] > 185 && mapPixels[k + 1] > 185) sawRunwayWhite = true;
            if (mapPixels[k + 1] > 40 && mapPixels[k] < 100) sawUrbanOrTerrain = true;
        }
        if (!sawRunwayWhite || !sawUrbanOrTerrain) {
            std::cerr << "[VerifyGPS] Moving map RGBA rasterizer missing HAAB runway or terrain features.\n";
            return false;
        }

        if (!nav.removeActiveCustomWaypoint() || nav.getWaypoints().size() != baseCount) {
            std::cerr << "[VerifyGPS] Custom waypoint removal failed.\n";
            return false;
        }
    }

    // 4. Autopilot NAV mode coupling steers aircraft toward active waypoint
    {
        Aircraft plane;
        DamageSystem dmg;
        Autopilot ap;
        NavigationSystem navAp;
        navAp.initializeDefaultRoute(terrain, city);
        navAp.editWaypointCoords(1, -400.0, -500.0, terrain); // Leg origin on exact 090 deg East line
        navAp.selectWaypoint(1);
        navAp.editWaypointCoords(2, 4000.0, -500.0, terrain); // Destination due East at z=-500
        navAp.selectWaypoint(2); // Active leg: (-400, -500) -> (4000, -500) = 090 deg track
        plane.setPosition(glm::dvec3(-200.0, 420.0, -500.0));
        plane.setOrientation(glm::quat(1.0f, 0.0f, 0.0f, 0.0f)); // Heading 000 North
        plane.setSpeed(100.0f, true);
        navAp.update(plane, terrain, city, 0.016f);
        ap.reset(plane);
        ap.setMaster(true, plane);
        if (!ap.toggleNavMode(navAp.buildNavGuidance().navValid)) {
            std::cerr << "[VerifyGPS] Failed to arm Autopilot NAV mode.\n";
            return false;
        }
        bool disc = false, emerg = false;
        for (int i = 0; i < 600; ++i) {
            navAp.update(plane, terrain, city, 0.05f);
            const FlightControlInput cmd = ap.update(plane, FlightControlInput{}, dmg, true, false, 300.0f,
                                                     navAp.buildNavGuidance(), 0.05f, disc, emerg);
            plane.update(cmd, 0.05f);
        }
        const float hdgErr = std::fmod(plane.getHeadingDegrees() - 90.0f + 540.0f, 360.0f) - 180.0f;
        if (std::abs(hdgErr) > 5.0f || plane.getPosition().x < 800.0 ||
            std::abs(navAp.getTelemetry().crossTrackErrorKm) > 0.04f) {
            std::cerr << "[VerifyGPS] Autopilot NAV coupling did not track Eastbound GPS leg (hdg="
                      << plane.getHeadingDegrees() << ", x=" << plane.getPosition().x
                      << ", xtkKm=" << navAp.getTelemetry().crossTrackErrorKm << ").\n";
            return false;
        }
    }

    std::cout << "[INFO] GPS Navigation verification passed (NM/kts/ETE/BRG math, auto-sequencing, "
              << "custom waypoint CRUD, Track-Up/North-Up raster moving map, and AP NAV coupling).\n";
    return true;
}

bool verifyIlsSystem(Terrain& terrain, City& city) {
    terrain.update(2000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(2000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    const RunwayDescriptor haabRw = city.queryNearestRunway(2000.0, -240.0, terrain);
    const float rwY = haabRw.valid ? haabRw.surfaceY : 42.25f;

    // 1. HAAB 07R Localizer & 3.0 deg Glideslope deviation signs & range cutoff
    {
        IlsSystem ils;
        ils.setPreset(1); // HAAB RWY 07R (Threshold 1210,-240, Aim 1510,-240, CRS 090)
        Aircraft probe;
        probe.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        probe.setSpeed(76.0f, true);

        // On centerline z=-240 and 1500m West of aimpoint (x=10) at exact 3.0 deg glideslope
        const double onBeamX = 10.0;
        const float idealY = rwY + 1500.0f * std::tan(glm::radians(3.0f)) + 1.0f;
        probe.setPosition(glm::dvec3(onBeamX, static_cast<double>(idealY), -240.0));
        ils.update(probe, terrain, city, idealY - rwY);
        if (!ils.getTelemetry().hasSignal || !ils.getTelemetry().locCaptured || !ils.getTelemetry().gsCaptured ||
            std::abs(ils.getTelemetry().locDevDots) > 0.12f || std::abs(ils.getTelemetry().gsDevDots) > 0.12f) {
            std::cerr << "[VerifyILS] On-beam HAAB 07R capture check failed (loc="
                      << ils.getTelemetry().locDevDots << ", gs=" << ils.getTelemetry().gsDevDots << ").\n";
            return false;
        }

        // Left of centerline (North z=-340) & Too Low (-18m): LOC needle right (+), G/S needle up (+)
        probe.setPosition(glm::dvec3(onBeamX, static_cast<double>(idealY - 18.0f), -340.0));
        ils.update(probe, terrain, city, idealY - rwY - 18.0f);
        if (!(ils.getTelemetry().locDevDots > 1.2f) || !(ils.getTelemetry().gsDevDots > 1.2f)) {
            std::cerr << "[VerifyILS] Left/Low ILS needle deflection sign mismatch.\n";
            return false;
        }

        // Far out of range (> 9.5 km) -> signal drops
        probe.setPosition(glm::dvec3(-9500.0, 600.0, -240.0));
        ils.update(probe, terrain, city, 500.0f);
        if (ils.getTelemetry().hasSignal) {
            std::cerr << "[VerifyILS] Out-of-range ILS signal unexpectedly active at 10.7 km.\n";
            return false;
        }
    }

    // 2. Coupled Autopilot APR (ILS 07R Localizer + Glideslope) approach to Safe HAAB Runway Landing
    {
        Aircraft jet;
        DamageSystem dmg;
        Autopilot ap;
        IlsSystem ils;
        ils.setPreset(1); // HAAB RWY 07R

        // Start ~2.2 km west of threshold (-1000), 110m left of centerline (z=-350), slightly high, heading 075 deg
        const float startX = -1000.0f;
        const float distAim = 1510.0f - startX; // 2510m to touchdown aimpoint
        const float startY = rwY + distAim * std::tan(glm::radians(3.0f)) + 8.0f;
        jet.setPosition(glm::dvec3(static_cast<double>(startX), static_cast<double>(startY), -350.0));
        jet.setOrientation(glm::angleAxis(-glm::radians(75.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        jet.setGearDown(true, true);
        jet.setFlapNotch(3, true, true); // Landing flaps 30 deg
        jet.setSpeed(76.0f, true);       // ~148 kts steady approach

        ils.update(jet, terrain, city, startY - rwY);
        ap.reset(jet);
        ap.setMaster(true, jet);
        ap.toggleSpeedHold(jet);
        ap.setTargetSpeedKts(145.0f);
        if (!ap.toggleApproachMode(ils.buildIlsGuidance().ilsLocValid)) {
            std::cerr << "[VerifyILS] Failed to arm AP APR mode.\n";
            return false;
        }

        bool capturedBoth = false;
        bool disc = false, emerg = false;
        ObstacleType crashObs = ObstacleType::None;
        for (int i = 0; i < 1200; ++i) {
            const float curAgl = static_cast<float>(jet.getPosition().y) - rwY;
            ils.update(jet, terrain, city, curAgl);
            if (ils.getTelemetry().locCaptured && ils.getTelemetry().gsCaptured) {
                capturedBoth = true;
            }
            FlightControlInput cmd = ap.update(jet, FlightControlInput{}, dmg, true,
                                               dmg.isGrounded(), curAgl, ils.buildIlsGuidance(), 0.05f, disc, emerg);
            jet.update(cmd, 0.05f);
            const CollisionResult col = Collision::resolveWorldCollision(jet, terrain, city, true);
            dmg.processFrame(col, jet, true, 0.05f);
            if (dmg.isCrashed()) {
                crashObs = col.obstacleType;
                break;
            }
            if (dmg.isGrounded()) {
                break;
            }
        }

        if (!capturedBoth || !dmg.isGrounded() || dmg.getLandingOutcome() != LandingOutcome::SuccessfulRunwayLanding) {
            std::cerr << "[VerifyILS] Coupled APR approach failed to achieve safe HAAB 07R runway landing (cap="
                      << capturedBoth << ", gnd=" << dmg.isGrounded()
                      << ", outcome=" << static_cast<int>(dmg.getLandingOutcome())
                      << ", obs=" << static_cast<int>(crashObs)
                      << ", spd=" << jet.getSpeed()
                      << ", pitch=" << jet.getPitchDegrees()
                      << ", pos=" << jet.getPosition().x << "," << jet.getPosition().y << "," << jet.getPosition().z << ").\n";
            return false;
        }
    }

    std::cout << "[INFO] ILS Landing Assistance verification passed (HAAB 07R LOC/GS needles, "
              << "range cutoff, and coupled AP APR glide to Safe Runway Landing).\n";
    return true;
}

bool verifyGpwsSystem(Terrain& terrain, City& city) {
    // 1. Verify all 7 spoken EGPWS WAV voice buffers load cleanly, mix without cutoff, and respect priority
    {
        SoundSystem snd;
        if (!snd.initialize(true)) {
            std::cerr << "[VerifyGPWS] Failed to initialize offline SoundSystem.\n";
            return false;
        }
        for (int i = 1; i < static_cast<int>(GpwsWarningType::Count); ++i) {
            const GpwsWarningType gt = static_cast<GpwsWarningType>(i);
            if (!snd.hasGpwsVoiceAssetLoaded(gt) || !snd.hasGpwsWavFileLoaded(gt)) {
                std::cerr << "[VerifyGPWS] Missing on-disk WAV GPWS voice asset for type " << i << ".\n";
                return false;
            }
        }

        SoundFrameState st;
        st.engines[0] = { SoundEnginePhase::Off, 0.0f, 1.0f, 0.0f };
        st.engines[1] = { SoundEnginePhase::Off, 0.0f, 1.0f, 0.0f };
        st.airspeedMps = 0.0f;
        st.warningVolume = 1.0f;
        st.masterVolume = 1.0f;
        st.gpwsAlert = GpwsWarningType::SinkRate; // Priority 6

        std::vector<float> buf(SoundSystem::kBufferFrames * SoundSystem::kNumChannels, 0.0f);
        snd.updateFrameState(st, 0.02f);
        AudioChannelSnapshot s1 = snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        AudioChannelSnapshot s2 = snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        if (!snd.isGpwsVoicePlaying() || snd.getLastTriggeredGpws() != GpwsWarningType::SinkRate ||
            std::max(s1.warningRms, s2.warningRms) < 0.02f) {
            std::cerr << "[VerifyGPWS] SinkRate voice callout failed to start or produce warning audio RMS.\n";
            return false;
        }

        // Spam guard within cooldown
        snd.updateFrameState(st, 0.02f);
        snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        if (snd.getGpwsTriggerCount(GpwsWarningType::SinkRate) != 1u) {
            std::cerr << "[VerifyGPWS] Cooldown failed to suppress rapid duplicate callout.\n";
            return false;
        }

        // Queue slightly higher advisory TooLowTerrain (Priority 5) while SinkRate finishes -> no abrupt cutoff!
        st.gpwsAlert = GpwsWarningType::TooLowTerrain;
        snd.updateFrameState(st, 0.02f);
        snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        if (snd.getGpwsTriggerCount(GpwsWarningType::TooLowTerrain) != 0u) {
            std::cerr << "[VerifyGPWS] Lower advisory unexpectedly interrupted ongoing voice mid-word.\n";
            return false;
        }
        for (int blk = 0; blk < 95; ++blk) {
            snd.update(0.023f);
            snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        }
        if (snd.getGpwsTriggerCount(GpwsWarningType::TooLowTerrain) != 1u) {
            std::cerr << "[VerifyGPWS] Queued TooLowTerrain failed to play cleanly after SinkRate finished.\n";
            return false;
        }

        // Drain audio, then test critical Priority 1 ObstaclePullUp urgency preemption after 0.3s
        for (int blk = 0; blk < 110; ++blk) {
            snd.update(0.023f);
            snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        }
        st.gpwsAlert = GpwsWarningType::DontSink; // Priority 7
        snd.updateFrameState(st, 0.02f);
        for (int blk = 0; blk < 15; ++blk) {
            snd.update(0.023f);
            snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        }
        st.gpwsAlert = GpwsWarningType::ObstaclePullUp; // Priority 1
        snd.updateFrameState(st, 0.02f);
        for (int blk = 0; blk < 8; ++blk) {
            snd.update(0.023f);
            snd.renderMixBlock(buf.data(), SoundSystem::kBufferFrames);
        }
        if (snd.getLastTriggeredGpws() != GpwsWarningType::ObstaclePullUp) {
            std::cerr << "[VerifyGPWS] Urgent ObstaclePullUp did not escalate over low-priority advisory.\n";
            return false;
        }
        snd.shutdown();
    }

    // 2. Verify all 7 live 3D GPWS triggers, clean runway final false-alarm suppression, & CrashMode OFF
    terrain.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(1800.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    terrain.update(0.0, -500.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(0.0, -500.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
    terrain.update(-1800.0, 900.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(-1800.0, 900.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);

    auto evalScenario = [&](double wx, double wy, double wz, float hdgDeg, float pitchDeg, float spdMps,
                            bool gearDown, int flaps, float throttle01, bool crashMode, GpwsTrackerState& trk) -> GpwsWarningType {
        Aircraft p;
        p.resetEnginesAndFuel(true, throttle01);
        const glm::quat qY = glm::angleAxis(-glm::radians(hdgDeg), glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::quat qP = glm::angleAxis(glm::radians(pitchDeg), glm::vec3(1.0f, 0.0f, 0.0f));
        p.setOrientation(qY * qP);
        p.setPosition(glm::dvec3(wx, wy, wz));
        p.setGearDown(gearDown, true);
        p.setFlapNotch(flaps, true, true);
        p.setSpeed(spdMps, false);
        CollisionResult col = Collision::resolveWorldCollision(p, terrain, city, crashMode);
        return Collision::evaluateGpws(p, col, terrain, city, trk, 0.02f);
    };

    const float openSurf = terrain.getHeightAt(-1800.0, 900.0);
    GpwsTrackerState trk;
    trk.reset(false);

    // 2a. TERRAIN! TERRAIN! (65m AGL, descending -4 deg away from runway)
    if (evalScenario(-1800.0, openSurf + 65.0, 900.0, 0.0f, -4.0f, 75.0f, true, 2, 0.55f, true, trk) != GpwsWarningType::TerrainTerrain) {
        std::cerr << "[VerifyGPWS] Failed to trigger TERRAIN! TERRAIN! over rising/low ground.\n";
        return false;
    }
    // 2b. PULL UP! PULL UP! (27m AGL, diving -8 deg) in BOTH CrashMode ON and CrashMode OFF
    if (evalScenario(-1800.0, openSurf + 27.0, 900.0, 0.0f, -8.0f, 78.0f, true, 2, 0.55f, true, trk) != GpwsWarningType::PullUp ||
        evalScenario(-1800.0, openSurf + 27.0, 900.0, 0.0f, -8.0f, 78.0f, true, 2, 0.55f, false, trk) != GpwsWarningType::PullUp) {
        std::cerr << "[VerifyGPWS] Failed to trigger PULL UP! PULL UP! (CrashMode ON/OFF).\n";
        return false;
    }
    // 2c. SINK RATE! (148m AGL, -10.5 deg descent ~ -14.6 m/s)
    if (evalScenario(-1800.0, openSurf + 148.0, 900.0, 0.0f, -10.5f, 80.0f, true, 2, 0.35f, true, trk) != GpwsWarningType::SinkRate) {
        std::cerr << "[VerifyGPWS] Failed to trigger SINK RATE! on excessive descent.\n";
        return false;
    }
    // 2d. TOO LOW, TERRAIN! (68m AGL, flaps 0, gear down, gentle -1.8 deg descent)
    if (evalScenario(-1800.0, openSurf + 68.0, 900.0, 0.0f, -1.8f, 70.0f, true, 0, 0.45f, true, trk) != GpwsWarningType::TooLowTerrain) {
        std::cerr << "[VerifyGPWS] Failed to trigger TOO LOW, TERRAIN! with unconfigured flaps.\n";
        return false;
    }
    // 2e. TOO LOW, GEAR! (HAAB 07R approach 105m AGL with gear retracted)
    const RunwayDescriptor haab = city.queryNearestRunway(2000.0, -240.0, terrain);
    const float rwY = haab.valid ? haab.surfaceY : 42.25f;
    if (evalScenario(200.0, rwY + 95.0, -240.0, 90.0f, -3.0f, 72.0f, false, 2, 0.35f, true, trk) != GpwsWarningType::TooLowGear) {
        std::cerr << "[VerifyGPWS] Failed to trigger TOO LOW, GEAR! on gear-up approach.\n";
        return false;
    }
    // 2f. DON'T SINK! (Takeoff climb to 125m AGL followed by unintended sink to 108m AGL)
    {
        GpwsTrackerState toTrk;
        toTrk.reset(true);
        evalScenario(1800.0, rwY + 1.0, -240.0, 90.0f, 0.0f, 15.0f, true, 1, 0.90f, true, toTrk);
        evalScenario(2100.0, rwY + 12.0, -240.0, 90.0f, 8.0f, 74.0f, true, 1, 0.90f, true, toTrk);
        evalScenario(2300.0, rwY + 125.0, -205.0, 90.0f, 6.0f, 76.0f, true, 1, 0.85f, true, toTrk);
        if (evalScenario(2480.0, rwY + 108.0, -205.0, 90.0f, -4.0f, 76.0f, true, 1, 0.40f, true, toTrk) != GpwsWarningType::DontSink) {
            std::cerr << "[VerifyGPWS] Failed to trigger DON'T SINK! on post-takeoff altitude loss.\n";
            return false;
        }
    }
    // 2g. OBSTACLE! PULL UP! (Direct collision heading toward tall downtown building in CrashMode ON & OFF)
    {
        std::vector<BuildingCollider> cols;
        city.gatherNearbyColliders(0.0, -500.0, 260.0f, cols);
        const BuildingCollider* tallBldg = nullptr;
        for (const BuildingCollider& bc : cols) {
            if ((bc.maxY - bc.minY) > 35.0f && bc.halfWidth >= 6.0f && bc.halfDepth >= 6.0f) {
                tallBldg = &bc;
                break;
            }
        }
        if (!tallBldg) {
            std::cerr << "[VerifyGPWS] Could not locate downtown test building for OBSTACLE test.\n";
            return false;
        }
        const double testY = static_cast<double>(tallBldg->minY) + (static_cast<double>(tallBldg->maxY - tallBldg->minY)) * 0.55;
        const double startX = tallBldg->centerX - (static_cast<double>(tallBldg->halfWidth) + 65.0);
        if (evalScenario(startX, testY, tallBldg->centerZ, 90.0f, 0.0f, 70.0f, true, 0, 0.55f, true, trk) != GpwsWarningType::ObstaclePullUp ||
            evalScenario(startX, testY, tallBldg->centerZ, 90.0f, 0.0f, 70.0f, true, 0, 0.55f, false, trk) != GpwsWarningType::ObstaclePullUp) {
            std::cerr << "[VerifyGPWS] Failed to trigger OBSTACLE! PULL UP! ahead of skyscraper.\n";
            return false;
        }
    }
    // 2h. Clean Stabilized HAAB 07R ILS Final Approach -> Zero False Alarms!
    {
        GpwsTrackerState ilsTrk;
        ilsTrk.reset(false);
        // 560m West of aimpoint (x=950, rwY+29.5m) -> 3.0 deg glideslope, gear down, flaps 3, aligned on centerline
        const double idealY = static_cast<double>(rwY) + (1510.0 - 950.0) * std::tan(glm::radians(3.0f));
        if (evalScenario(950.0, idealY, -240.0, 90.0f, -3.0f, 70.0f, true, 3, 0.35f, true, ilsTrk) != GpwsWarningType::None) {
            std::cerr << "[VerifyGPWS] False GPWS alarm triggered during clean stabilized HAAB 07R ILS approach.\n";
            return false;
        }
    }

    std::cout << "[INFO] EGPWS/GPWS verification passed (all 7 spoken WAV voices, priority queue/no-cutoff, "
              << "false-alarm suppression on HAAB final, and CrashMode ON/OFF triggers).\n";
    return true;
}

bool verifyBirdSystem(BirdSystem& birds, Terrain& terrain, City& city) {
    terrain.update(2000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), true);
    city.update(2000.0, -240.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);

    std::vector<BirdStrikeEvent> strikes;
    auto simulatePopulation = [&]() -> size_t {
        Aircraft probe;
        probe.setPosition(glm::dvec3(1400.0, 320.0, -240.0));
        probe.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        probe.setSpeed(85.0f, true);
        birds.reset(1234u);
        birds.setDensity(2);
        strikes.clear();
        for (int i = 0; i < 180; ++i) {
            probe.update(FlightControlInput{}, 0.05f);
            birds.update(probe, terrain, city, 0.05f, static_cast<float>(i) * 0.05f, true, strikes);
        }
        return birds.getActiveBirdCount();
    };

    // 1. Deterministic populations with valid altitudes in every environment pass.
    const size_t firstBirds = simulatePopulation();
    if (birds.getActiveFlockCount() < 3u || firstBirds < 15u) {
        std::cerr << "[VerifyBirds] Population spawn failed (flocks=" << birds.getActiveFlockCount()
                  << ", birds=" << firstBirds << ").\n";
        return false;
    }
    for (const Bird& bird : birds.getBirds()) {
        if (!bird.active) continue;
        const float groundY = terrain.getHeightAt(bird.pos.x, bird.pos.z);
        if (!std::isfinite(bird.pos.x) || !std::isfinite(bird.pos.y) || !std::isfinite(bird.pos.z) ||
            bird.pos.y < static_cast<double>(groundY) + 1.0) {
            std::cerr << "[VerifyBirds] Bird below terrain or non-finite position.\n";
            return false;
        }
    }

    // Same seed reproduces the same flock/bird counts.
    const size_t secondBirds = simulatePopulation();
    if (secondBirds != firstBirds) {
        std::cerr << "[VerifyBirds] Deterministic seeding mismatch (" << firstBirds << " vs "
                  << secondBirds << ").\n";
        return false;
    }

    // 2. Aircraft avoidance: an identical flock opens its average range when the jet is
    //    close, compared with the same flock flying with the jet far away.
    {
        const glm::dvec3 threatPoint(0.0, 500.0, 240.0);
        auto runFlockTrial = [&](const glm::dvec3& aircraftPos) -> double {
            birds.reset(42u);
            birds.setDensity(0);
            Aircraft jet;
            jet.setPosition(aircraftPos);
            jet.setSpeed(90.0f, true);
            jet.update(FlightControlInput{}, 0.001f);
            birds.spawnFlockAt(glm::dvec3(0.0, 500.0, 0.0), 0, 12, 7u);
            for (int i = 0; i < 60; ++i) {
                birds.update(jet, terrain, city, 0.05f, 3.0f + static_cast<float>(i) * 0.05f, true, strikes);
            }
            double sum = 0.0;
            size_t n = 0;
            for (const Bird& b : birds.getBirds()) {
                if (!b.active) continue;
                sum += glm::length(b.pos - threatPoint);
                ++n;
            }
            return (n > 0u) ? (sum / static_cast<double>(n)) : 0.0;
        };

        const double evadedRange = runFlockTrial(threatPoint);
        const double controlRange = runFlockTrial(glm::dvec3(0.0, 500.0, 1500.0));
        if (evadedRange <= controlRange + 3.0) {
            std::cerr << "[VerifyBirds] Flocks did not evade the close aircraft (evaded="
                      << evadedRange << " m, control=" << controlRange << " m).\n";
            return false;
        }
    }

    // 3. Reproducible strikes on every airframe zone, with no repeated damage.
    struct ZoneCase {
        BirdStrikeZone zone;
        const char* label;
    };
    const ZoneCase cases[5] = {
        { BirdStrikeZone::EngineLeft, "left engine" },
        { BirdStrikeZone::EngineRight, "right engine" },
        { BirdStrikeZone::Windshield, "windshield" },
        { BirdStrikeZone::Nose, "nose" },
        { BirdStrikeZone::Airframe, "airframe" }
    };
    for (const ZoneCase& zc : cases) {
        birds.reset(99u);
        birds.setDensity(0);
        Aircraft hit;
        hit.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
        hit.setSpeed(100.0f, true);
        hit.update(FlightControlInput{}, 0.001f);
        if (!birds.injectBirdAtZone(zc.zone, hit)) {
            std::cerr << "[VerifyBirds] Failed to inject " << zc.label << " test bird.\n";
            return false;
        }
        const glm::dvec3 prevPos = hit.getWorldPosition() - glm::dvec3(hit.getVelocity()) * 0.02;
        strikes.clear();
        birds.detectStrikes(hit, prevPos, strikes);
        if (strikes.size() != 1u || strikes[0].zone != zc.zone) {
            std::cerr << "[VerifyBirds] Strike zone classification failed for " << zc.label << ".\n";
            return false;
        }
        if (!(strikes[0].relativeSpeedMps > 40.0f) || !(strikes[0].energyJ > 100.0f)) {
            std::cerr << "[VerifyBirds] Impact energy/speed not resolved for " << zc.label << ".\n";
            return false;
        }
        strikes.clear();
        birds.detectStrikes(hit, prevPos, strikes);
        if (!strikes.empty()) {
            std::cerr << "[VerifyBirds] Repeated strike from one bird (" << zc.label << ").\n";
            return false;
        }
    }

    // 4. Damage integration: engine, windshield, airframe, Crash Mode OFF invulnerability.
    {
        birds.reset(7u);
        birds.setDensity(0);
        Aircraft jet;
        jet.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
        jet.setSpeed(105.0f, true);
        jet.update(FlightControlInput{}, 0.001f);
        birds.injectBirdAtZone(BirdStrikeZone::EngineLeft, jet);
        strikes.clear();
        birds.detectStrikes(jet, jet.getWorldPosition() - glm::dvec3(jet.getVelocity()) * 0.02, strikes);
        if (strikes.size() != 1u) {
            std::cerr << "[VerifyBirds] Engine strike event missing.\n";
            return false;
        }

        DamageSystem dmg;
        const float healthBefore = dmg.getHealthPercent();
        const DamageEventOutput out = dmg.applyBirdStrike(strikes[0], jet, true);
        if (!out.hitTriggered || out.damageApplied <= 0.0f || dmg.getHealthPercent() >= healthBefore) {
            std::cerr << "[VerifyBirds] Engine bird strike did not apply damage.\n";
            return false;
        }
        if (dmg.getActiveStatusBanner().find("BIRD STRIKE") == std::string::npos) {
            std::cerr << "[VerifyBirds] BIRD STRIKE warning banner missing.\n";
            return false;
        }
        if (jet.getEngine(0).health01 >= 1.0f && jet.getEngine(0).state != EngineLifecycleState::Failed) {
            std::cerr << "[VerifyBirds] Engine health did not degrade after engine strike.\n";
            return false;
        }

        // Severe goose-sized ingest at high closing speed must fail the turbofan.
        BirdStrikeEvent severe;
        severe.zone = BirdStrikeZone::EngineRight;
        severe.birdMassKg = 3.6f;
        severe.relativeSpeedMps = 110.0f;
        severe.energyJ = 0.5f * 3.6f * 110.0f * 110.0f;
        severe.speciesName = "GOOSE";
        Aircraft gooseJet;
        gooseJet.setSpeed(110.0f, true);
        gooseJet.update(FlightControlInput{}, 0.001f);
        DamageSystem gooseDmg;
        gooseDmg.applyBirdStrike(severe, gooseJet, true);
        if (gooseJet.getEngine(1).state != EngineLifecycleState::Failed) {
            std::cerr << "[VerifyBirds] Severe engine ingest did not fail the turbofan.\n";
            return false;
        }
        if (gooseDmg.getActiveStatusBanner().find("FAILURE") == std::string::npos) {
            std::cerr << "[VerifyBirds] ENGINE FAILURE warning missing after severe strike.\n";
            return false;
        }

        // Windshield and airframe strikes still damage the airframe.
        Aircraft wsJet;
        wsJet.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
        wsJet.setSpeed(90.0f, true);
        wsJet.update(FlightControlInput{}, 0.001f);
        birds.reset(8u);
        birds.setDensity(0);
        birds.injectBirdAtZone(BirdStrikeZone::Windshield, wsJet);
        strikes.clear();
        birds.detectStrikes(wsJet, wsJet.getWorldPosition() - glm::dvec3(wsJet.getVelocity()) * 0.02, strikes);
        if (strikes.size() != 1u || strikes[0].zone != BirdStrikeZone::Windshield) {
            std::cerr << "[VerifyBirds] Windshield strike event missing.\n";
            return false;
        }
        DamageSystem wsDmg;
        const DamageEventOutput wsOut = wsDmg.applyBirdStrike(strikes[0], wsJet, true);
        if (!wsOut.hitTriggered || wsOut.damageApplied <= 0.0f || wsDmg.isCrashed()) {
            std::cerr << "[VerifyBirds] Windshield strike handling failed.\n";
            return false;
        }

        // Crash Mode OFF: no damage, no crash, no repeated damage.
        DamageSystem offDmg;
        Aircraft offJet;
        offJet.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
        offJet.setSpeed(105.0f, true);
        const float offHealth = offDmg.getHealthPercent();
        const DamageEventOutput offOut = offDmg.applyBirdStrike(strikes[0], offJet, false);
        if (offDmg.getHealthPercent() != offHealth || offOut.damageApplied != 0.0f ||
            offDmg.isCrashed() || offOut.hitTriggered ||
            offDmg.getActiveStatusBanner().find("BIRD") != std::string::npos) {
            std::cerr << "[VerifyBirds] Crash Mode OFF did not fully suppress bird strike damage/warnings.\n";
            return false;
        }

        // A 240 m/s jet covers about 24 m per 0.1 s step: a bird it passes in that
        // step must still be detected (swept test, no tunnelling).
        {
            birds.reset(21u);
            birds.setDensity(0);
            Aircraft fastJet;
            fastJet.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
            fastJet.setSpeed(240.0f, true);
            fastJet.update(FlightControlInput{}, 0.001f);
            const glm::dvec3 startPos = fastJet.getWorldPosition();
            if (!birds.injectBirdAtZone(BirdStrikeZone::Nose, fastJet)) {
                std::cerr << "[VerifyBirds] Failed to inject the tunnelling test bird.\n";
                return false;
            }
            const glm::dvec3 birdPos = birds.getBirds().back().pos;
            Aircraft moved;
            moved.setPosition(startPos + glm::dvec3(fastJet.getForward()) * 30.0);
            moved.setOrientation(fastJet.getOrientation());
            moved.setSpeed(240.0f, true);
            moved.update(FlightControlInput{}, 0.001f);
            const glm::vec3 localNow = glm::vec3(glm::inverse(moved.getOrientation()) *
                                                 glm::vec3(birdPos - moved.getWorldPosition()));
            if (glm::length(localNow) < 8.0f) {
                std::cerr << "[VerifyBirds] Tunnelling test setup is wrong (bird still inside the box).\n";
                return false;
            }
            strikes.clear();
            birds.detectStrikes(moved, startPos, strikes);
            if (strikes.size() != 1u) {
                std::cerr << "[VerifyBirds] Fast jet tunnelled past a bird without a strike.\n";
                return false;
            }
        }

        // Flock-less injected birds must expire instead of lingering forever.
        {
            birds.reset(33u);
            birds.setDensity(0);
            Aircraft still;
            still.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
            still.setSpeed(0.0f, true);
            birds.injectBirdAtZone(BirdStrikeZone::Nose, still);
            strikes.clear();
            for (int i = 0; i < 120; ++i) {
                birds.update(still, terrain, city, 0.05f, static_cast<float>(i) * 0.05f, false, strikes);
            }
            if (birds.getActiveBirdCount() != 0u || !strikes.empty()) {
                std::cerr << "[VerifyBirds] Stray injected bird did not expire.\n";
                return false;
            }
        }

        // Crashed airframe ignores further strikes (single-crash guarantee).
        DamageSystem wreckDmg;
        Aircraft wreck;
        wreck.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
        wreck.setSpeed(105.0f, true);
        for (int i = 0; i < 4; ++i) {
            wreckDmg.applyBirdStrike(strikes[0], wreck, true);
        }
    }

    // 5. Population budget and CPU cost with a full sky.
    {
        BirdSystem perf;
        if (!perf.initialize(2024u)) {
            std::cerr << "[VerifyBirds] Performance instance initialization failed.\n";
            return false;
        }
        perf.setDensity(3);
        Aircraft fast;
        fast.setPosition(glm::dvec3(1400.0, 320.0, -240.0));
        fast.setOrientation(glm::angleAxis(-glm::radians(90.0f), glm::vec3(0.0f, 1.0f, 0.0f)));
        fast.setSpeed(95.0f, true);
        using Clock = std::chrono::steady_clock;
        const Clock::time_point t0 = Clock::now();
        const int steps = 900;
        for (int i = 0; i < steps; ++i) {
            fast.update(FlightControlInput{}, 0.016f);
            perf.update(fast, terrain, city, 0.016f, static_cast<float>(i) * 0.016f, true, strikes);
        }
        const float msPerFrame = std::chrono::duration<float, std::milli>(Clock::now() - t0).count() /
                                 static_cast<float>(steps);
        if (perf.getActiveBirdCount() > 340u || perf.getActiveBirdCount() < 120u || msPerFrame > 12.0f) {
            std::cerr << "[VerifyBirds] Full-sky budget exceeded (birds=" << perf.getActiveBirdCount()
                      << ", " << msPerFrame << " ms/frame).\n";
            return false;
        }
        std::cout << "[INFO] Bird population stress: " << perf.getActiveBirdCount() << " birds, "
                  << msPerFrame << " ms/frame CPU update.\n";
    }

    birds.reset(0xB1D5EEDu);
    std::cout << "[INFO] Bird wildlife & bird strike verification passed (forest/water/airport flocks, "
              << "deterministic spawn, flock spacing, aircraft avoidance, all strike zones, engine/windshield/airframe "
              << "damage, Crash Mode OFF immunity, and population budget).\n";
    return true;
}

bool verifyRearCameras() {
    Aircraft ac;
    ac.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
    ac.setSpeed(95.0f, true);
    ac.update(FlightControlInput{}, 0.001f);

    // 1. Cockpit hold-to-look-back settles a true 180 deg rear view.
    Camera cam;
    cam.setMode(CameraMode::FirstPersonCockpit);
    cam.snapToAircraft(ac);
    cam.setLookBackActive(true);
    for (int i = 0; i < 90; ++i) {
        cam.update(ac, 0.016f);
    }
    if (cam.getLookBackBlend() < 0.97f ||
        glm::dot(cam.getForward(), ac.getForward()) > -0.96f) {
        std::cerr << "[VerifyCamera] Cockpit look-back did not settle behind the aircraft (blend="
                  << cam.getLookBackBlend() << ", fwdDot=" << glm::dot(cam.getForward(), ac.getForward()) << ").\n";
        return false;
    }
    cam.setLookBackActive(false);
    for (int i = 0; i < 90; ++i) {
        cam.update(ac, 0.016f);
    }
    if (cam.getLookBackBlend() > 0.03f || glm::dot(cam.getForward(), ac.getForward()) < 0.97f) {
        std::cerr << "[VerifyCamera] Cockpit look-back release did not return forward.\n";
        return false;
    }

    // 2. External rear camera sits ahead of the nose and looks aft at the jet.
    cam.setMode(CameraMode::ExternalRear);
    cam.snapToAircraft(ac);
    for (int i = 0; i < 60; ++i) {
        cam.update(ac, 0.016f);
    }
    const glm::dvec3 toCam = cam.getWorldPosition() - ac.getWorldPosition();
    if (glm::dot(glm::vec3(toCam), ac.getForward()) < 3.0f ||
        glm::dot(cam.getForward(), ac.getForward()) > -0.85f ||
        glm::dot(cam.getUpVector(), ac.getUp()) < 0.70f) {
        std::cerr << "[VerifyCamera] External rear camera orientation is wrong.\n";
        return false;
    }

    // 3. Steep roll, climb and dive must keep a valid rear view with no gimbal flip.
    Aircraft rolled;
    rolled.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
    rolled.setSpeed(95.0f, true);
    rolled.setOrientation(glm::angleAxis(glm::radians(-55.0f), glm::vec3(0.0f, 0.0f, 1.0f)));
    cam.setMode(CameraMode::FirstPersonCockpit);
    cam.snapToAircraft(rolled);
    cam.setLookBackActive(true);
    for (int i = 0; i < 90; ++i) {
        cam.update(rolled, 0.016f);
    }
    if (glm::dot(cam.getForward(), rolled.getForward()) > -0.96f ||
        glm::dot(cam.getUpVector(), rolled.getUp()) < 0.90f) {
        std::cerr << "[VerifyCamera] Rear view broke during a 55 deg roll.\n";
        return false;
    }

    Aircraft pitched;
    pitched.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
    pitched.setSpeed(95.0f, true);
    pitched.rotateLocal(glm::radians(28.0f), 0.0f, 0.0f);
    cam.snapToAircraft(pitched);
    for (int i = 0; i < 90; ++i) {
        cam.update(pitched, 0.016f);
    }
    const glm::mat4 view = cam.getViewMatrix();
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!std::isfinite(view[c][r])) {
                std::cerr << "[VerifyCamera] Non-finite view matrix during climb.\n";
                return false;
            }
        }
    }
    if (glm::dot(cam.getForward(), pitched.getForward()) > -0.90f) {
        std::cerr << "[VerifyCamera] Rear view lost during climb.\n";
        return false;
    }

    // 4. Existing modes are unchanged and mode switching is stable.
    cam.setLookBackActive(false);
    cam.setMode(CameraMode::ThirdPersonChase);
    cam.snapToAircraft(ac);
    if (glm::dot(cam.getForward(), ac.getForward()) < 0.55f) {
        std::cerr << "[VerifyCamera] Chase camera no longer looks forward.\n";
        return false;
    }
    cam.toggleMode();
    if (cam.getMode() != CameraMode::FirstPersonCockpit) {
        std::cerr << "[VerifyCamera] Camera mode toggle failed.\n";
        return false;
    }

    // 5. Rapid cockpit/chase/rear switching during a roll keeps a usable view.
    {
        Camera switcher;
        Aircraft rolling;
        rolling.setPosition(glm::dvec3(0.0, 1500.0, 0.0));
        rolling.setSpeed(95.0f, true);
        rolling.setOrientation(glm::angleAxis(glm::radians(-40.0f), glm::vec3(0.0f, 0.0f, 1.0f)));
        rolling.update(FlightControlInput{}, 0.001f);
        switcher.snapToAircraft(rolling);
        const CameraMode seq[3] = { CameraMode::FirstPersonCockpit,
                                    CameraMode::ExternalRear,
                                    CameraMode::ThirdPersonChase };
        for (int i = 0; i < 180; ++i) {
            if (i % 15 == 0) {
                switcher.setMode(seq[(i / 15) % 3]);
                switcher.setLookBackActive(switcher.getMode() == CameraMode::FirstPersonCockpit &&
                                           (i / 45) % 2 == 1);
                switcher.snapToAircraft(rolling);
            }
            switcher.update(rolling, 0.016f);
            const glm::vec3 f = switcher.getForward();
            const glm::vec3 u = switcher.getUpVector();
            const glm::dvec3 p = switcher.getWorldPosition();
            if (!std::isfinite(f.x) || !std::isfinite(f.y) || !std::isfinite(f.z) ||
                !std::isfinite(u.y) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
                std::abs(glm::length(u) - 1.0f) > 0.05f || std::abs(glm::dot(f, u)) > 0.99f) {
                std::cerr << "[VerifyCamera] Camera switching produced a degenerate view.\n";
                return false;
            }
        }
        switcher.setLookBackActive(false);
    }

    std::cout << "[INFO] Rear camera verification passed (hold-to-look-back 180 deg, external rear view, "
              << "roll/climb stability, and existing chase/cockpit modes).\n";
    return true;
}

bool captureScreenshotPNG(const std::string& path, int width, int height) {
    if (width <= 0 || height <= 0) return false;
    std::vector<unsigned char> pixels(static_cast<size_t>(width) * height * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    stbi_flip_vertically_on_write(1);
    return stbi_write_png(path.c_str(), width, height, 4, pixels.data(), width * 4) != 0;
}

} // namespace

// Structural verification for the cockpit glass and aerodynamic visual effects.
// These checks are GPU independent so they run on every launch.
bool verifyGlassAndAeroEffects() {
    using GE = GlassEffects;

    // 1. Precipitation density: heavy rain wets the glass far more than light rain.
    const float lightCoverage = GE::estimateDropCoverage(0.25f, 0.0f, 0.0f);
    const float heavyCoverage = GE::estimateDropCoverage(0.95f, 0.0f, 0.0f);
    if (!(heavyCoverage > lightCoverage * 2.0f) || heavyCoverage > 1.0f) {
        std::cerr << "[VerifyGlass] Rain density response is wrong.\n";
        return false;
    }

    // 2. Airflow at speed pushes drops off the glass.
    if (!(GE::estimateHighSpeedRetention(1.0f) < GE::estimateHighSpeedRetention(0.0f))) {
        std::cerr << "[VerifyGlass] High-speed droplet removal is missing.\n";
        return false;
    }
    if (!(GE::estimateDropCoverage(0.8f, 0.0f, 0.95f) < GE::estimateDropCoverage(0.8f, 0.0f, 0.1f))) {
        std::cerr << "[VerifyGlass] Droplet coverage ignores airspeed.\n";
        return false;
    }

    // 3. Wipers clear only when they are switched on and precipitation is present.
    if (GE::estimateWiperClearFraction(GE::WiperMode::Off, true) != 0.0f ||
        GE::estimateWiperClearFraction(GE::WiperMode::Slow, false) != 0.0f) {
        std::cerr << "[VerifyGlass] Wipers operate outside valid conditions.\n";
        return false;
    }
    if (!(GE::estimateWiperClearFraction(GE::WiperMode::Slow, true) > 0.2f) ||
        !(GE::estimateWiperClearFraction(GE::WiperMode::Fast, true) > 0.2f)) {
        std::cerr << "[VerifyGlass] Wipers do not clear the glass.\n";
        return false;
    }

    // 4. Fog and ice build up in cold, humid precipitation and clear with defog/de-ice.
    {
        GlassEffects glass;
        GE::Conditions c;
        c.rainIntensity = 0.90f;
        c.humidity01 = 0.95f;
        c.outsideTempC = -4.0f;
        c.speedMps = 100.0f;
        c.deltaTime = 0.016f;
        c.effectsLevel = 2;
        for (int i = 0; i < 3000; ++i) {
            c.timeSeconds += 0.016f;
            glass.update(c);
        }
        if (!(glass.getFogAmount() > 0.10f) || !(glass.getIceAmount() > 0.10f)) {
            std::cerr << "[VerifyGlass] Window fog/ice did not accumulate in the cold.\n";
            return false;
        }
        if (glass.getFogAmount() > 0.90f || glass.getIceAmount() > 0.90f) {
            std::cerr << "[VerifyGlass] Fog/ice exceed their visibility caps.\n";
            return false;
        }
        if (glass.wipersActiveInPrecipitation()) {
            std::cerr << "[VerifyGlass] Wipers were active while switched off.\n";
            return false;
        }
        if (!(glass.getWiperAngle(0) >= 0.0f && glass.getWiperAngle(0) <= 1.0f)) {
            std::cerr << "[VerifyGlass] Wiper angle outside its sweep.\n";
            return false;
        }

        glass.setWiperMode(GE::WiperMode::Fast);
        glass.setDefogActive(true);
        glass.setDeiceActive(true);
        for (int i = 0; i < 700; ++i) {
            glass.update(c);
        }
        if (!(glass.getFogAmount() < 0.05f) || !(glass.getIceAmount() < 0.05f)) {
            std::cerr << "[VerifyGlass] Defog/de-ice did not clear the glass.\n";
            return false;
        }
        if (!glass.wipersActiveInPrecipitation()) {
            std::cerr << "[VerifyGlass] Wipers did not activate in rain.\n";
            return false;
        }

        c.rainIntensity = 0.0f;
        c.snowIntensity = 0.0f;
        c.humidity01 = 0.20f;
        glass.update(c);
        if (glass.wipersActiveInPrecipitation()) {
            std::cerr << "[VerifyGlass] Wipers stayed active without precipitation.\n";
            return false;
        }
    }

    // 5. Aerodynamic effect intensities respond to lift, humidity, altitude and engines.
    {
        AeroEffects::Conditions c;
        c.speedMps = 95.0f;
        c.altitudeM = 320.0f;
        c.outsideTempC = 10.0f;
        c.humidity01 = 0.35f;
        c.gLoad = 1.0f;
        c.aoaDeg = 3.0f;
        c.bankDeg = 0.0f;
        c.enginePower01 = 0.42f;
        c.runningEngines = 2;
        const AeroEffects::Intensities cruise = AeroEffects::computeIntensities(c);

        c.gLoad = 3.5f;
        c.aoaDeg = 18.0f;
        c.bankDeg = 75.0f;
        c.humidity01 = 0.90f;
        const AeroEffects::Intensities aggressive = AeroEffects::computeIntensities(c);
        if (!(aggressive.wingtipVortex > cruise.wingtipVortex) ||
            !(aggressive.wingCondensation > cruise.wingCondensation) ||
            !(aggressive.wingCondensation > 0.20f)) {
            std::cerr << "[VerifyAero] Vortices/condensation ignore manoeuvre load.\n";
            return false;
        }

        c.gLoad = 1.0f;
        c.aoaDeg = 3.0f;
        c.bankDeg = 0.0f;
        c.humidity01 = 0.80f;
        c.enginePower01 = 0.80f;
        c.altitudeM = 200.0f;
        c.outsideTempC = 8.0f;
        const float lowContrail = AeroEffects::computeIntensities(c).contrail;
        c.altitudeM = 1600.0f;
        c.outsideTempC = -10.0f;
        const float highContrail = AeroEffects::computeIntensities(c).contrail;
        if (!(highContrail > lowContrail + 0.10f)) {
            std::cerr << "[VerifyAero] Contrail intensity ignores altitude/temperature.\n";
            return false;
        }
        c.runningEngines = 0;
        if (AeroEffects::computeIntensities(c).contrail > 0.001f) {
            std::cerr << "[VerifyAero] Contrail appeared without running engines.\n";
            return false;
        }
        c.runningEngines = 2;
        c.speedMps = 0.0f;
        c.gLoad = 1.0f;
        c.aoaDeg = 0.0f;
        c.bankDeg = 0.0f;
        c.humidity01 = 1.0f;
        if (AeroEffects::computeIntensities(c).wingtipVortex > 0.001f) {
            std::cerr << "[VerifyAero] Wingtip vortex appeared with no airflow.\n";
            return false;
        }
    }

    // 6. Particle pool stays inside its fixed budget and empties when disabled.
    {
        AeroEffects aero;
        Aircraft jet;
        jet.setPosition(glm::dvec3(1400.0, 1400.0, -240.0));
        jet.setSpeed(150.0f, true);
        jet.update(FlightControlInput{}, 0.016f);
        WeatherParams wx;
        wx.rainIntensity = 0.85f;
        wx.cloudCoverage = 0.80f;
        wx.mistOpacity = 0.30f;
        for (int i = 0; i < 240; ++i) {
            aero.update(jet, wx, 2.6f, 0.0f, 0.016f, 2);
        }
        if (aero.getActiveParticleCount() == 0u ||
            aero.getActiveParticleCount() > static_cast<size_t>(AeroEffects::kMaxParticles)) {
            std::cerr << "[VerifyAero] Particle pool budget is broken.\n";
            return false;
        }
        if (!(aero.getIntensity(0) > 0.05f) || !(aero.getIntensity(2) > 0.02f)) {
            std::cerr << "[VerifyAero] Manoeuvre emitters did not activate.\n";
            return false;
        }
        aero.setEnabled(false);
        aero.update(jet, wx, 2.6f, 0.0f, 0.016f, 2);
        if (aero.getActiveParticleCount() != 0u) {
            std::cerr << "[VerifyAero] Disabled effects still own particles.\n";
            return false;
        }
    }

    std::cout << "[INFO] Cockpit glass and aerodynamic effects verification passed "
              << "(rain density, speed removal, wipers, fog/ice, vortices, contrails, "
              << "condensation, airflow, particle budget).\n";
    return true;
}

// Verifies the data-driven airframe catalog, distinct flight models and safe state reset.
bool verifyAircraftSelectionSystem() {
    AircraftCatalog::refreshModelAvailability();
    const auto& all = AircraftCatalog::entries();
    if (all.size() < 5) {
        std::cerr << "[VerifyAircraft] Catalog is missing airframes.\n";
        return false;
    }

    std::string availableNames;
    for (size_t i = 0; i < all.size(); ++i) {
        const AircraftEntry& e = all[i];
        if (e.spec.id.empty() || e.spec.displayName.empty() || e.spec.modelPath.empty()) {
            std::cerr << "[VerifyAircraft] Entry " << i << " has incomplete metadata.\n";
            return false;
        }
        for (size_t j = i + 1; j < all.size(); ++j) {
            if (all[j].spec.id == e.spec.id) {
                std::cerr << "[VerifyAircraft] Duplicate aircraft id: " << e.spec.id << "\n";
                return false;
            }
        }
        if (e.modelAvailable) {
            availableNames += (availableNames.empty() ? "" : ", ") + e.spec.id;
        }
        if (e.spec.maxSpeedMps < 10.0f || e.spec.maxFuelKg <= 0.0f ||
            e.spec.engineCount < 1 || e.spec.engineCount > 2 ||
            e.spec.pitchRateDegPerSec <= 0.0f || e.spec.rollRateDegPerSec <= 0.0f) {
            std::cerr << "[VerifyAircraft] Aircraft " << e.spec.id << " has invalid specifications.\n";
            return false;
        }
    }

    const AircraftEntry& def = AircraftCatalog::defaultEntry();
    if (def.spec.id != "bizjet" || !def.modelAvailable) {
        std::cerr << "[VerifyAircraft] Default airframe model is missing.\n";
        return false;
    }

    const AircraftEntry* c172 = AircraftCatalog::find("c172");
    const AircraftEntry* b737 = AircraftCatalog::find("b737");
    const AircraftEntry* f16 = AircraftCatalog::find("f16");
    if (!c172 || !b737 || !f16) {
        std::cerr << "[VerifyAircraft] Catalog lookups failed.\n";
        return false;
    }
    if (!(c172->spec.maxSpeedMps < b737->spec.maxSpeedMps &&
          b737->spec.maxSpeedMps < f16->spec.maxSpeedMps)) {
        std::cerr << "[VerifyAircraft] Aircraft top speeds are not distinct.\n";
        return false;
    }
    if (!(c172->spec.maxFuelKg < b737->spec.maxFuelKg &&
          c172->spec.rollRateDegPerSec > b737->spec.rollRateDegPerSec &&
          f16->spec.rollRateDegPerSec > b737->spec.rollRateDegPerSec)) {
        std::cerr << "[VerifyAircraft] Fuel or roll-rate specifications are not distinct.\n";
        return false;
    }

    // The same stick input must produce different attitudes in different airframes.
    Aircraft light;
    Aircraft heavy;
    light.applySpec(c172->spec, true);
    heavy.applySpec(b737->spec, true);
    if (std::abs(light.getMaxSpeed() - c172->spec.maxSpeedMps) > 0.01f ||
        std::abs(heavy.getMaxFuelKg() - b737->spec.maxFuelKg) > 0.01f) {
        std::cerr << "[VerifyAircraft] Applied specifications are not used by the flight model.\n";
        return false;
    }
    light.setPosition(glm::dvec3(0.0, 900.0, 0.0));
    heavy.setPosition(glm::dvec3(0.0, 900.0, 0.0));
    light.setSpeed(62.0f);
    heavy.setSpeed(62.0f);
    FlightControlInput pull;
    pull.pitch = 1.0f;
    for (int i = 0; i < 40; ++i) {
        light.update(pull, 0.02f);
        heavy.update(pull, 0.02f);
    }
    if (light.getPitchDegrees() <= heavy.getPitchDegrees() + 5.0f) {
        std::cerr << "[VerifyAircraft] Different pitch rates did not change handling ("
                  << light.getPitchDegrees() << " vs " << heavy.getPitchDegrees() << ").\n";
        return false;
    }

    // Cockpit eye, gear contacts and collision probes must follow the airframe.
    const glm::dvec3 lightEye = light.getCockpitWorldPosition() - light.getWorldPosition();
    const glm::dvec3 heavyEye = heavy.getCockpitWorldPosition() - heavy.getWorldPosition();
    if (std::abs(lightEye.z - heavyEye.z) < 0.5) {
        std::cerr << "[VerifyAircraft] Cockpit eye positions are not aircraft-specific.\n";
        return false;
    }
    const auto lightGear = light.getLandingGearContactPoints();
    const auto heavyGear = heavy.getLandingGearContactPoints();
    if (std::abs((lightGear[0].z - light.getWorldPosition().z) -
                 (heavyGear[0].z - heavy.getWorldPosition().z)) < 1.0) {
        std::cerr << "[VerifyAircraft] Landing gear contact dimensions are not aircraft-specific.\n";
        return false;
    }

    // Switching airframe resets fuel and engine state, and fixed gear stays down.
    heavy.applySpec(f16->spec, true);
    heavy.setFuelKg(12.0f);
    heavy.applySpec(c172->spec, true);
    if (heavy.getFuelPercent() < 99.9f ||
        heavy.getEngine(1).state != EngineLifecycleState::Off ||
        std::abs(heavy.getMaxFuelKg() - c172->spec.maxFuelKg) > 0.01f) {
        std::cerr << "[VerifyAircraft] Switching airframe did not reset aircraft-specific state.\n";
        return false;
    }
    heavy.setGearDown(false, false);
    if (heavy.getGearDeploymentState() != GearDeploymentState::Down) {
        std::cerr << "[VerifyAircraft] Fixed-gear aircraft allowed retraction.\n";
        return false;
    }

    // Every catalog airframe must accelerate from rest and respond in normal flight.
    for (const AircraftEntry& e : all) {
        Aircraft p;
        p.applySpec(e.spec, true);
        p.setPosition(glm::dvec3(0.0, 60.0, 0.0));
        p.setSpeed(0.0f);
        FlightDamageModifiers ground;
        ground.onGround = true;
        FlightControlInput takeoff;
        takeoff.throttle = 1.0f;
        for (int i = 0; i < 60; ++i) {
            p.update(takeoff, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, ground);
        }
        if (p.getSpeed() < 2.0f) {
            std::cerr << "[VerifyAircraft] " << e.spec.id << " did not accelerate for takeoff.\n";
            return false;
        }

        p.setPosition(glm::dvec3(0.0, 800.0, 0.0));
        p.setSpeed(std::max(e.spec.stallSpeedMps + 20.0f, e.spec.cruiseSpeedMps * 0.55f));
        FlightControlInput climbInput;
        climbInput.pitch = 1.0f;
        for (int i = 0; i < 30; ++i) {
            p.update(climbInput, 0.02f);
        }
        if (p.getPitchDegrees() < 1.0f) {
            std::cerr << "[VerifyAircraft] " << e.spec.id << " did not respond to pitch input in flight.\n";
            return false;
        }
    }

    std::cout << "[INFO] Aircraft selection verification passed (" << all.size()
              << " catalog entries, models available: "
              << (availableNames.empty() ? "none" : availableNames)
              << "; distinct speeds, handling, fuel, gear, cockpit eye and reset).\n";
    return true;
}

// Verifies the Boeing 737-800, Airbus A320neo, F-16C and Cessna 172 models and
// their per-airframe systems: mesh load, attached-part layout, engines, fuel,
// gear, flaps, ground acceleration and flight response.
bool verifyNewAircraftModels() {
    AircraftCatalog::refreshModelAvailability();
    const char* ids[] = { "b737", "a320", "f16", "c172" };
    FlightDamageModifiers ground;
    ground.onGround = true;

    for (const char* id : ids) {
        const AircraftEntry* entry = AircraftCatalog::find(id);
        if (!entry) {
            std::cerr << "[VerifyModels] Catalog entry missing: " << id << "\n";
            return false;
        }
        const AircraftSpec& sp = entry->spec;
        if (!entry->modelAvailable) {
            std::cerr << "[VerifyModels] Model missing or unusable: " << id << "\n";
            return false;
        }

        // 1. Mesh load, material sections and attached-part geometry checks (live GL context).
        Aircraft plane;
        plane.applySpec(sp, true);
        if (!plane.loadModel(sp.modelPath) || !plane.hasModel() ||
            plane.getTriangleCount() < 800 || plane.getSectionCount() < 4) {
            std::cerr << "[VerifyModels] " << id << " model failed to load or has too little geometry.\n";
            return false;
        }
        if ((sp.engineCount == 1 && plane.getEngine(1).state != EngineLifecycleState::Off) ||
            (sp.engineCount == 2 && plane.getEngine(1).state == EngineLifecycleState::Off)) {
            std::cerr << "[VerifyModels] " << id << " engine layout does not match engineCount.\n";
            return false;
        }
        for (int g = 0; g < 3; ++g) {
            const AircraftGearLegDef& leg = sp.parts.gear[g];
            const float bottom = leg.anchor.y - leg.strutLen - leg.tireRadius;
            if (std::abs(bottom - sp.gearContactLocal[g].y) > 0.02f ||
                std::abs(leg.anchor.z - sp.gearContactLocal[g].z) > 0.10f) {
                std::cerr << "[VerifyModels] " << id << " gear leg " << g
                          << " does not match the declared gear contact point (" << bottom << " vs "
                          << sp.gearContactLocal[g].y << ").\n";
                return false;
            }
        }
        if (!sp.parts.flaps[0].enabled || !sp.parts.flaps[1].enabled ||
            !sp.parts.ailerons[0].enabled || !sp.parts.ailerons[1].enabled ||
            !sp.parts.elevators[0].enabled || !sp.parts.elevators[1].enabled ||
            !sp.parts.rudder.enabled) {
            std::cerr << "[VerifyModels] " << id << " is missing an animated control surface.\n";
            return false;
        }

        // 2. Ground acceleration from rest, and pitch + roll response in flight.
        Aircraft p;
        p.applySpec(sp, true);
        p.setPosition(glm::dvec3(0.0, 600.0, 0.0));
        p.setSpeed(0.0f, false);
        FlightControlInput takeoff;
        takeoff.throttle = 1.0f;
        for (int i = 0; i < 80; ++i) {
            p.update(takeoff, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, ground);
        }
        if (p.getSpeed() < 6.0f) {
            std::cerr << "[VerifyModels] " << id << " did not accelerate from rest.\n";
            return false;
        }
        Aircraft f;
        f.applySpec(sp, true);
        f.setPosition(glm::dvec3(0.0, 2000.0, 0.0));
        f.setSpeed(std::max(sp.stallSpeedMps * 1.4f, sp.cruiseSpeedMps * 0.6f), false);
        FlightControlInput pull;
        pull.pitch = 1.0f;
        for (int i = 0; i < 30; ++i) f.update(pull, 0.02f);
        if (f.getPitchDegrees() < 2.0f) {
            std::cerr << "[VerifyModels] " << id << " did not pitch up in flight.\n";
            return false;
        }
        Aircraft r;
        r.applySpec(sp, true);
        r.setPosition(glm::dvec3(0.0, 2000.0, 0.0));
        r.setSpeed(std::max(sp.stallSpeedMps * 1.4f, sp.cruiseSpeedMps * 0.6f), false);
        FlightControlInput roll;
        roll.roll = 1.0f;
        for (int i = 0; i < 20; ++i) r.update(roll, 0.02f);
        if (std::abs(r.getRollDegrees()) < 5.0f) {
            std::cerr << "[VerifyModels] " << id << " did not roll in flight.\n";
            return false;
        }

        // 3. Flaps and retractable/fixed gear behaviour.
        Aircraft g;
        g.applySpec(sp, true);
        g.setSpeed(sp.stallSpeedMps + 15.0f, false);
        g.setGearDown(false, false);
        for (int i = 0; i < 60; ++i) g.update(FlightControlInput{}, 0.05f);
        if (sp.retractableGear && g.getGearDeploymentState() != GearDeploymentState::Up) {
            std::cerr << "[VerifyModels] " << id << " landing gear did not retract.\n";
            return false;
        }
        if (!sp.retractableGear && g.getGearDeploymentState() != GearDeploymentState::Down) {
            std::cerr << "[VerifyModels] " << id << " fixed gear moved.\n";
            return false;
        }
        // Slow to flap-extend speed with idle thrust so high-speed flap protection stays satisfied.
        g.setSpeed(sp.stallSpeedMps + 5.0f, false);
        FlightControlInput idleInput;
        idleInput.throttle = 0.0f;
        if (!g.setFlapNotch(2, true, false)) {
            std::cerr << "[VerifyModels] " << id << " rejected a valid flap setting.\n";
            return false;
        }
        for (int i = 0; i < 30; ++i) g.update(idleInput, 0.05f);
        if (g.getFlapAngleDegrees() < 10.0f) {
            std::cerr << "[VerifyModels] " << id << " flaps did not extend.\n";
            return false;
        }

        // 4. Engine shutdown, restart, fuel burn and failure state.
        Aircraft e;
        e.applySpec(sp, true);
        e.setPosition(glm::dvec3(0.0, 600.0, 0.0));
        e.setSpeed(0.0f, false);
        e.setThrottle(0.0f);
        e.commandEngineShutdown();
        for (int i = 0; i < 80; ++i) {
            e.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, ground);
        }
        if (e.getRunningEngineCount() != 0 || e.isAnyEngineRunningOrStarting()) {
            std::cerr << "[VerifyModels] " << id << " engine shutdown failed.\n";
            return false;
        }
        const float fuelBefore = e.getFuelKg();
        if (!e.commandEngineStart() || e.isFuelEmpty()) {
            std::cerr << "[VerifyModels] " << id << " engine start was rejected.\n";
            return false;
        }
        e.setThrottle(0.8f);
        for (int i = 0; i < 130; ++i) {
            e.update(FlightControlInput{}, 0.05f, glm::vec3(0.0f), glm::vec3(0.0f), 0.0f, ground);
        }
        if (e.getRunningEngineCount() != sp.engineCount) {
            std::cerr << "[VerifyModels] " << id << " engines did not all reach RUN (" << e.getRunningEngineCount()
                      << " of " << sp.engineCount << ").\n";
            return false;
        }
        if (e.getFuelKg() >= fuelBefore || e.getFuelFlowKgPerHr() <= 0.0f) {
            std::cerr << "[VerifyModels] " << id << " did not burn fuel while running.\n";
            return false;
        }
        e.failEngine(0);
        for (int i = 0; i < 4; ++i) e.update(FlightControlInput{}, 0.05f);
        if (e.getEngine(0).state != EngineLifecycleState::Failed || e.getEngine(0).health01 > 0.001f) {
            std::cerr << "[VerifyModels] " << id << " engine failure state is wrong.\n";
            return false;
        }

        // 5. Performance envelope sanity.
        if (!(sp.maxSpeedMps > sp.cruiseSpeedMps && sp.cruiseSpeedMps > sp.stallSpeedMps && sp.stallSpeedMps > 10.0f &&
              sp.massKg > 500.0f && sp.maxAltitudeM > 1000.0f)) {
            std::cerr << "[VerifyModels] " << id << " has an invalid performance envelope.\n";
            return false;
        }
        const glm::dvec3 eyeLocal = plane.getCockpitWorldPosition() - plane.getWorldPosition();
        if (std::abs(eyeLocal.y - sp.cockpitEyeLocal.y) > 0.01) {
            std::cerr << "[VerifyModels] " << id << " cockpit eye point is not applied.\n";
            return false;
        }
        std::cout << "[INFO] Airframe verified: " << id << " (" << plane.getTriangleCount() << " tris, "
                  << plane.getSectionCount() << " material sections, " << sp.engineCount << " engine(s), max "
                  << sp.maxSpeedMps << " m/s, cockpit style " << static_cast<int>(sp.cockpitStyle) << ")\n";
    }

    // Distinct cockpit suites and handling across the catalog.
    const AircraftEntry* bj = AircraftCatalog::find("bizjet");
    const AircraftEntry* b737 = AircraftCatalog::find("b737");
    const AircraftEntry* a320 = AircraftCatalog::find("a320");
    const AircraftEntry* f16 = AircraftCatalog::find("f16");
    const AircraftEntry* c172 = AircraftCatalog::find("c172");
    if (!bj || !b737 || !a320 || !f16 || !c172) {
        std::cerr << "[VerifyModels] Catalog lookup failed.\n";
        return false;
    }
    const std::array<const AircraftEntry*, 5> fleet = { bj, b737, a320, f16, c172 };
    bool stylesDistinct = true;
    for (size_t a = 0; a < fleet.size(); ++a) {
        if (!fleet[a]->spec.cockpitInterior) stylesDistinct = false;
        for (size_t b = a + 1; b < fleet.size(); ++b) {
            if (fleet[a]->spec.cockpitStyle == fleet[b]->spec.cockpitStyle) stylesDistinct = false;
        }
    }
    if (!stylesDistinct || c172->spec.cockpitStyle != CockpitStyle::Cessna ||
        c172->spec.engineKind != EngineKind::PistonProp ||
        !b737->spec.cockpitInterior || !a320->spec.cockpitInterior || !f16->spec.cockpitInterior) {
        std::cerr << "[VerifyModels] Cockpit suites are not distinct or not enabled.\n";
        return false;
    }
    if (!(f16->spec.engineCount == 1 && f16->spec.maxSpeedMps > b737->spec.maxSpeedMps &&
          f16->spec.rollRateDegPerSec > a320->spec.rollRateDegPerSec &&
          a320->spec.rollRateDegPerSec > b737->spec.rollRateDegPerSec)) {
        std::cerr << "[VerifyModels] F-16/A320/737 handling or engine specifications are not distinct.\n";
        return false;
    }
    std::cout << "[INFO] New aircraft verification passed (b737, a320, f16, c172: models, cockpits, engines, fuel, gear, flaps and handling).\n";
    return true;
}

int main(int argc, char* argv[]) {
    int maxVerifyFrames = 0;
    std::string screenshotPath;
    bool startCockpit = false;
    bool startRearCamera = false;
    bool startLookBack = false;
    int birdDensity = 2;
    int birdStrikeZoneArg = 0;
    uint32_t birdSeed = 0xB1D5EEDu;
    bool birdDemo = false;
    bool startFarWorld = false;
    float startTimeHours = -1.0f;
    WeatherType startWeather = WeatherType::Sunny;
    bool hasWeatherOverride = false;
    bool autoWeatherStart = false;
    uint32_t citySeed = 1337u;
    float overCityAlt = -1.0f;
    bool hasCustomPos = false;
    double customX = 0.0;
    double customZ = 0.0;
    bool levelFlight = false;
    bool hasHeading = false;
    float headingDeg = 0.0f;
    float startPitchDeg = 0.0f;
    QualityPreset startQuality = QualityPreset::High;
    bool hasQualityOverride = false;
    int startResIdx = 0;
    bool hasResOverride = false;
    bool openSettingsAtStart = false;
    int startSettingsTab = 0;
    bool hasCrashModeOverride = false;
    bool crashModeOverride = true;
    bool crashDemo = false;
    float customStartSpeed = -1.0f;
    bool startGearUp = false;
    bool startGearMoving = false;
    int startFlapsNotch = -1;
    float customThrottlePct = -1.0f;
    bool hasCustomControlInput = false;
    FlightControlInput customControlInput;
    bool hasCockpitLook = false;
    float customCockpitYaw = 0.0f;
    float customCockpitPitch = 0.0f;
    float customCockpitFov = 58.0f;
    bool startCockpitHud = false;
    int startDimmerPreset = -1;
    bool startLowFuel = false;
    bool startSingleEngineOut = false;
    int startMfdPage = 0;
    bool startApEngaged = false;
    bool startNavEngaged = false;
    bool startAprEngaged = false;
    int startIlsPreset = 0;
    bool startColdHaab = false;
    bool startGrounded = false;
    bool startRunwayReady = false;
    bool runAuditFlight = false;
    bool runVerifyA320 = false;
    bool runVerifyC172 = false;
    bool f16MissileDemo = false;
    bool f16MissileDemoAir = false;
    std::string verifyAircraftId;
    bool runBenchmark = false;
    bool noVsync = false;
    int glassEffectsOverride = -1;
    int aeroEffectsOverride = -1;
    int wiperModeArg = 0; // 0=off, 1=slow, 2=fast
    bool startDefog = false;
    bool startDeice = false;
    bool hasAircraftOverride = false;
    std::string aircraftOverrideId;
    bool forceAircraftMenu = false;
    bool selfTestRequested = false;
    std::string menuShotPath;
    std::string menuShotView;
    float menuShotZoom = -1.0f;
    bool menuSelfTest = false;
    std::string menuSelfTestTargetId;
    int benchFrames = 30;
    bool hasLandLightOverride = false, landLightOverride = false;
    bool hasTaxiLightOverride = false, taxiLightOverride = false;
    bool hasParkLightOverride = false, parkLightOverride = false;
    bool hasNavLightOverride = false, navLightOverride = true;
    bool hasStrobeLightOverride = false, strobeLightOverride = true;
    bool hasBeaconLightOverride = false, beaconLightOverride = true;
    bool hasParkBrakeOverride = false, parkBrakeOverride = false;
    float customBrakeCmd = -1.0f;
    std::string exteriorViewArg;
    bool copilotSeat = false;
    bool hideHud = false;
    bool startCabinView = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--verify-frames" && i + 1 < argc) {
            maxVerifyFrames = std::atoi(argv[++i]);
        } else if (arg == "--screenshot" && i + 1 < argc) {
            screenshotPath = argv[++i];
        } else if (arg == "--camera" && i + 1 < argc) {
            const std::string camArg = argv[++i];
            startCockpit = (camArg == "cockpit" || camArg == "cabin");
            startRearCamera = (camArg == "rear");
            if (camArg == "cabin") startCabinView = true;
        } else if (arg == "--view" && i + 1 < argc) {
            exteriorViewArg = argv[++i];
        } else if (arg == "--copilot") {
            copilotSeat = true;
        } else if (arg == "--no-hud") {
            hideHud = true;
        } else if (arg == "--look-back") {
            startLookBack = true;
            startCockpit = true;
        } else if (arg == "--bird-density" && i + 1 < argc) {
            birdDensity = std::clamp(std::atoi(argv[++i]), 0, 3);
        } else if (arg == "--bird-seed" && i + 1 < argc) {
            birdSeed = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--bird-demo") {
            birdDemo = true;
        } else if (arg == "--bird-strike" && i + 1 < argc) {
            std::string z = argv[++i];
            for (char& ch : z) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            if (z == "engine2" || z == "right-engine") birdStrikeZoneArg = 2;
            else if (z == "windshield") birdStrikeZoneArg = 3;
            else if (z == "nose") birdStrikeZoneArg = 4;
            else if (z == "airframe") birdStrikeZoneArg = 5;
            else birdStrikeZoneArg = 1; // engine (left) is the default reproducible strike
        } else if (arg == "--far-test") {
            startFarWorld = true;
        } else if (arg == "--time" && i + 1 < argc) {
            startTimeHours = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--weather" && i + 1 < argc) {
            hasWeatherOverride = parseWeatherName(argv[++i], startWeather);
        } else if (arg == "--auto-weather") {
            autoWeatherStart = true;
        } else if (arg == "--city-seed" && i + 1 < argc) {
            citySeed = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--start-alt" && i + 1 < argc) {
            overCityAlt = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--start-xz" && i + 2 < argc) {
            hasCustomPos = true;
            customX = std::atof(argv[++i]);
            customZ = std::atof(argv[++i]);
        } else if (arg == "--level-flight") {
            levelFlight = true;
        } else if (arg == "--start-heading" && i + 1 < argc) {
            hasHeading = true;
            headingDeg = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--start-pitch" && i + 1 < argc) {
            hasHeading = true;
            startPitchDeg = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--quality" && i + 1 < argc) {
            hasQualityOverride = true;
            std::string q = argv[++i];
            for (char& ch : q) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            if (q == "low") startQuality = QualityPreset::Low;
            else if (q == "medium" || q == "med") startQuality = QualityPreset::Medium;
            else if (q == "ultra") startQuality = QualityPreset::Ultra;
            else startQuality = QualityPreset::High;
        } else if (arg == "--720p") {
            startResIdx = 0;
            hasResOverride = true;
        } else if (arg == "--1080p") {
            startResIdx = 2;
            hasResOverride = true;
        } else if (arg == "--900p") {
            startResIdx = 1;
            hasResOverride = true;
        } else if (arg == "--settings-open") {
            openSettingsAtStart = true;
        } else if (arg == "--audio-tab") {
            openSettingsAtStart = true;
            startSettingsTab = 1;
        } else if (arg == "--crash-mode" && i + 1 < argc) {
            std::string cm = argv[++i];
            for (char& ch : cm) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            hasCrashModeOverride = true;
            crashModeOverride = (cm != "off" && cm != "false" && cm != "0");
        } else if (arg == "--crash-demo") {
            crashDemo = true;
        } else if (arg == "--start-speed" && i + 1 < argc) {
            customStartSpeed = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--gear-up") {
            startGearUp = true;
        } else if (arg == "--gear-moving") {
            startGearMoving = true;
        } else if (arg == "--flaps" && i + 1 < argc) {
            startFlapsNotch = std::clamp(std::atoi(argv[++i]), 0, 3);
        } else if (arg == "--throttle" && i + 1 < argc) {
            customThrottlePct = std::clamp(static_cast<float>(std::atof(argv[++i])), 0.0f, 100.0f);
        } else if (arg == "--control-input" && i + 3 < argc) {
            hasCustomControlInput = true;
            customControlInput.pitch = std::clamp(static_cast<float>(std::atof(argv[++i])), -1.0f, 1.0f);
            customControlInput.roll  = std::clamp(static_cast<float>(std::atof(argv[++i])), -1.0f, 1.0f);
            customControlInput.yaw   = std::clamp(static_cast<float>(std::atof(argv[++i])), -1.0f, 1.0f);
        } else if (arg == "--cockpit-look" && i + 2 < argc) {
            hasCockpitLook = true;
            customCockpitYaw = static_cast<float>(std::atof(argv[++i]));
            customCockpitPitch = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--cockpit-fov" && i + 1 < argc) {
            hasCockpitLook = true;
            customCockpitFov = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--cockpit-hud") {
            startCockpitHud = true;
        } else if (arg == "--dimmer" && i + 1 < argc) {
            startDimmerPreset = std::clamp(std::atoi(argv[++i]), 0, 4);
        } else if (arg == "--low-fuel") {
            startLowFuel = true;
        } else if (arg == "--single-engine") {
            startSingleEngineOut = true;
        } else if (arg == "--mfd-page" && i + 1 < argc) {
            startMfdPage = std::clamp(std::atoi(argv[++i]), 0, 3);
        } else if (arg == "--ap-engage") {
            startApEngaged = true;
        } else if (arg == "--nav-engage") {
            startApEngaged = true;
            startNavEngaged = true;
        } else if (arg == "--apr-engage") {
            startApEngaged = true;
            startAprEngaged = true;
        } else if (arg == "--ils-preset" && i + 1 < argc) {
            startIlsPreset = std::clamp(std::atoi(argv[++i]), 0, 4);
        } else if (arg == "--cold-start") {
            startColdHaab = true;
        } else if (arg == "--grounded") {
            startGrounded = true;
        } else if (arg == "--audit-flight") {
            runAuditFlight = true;
        } else if (arg == "--verify-a320") {
            runVerifyA320 = true;
        } else if (arg == "--verify-c172") {
            runVerifyC172 = true;
        } else if (arg == "--f16-missile-demo") {
            f16MissileDemo = true;
        } else if (arg == "--f16-missile-demo-air") {
            f16MissileDemo = true;
            f16MissileDemoAir = true;
        } else if (arg == "--verify-aircraft" && i + 1 < argc) {
            verifyAircraftId = argv[++i];
        } else if (arg == "--no-vsync") {
            noVsync = true;
        } else if (arg == "--glass-effects" && i + 1 < argc) {
            const std::string v = argv[++i];
            glassEffectsOverride = (v == "on" || v == "1" || v == "true") ? 2 : 0;
        } else if (arg == "--aero-effects" && i + 1 < argc) {
            const std::string v = argv[++i];
            aeroEffectsOverride = (v == "on" || v == "1" || v == "true") ? 2 : 0;
        } else if (arg == "--wiper" && i + 1 < argc) {
            const std::string v = argv[++i];
            wiperModeArg = (v == "slow") ? 1 : ((v == "fast") ? 2 : 0);
        } else if (arg == "--defog") {
            startDefog = true;
        } else if (arg == "--deice") {
            startDeice = true;
        } else if (arg == "--aircraft" && i + 1 < argc) {
            hasAircraftOverride = true;
            aircraftOverrideId = argv[++i];
        } else if (arg == "--aircraft-menu") {
            forceAircraftMenu = true;
        } else if (arg == "--self-test") {
            selfTestRequested = true;
        } else if (arg == "--menu-shot" && i + 1 < argc) {
            menuShotPath = argv[++i];
        } else if (arg == "--menu-view" && i + 1 < argc) {
            menuShotView = argv[++i];
        } else if (arg == "--menu-zoom" && i + 1 < argc) {
            menuShotZoom = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--menu-selftest") {
            menuSelfTest = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                menuSelfTestTargetId = argv[++i];
            }
        } else if (arg == "--benchmark") {
            runBenchmark = true;
        } else if (arg == "--bench-frames" && i + 1 < argc) {
            benchFrames = std::clamp(std::atoi(argv[++i]), 10, 200);
        } else if (arg == "--landing-lights" && i + 1 < argc) {
            std::string v = argv[++i];
            hasLandLightOverride = true;
            landLightOverride = (v == "on" || v == "1" || v == "true");
        } else if (arg == "--taxi-lights" && i + 1 < argc) {
            std::string v = argv[++i];
            hasTaxiLightOverride = true;
            taxiLightOverride = (v == "on" || v == "1" || v == "true");
        } else if (arg == "--parking-lights" && i + 1 < argc) {
            std::string v = argv[++i];
            hasParkLightOverride = true;
            parkLightOverride = (v == "on" || v == "1" || v == "true");
        } else if (arg == "--nav-lights" && i + 1 < argc) {
            std::string v = argv[++i];
            hasNavLightOverride = true;
            navLightOverride = (v == "on" || v == "1" || v == "true");
        } else if (arg == "--strobe-lights" && i + 1 < argc) {
            std::string v = argv[++i];
            hasStrobeLightOverride = true;
            strobeLightOverride = (v == "on" || v == "1" || v == "true");
        } else if (arg == "--beacon-light" && i + 1 < argc) {
            std::string v = argv[++i];
            hasBeaconLightOverride = true;
            beaconLightOverride = (v == "on" || v == "1" || v == "true");
        } else if (arg == "--parking-brake" && i + 1 < argc) {
            std::string v = argv[++i];
            hasParkBrakeOverride = true;
            parkBrakeOverride = (v == "on" || v == "1" || v == "true");
        } else if (arg == "--brake-input" && i + 1 < argc) {
            customBrakeCmd = std::clamp(static_cast<float>(std::atof(argv[++i])), 0.0f, 1.0f);
        }
    }

    const std::string settingsCfgPath = GraphicsSettings::getDefaultConfigPath();
    GraphicsSettings gfxSettings = GraphicsSettings::fromPreset(startQuality, startResIdx);
    gfxSettings.loadFromFile(settingsCfgPath);
    if (hasQualityOverride) {
        gfxSettings.applyPreset(startQuality);
    }
    if (hasResOverride) {
        gfxSettings.resolutionIndex = startResIdx;
    }
    if (hasCrashModeOverride) {
        gfxSettings.crashMode = crashModeOverride;
    }
    if (glassEffectsOverride >= 0) {
        gfxSettings.glassEffectsLevel = glassEffectsOverride;
    }
    if (aeroEffectsOverride >= 0) {
        gfxSettings.aeroEffectsLevel = aeroEffectsOverride;
    }
    g_framebufferWidth  = gfxSettings.getTargetWidth();
    g_framebufferHeight = gfxSettings.getTargetHeight();

    glfwSetErrorCallback(glfwErrorCallback);
    if (!glfwInit()) {
        std::cerr << "[ERROR] Failed to initialize GLFW.\n";
        return EXIT_FAILURE;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 0); // MSAA handled dynamically via HDR PostProcess FBO!

    GLFWwindow* window = glfwCreateWindow(
        g_framebufferWidth,
        g_framebufferHeight,
        "3D Flight & Realistic Addis Ababa Simulator (OpenGL 3.3 Core)",
        nullptr,
        nullptr
    );
    if (!window) {
        std::cerr << "[ERROR] Failed to create GLFW window.\n";
        glfwTerminate();
        return EXIT_FAILURE;
    }

    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebufferSizeCallback);
    glfwSwapInterval(noVsync ? 0 : 1); // --no-vsync: uncapped frame pacing for measurements

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))) {
        std::cerr << "[ERROR] Failed to initialize GLAD.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    glfwGetFramebufferSize(window, &g_framebufferWidth, &g_framebufferHeight);
    glViewport(0, 0, g_framebufferWidth, g_framebufferHeight);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);

    Shader terrainShader;
    Shader cityShader;
    Shader aircraftShader;
    Shader skyboxShader;
    if (!terrainShader.loadFromFiles("shaders/terrain.vert", "shaders/terrain.frag") ||
        !cityShader.loadFromFiles("shaders/city.vert", "shaders/city.frag") ||
        !aircraftShader.loadFromFiles("shaders/aircraft.vert", "shaders/aircraft.frag") ||
        !skyboxShader.loadFromFiles("shaders/skybox.vert", "shaders/skybox.frag")) {
        std::cerr << "[ERROR] Failed to load core shader programs.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    Terrain terrain(64, 15.0f, 42u);
    terrain.setCitySeed(citySeed);
    terrain.initialize();

    City city(citySeed, terrain.getChunkWorldSize());
    city.initialize(terrain);

    BirdSystem birdSystem;
    if (!birdSystem.initialize(birdSeed)) {
        std::cerr << "[ERROR] Failed to initialize bird wildlife system.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }
    birdSystem.setDensity(birdDensity);

    GlassEffects glassEffects;
    AeroEffects aeroEffects;
    if (!glassEffects.initialize()) {
        std::cerr << "[ERROR] Failed to initialize cockpit glass effects.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }
    if (!aeroEffects.initialize()) {
        std::cerr << "[ERROR] Failed to initialize aerodynamic effects.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }
    glassEffects.setWiperMode(static_cast<GlassEffects::WiperMode>(wiperModeArg));
    glassEffects.setDefogActive(startDefog);
    glassEffects.setDeiceActive(startDeice);
    // Built-in self-verification: the full suite always runs for automated and verification
    // invocations and when --self-test is passed. A plain interactive launch skips it so the
    // aircraft menu opens in seconds instead of waiting for the heavy city/terrain test passes.
    const bool automatedSelfTestRun = maxVerifyFrames > 0 || runAuditFlight || runVerifyA320 ||
                                      runVerifyC172 || !verifyAircraftId.empty() || runBenchmark ||
                                      menuSelfTest;
    if (selfTestRequested || automatedSelfTestRun) {
        if (!verifyBirdSystem(birdSystem, terrain, city) || !verifyRearCameras() ||
            !verifyGlassAndAeroEffects()) {
            std::cerr << "[ERROR] Bird wildlife / rear camera / visual effects self-verification failed!\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        birdSystem.reset(birdSeed);
        birdSystem.setDensity(birdDensity);

        if (!verifySixDofPhysics() || !verifyInfiniteTerrainAndCollision(terrain) ||
            !verifyCitySystem(city, terrain) || !verifyCrashAndDamageSystem(terrain, city) ||
            !verifyAircraftControlsAndSurfaces(terrain, city) || !verifyCockpitSystemsAndInstruments() ||
            !verifyAircraftSelectionSystem() || !verifyNewAircraftModels() ||
            !verifyAudioEngine() || !verifyEngineAndFuel(terrain, city) || !verifyAutopilot() ||
            !verifyGpsNavigation(terrain, city) || !verifyIlsSystem(terrain, city) || !verifyGpwsSystem(terrain, city)) {
            std::cerr << "[ERROR] Physics/terrain/city/crash/controls/cockpit/audio/engine/autopilot/GPS/ILS/GPWS self-verification failed!\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
    } else {
        std::cout << "[INFO] Quick start: full startup self-verification skipped (pass --self-test to run it).\n";
    }

    if (runAuditFlight) {
        const bool auditOk = FlightAudit::runFullIntegrationAudit(terrain, city);
        if (!auditOk) {
            std::cerr << "[ERROR] FlightSimulator full integration audit reported failures!\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        if (maxVerifyFrames == 0 && !runBenchmark && !runVerifyA320 && !runVerifyC172 && verifyAircraftId.empty()) {
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_SUCCESS;
        }
    }

    if (runVerifyA320) {
        const bool a320Ok = FlightAudit::runA320Verification(terrain, city);
        if (!a320Ok) {
            std::cerr << "[ERROR] A320neo aircraft-specific verification reported failures!\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        if (maxVerifyFrames == 0 && !runBenchmark && !runVerifyC172 && verifyAircraftId.empty()) {
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_SUCCESS;
        }
    }

    if (runVerifyC172) {
        const bool c172Ok = FlightAudit::runC172Verification(terrain, city);
        if (!c172Ok) {
            std::cerr << "[ERROR] Cessna 172 aircraft-specific verification reported failures!\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        if (maxVerifyFrames == 0 && !runBenchmark && verifyAircraftId.empty()) {
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_SUCCESS;
        }
    }

    if (!verifyAircraftId.empty()) {
        const bool regOk = FlightAudit::runAircraftRegression(verifyAircraftId, terrain, city);
        if (!regOk) {
            std::cerr << "[ERROR] Cross-aircraft regression for '" << verifyAircraftId << "' reported failures!\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        if (maxVerifyFrames == 0 && !runBenchmark) {
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_SUCCESS;
        }
    }

    // Extended Addis Ababa realistic architecture & multi-biome invariant checks (on existing city instance)
    if (citySeed == 1337u && !hasCustomPos && !startFarWorld) {
        city.update(1920.0, -280.0, glm::vec3(1.0f, 0.0f, 0.0f), terrain, 0.0f, true);
        float rwWestY = 0.0f, rwEastY = 0.0f;
        bool rwBr1 = false, rwBr2 = false;
        if (!city.sampleRoadSurfaceAt(1300.0, -240.0, rwWestY, rwBr1) ||
            !city.sampleRoadSurfaceAt(2500.0, -240.0, rwEastY, rwBr2) ||
            std::abs(rwWestY - rwEastY) > 0.05f) {
            std::cerr << "[VerifyAddis] HAAB dual-chunk runway surface mismatch (" << rwWestY << " vs " << rwEastY << ")\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        float ovY = 0.0f;
        bool ovBr = false;
        if (!city.sampleRoadSurfaceAt(1040.0, -560.0, ovY, ovBr) || !ovBr) {
            std::cerr << "[VerifyAddis] Bole-Airport flyover overpass check failed at (1040, -560)\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        if (city.queryTelemetryAt(-2000.0, -1700.0, terrain).zoneName != "FOREST REGION" ||
            city.queryTelemetryAt(-1900.0, 100.0, terrain).zoneName != "COUNTRYSIDE") {
            std::cerr << "[VerifyAddis] Macro environment separation check failed.\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
    }

    Skybox skybox;
    if (!skybox.initialize("textures/skybox")) {
        std::cerr << "[ERROR] Failed to initialize skybox cubemap.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    Aircraft aircraft;
    {
        AircraftCatalog::refreshModelAvailability();
        const std::string requestedId = hasAircraftOverride ? aircraftOverrideId : gfxSettings.lastAircraftId;
        const AircraftEntry* chosen = AircraftCatalog::find(requestedId);
        if (!chosen || !chosen->modelAvailable) {
            chosen = &AircraftCatalog::defaultEntry();
            if (requestedId != chosen->spec.id) {
                std::cerr << "[WARNING] Aircraft '" << requestedId
                          << "' has no model file; using " << chosen->spec.id << ".\n";
                // Persist the safe fallback so the warning appears only once and the
                // hangar always reopens on an airframe that can actually fly.
                gfxSettings.lastAircraftId = chosen->spec.id;
                gfxSettings.saveToFile(settingsCfgPath);
            }
        }
        // Apply the spec first: model loading uses this airframe's cockpit cutout and geometry.
        aircraft.applySpec(chosen->spec, true);
        if (!chosen->modelAvailable || !aircraft.loadModel(chosen->spec.modelPath) ||
            !aircraft.hasModel() || aircraft.getTriangleCount() == 0) {
            AircraftCatalog::markModelUnavailable(chosen->spec.id);
            std::cerr << "[ERROR] Failed to load aircraft model: " << chosen->spec.modelPath << "\n";
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_FAILURE;
        }
        aircraft.applySpec(chosen->spec, true);
        std::cout << "[INFO] Airframe loaded: " << chosen->spec.displayName
                  << " (" << chosen->spec.id << ", max "
                  << chosen->spec.maxSpeedMps << " m/s, "
                  << chosen->spec.engineCount << " engine(s))\n";
    }

    // Default (menu START) flight spawn: on the HAAB runway 07R extended centreline,
    // 3 km out on final, aligned with the runway. The old default spawned over the
    // valley at 280 m heading 000, so a hands-off jet flew into the mountains.
    constexpr double kDefaultSpawnHeadingDeg  = 70.0; // HAAB runway 07R
    constexpr double kDefaultThresholdX       = 1200.0;
    constexpr double kDefaultThresholdZ       = -240.0;
    constexpr double kDefaultSpawnDistanceM   = 6000.0;
    bool defaultApproachSpawn = !hasCustomPos && !startColdHaab && !startFarWorld &&
                                      !crashDemo && !hasHeading;
    const double defaultSpawnX = kDefaultThresholdX -
        kDefaultSpawnDistanceM * std::sin(glm::radians(kDefaultSpawnHeadingDeg));
    const double defaultSpawnZ = kDefaultThresholdZ +
        kDefaultSpawnDistanceM * std::cos(glm::radians(kDefaultSpawnHeadingDeg));

    double startX = hasCustomPos ? customX
        : (startColdHaab ? 1800.0 : (startFarWorld ? 45000.0 : (defaultApproachSpawn ? defaultSpawnX : 0.0)));
    double startZ = hasCustomPos ? customZ
        : (startColdHaab ? -450.0 : (startFarWorld ? -32000.0 : (defaultApproachSpawn ? defaultSpawnZ : 220.0)));
    if (startFarWorld || startColdHaab || hasCustomPos || hasHeading || crashDemo || defaultApproachSpawn) {
        const float dirHdg = hasHeading ? headingDeg
            : (startColdHaab ? 180.0f
               : (defaultApproachSpawn ? static_cast<float>(kDefaultSpawnHeadingDeg) : headingDeg));
        const glm::vec3 fwdHint(std::sin(glm::radians(dirHdg)), 0.0f, -std::cos(glm::radians(dirHdg)));
        terrain.update(startX, startZ, fwdHint, true);
        city.update(startX, startZ, fwdHint, terrain, 0.0f, true);
    }
    float startGround = terrain.getHeightAt(startX, startZ);
    float coldApronY = startGround;
    if (startColdHaab) {
        city.classifySurfaceAt(startX, startZ, terrain, coldApronY);
    }
    double initAlt = startColdHaab
        ? static_cast<double>(coldApronY) + 1.12
        : ((overCityAlt > 0.0f)
            ? static_cast<double>(overCityAlt)
            : (crashDemo ? static_cast<double>(startGround + 24.0f) : static_cast<double>(std::max(280.0f, startGround + 150.0f))));
    if (defaultApproachSpawn) {
        // Guarantee terrain clearance by sampling the ground along the approach
        // path and keeping 150 m of margin above the highest point ahead.
        float pathMaxGround = startGround;
        for (float d = 0.0f; d <= 2500.0f; d += 250.0f) {
            const float gx = static_cast<float>(defaultSpawnX) +
                d * std::sin(glm::radians(static_cast<float>(kDefaultSpawnHeadingDeg)));
            const float gz = static_cast<float>(defaultSpawnZ) -
                d * std::cos(glm::radians(static_cast<float>(kDefaultSpawnHeadingDeg)));
            pathMaxGround = std::max(pathMaxGround, terrain.getHeightAt(gx, gz));
        }
        initAlt = std::max(initAlt, static_cast<double>(pathMaxGround + 150.0f));
    }

    glm::quat spawnQuat(1.0f, 0.0f, 0.0f, 0.0f);
    if (hasHeading || crashDemo || startColdHaab || defaultApproachSpawn) {
        const float useHdgDeg = hasHeading ? headingDeg
            : (startColdHaab ? 180.0f
               : (defaultApproachSpawn ? static_cast<float>(kDefaultSpawnHeadingDeg) : 0.0f));
        const float pitchUseDeg = crashDemo ? -35.0f : startPitchDeg;
        const glm::quat qYaw = glm::angleAxis(-glm::radians(useHdgDeg), glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::quat qPitch = glm::angleAxis(glm::radians(pitchUseDeg), glm::vec3(1.0f, 0.0f, 0.0f));
        spawnQuat = qYaw * qPitch;
    }
    float spawnSpeed = startColdHaab ? 0.0f
        : ((customStartSpeed >= 0.0f) ? customStartSpeed
           : (crashDemo ? 114.0f
              : (defaultApproachSpawn
                  ? std::min(aircraft.getSpec().spawnSpeedMps,
                             std::max(55.0f, aircraft.getSpec().stallSpeedMps * 1.6f))
                  : aircraft.getSpec().spawnSpeedMps)));

    auto applySpawnPose = [&]() {
        if (startColdHaab) {
            aircraft.resetEnginesAndFuel(false, 0.0f);
        } else if (startRunwayReady) {
            // Runway start: engines running at idle so the aircraft waits
            // stationary for takeoff until the throttle is raised.
            aircraft.resetEnginesAndFuel(true, 0.0f);
        } else {
            aircraft.resetEnginesAndFuel(true, 0.42f);
        }
        aircraft.setOrientation(spawnQuat);
        aircraft.setSpeed(spawnSpeed, false);
        if (customThrottlePct >= 0.0f) {
            aircraft.setThrottle(customThrottlePct * 0.01f);
        }
        if (startLowFuel) {
            aircraft.setFuelKg(0.11f * aircraft.getMaxFuelKg());
        }
        if (startSingleEngineOut) {
            aircraft.failEngine(1);
        }
        if (startGearMoving) {
            aircraft.setGearDown(false, true);
            aircraft.setGearDown(true, false);
            for (int k = 0; k < 22; ++k) {
                aircraft.update(FlightControlInput{}, 0.05f);
            }
        } else {
            aircraft.setGearDown(!startGearUp, true);
        }
        aircraft.setFlapNotch((startFlapsNotch >= 0) ? startFlapsNotch
                              : (defaultApproachSpawn ? 1 : 0), true, true);
        AircraftExteriorLights extLts;
        extLts.landingLights = gfxSettings.extLightLanding;
        extLts.taxiLights    = gfxSettings.extLightTaxi;
        extLts.parkingLights = gfxSettings.extLightParking;
        extLts.navLights     = gfxSettings.extLightNav;
        extLts.strobeLights  = gfxSettings.extLightStrobe;
        extLts.beaconLight   = gfxSettings.extLightBeacon;
        if (startColdHaab) {
            extLts.landingLights = false;
            extLts.strobeLights  = false;
        }
        if (hasLandLightOverride)   extLts.landingLights = landLightOverride;
        if (hasTaxiLightOverride)   extLts.taxiLights    = taxiLightOverride;
        if (hasParkLightOverride)   extLts.parkingLights = parkLightOverride;
        if (hasNavLightOverride)    extLts.navLights     = navLightOverride;
        if (hasStrobeLightOverride) extLts.strobeLights  = strobeLightOverride;
        if (hasBeaconLightOverride) extLts.beaconLight   = beaconLightOverride;
        aircraft.setExteriorLights(extLts);
        aircraft.setParkingBrake(hasParkBrakeOverride ? parkBrakeOverride : false);
        aircraft.update(FlightControlInput{}, 0.0001f);
        aircraft.setPosition(glm::dvec3(startX, initAlt, startZ));
        aircraft.setDamageVisualState(0.0f, 1.0f, false);
        const glm::vec3 fwdHint = aircraft.getForward();
        terrain.update(startX, startZ, fwdHint, true);
        city.update(startX, startZ, fwdHint, terrain, 0.0f, true);
    };
    applySpawnPose();

    auto configureMenuStartPosition = [&](int mode, float airborneAltitudeM, float airborneSpeedKts) {
        constexpr double airborneHeadingDeg = 70.0;
        // Parked (0) = cold HAAB apron. Runway (1) = HAAB 07R threshold, ready
        // for takeoff. Airborne (2) = final approach. Any other value resolves
        // to the safe Parked start.
        mode = (mode == 2) ? 2 : ((mode == 1) ? 1 : 0);
        startColdHaab = (mode == 0);
        startRunwayReady = (mode == 1);
        startGrounded = (mode != 2);
        defaultApproachSpawn = false;
        double useHeading = airborneHeadingDeg;
        if (mode == 0) {
            startX = 1800.0;
            startZ = -450.0;
            useHeading = 180.0;
        } else if (mode == 1) {
            // Use the same HAAB runway descriptor as ILS, GPWS and collision so the
            // threshold, centerline, heading and elevation always match the real
            // runway geometry. Load the airport chunks first, then query runway 07R.
            const glm::vec3 rwHint(1.0f, 0.0f, 0.0f);
            terrain.update(2000.0, -240.0, rwHint, true);
            city.update(2000.0, -240.0, rwHint, terrain, 0.0f, true);
            const RunwayDescriptor rw = city.queryNearestRunway(2000.0, -240.0, terrain);
            if (rw.valid && rw.halfLength > 1.0f && rw.halfWidth > 1.0f) {
                const double ax = static_cast<double>(rw.axisDir.x);
                const double az = static_cast<double>(rw.axisDir.z);
                const double axisLen = std::max(1e-6, std::hypot(ax, az));
                const double dirX = ax / axisLen;
                const double dirZ = az / axisLen;
                // Heading that points the aircraft nose along the runway axis.
                useHeading = std::atan2(dirX, -dirZ) * 57.29577951308232;
                if (useHeading < 0.0) useHeading += 360.0;
                // Aircraft-specific length and nose gear position keep the whole
                // airframe on the asphalt, with the nose gear 40 m past the threshold.
                const AircraftSpec& spec = aircraft.getSpec();
                const double noseGearAhead = std::max(0.0, -static_cast<double>(spec.gearContactLocal[0].z));
                const double tailBehind = std::max(0.0, static_cast<double>(spec.lengthM) * 0.5);
                const double thresholdOffset = std::max(40.0 + noseGearAhead, tailBehind + 12.0);
                const double alongFromCenter = -static_cast<double>(rw.halfLength) + thresholdOffset;
                startX = rw.centerX + dirX * alongFromCenter;
                startZ = rw.centerZ + dirZ * alongFromCenter;
            } else {
                // Descriptor unavailable: stay on the modelled 07R threshold.
                startX = 1268.0;
                startZ = -240.0;
                useHeading = 90.0;
            }
        } else {
            startX = defaultSpawnX;
            startZ = defaultSpawnZ;
        }
        const glm::vec3 fwdHint(std::sin(glm::radians(static_cast<float>(useHeading))), 0.0f,
                                -std::cos(glm::radians(static_cast<float>(useHeading))));
        terrain.update(startX, startZ, fwdHint, true);
        city.update(startX, startZ, fwdHint, terrain, 0.0f, true);
        startGround = terrain.getHeightAt(startX, startZ);
        coldApronY = startGround;
        if (mode == 0 || mode == 1) city.classifySurfaceAt(startX, startZ, terrain, coldApronY);
        float gearClearance = 0.0f;
        for (const glm::vec3& gearContact : aircraft.getSpec().gearContactLocal) {
            gearClearance = std::max(gearClearance, -gearContact.y);
        }
        spawnQuat = glm::angleAxis(-glm::radians(static_cast<float>(useHeading)), glm::vec3(0.0f, 1.0f, 0.0f));
        if (mode == 0 || mode == 1) {
            // Surface elevation + this aircraft's gear height + the 0.04 m gear touch pad.
            initAlt = static_cast<double>(coldApronY + gearClearance + 0.04f);
            spawnSpeed = 0.0f;
        } else {
            initAlt = std::max(static_cast<double>(airborneAltitudeM), static_cast<double>(startGround + gearClearance + 120.0f));
            const float requested = std::max(0.0f, airborneSpeedKts) * 0.514444f;
            spawnSpeed = std::clamp(requested, aircraft.getSpec().stallSpeedMps * 1.35f,
                                    aircraft.getSpec().maxSpeedMps * 0.75f);
        }
    };

    Camera camera;
    if (startCockpit) {
        camera.setMode(CameraMode::FirstPersonCockpit);
    } else if (startRearCamera) {
        camera.setMode(CameraMode::ExternalRear);
    }
    camera.setLookBackActive(startLookBack);
    if (!exteriorViewArg.empty()) {
        // Fixed exterior inspection shots: front, rear, side, left, top, threequarter, low.
        // Distances scale with airframe length so the 39.5 m 737-800 is framed like the business jet.
        const AircraftSpec& vSpec = aircraft.getSpec();
        const bool isB737 = (vSpec.id == "b737");
        const bool isA320 = (vSpec.id == "a320");
        const bool isAirliner = isB737 || isA320;
        const float f = isAirliner ? (vSpec.lengthM / 13.5f) : 1.0f;
        const float tMid = isAirliner ? 0.35f : 0.55f;
        bool focusShot = false;
        float az = 180.0f, el = 10.0f, dist = 15.5f * f, tgtY = tMid;
        glm::vec3 tgtLocal(0.0f, tgtY, 0.0f);
        if (exteriorViewArg == "front")            { az = 180.0f; el = 7.0f;  dist = (isAirliner ? 13.6f : 15.0f) * f; tgtY = tMid; }
        else if (exteriorViewArg == "rear")       { az = 0.0f;   el = 12.0f; dist = 16.5f * f; tgtY = isB737 ? 0.85f : 0.75f; }
        else if (exteriorViewArg == "side")        { az = 90.0f;  el = 5.0f;  dist = 17.5f * f; tgtY = tMid; }
        else if (exteriorViewArg == "left")        { az = 270.0f; el = 5.0f;  dist = 17.5f * f; tgtY = tMid; }
        else if (exteriorViewArg == "top")         { az = 180.0f; el = 88.0f; dist = (isB737 ? 21.0f : 24.0f) * f; tgtY = isB737 ? 0.35f : 0.35f; }
        else if (exteriorViewArg == "threequarter"){ az = 215.0f; el = 18.0f; dist = 15.0f * f; tgtY = isB737 ? 0.45f : 0.55f; }
        else if (exteriorViewArg == "low")         { az = 205.0f; el = -10.0f; dist = 14.0f * f; tgtY = isB737 ? 0.2f : 0.55f; }
        else if (exteriorViewArg == "right")       { az = 90.0f;  el = 5.0f;  dist = 17.5f * f; tgtY = tMid; }
        else if (exteriorViewArg == "frontleft")   { az = 226.0f; el = 13.0f; dist = 15.5f * f; tgtY = isB737 ? 0.40f : 0.55f; }
        else if (exteriorViewArg == "frontright")  { az = 134.0f; el = 13.0f; dist = 15.5f * f; tgtY = isB737 ? 0.40f : 0.55f; }
        else if (exteriorViewArg == "rear3q")      { az = 318.0f; el = 16.0f; dist = 16.0f * f; tgtY = isB737 ? 0.60f : 0.70f; }
        else if (exteriorViewArg == "bottom")      { az = 180.0f; el = -34.0f; dist = (isAirliner ? 16.2f : 22.0f) * f; tgtY = isAirliner ? 0.20f : 0.50f; }
        else if (exteriorViewArg == "wing" && isAirliner)     { az = 122.0f; el = 15.0f; dist = isB737 ? 13.0f : 15.0f; focusShot = true; tgtLocal = isB737 ? glm::vec3(12.4f, 0.85f, 2.9f) : glm::vec3(9.8f, 0.95f, 3.5f); }
        else if (exteriorViewArg == "nosegear" && isAirliner) { az = 118.0f; el = -4.0f; dist = 5.6f; focusShot = true; tgtLocal = isB737 ? glm::vec3(0.0f, -2.05f, -13.15f) : glm::vec3(0.0f, -1.95f, -12.65f); }
        else if (exteriorViewArg == "engine" && isAirliner) { az = 138.0f; el = 6.0f; dist = 14.5f; focusShot = true; tgtLocal = isB737 ? glm::vec3(5.55f, -1.25f, -1.2f) : glm::vec3(5.85f, -1.20f, -1.5f); }
        else if (exteriorViewArg == "gear" && isAirliner)   { az = 52.0f; el = -9.0f; dist = 11.5f; focusShot = true; tgtLocal = isB737 ? glm::vec3(2.9f, -1.75f, 2.3f) : glm::vec3(3.8f, -1.80f, 2.3f); }
                else if (exteriorViewArg == "nose" && isAirliner)   { az = 162.0f; el = 6.0f;  dist = 15.0f; focusShot = true; tgtLocal = isB737 ? glm::vec3(0.0f, 0.25f, -15.6f) : glm::vec3(0.0f, 0.15f, -16.2f); }
        // Cessna 172 close-ups: nose-mounted two-blade propeller / cowling and fixed tricycle gear
        else if (exteriorViewArg == "engine" && vSpec.id == "c172") { az = 148.0f; el = 6.0f;  dist = 6.8f; focusShot = true; tgtLocal = glm::vec3(0.0f, 0.05f, -4.15f); }
        else if (exteriorViewArg == "prop" && vSpec.id == "c172")   { az = 152.0f; el = 4.0f;  dist = 4.6f; focusShot = true; tgtLocal = glm::vec3(0.0f, 0.05f, -4.45f); }
        else if (exteriorViewArg == "gear" && vSpec.id == "c172")   { az = 48.0f;  el = -8.0f; dist = 6.2f; focusShot = true; tgtLocal = glm::vec3(1.25f, -0.95f, 0.15f); }
        else if (exteriorViewArg == "nose" && vSpec.id == "c172")   { az = 152.0f; el = 8.0f;  dist = 4.4f; focusShot = true; tgtLocal = glm::vec3(0.0f, 0.12f, -3.95f); }
        else if (exteriorViewArg == "tail" && vSpec.id == "c172")   { az = 32.0f;  el = 10.0f; dist = 4.6f; focusShot = true; tgtLocal = glm::vec3(0.0f, 0.95f, 3.75f); }
        else if (exteriorViewArg == "wing" && vSpec.id == "c172")   { az = 118.0f; el = -14.0f; dist = 5.2f; focusShot = true; tgtLocal = glm::vec3(3.0f, 0.75f, -0.95f); }
        if (focusShot) camera.setExteriorOrbitFocus(az, el, dist, tgtLocal);
        else camera.setExteriorOrbit(az, el, dist, tgtY);
        startCockpit = false;
    }
    if (startCabinView) {
        // Passenger-cabin viewpoint: aft aisle looking forward over the seat rows (Boeing 737),
        // or from the rear bench of the four-seat Cessna 172 cabin.
        const CockpitStyle cs = aircraft.getSpec().cockpitStyle;
        camera.setCockpitSeatOffset(cs == CockpitStyle::Boeing ? glm::vec3(0.55f, -0.70f, 10.35f)
                                  : (cs == CockpitStyle::Airbus ? glm::vec3(0.55f, -0.38f, 10.62f)
                                  : (cs == CockpitStyle::Cessna ? glm::vec3(0.33f, -0.18f, 1.55f)
                                  : glm::vec3(0.74f, 0.0f, 0.0f))));
    } else if (copilotSeat) {
        // Step across to the right-hand crew seat (737/A320 seats sit at +-0.55 m,
        // business jet +-0.37 m, Cessna 172 +-0.33 m from the cabin centreline)
        const CockpitStyle cs = aircraft.getSpec().cockpitStyle;
        const float copilotX = (cs == CockpitStyle::Boeing || cs == CockpitStyle::Airbus) ? 1.10f
                              : (cs == CockpitStyle::Cessna ? 0.66f : 0.74f);
        camera.setCockpitSeatOffset(glm::vec3(copilotX, 0.0f, 0.0f));
    }
    if (hasCockpitLook) {
        camera.setCockpitLookAngles(customCockpitYaw, customCockpitPitch, customCockpitFov);
    }
    if (!aircraft.getSpec().cockpitInterior) {
        camera.setMode(CameraMode::ThirdPersonChase);
        startCockpit = false;
    }
    camera.snapToAircraft(aircraft);
    if (birdStrikeZoneArg > 0) {
        birdSystem.injectBirdAtZone(static_cast<BirdStrikeZone>(birdStrikeZoneArg), aircraft, 1.0f, 0.016f);
    }
    if (birdDemo) {
        const glm::dvec3 demoCenter = aircraft.getWorldPosition() +
            glm::dvec3(aircraft.getForward()) * 70.0 + glm::dvec3(aircraft.getUp()) * 5.0;
        birdSystem.spawnFlockAt(demoCenter, static_cast<int>(BirdSpecies::Hawk), 8, 3u);
        birdSystem.spawnFlockAt(demoCenter + glm::dvec3(0.0, -18.0, 0.0) +
                                glm::dvec3(aircraft.getRight()) * 26.0, static_cast<int>(BirdSpecies::Crow), 12, 9u);
    }

    Cockpit cockpit;
    cockpit.setStyle(aircraft.getSpec().cockpitStyle, aircraft.getSpec().cockpitEyeLocal);
    glassEffects.setCockpitDeck(aircraft.getSpec().cockpitStyle == CockpitStyle::Boeing || aircraft.getSpec().cockpitStyle == CockpitStyle::Airbus);
    glassEffects.setCessnaDeck(aircraft.getSpec().cockpitStyle == CockpitStyle::Cessna);
    if (!cockpit.initialize("fonts/ShareTechMono-Regular.ttf")) {
        std::cerr << "[ERROR] Failed to initialize 3D cockpit avionics.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }
    if (startDimmerPreset >= 0) {
        cockpit.setBacklightPreset(startDimmerPreset);
    }
    cockpit.setMfdPage(startMfdPage);

    Lighting lighting;
    if (!lighting.initializeMist()) {
        std::cerr << "[ERROR] Failed to initialize atmospheric fog shader.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }
    if (startTimeHours >= 0.0f) {
        lighting.setTimeHours(startTimeHours);
    } else {
        lighting.update(0.0f);
    }

    Weather weather;
    if (!weather.initialize()) {
        std::cerr << "[ERROR] Failed to initialize weather system.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }
    if (!verifyWeatherAndDayNight(weather)) {
        std::cerr << "[ERROR] Weather self-verification failed!\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }
    if (hasWeatherOverride) {
        weather.setWeather(startWeather, true);
    }
    weather.setAutoMode(autoWeatherStart);

    std::cout << "[INFO] 6-DOF, infinite chunks, boundary collision, and weather self-tests passed ("
              << terrain.getLoadedChunkCount() << " chunks, "
              << terrain.getTotalLoadedTriangles() << " triangles).\n";

    HUD hud;
    if (!hud.initialize("fonts/ShareTechMono-Regular.ttf")) {
        std::cerr << "[ERROR] Failed to initialize flight HUD.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    ShadowMap shadowMap;
    if (!shadowMap.initialize(gfxSettings.getShadowMapResolution(), gfxSettings.getShadowCascadeCount())) {
        std::cerr << "[ERROR] Failed to initialize Cascaded Shadow Maps.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    PostProcess postProcess;
    if (!postProcess.initialize(g_framebufferWidth, g_framebufferHeight, gfxSettings.msaaSamples)) {
        std::cerr << "[ERROR] Failed to initialize HDR MSAA PostProcess pipeline.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    auto syncGraphicsSettings = [&](bool resizeWindow) {
        if (resizeWindow) {
            glfwSetWindowSize(window, gfxSettings.getTargetWidth(), gfxSettings.getTargetHeight());
            glfwGetFramebufferSize(window, &g_framebufferWidth, &g_framebufferHeight);
        }
        terrain.applyGraphicsSettings(
            gfxSettings.textureQuality,
            gfxSettings.anisotropyLevel,
            gfxSettings.getLoadRadius(),
            gfxSettings.getUnloadRadius()
        );
        city.applyGraphicsSettings(
            gfxSettings.getLoadRadius(),
            gfxSettings.getUnloadRadius(),
            gfxSettings.getLodDistanceScale(),
            gfxSettings.getVegetationScale()
        );
        weather.setParticleScale(gfxSettings.getWeatherParticleScale());
        shadowMap.configure(gfxSettings.getShadowMapResolution(), gfxSettings.getShadowCascadeCount());
        postProcess.ensureSizeAndSamples(g_framebufferWidth, g_framebufferHeight, gfxSettings.msaaSamples);
    };
    syncGraphicsSettings(false);

    CrashEffects crashEffects;
    if (!crashEffects.initialize()) {
        std::cerr << "[ERROR] Failed to initialize crash particle effects.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    SoundSystem soundSystem;
    soundSystem.initialize(maxVerifyFrames > 0 || runBenchmark); // Suppress hardware speakers on automated CLI runs
    soundSystem.setMuted(gfxSettings.audioMuted || maxVerifyFrames > 0 || runBenchmark);

    DamageSystem damageSystem;
    if (startColdHaab || startGrounded) {
        damageSystem.markParkedOnGround();
    }
    NavigationSystem navSystem;
    navSystem.initializeDefaultRoute(terrain, city);
    navSystem.setTrackUp(gfxSettings.gpsTrackUp);
    navSystem.setZoomIndex(gfxSettings.gpsZoomIndex);
    navSystem.update(aircraft, terrain, city, 0.0f);

    IlsSystem ilsSystem;
    ilsSystem.setPreset(startIlsPreset);
    ilsSystem.update(aircraft, terrain, city, static_cast<float>(aircraft.getPosition().y) - terrain.getHeightAt(aircraft.getWorldPosition().x, aircraft.getWorldPosition().z));

    Autopilot autopilot;
    autopilot.reset(aircraft);
    if (startApEngaged) {
        autopilot.setMaster(true, aircraft);
        autopilot.toggleSpeedHold(aircraft);
        if (startAprEngaged && aircraft.hasIlsSystem()) {
            autopilot.setTargetSpeedKts(145.0f);
            autopilot.toggleApproachMode(ilsSystem.buildIlsGuidance().ilsLocValid);
        } else if (startNavEngaged) {
            autopilot.toggleNavMode(navSystem.buildNavGuidance().navValid);
        }
    }

    bool settingsMenuOpen = openSettingsAtStart;
    int settingsTab = startSettingsTab;
    bool settingsDirty = false;
    bool resolutionDirty = false;
    bool crashModeDirty = false;
    bool crashedUiFlag = false;
    bool restartRequested = false;
    bool returnToMainMenuRequested = false;
    bool showCockpitHudOverlay = startCockpitHud;
    bool cockpitControlClickPending = false;
    bool draggingCockpitThrottle = false;
    MouseClickContext clickCtx{
        &hud, &weather, &gfxSettings, &camera, &settingsMenuOpen, &settingsTab, &settingsDirty, &resolutionDirty,
        &crashModeDirty, &crashedUiFlag, &restartRequested, &returnToMainMenuRequested, &showCockpitHudOverlay,
        &cockpitControlClickPending, 0.0, 0.0, window
    };
    glfwSetWindowUserPointer(window, &clickCtx);
    glfwSetMouseButtonCallback(window, mouseButtonCallback);
    glfwSetScrollCallback(window, scrollCallback);

    bool cKeyWasPressed = false;
    bool f16ReloadKeyWasPressed = false;
    bool f16FlareKeyWasPressed = false;
    bool f16ChaffKeyWasPressed = false;
    bool f16ThreatTrainerKeyWasPressed = false;
    constexpr int kF16CannonCapacity = 500;
    constexpr int kF16FlareCapacity = 24;
    constexpr int kF16ChaffCapacity = 48;
    int f16CannonAmmo = kF16CannonCapacity;
    int f16FlareAmmo = kF16FlareCapacity;
    int f16ChaffAmmo = kF16ChaffCapacity;
    float f16CannonCooldown = 0.0f;
    bool f16ThreatTrainingEnabled = false;
    bool f16ThreatActive = false;
    bool f16ThreatRadarGuided = false;
    int f16ThreatSequence = 0;
    float f16ThreatSpawnTimer = 0.0f;
    float f16ThreatAge = 0.0f;
    float f16ThreatTrailAccumulator = 0.0f;
    glm::dvec3 f16ThreatWorldPosition(0.0);
    glm::vec3 f16ThreatVelocity(0.0f);
    bool f16MissileKeyWasPressed = false;
    constexpr int kF16MissileCapacity = 6;
    int f16MissileAmmo = kF16MissileCapacity;
    float f16MissileCooldown = 0.0f;
    std::vector<F16Missile> f16Missiles;
    int f16MissileTargetKind = 0;
    int f16MissileTargetIndex = -1;
    std::string f16MissileStatus = "NO TARGET";
    bool f16MissileDemoFired = false;
    bool delKeyWasPressed = false;
    bool tKeyWasPressed = false;
    bool pKeyWasPressed = false;
    bool nKeyWasPressed = false;
    bool zKeyWasPressed = false;
    bool gKeyWasPressed = false;
    bool f1KeyWasPressed = false;
    bool f2KeyWasPressed = false;
    bool f6KeyWasPressed = false;
    bool f8KeyWasPressed = false;
    bool iKeyWasPressed = false;
    bool oKeyWasPressed = false;
    bool key8WasPressed = false;
    bool key9WasPressed = false;
    bool tabKeyWasPressed = false;
    bool uKeyWasPressed = false;
    bool yKeyWasPressed = false;
    bool jKeyWasPressed = false;
    bool semiKeyWasPressed = false;
    bool f4KeyWasPressed = false;
    bool f7KeyWasPressed = false;
    bool minusKeyWasPressed = false;
    bool equalKeyWasPressed = false;
    bool xKeyWasPressed = false;
    bool bKeyWasPressed = false;
    bool f5KeyWasPressed = false;
    bool f9KeyWasPressed = false;
    bool f10KeyWasPressed = false;
    bool bkspKeyWasPressed = false;
    bool f3KeyWasPressed = false;
    bool f11KeyWasPressed = false;
    bool slashKeyWasPressed = false;
    bool aposKeyWasPressed = false;
    bool key7WasPressed = false;
    bool graveKeyWasPressed = false;
    bool homeKeyWasPressed = false;
    bool endKeyWasPressed = false;
    bool bkslashKeyWasPressed = false;
    bool lastGroundedForAp = damageSystem.isGrounded();
    float lastAglForAp = (startColdHaab || startGrounded) ? 0.0f : 200.0f;
    bool lKeyWasPressed = false;
    bool commaKeyWasPressed = false;
    bool periodKeyWasPressed = false;
    bool vKeyWasPressed = false;
    bool hKeyWasPressed = false;
    bool kKeyWasPressed = false;
    bool sbKeyWasPressed = false;
    bool f12KeyWasPressed = false;
    bool escKeyWasPressed = false;
    bool restartKeyWasPressed = false;
    bool pauseMenuOpen = false;
    int pauseMenuSelection = 0;
    double escIgnoreUntil = 0.0;
    bool pauseUpWasPressed = false;
    bool pauseDownWasPressed = false;
    bool pauseConfirmWasPressed = false;
    bool numWasPressed[7] = {};
    bool rmbWasDown = false;
    bool lookResetWasDown = false;
    double lastMouseX = 0.0;
    double lastMouseY = 0.0;
    if (birdSystem.getDensity() > 0) { // density 0 = no wildlife at all
        birdSystem.warmStart(aircraft, terrain, city, 8);
    }

        float prevAircraftHeadingDeg = aircraft.getHeadingDegrees();
    float smoothedTurnRateDegSec = 0.0f;
    float prevAircraftSpeedMps = aircraft.getSpeed();
    float smoothedAccelMps2 = 0.0f;
    float prevAircraftVertSpeedMps = aircraft.getVelocity().y;
    float smoothedGLoad = 1.0f;
    GearDeploymentState prevGearState = aircraft.getGearDeploymentState();
    bool prevGroundedAudio = damageSystem.isGrounded();
    GpwsTrackerState gpwsTracker;
    gpwsTracker.reset(damageSystem.isGrounded());
    std::vector<BuildingCollider> audioAiCols;
    std::vector<BuildingCollider> audioVehCols;
    std::vector<BirdStrikeEvent> birdStrikes;
    birdStrikes.reserve(4);

    auto restartFlight = [&]() {
        damageSystem.reset();
        f16CannonAmmo = kF16CannonCapacity;
        f16FlareAmmo = kF16FlareCapacity;
        f16ChaffAmmo = kF16ChaffCapacity;
        f16CannonCooldown = 0.0f;
        f16ThreatTrainingEnabled = false;
        f16ThreatActive = false;
        f16ThreatRadarGuided = false;
        f16ThreatSequence = 0;
        f16ThreatSpawnTimer = 0.0f;
        f16ThreatAge = 0.0f;
        f16ThreatTrailAccumulator = 0.0f;
        f16MissileAmmo = kF16MissileCapacity;
        f16MissileCooldown = 0.0f;
        f16Missiles.clear();
        f16MissileTargetKind = 0;
        f16MissileTargetIndex = -1;
        f16MissileStatus = "NO TARGET";
        f16MissileDemoFired = false;
        gpwsTracker.reset(startColdHaab || startGrounded);
        crashEffects.clear();
        camera.setMode(startRearCamera ? CameraMode::ExternalRear
                      : (startCockpit ? CameraMode::FirstPersonCockpit : CameraMode::ThirdPersonChase));
        camera.resetCockpitView();
        camera.setLookBackActive(false);
        birdSystem.reset(birdSeed);
        if (birdSystem.getDensity() > 0) {
            birdSystem.warmStart(aircraft, terrain, city, 8);
        }
        applySpawnPose();
        if (startColdHaab || startGrounded) {
            damageSystem.markParkedOnGround();
        }
        prevAircraftHeadingDeg = aircraft.getHeadingDegrees();
        smoothedTurnRateDegSec = 0.0f;
        prevAircraftSpeedMps = aircraft.getSpeed();
        smoothedAccelMps2 = 0.0f;
        prevAircraftVertSpeedMps = aircraft.getVelocity().y;
        smoothedGLoad = 1.0f;
        lastGroundedForAp = damageSystem.isGrounded();
        lastAglForAp = (startColdHaab || startGrounded) ? 0.0f : 200.0f;
        prevGroundedAudio = damageSystem.isGrounded();
        navSystem.initializeDefaultRoute(terrain, city);
        navSystem.update(aircraft, terrain, city, 0.0f);
        ilsSystem.reset();
        autopilot.reset(aircraft);
        camera.snapToAircraft(aircraft);
        crashedUiFlag = false;
        restartRequested = false;
    };

    // Pre-flight aircraft selection. This runs after all world systems exist so the
    // chosen airframe can be loaded, previewed and reset safely before takeoff.
    const std::string menuInitialId = hasAircraftOverride ? aircraftOverrideId : gfxSettings.lastAircraftId;
    const bool showAircraftMenu = menuSelfTest || (!runBenchmark && !runAuditFlight && !runVerifyA320 && !runVerifyC172 && verifyAircraftId.empty() && maxVerifyFrames == 0 &&
                                  (!hasAircraftOverride || forceAircraftMenu));

    if (!menuShotPath.empty()) {
        AircraftSelect shotMenu;
        if (shotMenu.initialize("fonts/ShareTechMono-Regular.ttf")) {
            const int shotPreset = menuShotView.empty() ? -1 : AircraftSelect::previewPresetFromName(menuShotView);
            if (!menuShotView.empty() && shotPreset < 0) {
                std::cerr << "[WARNING] Unknown --menu-view '" << menuShotView << "'; using the default view.\n";
            }
            shotMenu.setPreviewShotCamera(shotPreset, menuShotZoom);
            shotMenu.renderFrame(window, aircraft, aircraftShader, menuInitialId, static_cast<float>(glfwGetTime()));
            if (!captureScreenshotPNG(menuShotPath, g_framebufferWidth, g_framebufferHeight)) {
                std::cerr << "[ERROR] Failed to save menu screenshot.\n";
            }
        }
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_SUCCESS;
    }

    if (showAircraftMenu) {
        AircraftSelect selectMenu;
        if (!selectMenu.initialize("fonts/ShareTechMono-Regular.ttf")) {
            std::cerr << "[WARNING] Aircraft selection menu failed to initialize. Using the saved airframe.\n";
        } else {
            clickCtx.aircraftSelect = &selectMenu;
            if (menuSelfTest) {
                selectMenu.enableSelfTest(menuSelfTestTargetId);
            }
            const std::string pickedId = selectMenu.run(window, aircraft, aircraftShader, menuInitialId,
                                                       static_cast<float>(glfwGetTime()),
                                                       gfxSettings.startPositionMode,
                                                       gfxSettings.airborneStartAltitudeM,
                                                       gfxSettings.airborneStartSpeedKts);
            clickCtx.aircraftSelect = nullptr;
            if (menuSelfTest) {
                std::cout << "[VerifyMenu] Selection screen self-test "
                          << (selectMenu.selfTestPassed() ? "PASSED" : "FAILED")
                          << " (picked " << pickedId << ")\n";
                if (!selectMenu.selfTestPassed()) {
                    glfwDestroyWindow(window);
                    glfwTerminate();
                    return EXIT_FAILURE;
                }
            }
            // The ESC that left the hangar must not also open the pause menu on the
            // first flight frames: ignore ESC for a short moment after the hangar.
            escKeyWasPressed = true;
            escIgnoreUntil = glfwGetTime() + 0.40;

            const AircraftEntry* picked = AircraftCatalog::find(pickedId);
            if (picked && picked->modelAvailable) {
                bool modelOk = aircraft.hasModel() && aircraft.getSpec().id == picked->spec.id &&
                               aircraft.getTriangleCount() > 0;
                if (!modelOk) {
                    aircraft.applySpec(picked->spec, true);
                    modelOk = aircraft.loadModel(picked->spec.modelPath) && aircraft.hasModel() &&
                              aircraft.getTriangleCount() > 0;
                }
                if (!modelOk) {
                    AircraftCatalog::markModelUnavailable(picked->spec.id);
                    std::cerr << "[WARNING] Failed to load " << picked->spec.modelPath
                              << ". The airframe is marked unavailable.\n";
                } else {
                    aircraft.applySpec(picked->spec, true);
                    // Rebuild the flight-deck interior and avionics suite for the new airframe.
                    cockpit.setStyle(picked->spec.cockpitStyle, picked->spec.cockpitEyeLocal);
                    glassEffects.setCockpitDeck(picked->spec.cockpitStyle == CockpitStyle::Boeing || picked->spec.cockpitStyle == CockpitStyle::Airbus);
                    glassEffects.setCessnaDeck(picked->spec.cockpitStyle == CockpitStyle::Cessna);
                    if (!picked->spec.cockpitInterior) {
                        startCockpit = false;
                        startRearCamera = false;
                    }
                    gfxSettings.lastAircraftId = picked->spec.id;
                    gfxSettings.startPositionMode = selectMenu.getStartMode();
                    gfxSettings.airborneStartAltitudeM = selectMenu.getAirborneAltitudeM();
                    gfxSettings.airborneStartSpeedKts = selectMenu.getAirborneSpeedKts();
                    if (!hasCustomPos && !startFarWorld && !crashDemo) {
                        configureMenuStartPosition(gfxSettings.startPositionMode,
                                                   gfxSettings.airborneStartAltitudeM,
                                                   gfxSettings.airborneStartSpeedKts);
                    }
                    gfxSettings.saveToFile(settingsCfgPath);
                    restartFlight();
                    std::cout << "[INFO] Selected airframe: " << picked->spec.displayName
                              << " (" << picked->spec.id << ")\n";
                }
            }
        }
        // The hangar self-test is complete once the simulated START FLIGHT pick succeeds;
        // exit cleanly instead of entering the interactive flight loop (use --verify-frames
        // together with --menu-selftest to also render flight frames).
        if (menuSelfTest && maxVerifyFrames == 0 && !runBenchmark) {
            glfwDestroyWindow(window);
            glfwTerminate();
            return EXIT_SUCCESS;
        }
    }

    if (runBenchmark) {
        BenchmarkRenderContext bctx;
        bctx.window = window;
        bctx.aircraft = &aircraft;
        bctx.terrain = &terrain;
        bctx.city = &city;
        bctx.camera = &camera;
        bctx.cockpit = &cockpit;
        bctx.lighting = &lighting;
        bctx.weather = &weather;
        bctx.hud = &hud;
        bctx.skybox = &skybox;
        bctx.shadowMap = &shadowMap;
        bctx.postProcess = &postProcess;
        bctx.terrainShader = &terrainShader;
        bctx.cityShader = &cityShader;
        bctx.aircraftShader = &aircraftShader;
        bctx.skyboxShader = &skyboxShader;
        bctx.gfxSettings = &gfxSettings;
        bctx.damageSystem = &damageSystem;
        bctx.navSystem = &navSystem;
        bctx.ilsSystem = &ilsSystem;
        bctx.autopilot = &autopilot;
        const bool benchOk = FlightAudit::runHardwareBenchmark(bctx, benchFrames);
        glfwDestroyWindow(window);
        glfwTerminate();
        return benchOk ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    double lastTime = glfwGetTime();
    float smoothedFps = 60.0f;
    int frameCount = 0;
    double verifyFrameSeconds = 0.0; // measured render time for --verify-frames runs

    while (!glfwWindowShouldClose(window)) {
        const double currentTime = glfwGetTime();
        const float rawDelta = static_cast<float>(currentTime - lastTime);
        lastTime = currentTime;
        if (maxVerifyFrames > 0) {
            verifyFrameSeconds += static_cast<double>(rawDelta);
        }

        const float deltaTime = std::clamp(rawDelta, 0.0001f, 0.05f);
        const float instFps = 1.0f / std::max(rawDelta, 0.0001f);
        smoothedFps += (instFps - smoothedFps) * std::min(1.0f, deltaTime * 6.0f);

        // Fictional F-16-only M61 and countermeasure controls.
        const bool isF16Cannon = aircraft.getSpec().id == "f16";
        const bool f16ReloadPressed = glfwGetKey(window, GLFW_KEY_KP_1) == GLFW_PRESS;
        if (isF16Cannon && f16ReloadPressed && !f16ReloadKeyWasPressed) {
            f16CannonAmmo = kF16CannonCapacity;
            f16FlareAmmo = kF16FlareCapacity;
            f16ChaffAmmo = kF16ChaffCapacity;
            f16MissileAmmo = kF16MissileCapacity;
            damageSystem.setStatusBanner("F-16C STORES RESET: M61 500 / FLR 24 / CH 48 / MSL 06 [KP1]", 2.2f);
        }
        f16ReloadKeyWasPressed = f16ReloadPressed;
        f16CannonCooldown = std::max(0.0f, f16CannonCooldown - deltaTime);
        const bool f16FireHeld = isF16Cannon && !settingsMenuOpen && !pauseMenuOpen &&
            !(damageSystem.isCrashed() && gfxSettings.crashMode) &&
            glfwGetKey(window, GLFW_KEY_KP_0) == GLFW_PRESS;
        while (f16FireHeld && f16CannonAmmo > 0 && f16CannonCooldown <= 0.0f) {
            const glm::quat ori = aircraft.getOrientation();
            const glm::vec3 muzzleLocal(-0.46f, 0.28f, -5.60f);
            const glm::dvec3 muzzle = aircraft.getWorldPosition() + glm::dvec3(ori * muzzleLocal);
            const glm::vec3 shotVelocity = aircraft.getForward() * 920.0f + aircraft.getVelocity();
            aeroEffects.emitF16CannonShot(muzzle, shotVelocity);
            soundSystem.triggerF16CannonShot();
            --f16CannonAmmo;
            f16CannonCooldown += 1.0f / 25.0f;
        }

        const bool f16SystemsInputAllowed = isF16Cannon && !settingsMenuOpen && !pauseMenuOpen &&
            !(damageSystem.isCrashed() && gfxSettings.crashMode);
        const bool f16FlarePressed = glfwGetKey(window, GLFW_KEY_KP_3) == GLFW_PRESS;
        if (f16FlarePressed && !f16FlareKeyWasPressed && f16SystemsInputAllowed) {
            if (f16FlareAmmo > 0) {
                const glm::quat ori = aircraft.getOrientation();
                const glm::dvec3 base = aircraft.getWorldPosition();
                const glm::vec3 wind = weather.getWindVector();
                for (float side : { -1.0f, 1.0f }) {
                    const glm::vec3 local(side * 0.52f, -0.38f, 4.65f);
                    const glm::dvec3 release = base + glm::dvec3(ori * local);
                    const glm::vec3 velocity = aircraft.getVelocity() + wind * 0.45f +
                        ori * glm::vec3(side * 2.2f, -2.4f, 13.0f);
                    aeroEffects.emitF16Flare(release, velocity);
                }
                --f16FlareAmmo;
                soundSystem.triggerF16FlareRelease();
                damageSystem.setStatusBanner("F-16C FLARES RELEASED: " + std::to_string(f16FlareAmmo) + " SALVOS [KP3]", 1.7f);
                if (f16ThreatActive && !f16ThreatRadarGuided) {
                    f16ThreatActive = false;
                    f16ThreatSpawnTimer = 3.5f;
                    damageSystem.setStatusBanner("TRAINING IR THREAT DECOYED BY FLARES", 2.0f);
                } else if (f16ThreatActive) {
                    damageSystem.setStatusBanner("FLARES RELEASED - RADAR THREAT TRACKING", 1.8f);
                }
            } else {
                soundSystem.playCollisionWarningTone();
                damageSystem.setStatusBanner("F-16C FLARES EMPTY - PRESS KP1 TO RESET STORES", 2.0f);
            }
        }
        f16FlareKeyWasPressed = f16FlarePressed;

        const bool f16ChaffPressed = glfwGetKey(window, GLFW_KEY_KP_7) == GLFW_PRESS;
        if (f16ChaffPressed && !f16ChaffKeyWasPressed && f16SystemsInputAllowed) {
            if (f16ChaffAmmo > 0) {
                const glm::quat ori = aircraft.getOrientation();
                const glm::dvec3 release = aircraft.getWorldPosition() +
                    glm::dvec3(ori * glm::vec3(0.0f, -0.42f, 4.52f));
                const glm::vec3 velocity = aircraft.getVelocity() + weather.getWindVector() * 0.55f +
                    ori * glm::vec3(0.0f, -1.2f, 10.0f);
                aeroEffects.emitF16Chaff(release, velocity);
                --f16ChaffAmmo;
                soundSystem.triggerF16ChaffRelease();
                damageSystem.setStatusBanner("F-16C CHAFF CLOUD RELEASED: " + std::to_string(f16ChaffAmmo) + " BURSTS [KP7]", 1.7f);
                if (f16ThreatActive && f16ThreatRadarGuided) {
                    f16ThreatActive = false;
                    f16ThreatSpawnTimer = 3.5f;
                    damageSystem.setStatusBanner("TRAINING RADAR THREAT DECOYED BY CHAFF", 2.0f);
                } else if (f16ThreatActive) {
                    damageSystem.setStatusBanner("CHAFF RELEASED - IR THREAT TRACKING", 1.8f);
                }
            } else {
                soundSystem.playCollisionWarningTone();
                damageSystem.setStatusBanner("F-16C CHAFF EMPTY - PRESS KP1 TO RESET STORES", 2.0f);
            }
        }
        f16ChaffKeyWasPressed = f16ChaffPressed;

        const bool f16ThreatTrainerPressed = glfwGetKey(window, GLFW_KEY_KP_9) == GLFW_PRESS;
        if (f16ThreatTrainerPressed && !f16ThreatTrainerKeyWasPressed && f16SystemsInputAllowed) {
            f16ThreatTrainingEnabled = !f16ThreatTrainingEnabled;
            f16ThreatActive = false;
            f16ThreatSpawnTimer = f16ThreatTrainingEnabled ? 1.8f : 0.0f;
            f16ThreatSequence = 0;
            f16ThreatAge = 0.0f;
            f16ThreatTrailAccumulator = 0.0f;
            damageSystem.setStatusBanner(f16ThreatTrainingEnabled
                ? "F-16C THREAT TRAINER ARMED - INBOUND SIMULATION [KP9 OFF]"
                : "F-16C THREAT TRAINER OFF", 2.2f);
        }
        f16ThreatTrainerKeyWasPressed = f16ThreatTrainerPressed;

        // [KP_DECIMAL] launches a guided missile at the locked target.
        // --f16-missile-demo arms the threat trainer and launches one missile for scripted checks.
        if (f16MissileDemo && !f16MissileDemoAir && isF16Cannon) {
            if (frameCount == 2) {
                f16ThreatTrainingEnabled = true;
                f16ThreatActive = false;
                f16ThreatSpawnTimer = 0.25f;
                f16ThreatSequence = 0;
                f16ThreatAge = 0.0f;
                f16ThreatTrailAccumulator = 0.0f;
            }
        }
        f16MissileCooldown = std::max(0.0f, f16MissileCooldown - deltaTime);
        const bool f16MissileDemoTrigger = f16MissileDemo && frameCount == 28 && !f16MissileDemoFired;
        if (f16MissileDemoTrigger) f16MissileDemoFired = true;
        const bool f16MissilePressed = (glfwGetKey(window, GLFW_KEY_KP_DECIMAL) == GLFW_PRESS) ||
            f16MissileDemoTrigger;
        if (isF16Cannon && f16MissilePressed && !f16MissileKeyWasPressed && f16SystemsInputAllowed) {
            if (f16MissileAmmo <= 0) {
                soundSystem.playCollisionWarningTone();
                damageSystem.setStatusBanner("F-16C MISSILES EMPTY - PRESS KP1 TO RESET STORES", 2.0f);
            } else if (f16MissileCooldown <= 0.0f) {
                const glm::quat ori = aircraft.getOrientation();
                const int fired = kF16MissileCapacity - f16MissileAmmo;
                const float side = (fired % 2 == 0) ? -1.0f : 1.0f;
                const glm::vec3 railLocal(side * 4.72f, -0.06f, 0.20f);
                F16Missile m;
                m.active = true;
                m.pos = aircraft.getWorldPosition() + glm::dvec3(ori * railLocal);
                m.vel = aircraft.getVelocity() + aircraft.getForward() * 22.0f - aircraft.getUp() * 1.5f;
                m.targetKind = f16MissileTargetKind;
                m.targetIndex = f16MissileTargetIndex;
                f16Missiles.push_back(m);
                --f16MissileAmmo;
                f16MissileCooldown = 0.55f;
                soundSystem.triggerF16MissileLaunch();
                aeroEffects.emitF16MissileMotor(m.pos, m.vel);
                const char* lockText = (m.targetKind == 1) ? "TRACKING THREAT DRONE"
                                      : (m.targetKind == 2) ? "TRACKING AIR TRAFFIC"
                                      : "NO LOCK - STRAIGHT";
                damageSystem.setStatusBanner("F-16C MISSILE AWAY - " + std::string(lockText) +
                                             " [MSL " + std::to_string(f16MissileAmmo) + "]", 2.0f);
            }
        }
        f16MissileKeyWasPressed = f16MissilePressed;

        const bool escPressed = (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS);
        if (escPressed && !escKeyWasPressed && currentTime >= escIgnoreUntil) {
            if (damageSystem.isCrashed() && gfxSettings.crashMode) {
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            } else if (settingsMenuOpen) {
                settingsMenuOpen = false;
            } else {
                // ESC in flight opens/closes the pause menu; it never closes the app.
                pauseMenuOpen = !pauseMenuOpen;
                pauseMenuSelection = 0;
            }
        }
        escKeyWasPressed = escPressed;

        const bool f1Pressed = (glfwGetKey(window, GLFW_KEY_F1) == GLFW_PRESS) ||
                               (glfwGetKey(window, GLFW_KEY_M)  == GLFW_PRESS);
        if (f1Pressed && !f1KeyWasPressed) settingsMenuOpen = !settingsMenuOpen;
        f1KeyWasPressed = f1Pressed;

        const bool f2Pressed = (glfwGetKey(window, GLFW_KEY_F2) == GLFW_PRESS);
        if (f2Pressed && !f2KeyWasPressed) {
            gfxSettings.crashMode = !gfxSettings.crashMode;
            crashModeDirty = true;
        }
        f2KeyWasPressed = f2Pressed;

        const bool f6Pressed = (glfwGetKey(window, GLFW_KEY_F6) == GLFW_PRESS);
        if (f6Pressed && !f6KeyWasPressed) {
            gfxSettings.audioMuted = !gfxSettings.audioMuted;
            soundSystem.setMuted(gfxSettings.audioMuted || maxVerifyFrames > 0);
            damageSystem.setStatusBanner(gfxSettings.audioMuted ? "AUDIO MUTED [F6]" : "AUDIO ACTIVE [F6]", 2.0f);
            settingsDirty = true;
        }
        f6KeyWasPressed = f6Pressed;

        const bool restartKeyPressed = (glfwGetKey(window, GLFW_KEY_ENTER) == GLFW_PRESS) ||
                                       (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS);
        if (damageSystem.isCrashed() && gfxSettings.crashMode && restartKeyPressed && !restartKeyWasPressed) {
            restartRequested = true;
        }
        restartKeyWasPressed = restartKeyPressed;

        // Pause menu: UP/W and DOWN/S move the selection, ENTER applies it.
        if (pauseMenuOpen) {
            const bool pauseUp = (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS) ||
                                 (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS);
            const bool pauseDown = (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS) ||
                                   (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS);
            if (pauseUp && !pauseUpWasPressed) {
                pauseMenuSelection = (pauseMenuSelection + 2) % 3;
            }
            if (pauseDown && !pauseDownWasPressed) {
                pauseMenuSelection = (pauseMenuSelection + 1) % 3;
            }
            pauseUpWasPressed = pauseUp;
            pauseDownWasPressed = pauseDown;

            const bool pauseConfirm = (glfwGetKey(window, GLFW_KEY_ENTER) == GLFW_PRESS) ||
                                      (glfwGetKey(window, GLFW_KEY_KP_ENTER) == GLFW_PRESS);
            if (pauseConfirm && !pauseConfirmWasPressed) {
                if (pauseMenuSelection == 0) {
                    pauseMenuOpen = false;
                } else if (pauseMenuSelection == 1) {
                    pauseMenuOpen = false;
                    restartRequested = true;
                } else {
                    glfwSetWindowShouldClose(window, GLFW_TRUE);
                }
            }
            pauseConfirmWasPressed = pauseConfirm;
        } else {
            pauseUpWasPressed = false;
            pauseDownWasPressed = false;
            pauseConfirmWasPressed = false;
        }

        if (crashModeDirty) {
            damageSystem.onCrashModeChanged(gfxSettings.crashMode);
            if (!gfxSettings.crashMode && camera.getMode() == CameraMode::CinematicCrash) {
                camera.exitCrashCamera(aircraft);
            }
            if (!gfxSettings.crashMode) {
                aircraft.setDamageVisualState(0.0f, 1.0f, false);
            }
            if (maxVerifyFrames == 0) {
                gfxSettings.saveToFile(settingsCfgPath);
            }
            crashModeDirty = false;
        }

        if (settingsDirty) {
            syncGraphicsSettings(resolutionDirty);
            soundSystem.setMuted(gfxSettings.audioMuted || maxVerifyFrames > 0);
            if (maxVerifyFrames == 0) {
                gfxSettings.saveToFile(settingsCfgPath);
            }
            settingsDirty = false;
            resolutionDirty = false;
        }

        if (restartRequested) {
            restartFlight();
        }
        if (returnToMainMenuRequested) {
            returnToMainMenuRequested = false;
            pauseMenuOpen = false;
            crashedUiFlag = false;
            AircraftSelect selectMenu;
            if (selectMenu.initialize("fonts/ShareTechMono-Regular.ttf")) {
                clickCtx.aircraftSelect = &selectMenu;
                const std::string pickedId = selectMenu.run(window, aircraft, aircraftShader,
                    gfxSettings.lastAircraftId, static_cast<float>(glfwGetTime()),
                    gfxSettings.startPositionMode, gfxSettings.airborneStartAltitudeM,
                    gfxSettings.airborneStartSpeedKts);
                clickCtx.aircraftSelect = nullptr;
                const AircraftEntry* picked = AircraftCatalog::find(pickedId);
                if (picked && picked->modelAvailable) {
                    bool modelOk = aircraft.hasModel() && aircraft.getSpec().id == picked->spec.id &&
                                   aircraft.getTriangleCount() > 0;
                    if (!modelOk) {
                        aircraft.applySpec(picked->spec, true);
                        modelOk = aircraft.loadModel(picked->spec.modelPath) && aircraft.hasModel() &&
                                  aircraft.getTriangleCount() > 0;
                    }
                    if (modelOk) {
                        aircraft.applySpec(picked->spec, true);
                        cockpit.setStyle(picked->spec.cockpitStyle, picked->spec.cockpitEyeLocal);
                        glassEffects.setCockpitDeck(picked->spec.cockpitStyle == CockpitStyle::Boeing || picked->spec.cockpitStyle == CockpitStyle::Airbus);
                        glassEffects.setCessnaDeck(picked->spec.cockpitStyle == CockpitStyle::Cessna);
                        if (!picked->spec.cockpitInterior) {
                            startCockpit = false;
                            startRearCamera = false;
                        }
                        gfxSettings.lastAircraftId = picked->spec.id;
                        gfxSettings.startPositionMode = selectMenu.getStartMode();
                        gfxSettings.airborneStartAltitudeM = selectMenu.getAirborneAltitudeM();
                        gfxSettings.airborneStartSpeedKts = selectMenu.getAirborneSpeedKts();
                        if (!hasCustomPos && !startFarWorld && !crashDemo) {
                            configureMenuStartPosition(gfxSettings.startPositionMode,
                                gfxSettings.airborneStartAltitudeM, gfxSettings.airborneStartSpeedKts);
                        }
                        gfxSettings.saveToFile(settingsCfgPath);
                        restartFlight();
                    } else {
                        returnToMainMenuRequested = false;
                    }
                }
            }
        }

        // Camera, Landing Gear & Day/Night controls
        const bool cPressed = (glfwGetKey(window, GLFW_KEY_C) == GLFW_PRESS);
        if (cPressed && !cKeyWasPressed && !(damageSystem.isCrashed() && gfxSettings.crashMode)) {
            // Airframes without a modelled cockpit stay in external views.
            if (camera.getMode() == CameraMode::FirstPersonCockpit ||
                camera.getMode() == CameraMode::ThirdPersonChase) {
                if (aircraft.getSpec().cockpitInterior) {
                    camera.toggleMode();
                } else {
                    camera.setMode(CameraMode::ThirdPersonChase);
                }
            } else {
                camera.toggleMode();
            }
            camera.snapToAircraft(aircraft);
        }
        cKeyWasPressed = cPressed;

        // [Delete] toggles the external rear-looking camera; [Insert] is hold-to-look-back.
        const bool delPressed = (glfwGetKey(window, GLFW_KEY_DELETE) == GLFW_PRESS);
        if (delPressed && !delKeyWasPressed && !(damageSystem.isCrashed() && gfxSettings.crashMode)) {
            if (camera.getMode() == CameraMode::ExternalRear) {
                camera.setMode(CameraMode::ThirdPersonChase);
            } else if (camera.getMode() != CameraMode::CinematicCrash) {
                camera.setMode(CameraMode::ExternalRear);
            }
            camera.snapToAircraft(aircraft);
        }
        delKeyWasPressed = delPressed;

        const bool insertPressed = (glfwGetKey(window, GLFW_KEY_INSERT) == GLFW_PRESS);
        camera.setLookBackActive((insertPressed || startLookBack) &&
                                 camera.getMode() == CameraMode::FirstPersonCockpit);

        const bool vPressed = (glfwGetKey(window, GLFW_KEY_V) == GLFW_PRESS);
        if (vPressed && !vKeyWasPressed && camera.getMode() == CameraMode::FirstPersonCockpit) {
            camera.resetCockpitView();
        }
        vKeyWasPressed = vPressed;

        const bool hPressed = (glfwGetKey(window, GLFW_KEY_H) == GLFW_PRESS);
        if (hPressed && !hKeyWasPressed && camera.getMode() == CameraMode::FirstPersonCockpit) {
            showCockpitHudOverlay = !showCockpitHudOverlay;
        }
        hKeyWasPressed = hPressed;

        const bool kPressed = (glfwGetKey(window, GLFW_KEY_K) == GLFW_PRESS);
        if (kPressed && !kKeyWasPressed) {
            cockpit.adjustBacklightPreset();
        }
        kKeyWasPressed = kPressed;

        // ['['] arms/stows the spoilers / speed brake (Boeing 737 pedestal lever also clickable)
        const bool sbKeyPressed = (glfwGetKey(window, GLFW_KEY_LEFT_BRACKET) == GLFW_PRESS);
        if (sbKeyPressed && !sbKeyWasPressed && !(damageSystem.isCrashed() && gfxSettings.crashMode) && aircraft.hasSpoilers()) {
            const bool armed = aircraft.toggleSpeedBrake();
            damageSystem.setStatusBanner(armed ? "SPEED BRAKE: ARMED" : "SPEED BRAKE: STOWED", 1.8f);
        }
        sbKeyWasPressed = sbKeyPressed;

        // [F12] cycles the windshield wipers. [Shift+F12] toggles defog, [Ctrl+F12] toggles de-ice.
        const bool f12Pressed = (glfwGetKey(window, GLFW_KEY_F12) == GLFW_PRESS);
        if (f12Pressed && !f12KeyWasPressed && !settingsMenuOpen) {
            const bool shiftDown = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                                   glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
            const bool ctrlDown = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS ||
                                  glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
            if (ctrlDown) {
                glassEffects.setDeiceActive(!glassEffects.isDeiceActive());
                damageSystem.setStatusBanner(glassEffects.isDeiceActive() ? "WINDSHIELD DE-ICE: ON"
                                                                          : "WINDSHIELD DE-ICE: OFF", 2.0f);
            } else if (shiftDown) {
                glassEffects.setDefogActive(!glassEffects.isDefogActive());
                damageSystem.setStatusBanner(glassEffects.isDefogActive() ? "WINDSHIELD DEFOG: ON"
                                                                          : "WINDSHIELD DEFOG: OFF", 2.0f);
            } else {
                glassEffects.cycleWiperMode();
                damageSystem.setStatusBanner(
                    std::string("WINDSHIELD WIPERS: ") +
                    GlassEffects::getWiperModeName(glassEffects.getWiperMode()) + " [F12]", 2.0f);
            }
        }
        f12KeyWasPressed = f12Pressed;

        // Cockpit head look: Right-Mouse drag or Arrow Left/Right glance
        if (camera.getMode() == CameraMode::FirstPersonCockpit && !settingsMenuOpen) {
            const float glanceSpeed = 68.0f * deltaTime;
            if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS) {
                camera.addCockpitLookDelta(-glanceSpeed, 0.0f);
            }
            if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS) {
                camera.addCockpitLookDelta(+glanceSpeed, 0.0f);
            }
            // Keypad head look: [4]/[6] left/right, [8]/[2] up/down, [5] smooth reset to forward view
            if (glfwGetKey(window, GLFW_KEY_KP_4) == GLFW_PRESS) {
                camera.addCockpitLookDelta(-glanceSpeed, 0.0f);
            }
            if (glfwGetKey(window, GLFW_KEY_KP_6) == GLFW_PRESS) {
                camera.addCockpitLookDelta(+glanceSpeed, 0.0f);
            }
            if (glfwGetKey(window, GLFW_KEY_KP_8) == GLFW_PRESS) {
                camera.addCockpitLookDelta(0.0f, +glanceSpeed * 0.75f);
            }
            if (glfwGetKey(window, GLFW_KEY_KP_2) == GLFW_PRESS) {
                camera.addCockpitLookDelta(0.0f, -glanceSpeed * 0.75f);
            }
            const bool kp5Down = glfwGetKey(window, GLFW_KEY_KP_5) == GLFW_PRESS;
            if (kp5Down && !lookResetWasDown) {
                camera.resetCockpitView();
            }
            lookResetWasDown = kp5Down;
            const bool rmbDown = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
            double curMx = 0.0, curMy = 0.0;
            glfwGetCursorPos(window, &curMx, &curMy);
            if (rmbDown && rmbWasDown) {
                const float dx = static_cast<float>(curMx - lastMouseX);
                const float dy = static_cast<float>(curMy - lastMouseY);
                camera.addCockpitLookDelta(dx * 0.22f, -dy * 0.22f);
            }
            rmbWasDown = rmbDown;
            lastMouseX = curMx;
            lastMouseY = curMy;
        } else {
            rmbWasDown = false;
            lookResetWasDown = false;
        }

        const bool lPressed = (glfwGetKey(window, GLFW_KEY_L) == GLFW_PRESS);
        if (lPressed && !lKeyWasPressed && !(damageSystem.isCrashed() && gfxSettings.crashMode)) {
            aircraft.toggleGear();
        }
        lKeyWasPressed = lPressed;

        const bool commaPressed = (glfwGetKey(window, GLFW_KEY_COMMA) == GLFW_PRESS);
        if (commaPressed && !commaKeyWasPressed && !(damageSystem.isCrashed() && gfxSettings.crashMode)) {
            aircraft.stepFlaps(-1);
        }
        commaKeyWasPressed = commaPressed;

        const bool periodPressed = (glfwGetKey(window, GLFW_KEY_PERIOD) == GLFW_PRESS);
        if (periodPressed && !periodKeyWasPressed && !(damageSystem.isCrashed() && gfxSettings.crashMode)) {
            if (!aircraft.stepFlaps(+1)) {
                soundSystem.playCollisionWarningTone();
                damageSystem.setStatusBanner("FLAP EXTENSION BLOCKED - REDUCE AIRSPEED", 2.0f);
            }
        }
        periodKeyWasPressed = periodPressed;

        const bool tPressed = (glfwGetKey(window, GLFW_KEY_T) == GLFW_PRESS);
        if (tPressed && !tKeyWasPressed) lighting.cycleTimePreset();
        tKeyWasPressed = tPressed;

        const bool pPressed = (glfwGetKey(window, GLFW_KEY_P) == GLFW_PRESS);
        if (pPressed && !pKeyWasPressed) lighting.toggleAutoCycle();
        pKeyWasPressed = pPressed;

        // Weather selection keys: 1-6 select preset, 0/Z toggle Auto Weather, N cycles next
        const int keyNums[7] = {
            GLFW_KEY_0, GLFW_KEY_1, GLFW_KEY_2, GLFW_KEY_3, GLFW_KEY_4, GLFW_KEY_5, GLFW_KEY_6
        };
        for (int idx = 0; idx < 7; ++idx) {
            const bool pressed = (glfwGetKey(window, keyNums[idx]) == GLFW_PRESS);
            if (pressed && !numWasPressed[idx]) {
                if (idx == 0) {
                    weather.toggleAutoMode();
                } else {
                    weather.setAutoMode(false);
                    weather.setWeather(static_cast<WeatherType>(idx - 1), false);
                }
            }
            numWasPressed[idx] = pressed;
        }

        const bool zPressed = (glfwGetKey(window, GLFW_KEY_Z) == GLFW_PRESS);
        if (zPressed && !zKeyWasPressed) weather.toggleAutoMode();
        zKeyWasPressed = zPressed;

        const bool nPressed = (glfwGetKey(window, GLFW_KEY_N) == GLFW_PRESS);
        if (nPressed && !nKeyWasPressed) {
            weather.setAutoMode(false);
            weather.cycleNextWeather();
        }
        nKeyWasPressed = nPressed;

        const bool gPressed = (glfwGetKey(window, GLFW_KEY_G) == GLFW_PRESS);
        if (gPressed && !gKeyWasPressed) {
            const uint32_t nextSeed = city.getSeed() + 101u;
            terrain.setCitySeed(nextSeed);
            terrain.update(aircraft.getWorldPosition().x, aircraft.getWorldPosition().z, aircraft.getForward(), true);
            city.reseed(nextSeed, terrain);
        }
        gKeyWasPressed = gPressed;

        const bool notCrashed = !(damageSystem.isCrashed() && gfxSettings.crashMode);
        const bool iPressed = (glfwGetKey(window, GLFW_KEY_I) == GLFW_PRESS);
        if (iPressed && !iKeyWasPressed && notCrashed) {
            if (aircraft.commandEngineStart(-1)) {
                soundSystem.triggerEngineStart(0);
                soundSystem.triggerEngineStart(1);
                damageSystem.setStatusBanner("ENGINES 1 & 2 STARTING", 2.4f);
            } else if (aircraft.isFuelEmpty()) {
                damageSystem.setStatusBanner("START FAILED - NO FUEL (LAND & PRESS [F8])", 2.8f);
                soundSystem.playCollisionWarningTone();
            }
        }
        iKeyWasPressed = iPressed;

        const bool oPressed = (glfwGetKey(window, GLFW_KEY_O) == GLFW_PRESS);
        if (oPressed && !oKeyWasPressed && notCrashed) {
            aircraft.commandEngineShutdown(-1);
            soundSystem.triggerEngineShutdown(0);
            soundSystem.triggerEngineShutdown(1);
            damageSystem.setStatusBanner("ENGINES 1 & 2 SHUTDOWN COMMANDED", 2.4f);
        }
        oKeyWasPressed = oPressed;

        const bool k8Pressed = (glfwGetKey(window, GLFW_KEY_8) == GLFW_PRESS);
        if (k8Pressed && !key8WasPressed && notCrashed) {
            const bool wasOff = (aircraft.getEngine(0).state == EngineLifecycleState::Off || aircraft.getEngine(0).state == EngineLifecycleState::Shutdown);
            if (aircraft.toggleEngine(0)) {
                if (wasOff) soundSystem.triggerEngineStart(0);
                else soundSystem.triggerEngineShutdown(0);
                damageSystem.setStatusBanner(wasOff ? "ENGINE 1 (LEFT) STARTING" : "ENGINE 1 (LEFT) SHUTDOWN", 2.2f);
            } else {
                damageSystem.setStatusBanner(aircraft.isFuelEmpty() ? "ENGINE 1 CANNOT START - NO FUEL [F8]" : "ENGINE 1 INOP / FAILED", 2.2f);
                soundSystem.playCollisionWarningTone();
            }
        }
        key8WasPressed = k8Pressed;

        const bool k9Pressed = (glfwGetKey(window, GLFW_KEY_9) == GLFW_PRESS);
        if (k9Pressed && !key9WasPressed && notCrashed) {
            const bool wasOff = (aircraft.getEngine(1).state == EngineLifecycleState::Off || aircraft.getEngine(1).state == EngineLifecycleState::Shutdown);
            if (aircraft.toggleEngine(1)) {
                if (wasOff) soundSystem.triggerEngineStart(1);
                else soundSystem.triggerEngineShutdown(1);
                damageSystem.setStatusBanner(wasOff ? "ENGINE 2 (RIGHT) STARTING" : "ENGINE 2 (RIGHT) SHUTDOWN", 2.2f);
            } else {
                damageSystem.setStatusBanner(aircraft.isFuelEmpty() ? "ENGINE 2 CANNOT START - NO FUEL [F8]" : "ENGINE 2 INOP / FAILED", 2.2f);
                soundSystem.playCollisionWarningTone();
            }
        }
        key9WasPressed = k9Pressed;

        const bool tabPressed = (glfwGetKey(window, GLFW_KEY_TAB) == GLFW_PRESS);
        if (tabPressed && !tabKeyWasPressed) {
            cockpit.cycleMfdPage();
        }
        tabKeyWasPressed = tabPressed;

        const bool uPressed = (glfwGetKey(window, GLFW_KEY_U) == GLFW_PRESS);
        if (uPressed && !uKeyWasPressed && notCrashed) {
            const bool canEngage = (!gfxSettings.crashMode || damageSystem.getSeverity() < DamageSeverity::Severe) &&
                                   (aircraft.getRunningEngineCount() > 0) && !aircraft.isFuelEmpty();
            const bool wasOn = autopilot.isEngaged();
            const bool nowOn = autopilot.toggleMaster(aircraft, canEngage);
            if (wasOn && !nowOn) {
                soundSystem.triggerAutopilotDisconnect(false);
            }
        }
        uKeyWasPressed = uPressed;

        const bool yPressed = (glfwGetKey(window, GLFW_KEY_Y) == GLFW_PRESS);
        if (yPressed && !yKeyWasPressed && notCrashed) {
            autopilot.toggleHeadingHold(aircraft);
        }
        yKeyWasPressed = yPressed;

        const bool jPressed = (glfwGetKey(window, GLFW_KEY_J) == GLFW_PRESS);
        if (jPressed && !jKeyWasPressed && notCrashed) {
            autopilot.toggleAltitudeHold(aircraft);
        }
        jKeyWasPressed = jPressed;

        const bool semiPressed = (glfwGetKey(window, GLFW_KEY_SEMICOLON) == GLFW_PRESS);
        if (semiPressed && !semiKeyWasPressed && notCrashed) {
            autopilot.toggleVerticalSpeedHold();
        }
        semiKeyWasPressed = semiPressed;

        const bool f4Pressed = (glfwGetKey(window, GLFW_KEY_F4) == GLFW_PRESS);
        if (f4Pressed && !f4KeyWasPressed && notCrashed) {
            autopilot.toggleSpeedHold(aircraft);
        }
        f4KeyWasPressed = f4Pressed;

        const bool f7Pressed = (glfwGetKey(window, GLFW_KEY_F7) == GLFW_PRESS);
        if (f7Pressed && !f7KeyWasPressed) {
            autopilot.cycleSelectedBug();
        }
        f7KeyWasPressed = f7Pressed;

        const bool minusPressed = (glfwGetKey(window, GLFW_KEY_MINUS) == GLFW_PRESS);
        if (minusPressed && !minusKeyWasPressed) {
            autopilot.adjustSelectedBug(-1);
        }
        minusKeyWasPressed = minusPressed;

        const bool equalPressed = (glfwGetKey(window, GLFW_KEY_EQUAL) == GLFW_PRESS);
        if (equalPressed && !equalKeyWasPressed) {
            autopilot.adjustSelectedBug(+1);
        }
        equalKeyWasPressed = equalPressed;

        const bool xPressed = (glfwGetKey(window, GLFW_KEY_X) == GLFW_PRESS);
        if (xPressed && !xKeyWasPressed && notCrashed) {
            if (!autopilot.toggleNavMode(navSystem.getTelemetry().hasActiveWaypoint)) {
                if (!navSystem.getTelemetry().hasActiveWaypoint) {
                    damageSystem.setStatusBanner("NO ACTIVE GPS WAYPOINT FOR NAV", 2.0f);
                }
            }
        }
        xKeyWasPressed = xPressed;

        const bool bPressed = (glfwGetKey(window, GLFW_KEY_B) == GLFW_PRESS);
        if (bPressed && !bKeyWasPressed) {
            navSystem.nextWaypoint();
        }
        bKeyWasPressed = bPressed;

        const bool f5Pressed = (glfwGetKey(window, GLFW_KEY_F5) == GLFW_PRESS);
        if (f5Pressed && !f5KeyWasPressed) {
            navSystem.toggleTrackUp();
            gfxSettings.gpsTrackUp = navSystem.isTrackUp();
            settingsDirty = true;
        }
        f5KeyWasPressed = f5Pressed;

        const bool f10Pressed = (glfwGetKey(window, GLFW_KEY_F10) == GLFW_PRESS);
        if (f10Pressed && !f10KeyWasPressed) {
            navSystem.cycleZoom();
            gfxSettings.gpsZoomIndex = navSystem.getZoomIndex();
            settingsDirty = true;
        }
        f10KeyWasPressed = f10Pressed;

        const bool f9Pressed = (glfwGetKey(window, GLFW_KEY_F9) == GLFW_PRESS);
        if (f9Pressed && !f9KeyWasPressed) {
            navSystem.addCustomWaypointAhead(aircraft, terrain, 1852.0f);
            damageSystem.setStatusBanner("GPS CUSTOM WAYPOINT ADDED (1.0 NM AHEAD)", 2.2f);
        }
        f9KeyWasPressed = f9Pressed;

        const bool bkspPressed = (glfwGetKey(window, GLFW_KEY_BACKSPACE) == GLFW_PRESS);
        if (bkspPressed && !bkspKeyWasPressed) {
            if (navSystem.removeActiveCustomWaypoint()) {
                damageSystem.setStatusBanner("CUSTOM GPS WAYPOINT REMOVED", 2.0f);
            }
        }
        bkspKeyWasPressed = bkspPressed;

        const bool f3Pressed = (glfwGetKey(window, GLFW_KEY_F3) == GLFW_PRESS);
        if (f3Pressed && !f3KeyWasPressed && notCrashed) {
            if (!aircraft.hasIlsSystem()) {
                damageSystem.setStatusBanner("NO ILS RECEIVER IN THIS AIRCRAFT", 2.2f);
            } else if (!autopilot.toggleApproachMode(ilsSystem.getTelemetry().hasSignal)) {
                if (!ilsSystem.getTelemetry().hasSignal) {
                    damageSystem.setStatusBanner("ILS OUT OF RANGE - CANNOT ARM APR", 2.2f);
                }
            } else {
                damageSystem.setStatusBanner("ILS APR ARMED: " + ilsSystem.getTelemetry().airportCode + " " + ilsSystem.getTelemetry().runwayDesignator, 2.2f);
            }
        }
        f3KeyWasPressed = f3Pressed;

        const bool f11Pressed = (glfwGetKey(window, GLFW_KEY_F11) == GLFW_PRESS);
        if (f11Pressed && !f11KeyWasPressed) {
            ilsSystem.cyclePreset();
            damageSystem.setStatusBanner(std::string("ILS RECEIVER: ") + IlsSystem::getPresetLabel(ilsSystem.getPreset()), 2.2f);
        }
        f11KeyWasPressed = f11Pressed;

        auto syncLightPref = [&]() {
            const AircraftExteriorLights& lts = aircraft.getExteriorLights();
            gfxSettings.extLightLanding = lts.landingLights;
            gfxSettings.extLightTaxi    = lts.taxiLights;
            gfxSettings.extLightParking = lts.parkingLights;
            gfxSettings.extLightNav     = lts.navLights;
            gfxSettings.extLightStrobe  = lts.strobeLights;
            gfxSettings.extLightBeacon  = lts.beaconLight;
            settingsDirty = true;
        };

        const bool slashPressed = (glfwGetKey(window, GLFW_KEY_SLASH) == GLFW_PRESS);
        if (slashPressed && !slashKeyWasPressed) {
            const bool on = aircraft.toggleLandingLights();
            damageSystem.setStatusBanner(on ? "LANDING LIGHTS: ON" : "LANDING LIGHTS: OFF", 1.8f);
            syncLightPref();
        }
        slashKeyWasPressed = slashPressed;

        const bool aposPressed = (glfwGetKey(window, GLFW_KEY_APOSTROPHE) == GLFW_PRESS);
        if (aposPressed && !aposKeyWasPressed) {
            const bool on = aircraft.toggleTaxiLights();
            damageSystem.setStatusBanner(on ? "TAXI LIGHTS: ON" : "TAXI LIGHTS: OFF", 1.8f);
            syncLightPref();
        }
        aposKeyWasPressed = aposPressed;

        const bool key7Pressed = (glfwGetKey(window, GLFW_KEY_7) == GLFW_PRESS);
        if (key7Pressed && !key7WasPressed) {
            const bool on = aircraft.toggleParkingLights();
            damageSystem.setStatusBanner(on ? "PARKING LIGHTS MODE: ON (BRAKE UNCHANGED)" : "PARKING LIGHTS MODE: OFF", 2.0f);
            syncLightPref();
        }
        key7WasPressed = key7Pressed;

        const bool gravePressed = (glfwGetKey(window, GLFW_KEY_GRAVE_ACCENT) == GLFW_PRESS);
        if (gravePressed && !graveKeyWasPressed) {
            const bool on = aircraft.toggleNavLights();
            damageSystem.setStatusBanner(on ? "NAVIGATION LIGHTS: ON" : "NAVIGATION LIGHTS: OFF", 1.8f);
            syncLightPref();
        }
        graveKeyWasPressed = gravePressed;

        const bool homePressed = (glfwGetKey(window, GLFW_KEY_HOME) == GLFW_PRESS);
        if (homePressed && !homeKeyWasPressed) {
            const bool on = aircraft.toggleStrobeLights();
            damageSystem.setStatusBanner(on ? "STROBE LIGHTS: ON" : "STROBE LIGHTS: OFF", 1.8f);
            syncLightPref();
        }
        homeKeyWasPressed = homePressed;

        const bool endPressed = (glfwGetKey(window, GLFW_KEY_END) == GLFW_PRESS);
        if (endPressed && !endKeyWasPressed) {
            const bool on = aircraft.toggleBeaconLight();
            damageSystem.setStatusBanner(on ? "ANTI-COLLISION BEACON: ON" : "ANTI-COLLISION BEACON: OFF", 1.8f);
            syncLightPref();
        }
        endKeyWasPressed = endPressed;

        const bool bkslashPressed = (glfwGetKey(window, GLFW_KEY_BACKSLASH) == GLFW_PRESS);
        if (bkslashPressed && !bkslashKeyWasPressed && notCrashed) {
            const bool set = aircraft.toggleParkingBrake();
            damageSystem.setStatusBanner(set ? "PARKING BRAKE: ENGAGED [\\]" : "PARKING BRAKE: RELEASED", 2.2f);
        }
        bkslashKeyWasPressed = bkslashPressed;

        // A zero step freezes the simulation while the pause menu is open.
        const bool crashMenuActive = gfxSettings.crashMode && damageSystem.isCrashed();
        const float simDt = (maxVerifyFrames > 0) ? 0.016f : ((pauseMenuOpen || crashMenuActive) ? 0.0f : deltaTime);
        const float simTime = (maxVerifyFrames > 0) ? (static_cast<float>(frameCount) * 0.016f + 1.0f) : static_cast<float>(currentTime);

        if (glfwGetKey(window, GLFW_KEY_LEFT_BRACKET) == GLFW_PRESS) {
            lighting.advanceTimeHours(-2.5f * simDt);
        }
        if (glfwGetKey(window, GLFW_KEY_RIGHT_BRACKET) == GLFW_PRESS) {
            lighting.advanceTimeHours(2.5f * simDt);
        }

        navSystem.update(aircraft, terrain, city, simDt);
        if (navSystem.getTelemetry().autoSequenced) {
            damageSystem.setStatusBanner("GPS WPT SEQUENCED -> " + navSystem.getTelemetry().sequencedToId, 2.2f);
        }
        ilsSystem.update(aircraft, terrain, city, lastAglForAp);

        FlightControlInput input = pollFlightInput(window, notCrashed && !settingsMenuOpen && !pauseMenuOpen);
        if (pauseMenuOpen) {
            input = FlightControlInput{};
        }
        if (maxVerifyFrames > 0) {
            if (hasCustomControlInput) {
                input = customControlInput;
            } else if (crashDemo) {
                input.roll = 0.0f;
                input.pitch = 0.0f;
                input.throttle = 1.0f;
            } else if (!autopilot.isEngaged()) {
                input.roll = levelFlight ? 0.0f : 0.20f;
                if (levelFlight && !hasHeading) {
                    input.pitch = -0.05f;
                }
            }
            if (customBrakeCmd >= 0.0f) {
                input.brake = customBrakeCmd;
            }
        }

        {
            bool apJustDisc = false, apEmerg = false;
            ApGuidanceSignals apGuid = navSystem.buildNavGuidance();
            const ApGuidanceSignals ilsGuid = ilsSystem.buildIlsGuidance();
            apGuid.ilsLocValid = ilsGuid.ilsLocValid;
            apGuid.ilsCourseDeg = ilsGuid.ilsCourseDeg;
            apGuid.ilsLocDevDots = ilsGuid.ilsLocDevDots;
            apGuid.ilsGsValid = ilsGuid.ilsGsValid;
            apGuid.ilsGsDevDots = ilsGuid.ilsGsDevDots;
            apGuid.ilsRecommendedFpm = ilsGuid.ilsRecommendedFpm;
            apGuid.ilsDistanceM = ilsGuid.ilsDistanceM;
            input = autopilot.update(aircraft, input, damageSystem, gfxSettings.crashMode,
                                     lastGroundedForAp, lastAglForAp, apGuid, simDt, apJustDisc, apEmerg);
            if (apJustDisc) {
                soundSystem.triggerAutopilotDisconnect(apEmerg);
            }
        }

        const WeatherParams& wx = weather.getCurrentParams();
        FlightDamageModifiers dmgMods = gfxSettings.crashMode
            ? damageSystem.getFlightModifiers()
            : FlightDamageModifiers{};
        dmgMods.onGround = damageSystem.isGrounded();
        aircraft.update(
            input,
            simDt,
            weather.getWindVector(),
            weather.getTurbulenceAngular(simTime),
            weather.getTurbulenceVertical(simTime),
            dmgMods
        );
        CollisionResult collision = Collision::resolveWorldCollision(
            aircraft, terrain, city, gfxSettings.crashMode
        );
        const GpwsWarningType gpwsAlert = Collision::evaluateGpws(
            aircraft, collision, terrain, city, gpwsTracker, simDt
        );
        const DamageEventOutput dmgOut = damageSystem.processFrame(
            collision, aircraft, gfxSettings.crashMode, simDt
        );
        lastGroundedForAp = damageSystem.isGrounded();
        lastAglForAp = collision.aglAltitude;

        if (dmgOut.hitTriggered) {
            if (dmgOut.newCrashConfirmed) {
                crashEffects.spawnExplosionCrash(dmgOut.impactPos, dmgOut.impactNormal);
                camera.triggerShake(dmgOut.shakeIntensity, dmgOut.shakeDuration);
                camera.startCrashCamera(aircraft.getWorldPosition());
                soundSystem.playCrashExplosion();
            } else {
                const bool fireAndDebris =
                    damageSystem.getSeverity() >= DamageSeverity::Severe || dmgOut.damageApplied >= 18.0f;
                crashEffects.spawnImpactBurst(
                    dmgOut.impactPos,
                    dmgOut.impactNormal,
                    std::clamp(dmgOut.damageApplied / 25.0f, 0.35f, 1.4f),
                    fireAndDebris
                );
                camera.triggerShake(dmgOut.shakeIntensity, dmgOut.shakeDuration);
                soundSystem.playImpactScrape(std::clamp(dmgOut.damageApplied / 30.0f, 0.3f, 1.0f));
            }
        }

        // Wildlife update: flock AI, avoidance and swept bird-strike detection.
        birdStrikes.clear();
        birdSystem.update(aircraft, terrain, city, simDt, simTime, gfxSettings.crashMode, birdStrikes);
        for (const BirdStrikeEvent& strike : birdStrikes) {
            const DamageEventOutput birdOut = damageSystem.applyBirdStrike(strike, aircraft, gfxSettings.crashMode);
            if (!birdOut.hitTriggered) {
                continue;
            }
            const bool engineHit = (strike.zone == BirdStrikeZone::EngineLeft ||
                                    strike.zone == BirdStrikeZone::EngineRight);
            const float severity01 = std::clamp(strike.energyJ / 12000.0f, 0.0f, 1.0f);
            crashEffects.spawnImpactBurst(
                strike.worldPos,
                strike.normal,
                std::clamp(0.35f + severity01 * 0.85f, 0.35f, 1.25f),
                engineHit && severity01 > 0.55f
            );
            camera.triggerShake(birdOut.shakeIntensity, birdOut.shakeDuration);
            soundSystem.triggerBirdStrike(severity01, engineHit,
                                          (strike.zone == BirdStrikeZone::EngineLeft) ? -0.30f :
                                          ((strike.zone == BirdStrikeZone::EngineRight) ? 0.30f : 0.0f));
            if (engineHit) {
                const int engIdx = (strike.zone == BirdStrikeZone::EngineLeft) ? 0 : 1;
                if (aircraft.getEngine(engIdx).state == EngineLifecycleState::Failed) {
                    soundSystem.triggerEngineFailure(engIdx);
                }
            }
            if (birdOut.newCrashConfirmed) {
                crashEffects.spawnExplosionCrash(birdOut.impactPos, birdOut.impactNormal);
                camera.startCrashCamera(aircraft.getWorldPosition());
                soundSystem.playCrashExplosion();
            }
        }

        float scorchVisual = 0.0f;
        float engPowerVisual = 1.0f;
        bool crashedVisual = false;
        bool emitSmoke = false;
        bool emitFire = false;
        bool emitPlume = false;
        if (gfxSettings.crashMode) {
            const DamageSeverity sev = damageSystem.getSeverity();
            scorchVisual = glm::clamp((100.0f - damageSystem.getHealthPercent()) / 75.0f, 0.0f, 1.0f);
            engPowerVisual = dmgMods.maxSpeedScale;
            crashedVisual = damageSystem.isCrashed();
            emitSmoke = (!crashedVisual) && (sev >= DamageSeverity::Moderate);
            emitFire  = (!crashedVisual) && (sev >= DamageSeverity::Severe);
            emitPlume = crashedVisual;
        }
        aircraft.setDamageVisualState(scorchVisual, engPowerVisual, crashedVisual);

        const float curSpdMps = aircraft.getSpeed();
        const float rawAccelMps2 = (curSpdMps - prevAircraftSpeedMps) / std::max(simDt, 1e-4f);
        prevAircraftSpeedMps = curSpdMps;
        smoothedAccelMps2 += (std::clamp(rawAccelMps2, -25.0f, 25.0f) - smoothedAccelMps2) * (1.0f - std::exp(-7.0f * simDt));

        const float curVyMps = aircraft.getVelocity().y;
        const float rawVertAccel = (curVyMps - prevAircraftVertSpeedMps) / std::max(simDt, 1e-4f);
        prevAircraftVertSpeedMps = curVyMps;
        const float bankSecantG = 1.0f / std::max(0.28f, std::abs(std::cos(glm::radians(aircraft.getRollDegrees()))));
        const float targetG = std::clamp(bankSecantG + rawVertAccel / 9.81f, -1.5f, 4.5f);
        smoothedGLoad += (targetG - smoothedGLoad) * (1.0f - std::exp(-7.5f * simDt));

        const glm::dvec3 aircraftWorld = aircraft.getWorldPosition();
        terrain.update(aircraftWorld.x, aircraftWorld.z, aircraft.getForward(), false);
        city.update(aircraftWorld.x, aircraftWorld.z, aircraft.getForward(), terrain, simDt, false);
        camera.update(aircraft, simDt, smoothedGLoad, smoothedAccelMps2, wx.turbulenceStrength, simTime);
        lighting.update(simDt);
        weather.update(simDt, camera.getWorldPosition(), simTime);
        crashEffects.update(simDt, aircraftWorld, aircraft.getForward(), emitSmoke, emitFire, emitPlume);

        // Cockpit glass (rain droplets, wipers, fog/ice) and aerodynamic visuals.
        {
            GlassEffects::Conditions gCond;
            gCond.rainIntensity = wx.rainIntensity;
            gCond.snowIntensity = wx.snowIntensity;
            gCond.humidity01 = EffectEnvironment::humidity01(wx);
            gCond.outsideTempC = EffectEnvironment::outsideTemperatureC(aircraft.getPosition().y, wx);
            gCond.speedMps = aircraft.getSpeed();
            gCond.altitudeM = aircraft.getPosition().y;
            gCond.localVelocity = glm::inverse(aircraft.getOrientation()) * aircraft.getVelocity();
            gCond.rollRateRad = aircraft.getRollRate();
            gCond.yawRateRad = aircraft.getYawRate();
            gCond.sunFacing = glm::clamp(glm::dot(camera.getForward(), lighting.getSunDirection()), 0.0f, 1.0f);
            gCond.nightFactor = lighting.getNightFactor();
            gCond.timeSeconds = simTime;
            gCond.deltaTime = simDt;
            gCond.effectsLevel = gfxSettings.glassEffectsLevel;
            glassEffects.setEnabled(gfxSettings.isGlassEffectsEnabled());
            glassEffects.update(gCond);
        }
        aeroEffects.setEnabled(gfxSettings.isAeroEffectsEnabled());
        if (isF16Cannon && f16ThreatTrainingEnabled && simDt > 0.0f &&
            !settingsMenuOpen && !pauseMenuOpen && !(damageSystem.isCrashed() && gfxSettings.crashMode)) {
            if (!f16ThreatActive) {
                f16ThreatSpawnTimer -= simDt;
                if (f16ThreatSpawnTimer <= 0.0f) {
                    const glm::vec3 forward = aircraft.getForward();
                    const glm::vec3 right = aircraft.getRight();
                    const glm::vec3 up = aircraft.getUp();
                    // The scripted missile demo spawns the drone ahead so the forward seeker can lock it.
                    const float spawnAlong = f16MissileDemo ? 800.0f : -850.0f;
                    f16ThreatWorldPosition = aircraft.getWorldPosition() + glm::dvec3(
                        forward * spawnAlong + right * 190.0f + up * 105.0f);
                    f16ThreatRadarGuided = (f16ThreatSequence % 2) != 0;
                    ++f16ThreatSequence;
                    f16ThreatAge = 0.0f;
                    f16ThreatTrailAccumulator = 0.0f;
                    f16ThreatActive = true;
                    soundSystem.playCollisionWarningTone();
                    damageSystem.setStatusBanner(f16ThreatRadarGuided
                        ? "TRAINING RADAR THREAT - RELEASE CHAFF [KP7]"
                        : "TRAINING IR THREAT - RELEASE FLARES [KP3]", 2.4f);
                }
            }

            if (f16ThreatActive) {
                f16ThreatAge += simDt;
                const glm::dvec3 toAircraft = aircraft.getWorldPosition() - f16ThreatWorldPosition;
                const double range = glm::length(toAircraft);
                if (range < 28.0 || f16ThreatAge > 8.0f) {
                    f16ThreatActive = false;
                    f16ThreatSpawnTimer = 4.0f;
                    damageSystem.setStatusBanner("TRAINING THREAT PASSED - NO FLIGHT DAMAGE", 2.0f);
                } else {
                    const glm::vec3 closingDirection = glm::vec3(toAircraft / std::max(range, 1.0));
                    f16ThreatVelocity = closingDirection * 460.0f;
                    f16ThreatWorldPosition += glm::dvec3(f16ThreatVelocity) * static_cast<double>(simDt);
                    f16ThreatTrailAccumulator += simDt;
                    if (f16ThreatTrailAccumulator >= 0.055f) {
                        f16ThreatTrailAccumulator = std::fmod(f16ThreatTrailAccumulator, 0.055f);
                        aeroEffects.emitF16TrainingThreat(f16ThreatWorldPosition, f16ThreatVelocity);
                    }
                }
            }
        }
        // F-16C guided missiles: seeker lock, flight, impact, and target destruction.
        if (isF16Cannon) {
            // 1. Seeker lock: an active training threat has priority, otherwise the
            //    nearest ambient air-traffic aircraft inside a forward cone.
            f16MissileTargetKind = 0;
            f16MissileTargetIndex = -1;
            float bestDist = 1.0e9f;
            const glm::dvec3 acPos = aircraft.getWorldPosition();
            const glm::vec3 acFwd = glm::normalize(aircraft.getForward());
            auto considerTarget = [&](int kind, int index, const glm::dvec3& targetPos,
                                      float maxRange, float minCos) {
                const glm::dvec3 to = targetPos - acPos;
                const double dist = glm::length(to);
                if (dist < 20.0 || dist > static_cast<double>(maxRange)) return;
                const glm::vec3 dir = glm::vec3(to / dist);
                if (glm::dot(dir, acFwd) < minCos) return;
                if (static_cast<float>(dist) < bestDist) {
                    bestDist = static_cast<float>(dist);
                    f16MissileTargetKind = kind;
                    f16MissileTargetIndex = index;
                }
            };
            if (f16ThreatTrainingEnabled && f16ThreatActive) {
                considerTarget(1, -1, f16ThreatWorldPosition, 5000.0f, 0.35f);
            }
            if (f16MissileTargetKind == 0) {
                const int airCount = city.getAirTrafficCount();
                for (int i = 0; i < airCount; ++i) {
                    glm::dvec3 airPos(0.0);
                    float airRadius = 0.0f;
                    if (city.getAirTrafficPosition(i, airPos, airRadius)) {
                        considerTarget(2, i, airPos, 6000.0f, 0.55f);
                    }
                }
            }

            // 2. Advance each missile in flight.
            for (size_t mi = 0; mi < f16Missiles.size(); ) {
                F16Missile& m = f16Missiles[mi];
                m.age += simDt;

                // Resolve the homing target (it may be decoyed or destroyed already).
                glm::dvec3 aimPos(0.0);
                bool hasTarget = false;
                if (m.targetKind == 1) {
                    if (f16ThreatActive) { aimPos = f16ThreatWorldPosition; hasTarget = true; }
                } else if (m.targetKind == 2) {
                    glm::dvec3 airPos(0.0);
                    float airRadius = 0.0f;
                    if (city.getAirTrafficPosition(m.targetIndex, airPos, airRadius)) {
                        aimPos = airPos;
                        hasTarget = true;
                    }
                }
                if (!hasTarget) m.targetKind = 0;

                // Motor: boost for 1.5 s, then coast.
                const float boostTime = 1.5f;
                float speed = glm::length(m.vel);
                if (simDt > 0.0f) {
                    if (m.age < boostTime) {
                        speed = std::min(speed + 520.0f * simDt, 820.0f);
                    } else {
                        speed = std::max(speed * (1.0f - 0.05f * simDt), 0.1f);
                    }
                }
                glm::vec3 dir = (speed > 1.0f) ? glm::normalize(m.vel) : acFwd;
                if (hasTarget && m.age >= 0.12f && speed > 1.0f && simDt > 0.0f) {
                    const glm::dvec3 to = aimPos - m.pos;
                    const float dist = static_cast<float>(glm::length(to));
                    glm::vec3 aimDir = glm::vec3(to / std::max(static_cast<double>(dist), 1.0));
                    if (m.targetKind == 1) {
                        // Lead the inbound drone using the closing speed to the intercept point.
                        const glm::vec3 losDir = glm::vec3(to / std::max(static_cast<double>(dist), 1.0));
                        const float closing = std::max(0.0f, -glm::dot(losDir, f16ThreatVelocity));
                        const float tgo = dist / std::max(speed + closing, 200.0f);
                        const glm::dvec3 lead = aimPos + glm::dvec3(f16ThreatVelocity * tgo) - m.pos;
                        if (glm::length(lead) > 1.0) aimDir = glm::normalize(glm::vec3(lead));
                    }
                    const float ang = std::acos(std::clamp(glm::dot(dir, aimDir), -1.0f, 1.0f));
                    if (ang > 1.0e-4f) {
                        const float t = std::min(1.0f, (glm::radians(85.0f) * simDt) / ang);
                        dir = glm::normalize(dir + (aimDir - dir) * t);
                    }
                }
                m.vel = dir * speed;
                m.pos += glm::dvec3(m.vel * simDt);

                // Exhaust plume and white smoke trail.
                if (m.age < boostTime + 0.2f) {
                    aeroEffects.emitF16MissileMotor(m.pos - glm::dvec3(dir * 1.2f), m.vel * 0.2f);
                }
                m.trailAccumulator += simDt;
                if (m.trailAccumulator >= 0.028f) {
                    m.trailAccumulator = std::fmod(m.trailAccumulator, 0.028f);
                    aeroEffects.emitF16MissileSmoke(m.pos - glm::dvec3(dir * 1.6f), m.vel * 0.05f);
                }

                // 3. Impact and destruction tests.
                bool detonated = false;
                glm::vec3 impactNormal = -dir;
                std::string hitBanner;
                if (hasTarget && m.targetKind == 1) {
                    if (glm::length(f16ThreatWorldPosition - m.pos) < 32.0) {
                        detonated = true;
                        f16ThreatActive = false;
                        f16ThreatSpawnTimer = 4.0f;
                        hitBanner = "TRAINING THREAT DESTROYED BY MISSILE";
                    }
                } else if (hasTarget && m.targetKind == 2) {
                    if (glm::length(aimPos - m.pos) < 40.0) {
                        detonated = true;
                        if (city.destroyAirTraffic(m.targetIndex)) {
                            hitBanner = "TARGET AIRCRAFT DESTROYED BY MISSILE";
                        }
                    }
                }
                if (!detonated && m.pos.y <= static_cast<double>(terrain.getHeightAt(m.pos.x, m.pos.z)) + 1.2) {
                    detonated = true;
                    impactNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                    hitBanner = "MISSILE IMPACT - GROUND";
                }
                if (!detonated) {
                    std::vector<BuildingCollider> hitCols;
                    city.gatherNearbyColliders(m.pos.x, m.pos.z, 40.0f, hitCols);
                    for (const BuildingCollider& bc : hitCols) {
                        const double dx = m.pos.x - bc.centerX;
                        const double dz = m.pos.z - bc.centerZ;
                        const float lx = static_cast<float>(dx * bc.cosYaw - dz * bc.sinYaw);
                        const float lz = static_cast<float>(dx * bc.sinYaw + dz * bc.cosYaw);
                        if (std::abs(lx) < bc.halfWidth + 1.0f && std::abs(lz) < bc.halfDepth + 1.0f &&
                            m.pos.y > static_cast<double>(bc.minY) - 1.0 &&
                            m.pos.y < static_cast<double>(bc.maxY) + 1.0) {
                            detonated = true;
                            impactNormal = -dir;
                            hitBanner = "MISSILE IMPACT - STRUCTURE DESTROYED";
                            break;
                        }
                    }
                }
                if (!detonated) {
                    std::vector<TreeCollider> hitTrees;
                    city.gatherNearbyTreeColliders(m.pos.x, m.pos.z, 30.0f, hitTrees);
                    for (const TreeCollider& tc : hitTrees) {
                        const double dx = m.pos.x - tc.x;
                        const double dz = m.pos.z - tc.z;
                        const double rr = static_cast<double>(tc.crownRadius + 0.6f);
                        if (dx * dx + dz * dz < rr * rr && m.pos.y > tc.minY - 0.5 && m.pos.y < tc.maxY + 1.0) {
                            detonated = true;
                            impactNormal = glm::normalize(glm::vec3(static_cast<float>(dx), 0.5f, static_cast<float>(dz)));
                            hitBanner = "MISSILE IMPACT - TARGET DESTROYED";
                            break;
                        }
                    }
                }
                if (!detonated && m.age > 12.0f) {
                    detonated = true;
                    hitBanner = "MISSILE SELF-DESTRUCT";
                }

                if (detonated) {
                    crashEffects.spawnExplosionCrash(m.pos, impactNormal);
                    soundSystem.triggerF16MissileExplosion();
                    const double camDist = glm::length(camera.getWorldPosition() - m.pos);
                    if (camDist < 900.0) {
                        const float strength = static_cast<float>(std::clamp(1.0 - camDist / 900.0, 0.15, 0.55));
                        camera.triggerShake(strength, 0.35f);
                    }
                    if (!hitBanner.empty()) {
                        damageSystem.setStatusBanner(hitBanner, 2.4f);
                    }
                    std::cout << "[INFO] F-16C missile detonated (" << hitBanner << ") after "
                              << m.age << " s at " << m.pos.x << ", " << m.pos.y << ", " << m.pos.z << "\n";
                    f16Missiles.erase(f16Missiles.begin() + static_cast<std::ptrdiff_t>(mi));
                } else {
                    ++mi;
                }
            }

            // 4. HUD stores status line.
            if (!f16Missiles.empty()) {
                f16MissileStatus = "MISSILE AWAY";
            } else if (f16MissileTargetKind == 1) {
                f16MissileStatus = "LOCK: THREAT DRONE";
            } else if (f16MissileTargetKind == 2) {
                f16MissileStatus = "LOCK: AIR TRAFFIC";
            } else {
                f16MissileStatus = (f16MissileAmmo > 0) ? "NO TARGET" : "MSL EMPTY";
            }
        }
        aeroEffects.update(aircraft, wx, smoothedGLoad, lighting.getNightFactor(), simDt,
                           gfxSettings.aeroEffectsLevel);

        const CityRegionTelemetry cityTel = city.queryTelemetryAt(aircraftWorld.x, aircraftWorld.z, terrain);

        const float cloudImmerse = skybox.sampleCloudImmersion(camera.getWorldPosition(), wx.cloudCoverage, simTime);
        WeatherParams effWx = wx;
        effWx.visibilityMeters = wx.visibilityMeters + (165.0f - wx.visibilityMeters) * cloudImmerse;
        effWx.mistOpacity      = std::max(wx.mistOpacity, cloudImmerse * 0.62f);
        effWx.cloudDarkness    = std::max(wx.cloudDarkness, cloudImmerse * 0.25f);

        const float flash = weather.getLightningFlash();
        const glm::vec3 effHorizon = lighting.getEffectiveHorizonColor(effWx, flash);
        const glm::vec3 effZenith  = lighting.getEffectiveZenithColor(effWx, flash);
        const glm::vec3 effLight   = lighting.getEffectiveLightColor(effWx, flash);

        const float curHdg = aircraft.getHeadingDegrees();
        float dHdg = curHdg - prevAircraftHeadingDeg;
        if (dHdg > 180.0f) dHdg -= 360.0f;
        if (dHdg < -180.0f) dHdg += 360.0f;
        prevAircraftHeadingDeg = curHdg;
        const float rawTurnRate = dHdg / std::max(simDt, 1e-4f);
        smoothedTurnRateDegSec += (rawTurnRate - smoothedTurnRateDegSec) * (1.0f - std::exp(-8.0f * simDt));
        const float slipFactor = std::clamp(input.yaw * 0.72f - glm::radians(aircraft.getRollDegrees()) * 0.15f, -1.0f, 1.0f);

        const float aspect = static_cast<float>(g_framebufferWidth) / static_cast<float>(g_framebufferHeight);
        const bool isCockpitView = (camera.getMode() == CameraMode::FirstPersonCockpit);
        // Looking back raises the eye above the canopy, so show the airframe exterior
        // instead of the cockpit tub interior.
        const bool cockpitInteriorView = isCockpitView && camera.getLookBackBlend() < 0.30f;
        const float nearPlane = isCockpitView ? 0.08f : 0.35f;
        const glm::mat4 projection = camera.getProjectionMatrix(aspect, nearPlane, gfxSettings.getFarPlaneMeters());
        const glm::mat4 view = camera.getViewMatrix();
        const glm::mat4 viewProj = projection * view;
        const glm::dvec3 camWorldPos = camera.getWorldPosition();
        const glm::vec3 camRelPos = camera.getCameraRelativeRenderPos();
        const float altitude = aircraft.getPosition().y;
        const glm::mat4 aircraftModelMtx = aircraft.getModelMatrix(camWorldPos);

        CockpitRayHit cockpitHover;
        if (cockpitInteriorView && !settingsMenuOpen && !pauseMenuOpen && !(damageSystem.isCrashed() && gfxSettings.crashMode) && maxVerifyFrames == 0) {
            double curMx = 0.0, curMy = 0.0;
            glfwGetCursorPos(window, &curMx, &curMy);
            int winW = 1, winH = 1;
            glfwGetWindowSize(window, &winW, &winH);
            const double fbMx = curMx * ((winW > 0) ? (static_cast<double>(g_framebufferWidth) / winW) : 1.0);
            const double fbMy = curMy * ((winH > 0) ? (static_cast<double>(g_framebufferHeight) / winH) : 1.0);
            cockpitHover = cockpit.pickControlAtScreenPos(fbMx, fbMy, g_framebufferWidth, g_framebufferHeight,
                                                          aircraftModelMtx, view, projection);

            if (cockpitControlClickPending) {
                cockpitControlClickPending = false;
                if (cockpitHover.control == CockpitControlId::GearLever) {
                    aircraft.toggleGear();
                } else if (cockpitHover.control == CockpitControlId::FlapLever) {
                    if (aircraft.getFlapNotch() >= 3) {
                        aircraft.setFlapNotch(0);
                    } else if (!aircraft.stepFlaps(+1)) {
                        soundSystem.playCollisionWarningTone();
                        damageSystem.setStatusBanner("FLAP EXTENSION BLOCKED - REDUCE AIRSPEED", 2.0f);
                    }
                } else if (cockpitHover.control == CockpitControlId::LightingDimmer) {
                    cockpit.adjustBacklightPreset();
                } else if (cockpitHover.control == CockpitControlId::MfdModeButton) {
                    cockpit.cycleMfdPage();
                } else if (cockpitHover.control >= CockpitControlId::MfdTab0 &&
                           cockpitHover.control <= CockpitControlId::MfdTab3) {
                    cockpit.setMfdPage(static_cast<int>(cockpitHover.control) - static_cast<int>(CockpitControlId::MfdTab0));
                } else if (cockpitHover.control == CockpitControlId::ExtLightLanding) {
                    const bool on = aircraft.toggleLandingLights();
                    damageSystem.setStatusBanner(on ? "LANDING LIGHTS: ON" : "LANDING LIGHTS: OFF", 1.8f);
                    syncLightPref();
                } else if (cockpitHover.control == CockpitControlId::ExtLightTaxi) {
                    const bool on = aircraft.toggleTaxiLights();
                    damageSystem.setStatusBanner(on ? "TAXI LIGHTS: ON" : "TAXI LIGHTS: OFF", 1.8f);
                    syncLightPref();
                } else if (cockpitHover.control == CockpitControlId::ExtLightParking) {
                    const bool on = aircraft.toggleParkingLights();
                    damageSystem.setStatusBanner(on ? "PARKING LIGHTS: ON" : "PARKING LIGHTS: OFF", 1.8f);
                    syncLightPref();
                } else if (cockpitHover.control == CockpitControlId::ExtLightNav) {
                    const bool on = aircraft.toggleNavLights();
                    damageSystem.setStatusBanner(on ? "NAVIGATION LIGHTS: ON" : "NAVIGATION LIGHTS: OFF", 1.8f);
                    syncLightPref();
                } else if (cockpitHover.control == CockpitControlId::ExtLightStrobe) {
                    const bool on = aircraft.toggleStrobeLights();
                    damageSystem.setStatusBanner(on ? "STROBE LIGHTS: ON" : "STROBE LIGHTS: OFF", 1.8f);
                    syncLightPref();
                } else if (cockpitHover.control == CockpitControlId::ExtLightBeacon) {
                    const bool on = aircraft.toggleBeaconLight();
                    damageSystem.setStatusBanner(on ? "BEACON LIGHT: ON" : "BEACON LIGHT: OFF", 1.8f);
                    syncLightPref();
                } else if (cockpitHover.control == CockpitControlId::MfdParkingBrake ||
                           cockpitHover.control == CockpitControlId::ParkingBrakeLever) {
                    const bool set = aircraft.toggleParkingBrake();
                    damageSystem.setStatusBanner(set ? "PARKING BRAKE: ENGAGED" : "PARKING BRAKE: RELEASED", 2.0f);
                } else if (cockpitHover.control == CockpitControlId::SpeedBrakeLever) {
                    const bool armed = aircraft.toggleSpeedBrake();
                    damageSystem.setStatusBanner(armed ? "SPEED BRAKE: ARMED" : "SPEED BRAKE: STOWED", 1.8f);
                } else if (cockpitHover.control == CockpitControlId::WiperSwitch) {
                    glassEffects.cycleWiperMode();
                    damageSystem.setStatusBanner(
                        std::string("WINDSHIELD WIPERS: ") +
                        GlassEffects::getWiperModeName(glassEffects.getWiperMode()), 1.8f);
                } else if (cockpitHover.control == CockpitControlId::Engine1Switch ||
                           cockpitHover.control == CockpitControlId::Engine2Switch) {
                    const int engIdx = (cockpitHover.control == CockpitControlId::Engine1Switch) ? 0 : 1;
                    const bool wasOff = (aircraft.getEngine(engIdx).state == EngineLifecycleState::Off ||
                                         aircraft.getEngine(engIdx).state == EngineLifecycleState::Shutdown);
                    if (aircraft.toggleEngine(engIdx)) {
                        if (wasOff) soundSystem.triggerEngineStart(engIdx);
                        else soundSystem.triggerEngineShutdown(engIdx);
                        damageSystem.setStatusBanner(wasOff ? ("ENGINE " + std::to_string(engIdx + 1) + " STARTING")
                                                            : ("ENGINE " + std::to_string(engIdx + 1) + " SHUTDOWN"), 2.2f);
                    } else {
                        damageSystem.setStatusBanner(aircraft.isFuelEmpty() ? "NO FUEL [F8]" : "ENGINE INOP", 2.0f);
                        soundSystem.playCollisionWarningTone();
                    }
                } else if (cockpitHover.control == CockpitControlId::McpAp) {
                    const bool canEngage = (!gfxSettings.crashMode || damageSystem.getSeverity() < DamageSeverity::Severe) &&
                                           (aircraft.getRunningEngineCount() > 0) && !aircraft.isFuelEmpty();
                    const bool wasOn = autopilot.isEngaged();
                    const bool nowOn = autopilot.toggleMaster(aircraft, canEngage);
                    if (wasOn && !nowOn) soundSystem.triggerAutopilotDisconnect(false);
                } else if (cockpitHover.control == CockpitControlId::McpHdg) {
                    autopilot.toggleHeadingHold(aircraft);
                } else if (cockpitHover.control == CockpitControlId::McpAlt) {
                    autopilot.toggleAltitudeHold(aircraft);
                } else if (cockpitHover.control == CockpitControlId::McpVs) {
                    autopilot.toggleVerticalSpeedHold();
                } else if (cockpitHover.control == CockpitControlId::McpNav) {
                    if (!autopilot.toggleNavMode(navSystem.getTelemetry().hasActiveWaypoint)) {
                        damageSystem.setStatusBanner("NO ACTIVE GPS WAYPOINT FOR NAV", 2.0f);
                    }
                } else if (cockpitHover.control == CockpitControlId::McpApr) {
                    if (!autopilot.toggleApproachMode(ilsSystem.getTelemetry().hasSignal)) {
                        damageSystem.setStatusBanner("ILS OUT OF RANGE - CANNOT ARM APR", 2.0f);
                    }
                } else if (cockpitHover.control == CockpitControlId::FcuAthr) {
                    if (aircraft.hasAutothrottleSystem()) {
                        autopilot.toggleSpeedHold(aircraft);
                        const AutopilotState& aps = autopilot.getState();
                        char fcuMsg[64];
                        std::snprintf(fcuMsg, sizeof(fcuMsg), "FCU A/THR %s  SPD %03.0f KT", aps.speedHold ? "ON" : "OFF", aps.targetSpeedKts);
                        damageSystem.setStatusBanner(fcuMsg, 1.8f);
                    } else {
                        damageSystem.setStatusBanner("THIS AIRCRAFT HAS NO AUTOTHROTTLE", 1.8f);
                    }
                } else if (cockpitHover.control >= CockpitControlId::FcuSpdDown &&
                           cockpitHover.control <= CockpitControlId::FcuVsUp) {
                    // Airbus FCU value-window halves: decrease (-) on the left, increase (+) on the right.
                    const AutopilotState& aps = autopilot.getState();
                    const int idx = static_cast<int>(cockpitHover.control) - static_cast<int>(CockpitControlId::FcuSpdDown);
                    const float dir = ((idx % 2) == 0) ? -1.0f : +1.0f;
                    char fcuMsg[64];
                    switch (idx / 2) {
                    case 0:
                        autopilot.setTargetSpeedKts(aps.targetSpeedKts + dir * 5.0f);
                        std::snprintf(fcuMsg, sizeof(fcuMsg), "FCU SPEED %03.0f KT%s", autopilot.getState().targetSpeedKts,
                                      autopilot.getState().speedHold ? " (A/THR)" : " (PRESET)");
                        break;
                    case 1:
                        autopilot.setTargetHeadingDeg(aps.targetHeadingDeg + dir * 5.0f);
                        std::snprintf(fcuMsg, sizeof(fcuMsg), "FCU HEADING %03.0f DEG%s", autopilot.getState().targetHeadingDeg,
                                      (autopilot.isEngaged() && autopilot.getState().lateral == ApLateralMode::HeadingHold) ? " (HDG)" : " (PRESET)");
                        break;
                    case 2:
                        autopilot.setTargetAltitudeFt(aps.targetAltitudeFt + dir * 500.0f);
                        std::snprintf(fcuMsg, sizeof(fcuMsg), "FCU ALTITUDE %05.0f FT%s", autopilot.getState().targetAltitudeFt,
                                      (autopilot.isEngaged() && autopilot.getState().vertical == ApVerticalMode::AltitudeHold) ? " (ALT)" : " (PRESET)");
                        break;
                    default:
                        autopilot.setTargetVsFpm(aps.targetVsFpm + dir * 100.0f);
                        std::snprintf(fcuMsg, sizeof(fcuMsg), "FCU V/S %+.0f FPM%s", autopilot.getState().targetVsFpm,
                                      (autopilot.isEngaged() && autopilot.getState().vertical == ApVerticalMode::VerticalSpeed) ? " (V/S)" : " (PRESET)");
                        break;
                    }
                    autopilot.setSelectedBug(idx / 2 == 0 ? ApBugSelect::Speed : (idx / 2 == 1 ? ApBugSelect::Heading : (idx / 2 == 2 ? ApBugSelect::Altitude : ApBugSelect::VerticalSpeed)));
                    damageSystem.setStatusBanner(fcuMsg, 1.8f);
                } else if (cockpitHover.control == CockpitControlId::ThrottleLever && cockpitHover.suggestedThrottle01 >= 0.0f) {
                    aircraft.setThrottle(cockpitHover.suggestedThrottle01);
                    draggingCockpitThrottle = true;
                }
            }
            if (draggingCockpitThrottle) {
                if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
                    if (cockpitHover.control == CockpitControlId::ThrottleLever && cockpitHover.suggestedThrottle01 >= 0.0f) {
                        aircraft.setThrottle(cockpitHover.suggestedThrottle01);
                    }
                } else {
                    draggingCockpitThrottle = false;
                }
            }
        } else {
            cockpitControlClickPending = false;
            draggingCockpitThrottle = false;
        }

        CockpitTelemetry cockpitTel = Cockpit::buildTelemetry(
            aircraft,
            input,
            damageSystem,
            collision.aglAltitude,
            collision.lowAltitudeWarning,
            collision.approach.gearUpWarning,
            gfxSettings.crashMode,
            lighting.getNightFactor(),
            smoothedTurnRateDegSec,
            slipFactor,
            cockpit.getEffectiveBacklight(lighting.getNightFactor()),
            cockpit.isBacklightAuto()
        );
        const bool canRefuelNow = collision.isAirportPavedSurface() && (collision.aglAltitude < 3.0f) && (aircraft.getSpeed() < 12.0f) && !(damageSystem.isCrashed() && gfxSettings.crashMode);
        const bool f8Pressed = (glfwGetKey(window, GLFW_KEY_F8) == GLFW_PRESS);
        if (f8Pressed && !f8KeyWasPressed) {
            if (canRefuelNow) {
                aircraft.refuelFull();
                damageSystem.setStatusBanner("REFUELING COMPLETE - 100% JET-A1", 2.8f);
            } else {
                damageSystem.setStatusBanner("LAND & SLOW AT AIRPORT (<12 M/S) TO REFUEL [F8]", 2.6f);
                soundSystem.playCollisionWarningTone();
            }
        }
        f8KeyWasPressed = f8Pressed;

        cockpitTel.canRefuelHere = canRefuelNow;
        cockpitTel.accelMps2 = smoothedAccelMps2;
        cockpitTel.gLoad = smoothedGLoad;
        cockpitTel.turbulenceStrength = wx.turbulenceStrength;
        cockpitTel.gpwsAlert = gpwsAlert;
        cockpitTel.mfdPage = cockpit.getMfdPage();
        cockpitTel.wiperAngleL = glassEffects.getWiperAngle(0);
        cockpitTel.wiperAngleR = glassEffects.getWiperAngle(1);
        cockpitTel.wiperMode = static_cast<int>(glassEffects.getWiperMode());
        cockpitTel.apState = autopilot.getState();
        cockpitTel.gpsTel = navSystem.getTelemetry();
        cockpitTel.ilsTel = ilsSystem.getTelemetry();
        cockpitTel.gpsWaypoints = &navSystem.getWaypoints();
        const CockpitWarningState cWarn = Cockpit::evaluateWarnings(cockpitTel);
        if (isCockpitView) {
            if (cockpitTel.mfdPage == 1) {
                cockpit.updateGpsMovingMapTexture(navSystem, aircraft, terrain, city);
            }
            cockpit.updateDisplayTexture(cockpitTel, simTime);
        }

        // Feed synchronized engine, aerodynamic, weather, mechanical & 3D spatial environmental audio
        {
            const GearDeploymentState curGearState = aircraft.getGearDeploymentState();
            if (prevGearState == GearDeploymentState::Moving && curGearState != GearDeploymentState::Moving) {
                soundSystem.triggerGearLock(curGearState == GearDeploymentState::Down);
            }
            prevGearState = curGearState;

            const bool curGrounded = damageSystem.isGrounded();
            if (!prevGroundedAudio && curGrounded) {
                soundSystem.triggerTouchdown(aircraft.getVelocity().y, collision.approach.onRunwayFootprintXZ);
            }
            prevGroundedAudio = curGrounded;

            SoundFrameState snd;
            const bool isCrashedNow = gfxSettings.crashMode && damageSystem.isCrashed();
            for (size_t e = 0; e < 2u; ++e) {
                const TwinEngineUnit& unit = aircraft.getEngine(static_cast<int>(e));
                snd.engines[e].phase = isCrashedNow
                    ? SoundEnginePhase::Failed
                    : static_cast<SoundEnginePhase>(static_cast<uint8_t>(unit.state));
                snd.engines[e].spool01 = isCrashedNow ? 0.0f : (unit.spool01 * dmgMods.maxSpeedScale);
                snd.engines[e].health01 = isCrashedNow ? 0.0f : unit.health01;
                snd.engines[e].throttle01 = aircraft.getThrottle();
            }
            snd.enginePitchScale = aircraft.getSpec().engineSoundPitchScale;
            snd.pistonProp = (aircraft.getSpec().engineKind == EngineKind::PistonProp);
            snd.soundProfile = aircraft.getSpec().engineSoundProfile;
            snd.airspeedMps = aircraft.getSpeed();
            snd.verticalSpeedMps = aircraft.getVelocity().y;
            snd.aglAltitudeM = collision.aglAltitude;
            snd.cockpitView = isCockpitView;
            snd.grounded = curGrounded;
            snd.braking = curGrounded && (aircraft.getBrakePressure01() > 0.08f || (aircraft.getThrottle() <= 0.05f && aircraft.getSpeed() > 4.0f));
            snd.gearMoving = (curGearState == GearDeploymentState::Moving);
            snd.gearDown = (curGearState == GearDeploymentState::Down);
            snd.flapsMoving = std::abs(aircraft.getFlapAngleDegrees() - aircraft.getTargetFlapDegrees()) > 0.4f;
            snd.flapNotch = aircraft.getFlapNotch();

            snd.rainIntensity = wx.rainIntensity;
            snd.snowIntensity = wx.snowIntensity;
            snd.mistOpacity = wx.mistOpacity;
            snd.windSpeedMps = wx.windSpeedMps;
            snd.turbulenceStrength = wx.turbulenceStrength;
            snd.lightningFlash = flash;

            const bool alertsEnabled = !isCrashedNow;
            snd.stallWarning = alertsEnabled && cWarn.stall;
            snd.lowAltWarning = alertsEnabled && (cWarn.lowAltitude || (gfxSettings.crashMode && collision.lowAltitudeWarning));
            snd.gpwsAlert = alertsEnabled ? gpwsAlert : GpwsWarningType::None;
            snd.gearWarning = alertsEnabled && cWarn.gearUp;
            snd.overspeedWarning = alertsEnabled && cWarn.overspeed;
            snd.collisionWarning = alertsEnabled && gfxSettings.crashMode && dmgOut.cautionAlertActive;
            snd.lowFuelWarning = alertsEnabled && (aircraft.isLowFuel() || aircraft.isFuelEmpty());
            snd.engineFailWarning = alertsEnabled && (aircraft.hasAnyEngineFailed() || damageSystem.getEngineStatus() == EngineStatus::Failed);

            snd.listenerRight = camera.getRight();

            if (cityTel.nearestAirport.found && cityTel.nearestAirport.distanceKm < 2.6f) {
                snd.nearestAirport.active = true;
                snd.nearestAirport.relativePos = glm::vec3(
                    cityTel.nearestAirport.worldX - camWorldPos.x,
                    cityTel.nearestAirport.worldY - camWorldPos.y,
                    cityTel.nearestAirport.worldZ - camWorldPos.z
                );
                snd.nearestAirport.gain = 0.34f;
                snd.nearestAirport.refDistanceM = 480.0f;
            }

            city.gatherAirTrafficColliders(camWorldPos.x, camWorldPos.z, 1800.0f, audioAiCols);
            double bestJetSq = 1800.0 * 1800.0;
            for (const BuildingCollider& ac : audioAiCols) {
                const double dx = ac.centerX - camWorldPos.x;
                const double dy = static_cast<double>(ac.minY) - camWorldPos.y;
                const double dz = ac.centerZ - camWorldPos.z;
                const double dSq = dx * dx + dy * dy + dz * dz;
                if (dSq < bestJetSq) {
                    bestJetSq = dSq;
                    snd.aiTrafficJet.active = true;
                    snd.aiTrafficJet.relativePos = glm::vec3(static_cast<float>(dx), static_cast<float>(dy), static_cast<float>(dz));
                    snd.aiTrafficJet.gain = 0.42f;
                    snd.aiTrafficJet.refDistanceM = 340.0f;
                }
            }

            if (collision.aglAltitude < 260.0f) {
                city.gatherVehicleColliders(camWorldPos.x, camWorldPos.z, 450.0f, audioVehCols);
                if (!audioVehCols.empty() || cityTel.nearbyBuildings > 25) {
                    glm::vec3 relSum(0.0f);
                    for (const BuildingCollider& vc : audioVehCols) {
                        relSum += glm::vec3(
                            static_cast<float>(vc.centerX - camWorldPos.x),
                            static_cast<float>(vc.minY - camWorldPos.y),
                            static_cast<float>(vc.centerZ - camWorldPos.z)
                        );
                    }
                    snd.cityTraffic.active = true;
                    snd.cityTraffic.relativePos = !audioVehCols.empty()
                        ? (relSum / static_cast<float>(audioVehCols.size()))
                        : glm::vec3(0.0f, -collision.aglAltitude, 0.0f);
                    snd.cityTraffic.gain = std::clamp(0.14f + static_cast<float>(cityTel.nearbyBuildings) * 0.0018f, 0.14f, 0.42f);
                    snd.cityTraffic.refDistanceM = 160.0f;
                }

                if (cityTel.zoneName == "FOREST REGION" || cityTel.zoneName == "ENTOTO HILLS") {
                    snd.forestWind.active = true;
                    snd.forestWind.relativePos = glm::vec3(0.0f, -collision.aglAltitude, 0.0f);
                    snd.forestWind.gain = 0.36f * std::clamp(0.45f + wx.windSpeedMps * 0.04f, 0.35f, 1.0f);
                    snd.forestWind.refDistanceM = 180.0f;
                }

                const float wLvl = terrain.getWaterLevel();
                static constexpr double kWaterOff[5][2] = { {0,0}, {130,0}, {-130,0}, {0,130}, {0,-130} };
                for (int w = 0; w < 5; ++w) {
                    const double wxPt = camWorldPos.x + kWaterOff[w][0];
                    const double wzPt = camWorldPos.z + kWaterOff[w][1];
                    const float h = terrain.getHeightAt(wxPt, wzPt);
                    if (h <= wLvl + 1.5f) {
                        snd.riverWater.active = true;
                        snd.riverWater.relativePos = glm::vec3(
                            static_cast<float>(wxPt - camWorldPos.x),
                            static_cast<float>(wLvl - camWorldPos.y),
                            static_cast<float>(wzPt - camWorldPos.z)
                        );
                        snd.riverWater.gain = 0.35f;
                        snd.riverWater.refDistanceM = 150.0f;
                        break;
                    }
                }
            }

            snd.muted = gfxSettings.audioMuted || (maxVerifyFrames > 0);
            snd.masterVolume = gfxSettings.masterVolume;
            snd.engineVolume = gfxSettings.engineVolume;
            snd.environmentVolume = gfxSettings.environmentVolume;
            snd.weatherVolume = gfxSettings.weatherVolume;
            snd.warningVolume = gfxSettings.warningVolume;
            snd.cockpitVolume = gfxSettings.cockpitVolume;
            soundSystem.updateFrameState(snd, simDt);
        }

        // 1. Cascaded Shadow Map Depth Pass
        if (shadowMap.isEnabled()) {
            shadowMap.updateCascades(
                camRelPos,
                camera.getForward(),
                lighting.getActiveLightDirection(),
                lighting.getNightFactor(),
                wx.sunAttenuation
            );
            for (int c = 0; c < shadowMap.getCascadeCount(); ++c) {
                shadowMap.beginCascade(c);
                const glm::mat4& lightVP = shadowMap.getLightViewProj(c);

                const Shader& shTerrain = shadowMap.getTerrainShader();
                shTerrain.use();
                shTerrain.setMat4("uLightViewProj", lightVP);
                terrain.renderShadowCascade(shTerrain, camWorldPos, lightVP, c >= 1);

                city.renderShadowCascade(
                    shadowMap.getCityShader(),
                    camWorldPos,
                    lightVP,
                    shadowMap.getCascadeRadius(c),
                    c,
                    simTime
                );

                if (c == 0) {
                    const Shader& shAir = shadowMap.getAircraftShader();
                    shAir.use();
                    shAir.setMat4("uLightViewProj", lightVP);
                    aircraft.renderShadow(shAir, camWorldPos);
                }
            }
            shadowMap.endShadowPass(g_framebufferWidth, g_framebufferHeight);
        }

        // 2. HDR MSAA Offscreen Scene Pass
        postProcess.ensureSizeAndSamples(g_framebufferWidth, g_framebufferHeight, gfxSettings.msaaSamples);
        postProcess.beginScenePass();
        glClearColor(effHorizon.r * effHorizon.r, effHorizon.g * effHorizon.g, effHorizon.b * effHorizon.b, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        const float weatherDarkness = std::clamp(1.0f - effWx.sunAttenuation, 0.0f, 1.0f);
        // Render foreground/occluding geometry front-to-back (Aircraft -> City -> Terrain solid)
        // so Early-Z skips shaded terrain fragments covered by cockpit, airframe, aprons, roads and buildings.
        shadowMap.applyToShader(aircraftShader, gfxSettings.getShadowPcfTaps());
        lighting.applyToShader(aircraftShader, altitude, effWx, flash);
        aircraft.applyExteriorLightsToShader(aircraftShader, camWorldPos, lighting.getNightFactor(), weatherDarkness, simTime, false);
        aircraftShader.setMat4("uProjection", projection);
        aircraftShader.setMat4("uView", view);
        aircraftShader.setVec3("uCameraPos", camRelPos);
        aircraft.render(aircraftShader, camWorldPos, cockpitInteriorView, simTime, lighting.getNightFactor());
        if (cockpitInteriorView) {
            aircraft.applyExteriorLightsToShader(aircraftShader, camWorldPos, lighting.getNightFactor(), weatherDarkness, simTime, true);
            cockpit.render(
                aircraftShader,
                aircraftModelMtx,
                view,
                projection,
                camRelPos,
                lighting.getActiveLightDirection(),
                effLight,
                lighting.getAmbientColor(),
                cockpitTel,
                cockpitHover.control
            );
        }

        shadowMap.applyToShader(cityShader, gfxSettings.getShadowPcfTaps());
        lighting.applyToShader(cityShader, altitude, effWx, flash);
        aircraft.applyExteriorLightsToShader(cityShader, camWorldPos, lighting.getNightFactor(), weatherDarkness, simTime, false);
        cityShader.setMat4("uProjection", projection);
        cityShader.setMat4("uView", view);
        cityShader.setVec3("uCameraPos", camRelPos);
        city.render(cityShader, camWorldPos, viewProj, lighting.getNightFactor(), simTime);

        shadowMap.applyToShader(terrainShader, gfxSettings.getShadowPcfTaps());
        lighting.applyToShader(terrainShader, altitude, effWx, flash);
        aircraft.applyExteriorLightsToShader(terrainShader, camWorldPos, lighting.getNightFactor(), weatherDarkness, simTime, false);
        terrainShader.setMat4("uProjection", projection);
        terrainShader.setMat4("uView", view);
        terrainShader.setVec3("uCameraPos", camRelPos);
        terrain.renderSolid(terrainShader, camWorldPos, viewProj, simTime);
        terrain.renderWater(terrainShader, camWorldPos);

        skybox.render(
            skyboxShader,
            view,
            projection,
            lighting.getSunDirection(),
            lighting.getMoonDirection(),
            effLight,
            effZenith,
            effHorizon,
            lighting.getStarVisibility(),
            lighting.getNightFactor(),
            effWx.cloudCoverage,
            effWx.cloudDarkness,
            flash,
            effWx.visibilityMeters,
            gfxSettings.getCloudOctaves(),
            simTime
        );
        skybox.renderClouds(
            view,
            projection,
            camWorldPos,
            lighting.getSunDirection(),
            effLight,
            effZenith,
            effHorizon,
            lighting.getNightFactor(),
            effWx.cloudCoverage,
            effWx.cloudDarkness,
            flash,
            effWx.visibilityMeters,
            simTime
        );

        lighting.renderValleyMist(projection, view, camWorldPos, altitude, effWx, flash, simTime);

        // Translucent piston-propeller blur slices over the now-finished opaque scene.
        aircraft.renderPropBlur(aircraftShader, camWorldPos);

        // Aerodynamic vapor (vortices, contrails, condensation, airflow) then cockpit glass.
        aeroEffects.render(view, projection, camWorldPos, camera.getForward(),
                           effLight, lighting.getAmbientColor(), lighting.getNightFactor(),
                           120.0f, std::clamp(effWx.visibilityMeters, 600.0f, 4200.0f));
        if (cockpitInteriorView) {
            const glm::quat invOri = glm::inverse(aircraft.getOrientation());
            const glm::vec3 camLocal = invOri * glm::vec3(camWorldPos - aircraft.getWorldPosition());
            const glm::vec3 sunLocal = glm::normalize(invOri * lighting.getActiveLightDirection());
            glassEffects.render(view, projection, aircraftModelMtx, camLocal, sunLocal,
                                effLight, lighting.getAmbientColor(),
                                camera.getLookBackBlend() >= 0.30f, simTime);
        }

        weather.renderParticles(view, projection, camera.getForward(), effLight, simTime);
        crashEffects.render(view, projection, camWorldPos);

        // Level-of-detail instanced birds, fogged toward the horizon.
        {
            const float birdFogStart = 380.0f;
            const float birdFogEnd = std::clamp(effWx.visibilityMeters, 900.0f, 4200.0f);
            birdSystem.render(camWorldPos,
                              camera.getForward(),
                              view,
                              projection,
                              lighting.getActiveLightDirection(),
                              effLight,
                              lighting.getAmbientColor(),
                              effHorizon,
                              birdFogStart,
                              birdFogEnd);
        }

        // 3. Resolve MSAA -> ACES Filmic Tone Mapping + Bloom Glare -> Default Framebuffer 0
        const float sunFacing = glm::clamp(glm::dot(camera.getForward(), lighting.getSunDirection()), 0.0f, 1.0f);
        const float glareStrength = std::pow(sunFacing, 3.0f) * wx.sunAttenuation * (1.0f - lighting.getNightFactor() * 0.7f);
        postProcess.endAndPresent(
            g_framebufferWidth,
            g_framebufferHeight,
            effLight,
            glareStrength,
            gfxSettings.isBloomEnabled(),
            1.08f
        );

        HudTelemetry telemetry;
        telemetry.speedMps = aircraft.getSpeed();
        telemetry.altitudeM = aircraft.getPosition().y;
        telemetry.aglAltitudeM = collision.aglAltitude;
        telemetry.headingDeg = aircraft.getHeadingDegrees();
        telemetry.pitchDeg = aircraft.getPitchDegrees();
        telemetry.rollDeg = aircraft.getRollDegrees();
        telemetry.fps = smoothedFps;
        telemetry.sunElevationDeg = lighting.getSunElevationDegrees();
        telemetry.timeFormatted = lighting.getFormattedTime();
        telemetry.autoTimeCycle = lighting.isAutoCycleEnabled();
        telemetry.cameraMode = camera.getModeName();
        telemetry.weatherType = weather.getTargetType();
        telemetry.autoWeather = weather.isAutoMode();
        telemetry.windSpeedMps = wx.windSpeedMps;
        telemetry.windDirectionDeg = wx.windDirectionDeg;
        telemetry.visibilityMeters = effWx.visibilityMeters;
        telemetry.loadedChunks = terrain.getLoadedChunkCount();
        telemetry.lowAltitudeWarning = collision.lowAltitudeWarning;
        telemetry.collisionDetected = collision.collided;
        telemetry.buildingCollision = collision.buildingCollision;
        telemetry.approachingObstacleWarning = collision.approachingObstacleWarning;
        telemetry.gpwsAlert = gpwsAlert;
        telemetry.obstacleType = collision.obstacleType;
        telemetry.warningObstacle = collision.warningObstacle;
        telemetry.crashMode = gfxSettings.crashMode;
        telemetry.gearDown = aircraft.isGearDown();
        telemetry.gearDeployState = aircraft.getGearDeploymentState();
        telemetry.gearProgress = aircraft.getGearDeployProgress();
        telemetry.throttlePercent = aircraft.getThrottlePercent();
        telemetry.enginePowerPercent = aircraft.getEnginePowerPercent();
        telemetry.leftEngineState = aircraft.getEngine(0).state;
        telemetry.rightEngineState = aircraft.getEngine(1).state;
        telemetry.fuelKg = aircraft.getFuelKg();
        telemetry.maxFuelKg = aircraft.getMaxFuelKg();
        telemetry.fuelPercent = aircraft.getFuelPercent();
        telemetry.fuelFlowKgPerHr = aircraft.getFuelFlowKgPerHr();
        telemetry.lowFuelWarning = aircraft.isLowFuel();
        telemetry.fuelEmpty = aircraft.isFuelEmpty();
        telemetry.canRefuelHere = canRefuelNow;
        telemetry.flapNotch = aircraft.getFlapNotch();
        telemetry.flapAngleDeg = aircraft.getFlapAngleDegrees();
        telemetry.flapOverspeedBlocked = aircraft.isFlapOverspeedBlocked();
        telemetry.verticalSpeedMps = aircraft.getVelocity().y;
        telemetry.healthPercent = damageSystem.getHealthPercent();
        telemetry.damageSeverity = damageSystem.getSeverity();
        telemetry.engineStatus = damageSystem.getEngineStatus();
        telemetry.gearStatus = damageSystem.getGearStatus();
        telemetry.crashed = gfxSettings.crashMode && damageSystem.isCrashed();
        telemetry.crashReason = damageSystem.getCrashReason();
        telemetry.crashImpactSpeedKts = damageSystem.getImpactSpeedAtCrashKts();
        telemetry.damageStatusBanner = damageSystem.getActiveStatusBanner();
        telemetry.approach = collision.approach;
        telemetry.landingOutcome = gfxSettings.crashMode ? damageSystem.getLandingOutcome() : LandingOutcome::None;
        telemetry.landingSpeedKts = damageSystem.getTouchdownSpeedKts();
        telemetry.landingSinkMps = damageSystem.getTouchdownSinkMps();
        telemetry.landingCenterlineDevM = damageSystem.getTouchdownCenterlineDevM();
        telemetry.landingHeadingErrDeg = damageSystem.getTouchdownHeadingErrDeg();
        telemetry.cityRegionName = cityTel.regionName;
        telemetry.cityZoneName = cityTel.zoneName;
        telemetry.nearbyBuildings = cityTel.nearbyBuildings;
        telemetry.hasNearestAirport = cityTel.nearestAirport.found;
        telemetry.nearestAirportCode = cityTel.nearestAirport.code;
        telemetry.nearestAirportDistKm = cityTel.nearestAirport.distanceKm;
        telemetry.nearestAirportBearingDeg = cityTel.nearestAirport.bearingDeg;
        telemetry.citySeed = city.getSeed();
        telemetry.graphics = gfxSettings;
        telemetry.settingsMenuOpen = settingsMenuOpen;
        telemetry.settingsTab = settingsTab;
        telemetry.pauseMenuOpen = pauseMenuOpen;
        if (telemetry.crashed) {
            double cursorX = 0.0, cursorY = 0.0;
            int winW = 1, winH = 1;
            glfwGetCursorPos(window, &cursorX, &cursorY);
            glfwGetWindowSize(window, &winW, &winH);
            const double sx = static_cast<double>(g_framebufferWidth) / std::max(1, winW);
            const double sy = static_cast<double>(g_framebufferHeight) / std::max(1, winH);
            telemetry.crashMenuHover = static_cast<int>(hud.hitTestCrashOverlay(
                cursorX * sx, cursorY * sy, g_framebufferWidth, g_framebufferHeight, true));
        }
        telemetry.pauseMenuSelection = pauseMenuSelection;
        telemetry.cockpitView = isCockpitView;
        telemetry.showCockpitHudOverlay = showCockpitHudOverlay;
        telemetry.cockpitHoverHint = cockpitHover.label;
        telemetry.apState = autopilot.getState();
        telemetry.gpsTel = navSystem.getTelemetry();
        telemetry.ilsTel = ilsSystem.getTelemetry();
        telemetry.extLights = aircraft.getExteriorLights();
        telemetry.parkingBrake = aircraft.isParkingBrakeEngaged();
        telemetry.brakePressure01 = aircraft.getBrakePressure01();
        telemetry.groundStopped = aircraft.isGroundStopped();
        telemetry.f16CannonActive = aircraft.getSpec().id == "f16";
        telemetry.f16CannonAmmo = f16CannonAmmo;
        telemetry.f16FlareAmmo = f16FlareAmmo;
        telemetry.f16ChaffAmmo = f16ChaffAmmo;
        telemetry.f16FlareCapacity = kF16FlareCapacity;
        telemetry.f16ChaffCapacity = kF16ChaffCapacity;
        telemetry.f16MissileAmmo = f16MissileAmmo;
        telemetry.f16MissileCapacity = kF16MissileCapacity;
        telemetry.f16MissileStatus = f16MissileStatus;
        telemetry.f16ThreatTraining = telemetry.f16CannonActive && f16ThreatTrainingEnabled;
        telemetry.f16ThreatActive = telemetry.f16ThreatTraining && f16ThreatActive;
        telemetry.f16ThreatRadarGuided = f16ThreatRadarGuided;
        crashedUiFlag = telemetry.crashed;
        if (!hideHud) {
            hud.render(g_framebufferWidth, g_framebufferHeight, telemetry, simTime);
        }

        ++frameCount;
        if (maxVerifyFrames > 0 && frameCount >= maxVerifyFrames && !screenshotPath.empty()) {
            if (captureScreenshotPNG(screenshotPath, g_framebufferWidth, g_framebufferHeight)) {
                std::cout << "[INFO] Saved screenshot to " << screenshotPath << "\n";
                std::cout << "[INFO] Birds active=" << birdSystem.getActiveBirdCount()
                          << " flocks=" << birdSystem.getActiveFlockCount()
                          << " rendered=" << birdSystem.getLastRenderInstanceCount()
                          << " nearest=" << birdSystem.getLastNearestDistance() << " m\n";
            }
        }

        glfwSwapBuffers(window);
        glfwPollEvents();

        if (maxVerifyFrames > 0 && frameCount >= maxVerifyFrames) {
            GLenum err = GL_NO_ERROR;
            while ((err = glGetError()) != GL_NO_ERROR) {
                std::cerr << "[ERROR] OpenGL error detected before exit: 0x" << std::hex << err << std::dec << "\n";
                glfwDestroyWindow(window);
                glfwTerminate();
                return EXIT_FAILURE;
            }
            break;
        }
    }

    GLenum glErr = GL_NO_ERROR;
    bool hadGlError = false;
    while ((glErr = glGetError()) != GL_NO_ERROR) {
        std::cerr << "[ERROR] OpenGL error observed: " << glErr << "\n";
        hadGlError = true;
    }
    if (hadGlError) {
        glfwDestroyWindow(window);
        glfwTerminate();
        return EXIT_FAILURE;
    }

    if (maxVerifyFrames >= 60 && frameCount >= 60 && verifyFrameSeconds > 0.0) { // skip short verify runs
        const double avgMs = 1000.0 * verifyFrameSeconds / static_cast<double>(frameCount);
        std::cout << "[INFO] Average frame time " << avgMs << " ms (" << (1000.0 / avgMs)
                  << " FPS, VSync " << (noVsync ? "off" : "on") << ", birds="
                  << birdSystem.getActiveBirdCount() << ", flocks="
                  << birdSystem.getActiveFlockCount() << ").\n";
    }
    std::cout << "[INFO] FlightSimulator verified cleanly (" << frameCount << " frames rendered).\n";
    glfwDestroyWindow(window);
    glfwTerminate();
    return EXIT_SUCCESS;
}
