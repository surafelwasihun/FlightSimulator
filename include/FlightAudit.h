#pragma once

#include "Aircraft.h"
#include "Autopilot.h"
#include "Camera.h"
#include "City.h"
#include "Cockpit.h"
#include "Collision.h"
#include "DamageSystem.h"
#include "GraphicsSettings.h"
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

#include <string>

struct BenchmarkRenderContext {
    struct GLFWwindow* window = nullptr;
    Aircraft* aircraft = nullptr;
    Terrain* terrain = nullptr;
    City* city = nullptr;
    Camera* camera = nullptr;
    Cockpit* cockpit = nullptr;
    Lighting* lighting = nullptr;
    Weather* weather = nullptr;
    HUD* hud = nullptr;
    Skybox* skybox = nullptr;
    ShadowMap* shadowMap = nullptr;
    PostProcess* postProcess = nullptr;
    Shader* terrainShader = nullptr;
    Shader* cityShader = nullptr;
    Shader* aircraftShader = nullptr;
    Shader* skyboxShader = nullptr;
    GraphicsSettings* gfxSettings = nullptr;
    DamageSystem* damageSystem = nullptr;
    NavigationSystem* navSystem = nullptr;
    IlsSystem* ilsSystem = nullptr;
    Autopilot* autopilot = nullptr;
};

namespace FlightAudit {

// Executes the full 15-step continuous HAAB cold-start-to-shutdown flight scenario plus
// Engine Failure Matrix, Autopilot & ILS Edge Cases, Cockpit/Audio sync, and Persistence checks.
// Returns true iff every critical automated assertion passes.
bool runFullIntegrationAudit(Terrain& terrain,
                             City& city,
                             const std::string& screenshotDir = "");

// Airbus A320neo aircraft-specific verification (--verify-a320): runs every check against the
// real A320neo catalog spec and model (engines, throttle, gear, flaps, controls, lights,
// autopilot/FCU targets, takeoff, climb, cruise, ILS approach, landing, rollout and shutdown).
// NOTE: runFullIntegrationAudit() above uses the default twinjet spec, not the A320neo.
bool runA320Verification(Terrain& terrain, City& city);

// Cessna 172 Skyhawk aircraft-specific verification (--verify-c172): checks the piston-prop
// spec/model, engine start/stop, throttle/prop RPM response, fuel burn, flaps and overspeed
// protection, flight controls, brakes and parking brake, takeoff, climb, cruise, no-autopilot
// behaviour, manual approach/touchdown, rollout/shutdown, cockpit telemetry/interior, cameras
// (pilot, copilot, cabin, head-look, exterior orbit) and the piston audio synthesis.
bool runC172Verification(Terrain& terrain, City& city);

// Cross-aircraft regression (--verify-aircraft <id>): takeoff, climb, cruise, autopilot
// engage/disengage, ILS (or manual) approach, touchdown, touchdown speed, gear integrity and
// rollout for one catalog aircraft (bizjet, b737, a320, c172, f16).
bool runAircraftRegression(const std::string& id, Terrain& terrain, City& city);

// Benchmarks real OpenGL 3.3 Core rendering on active GPU/RAM across Quality presets,
// Resolutions, MSAA, Shadow Cascades, Day/Night & 6 Weather states, and Chase/Cockpit camera.
bool runHardwareBenchmark(BenchmarkRenderContext& ctx,
                          int framesPerStage = 30);

} // namespace FlightAudit
