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

// Benchmarks real OpenGL 3.3 Core rendering on active GPU/RAM across Quality presets,
// Resolutions, MSAA, Shadow Cascades, Day/Night & 6 Weather states, and Chase/Cockpit camera.
bool runHardwareBenchmark(BenchmarkRenderContext& ctx,
                          int framesPerStage = 30);

} // namespace FlightAudit
