# PROJECT ARCHITECTURE — FlightSimulator

> **Document scope.** This file is a *read-only* architectural analysis of the existing
> **FlightSimulator** codebase. It was produced by inspecting the sources, headers, shaders,
> build files, persisted config and existing executable metadata.
>
> **What was NOT done:** no C++ source, header, shader or asset was modified; no file was
> deleted or renamed; the executable was **not** rebuilt; the build/test commands below were
> **not** executed during this analysis. Any claim about runtime behaviour is derived from
> reading code, not from a fresh run. Items that could not be confirmed statically are marked
> **UNVERIFIED**.
>
> **Inspection coverage:** 22 `.cpp` files (25,097 lines), 24 headers (3,236 lines) and
> 26 GLSL stages (2,542 lines). All headers were read in full, `main.cpp` was read in full, and
> every other implementation was read in the ranges relevant to its public contract and the
> frame loop. Shader inspection covered uniforms/logic heads plus the complete `post.frag`;
> per-pixel bodies of the largest shaders (`city.frag`, `terrain.frag`, `skybox.frag`) were
> sampled rather than read line-by-line.
>
> Generated: 2026-12-09. Repository root:
> `C:\Users\suraf\.gemini\antigravity\scratch\FlightSimulator`.

---

## 1. Project Overview

**FlightSimulator** is a single-process, real-time Windows desktop flight simulator written in
**C++17** on **OpenGL 3.3 Core Profile**. The player flies a twin-engine T-tail jet over an
infinite procedural heightfield that contains a stylised, hand-authored **Addis Ababa**
metropolitan basin (downtown, Bole commercial belt, Meskel Square/Stadium, residential belt,
countryside, and the Entoto forest/mountain range), a dual-chunk **Bole International Airport
(HAAB)** with two parallel runways, a curved/overpass road network with moving traffic, six
weather states, a continuous 24-hour day/night cycle, a 3D interactive cockpit with live
avionics, a GPS moving map, ILS, an autopilot, GPWS warnings, collision/damage/crash handling,
and a fully procedural stereo audio engine.

The simulation is deliberately **arcade-style**, not a study-level aerodynamic model: velocity
is target-speed driven, lift is not integrated, and vertical motion is a direct "vertical
thruster" input (`R`/`F`). See §8 and §16 for the exact consequences.

### 1.1 Identity and entry point

| Item | Verified value | Source |
|---|---|---|
| Entry point | `int main(int argc, char* argv[])` | `src/main.cpp:2411` |
| Window title | `3D Flight & Realistic Addis Ababa Simulator (OpenGL 3.3 Core)` | `src/main.cpp:2644` |
| GL context | 3.3 Core Profile, forward-compatible not requested | `src/main.cpp:2636-2638` |
| Default framebuffer MSAA | `GLFW_SAMPLES = 0` (MSAA is done in the HDR FBO instead) | `src/main.cpp:2639` |
| VSync | `glfwSwapInterval(1)` | `src/main.cpp:2656` |
| Default window | 1280×720 (from persisted config `resolutionIndex=0`) | `src/GraphicsSettings.cpp:93-107` |
| Discrete-GPU hint | `NvOptimusEnablement = 1`, `AmdPowerXpressRequestHighPerformance = 1` | `src/main.cpp:53-59` |

### 1.2 Actual default startup state (verified in code)

`main()` applies CLI overrides, then loads `flight_settings.cfg`, then applies the spawn pose.

| State | Value | Notes |
|---|---|---|
| Position | `(0, max(280, terrainHeight+150), 220)` metres | `src/main.cpp:2766-2783` |
| Heading | 000° (north) | identity quaternion unless `--start-heading` |
| Airspeed | 95 m/s | `src/main.cpp:2793` |
| Gear | Down | `src/main.cpp:2819` |
| Flaps | Notch 0 (0°) | `src/main.cpp:2821` |
| Engines | Both `Running`, spool 0.42 | `src/main.cpp:2799` |
| Fuel | 2400 kg (100%) | `Aircraft::kMaxFuelCapacityKg` |
| Throttle | 42% | `Aircraft` constructor default |
| Time of day | 10:30, auto cycle ON, 0.08 h/s (~5 min/day) | `include/Lighting.h:57-59` |
| Weather | Sunny, auto OFF | `src/main.cpp:2417` |
| City seed | `1337` | `src/main.cpp:2420` |
| Crash mode | from config (current file: ON) | `flight_settings.cfg:1` |
| Camera | Third-person chase | `include/Camera.h:59` |

> **Important:** the committed `flight_settings.cfg` currently stores `preset=3`, which is
> **ULTRA** in `QualityPreset` (Low=0, Medium=1, High=2, Ultra=3). It also stores 4× MSAA,
> 16× anisotropy, 3 shadow cascades, 2048 px shadows and 1280×720 resolution. Therefore the
> *actual* startup quality is ULTRA-at-720p, even though the README advertises HIGH as the
> default preset. The compiled default (before config load) is HIGH.

### 1.3 Asset resolution

All runtime assets are opened through `AssetPath::resolve()` (`include/AssetPath.h`), which
tries the relative path, then `../<path>`, then `PROJECT_SOURCE_DIR/<path>`, and finally returns
the original relative path. This lets the same binary run from the project root, from `build/`,
or from the VS Code debugger. `CMakeLists.txt` additionally copies `shaders/`, `models/`,
`textures/`, `fonts/` and `sounds/` beside the executable through the `CopyAssets` target.

---

## 2. Folder Structure

```
FlightSimulator/
├─ CMakeLists.txt              # 23-source target, C++17, vcpkg, CopyAssets
├─ CMakePresets.json           # windows-vcpkg-release / -debug (Ninja)
├─ vcpkg.json                  # glfw3, glad[gl-api-33], glm, stb
├─ README.md                   # user-facing features/controls (contains stale claims)
├─ Project_Report.md           # engineering report (performance numbers not re-verified)
├─ flight_settings.cfg         # persisted graphics/audio/GPS/light preferences
├─ Aircraft ... etc.
├─ include/                    # 24 public headers
│  ├─ Aircraft.h  Autopilot.h  BirdSystem.h  Camera.h  City.h  Cockpit.h
│  ├─ Collision.h  CrashEffects.h  DamageSystem.h  FlightAudit.h
│  ├─ GpwsTypes.h  GraphicsSettings.h  HUD.h  IlsSystem.h
│  ├─ Lighting.h  MacroRegionPlan.h  NavigationSystem.h  PostProcess.h
│  ├─ Shader.h  ShadowMap.h  Skybox.h  SoundSystem.h  Terrain.h
│  └─ Weather.h  AssetPath.h
├─ src/                        # 22 implementation units
│  ├─ main.cpp                 # entry point, CLI, input, frame loop, built-in test suites
│  ├─ Aircraft.cpp             # OBJ loading, 6-DOF arcade physics, engines, gear, lights
│  ├─ Terrain.cpp              # infinite heightfield streaming
│  ├─ City.cpp                 # largest unit: procedural city/roads/airport/traffic
│  ├─ Cockpit.cpp              # 3D cockpit geometry + 1024×512 avionics FBO
│  ├─ HUD.cpp                  # 2D overlay, font atlas, settings/crash menus
│  ├─ Shader.cpp  PostProcess.cpp  ShadowMap.cpp  Lighting.cpp  Skybox.cpp
│  ├─ Weather.cpp  Camera.cpp  Collision.cpp  DamageSystem.cpp  CrashEffects.cpp
│  ├─ SoundSystem.cpp          # WinMM waveOut + software DSP mixer
│  ├─ Autopilot.cpp  NavigationSystem.cpp  IlsSystem.cpp  BirdSystem.cpp
│  ├─ GraphicsSettings.cpp     # presets, config load/save
│  └─ FlightAudit.cpp          # A–G integration audit + hardware benchmark
├─ shaders/                    # 28 GLSL stages (see §7.6)
├─ models/                     # aircraft.obj + materials/textures
├─ textures/                   # terrain (grass/rock/sand/snow), skybox cubemap, etc.
├─ fonts/                      # HUD font (stb_truetype atlas)
├─ sounds/gpws/                # 7 spoken GPWS WAV assets
├─ screenshots/                # documentation captures (not used at runtime)
├─ build/                      # existing Ninja build output + FlightSimulator.exe
└─ vcpkg_installed/            # local x64-windows dependency tree
```

Build output already present at analysis time: `build/FlightSimulator.exe`
(1,141,248 bytes, timestamp 2026-12-08 10:13:43) and `build/glfw3.dll`. This only proves an
earlier build existed; it does **not** prove the current sources compile.

---

## 3. Technology Stack

| Layer | Choice | Evidence |
|---|---|---|
| Language | C++17, no compiler extensions | `CMakeLists.txt:19-22` |
| Graphics API | OpenGL 3.3 Core Profile | `CMakeLists.txt`, `main.cpp:2636-2638`, all shaders `#version 330 core` |
| Windowing / input | GLFW 3.x (`glfw3`; report claims 3.5.1 — version not pinned in `vcpkg.json`) | `vcpkg.json`, `CMakeLists.txt:35` |
| GL loader | GLAD with `gl-api-33` (report claims 0.1.36) | `vcpkg.json:7-12` |
| Math | GLM (report claims 1.0.3 — not pinned) | `vcpkg.json`, `CMakeLists.txt:37` |
| Fonts / images | `stb_truetype`, `stb_image_write` | `HUD.cpp:6-7`, `main.cpp:18-19` |
| Audio | Windows **WinMM** `waveOut` (`winmm`) | `CMakeLists.txt:86`, `SoundSystem.cpp:74-119` |
| Build | CMake ≥3.16 + Ninja + vcpkg (`x64-windows`) | `CMakeLists.txt:1`, `CMakePresets.json` |
| Compiler | MSVC (project supports MSVC `/W4 /EHsc /utf-8`) | `CMakeLists.txt:90-93` |
| Tests | custom in-process assertions (no external framework) | `main.cpp:312-2395`, `FlightAudit.cpp` |
| UI | custom immediate-mode 2D overlay (no ImGui) | `HUD.cpp`, `Cockpit.cpp` |
| Physics | custom arcade 6-DOF controller (no physics engine) | `Aircraft.cpp:1013-1304` |
| Serialization | plain `key=value` text config | `GraphicsSettings.cpp:256-392` |
| Platform | Windows-first (WinMM, Optimus exports); CMake path logic is Windows-centric | `CMakeLists.txt`, `main.cpp:53-59` |

There is **no** ECS, scene graph, scripting layer, networking, save-game, or asset cooker. All
geometry other than the aircraft OBJ is generated procedurally at runtime.

---

## 4. Architecture Diagram

```mermaid
flowchart TB
    subgraph App["Application / main.cpp"]
        CLI["CLI parsing + config load"]
        WIN["GLFW window + GLAD"]
        INPUT["pollFlightInput + callbacks"]
        LOOP["Frame loop"]
        TESTS["Built-in verification suites"]
    end

    subgraph World["Procedural World"]
        TER["Terrain\ninfinite heightfield chunks"]
        CITY["City\nmacro regions, roads, airport, AI traffic"]
        WX["Weather\n6 states + particles"]
        LIGHT["Lighting\n24 h sun/moon + mist"]
    end

    subgraph Sim["Flight Simulation"]
        AC["Aircraft\ntwin engine, fuel, flaps, gear, 6-DOF"]
        COL["Collision\n7 probes + OBB colliders + GPWS"]
        DMG["DamageSystem\nhealth, landing outcome, crash"]
        AP["Autopilot\nHDG/ALT/VS/SPD/NAV/APR"]
        NAV["NavigationSystem\nwaypoints + moving map"]
        ILS["IlsSystem\nLOC + 3° glideslope"]
        CAM["Camera\nchase / cockpit / crash"]
    end

    subgraph Presentation["Presentation"]
        PP["PostProcess\nHDR MSAA + ACES + bloom"]
        SM["ShadowMap\n1-3 CSM cascades"]
        HUD["HUD\n2D overlay + menus"]
        CP["Cockpit\n3D interior + 1024x512 avionics"]
        SND["SoundSystem\nwaveOut + DSP mixer thread"]
        FX["CrashEffects"]
    end

    CLI --> WIN --> LOOP
    INPUT --> AC
    LOOP --> World
    LOOP --> Sim
    LOOP --> Presentation
    AC --> COL --> DMG --> AC
    AP --> AC
    NAV --> AP
    ILS --> AP
    COL --> WX
    CAM --> PP
    SM --> PP
    PP --> HUD
    CP --> PP
    SND --> LOOP
    FX --> PP
    TESTS --> World
    TESTS --> Sim
```

Runtime data flow (per frame, simplified):

```
input → autopilot/nav/ils → aircraft.update → collision.resolve → damage.process
      → camera.update → terrain.update/city.update/weather.update/lighting.update
      → shadow depth passes → HDR scene pass → resolve/ACES/bloom
      → HUD → swap
```

---

## 5. Key Classes and Files

| Module | Header / Source | Responsibility | Notable public API |
|---|---|---|---|
| `Aircraft` | `include/Aircraft.h` / `src/Aircraft.cpp` | OBJ model load, transform, arcade 6-DOF integration, twin engines, fuel, flaps, gear, control-surface animation, exterior lights, damage visuals | `update`, `render`, `renderShadow`, `commandEngineStart/Shutdown`, `toggleEngine`, `setFlapNotch`, `toggleGear`, `toggleParkingBrake`, `applyExteriorLightsToShader` |
| `Terrain` | `Terrain.h/.cpp` | Infinite chunk heightfield, 4-texture splatting, water, shadow casting, exact height/normal queries | `update`, `renderSolid`, `renderWater`, `renderShadowCascade`, `getHeightAt`, `getNormalAt`, `verifyChunkBoundaryContinuity` |
| `City` | `City.h/.cpp` | Macro-region planner, curved road graph, buildings, airport, trees, vehicles, air traffic, colliders, surface queries | `update`, `render`, `renderShadowCascade`, `classifySurfaceAt`, `queryNearestRunway`, `gatherNearby*Colliders`, `sampleRoadSurfaceAt` |
| `Cockpit` | `Cockpit.h/.cpp` | 3D cockpit geometry, animated controls, 6 instruments, MFD pages, ray picking, backlight | `initialize`, `render`, `pickControlAtScreenPos`, `updateDisplayTexture`, `updateGpsMovingMapTexture`, `cycleMfdPage`, `buildTelemetry`, `evaluateWarnings` |
| `HUD` | `HUD.h/.cpp` | 2D text/rect overlay, font atlas, telemetry panels, weather pills, settings menu, crash overlay, hit tests | `render`, `hitTestGraphicsMenu`, `hitTestWeatherSelector`, `hitTestCrashOverlay` |
| `Camera` | `Camera.h/.cpp` | Chase, cockpit (clamped head look/FOV), cinematic crash orbit, shake | `update`, `toggleMode`, `addCockpitLookDelta`, `resetCockpitView`, `startCrashCamera` |
| `Collision` | `Collision.h/.cpp` | 7-point airframe probes, terrain/water/road/bridge/tree/building/vehicle/AI-aircraft collision, runway approach state, GPWS evaluation | `resolveWorldCollision`, `resolveTerrainCollision`, `evaluateGpws`, `resolveGroundVehicleOnRoad` |
| `DamageSystem` | `DamageSystem.h/.cpp` | Health, severity, engine/gear status, landing classification, crash latch, damage modifiers | `processFrame`, `getFlightModifiers`, `getLandingOutcome`, `onCrashModeChanged` |
| `Autopilot` | `Autopilot.h/.cpp` | Lateral + vertical modes, target bugs, autothrottle, override/safety disconnects | `toggleMaster`, `toggleHeadingHold`, `toggleAltitudeHold`, `toggleVerticalSpeedHold`, `toggleSpeedHold`, `toggleNavMode`, `toggleApproachMode`, `update` |
| `NavigationSystem` | `NavigationSystem.h/.cpp` | 5-waypoint route + regional hubs, NM/kts/ETE/XTK, auto-sequencing, moving-map raster, NAV guidance | `initializeDefaultRoute`, `update`, `nextWaypoint`, `addCustomWaypointAhead`, `rasterizeMovingMapRGBA`, `buildNavGuidance` |
| `IlsSystem` | `IlsSystem.h/.cpp` | 5 presets (AUTO + 4 HAAB runway ends), LOC/GS deviation, capture/flare, guidance | `update`, `cyclePreset`, `buildIlsGuidance` |
| `GlassEffects` | `GlassEffects.h/.cpp` | Cockpit windshield rain, wipers, glare, fog and ice; procedural pane shader | `initialize`, `update`, `render`, `cycleWiperMode`, `setDefogActive`, `setDeiceActive` |
| `AeroEffects` | `AeroEffects.h/.cpp` | Wingtip vortices, contrails, wing condensation and airflow streaks in one instanced pool | `initialize`, `update`, `render`, `computeIntensities`, `estimateAngleOfAttackDeg` |
| `AircraftCatalog` | `AircraftSpec.h`, `AircraftCatalog.cpp` | Data-driven airframe specs (performance, fuel, engines, systems, cockpit eye, gear/probe dimensions) and on-disk model availability | `entries`, `refreshModelAvailability`, `find`, `defaultEntry`, `indexOf` |
| `AircraftSelect` | `AircraftSelect.h/.cpp` | Modal pre-flight hangar: aircraft list, live 3D preview with orbit/zoom, specifications, START FLIGHT | `initialize`, `run`, `renderFrame`, `adjustPreviewZoom` |
| `BirdSystem` | `BirdSystem.h/.cpp` | 5 species, biome-driven flocks, boid spacing, terrain/building/aircraft avoidance, instanced flapping renderer, airframe-box bird strikes | `initialize`, `update`, `render`, `injectBirdAtZone`, `detectStrikes`, `warmStart` |
| `Weather` | `Weather.h/.cpp` | 6 presets, smooth transitions, auto cycle, wind/turbulence, lightning, rain/snow particles | `setWeather`, `cycleNextWeather`, `update`, `renderParticles`, `getWindVector` |
| `Lighting` | `Lighting.h/.cpp` | 24 h clock, sun/moon orbital direction, palettes, stars, weather attenuation, valley mist | `update`, `applyToShader`, `renderValleyMist`, `cycleTimePreset`, `advanceTimeHours` |
| `Skybox` | `Skybox.h/.cpp` | Cubemap sky, Rayleigh/Mie-style scattering, stars, sun/moon, 60×puff clouds | `initialize`, `render`, `renderClouds` |
| `PostProcess` | `PostProcess.h/.cpp` | HDR MSAA target, resolve blit, bright-pass bloom, ACES tone map, gamma | `beginScenePass`, `endAndPresent`, `ensureSizeAndSamples` |
| `ShadowMap` | `ShadowMap.h/.cpp` | 1–3 CSM cascades in a `GL_TEXTURE_2D_ARRAY` depth texture | `initialize`, `configure`, `updateCascades`, `beginCascade`, `applyToShader` |
| `SoundSystem` | `SoundSystem.h/.cpp` | WinMM streaming, procedural engine/environment/wind/rain synth, one-shots, GPWS voices | `initialize`, `updateFrameState`, `renderMixBlock`, `trigger*`, `triggerGpwsCallout` |
| `CrashEffects` | `CrashEffects.h/.cpp` | HDR fire/smoke/debris particles at wreck | `render` |
| `GraphicsSettings` | `GraphicsSettings.h/.cpp` | Presets, derived parameters, config persistence | `applyPreset`, `fromPreset`, `loadFromFile`, `saveToFile`, `get*` |
| `Shader` | `Shader.h/.cpp` | Compile/link GLSL, uniform setters | `loadFromFiles`, `use`, `set*` |
| `FlightAudit` | `FlightAudit.h/.cpp` | A–G integration audit (default twinjet), A320neo-specific verification and hardware benchmark | `runFullIntegrationAudit`, `runA320Verification`, `runHardwareBenchmark` |
| `main` | `src/main.cpp` | Orchestration, CLI, input, tests, frame loop | — |

---

## 6. Subsystem Breakdown

### 6.1 World streaming
- `Terrain` and `City` both store chunks in `std::unordered_map<ChunkCoord, ...>` keyed by
  integer chunk coordinates (`include/Terrain.h:22-37`).
- Chunks are **960 m** square (`64` quads × `15 m` cells) and are generated synchronously on the
  main thread. There is no worker pool.
- The aircraft's world position is `double`; render geometry is uploaded in **chunk-local**
  coordinates and translated at draw time relative to the camera to control float precision.
- `Terrain` keeps a CPU copy of each chunk's heights for exact collision (`TerrainChunk::heights`).

### 6.2 Rendering core
`main.cpp` owns four core shader programs (terrain, city, aircraft, skybox) plus the
`PostProcess` and `ShadowMap` helpers. `Lighting` and `Aircraft` push shared uniforms into each
program before drawing. The HUD and cockpit use their own shaders. See §7.

### 6.3 Flight model
`Aircraft::update` is the authority. Autopilot produces a `FlightControlInput` that is merged
with the keyboard input; `Collision` then corrects position; `DamageSystem` supplies
`FlightDamageModifiers` (authority, speed cap, torque bias, ground state) on the next frame.

### 6.4 Avionics
`NavigationSystem` and `IlsSystem` run before the aircraft update and expose guidance signals to
`Autopilot`; `Cockpit` turns the same telemetry into instruments and an MFD. The GPS moving map
is only regenerated when the cockpit is the active camera and the MFD is on page 1
(`main.cpp:3889-3894`).

### 6.5 Collision & damage
`Collision` performs up to three stages: ground/terrain, OBB colliders (buildings, trees, AI
aircraft, vehicles, street props), and a ~1.75 s trajectory look-ahead warning. `DamageSystem`
converts impact kinematics into health loss, landing classification and a single-shot crash.

### 6.6 Audio
`SoundSystem` runs a dedicated audio thread that pulls 1024-frame stereo blocks from a
synchronous DSP mixer via WinMM. The main thread only publishes an immutable `SoundFrameState`
under a mutex and queues discrete one-shots.

### 6.7 UI & persistence
`HUD` is a batched 2D quad renderer with an stb_truetype atlas. It also implements hit testing
for the graphics/audio settings modal, weather selector and crash overlay. `GraphicsSettings`
persists to a text file in the **source** directory.

### 6.8 Startup self-tests
Thirteen verification functions run before the first frame: twelve in the early gate at
`main.cpp:2694-2699`, plus `verifyWeatherAndDayNight` after `Weather` initialization at
`main.cpp:2891`. Any failure aborts with exit code 1.
This is the project's de-facto regression suite. See §15.

---

## 7. Rendering Pipeline

### 7.1 Verified per-frame order (`src/main.cpp:4034-4250`)

1. **Cascaded shadow depth pass** — only if `ShadowMap::isEnabled()`:
   - `updateCascades(cameraRelPos, cameraForward, activeLightDir, nightFactor, weatherAttenuation)`
   - For each cascade `c`:
     - terrain depth (`renderShadowCascade`)
     - city depth (`renderShadowCascade`)
     - aircraft depth — **cascade 0 only**
   - `endShadowPass(fbWidth, fbHeight)` restores the viewport.
2. **HDR scene pass**
   - `postProcess.ensureSizeAndSamples(w, h, msaa)`
   - `beginScenePass()`
   - clear to the squared horizon colour (stored as linear-ish values)
   - **aircraft first**, then **cockpit if in cockpit view** (front-to-back for Early-Z)
   - **city** (roads + instanced meshes)
   - **terrain solid**
   - **terrain water**
   - **skybox**
   - **clouds** (instanced puffs)
   - **valley mist** (fullscreen ground quad)
   - **weather particles** (rain/snow)
   - **crash effects** (fire/smoke/debris)
3. **Resolve + tone map + present**
   - `postProcess.endAndPresent(w, h, lightColor, glareStrength, bloomEnabled, 1.08f)`
   - computes sun glare from `dot(cameraForward, sunDirection)^3`
4. **HUD** — `hud.render(...)` in screen space on the default framebuffer.
5. `glfwSwapBuffers` + `glfwPollEvents`.

Early in the loop, `lighting.update`, `weather.update`, `terrain.update`, `city.update`, and
nav/ILS updates have already run. The aircraft update and collision/damage resolution occur
before rendering.

### 7.2 HDR offscreen target (`PostProcess`)
- MSAA colour: `GL_RGBA16F` renderbuffer.
- Depth: renderbuffer.
- Resolve target: `GL_RGBA16F` texture + depth renderbuffer.
- MSAA sample counts supported: 0, 2, 4 (clamped to `GL_MAX_SAMPLES`, default cap 4).
- Resolve is `glBlitFramebuffer` into the resolve FBO.
- Fullscreen quad applies `shaders/post.frag`.

### 7.3 Tone mapping / bloom (`shaders/post.frag`, read in full)
```
hdr = texture(uHdrScene, uv).rgb
if bloom:
    brightSample = max(col - 0.92, 0) * smoothstep(0.85, 2.2, luminance)
    5 taps at 0, ±3 texels, ±6.5 texels
    hdr += bloom * (0.45 + 0.35*glare) * mix(white, sunTint, 0.25)
mapped = ACESFilmic(hdr * exposure)
srgb   = pow(mapped, 1/2.2)
srgb   = mix(srgb, smoothstep-ish S-curve, 0.16)
```
ACES constants: `a=2.51, b=0.03, c=2.43, d=0.59, e=0.14`. Exposure passed as `1.08`.

### 7.4 Cascaded shadow maps (`ShadowMap`)
- Resource: `GL_TEXTURE_2D_ARRAY`, `GL_DEPTH_COMPONENT24`, `sampler2DArrayShadow`.
- Cascade count from `shadowQuality`: 0→off, 1→1, 2/3→2, 4→3.
- Resolution: 1024 (quality 1/2) or 2048 (quality 3/4).
- PCF taps: 0/1/3/4/6.
- Radii (defaults in header): `{200, 1050, 2200}` m; `updateCascades` derives the active set
  from camera-relative position and forward direction and texel-snaps the ortho projection.
- Shadow strength is attenuated by weather (`sunAttenuation`), night factor, and low sun
  elevation. The light direction's `y` is clamped (`dir.y >= 0.14`) for stable golden-hour
  shadows.

### 7.5 Shared lighting / exterior-light uniforms
`Lighting::applyToShader` and `Aircraft::applyExteriorLightsToShader` are called on each of the
terrain, city and aircraft shaders. They upload:
- sun direction/colour, ambient, sky zenith/horizon, altitude, visibility, wetness, snow cover,
  cloud coverage, night factor, time;
- landing/taxi/stand spotlight positions+directions+colours, light mask, bounding sphere.

`terrain.frag`, `city.frag` and `aircraft.frag` each contain a matching
`evalAircraftSpot(...)` function. This is a deliberate duplication: adding a new shared light
uniform requires updating **all three** shaders and the C++ setter.

### 7.6 Shader inventory (26 stages)

| Stage | Size (lines) | Role |
|---|---:|---|
| `terrain.vert` / `terrain.frag` | 25 / 509 | Heightfield, 4-texture multi-scale splat, tri-planar rock, water, CSM, aircraft spots |
| `city.vert` / `city.frag` | 90 / 844 | Instanced buildings/roads, procedural facades, wet asphalt, foliage sway, CSM, spots |
| `aircraft.vert` / `aircraft.frag` | 27 / 279 | Airframe, canopy, emissive, lights, volumetric beams, CSM |
| `skybox.vert` / `skybox.frag` | 15 / 191 | Cubemap, scattering gradients, stars, sun/moon, noise clouds |
| `clouds.vert` / `clouds.frag` | 54 / 84 | Instanced cloud puffs |
| `post.vert` / `post.frag` | 11 / 50 | Fullscreen ACES + bloom resolve |
| `shadow_terrain.vert` / `shadow_city.vert` / `shadow_aircraft.vert` / `shadow.frag` | 10 / 40 / 10 / 5 | Depth-only CSM passes |
| `particle.vert` / `particle.frag` | 23 / 26 | Rain/snow quads |
| `crash_particle.vert` / `crash_particle.frag` | 20 / 47 | Fire/smoke/debris |
| `fog.vert` / `fog.frag` | 23 / 54 | Valley mist ground quad |
| `hud.vert` / `hud.frag` | 19 / 20 | 2D textured/coloured quads |
| `cockpit_display.vert` / `cockpit_display.frag` | 22 / 44 | Avionics FBO screen texture |

### 7.7 Coordinate conventions (render)
- World position math is `double`.
- GPU vertices are chunk-local / camera-relative floats.
- Aircraft model matrix translates by `(aircraftPos - cameraWorldPos)` with `y` kept absolute
  (`Aircraft::getModelMatrix`, `Camera::getCameraRelativeRenderPos`).
- Camera near plane 0.35 m; far plane from quality: 6200/8000/9200/11200 m.

---

## 8. Flight Physics (`src/Aircraft.cpp:1013-1304`)

### 8.1 Summary
The model is best described as **"6-DOF-ish arcade flight with a vertical thruster"**. It
integrates a quaternion orientation and a position, but it does **not** solve lift, drag, stall,
or angle-of-attack. Airspeed is driven toward a target derived from engine power.

### 8.2 Control loop
- Inputs are `pitch`, `roll`, `yaw`, `throttle` (rate), `vertical`, `brake`.
- Rates are smoothed exponentially toward maximum rates:
  - pitch max **58°/s**
  - roll max **115°/s**
  - yaw max **46°/s**
  - angular blend **9.0 /s**
- Throttle travel: full 0→100% in ~1.47 s (`0.68 /s`).
- Turbine spool: first-order lag `2.8 /s`.
- Damage `controlAuthority` scales all rates (clamped 0.1..1.0).
- On ground, roll is actively levelled and nose-down pitch is blocked.

### 8.3 Engines, fuel, thrust
- Two independent `EngineLifecycleState` units: `Off`, `Starting`, `Running`, `Shutdown`,
  `Failed`.
- Starting: spool rises at 0.18/s, EGT toward 610 °C, burns 0.12 kg/s.
- Running: spool toward `throttle × min(health, damageSpeedScale)`; EGT
  `385 + 465·spool + 145·(1−health)`; fuel burn `0.09 + 0.56·spool` kg/s per engine.
- Shutdown: spool decays 0.22/s → Off; Failed decays 0.55/s.
- Combined power: 2 engines `0.5·Σspool`; 1 engine `0.56·Σspool`; 0 engines `0`.
- Asymmetric thrust: `thrustDiff = L−R` produces
  `asymYaw = −thrustDiff·3.4°/s` and `asymRoll = +thrustDiff·2.8°/s`.
- Fuel exhaustion forces running/starting engines to `Shutdown` and sets `m_fuelStarved`.
- Refuel (`F8`) only when `Collision::isAirportPavedSurface() && agl < 3 m && speed < 12 m/s`.

### 8.4 Airspeed model
- `m_maxSpeed = 240 m/s`, `m_minSpeed = 0` (no reverse on the HUD).
- With engines: target speed =
  `clamp(enginePower · 240 · flapDragScale · gearDragScale, 0, effectiveMax)`.
- `flapDragScale = 1 − 0.34·flapFrac`, `gearDragScale = 1 − 0.05·gearProgress`.
- Acceleration rate: 28 + 44·power (accelerating), 24 + 28·flap + 8·gear (decelerating).
- With 0 engines: target 0 and a separate 8.5 + 16·flap + 6·gear deceleration; a small unpowered
  sink bias (−4.8 m/s) appears below 65 m/s.
- Direct throttle impulses add up to ±12 m/s·scale·dt.

### 8.5 Vertical motion
- `R`/`F` command `±72 m/s` vertical velocity with blend `8.0/s`.
- On ground, downward vertical velocity is cancelled unless commanded.
- Airborne: velocity = forward·speed + wind·0.42 + (vertical + turbulence) on Y.
- Altitude is clamped to `[−10, 1600] m` (`m_maxAltitude = 1600`).

### 8.6 Ground rollout
- Rolling drag ≥ 0.35 m/s²; aero drag `(0.00048 + 0.00038·flap)·v² + 0.75·flap`.
- Wheel brakes: up to **13.5 m/s²** at full brake pressure; pressure rises 3.6/s, falls 4.8/s.
- Parking brake applies 34 m/s² + drags and latches `groundStopped`.
- Slope acceleration `9.81·(slopeSin − 0.025)` only when parking brake off, brakes < 0.05, and
  |slope| > 0.025.
- Break-away requires `forwardDrive > rollDrag + wheelBrake + 0.35` and brake < 0.20.
- Stop latch threshold: **0.40 m/s**.

### 8.7 Flaps and gear
- 4 notches: 0°, 10°, 20°, 30°; hydraulic smoothing `1 − e^(−5.2·dt)`.
- Overspeed auto-retract if `speed > Vfe(notch) + 12 m/s`; sets a 1.8 s `flapOverspeedTimer`.
- Gear travel ≈ **2.2 s** (`1/2.2` per second).
- Flap handle scale `1 − 0.22·flapFrac` reduces control authority at full flaps.

### 8.8 Damage integration
`FlightDamageModifiers` supplies:
- `controlAuthority` (0..1),
- `maxSpeedScale`,
- `damagedTorqueBias` (rad/s on pitch/yaw/roll),
- `controlsLocked` (post-crash arrest),
- `onGround`, `groundRollingDrag`, `groundSlopeSin`.

When `controlsLocked`, the aircraft zeroes rates/power, fails both engines, decelerates at
140 m/s² and stops.

### 8.9 Deliberate omissions (design limitations)
- No lift/drag polar, no stall AoA, no Mach effects, no ground effect, no crosswind weathervane.
- No structural G limits; `gLoad` is telemetry only.
- No landing-gear suspension; ground contact is resolved by `Collision`.
- Turbulence is an additive angular/vertical disturbance, not a force.

---

## 9. Terrain and City Generation

### 9.1 Terrain (`src/Terrain.cpp`)
- 2D Perlin/fBm with a permutation table seeded at construction (default seed 42).
- `sampleProceduralHeight` layers (verified in `src/Terrain.cpp:270-300`):
  - domain warp: fBm at `0.00045` × 260 m, two components;
  - biome mask: fBm `0.00038`, 4 octaves;
  - base hills: fBm `0.00105`, 5 octaves × 125 m;
  - alpine ridges: ridged fBm `0.00080`, 6 octaves × 560 m;
  - gully spurs: ridged fBm `0.0022`, 4 octaves × 86 m;
  - valley erosion: `|fBm 0.0016|` × 42 m;
  - fine detail: fBm `0.0055`.
- Chunk grid: `64×64` quads, `65×65` vertices, `15 m` cells → **960 m** chunk.
- Streaming: load radius default `4` (from `viewDistanceLevel`), unload radius `load+2`
  (or 6 for Ultra), **max 4 new chunks per frame** (`m_maxChunksPerFrame = 4`), plus one
  look-ahead chunk along the horizontal flight direction.
- Shared index buffer across all chunks; per-chunk VBO holds 65×65 vertices.
- CPU `heights` retained for `getHeightAt` (triangle interpolation) and `getNormalAt`.
- Four terrain textures loaded as sRGB (`grass/rock/sand/snow`), CPU-downsampled for lower
  texture tiers, anisotropic filtering 1/4/8/16× when supported.
- Water is a separate index set drawn at `m_waterLevel` (default 0 m) with animated normals in
  `terrain.frag`.

### 9.2 City macro structure (`src/City.cpp`, `include/City.h`)
- `City` seed default 1337, chunk size 960 m.
- `MacroRegionPlan` groups chunks in **4×4** macro regions; `MacroRegionMath` derives hub and
  airport chunk coordinates from the seed.
- For seed 1337 the capital region is `"ADDIS ABABA METRO"` and airport code `"HAAB"`.
  Other macro regions invent Ethiopian city names and ICAO-like codes.
- `MacroEnvZone` classification (`City.cpp:1248-1304`):
  - Airport: chunks `(1,−1)` and `(2,−1)`, x ∈ [1140, 2860], z ∈ [−860, −45] (plus west apron).
  - Meskel/Stadium: z ∈ (−925, −675), x ∈ (−620, −180).
  - Entoto forest / mountain wilds: z < −1060 or (z < −780 and height > 96); mountain if >185 m.
  - Downtown: x ∈ [−940, −110), z ∈ [−980, 20].
  - Bole: x ∈ [−110, 1140), z ∈ [−980, 220].
  - Residential: x ∈ [−1540, 1220], z ∈ [−1060, 660].
  - Countryside: remaining, with height > 135 treated as forest.
- Urban density is a smooth basin falloff around `(−80, −380)` with axes 1550/960 m; it is
  forced to 0 north of `z = −1040` so the Entoto range stays city-free.

### 9.3 Roads
- Non-grid curved node/edge network. Six nominal grid lines per chunk at 80, 240, 400, 560,
  720, 880 m.
- Each `CityRoadSegmentData` stores start/end offsets, `curveAmp` (sin πu), `sCurveAmp`
  (sin 2πu), per-step left/center/right heights, and bridge flags.
- Road slope limits are biome-specific in `RoadGenConfig`:
  urban ~6.0° end-to-end / 8.8° local step, suburban 7.4°/9.9°, rural 6.6°/8.5°,
  mountain 7.7°/9.5°.
- A Bole–Airport flyover/overpass and underpass interchange exists; `sampleRoadSurfaceAt`
  returns an `isBridge` flag and raised deck height.
- Traffic agents move along the baked road segments with lane offsets; they wrap or oscillate,
  and GSE vehicles yield within 62 m of the player.

### 9.4 Airport (`HAAB`)
- Two chunks `(1,−1)` and `(2,−1)`, runway elevation ≈ **42.25 m** (README says 42.0 in places;
  code descriptor uses 42.25).
- Runway descriptor: center `(2000, −240)`, half-length **790 m**, half-width **28 m**,
  axis +X, designator `07R/25L`.
- Dual runways, terminal, rotunda, 68 m ATC tower, jetways, parked jets, GSE, ALS strobes are
  generated procedurally by `City`.
- Startup invariant checks verify a level runway surface across both chunks and the overpass at
  `(1040, −560)` (`main.cpp:2721-2748`).

### 9.5 City rendering and instancing
- 29 shared unit meshes (`MESH_BOX` … `MESH_SHRUB_GRASS`), each with a VAO/VBO/EBO and a
  per-mesh instance VBO.
- `CityInstanceGPU` is 48 bytes: `posYaw`, `scaleMat`, `colorSeed`.
- Three LOD tiers based on `minLodTier` (near <1450 m, mid <2900 m, far skyline always).
- Per-chunk static road mesh is a separate VAO.
- Frustum culling via six Gribb–Hartmann planes for chunk AABBs and sphere tests for instances.
- Surface queries (`classifySurfaceAt`, `sampleRoadSurfaceAt`, `queryNearestRunway`,
  `queryTelemetryAt`) back collision, HUD telemetry and ILS.

---

## 10. Cockpit System

- Geometry: static interior parts plus separately animated yoke column/wheel, rudder pedals,
  throttle knob, flap knob, gear knob, dimmer knob, parking brake, engine switches and MCP buttons.
- Avionics: a **1024×512** offscreen FBO (`kDisplayWidth/Height`) rendered with
  `shaders/cockpit_display.*` and mapped onto the panel.
- Instruments: airspeed, artificial horizon (with LOC/GS diamonds), altimeter (ft + AGL),
  turn coordinator + slip ball, heading indicator + AP bug, vertical speed.
- MFD page count is **4**: `cycleMfdPage()` uses `% 4`; pages are
  0 `ENG/FUEL`, 1 `GPS MAP`, 2 `AP/ILS`, 3 `EXTERIOR LIGHTS`
  (`drawExteriorLightsMFD`). The README and some comments say 3 pages / `0..2` — stale.
- Moving map: rasterized RGBA (clamped to ≤256²; the MFD page uses 160×160) from
  `NavigationSystem::rasterizeMovingMapRGBA` (elevation tint ramp, north-west hillshade,
  contour lines, water, Entoto forest, Addis urban footprint, Addis road grid, HAAB runways,
  same 6000/3000/1500 m range), only regenerated in cockpit view on page 1. The MFD page
  also draws a distance scale bar in the bottom-left of the map viewport.
- Master annunciators: `STALL`, `OVERSPD`, `LOW FUEL/LOW PWR`, `ENG FAIL/ENG DMG`, `GEAR UP`,
  `FLAP VFE`, `HI SINK`, `LOW ALT` (8 tiles).
- Backlight presets: `0=AUTO`, `1=25%`, `2=55%`, `3=85%`, `4=100%` via `K` or the dimmer knob.
- Warning evaluation (`Cockpit::evaluateWarnings`, `Cockpit.cpp:2096+`):
  - stall: AGL > 3.5 m and IAS < 52 kt;
  - overspeed: IAS > 424 kt;
  - low power: AGL > 8 m, engine power < 0.22, IAS < 120 kt;
  - gear-up: approach gear warning or low AGL with sink and gear not down;
  - flap VFE: `flapOverspeedBlocked`;
  - high sink: AGL 2.5–240 m and VS < −8.5 m/s;
  - low altitude: low-alt warning or critical GPWS;
  - low fuel: `lowFuelWarning || fuelEmpty`;
  - engine out/damage from engine states/status.
- Interaction: `pickControlAtScreenPos` ray-casts cockpit controls; left click/drag operates
  throttle, flaps, gear, dimmer and MFD. Middle mouse / `V` resets head pose.
- Head look is clamped; README advertises ±112° yaw and −44°..+40° pitch (limits live in
  `Camera.cpp`; not re-measured here).

---

## 11. Flight Systems

### 11.1 Autopilot (`Autopilot`)
- Lateral: `WingLevel`, `HeadingHold`, `NavGps`, `ApproachIls`.
- Vertical: `PitchHold`, `AltitudeHold`, `VerticalSpeed`, `GlideSlope`.
- Autothrottle: `speedHold`.
- Target bugs: heading (0–359°), altitude (ft), vertical speed (−2500..+2500 fpm),
  speed (90–380 kt).
- `F7` cycles the selected bug; `-`/`=` step it.
- Engage requires `runningEngines > 0`, non-empty fuel, and (if crash mode ON) severity below
  `Severe`.
- Disconnect on: manual stick deflection beyond ~0.35/0.45 for 0.04 s, critical damage,
  engine-out emergency, fuel starvation, touchdown rollout. A banner + chime is triggered.

### 11.2 Navigation (`NavigationSystem`)
Default route (world metres, X east, Z south):
| ID | Name | X | Z | Kind |
|---|---|---:|---:|---|
| MESKL | Meskel Square | −480 | −800 | Landmark |
| ENTOT | Entoto Ridge VOR | −480 | −1350 | Landmark |
| FAF07 | HAAB 07R Final Fix | −650 | −240 | Runway |
| RW07R | HAAB RWY 07R Threshold | 1210 | −240 | Runway |
| HAAB | Bole Intl Airport | 1950 | −240 | Airport |

- Regional satellite hubs discovered within 14 km and appended (max 12 waypoints).
- Auto-sequencing radius: 240 m.
- Moving map zoom: 6000 / 3000 / 1500 m.
- Telemetry includes NM, km, bearing, desired track, cross-track error, ground speed in kt,
  ETE seconds, active/next ID, track-up state.
- Custom waypoint: 1 NM ahead along current ground track (`F9`); delete with `Backspace`.

### 11.3 ILS (`IlsSystem`)
- 5 presets: 0 AUTO, 1 HAAB 07R, 2 HAAB 25L, 3 HAAB 07L, 4 HAAB 25R.
- 3.0° glideslope, ±2.5 dot deviation, localizer/glideslope capture, flare window.
- Feeds `ApGuidanceSignals` to the autopilot in APR mode.

### 11.4 GPWS (`GpwsTypes`, `Collision::evaluateGpws`)
Seven spoken warnings, priority order:
1. `OBSTACLE, PULL UP!`
2. `PULL UP! PULL UP!`
3. `TERRAIN! TERRAIN!`
4. `TOO LOW, GEAR!`
5. `TOO LOW, TERRAIN!`
6. `SINK RATE!`
7. `DON'T SINK!`

- Ground detection: AGL < 1.3 m or gear contact with VS > −2.5 m/s.
- Below 19 m/s the GPWS is inhibited.
- Look-ahead at 1.45 s and 2.85 s; urgent if clear height < 6.5 m.
- False-alarm suppression when aligned with a runway corridor: heading error ≤18°,
  centerline deviation ≤58 m, AGL < 240 m, VS > −7.2 m/s, glideslope error > −34 m, gear down,
  flaps ≥ notch 2.
- `SoundSystem` plays the corresponding WAV if present, otherwise a synthesized formant voice.

### 11.5 Collision (`Collision`)
- 7 airframe probes matched to `aircraft.obj` bounds
  (wingspan ±6.84 m, vertical −0.61..2.75 m, length −6.80..6.68 m) plus 3 gear points.
- Colliders: rotated building boxes, trees (crown cylinders), AI air-traffic aircraft,
  ground vehicles, street props.
- Surfaces: terrain, mountain, water, road, bridge, runway, taxiway, apron, grass.
- Runway approach state includes detection, centerline/heading/glideslope error, speed, sink,
  bank and gear-up flags.
- Trajectory look-ahead at 0.55 s / 1.15 s / 1.75 s flags `approachingObstacleWarning`.

### 11.6 Damage & landing outcomes (`DamageSystem`)
- Health starts at 100.
- Severity mapping: `None` (>99.9), `Minor` (>70), `Moderate` (>35), `Severe` (>0),
  `Critical`/crash at 0.
- Landing outcomes: `SuccessfulRunwayLanding`, `HardRunwayLanding`, `EmergencyGrassField`,
  `EmergencyRoad`, `UnauthorizedTaxiway`, `OffRunwayLanding`, `Crashed`.
- Crash is single-shot; a "CRASHED" overlay offers Restart (`Enter`/`Space` or click) and Exit.
- Crash mode OFF bypasses damage/lockdown but keeps flight.

### 11.7 Bird wildlife & bird strikes (`BirdSystem`)
- **Species:** pigeon (0.68 m span, 0.35 kg), crow (1.02 m, 0.55 kg), hawk (1.52 m, 0.9 kg),
  goose (1.62 m, 3.6 kg), swallow (0.34 m, 0.03 kg).
- **Population:** up to 24 flocks / 340 birds (`--bird-density` 0–3). Flocks spawn 520–2300 m
  around the aircraft and are classified by `City::queryTelemetryAt` plus terrain/water sampling:
  water → geese, HAAB 6.5 km ring → pigeons, >230 m terrain → hawks, forest zones → crows,
  urban → pigeons/crows, rural → swallows/crows/hawks. Deterministic xorshift RNG (`--bird-seed`).
- **AI:** wandering flock heading and altitude, per-bird offsets, flock spacing push, terrain and
  building clearance, and evasion when the aircraft is within 340 m (bold flocks keep their line so
  some birds cross the flight path).
- **Strikes:** a point test against the local airframe box (|x| ≤ 3 m, y −1.6..2.7 m,
  z −7..7 m) resolves left/right engine, windshield, nose or airframe, with one strike per bird and
  a 0.5 s cooldown. Impact energy = ½·m·v_rel². `DamageSystem::applyBirdStrike` applies
  1–34% health loss, degrades or fails the struck turbofan, sets the BIRD STRIKE / ENGINE DAMAGE /
  ENGINE FAILURE warning banner, and leaves Crash Mode OFF without damage.
- **Rendering:** one instanced draw per LOD (near 48-vertex body+wings, far 6-vertex silhouette),
  wing flapping and banking in `shaders/bird.vert`, two-sided lighting and distance fog.

### 11.8 Rear-looking cameras
- `Insert` (held) blends the cockpit head 180° about yaw and raises it just above the canopy so the
  tail and scenery behind stay in view; release blends back in ~0.4 s.
- `Delete` toggles `CameraMode::ExternalRear`: the camera sits 11 m ahead of the nose, 3.6 m above,
  and looks aft at the aircraft with the scenery it has just passed behind it. `C` returns to chase.

### 11.9 Cockpit glass and aerodynamic visuals
- `GlassEffects` draws four panes (two front, two side) at the cockpit aperture from
  `Cockpit::buildInteriorGeometry` (A-pillars at x = ±0.52..±0.36, y = 0.84..1.24, z = −3.32..−2.84).
  One fragment shader generates beaded droplets, wiper clear bands + blade, Fresnel/sun glare,
  fog and frost. Wipers run only with precipitation; `F12` cycles OFF/SLOW/FAST, `Shift+F12`
  toggles defog and `Ctrl+F12` toggles de-ice.
- `AeroEffects` uses one fixed pool of 1200 particles (one instanced draw). Wingtip emitters sit at
  the model wingtips (±6.7 m, z = 2.15 m), contrails at the engine exhausts (±1.35 m, z = 5.05 m).
  Intensities come from load factor, angle-of-attack proxy, humidity, altitude, temperature and
  engine state. Particle positions are stored in world space and converted to camera-relative
  floats at draw time (X/Z relative, absolute Y). Settings persist as `glassEffectsLevel` and
  `aeroEffectsLevel` (0/1/2).

### 11.10 Aircraft selection and per-airframe flight model
- `AircraftSpec` holds every value that makes an airframe different: top/cruise/stall speed, ceiling,
  thrust and coast acceleration, pitch/roll/yaw rates, vertical speed, mass, fuel capacity and burn
  scale, engine count/type and sound pitch, system flags, cockpit eye point, gear contact points and
  the 7-point collision probe extents.
- `Aircraft::applySpec` copies the spec into the live flight model and resets airframe-specific state
  (fuel, engines, flaps, gear, control rates, brake). The update loop reads the spec every frame, so
  speed, acceleration, turn rate, climb rate, fuel burn, stall behaviour and collision dimensions
  really change with the selected aircraft.
- `AircraftCatalog` lists the default business jet plus Boeing 737-800, Airbus A320neo, Cessna 172
  Skyhawk and F-16C. A model is reported available only when its OBJ file exists; the menu shows
  `MODEL MISSING` and blocks START FLIGHT otherwise. Drop `models/b737.obj`, `models/a320.obj`,
  `models/cessna172.obj` or `models/f16.obj` in place to enable that airframe.
- `AircraftSelect` runs before the flight loop (skipped for `--verify-frames`, `--benchmark`,
  `--audit-flight`, `--verify-a320`, `--verify-c172` and an explicit `--aircraft`). It renders the real model in a scissored 3D viewport,
  supports mouse-drag orbit, wheel zoom, arrow-key browsing and click/ENTER start, and saves the
  chosen id as `lastAircraft` in `flight_settings.cfg`.
- Airframes without a modelled cockpit (`cockpitInterior = false`) stay in external camera views;
  their cockpit eye point is still stored for future cockpit meshes.

### 11.11 Exterior lights
Six independent systems: landing, taxi (requires gear >70% down), parking, navigation,
strobe, anti-collision beacon. Each has a keyboard binding and is persisted in
`flight_settings.cfg`. Landing/taxi/stand spotlights are evaluated in the terrain/city/aircraft
shaders.

---

## 12. Audio and Warnings

### 12.1 Transport
- WinMM `waveOutOpen(WAVE_MAPPER, …)` with stereo 16-bit PCM at **44.1 kHz**.
- 4 buffers × 1024 frames.
- Dedicated `std::thread` feeder; main thread publishes state under `m_stateMutex`.
- If `initialize()` fails or hardware is suppressed (`--verify-frames` / `--benchmark`),
  audio is silent but the simulation continues. The return value is ignored in `main`.

### 12.2 Synthesis (software DSP, `SoundSystem::renderMixBlock`)
- Two independent turbine oscillators with core/fan/compressor/starter phases. The engine tone
  follows the airframe's `EngineSoundProfile` (`AircraftSpec.h`, copied into
  `SoundFrameState::soundProfile` by `main.cpp`):
  - `BizjetTurbofan` (default) — small high-speed turbofans: high core/fan/compressor pitch
    multipliers, prominent whine, light jet blast, quiet idle.
  - `Airliner737` — large high-bypass fans: lower core/fan pitch, heavy low-passed roar,
    low-shaft-rate amplitude-modulated (buzzsaw) fan growl.
  - `AirlinerA320` — large high-bypass fans: brighter compressor whine, mild buzzsaw, moderate roar.
  - `PistonProp` (Cessna 172) — single piston-prop oscillator replacing the turbine voices: firing
    frequency = RPM / 60 x 2 (about 21..80 Hz at 650..2400 RPM) with a 9 Hz idle RPM lope below
    ~25% spool, 4-harmonic two-blade propeller thrum, prop-wash chopped exhaust noise, starter
    crank chug and a shutdown wind-down; wind and cabin noise use a 70 m/s speed scale instead of
    the 195 m/s jet scale.
  - `FighterJet` (F-16) — single centred afterburning turbofan: strong compressor whine, deep roar,
    and an afterburner layer (low throb + rumble + crackle) above ~76% throttle once spooled,
    plus a one-shot afterburner light-off kick (`OneShotKind::AfterburnerKick`).
- Piston and fighter cockpits receive part of the engine sound directly in the internal cockpit
  mix (`cockpitInternal`), because the engine sits right next to the pilot; airliner cabins keep
  the canopy-muffled mix only.
- Speed-dependent aerodynamic wind with one-pole/biquad smoothing; cockpit view engages a
  canopy low-pass and stereo decorrelation.
- Rain (high-pass + low-pass), thunder, forest wind, river/water, city traffic, nearest airport
  and AI jet, each with distance attenuation and stereo pan.
- Gear/flap hydraulic servo tones and lock clunks; brake/rollout rumble.
- Discrete one-shots: crash explosion, impact scrape, touchdown thud, gear lock, flap click,
  AP disconnect chime, engine start ignition, engine cutoff/failure bang, thunder, stall,
  GPWS, gear horn, overspeed, low fuel, engine fail, collision warning, F-16 cannon/flare/chaff/
  missile effects and the afterburner light-off kick.
- Anti-spam cooldowns per warning category.

### 12.3 GPWS voice assets
- `sounds/gpws/*.wav` for the seven callouts.
- Loader accepts PCM 8/16-bit or IEEE float 32-bit, mono/stereo, resamples to 44.1 kHz,
  trims silence, normalizes to 0.92 peak.
- If a file is missing/unreadable, `synthesizeFallbackGpwsVoice` generates a deterministic
  formant-cadence placeholder. `hasGpwsWavFileLoaded()` exposes whether the disk asset was used.

### 12.4 Mixer channels
Master, engines, environment, weather, warnings, cockpit; persisted. `F6` mutes.

---

## 13. Full Controls Reference (verified in `src/main.cpp`)

### 13.1 Flight controls (held)
| Key | Action |
|---|---|
| `W` / `S` | Pitch up / down |
| `A` / `D` | Roll left / right |
| `Q` / `E` | Yaw left / right |
| `↑` / `Page Up` | Increase throttle |
| `↓` / `Page Down` | Decrease throttle |
| `R` / `F` | Climb / descend (vertical thruster) |
| `Space` | Wheel brakes (progressive, only when not crashed) |

### 13.2 Discrete aircraft / systems
| Key | Action |
|---|---|
| `L` | Toggle landing gear |
| `,` / `.` | Retract / extend one flap notch (0/10/20/30°) |
| `I` / `O` | Start both engines / shut down both |
| `8` / `9` | Toggle left / right engine |
| `F8` | Refuel to 2400 kg when stopped on paved airport surface |
| `\` | Toggle parking brake |
| `/` | Toggle landing lights |
| `'` | Toggle taxi lights |
| `7` | Toggle parking/stand lights |
| `` ` `` | Toggle navigation lights |
| `Home` | Toggle strobe lights |
| `End` | Toggle anti-collision beacon |

### 13.3 Autopilot / navigation
| Key | Action |
|---|---|
| `U` | AP master on/off |
| `Y` / `J` / `;` / `F4` | HDG hold / ALT hold / VS hold / SPD autothrottle |
| `X` / `F3` | GPS NAV coupling / ILS APR coupling |
| `F7` | Cycle selected AP bug |
| `-` / `=` | Decrease / increase selected bug |
| `B` | Advance GPS waypoint |
| `F5` | Toggle track-up / north-up |
| `F10` | Cycle GPS zoom (6 km / 3 km / 1.5 km) |
| `F9` / `Backspace` | Add custom waypoint 1 NM ahead / remove active custom |
| `F11` | Cycle ILS preset (AUTO, 07R, 25L, 07L, 25R) |

### 13.4 Camera / cockpit / view
| Key | Action |
|---|---|
| `C` | Toggle chase ↔ cockpit (returns from rear view) |
| `Insert` (hold) | Look back from the cockpit (180°, smooth return) |
| `Delete` | Toggle the external rear-looking camera |
| `V` | Reset cockpit head pose (cockpit only) |
| `H` | Toggle 2D HUD over 3D cockpit (cockpit only) |
| `K` | Cycle instrument backlight preset |
| `←` / `→` | Glance left/right in cockpit |
| Right-mouse drag | Free-look in cockpit |
| Mouse wheel | Cockpit FOV zoom (3.5°/notch) |
| Middle mouse | Reset cockpit view |
| Left click/drag | Operate HUD, settings, weather pills, or 3D cockpit controls |

### 13.5 Environment / world
| Key | Action |
|---|---|
| `T` | Cycle time-of-day preset |
| `P` | Toggle auto day/night cycle |
| `[` / `]` | Advance time backward / forward (2.5 h per simulated second, held) |
| `1`–`6` | Weather: Sunny, Cloudy, Rainy, Foggy, Stormy, Snowy |
| `0` / `Z` | Toggle auto weather |
| `N` | Next weather |
| `G` | Reseed cities (+101) and rebuild |

### 13.6 Menus / global
| Key | Action |
|---|---|
| `F1` / `M` | Open/close settings menu |
| `F2` | Toggle crash mode |
| `F6` | Mute audio |
| `Tab` | Cycle cockpit MFD page (4 pages) |
| `Enter` / `Space` after crash | Restart flight |
| `Esc` | Close settings, or quit |

### 13.7 Mouse UI
- HUD weather pills (6 presets + AUTO).
- Settings tabs `GRAPHICS` / `AUDIO`.
- Preset buttons Low/Medium/High/Ultra, row steppers, reset defaults/audio defaults, close.
- Crash overlay: Restart Flight / Exit.
- In cockpit, ray-picked throttle, flap, gear, dimmer, MFD, parking brake, engine and MCP
  controls.

> `README.md` does not list the exterior-light keys (`/`, `'`, `7`, `` ` ``, `Home`, `End`) or
> parking brake (`\`); they are implemented in code.

---

## 14. Build and Launch

### 14.1 Prerequisites (as declared)
- Windows 10/11 x64.
- Visual Studio 2019/2022 or Build Tools with Desktop C++.
- CMake ≥ 3.16 and Ninja.
- vcpkg at `C:\vcpkg` (or `VCPKG_ROOT`).
- Packages: `glfw3`, `glad[gl-api-33]`, `glm`, `stb` (auto-restored by vcpkg).

### 14.2 Configure / build (not executed during this analysis)
```bat
cmake -S . -B build -G Ninja ^
  -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake ^
  -DVCPKG_TARGET_TRIPLET=x64-windows

cmake --build build
```
Or with presets:
```bat
cmake --preset windows-vcpkg-release
cmake --build --preset windows-vcpkg-release
```
The `CopyAssets` target copies `shaders models textures fonts sounds` next to the executable and
the post-build step copies `glfw3.dll`.

### 14.3 Run
```bat
build\FlightSimulator.exe
```
The app finds assets via `AssetPath` even if launched from the project root or `build/`.

### 14.4 CLI flags (all parsed in `main.cpp:2472-2612`)

| Flag | Argument | Effect |
|---|---|---|
| `--verify-frames` | N | Render N frames then exit; suppresses audio hardware; uses fixed 16 ms sim step |
| `--screenshot` | path | Capture PNG after the final verify frame |
| `--camera` | `cockpit` / `rear` | Start in cockpit or external rear view |
| `--look-back` | — | Start in cockpit with look-back held |
| `--bird-density` | 0..3 | Bird population level (default 2; 0 = no wildlife) |
| `--no-vsync` | — | Uncapped frame pacing for performance measurements |
| `--glass-effects` | `on` / `off` | Enable or disable the cockpit glass effects |
| `--aero-effects` | `on` / `off` | Enable or disable the aerodynamic vapour effects |
| `--wiper` | `off` / `slow` / `fast` | Initial windshield wiper mode |
| `--defog` / `--deice` | — | Start with windshield defog / de-ice active |
| `--aircraft` | id (`bizjet`, `b737`, `a320`, `c172`, `f16`) | Start with that airframe and skip the selection menu |
| `--aircraft-menu` | — | Force the selection menu even when `--aircraft` is given |
| `--menu-shot` | path | Render one selection-menu frame to PNG and exit (visual test) |
| `--bird-seed` | n | Deterministic wildlife seed |
| `--bird-strike` | engine / engine2 / windshield / nose / airframe | Spawn one reproducible strike on the next frame |
| `--bird-demo` | — | Spawn two close demonstration flocks |
| `--far-test` | — | Spawn at `(45000, −32000)` |
| `--time` | hours | Set time of day |
| `--weather` | sunny/cloudy/rainy/foggy/stormy/snowy | Set weather |
| `--auto-weather` | — | Enable auto weather |
| `--city-seed` | n | City seed |
| `--start-alt` | m | Spawn altitude override |
| `--start-xz` | x z | Spawn position |
| `--level-flight` | — | Automated level input in verify mode |
| `--start-heading` | deg | Spawn heading |
| `--start-pitch` | deg | Spawn pitch |
| `--quality` | low/medium/high/ultra | Apply preset |
| `--1080p` / `--900p` | — | Resolution override |
| `--settings-open` / `--audio-tab` | — | Open settings at start |
| `--crash-mode` | on/off | Override crash mode |
| `--crash-demo` | — | Spawn 24 m AGL, −35° pitch, 114 m/s |
| `--start-speed` | m/s | Spawn speed |
| `--gear-up` / `--gear-moving` | — | Gear state |
| `--flaps` | 0..3 | Flap notch |
| `--throttle` | 0..100 | Throttle percent |
| `--control-input` | p r y | Fixed control input in verify mode |
| `--cockpit-look` | yaw pitch | Cockpit head pose |
| `--cockpit-fov` | deg | Cockpit FOV |
| `--cockpit-hud` | — | Show 2D HUD over cockpit |
| `--dimmer` | 0..4 | Backlight preset |
| `--low-fuel` | — | Start at 11% fuel |
| `--single-engine` | — | Fail right engine |
| `--mfd-page` | 0..3 | Initial MFD page (code clamps to 3; README says 0..2) |
| `--ap-engage` / `--nav-engage` / `--apr-engage` | — | Pre-engage AP modes |
| `--ils-preset` | 0..4 | ILS preset |
| `--cold-start` | — | HAAB cold-and-dark spawn |
| `--grounded` | — | Grounded spawn |
| `--audit-flight` | — | Run A–G integration audit (default twinjet, not the A320neo) |
| `--verify-a320` | — | Run the 18-check Airbus A320neo aircraft-specific verification (real A320neo spec/model) |
| `--verify-c172` | — | Run the 21-check Cessna 172 aircraft-specific verification (piston systems, analog cockpit, cameras, piston-prop audio) |
| `--verify-aircraft` | `<id>` | Run the 9-check cross-aircraft regression (takeoff, climb, cruise, AP cycle, approach, touchdown, touchdown speed, gear integrity, rollout) for `bizjet`, `b737`, `a320`, `c172` or `f16` |
| `--benchmark` / `--bench-frames` | N | Hardware benchmark |
| `--landing-lights` … `--beacon-light` | on/off | Exterior light overrides |
| `--parking-brake` | on/off | Parking brake |
| `--brake-input` | 0..1 | Fixed brake command |

`--cold-start` spawn: `(1800, −450)`, heading 180°, speed 0, engines off, landing/strobe off.

### 14.5 Persistence
`GraphicsSettings::getDefaultConfigPath()` writes
`PROJECT_SOURCE_DIR/flight_settings.cfg` (compile-time absolute source path). It is **not** next
to the exe unless the exe runs from the source tree. See §16.

---

## 15. Testing and Benchmarking

### 15.1 Built-in startup verification (automatic runs and `--self-test`)
Before the first frame, these must all return true or the app exits 1. They always run when any
automated flag is used (`--verify-frames`, `--audit-flight`, `--verify-a320`, `--verify-c172`,
`--verify-aircraft`, `--benchmark`, `--menu-selftest`) or when `--self-test` is passed. A plain
interactive launch skips them (it prints `[INFO] Quick start: ...`) so the aircraft menu opens in
seconds instead of waiting roughly 50 s for the heavy city/terrain test passes.
Twelve are called in the early gate; `verifyWeatherAndDayNight` is called later during
initialization after `Weather` is constructed.

| Suite | What it exercises |
|---|---|
| `verifySixDofPhysics` | Quaternion rates, pitch/roll/yaw response, speed clamp |
| `verifyInfiniteTerrainAndCollision` | Chunk boundary continuity at (0,0) and far coords, boundary collision |
| `verifyWeatherAndDayNight` | Six weather presets, day/night transitions |
| `verifyCitySystem` | Road network, continuity across chunks, no isolated segments, slopes, buildings on terrain |
| `verifyCrashAndDamageSystem` | Crash mode ON/OFF, persistence, landing classification |
| `verifyAircraftControlsAndSurfaces` | Control-surface animation, throttle, flaps, gear timing |
| `verifyCockpitSystemsAndInstruments` | Cockpit eye/look clamp, unit conversions, MFD/instrument data |
| `verifyAudioEngine` | Twin-engine pitch/RMS, weather/thunder, stereo panning, cockpit acoustics, mute/persistence |
| `verifyEngineAndFuel` | Independent start/shutdown, fuel burn, low fuel, engine-out asymmetry |
| `verifyAutopilot` | HDG/ALT/VS/SPD capture, manual override, engine-out disconnect |
| `verifyGpsNavigation` | NM/kt/ETE/bearing math, auto-sequence, moving map |
| `verifyIlsSystem` | LOC/GS needles, capture, presets |
| `verifyGpwsSystem` | All 7 spoken warnings, priority/no-cutoff, runway suppression |

Additionally, for seed 1337 at the default spawn, `main.cpp:2721-2748` checks:
- HAAB runway surface equality across chunks `(1300,−240)` and `(2500,−240)` within 5 cm;
- overpass detection at `(1040,−560)`;
- zone strings `FOREST REGION` at `(−2000,−1700)` and `COUNTRYSIDE` at `(−1900,100)`.

### 15.2 Integration audit (`--audit-flight`)
`FlightAudit::runFullIntegrationAudit` prints a PASS/FAIL table and returns true only if all
critical assertions pass. Audits A–G:

| Audit | Focus |
|---|---|
| A | 15-step cold-start → taxi → takeoff → climb → cruise → approach → landing → shutdown at HAAB |
| B | Engine failure, asymmetry, AP compensation, restart rules |
| C | Autopilot mode switching, ILS edge cases, surface classification |
| D | Cockpit warning matrix, GPS math, audio channels, persistence |
| E | Exterior lighting, interlocks, strobes, beacons, persistence |
| F | Ground rollout, wheel brakes, parking brake, slope stop (13 tests) |
| G | Zero-teleport HAAB stand-to-stand circuit + GPWS |

### 15.3 Benchmark (`--benchmark`)
`FlightAudit::runHardwareBenchmark` renders configurable frame batches (`--bench-frames`,
10..200, default 30) across quality presets, resolutions, MSAA, shadow cascades, day/night,
six weather states and chase/cockpit cameras, then prints FPS and memory/VRAM via
`queryProcessMemoryMb` / `queryGpuVramMb` (Windows APIs).

### 15.4 Headless-ish smoke tests
```bat
build\FlightSimulator.exe --verify-frames 5
build\FlightSimulator.exe --far-test --verify-frames 5
build\FlightSimulator.exe --city-seed 9001 --verify-frames 5
build\FlightSimulator.exe --1080p --quality high --verify-frames 5
build\FlightSimulator.exe --audit-flight
build\FlightSimulator.exe --benchmark --bench-frames 30
```
Notes:
- `--verify-frames` disables the audio hardware path.
- A GL context and assets are still required.
- **These commands were NOT run during this analysis.** Do not treat the report's quoted
  results (e.g. 52/40 FPS) as reproduced.

---

## 16. Known Limitations, Bugs and Risks

### 16.1 Confirmed documentation/code mismatches
1. **MFD page count.** Code has **4** pages (`% 4`, page 3 = exterior lights). `README.md`
   (line 93) says 3 pages `0/1/2`; `CockpitTelemetry::mfdPage` comment still says `0..2`;
   `--mfd-page` accepts `0..3`.
2. **Default quality.** README says HIGH is default, but the committed `flight_settings.cfg`
   sets `preset=3` = **ULTRA**. Actual startup is ULTRA at 1280×720.
3. **HAAB elevation.** README text says flat `y = 42.0 m`; `RunwayDescriptor::surfaceY` is
   **42.25 m**.
4. **Project_Report performance numbers** (e.g. 52 FPS at 1080p High, 40 FPS Ultra) were not
   re-measured and depend on hardware; treat as **UNVERIFIED**.
5. README's control table omits the six exterior-light keys, parking brake, and the 4th MFD
   page.

### 16.2 Real risks / design limitations
- **Arcade physics, not aerodynamic.** No lift/drag/stall/AoA/ground effect; vertical control is
  a direct thruster. The HUD "stall" is a speed threshold, not an aerodynamic state.
- **Synchronous world generation.** Terrain/City chunk creation runs on the main thread; a new
  area can cause frame hitches. Startup preloads synchronously.
- **Shadow cost.** Terrain + city are re-rasterised into depth for every cascade every frame
  (up to 3×), and city instance buffers are rebuilt on the CPU each frame.
- **Heavy fragment shaders.** `city.frag` is 844 lines with many material branches; `terrain.frag`
  is 509 lines with multi-scale antialiasing and tri-planar sampling. These dominate GPU cost.
- **Uniform duplication.** Shared lighting/exterior-light uniforms must be kept in sync across
  `terrain.frag`, `city.frag`, `aircraft.frag` and their C++ setters.
- **Config in source tree.** `flight_settings.cfg` is written to the compile-time source path.
  Deploying the exe elsewhere means preferences may silently fail to save (`saveToFile` returns
  false, callers ignore it).
- **Non-atomic config writes.** `saveToFile` truncates the file first; a crash during save can
  leave a partial config.
- **Instancing uploads.** Each mesh's instance VBO is orphaned/re-uploaded per frame; high object
  counts increase CPU/driver overhead.
- **Audio latency.** 4 × 1024 frames at 44.1 kHz ≈ 93 ms of buffer; adequate for ambience but not
  rhythm-critical.
- **Weather particles on CPU.** Up to 4200 quads are rebuilt each frame; cost scales with the
  weather-effects tier.
- **Double precision only near the player.** World coordinates are double, but GPU geometry is
  camera-relative float; far-plane 11.2 km keeps precision acceptable but distant shimmer is
  possible in theory (**not measured**).
- **No external test framework / CI.** Verification is embedded assertions that require a GL
  context and assets.
- **Windows-specific audio.** `SoundSystem` depends on WinMM and `__declspec(dllexport)`; a
  non-Windows build is not supported by the current CMake/audio code.
- **Seed-dependent world.** Only seed 1337 is the authored Addis Ababa map; other seeds generate
  fictional macro regions and airports, so screenshots/coordinates from seed 1337 do not apply.
- **`GLFW_SAMPLES=0` + `glEnable(GL_MULTISAMPLE)`** is harmless but may mislead readers: only the
  HDR FBO is multisampled.

### 16.3 Not verified (explicit)
- Whether the current working tree compiles cleanly.
- Whether all 13 startup suites pass on the target GPU.
- Actual FPS, VRAM, RAM, or frame-time distribution.
- Real-world behaviour of cockpit ray picking at every resolution/aspect ratio.
- Whether all `sounds/gpws/*.wav` files are present/valid (the loader falls back if not).

---

## 17. Performance Characteristics

### 17.1 Cost centres (static assessment)
1. **Shadow pass** — terrain + city depth for 1–3 cascades at 1024/2048 px.
2. **City fragment shading** — procedural facades, wet asphalt, foliage, CSM PCF.
3. **Terrain fragment shading** — 4 texture fetches × multi-scale + tri-planar + water.
4. **City CPU update** — per-frame instance staging, vehicle simulation within 2-chunk radius,
   chunk generation (max 2 new chunks/frame in normal play).
5. **Weather particles** — CPU rebuild + one draw.
6. **HDR resolve + bloom** — full-screen 5-tap pass; cheap relative to scene shading.

### 17.2 Quality knobs (`GraphicsSettings`)
| Knob | Low | Medium | High | Ultra |
|---|---|---|---|---|
| Texture | 256 | 512 | 1024 | 1024 |
| Shadows | OFF | 1024×2, 3 taps | 2048×2, 4 taps | 2048×3, 6 taps |
| MSAA | 0 | 2× | 2× | 4× |
| Anisotropy | 1× | 4× | 8× | 16× |
| View radius | 3 (7×7) | 4 (9×9) | 4+lookahead | 5 (11×11) |
| Far plane | 6200 m | 8000 m | 9200 m | 11200 m |
| Weather particles | 0.35× | 0.68× | 1.00× | 1.45× |
| Cloud octaves | 2 | 3 | 4 | 5 |
| Vegetation | 0.40× | 0.72× | 1.00× | 1.35× |
| Bloom | off (`weatherEffectsLevel<1`) | on | on | on |

### 17.3 Frame pacing
- `deltaTime` is clamped to `[0.0001, 0.05] s`; simulation cannot take >50 ms steps.
- `--verify-frames` forces a fixed 16 ms step for deterministic captures.
- VSync is on, so FPS is capped near the display refresh.
- FPS is smoothed with a 6/s low-pass for the HUD.

### 17.4 Expected bottlenecks on the documented target
The README/report target is a GTX 1050 Ti Max-Q (4 GB VRAM, 8 GB RAM). Static analysis suggests
the most likely bottleneck is fragment shading in dense downtown views with 2–3 shadow cascades
and 4× MSAA, followed by CPU-side city instance staging. **No measurements were taken here.**

---

## 18. Files to Inspect First (for future work)

| Priority | File | Why |
|---:|---|---|
| 1 | `src/main.cpp` | Frame order, input, CLI, embedded tests, all cross-system wiring |
| 2 | `include/Aircraft.h` + `src/Aircraft.cpp:1013-1304` | Flight model, engines, fuel, gear/flaps, lights |
| 3 | `include/City.h` + `src/City.cpp` (macro plan, update, render, colliders, surface queries) | Largest system; roads/airport/traffic/collision data |
| 4 | `include/Terrain.h` + `src/Terrain.cpp` | Height function, streaming, textures, water, shadow casting |
| 5 | `src/PostProcess.cpp` + `shaders/post.frag` | HDR/MSAA/ACES/bloom correctness |
| 6 | `src/ShadowMap.cpp` + `shaders/shadow_*.vert` | Cascade math and PCF |
| 7 | `src/Cockpit.cpp` + `include/Cockpit.h` | Avionics FBO, instruments, MFD pages, picking |
| 8 | `src/Collision.cpp` | Probes, OBB tests, GPWS thresholds/suppression |
| 9 | `src/DamageSystem.cpp` | Health/landing/crash state machine |
| 10 | `src/Autopilot.cpp` + `NavigationSystem.cpp` + `IlsSystem.cpp` | Guidance coupling |
| 11 | `src/SoundSystem.cpp` + `include/SoundSystem.h` | Mixer, audio thread, GPWS voices |
| 12 | `src/HUD.cpp` + `include/HUD.h` | Overlay, settings modal, hit tests |
| 13 | `src/Lighting.cpp` + `src/Skybox.cpp` + `src/Weather.cpp` | Environment visuals |
| 14 | `src/GraphicsSettings.cpp` + `flight_settings.cfg` | Presets/persistence |
| 15 | `src/FlightAudit.cpp` | Full-scenario regression coverage |
| 16 | `CMakeLists.txt`, `CMakePresets.json`, `vcpkg.json` | Build/deps |
| 17 | `shaders/city.frag`, `terrain.frag`, `aircraft.frag`, `skybox.frag` | Visual/shader work |

---

## 19. Development Rules and Safe-Change Guide

1. **Do not change the GL baseline.** Everything targets OpenGL **3.3 Core**. Avoid compute
   shaders, SSBOs, DSA, `glTexture*`, bindless, or `#version 4xx`. Check any new extension at
   runtime.
2. **Preserve coordinate conventions.**
   - World positions are `double`; render positions are camera-relative/chunk-local `float`.
   - Chunk size is 960 m; terrain cells 15 m; HAAB runway at y ≈ 42.25 m.
   - `+X` east, `+Z` south, `−Z` north in the world math used by navigation/city.
3. **Keep the asset path indirection.** New files must be loadable through `AssetPath::resolve`
   and must be added to the `CopyAssets` list in `CMakeLists.txt` if they live in a new folder.
4. **Respect the render order.** Aircraft/cockpit → city → terrain solid → water → skybox →
   clouds → mist → particles → crash FX → post → HUD. Changing order can break Early-Z,
   blending, or cockpit occlusion.
5. **Update shader uniforms everywhere.** Shared lighting and exterior-light uniforms are
   duplicated in `terrain.frag`, `city.frag`, `aircraft.frag`; also update
   `Lighting::applyToShader` / `Aircraft::applyExteriorLightsToShader`.
6. **Do not add per-frame heap churn casually.** The frame loop already stages city instances
   and weather particles. Prefer persistent buffers and orphaning (`glBufferData(..., nullptr,
   GL_STREAM_DRAW)`).
7. **Keep chunk streaming bounded.** Terrain currently loads ≤4 chunks/frame, City ≤2. New
   synchronous generation should respect these budgets or move to a worker with a main-thread
   upload queue.
8. **Preserve the flight model contract.** `Aircraft` exposes rates/angles/state used by HUD,
   cockpit, autopilot, collision, navigation and tests. If you change the physics, update the
   telemetry and the assertions in `verifySixDofPhysics`, `verifyAutopilot`, `verifyEngineAndFuel`.
9. **Keep GPWS/ILS/NAV geometry in sync.** ILS and GPWS rely on `City::queryNearestRunway` and
   the runway descriptor; changing runway coordinates requires updating navigation waypoints and
   the `FAF07` final fix.
10. **Config compatibility.** `GraphicsSettings::loadFromFile` is key-based and tolerant of
    missing keys, but `saveToFile` writes the full set. Adding a key is safe; renaming one
    silently resets it. Do not move the config path without a migration plan.
11. **Crash-mode semantics.** Crash mode OFF must never latch damage; ON must remain single-shot.
    `DamageSystem::onCrashModeChanged` and `main`'s `crashModeDirty` handling are the authority.
12. **Audio safety.** Never block the audio thread on the main mutex for long work; publish a
    snapshot like `SoundFrameState`. Keep `initialize()` failure non-fatal.
13. **Testing discipline.** Run the startup suites (any launch) and, for non-trivial changes,
    `--audit-flight --verify-frames 5` and `--benchmark` before claiming success. Do not claim
    FPS improvements without capture logs.
14. **Documentation hygiene.** The README and `Project_Report.md` contain stale claims (MFD page
    count, default quality, HAAB elevation). Update documentation alongside code, and mark
    measured numbers with hardware/date.
15. **No silent destructive edits.** Treat large generated files (`City.cpp`, `Cockpit.cpp`,
    `main.cpp`) and the `build/` tree with care; keep changes scoped and review diffs.

---

## Appendix A — Verified Constants Quick Reference

| Constant | Value | Location |
|---|---|---|
| Terrain chunk | 960 m (64 quads × 15 m) | `Terrain.h`, `Terrain.cpp` |
| Terrain load/unload | 4 / load+2 (6 for Ultra), max 4 chunks/frame | `Terrain.h`, `GraphicsSettings.cpp` |
| City chunk | 960 m, load 4, unload 6, max 2/frame | `City.h`, `City.cpp:5271+` |
| City seed | 1337 | `City.h` |
| City mesh types | 29 | `City.h:332-363` |
| HAAB runway | center (2000,−240), y 42.25, half 790×28 m, axis +X | `City.h:40-50` |
| Max fuel | 2400 kg | `Aircraft.h:169` |
| Low fuel | 15% | `Aircraft.h:170` |
| Flaps | 0/10/20/30° | `Aircraft.h:194-201` |
| Gear time | 2.2 s | `Aircraft.cpp:1025` |
| Ground stop | 0.40 m/s | `Aircraft.h:141` |
| Max speed | 240 m/s | `Aircraft.cpp:1257` |
| Max altitude | 1600 m | `Aircraft.h:253` |
| AP speed range | 90–380 kt | `Autopilot.h:54` |
| AP VS range | ±2500 fpm | `Autopilot.h:53` |
| GPS auto-sequence | 240 m | `NavigationSystem.cpp` |
| GPS zoom | 6000/3000/1500 m | `NavigationSystem.h:47` |
| ILS glideslope | 3.0° | `IlsSystem.h:25` |
| ILS dots | ±2.5 | `IlsSystem.h:26-27` |
| Weather particles | 4200 max | `Weather.h:102` |
| Weather box | 58 m XZ half, 34 m Y half | `Weather.h:103-104` |
| Clouds | 60 clusters, 9600 m wrap, 390–780 m | `Skybox.cpp:13,187` |
| Audio | 44.1 kHz, stereo 16-bit, 4×1024 frames | `SoundSystem.h:102-105` |
| Shadow cascades | 1–3, 1024/2048 px, PCF 0–6 | `ShadowMap.h`, `GraphicsSettings.cpp` |
| HDR format | `GL_RGBA16F`, MSAA 0/2/4 | `PostProcess.h/.cpp` |
| Exposure | 1.08 | `main.cpp:4167` |
| Window | 1280×720 default (config) | `flight_settings.cfg` |

## Appendix B — Inspection Ledger

| Category | Count | Lines |
|---|---:|---:|
| C++ implementation (`.cpp`) | 22 | 25,097 |
| Public headers (`.h`) | 24 | 3,236 |
| GLSL stages | 26 | 2,542 |
| **Total inspected source** | **72** | **30,875** |

Read in full: all 24 headers, `src/main.cpp` (4,290 lines), `shaders/post.frag`.
Read in targeted ranges: every other `.cpp` and the remaining shaders. No source was changed.
