# Interactive 3D Flight & Realistic Addis Ababa World Simulator — Engineering Project Report

## 1. Executive Summary

This report documents the complete architecture, rendering algorithms, procedural world systems, **Phase 1 Realistic Graphics Upgrade**, and verified benchmarks of **FlightSimulator**, a real-time **C++17** and **OpenGL 3.3 Core Profile** 3D flight simulator tailored for an **NVIDIA GeForce GTX 1050 Ti with Max-Q Design (`4,096 MiB` VRAM, `8 GB` RAM)**.

While preserving all existing 6-DOF aerodynamic flight physics, infinite procedural terrain streaming, separated Addis Ababa macro environments (**Urban City**, **Countryside Transition**, and **Entoto Forest & Mountains**), non-grid curved roads and overpass interchange, dual-chunk **Bole International Airport (`HAAB`)**, six-mode weather system, day/night cycle, cameras, collision detection, and flight HUD, Phase 1 upgrades the visual pipeline with:

- **Linear HDR Offscreen Rendering, Dynamic MSAA (`0x/2x/4x`), and ACES Filmic Tone Mapping (`PostProcess`)**
- **Cascaded Shadow Maps (`ShadowMap`)** with texel-snapped orthographic cascades (`GL_TEXTURE_2D_ARRAY`) and Poisson PCF smoothing
- **High-Resolution `1024×1024` sRGB Terrain Textures + Up to `16x` Anisotropic Filtering (`Terrain`)** with stochastic anti-tiling, tri-planar basalt cliffs, luminance micro-bump perturbation, and animated water reflections
- **Expanded Instanced City, Forest, and Airport Geometry (`City`, `MESH_COUNT = 29`)**, curtain-wall reflections, interior window parallax, wet asphalt rain puddles, smooth waterfall foam cascades, and Rayleigh/Mie atmospheric scattering
- **Interactive Graphics Settings Menu (`GraphicsSettings`, `HUD`)** toggleable live at runtime (`F1`, `M`, or HUD button)

---

## 2. Technology Stack & Architecture

- **Language & Graphics API**: C++17, OpenGL 3.3 Core Profile (strict compatibility preserved; dedicated GPU requested via exported `NvOptimusEnablement = 0x00000001` and `AmdPowerXpressRequestHighPerformance = 1`).
- **Libraries (`vcpkg`, `x64-windows`)**: `glad` (`0.1.36`), `glfw3` (`3.5.1`), `glm` (`1.0.3`), `stb`, `egl-registry`, `opengl-registry`.
- **Build Toolchain**: CMake (`Release` with `Ninja`), `vcpkg`, MSVC `19.29.30133.0`.
- **Modular Source Layout**:
  - `include/GraphicsSettings.h`, `src/GraphicsSettings.cpp` — Quality tier presets (`Low`, `Medium`, `High`, `Ultra`, `Custom`), dynamic parameter calculation, and runtime reconfiguration.
  - `include/PostProcess.h`, `src/PostProcess.cpp`, `shaders/post.vert`, `shaders/post.frag` — `GL_RGBA16F` MSAA FBO, resolve blit, 5-tap bright-pass bloom halo, ACES Filmic tone mapping, and display gamma correction.
  - `include/ShadowMap.h`, `src/ShadowMap.cpp`, `shaders/shadow_terrain.vert`, `shaders/shadow_city.vert`, `shaders/shadow_aircraft.vert`, `shaders/shadow.frag` — `1–3` depth shadow cascades (`1024²`–`2048²`) using `sampler2DArrayShadow`.
  - `include/Terrain.h`, `src/Terrain.cpp`, `shaders/terrain.vert`, `shaders/terrain.frag` — Infinite heightfield streaming, `1024×1024` sRGB texture mipmapping (`256/512/1024` tiers), `1x–16x` anisotropic filtering, tri-planar cliffs, micro-bump shading, and water reflections.
  - `include/City.h`, `src/City.cpp`, `shaders/city.vert`, `shaders/city.frag` — Addis Ababa districts, seam-locked curved roads, flyover overpass, dual-chunk `HAAB`, `29` instanced mesh types, GPU instancing (`instanceVbo`), wet asphalt puddles, interior window parallax, and waterfall cascade shader.
  - `include/Skybox.h`, `src/Skybox.cpp`, `shaders/skybox.frag` — Rayleigh/Mie dome scattering, animated FBM clouds (`2–5` octaves), twinkling stars, and HDR sun/moon glare.
  - `include/Weather.h`, `src/Weather.cpp`, `shaders/particle.frag` — Six weather conditions, scaled precipitation particle pool (`kMaxParticles = 4200`), wind & storm turbulence.
  - `include/Aircraft.h`, `src/Aircraft.cpp`, `shaders/aircraft.frag` — Player jet geometry, shadow casting pass, and Fresnel specular airframe shading.
  - `include/HUD.h`, `src/HUD.cpp`, `src/Lighting.cpp`, `src/Camera.cpp`, `src/Collision.cpp`, `src/main.cpp` — 3-pass render orchestrator, flight telemetry HUD, clickable `GRAPHICS SETTINGS` modal, and automated self-test CLI harness.

---

## 3. Graphical Pipeline & Mathematical Algorithms (Phase 1)

### 3.1 Three-Pass Linear HDR + CSM Rendering Architecture

Each frame executes three coordinated GPU passes:

1. **Pass 1 — Cascaded Shadow Map (`ShadowMap`)**:
   - Up to `3` orthographic cascades (`m_cascadeRadii`: `460 m` for 1 cascade; `210 / 1080 m` for 2 cascades; `170 / 760 / 2150 m` for 3 cascades) follow camera-relative world coordinates ahead of the aircraft.
   - Ortho projection bounds are quantized to world-space texel increments so shadow edges remain stable without sub-texel shimmering during pitch/roll maneuvers.
   - `m_shadowStrength` attenuates smoothly across overcast weather (`weatherAttenuation`), twilight elevations (`clamp((rawElev + 0.02f) / 0.12f, 0, 1)`), and moonlight (`nightFactor`), while clamping light direction `dir.y >= 0.14f` for stable golden-hour shadows at `06:10 DAWN` and `17:52 DUSK`.
2. **Pass 2 — Linear HDR Multisampled Scene (`PostProcess::beginScenePass`)**:
   - All opaque terrain, city buildings, roads, airport surfaces, aircraft, skybox, and blended water/particles render in linear light space into a `GL_RGBA16F` multisampled renderbuffer (`0`, `2`, or `4` samples).
   - Sky, sunlight, sun disc (`4.2×` peak), aircraft exhausts, ALS strobes, and night building lights output values `> 1.0` directly into HDR space.
3. **Pass 3 — Resolve, Bloom & ACES Filmic Tone Mapping (`PostProcess::endAndPresent`, `shaders/post.frag`)**:
   - `glBlitFramebuffer` resolves MSAA color into `m_resolveColorTex` (`GL_RGBA16F`).
   - A 5-tap diamond bright-pass filter extracts highlights above luminance `~0.85` for soft solar/beacon/emissive bloom (`uBloomEnabled`).
   - **ACES Filmic Curve** (`acesFilmic(hdr * uExposure)`) compresses extreme solar/sunset/exhaust luminance smoothly into `[0, 1]` before `pow(mapped, vec3(1.0 / 2.2))` display gamma encoding.
   - The crisp 2D HUD and interactive `GRAPHICS SETTINGS` modal render afterward in screen space without bloom bleeding into telemetry text.

### 3.2 Terrain Shading, Tri-Planar Cliffs & Anisotropic Texturing

- **Procedural Seam-Free `1024×1024` Textures**: `textures/terrain/{grass,rock,sand,snow}.png` were regenerated at `1024×1024` with periodic multi-octave noise, layered basalt strata + lichen detail (`rock.png`), wind-rippled river sand (`sand.png`), and crystalline drifts (`snow.png`), and uploaded as `GL_SRGB8_ALPHA8` (or CPU box-downsampled to `512` / `256` on `Medium` / `Low`).
- **Hardware Anisotropic Filtering**: Queries `GLAD_GL_EXT_texture_filter_anisotropic` and applies `1x` / `4x` / `8x` / `16x` `GL_TEXTURE_MAX_ANISOTROPY_EXT` to keep grazing runway and terrain horizons sharp.
- **Anti-Tiling & Tri-Planar Projection (`shaders/terrain.frag`)**:
  - `sampleMultiScale` combines `88x` micro, `22x` mid, and `sampleAntiTile` `5x` macro (`textureGrad` blended cell hashes) lookups.
  - `sampleRockTriplanar` blends vertical `worldPos.zy` / `worldPos.xy` rock strata projections (`pow(abs(normal), 3.0)`) when slope Steepness overrides UV stretching, skipping side fetches automatically on flat ground (`nrm.y > 0.92`).
  - **Luminance Micro-Bump Perturbation**: Computes screen-space height/luminance derivatives (`dFdx`/`dFdy` of `lum` and `vWorldPos`) to add raking-sun micro-relief to mountain rock craters and grass ridges without extra normal map texture binds.
- **Animated Freshwater Lakes & Rivers**: Multi-directional periodic sine/cosine waves disturb `waterNormal` across `vTexCoord`, evaluated against Fresnel reflectivity (`0.02 + 0.98 * (1 - N·V)^5`), sky zenith/horizon gradients, and sun specular glint.

### 3.3 City, Forest, Road, Waterfall & Airport Visual Upgrades

- **Geometry Refinements (`src/City.cpp`, `include/City.h`)**:
  - Added `MESH_CHAMFER_TOWER = 26` (octagonal corner chamfers breaking boxy downtown outlines), `MESH_TREE_CYPRESS = 27` (tall highland conifer spires), and `MESH_SHRUB_GRASS = 28` (wilderness & parkland undergrowth clusters).
  - Upgraded `MESH_TREE` & `MESH_TREE_BROAD` from low-poly octahedral/hexagonal facets to smooth-normal multi-lobe layered crowns and splayed branches; upgraded `MESH_AIRCRAFT_JET` to a 14-sided smooth-normal fuselage with cylindrical turbofan engines and strut-supported ribbed `MESH_JETWAY` piers.
  - Replaced harsh primary-red park sand/plaza accents with muted Addis travertine stone courts.
  - Each `MeshSlot` now owns a dedicated `instanceVbo` orphaned via `glBufferData(..., nullptr, GL_STREAM_DRAW)` prior to `glBufferSubData`, eliminating single-frame driver buffer-offset ghosting.
- **Shader Material Fidelity (`shaders/city.frag`, `shaders/city.vert`)**:
  - **Curved-Slope Entoto Cascade Waterfall (`gType == 24`)**: Smooth `fallFactor = smoothstep(0.95, 0.54, abs(normal.y))` blends frothy animated dual-octave foam on vertical cliffs into glossy Fresnel mountain pool reflections with zero step seam.
  - **Micro-Grain Runway & Road Asphalt (`gType == 10, 16`) + Wet Puddles**: Replaces blocky noise with continuous fine mineral grain, dynamic rain puddle masks (`uWeatherWetness`), darkened wet diffuse albedo, sharp mirror reflections, and night amber streetlamp reflection streaks.
  - **Detailed Urban Facades & Glass Curtain Walls (`mType <= 4, 10, 11, 21`)**: Procedural corner/base ambient occlusion, parallax interior floor/blind shading (`viewDir.xz`), window tint diversity, warm/cool interior lighting grids at dusk/night, and sky reflections on mullions and terminal rotunda glass.
  - **Foliage Wind Sway & Subsurface Translucency**: Vertex-shader gentle canopy sway (`city.vert`) paired with multi-tone leaf dapple and backlit sun translucency (`pow(max(dot(viewDir, -sunDir), 0.0), 3.0)`).

### 3.4 Interactive Graphics Settings Menu (`F1` / `M` / HUD)

| Preset | Textures | Shadows (`Array`) | PCF Taps | MSAA | Anisotropy | View Radius / Far | Weather Scale (Octaves) | Vegetation | Target Use |
|---|---|---|---|---|---|---|---|---|---|
| **LOW** | `256` | `OFF` | `0` | `OFF` | `OFF (1x)` | `3` (`6200 m`) | `0.35x` (`2`, bloom off) | `0.40x` | Max speed / battery |
| **MEDIUM** | `512` | `1024 × 2` | `3` | `2X` | `4X` | `4` (`8000 m`) | `0.68x` (`3`, bloom on) | `0.72x` | Balanced `1080p` `60+ FPS` |
| **HIGH** *(Default)* | `1024` | `2048 × 2` | `4` | `2X` | `8X` | `4+1` (`9200 m`) | `1.00x` (`4`, bloom on) | `1.00x` | Tuned **GTX 1050 Ti Max-Q** |
| **ULTRA** | `1024` | `2048 × 3` | `6` | `4X` | `16X` | `5` (`11200 m`) | `1.45x` (`5`, bloom on) | `1.35x` | Maximum visual fidelity |

All eight rows plus presets, `RESET DEFAULTS`, and `CLOSE [F1]` are directly clickable in `HUD::hitTestGraphicsMenu` and take effect immediately on `Terrain`, `City`, `ShadowMap`, `Weather`, `Skybox`, `PostProcess`, and the GLFW window size (`1280×720`, `1600×900`, `1920×1080`). Any individual row tweak automatically switches the active header badge to `CUSTOM`.

---

## 4. Clean Build & Automated Verification (Post-Final Edit)

### 4.1 Clean `CMake + Ninja + vcpkg` Release Build (`build_vcpkg_check`)
- Toolchain: `C:/vcpkg/scripts/buildsystems/vcpkg.cmake` (`x64-windows` triplet), `MSVC 19.29.30133.0`, `Ninja`, `CMAKE_BUILD_TYPE=Release`.
- Output: Restored `8` binary-cached `vcpkg` packages (`egl-registry`, `glad@0.1.36`, `glfw3@3.5.1`, `glm@1.0.3`, `opengl-registry`, `stb`, `vcpkg-cmake`, `vcpkg-cmake-config`) in `4.4 s`, compiled all `[1/16]..[16/16]` build steps with **0 errors**, executed `build_vcpkg_check\FlightSimulator.exe --verify-frames 5` (`[INFO] 6-DOF, infinite chunks, boundary collision, and weather self-tests passed (90 chunks, 737280 triangles)`, `5 frames rendered`, exit code `0`), then removed `build_vcpkg_check`.

### 4.2 Automated CLI Self-Test Suite (`build\FlightSimulator.exe`)
All four runtime self-test invocations executed after the final code/shader edit exited cleanly (`exit code 0`, `90 chunks, 737280 triangles`):
- `FlightSimulator.exe --verify-frames 5`
- `FlightSimulator.exe --far-test --verify-frames 5`
- `FlightSimulator.exe --city-seed 9001 --verify-frames 5`
- `FlightSimulator.exe --1080p --quality high --verify-frames 5`

---

## 5. Before-and-After Visual & Performance Results

All `after_*.png` screenshots below were captured and visually inspected **after** the final C++/GLSL edits on the **NVIDIA GeForce GTX 1050 Ti Max-Q** laptop GPU:

### 5.1 Core Scenarios (`1280 × 720`, Before vs. After `HIGH`)

| Scenario | Before Capture (`720p`) | Before FPS | After Capture (`720p High`) | After FPS | Visual Improvements Verified |
|---|---|---:|---|---:|---|
| 1. High-Altitude City & Entoto | `before_01_high_city.png` | `73` | `after_01_high_city.png` | `55` | `1024px` rock/grass mountains, crisp skyline shadows, muted stone parks, crisp visibility |
| 2. Low Bole Commercial | `before_02_low_city.png` | `82` | `after_02_low_city.png` | `69` | Deep CSM building/tree shadows, chamfered skyscrapers, rounded jacaranda/pine canopies |
| 3. Building & Meskel Closeup | `before_03_building_closeup.png` | `82` | `after_03_building_closeup.png` | `67` | Travertine Meskel Square replacing bright red/yellow patch, parallax window depth, crisp shadows |
| 4. Entoto Forest & Waterfall | `before_04_forest_mountain.png` | `83` | `after_04_forest_mountain.png` | `67` | Tri-planar basalt gorge, smooth slope-blended whitewater waterfall, multi-lobe trees + shadows |
| 5. Overpass & Highway | `before_05_road_highway.png` | `83` | `after_05_road_highway.png` | `68` | Smooth tarmac micro-grain, viaduct shadow cast across underpass, rich forest hills behind |
| 6. Bole Airport (`HAAB`) | `before_06_airport_aircraft.png` | `83` | `after_06_airport_aircraft.png` | `65` | Zero blocky tarmac pixels, concrete apron `6 m` bays, sleek 14-sided jetliners with cast shadows |
| 7. Golden-Hour Sunrise | `before_07_sunrise.png` | `83` | `after_07_sunrise.png` | `66` | HDR solar glare + ACES twilight scatter, long `+2 deg` warm sunrise shadows, atmospheric glow |
| 8. Golden-Hour Sunset | `before_08_sunset.png` | `81` | `after_08_sunset.png` | `69` | Balanced ACES solar disc & bloom, rim-lit downtown silhouettes, dusk park shadows |
| 9. Nighttime City & Stadium | `before_09_nighttime_city.png` | `81` | `after_09_nighttime_city.png` | `65` | High-contrast ACES night sky & stars, warm/cool interior windows, stadium floodlighting |
| 10. Rain & Wet Reflections | `before_10_rain_fog.png` | `74` | `after_10_rain_fog.png` | `66` | Mirror-like rain puddles across roads & stadiums, darkened wet surfaces, rain particle streaks |

### 5.2 Graphics Settings Menu & `1920 × 1080` Preset Scaling (`Bole Commercial`, `109–144` Chunks)

| Screenshot | Resolution & Preset | Measured FPS | Active Chunks | Key Visual / Quality State |
|---|---|---:|---:|---|
| `after_11_settings_menu.png` | `1920 × 1080` `HIGH` *(Menu Open)* | `59` | `109` | Clickable `GRAPHICS SETTINGS` UI rendered sharply over live `2X MSAA` / `2048×2` scene |
| `after_12_1080p_low.png` | `1920 × 1080` `LOW` | `64` | `109` | Shadows `OFF`, `0x` MSAA, `256` textures, reduced foliage, smooth `60+ FPS` |
| `after_13_1080p_medium.png` | `1920 × 1080` `MEDIUM` | `64` | `109` | `1024×2` shadows, `2X MSAA`, `4X` aniso, `512` textures, `60+ FPS` |
| `after_15_1080p_high.png` | `1920 × 1080` `HIGH` | `52` | `109` | `2048×2` shadows, `2X MSAA`, `8X` aniso, `1024` textures (`52 FPS` dense skyscraper core) |
| `after_14_1080p_ultra.png` | `1920 × 1080` `ULTRA` | `40` | `144` | `2048×3` cascades, `4X MSAA`, `16X` aniso, `5`-octave clouds, `1.35x` vegetation |

![High City Before](screenshots/before_01_high_city.png)
![High City After](screenshots/after_01_high_city.png)
![Building Closeup Before](screenshots/before_03_building_closeup.png)
![Building Closeup After](screenshots/after_03_building_closeup.png)
![Entoto Forest Waterfall Before](screenshots/before_04_forest_mountain.png)
![Entoto Forest Waterfall After](screenshots/after_04_forest_mountain.png)
![HAAB Airport Before](screenshots/before_06_airport_aircraft.png)
![HAAB Airport After](screenshots/after_06_airport_aircraft.png)
![Sunset Before](screenshots/before_08_sunset.png)
![Sunset After](screenshots/after_08_sunset.png)
![Rain Puddles Before](screenshots/before_10_rain_fog.png)
![Rain Puddles After](screenshots/after_10_rain_fog.png)
![Interactive Graphics Settings Menu](screenshots/after_11_settings_menu.png)

### 5.3 Scope & Verification Notes
- **Desktop Display / VSync**: `glfwSwapInterval(1)` remains enabled in `src/main.cpp` to prevent screen tearing during flight maneuvers; therefore light presets cap near display refresh (`64–69 FPS`) while dense `1080p` downtown views measure `52 FPS` (`High`, `109` chunks) and `40 FPS` (`Ultra`, `144` chunks), well within `4 GB VRAM` and `8 GB RAM`.
- **Interactive Input Coverage**: All HUD Graphics Settings mouse hit-testing (`hitTestGraphicsMenu`), keyboard shortcuts (`F1`/`M`), and 6-DOF bindings remain implemented in `src/main.cpp` and `src/HUD.cpp`; automated captures exercised deterministic CLI startup switches (`--quality`, `--1080p`, `--settings-open`) and flight verification tests (`--verify-frames`).
