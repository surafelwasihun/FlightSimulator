# Interactive 3D Flight & Realistic Addis Ababa World Simulator (OpenGL 3.3 Core)

A real-time **C++17** and **OpenGL 3.3 Core Profile** 3D flight simulator built for Computer Graphics study on **Windows 11** with **CMake**, **vcpkg**, and **Visual Studio Code**. Pilot a twin-engine T-tail jet across a geographically organized, **Addis Ababa, Ethiopia inspired metropolitan basin** embedded inside an infinite procedural world with three clearly separated environments (**Urban City**, **Countryside Transition**, and **Forest & Entoto Mountains**), a realistic **non-grid curved road & overpass network**, an **animated cliff waterfall**, a dual-chunk **Bole International Airport (`HAAB`)** complex, and a **Phase 1 Physically-Inspired HDR Rendering & Graphics Settings Pipeline**.

---

## Key Features

### Phase 1 Realistic Graphics Upgrade (OpenGL 3.3 Core)
- **Linear HDR + MSAA + ACES Filmic Pipeline (`PostProcess`)**: Renders into an offscreen `GL_RGBA16F` MSAA framebuffer (`0x`, `2x`, or `4x` MSAA switchable live without recreating the GLFW context), resolves via `glBlitFramebuffer`, applies a 5-tap bright-pass solar/beacon/night bloom halo, ACES Filmic tone mapping, and display gamma correction (`1 / 2.2`).
- **Cascaded Shadow Maps (`ShadowMap`)**: Dedicated depth-only `GL_TEXTURE_2D_ARRAY` (`GL_DEPTH_COMPONENT24`, `1–3` cascades up to `2048×2048`) with camera-relative texel-snapped orthographic frusta, weather/golden-hour elevation attenuation, and Poisson PCF filtering (`0`–`6` taps).
- **High-Resolution Terrain Texturing & Anti-Tiling (`Terrain`)**: Seamless `1024×1024` terrain textures (`grass.png`, `rock.png`, `sand.png`, `snow.png`) uploaded in `GL_SRGB8_ALPHA8`, filtered with up to `16x` anisotropic filtering (`GL_EXT_texture_filter_anisotropic`), multi-scale blending, stochastic anti-tiling, tri-planar basalt cliff projection, luminance-gradient micro-bump lighting, and animated Fresnel river/lake water reflections.
- **Architectural, Forest & Airport Material Fidelity (`City`)**: Expands GPU-instanced meshes to `MESH_COUNT = 29` (`MESH_CHAMFER_TOWER`, `MESH_TREE_CYPRESS`, `MESH_SHRUB_GRASS`, 14-sided commercial `MESH_AIRCRAFT_JET` with cylindrical turbofans, ribbed jetways), window parallax/mullions, wet asphalt rain puddles, backlit foliage translucency, wind sway, and smooth slope-blended Entoto waterfall foam.
- **Interactive Settings Menu (`[F1]` / `[M]` / HUD Button — `[GRAPHICS | AUDIO]` Tabs)**: Live modal menu supporting `LOW`, `MEDIUM`, `HIGH` (GTX 1050 Ti Max-Q default), `ULTRA`, and `CUSTOM` graphics presets across Texture Quality (`256`/`512`/`1024`), Shadow Quality (`Off`/`Low`/`Med`/`High`/`Ultra`), Anti-Aliasing (`Off`/`2X MSAA`/`4X MSAA`), Anisotropic Filtering (`Off`/`4X`/`8X`/`16X`), View Distance, Weather Effects, Vegetation Density, Window Resolution (`1280×720`, `1600×900`, `1920×1080`), **Crash Mode (`ON`/`OFF`)**, and persistent 6-channel **Audio Mixer** volumes (`Master`, `Engines`, `Environment`, `Weather`, `Warnings`, `Cockpit`, `Mute`) stored in `flight_settings.cfg`.
- **Aircraft Collision, Damage & Crash System (`Collision`, `DamageSystem`, `CrashEffects`, `SoundSystem`)**:
  - **Runtime Crash Mode (`[F2]`, HUD `[F2] CRASH` badge, or Settings Menu)**: Default `ON`, saved persistently in `flight_settings.cfg`, switchable mid-flight without restart (`OFF` disables damage/lockdown immediately; `ON` resumes collision checks).
  - **7-Point Airframe & Multi-Obstacle Detection**: Matches `models/aircraft.obj` dimensions and tricycle landing gear contact points (`Nose`, `LeftMain`, `RightMain`, gear toggleable via **`[L]`**) across terrain, mountain cliffs, water basins, roads, elevated bridges (with unobstructed flight underneath), airport runways/taxiways/aprons/grass, trees, buildings/skyscrapers, airport towers/terminals, parked/AI jets, road vehicles, streetlights, and billboards.
  - **Airport Runway-Only Landing & Emergency Landing Anywhere**: Awards `SUCCESSFUL RUNWAY LANDING` only for gear-down, aligned touchdowns within real HAAB (`07R/25L`, `07L/25R`) or regional runway geometry, with HUD approach telemetry (`RUNWAY DETECTED`, `ALIGN WITH RUNWAY`, `TOO HIGH / TOO LOW`, `APPROACH SPEED`, centerline deviation, `LOWER GEAR [L]`). Evaluates `HARD RUNWAY LANDING`, `UNAUTHORIZED LANDING - TAXIWAY`, `OFF-RUNWAY LANDING`, `EMERGENCY LANDING - GRASS/FIELD`, `EMERGENCY LANDING - ROAD`, and `CRASHED` (`DamageSystem`, HDR `CrashEffects`, `SoundSystem`, `CinematicCrash` camera, `[ENTER]` Restart Flight).
- **Full 3D Interactive Aircraft Cockpit (`Cockpit`, `Camera`)**:
  - **Detailed 3D Interior & Moving Controls**: Complete cockpit tub inside the jet canopy (with dynamic cockpit-well culling keeping wings, engines & nose visible from the seat), panoramic unobstructed A-pillars, overhanging glareshield, pilot seat, articulated control yoke (`Pitch` & `Roll`), rudder pedals (`Yaw`), left-console throttle quadrant & 4-notch flap gate, right-panel landing gear lever (`DOWN/MOVING/UP` LED), and console lighting dimmer. Left-click/drag directly operates levers in cockpit view.
  - **Live `1024×512` Avionics FBO (`cockpit_display` Shader)**: Renders the classic 6-Pack (**Airspeed Indicator** `kts`, **Artificial Horizon** with clipped sky/earth, rotating bank/pitch ladder & ILS LOC/G/S diamonds, **Altimeter** `ft` + AGL, **Turn Coordinator** + slip ball, **Heading Indicator** rotating compass card + AP heading bug, **Vertical Speed** `fpm`), interactive **3-Page MFD (`[TAB]` or bezel click)**: **Page 0 `ENG/FUEL`** (`ENG1/ENG2` N1/EGT/status, `2400 kg` Jet-A1 fuel gauge/FF/endurance, Damage, Flaps, 3-Green Gear), **Page 1 `GPS MAP`** (`96×96` procedural Terrain/Entoto/Addis/Roads/HAAB RGBA moving map with Track-Up/North-Up & zoom), **Page 2 `AP/ILS`** (Flight Director modes, bug selectors & live LOC/GS deviation bar), and **8 Glare-Shield Master Warning/Caution Annunciators** (`STALL`, `OVERSPD`, `LOW FUEL / LOW PWR`, `ENG FAIL / ENG DMG`, `GEAR UP`, `FLAP VFE`, `HI SINK`, `LOW ALT`) with anti-spam `SoundSystem` caution chimes and day/night responsive backlighting.

### Phase 3 Complete Flight Experience Systems
- **Real-Time 44.1 kHz Stereo Audio Engine (`SoundSystem`)**: Synthesizes continuous PCM buffers streamed via Windows `waveOut` (`winmm.lib`) for independent Left/Right turbine spool/start/shutdown/failure harmonics, speed/pressure aerodynamic wind with automatic canopy low-pass attenuation in Cockpit view, hydraulic gear & flap servos + lock clunks, touchdown thumps/rollout/brake squeal, rain/storm/wind & 3D-panned thunderclaps, spatial 3D positional audio for HAAB airport apron/AI traffic, road vehicles, waterfalls/rivers & forests, and anti-spam avionics chimes/alarms.
- **Twin-Engine Management & Jet-A1 Fuel System (`Aircraft`, `DamageSystem`)**: Independent Left (`[8]`) and Right (`[9]`) `EngineLifecycleState` units (`Off`, `Starting`, `Running`, `Shutdown`, `Failed`, `[I]` Start Both, `[O]` Shutdown Both), asymmetric yaw/roll torque on single-engine operation (`~56%` thrust capacity), `2400 kg` fuel tank with thrust-proportional `kg/hr` burn, low-fuel warning (`<= 15%`), exhaustion flameout, and `[F8]` refuel on airport aprons/runways when stopped (`< 12 m/s`).
- **6-DOF Functional Autopilot & Autothrottle (`Autopilot`)**: Engages smoothly via `[U]` AP Master with `HDG` (`[Y]`), `ALT` (`[J]`), `VS` (`[;]`), `SPD` Autothrottle (`[F4]`), `GPS NAV` (`[X]`), and `ILS APR` (`[F3]`), `[F7]`/`[-]`/`[=]` target bug adjustment, instant manual flight-stick override disconnect (`> 0.35`), and emergency disconnect chime on severe damage / dual engine out / fuel starvation / touchdown rollout.
- **GPS Navigation & Procedural Moving Map (`NavigationSystem`)**: World-coordinate Addis Ababa departure/approach route (`MESKL -> ENTOT -> FAF07 -> RW07R -> HAAB`) plus distant procedural regional airports, custom waypoint creation 1 NM ahead (`[F9]`) and deletion (`[BACKSPACE]`), active leg sequencing (`[B]`, auto `< 240 m`), true `NM`, `kts` groundspeed, bearing, ETE, cross-track error (`XTK`), `Track-Up`/`North-Up` (`[F5]`) and 3 zoom ranges (`6K / 3K / 1.5K`, `[F10]`), driving AP `NAV` coupling.
- **ILS Landing Assistance (`IlsSystem`)**: Dual-frequency Localizer & `3.0°` Glideslope beams for HAAB (`AUTO`, `07R`, `25L`, `07L`, `25R`) and regional strips (`[F11]` preset cycle), with PFD/ADI magenta deviation diamonds, MFD bar, HUD approach readout, and coupled AP `APR` glideslope capture + autoland flare along an ICAO Bole obstacle-protected final approach corridor.
- **Optimus / Dual-GPU Acceleration**: Exports `NvOptimusEnablement` and `AmdPowerXpressRequestHighPerformance` so laptop hybrid graphics automatically select the dedicated GPU.

### Environment, World & Simulation Systems
- **Three Clearly Separated Environments (`Terrain` & `City`)**:
  1. **Addis Ababa Urban Basin (`38–54 m` plateau + Kebena River valley)**: **Downtown Addis**, **Bole Commercial**, **Meskel Square**, **Addis Ababa Stadium**, Red-Cross Hospitals, Civic Palaces, active **Tower Cranes**, chamfered office towers, and landscaped parks with **Jacaranda** blossoms, cypress spires, and undergrowth clusters.
  2. **Countryside Transition Belt (`COUNTRYSIDE`)**: Cultivated crop fields (`gType = 23`), open pastures, clustered rural Tukul farmsteads, sparse Acacias, and countryside feeder lanes.
  3. **Separate Natural Forest & Entoto Mountains (`ENTOTO HILLS`, `FOREST REGION`)**: Dense multi-species forests (`MESH_TREE`, `MESH_TREE_BROAD`, `MESH_TREE_CYPRESS`, `MESH_SHRUB_GRASS`), contour mountain roads with steel guardrails, zero city high-rises, and an **animated Entoto Cascade Waterfall & Mountain Stream (`gType = 24`)**.
- **Dual-Chunk Bole International Airport (`HAAB`)**: Strictly flat `y = 42.0 m` plateau across chunks `(1, -1)` and `(2, -1)` with parallel runways `07R/25L` and `07L/25R`, `6 m` concrete apron (`gType = 25`), Terminal 1 + Glass Terminal 2 Rotunda, `68 m` ATC tower, jetways, parked 14-sided jetliners, GSE vehicles, and sequential ALS rabbit strobes (`gType = 26`).
- **Non-Grid Curved Roads & Overpass Interchange**: Seam-locked curved spline road segments with an elevated Bole–Airport flyover overpass + underpass interchange (`gx = 6, gz = -4`) and tangent-tracking vehicle AI.
- **Weather, Day/Night & 6-DOF Flight**: Six weather states (`Sunny`, `Cloudy`, `Rainy`, `Foggy`, `Stormy`, `Snowy`) with Rayleigh/Mie sky scattering, FBM clouds, precipitation particles (`up to 4,200`), wind & turbulence, 24h day/night cycle, Chase/Cockpit cameras (`C`), collision detection, and live flight HUD.

---

## Before & After Visual Showcase

| Scene | Before (`720p`) | After (`720p High`) |
|---|---|---|
| High-Altitude City & Entoto | ![before_01](screenshots/before_01_high_city.png) | ![after_01](screenshots/after_01_high_city.png) |
| Building Closeup & Meskel Square | ![before_03](screenshots/before_03_building_closeup.png) | ![after_03](screenshots/after_03_building_closeup.png) |
| Forest, Basalt Cliffs & Waterfall | ![before_04](screenshots/before_04_forest_mountain.png) | ![after_04](screenshots/after_04_forest_mountain.png) |
| Bole Airport (`HAAB`) & Jetliners | ![before_06](screenshots/before_06_airport_aircraft.png) | ![after_06](screenshots/after_06_airport_aircraft.png) |
| Rain & Wet Pavement Reflections | ![before_10](screenshots/before_10_rain_fog.png) | ![after_10](screenshots/after_10_rain_fog.png) |
| Interactive Graphics Settings Menu (`1080p High`) | — | ![after_11](screenshots/after_11_settings_menu.png) |

---

## Build & Run Instructions (Windows 11 + Visual Studio Code)

### Prerequisites
1. **Visual Studio 2019 or 2022** (or Build Tools) with **Desktop development with C++** (`x64`).
2. **CMake** (3.16+) and **Ninja**.
3. **vcpkg** installed at `C:\vcpkg` (`VCPKG_ROOT`).

### Build & Run via CMake & vcpkg
```bat
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows
cmake --build build
build\FlightSimulator.exe
```

Optional CLI flags:
`--quality <low|medium|high|ultra>`, `--1080p`, `--900p`, `--settings-open`, `--audio-tab`, `--crash-mode <on|off>`, `--crash-demo`, `--gear-up`, `--gear-moving`, `--flaps <0..3>`, `--throttle <0..100>`, `--control-input <pitch> <roll> <yaw>`, `--start-speed <mps>`, `--city-seed <n>`, `--weather <name>`, `--auto-weather`, `--time <0..24>`, `--camera cockpit`, `--cockpit-look <yaw> <pitch>`, `--cockpit-fov <deg>`, `--cockpit-hud`, `--dimmer <0..4>`, `--low-fuel`, `--single-engine`, `--mfd-page <0..2>`, `--ap-engage`, `--nav-engage`, `--apr-engage`, `--ils-preset <0..4>`, `--far-test`, `--start-xz <x> <z>`, `--start-alt <m>`, `--start-heading <deg>`, `--start-pitch <deg>`, `--level-flight`, `--verify-frames <n>`, `--screenshot <path>`.

---

## Keyboard & Mouse Controls

> **Keybind Note (`[`/`]` Conflict Resolution):** `[` and `]` are preserved for continuous time-of-day adjustment (`lighting.advanceTimeHours`), so 4-notch **Flaps** (`0° / 10° / 20° / 30°`) are bound to **`,` (Comma)** and **`.` (Period)** to keep all existing bindings conflict-free.

| Input | Function |
|---|---|
| **W** / **S** | Pitch nose up / Pitch nose down (animates elevator & 3D cockpit yoke) |
| **A** / **D** | Roll left / Roll right (animates ailerons & 3D cockpit yoke) |
| **Q** / **E** | Yaw left / Yaw right (animates rudder & cockpit rudder pedals) |
| **Page Up** / **Page Down** *(or **Arrow Up** / **Down**)* | Increase / Decrease continuous throttle (`0%–100%`, syncs cockpit throttle levers) |
| **.** *(Period)* / **,** *(Comma)* | Extend / Retract flaps across 4 notches (`0°`, `10°` T/O, `20°` APP, `30°` LDG, syncs flap lever) |
| **R** / **F** | Climb / Descend vertical trim |
| **I** / **O** | Start Both Engines (`ENG1 + ENG2`) / Shutdown Both Engines |
| **8** / **9** | Toggle Engine 1 (Left) / Engine 2 (Right) individually (supports single-engine flight) |
| **F8** | Refuel Jet-A1 to `100%` (`2400 kg`) when parked/stopped (`< 12 m/s`) on airport apron or runway |
| **U** | Toggle Autopilot Master (`ON` / `OFF`) |
| **Y** / **J** / **;** / **F4** | Toggle Autopilot `HDG` Hold / `ALT` Hold / `VS` Hold / `SPD` Autothrottle |
| **X** / **F3** | Engage Autopilot `GPS NAV` Coupling / `ILS APR` Localizer + Glideslope Coupling |
| **F7** and **-** / **=** | Cycle Autopilot target bug (`HDG`, `ALT`, `VS`, `SPD`) and decrease/increase value |
| **TAB** *(or click 3D MFD)* | Cycle Cockpit MFD Page (`0: ENG/FUEL`, `1: GPS MAP`, `2: AP/ILS`) |
| **B** / **F5** / **F10** | Advance GPS active waypoint / Toggle Moving Map `TRACK-UP` vs `NORTH-UP` / Cycle zoom (`6K / 3K / 1.5K`) |
| **F9** / **Backspace** | Add custom GPS waypoint `1 NM` ahead / Remove active custom waypoint |
| **F11** | Cycle ILS tuned runway (`AUTO`, `07R`, `25L`, `07L`, `25R`) |
| **F6** | Toggle Master Audio Mute (`ON` / `OFF`) |
| **C** | Toggle camera mode (Chase <-> Cockpit) |
| **Right-Mouse Drag** / **Arrow Left/Right** *(Cockpit)* | Look smoothly inside cockpit (`±112° yaw`, `-44°..+40° pitch`) |
| **Mouse Wheel** *(Cockpit)* | Zoom cockpit FOV in/out (`34°–72°`) for instrument close-ups |
| **V** / **Middle-Mouse Click** *(Cockpit)* | Reset cockpit camera head look & zoom to straight-ahead |
| **K** *(or Click Dimmer Knob)* | Cycle cockpit instrument backlight (`AUTO`, `28%`, `55%`, `82%`, `100%`) |
| **H** *(Cockpit)* | Toggle optional 2D HUD overlay ON/OFF over 3D cockpit view |
| **Left-Click / Drag 3D Cockpit Controls** | Adjust throttle quadrant, cycle flaps/gear/dimmer, or cycle MFD pages |
| **L** | Toggle retractable 3D landing gear UP / DOWN (~2.2s smooth animation) |
| **F1** / **M** or **HUD `[F1] GFX`** | Open / Close interactive Settings Menu (`[GRAPHICS | AUDIO]` tabs) |
| **F2** or **HUD `[F2] CRASH`** | Toggle Crash Mode ON / OFF during flight |
| **ENTER** / **SPACE** (after crash) | Restart flight cleanly at spawn without restarting the app |
| **G** | Regenerate procedural cities with a new seed |
| **1** – **6** / **0** / **Z** / **N** | Weather states (`1` Sunny..`6` Snowy), Auto cycle, Next weather |
| **Mouse Click (HUD / Settings)** | Click weather pills, Crash Mode toggle, Audio Mixer sliders/mute, or Settings controls |
| **T** / **[** / **]** / **P** | Time-of-day presets, step time backward/forward, pause cycle |
| **ESC** | Close settings menu (if open) or exit application |
