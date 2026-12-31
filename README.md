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
  - **Live `1024×512` Avionics FBO (`cockpit_display` Shader)**: Renders the classic 6-Pack (**Airspeed Indicator** `kts`, **Artificial Horizon** with clipped sky/earth, rotating bank/pitch ladder & ILS LOC/G/S diamonds, **Altimeter** `ft` + AGL, **Turn Coordinator** + slip ball, **Heading Indicator** rotating compass card + AP heading bug, **Vertical Speed** `fpm`), interactive **3-Page MFD (`[TAB]` or bezel click)**: **Page 0 `ENG/FUEL`** (`ENG1/ENG2` N1/EGT/status, `2400 kg` Jet-A1 fuel gauge/FF/endurance, Damage, Flaps, 3-Green Gear), **Page 1 `GPS MAP`** (`160×160` relief-shaded procedural moving map: elevation tint, north-west hillshading, contour lines, water, Entoto forest, Addis urban footprint, avenues, HAAB runways, scale bar, Track-Up/North-Up & zoom — same 6K/3K/1.5K range), **Page 2 `AP/ILS`** (Flight Director modes, bug selectors & live LOC/GS deviation bar), and **8 Glare-Shield Master Warning/Caution Annunciators** (`STALL`, `OVERSPD`, `LOW FUEL / LOW PWR`, `ENG FAIL / ENG DMG`, `GEAR UP`, `FLAP VFE`, `HI SINK`, `LOW ALT`) with anti-spam `SoundSystem` caution chimes and day/night responsive backlighting.

### Phase 3 Complete Flight Experience Systems
- **Real-Time 44.1 kHz Stereo Audio Engine (`SoundSystem`)**: Synthesizes continuous PCM buffers streamed via Windows `waveOut` (`winmm.lib`) for independent Left/Right turbine spool/start/shutdown/failure harmonics, speed/pressure aerodynamic wind with automatic canopy low-pass attenuation in Cockpit view, hydraulic gear & flap servos + lock clunks, touchdown thumps/rollout/brake squeal, rain/storm/wind & 3D-panned thunderclaps, spatial 3D positional audio for HAAB airport apron/AI traffic, road vehicles, waterfalls/rivers & forests, and anti-spam avionics chimes/alarms. Each airframe has its own engine sound character (`EngineSoundProfile` in `AircraftSpec`, synthesis in `SoundSystem::renderMixBlock`): business jet = small, high-pitched turbine whine with light blast; Boeing 737 = deep-rumble high-bypass fan growl; Airbus A320 = brighter, smoother fan whine; Cessna 172 = 4-cylinder piston-prop with idle lope and prop thrum; F-16 = single afterburning turbofan with strong whine and an afterburner light-off kick above ~78% throttle.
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
`--quality <low|medium|high|ultra>`, `--1080p`, `--900p`, `--settings-open`, `--audio-tab`, `--crash-mode <on|off>`, `--crash-demo`, `--gear-up`, `--gear-moving`, `--flaps <0..3>`, `--throttle <0..100>`, `--control-input <pitch> <roll> <yaw>`, `--start-speed <mps>`, `--city-seed <n>`, `--weather <name>`, `--auto-weather`, `--time <0..24>`, `--camera cockpit`, `--cockpit-look <yaw> <pitch>`, `--cockpit-fov <deg>`, `--cockpit-hud`, `--dimmer <0..4>`, `--low-fuel`, `--single-engine`, `--mfd-page <0..2>`, `--ap-engage`, `--nav-engage`, `--apr-engage`, `--ils-preset <0..4>`, `--aircraft <bizjet|b737|a320|c172|f16>`, `--aircraft-menu`, `--far-test`, `--start-xz <x> <z>`, `--start-alt <m>`, `--start-heading <deg>`, `--start-pitch <deg>`, `--level-flight`, `--verify-frames <n>`, `--screenshot <path>`, `--self-test`.

Automated audits: `--audit-flight` runs the generic 44-point integration audit. It uses the default twinjet business aircraft, not the A320neo. `--verify-a320` runs the Airbus A320neo aircraft-specific verification (18 checks against the real A320neo catalog spec and model). `--verify-c172` runs the Cessna 172 aircraft-specific verification (21 checks: piston engine start/stop, throttle/prop RPM, fuel burn, flaps and VFE limits, controls, brakes/parking brake, takeoff, climb, cruise, no-autopilot refusal, manual approach/touchdown, rollout/shutdown, cockpit telemetry and interior, cameras and piston-prop audio). `--verify-aircraft <id>` runs the 9-check cross-aircraft regression (takeoff, climb, cruise, autopilot cycle, approach, touchdown, touchdown speed, gear integrity, rollout) for one catalog aircraft: `bizjet`, `b737`, `a320`, `c172` or `f16`. The Cessna 172 has no autopilot, autothrottle or ILS in its spec: the regression then confirms that autopilot engagement is refused and flies the same profile by hand. All flags exit with code 0 only when every check passes. A normal launch opens the aircraft menu at once (quick start); the full built-in startup self-verification suite runs automatically for every automated flag above, and can be forced for any launch with `--self-test`.

---

## Cockpit Glass & Aerodynamic Visuals

- **Cockpit glass (`GlassEffects`)**: GPU-generated raindrops that bead, slide and merge on the windshield and side windows, animated wipers that clear the swept band, Fresnel sky/sun reflections, interior fogging and frost/ice that build up slowly and clear with defog/de-ice. Droplet flow follows airspeed, roll/yaw and gravity; high speed pushes water to the edges and removes it.
- **Aerodynamic visuals (`AeroEffects`)**: wingtip vortices that grow with lift, angle of attack and humidity; high-altitude contrails that persist and dissipate; wing condensation in high-G turns; and faint airflow traces. All effects use one instanced particle pool and fade out on their own.

## Aircraft Selection & Airframes

- **Pre-flight hangar (`AircraftSelect`)**: before the flight starts, a full-screen selection menu shows the aircraft list, a large live 3D preview of the real model, and the name, category, description and specifications. Drag with the left mouse button to rotate the preview, use the mouse wheel to zoom, click a card or press `UP`/`DOWN` to browse, then press `ENTER` or click **START FLIGHT**.
- **Data-driven airframes (`AircraftSpec` / `AircraftCatalog`)**: the default twinjet business aircraft is joined by a Boeing 737-800, Airbus A320neo, Cessna 172 Skyhawk and F-16C. Each has its own top/cruise/stall speed, ceiling, acceleration, pitch/roll/yaw rates, climb rate, mass, fuel capacity and burn, engine count and sound pitch, system availability, cockpit eye point, gear contact points and collision probe dimensions. The flight model reads these values every frame, so handling and performance really change.
- **Model availability is honest**: an airframe entry shows `MODEL MISSING` and cannot start a flight unless its OBJ file exists at `models/aircraft.obj`, `models/b737.obj`, `models/a320.obj`, `models/cessna172.obj` or `models/f16.obj` with usable geometry. The last chosen aircraft is saved in `flight_settings.cfg`.
- **Airbus A320neo exterior (`models/a320.obj`, `tools/generate_a320_model.js`)**: 37.6 m airframe with drooped Airbus nose, wrap-around gloss-black flight-deck mask with two forward windshields and four side windows, sharklet wingtips, 25-degree swept wings with slats, inboard/outboard flaps, ailerons, spoilers and flap-track canoes, 7.8 m swept fin and stabiliser, detailed passenger/emergency/cargo doors, antennas, livery titles and two CFM LEAP-1A nacelles with chevron fan nozzles and rotating fans. Animated gear legs, control surfaces and exterior lights are built at runtime from the catalog part layout.
- **Airbus A320neo flight deck and cabin (`Cockpit::buildAirbusA320Interior`)**: dedicated 3D deck with two side-sticks (no control yoke), PFD/ND displays for both pilots, ECAM upper (E/WD) and lower (S/D) displays, a glareshield FCU with four clickable value windows (SPD, HDG, ALT, V/S) and seven clickable mode keys (AP, HDG, ALT, V/S, NAV, APPR, A/THR), two pedestal MCDUs, a centre pedestal with thrust, speed-brake and flap levers, landing-gear lever on the panel, rudder pedals, seats, overhead panel, glazing frame, and a 3-3 economy cabin (14 rows, aisle, overhead bins, windows, doors, EXIT signs). Weather glass and wiper effects use the shared flight-deck pane layout.
- **Airbus FCU controls**: click the left or right half of a value window to decrease or increase the shared autopilot target (SPD ±5 kt, HDG ±5°, ALT ±500 ft, V/S ±100 fpm). Click a mode key to toggle the shared autopilot mode (AP master, HDG, ALT, V/S, NAV, APPR, A/THR). Active modes are green; selected values are cyan. The same functions use the existing keyboard keys (U, Y, J, `;`, F4, X, F3).
- **Cessna 172 Skyhawk exterior (`models/cessna172.obj`, `tools/generate_cessna172_model.js`)**: 19,385-triangle high-wing airframe (12 material sections) with a superellipse fuselage loft (wide flat-sided cowl with a rounded lip bead, two large cooling inlets and an oil-cooler exit on the nose bowl, cowl deck, two-pane windshield with centre divider, tinted door and rear side windows in rubber gaskets, door and left baggage door with seals, hinges, handles, rivet rows and panel seams), airfoil wings with dihedral, rounded tips, rib seams, fuel caps with white ring markings, rivet rows, inspection panels, outline-marked access covers, hinge rods and brackets, streamlined struts with cuffs, fin with rounded tip and dorsal fillet, tailplane, elevator and rudder hinge rods and brackets, wingtip lamp pods, antenna whips, pitot tube, exhaust stacks and tie-down rings. White-and-blue livery: white body, blue belly with navy/blue/navy side stripes, blue upper wing with white `N172SK` on the left wing top, navy wingtips, white fin base with a navy break pinstripe under the blue fin field and navy rounded top cap, blue rudder, navy `N172SK` on both fuselage sides. Material kinds 12-21 add propeller blade paint, yellow blade tips, light-aircraft tire, aluminium rim, painted/chrome gear leg, exhaust steel, rubber seals, tinted cabin glazing that mixes in sky reflection (kind 19), soft radial prop blur (kind 20) and glossy white wheel-fairing paint (kind 21) for the C172; the hangar preview uses a slightly tighter frame and a less washed-out studio rig for the C172 only. The animated flaps, ailerons, elevators, rudder, wheels, streamlined white wheel fairings (navy tail accent, the nose one steers with the wheel), propeller (rounded glossy white spinner, twisted airfoil blades, r.p.m.-driven smear and blur disc) and lamps come from `AircraftPartLayout` in `makeCessna172()`.
- **Cessna 172 analog cockpit and cabin (`Cockpit::buildCessna172Interior`, `Cockpit::drawCessnaPanel`)**: high-wing cabin with a dark vinyl panel carrying a 1024x512 atlas: airspeed indicator, attitude indicator, altimeter, turn coordinator, heading indicator, vertical speed indicator, tachometer, oil temperature/pressure, EGT, left/right fuel gauges, ammeter, a GNS-style GPS navigator, COM/NAV radio, transponder, audio panel, rocker switch row, magnetic compass, warning lamps and circuit breakers. The 3D cabin adds a glareshield, dual control yokes and columns, rudder pedals, throttle, mixture, carburettor heat, parking brake, flap lever, pitch trim wheel, primer and fuel selector, two tan front seats with lap belts, a rear bench and headrests, door cards, headliner with dome lights and sun visors, and framed windshield, door and rear side windows.
- **Cessna 172 piston systems**: the engine model runs on a single piston-prop branch: idle spool floor 0.035 (about 710 RPM), 650..2400 RPM with throttle, EGT 430..730 C, fuel burn 0.0011 + 0.0063 x spool kg/s, and piston-specific flap limit speeds (110 KIAS at 10 deg, 85 KIAS at 20/30 deg). The C172 has no autopilot, autothrottle or ILS.
- **Cessna 172 audio**: `SoundSystem` synthesises a piston-prop engine (4-cylinder firing frequency 21..80 Hz, idle RPM lope, 4-harmonic two-blade propeller thrum, prop-wash exhaust pulse noise, starter chug, shutdown wind-down) with no turbine whine or jet blast, feeds part of the engine sound directly into the cockpit mix, and scales wind/cabin noise for low GA airspeeds.
- **Cessna 172 cameras**: pilot eye at the left seat, `--copilot` for the right seat, `--camera cabin` for the rear bench, and `--view engine|prop|gear` close-ups; the shared chase, rear, head-look and orbit cameras work unchanged.
- **Simplified Airbus behaviour**: the A320 reuses the simulator's flight model, autopilot, autothrottle, ILS, GPWS, fuel and gear systems. The FCU only presets the shared autopilot targets and toggles the shared autopilot modes; there are no Airbus managed/selected speed or Mach modes, no rotary FCU knobs, no flight-law modes (Normal/Alternate/Direct law, alpha protection), no MCDU flight planning and no ECAM drill pages. The autoland flare keeps the touchdown speed above 1.20 × stall speed for aircraft with a stall model (the A320neo); other aircraft keep the idle flare retard. Static overhead switches and the brake/steering law are decorative; the clickable engine master switches and six exterior-light switches act on the real system circuits, as on the 737.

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
| **C** | Toggle camera mode (Chase <-> Cockpit, or leave the rear view) |
| **Insert** *(hold)* | Look back 180° from the cockpit; release to return smoothly |
| **Delete** | Toggle the external rear-looking camera |
| **F12** | Cycle windshield wipers (`OFF` / `SLOW` / `FAST`) |
| **Shift+F12** / **Ctrl+F12** | Toggle windshield defog / windshield de-ice |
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
