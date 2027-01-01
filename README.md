# SWBF2017-VR (`v1.0.1`) — by **TalzorMod**

**Native DirectX 11 OpenXR PCVR Mod for *Star Wars Battlefront II (2017)***

> [Deutsche Anleitung / German README](README_DE.md) · Project by **[TalzorMod](https://github.com/TalzorMod)**

SWBF2017-VR is a standalone `dinput8.dll` proxy mod that brings **true native dual-eye 3D stereo VR**, **6DOF hand-aiming with tracked 1P blasters & Fire From Gun**, **built-in 1st-person Heroes, Villains & Reinforcements with 2-bone IK arms and 90 Hz 6DOF lightsabers**, **two-handed virtual stock stabilization**, **per-eye Frostbite TAA & 3D PBR reflections**, **projective asymmetric sky & cloud rendering**, **automatic 2D Campaign cutscene theater framing**, **native OpenXR Quad HUD & Depth Reprojection layers**, **controller haptics**, and an **in-headset 40-item quick-settings menu** to Frostbite 3's *Star Wars Battlefront II (2017)* via **OpenXR** — no external wrapper, no external injector, and zero runtime DLL dependencies.

> **IMPORTANT — OFFLINE ONLY (INSTANT ACTION, ARCADE & CAMPAIGN)**
> This mod is strictly designed for **offline single-player modes** (Instant Action, Arcade, and Single-Player Campaign). An integrated offline safety guard blocks online/multiplayer launch flags. **Remove `dinput8.dll` before playing online multiplayer.**

> **IMPORTANT — DIRECTX 11 REQUIRED**
> SWBF2017-VR hooks DirectX 11 (`GstRender.EnableDx12 0`). Before launching, make sure **Enable DirectX 12** is turned **OFF** in the game's Video Settings. If DirectX 12 is active (in `BootOptions` or at runtime), SWBF2017-VR automatically disables its hooks and displays a clear warning dialog so you can switch back to DirectX 11 cleanly.

---

## Key Features

- **Build-Independent Frostbite 3 Resolution**: Dynamically resolves **48 unique `.text` AOB signatures** (with cached section scanning and early MinHook trampoline reservation) plus runtime Frostbite `TypeInfo`/`FieldInfo` reflection across Steam, EA App, and Epic Games builds without hard-coded offsets or executable timestamps.
- **True Native Dual-Eye Stereo 3D (`StereoSBS`) & 6DOF Mono (`Mono6DOF`)**: Hooks `WorldRenderModule::setupViews` to render native per-eye D3D11 textures (auto-clamped to Frostbite's 4096 px RT ceiling for ultra-high-res HMDs like Pimax Crystal / Super) with asymmetric OpenXR eye FOVs, exact IPD, zero-copy direct SRV blitting, and frame-matched camera synchronization.
- **Frostbite VR Visuals, Volumetrics, HDR & Native OpenXR Layers**:
  - **Independent Per-Eye Temporal AA (`sbs_aa_mode = taa`)**, **stereo-safe per-eye HBAO**, **artifact-free outdoor volumetrics** (cleanly disables temporal volumetric froxel ghosts on Kashyyyk/Felucia/Tatooine without degrading HBAO), **disabled Transparent DoF** for crisp foliage, **3D world-space PBR Local Reflections** (with planar SSR disabled), **per-eye Shadow Culling**, **LOD `1.75`**, **Mip Bias `-0.60`**, **16× Anisotropic Filtering**, and **TPDF Interleaved Gradient Noise dithering**.
  - **Automatic 2D Campaign Cutscene Theater Quad**: Detects pre-rendered 2D Campaign Bink videos automatically when Frostbite stops submitting 3D world views and frames them as a 100% opaque VR Theater Quad directly in front of your current gaze, then resumes native `StereoSBS`/`Mono6DOF` seamlessly when 3D gameplay returns.
  - **Full SDR & HDR10 (`ST.2084 PQ` / `scRGB`) Pipeline**: Automatically detects Frostbite's active output color space (`ViewParams` ST.2084 PQ vs SDR) and applies Khronos PBR Neutral highlight tone mapping — plus automatic **VR Display Keep-Awake** so Windows monitor sleep never drops Fullscreen HDR mid-session.
  - **Native OpenXR `XrCompositionLayerQuad` & `XR_KHR_composition_layer_depth`**: Crisp single-pass compositor HUD & F8 menu layers plus hardware depth reprojection (reversed-Z → OpenXR depth) where supported by the runtime.
- **Built-In 1st-Person Heroes, Villains & Reinforcements (`vr_force_1p_heroes = 1`)**:
  - **Eye-Centered Native 1P Camera**: Hooks `SoldierThirdPersonCamera::computeTransform` & `SoldierCameraComponent::fillThirdPersonSimState` to subtract Frostbite's live over-the-shoulder pivot shift and place you inside the eyes of Heroes, Villains, and 3P Reinforcements (Clone Commandos, Aerials, Death Troopers, etc.) with automatic 0.12 m head-clip near-plane and live **Hero 1P Fwd / Up** tuning in the F8 menu.
  - **2-Bone IK Hero Arms & GPU Cloth Fallback**: Reveals the Hero's real shoulder, forearm, hand, and fingers gripping your live 6DOF VR blaster or lightsaber (including native GPU-skinning fallback for cloth-jacket/robe Heroes like Han Solo and Palpatine) while masking Head, Hair, Helmet, and Capes cleanly out of Main Eye Views (full-body shadows preserved).
  - **90 Hz 6DOF Lightsaber & Emitter Tracking**: Continuous 6DOF segment interpolation locks lightsaber hilts (`EmitterMesh`) and glowing blades/crossguards (`EmitterGraph`, including Darth Vader, Luke Skywalker, Kylo Ren's 3-blade crossguard, Darth Maul's double-bladed saber, and Yoda) millimeter-tight to your VR hand at 90+ Hz while automatically releasing during Saber Throw! *(Note: single-arm 6DOF tracking is active in `v1.0.1`; dedicated two-hand IK for dual-wield / 4-arm units such as Palpatine's off-hand lightning, General Grievous, and ARC Troopers is planned for `v1.0.2`.)*
- **Projective Sky, Cloud & Aerial Perspective Fix**: Corrects Frostbite's `BuildSkyQuad`, `PhysicalSky::AerialPersp` compute shader, and `ScreenQuadEyeVec` fullscreen triangle rays for asymmetric VR lenses — zero skybox warp or binocular cloud disparity.
- **6DOF Hand-Aim (`aim_mode = hand` default) & Fire From Gun (`F11` / `Menu + X`)**:
  - **Hand 6DOF (Cyan 3D reticle)**: Aim independently with your VR motion controller while your real 1P blaster + arms track hand position and wrist roll (`ModelRenderCache::draw` + display-time synced poses), speed-adaptive hand smoothing (`PoseSmoother`), live In-VR grip & muzzle offsets, and automatic **per-weapon offset memory** in `swbf2vr.ini`.
  - **Fire From Gun (`fire_from_gun = 1`)**: Shots originate from the 3D weapon muzzle rather than the soldier's eyes (aligned for both 1P troopers and 1P Blaster Heroes), with the 3D stereo reticle ray synced to the live muzzle position for accurate hip-fire, room-scale peeking, and close-quarters combat.
  - **Head-Aim (Gold 3D reticle)**: Look-to-aim mode for relaxed seated or gamepad play.
  - **Two-Handed Grip ("Virtual Stock")**: Hold off-hand Grip in front of the blaster (`10–65 cm`) to stabilize your barrel across both hands with haptic lock feedback and ability-bumper guard.
  - **Head-Oriented Locomotion (`locomotion_mode = head`) & Turn-Speed Cap (`turn_speed_deg = 180`)**: Move where you look even while aiming elsewhere, with predictable smooth-turn speed and **Horizon Lock** on foot (vehicles & starfighters stay completely free).
- **In-VR Quick-Settings Menu (`F8` / `Menu + R3`)**: Floating 3D stereo menu with live FPS/resolution telemetry, **40 live settings** (including **Hero/3P -> 1P**, **Hero 1P Fwd/Up**, live **HUD Scale**, **HUD Opacity** `20%–100%`, **Reticle Scale** `15%–200%`, grip/muzzle offsets, per-weapon overrides, and protected `[ PRESS A ]` actions including **Quit Game**), auto-saving atomically to `swbf2vr.ini` on close.
- **VR Comfort, Safety & Stability**:
  - **Death / Ragdoll Comfort Stabilizer** (eliminates floor-tumble & orbit-camera nausea), **Elastic Wall-Peek Tether** (prevents poking your head through walls), **Snap-Turn (`15°–90°`)** or **Smooth-Turn**, dynamic **Comfort Vignette**, **Left-Handed Mode**, **Seated/Standing Height Offset**, and **Melee Swing / Cooling Flush** gestures.
  - **Frostbite DX11 Direct COM Shader Pinning & Guard**: Eliminates Frostbite's stale-shader-wrapper crashes on level unloads, post-victory transitions, and game exit, with clean lock-free process-exit shutdown and automatic OpenXR session-loss recovery.
  - **Built-In Diagnostics**: Rotating `swbf2vr.log` / `swbf2vr.prev.log`, read-only crash recorder (`swbf2vr_crash.log`), and live named-pipe telemetry (`\\.\pipe\swbf2vr_control`).

---

## Installation (No Installer Needed)

1. Ensure **DirectX 12 is disabled** in *Star Wars Battlefront II* Video Settings (`GstRender.EnableDx12 0`).
2. Copy **`dinput8.dll`** and **`swbf2vr.ini`** directly into your *Star Wars Battlefront II* installation folder next to `starwarsbattlefrontii.exe`, e.g.:
   - Steam: `C:\Program Files (x86)\Steam\steamapps\common\STAR WARS Battlefront II\`
   - EA App: `C:\Program Files\EA Games\STAR WARS Battlefront II\`
   - Epic Games: `C:\Program Files\Epic Games\STARWARSBattlefrontII\`
3. *(Optional)* Copy a headset preset from `presets/` as `swbf2vr.ini` (or run `tools\install_mod.ps1 -Preset vision_pro|quest3|steamvr|default`).
4. Start your OpenXR runtime, launch *Star Wars Battlefront II* into an offline **Instant Action**, **Arcade**, or **Campaign** mission, and press **`F6`** (or **`Menu + B`**) to enter native **Stereo-3D VR**!

> **Pro Tip — Razor-Sharp 2D HUD & Menus in VR:** Because SWBF2017-VR renders the 3D world into independent native per-eye render targets, raising your flat **desktop resolution** in the game's Video Settings to **1440p or 4K** costs virtually **0 FPS** in VR while making the 3D-composited Minimap, HUD icons, and menus dramatically sharper.

### Uninstall
Delete `dinput8.dll` (and optionally `swbf2vr.ini`, `swbf2vr.log`, `swbf2vr_crash.log`) from your game directory — or run `tools\uninstall_mod.ps1 -IncludeConfigAndLog`. Zero game files or registry entries are modified.

---

## Headset Setup Guide

| Headset / Runtime | OpenXR Runtime Setup | Recommended Preset & `vr_scale` |
| --- | --- | --- |
| **Apple Vision Pro + KRVR 2.0 + PSVR2 Sense** | Active KRVR OpenXR runtime | `presets/swbf2vr_apple_vision_pro_krvr.ini` (`vr_scale = 0.90` @ 90 Hz / `0.85` @ 100 Hz) |
| **Meta Quest 3 / 3S + Virtual Desktop** | Set Virtual Desktop Streamer OpenXR Runtime to **VDXR** | `presets/swbf2vr_quest3_virtual_desktop.ini` (`vr_scale = 0.85–1.00`) |
| **Meta Quest 3 / 2 + Meta Link / Air Link** | Set **Meta Quest Link** as active OpenXR runtime | `presets/swbf2vr_quest3_virtual_desktop.ini` (`vr_scale = 0.85–1.00`) |
| **Valve Index / PSVR2 PC Adapter / Pico 4 (SteamVR)** | Set **SteamVR** as active OpenXR runtime (`100%` resolution) | `presets/swbf2vr_steamvr.ini` (`vr_scale = 0.85–1.00`) |
| **Valve Steam Frame** | Active SteamVR / OpenXR runtime (`XR_VALVE_frame_controller_interaction` native Bumper & D-Pad auto-detected) | `presets/swbf2vr_steamvr.ini` (`vr_scale = 0.85–1.00`) |
| **Pimax Crystal / Crystal Super (>4096 px)** | PimaxXR / SteamVR OpenXR (auto-clamps eye RTs proportionally to Frostbite's 4096 px limit) | `presets/swbf2vr_default.ini` (`vr_scale = 0.70–0.85`) |

---

## Controls & Shortcuts

### Keyboard Hotkeys (Active When Game Window Is Focused)
| Key | Action |
| --- | --- |
| `F5` | Toggle 1st-Person / 3rd-Person view |
| `F6` | Cycle VR Mode (**Theater → Stereo-3D (`StereoSBS`) → 6DOF Mono → Theater**) |
| `F7` | Toggle 3D In-Game **VR HUD** on / off |
| `F8` | Open / close **In-VR Quick-Settings Menu** (arrows / Enter / Esc supported) |
| `F9` | Recenter VR view & aim |
| `F11` | Toggle Aim Mode (**Hand-Aim 6DOF Cyan** ↔ **Head-Aim Gold**) |

### VR Motion Controller Shortcuts
| Chord | Action |
| --- | --- |
| `Menu + R3` | Open / close **In-VR Quick-Settings Menu** |
| `L3 + R3` (hold 350 ms) | **Recenter** view & aim |
| `Menu + A` (Cross) | **Recenter** view & aim |
| `Menu + B` (Circle) | Cycle VR Mode (**Theater → Stereo-3D → 6DOF Mono**) |
| `Menu + X` (Square) | Toggle Aim Mode (**Hand 6DOF** ↔ **Head**) |
| `Menu + Y` (Triangle) | Toggle **VR HUD** |
| `Menu + L3` | Toggle **1st-Person / 3rd-Person** |
| `Left Thumbrest (or hold Menu) + Right Stick` | **D-Pad** Up / Down / Left / Right (flick Down toggles **1P / 3P**) |

> Note for **Valve Index**: `Menu` is bound to **Left Trackpad Press** first (with automatic fallback to System) so `Menu + R3` opens the In-VR menu without triggering the SteamVR Dashboard.  
> Note for **Menus**: Left Stick automatically routes to D-Pad navigation in Main Menu, Respawn, Pause, Defeat, and Victory screens and immediately releases for infantry, vehicles, and starfighters.

---

## Troubleshooting

- **DirectX 12 warning or no VR output**: Open SWBF2 *Options → Video* and set **Enable DirectX 12 = OFF**, then restart the game. Check `swbf2vr.log` beside `starwarsbattlefrontii.exe`.
- **No game audio in headset**: Frostbite mutes audio when the game window loses Windows focus. SWBF2017-VR automatically restores focus when entering VR or pressing controller buttons in menus; click the game window once if an overlay stole focus.
- **Image too dark / colors look washed out**: Both Windows SDR and Windows HDR (`ST.2084 PQ`) are supported automatically. If you toggle Windows HDR while the game is already running, restart the game so Frostbite's display mode matches your desktop.
- **Diagnostic logs**: `swbf2vr.log` (current run), `swbf2vr.prev.log` (previous run), and `swbf2vr_crash.log` (only written on fatal exceptions) sit directly next to `starwarsbattlefrontii.exe`.

### Live Pipe Diagnostics (Optional)
While the game is running, query live telemetry or adjust settings via `\\.\pipe\swbf2vr_control`:
```powershell
.\tools\pipe.ps1 status
.\tools\pipe.ps1 fb_status
.\tools\pipe.ps1 sbs_status
.\tools\pipe.ps1 sky_status
.\tools\pipe.ps1 vr_hud_opacity 0.6
.\tools\pipe.ps1 vr_force_1p_heroes on
.\tools\pipe.ps1 hero_1p_offset 0.13 0.02
```

---

## Building from Source

Requires CMake 3.25+, Ninja, and either **LLVM-MinGW x64** (`mingw-x64-release` preset) or **Visual Studio 2022 x64** (`vs2022-x64` preset). OpenXR SDK and MinHook are fetched automatically via CMake `FetchContent`.

```powershell
cmake --preset mingw-x64-release
cmake --build build
ctest --test-dir build --output-on-failure

# Optional: verify live OpenXR runtime + D3D11 pipeline without launching the game
.\build\swbf2vr_smoke_openxr.exe

# Package a release ZIP under dist\
.\tools\package_release.ps1
```

---

## License & Disclaimer

Created by **TalzorMod** and released under the [MIT License](LICENSE).  
*Star Wars Battlefront II* and *Frostbite* are trademarks of Electronic Arts Inc. and Lucasfilm Ltd. This is an unofficial, non-commercial, fan-made open-source project not affiliated with EA, DICE, or Disney/Lucasfilm.
