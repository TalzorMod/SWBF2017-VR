# Changelog

All notable changes to **SWBF2017-VR** by **TalzorMod** are documented in this file.

## [1.0.0] — Public PCVR Release for *Star Wars Battlefront II (2017)*

### Highlights & Core Architecture
- **Standalone Native DX11 OpenXR Proxy (`dinput8.dll`)**: Exports only `DirectInput8Create`, statically linked with zero external DLL dependencies, and includes an offline single-player safety guard with OneDrive-aware `FOLDERID_Documents` + runtime DirectX 12 detection and clear user warning dialogs.
- **Build-Independent Frostbite 3 Resolution**: Dynamically resolves **28 unique `.text` AOB signatures** (with automatic fallback scanning across packed/renamed PE sections) plus runtime Frostbite `TypeInfo`/`FieldInfo` reflection for all render/post-process/texture/UI settings and enums.
- **True Native Dual-Eye Stereo 3D (`StereoSBS`) & 6DOF Mono (`Mono6DOF`)**: Hooks `WorldRenderModule::setupViews` (`WorldViewDesc` `0x2E10`, `RenderView` `0x4F0`) to render native per-eye D3D11 textures (auto-clamped to 4096 px for Pimax Crystal / Super), zero-copy direct SRV blitting, asymmetric OpenXR projection, and frame-matched camera synchronization.

### Visuals, HDR & OpenXR Pipeline
- **Frostbite VR Image Quality**: Independent **Per-Eye Temporal AA (`sbs_aa_mode = taa`)** with automatic per-view TAA module rebuild, stereo-safe HBAO with per-view temporal filter, **3D world-space PBR Local Reflections** (with SSR disabled), **per-eye Shadow Culling (`shCull=1/1`)**, LOD `1.75`, Mip Bias `-0.60`, 16× AF, and TPDF Interleaved Gradient Noise dithering.
- **SDR & HDR10 (`ST.2084 PQ` / `scRGB`) Color Pipeline + Display Keep-Awake**: Automatic Frostbite `ViewParams` ST.2084 PQ vs SDR color-space detection, Khronos PBR Neutral highlight tone mapping, software Linear→sRGB OETF fallback for non-sRGB UNORM OpenXR swapchains, and `SetThreadExecutionState` **VR Display Keep-Awake** so Windows monitor sleep never drops Fullscreen HDR mid-session.
- **Native OpenXR Layers & Runtime Resilience**: Single-pass `XrCompositionLayerQuad` for HUD and F8 VR menu (skipping redundant static menu uploads), `XR_KHR_composition_layer_depth` (reversed-Z → OpenXR depth), cached backbuffer RTVs + single per-frame D3D11 state guard, clean VRAM release on resize, and automatic OpenXR reconnect recovery on `LOSS_PENDING` / `EXITING` / `INSTANCE_LOSS_PENDING`.
- **Projective Sky, Cloud & Aerial Perspective Fix**: Corrects `BuildSkyQuad`, `PhysicalSky::AerialPersp` compute shader (`8`-arg signature), and `ScreenQuadEyeVec` fullscreen triangle rays for asymmetric VR lenses, plus `CalculateExposure` stereo parity lock.

### Aiming, Weapons, Vehicles & Comfort
- **6DOF Hand-Aim (`aim_mode = hand` default) & Fire From Gun**: Full 1P blaster + arm 6DOF world tracking (`ModelRenderCache::draw` with non-weapon lower-body skip), `Fire From Gun` live shot-origin muzzle patching with 3D muzzle-aligned stereo reticle, per-weapon offset memory (`WeaponOffsetSwitcher`), two-handed virtual stock stabilization, `PoseSmoother`, **Head-Oriented Locomotion**, **Turn-Speed Cap (`180°/s`)**, and **Horizon Lock** on foot.
- **Starfighter Assault & Vehicle Support**: Clean separation of 2D menu states from active cockpit/vehicle gameplay — zero menu dimming in starfighters/AT-STs/tanks/speeders, instant Left-Stick menu release on spawn or vehicle input, fast comfort-stabilizer release on vehicle entry, and periodic VR quality enforcement in all non-Theater modes.
- **In-VR Quick-Settings Menu (`F8` / `Menu + R3`)**: 36 live settings including **HUD Scale** (`40%–200%`), **HUD Opacity** (`20%–100%`), live grip/muzzle offsets, hardware D-Pad navigation, focus-guarded keyboard hotkeys, atomic auto-save to `swbf2vr.ini`, and clean **Quit Game**.
- **VR Comfort & Multi-Headset Controller Support**: **Death/Ragdoll Comfort Stabilizer**, **Elastic Wall-Peek Tether**, **Snap-Turn / Smooth-Turn**, **Comfort Vignette**, **Left-Handed Mode** (with properly separated game-rumble vs physical mod-pulse haptics), **Melee & Cooling Gestures**, and native controller support for Vision Pro (KRVR 2.0 + PSVR2 Sense), Quest 3/3S (VDXR / Meta Link), Valve Index, Valve Steam Frame (`XR_VALVE_frame_controller_interaction`), Pimax Crystal/Super, Pico 4, Reverb G2, Vive Cosmos, and WMR.

### Stability & Crash Prevention
- **Frostbite DX11 Direct COM Shader Pinning & Guard**: Hooks `Dx11::EmitStateBlock`, `Dx11::CompileAndPinStateBlock`, and `Dx11Cmd::*SetShader` to pin direct COM shader pointers and sanitize freed slab wrappers during level unloads, post-victory transitions, and game exit.
- **ClientState Lifecycle & Lock-Free Exit**: Hooks `Client::enterState` for instant level-transition resets and menu focus restoration, plus strictly lock-free `DLL_PROCESS_DETACH` disarm under the Windows OS Loader Lock.
