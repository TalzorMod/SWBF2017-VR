# SWBF2017-VR (`v1.0.1`) — von **TalzorMod**

**Nativer DirectX-11-OpenXR-PCVR-Mod für *Star Wars Battlefront II (2017)***

> [English README](README.md) · Projekt von **[TalzorMod](https://github.com/TalzorMod)**

SWBF2017-VR ist ein eigenständiger `dinput8.dll`-Proxy-Mod für **echtes natives Stereo-3D-VR**, **6DOF-Hand-Aiming mit getrackten 1P-Blastern & Fire From Gun**, **eingebaute 1st-Person-Helden, -Schurken & -Verstärkungen mit 2-Bone-IK-Armen und 90-Hz-6DOF-Lichtschwertern**, **Zweihand-Waffenstabilisierung**, **Pro-Auge-TAA & 3D-PBR-Reflexionen**, **projektiven Himmels-/Wolken-Fix**, **automatische 2D-Kampagnen-Cutscenes im Theater-Quad**, **native OpenXR-Quad-HUD- & Depth-Reprojection-Layer**, **Controller-Haptik** und ein **In-VR-Schnellmenü mit 40 Einstellungen** über **OpenXR** — komplett ohne externes Wrapper-Tool, ohne Injector und ohne zusätzliche Laufzeitbibliotheken.

> **WICHTIG — NUR OFFLINE (SOFORT-ACTION, ARCADE & KAMPAGNE)**
> Dieser Mod ist ausschließlich für **Offline-Einzelspielermodi** (Sofort-Action / Instant Action, Arcade und Einzelspieler-Kampagne) bestimmt. Ein integrierter Offline-Safety-Guard blockiert Online-/Multiplayer-Startparameter. **Entferne `dinput8.dll`, bevor du online spielst.**

> **WICHTIG — DIRECTX 11 ERFORDERLICH**
> SWBF2017-VR benötigt **DirectX 11** (`GstRender.EnableDx12 0`). Stelle sicher, dass **DirectX 12 aktivieren** in den Grafik-Einstellungen des Spiels **AUS** ist. Falls DX12 aktiv ist (in `BootOptions` oder zur Laufzeit), deaktiviert der Mod seine Hooks automatisch und zeigt einen klaren Hinweisdialog an, damit du DirectX 12 sauber abschalten kannst.

---

## Features

- **Build-unabhängige Frostbite-3-Auflösung**: Erkennt **48 eindeutige `.text`-AOB-Signaturen** (mit gecachtem Sektions-Scan & früher MinHook-Trampolin-Reservierung) sowie Frostbite-`TypeInfo`/`FieldInfo`-Reflektion dynamisch zur Laufzeit — ohne starre PE-Timestamp-Sperre (kompatibel mit Steam-, EA-App- und Epic-Builds).
- **Echtes natives Stereo-3D (`StereoSBS`) & 6DOF-Mono (`Mono6DOF`)**: Hooked `WorldRenderModule::setupViews` für native Frostbite-Pro-Auge-D3D11-Rendertargets (inkl. proportionalem Auto-Clamp auf Frostbites 4096-px-Limit für Ultra-High-Res-HMDs wie Pimax Crystal / Super), asymmetrisches OpenXR-FOV, exakte IPD, Zero-Copy-Direct-SRV-Blit und frame-synchrones Kamera-Tracking.
- **Frostbite-Bildqualität, Volumetrics, HDR & native OpenXR-Layer**:
  - Unabhängiges **Pro-Auge-TAA (`sbs_aa_mode = taa`)**, **stereo-sicheres Pro-Auge-HBAO**, **artefaktfreie Außen-Volumetrics** (behebt blockige Froxel-Geister auf Kashyyyk/Felucia/Tatooine ohne HBAO-Verlust), **deaktiviertes Transparent-DoF** für gestochen scharfes Laub, **3D-Welt-PBR-Reflexionen** (ohne SSR-Artefakte), **Pro-Auge-Shadow-Culling**, **LOD `1,75`**, **Textur-Mip-Bias `-0,60`**, **16× AF** und **TPDF-Dithering**.
  - **Automatische 2D-Kampagnen-Cutscenes im Theater-Quad**: Erkennt vorgerenderte 2D-Kampagnen-Videos automatisch und stellt sie 100 % opak direkt vor deiner Blickrichtung dar — mit nahtlosem Rücksprung in echtes `StereoSBS`/`Mono6DOF`, sobald das 3D-Gameplay fortsetzt.
  - **Vollständige SDR- & HDR10-Pipeline (`ST.2084 PQ` / `scRGB`)**: Erkennt Frostbites aktiven Ausgabefarbraum automatisch und nutzt Khronos-PBR-Neutral-Tonemapping — inklusive **VR Display Keep-Awake**, damit der Windows-Monitor-Standby im VR-Betrieb niemals HDR abbricht.
  - **Native OpenXR `XrCompositionLayerQuad` & `XR_KHR_composition_layer_depth`**: Gestochen scharfes Single-Pass-HUD/Menü und Tiefen-Reprojection (Reversed-Z → OpenXR-Depth).
- **Eingebaute 1st-Person-Helden, -Schurken & -Verstärkungen (`vr_force_1p_heroes = 1`)**:
  - **Augenzentrierte native 1P-Kamera**: Hooked `SoldierThirdPersonCamera::computeTransform` & `SoldierCameraComponent::fillThirdPersonSimState`, entfernt den Schulterversatz dynamisch und setzt dich direkt in die Augen von Helden, Schurken und 3P-Verstärkungen (Klon-Kommandos, Lufttruppen, Todestruppen usw.) — mit automatischer `0,12 m` Head-Clip-Near-Plane und Live-Tuning (**Hero 1P Fwd / Up**) im F8-Menü.
  - **2-Bone-IK-Heldenarme & GPU-Cloth-Fallback**: Zeigt echten Oberarm, Unterarm, Hand und Finger des Helden fest an deinem 6DOF-VR-Blaster oder Lichtschwert (inkl. nativem GPU-Skinning-Fallback für Stoffjacken/-roben wie Han Solo und Imperator Palpatine), während Kopf, Haare, Helm und Umhang sauber aus beiden VR-Augen ausgeblendet bleiben (Schatten bleiben erhalten).
  - **90-Hz-6DOF-Lichtschwert- & Emitter-Tracking**: Kontinuierliche 6DOF-Segment-Interpolation koppelt Lichtschwertgriffe (`EmitterMesh`) und Klingen/Crossguards (`EmitterGraph`, inkl. Darth Vader, Luke Skywalker, Kylo Rens 3-Klingen-Crossguard, Darth Mauls Doppelklinge und Yoda) millimetergenau mit 90+ Hz an die VR-Hand — mit automatischer Freigabe beim Lichtschwertwurf! *(Hinweis: In `v1.0.1` ist Ein-Arm-6DOF aktiv; echte Zwei-Hand-IK für Dual-Wield-/4-Arm-Einheiten wie Palpatines linke Machtblitze, General Grievous und ARC-Truppler ist für `v1.0.2` geplant.)*
- **Projektiver Himmels-, Wolken- & Nebel-Fix**: Korrigiert Frostbites `BuildSkyQuad`, den `PhysicalSky::AerialPersp`-Compute-Shader und das `ScreenQuadEyeVec`-Fullscreen-Dreieck für asymmetrische VR-Linsen ohne Verzerrung oder Wolken-Disparität.
- **6DOF-Hand-Aiming (`aim_mode = hand` Standard) & Fire From Gun (`F11` / `Menu + X`)**:
  - **Hand 6DOF (Cyan-Fadenkreuz)**: Unabhängiges Zielen mit dem VR-Controller inkl. echtem 3D-Blaster-&-Arm-Tracking (`ModelRenderCache::draw`), geschwindigkeitsadaptivem Hand-Smoothing (`PoseSmoother`), live einstellbaren Griff-/Mündungs-Offsets und automatischer **Pro-Waffe-Speicherung** in `swbf2vr.ini`.
  - **Fire From Gun (`fire_from_gun = 1`)**: Schüsse starten direkt an der 3D-Waffenmündung statt aus dem Auge (abgestimmt für 1P-Truppler und 1P-Blaster-Helden) — inklusive exakt auf die Mündung ausgerichtetem 3D-Stereo-Fadenkreuz.
  - **Head-Aim (Gold-Fadenkreuz)**: Zielen per Kopfbewegung für entspanntes Spielen im Sitzen oder mit Gamepad.
  - **Zweihand-Griff („Virtual Stock“)**: Stützhand-Grip vor dem Blaster (`10–65 cm`) stabilisiert die Waffenachse mit Haptik-Feedback.
  - **Head-Oriented Locomotion (`locomotion_mode = head`) & Turn-Speed-Cap (`180°/s`)**: Bewege dich immer in Blickrichtung auch beim Zielen zur Seite, mit gleichmäßiger Drehgeschwindigkeit und **Horizon Lock** zu Fuß (Raumjäger & Fahrzeuge bleiben komplett frei).
- **In-VR-Schnellmenü (`F8` / `Menu + R3`)**: Schwebendes 3D-Menü mit Live-FPS/Auflösung, **40 Live-Einstellungen** (inkl. **Hero/3P -> 1P**, **Hero 1P Fwd/Up**, **HUD Scale**, **HUD Opacity** `20 %–100 %`, **Reticle Scale** `15 %–200 %`, Griff-/Mündungs-Offsets, Pro-Waffe-Profilen und sicherem **Quit Game**) sowie automatischem Speichern in **`swbf2vr.ini`** beim Schließen.
- **VR-Komfort, Stabilität & Multi-Headset**:
  - **Death-/Ragdoll-Komfort-Stabilisator** (kein Schwindel beim Hinfallen oder bei der Orbit-Kamera), **Wall-Peek-Tether** (kein Durch-Wände-Schauen), **Snap-Turn** (`15°–90°`) oder **Smooth-Turn**, **Komfort-Vignette**, **Linkshänder-Modus**, **Höhenoffset** (`-0,60 m` bis `+0,60 m`), **Nahkampf- & Kühl-Geste** sowie OpenXR-Haptik.
  - **DX11 Direct-COM Shader Pinning & Guard**: Verhindert Frostbites Stale-Shader-Abstürze bei Levelwechseln, Siegbildschirmen und beim Beenden — inklusive lock-freiem Process-Exit und automatischer OpenXR-Reconnect-Erholung.

---

## Installation

1. **DirectX 12** in den Video-Einstellungen von *Star Wars Battlefront II* deaktivieren (`GstRender.EnableDx12 0`).
2. **`dinput8.dll`** und **`swbf2vr.ini`** in den Spielordner neben `starwarsbattlefrontii.exe` kopieren (oder `tools\install_mod.ps1 -Preset vision_pro|quest3|steamvr|default` nutzen).
3. OpenXR-Runtime starten, *Star Wars Battlefront II* offline starten (Sofort-Action, Arcade oder Kampagne) und **`F6`** (oder **`Menu + B`**) drücken, um in echtes **Stereo-3D-VR** zu wechseln!

> **Pro-Tipp — Gestochen scharfes 2D-HUD & Menüs in VR:** Da SWBF2017-VR die 3D-Welt in eigene native Pro-Auge-Rendertargets zeichnet, kostet das Hochstellen der **Desktop-Auflösung** im Spiel auf **1440p oder 4K** in VR praktisch **0 FPS**, macht aber Minimap, HUD-Symbole und Menüs im Headset drastisch schärfer.

### Deinstallation
Einfach `dinput8.dll` (und optional `swbf2vr.ini`, `swbf2vr.log`, `swbf2vr_crash.log`) aus dem Spielordner löschen — oder `tools\uninstall_mod.ps1 -IncludeConfigAndLog` ausführen.

---

## Headset-Setup

| Headset / Runtime | OpenXR-Runtime | Empfohlenes Preset & `vr_scale` |
| --- | --- | --- |
| **Apple Vision Pro + KRVR 2.0 + PSVR2 Sense** | Aktive KRVR-OpenXR-Runtime | `presets/swbf2vr_apple_vision_pro_krvr.ini` (`vr_scale = 0.90` @ 90 Hz / `0.85` @ 100 Hz) |
| **Meta Quest 3 / 3S + Virtual Desktop** | OpenXR-Runtime in Virtual Desktop auf **VDXR** | `presets/swbf2vr_quest3_virtual_desktop.ini` (`vr_scale = 0.85–1.00`) |
| **Meta Quest 3 / 2 + Meta Link / Air Link** | **Meta Quest Link** als aktive OpenXR-Runtime | `presets/swbf2vr_quest3_virtual_desktop.ini` (`vr_scale = 0.85–1.00`) |
| **Valve Index / PSVR2 PC-Adapter / Pico 4 (SteamVR)** | **SteamVR** als aktive OpenXR-Runtime (`100 %`) | `presets/swbf2vr_steamvr.ini` (`vr_scale = 0.85–1.00`) |
| **Valve Steam Frame** | SteamVR / OpenXR (`XR_VALVE_frame_controller_interaction` native Bumper & D-Pad automatisch aktiv) | `presets/swbf2vr_steamvr.ini` (`vr_scale = 0.85–1.00`) |
| **Pimax Crystal / Crystal Super (>4096 px)** | PimaxXR / SteamVR OpenXR (automatischer proportionaler 4096-px-Clamp) | `presets/swbf2vr_default.ini` (`vr_scale = 0.70–0.85`) |

---

## Steuerung & Hotkeys

| Taste / Controller | Funktion |
| --- | --- |
| `F5` / `Menu + L3` | 1P / 3P-Perspektive umschalten |
| `F6` / `Menu + B` | VR-Modus wechseln (**Theater → Stereo-3D → 6DOF-Mono → Theater**) |
| `F7` / `Menu + Y` | 3D-**VR-HUD** ein-/ausblenden |
| `F8` / `Menu + R3` | **In-VR-Schnellmenü** öffnen / schließen |
| `F9` / `Menu + A` / `L3 + R3` | VR-Ansicht & Aiming neu zentrieren (**Recenter**) |
| `F11` / `Menu + X` | Zielmodus umschalten (**Hand-Aim 6DOF Cyan** ↔ **Head-Aim Gold**) |
| `Linker Thumbrest (oder Menu halten) + Rechter Stick` | **D-Pad** Hoch/Runter/Links/Rechts (Runter schaltet **1P / 3P**) |

> Hinweis für **Valve Index**: `Menu` liegt primär auf **Linkem Trackpad-Druck**, damit `Menu + R3` nicht das SteamVR-Dashboard öffnet.  
> Hinweis für **Menüs**: Der linke Stick schaltet in Hauptmenü, Respawn, Pause, Niederlage und Siegbildschirm automatisch auf D-Pad-Navigation um und gibt im Kampf, in Fahrzeugen und im Raumjäger sofort wieder frei.

---

## Fehlerbehebung (Troubleshooting)

- **DirectX-12-Warnung / kein VR-Bild**: In SWBF2 unter *Optionen → Grafik* **DirectX 12 aktivieren = AUS** stellen und das Spiel neu starten. Prüfe ggf. `swbf2vr.log` neben `starwarsbattlefrontii.exe`.
- **Kein Spielton im Headset**: Frostbite schaltet den Ton stumm, sobald das Spielfenster den Windows-Fokus verliert. SWBF2017-VR holt den Fokus automatisch zurück; falls ein Overlay den Fokus klaut, einmal ins Spielfenster klicken.
- **Bild zu dunkel / Farben flau**: Sowohl Windows-SDR als auch Windows-HDR (`ST.2084 PQ`) werden automatisch unterstützt. Falls Windows-HDR bei laufendem Spiel umgeschaltet wird, das Spiel einmal neu starten.
- **Log-Dateien**: `swbf2vr.log` (aktueller Lauf), `swbf2vr.prev.log` (vorheriger Lauf) und `swbf2vr_crash.log` (nur bei schweren Abstürzen) liegen direkt neben `starwarsbattlefrontii.exe`.

### Live-Diagnose per Named Pipe (`\\.\pipe\swbf2vr_control`)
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

## Selbst kompilieren (Build from Source)

```powershell
cmake --preset mingw-x64-release
cmake --build build
ctest --test-dir build --output-on-failure
.\build\swbf2vr_smoke_openxr.exe
.\tools\package_release.ps1
```

## Lizenz & Hinweis

Entwickelt von **TalzorMod**, veröffentlicht unter der [MIT-Lizenz](LICENSE).  
*Star Wars Battlefront II* und *Frostbite* sind Marken von Electronic Arts Inc. und Lucasfilm Ltd. Dies ist ein inoffizielles, nicht-kommerzielles Open-Source-Community-Projekt.
