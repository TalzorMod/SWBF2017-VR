# Star Wars Battlefront II (2017) — Frostbite 3 Reverse Engineering Notes (`re/swbf2017_symbols.md`)

> Project: **SWBF2017-VR** by **TalzorMod**  
> Engine: Frostbite 3 (`ws-release` / `2019-PR5`, DirectX 11 path `GstRender.EnableDx12 0`)  
> Resolution Strategy: **Dynamic AOB Pattern Scanning + Runtime Frostbite `TypeInfo`/`FieldInfo` Reflection** (build-independent across Steam, EA App, and Epic Games installations).

---

## 1. Core Global Singletons & Dynamic Resolution

All global pointers and hook targets are resolved at runtime by unique AOB signatures in `.text` (verified by `tools/analyze_swbf2017.py`):

| Symbol | Resolution Mechanism | Notes |
| --- | --- | --- |
| `TypeInfo::m_first` | RIP-rel32 at `TypeInfo::register + 0x36` | Head of Frostbite linked list (`ti+0x00 = TypeInfoData*`, `ti+0x08 = m_next`) |
| `SettingsManager*` | RIP-rel32 at `SettingsManager::globalRef + 0x00` | Global Frostbite settings registry |
| `SettingsManager::getSettingsObject` | Direct AOB in `.text` | `uintptr_t (SettingsManager* rcx, TypeInfo* rdx)` |
| `GameRenderer*` | RIP-rel32 at `GameRenderer::globalRef + 0x00` | `+0x510 = GameRenderSettings*`, `+0x530 = viewParamsCount`, `+0x538 = viewParams*`, `+0x540 = prevRenderViews*`, `+0x580 = ScreenInfo*` |
| `g_dx11Renderer*` | RIP-rel32 at `Dx11Renderer::globalRef + 0x08` | `+0x08 = arena`, `+0xF48 = tier` (`>= 4` -> color bind `0xA8`, else `0x28`) |

---

## 2. Dynamic Frostbite `TypeInfo` / `FieldInfo` Reflection

Walking `TypeInfo::m_first` resolves every settings `ClassInfo*` (`WorldRenderSettings`, `WorldRenderSettingsBase`, `GameRenderSettings`, `GlobalPostProcessSettings`, `MeshSettings`, `UISettings`, texture/shader settings) and enum (`PostProcessAAMode`, `ScaleResampleMode`, `DynamicAOMethod`) by exact string name at runtime:

- `TypeInfo`:
  - `+0x00`: `TypeInfoData* m_infoData`
  - `+0x08`: `TypeInfo* m_next`
- `TypeInfoData` (ClassInfoData / EnumTypeInfoData):
  - `+0x00`: `const char* name`
  - `+0x08`: `uint16_t flags`
  - `+0x0A`: `uint16_t totalSize`
  - `+0x22`: `uint16_t fieldCount`
  - `+0x28`: `ClassInfo* super` (points to the base `ClassInfo`, NOT directly to `TypeInfoData` — dereference `[super]` for base `TypeInfoData*` to traverse `WorldRenderSettingsBase`!)
  - `+0x30`: `FieldInfoData* fields` (stride `0x18`: `+0x00 = const char* name`, `+0x08 = uint16_t flags`, `+0x0A = uint16_t fieldOffset` or enum value, `+0x10 = TypeInfo* fieldType`)

---

## 3. `RenderView` Layout (`size = 0x4F0`)

Compared to SWBF 2015 (`0x530`), SWBF II 2017 removes the redundant `localTransform` prefix (`-0x40` bytes) and adds a `const char* debugName` second argument to `RenderView::update`:

- **`RenderView::update`**: `void (uintptr_t rv /*rcx*/, const char* debugName /*rdx*/, uint32_t mask /*r8d*/)`
- Field layout:
  - `+0x000`: `float transform[16]` (row-major orthonormal world transform)
  - `+0x040`: `float viewportOffset[2]` (asymmetric projection off-center shift)
  - `+0x048`: `float viewportScale[2]` (`1.0f, 1.0f`)
  - `+0x050`: `float subpixelOffset[2]` (added to `viewportOffset` when `+0xEE != 0`)
  - `+0x0AC`: `uint32_t projectionMode` (`0` = Perspective)
  - `+0x0B0`: `float fovY` (radians)
  - `+0x0C4`: `float defaultFovY`
  - `+0x0C8`: `float nearPlane`
  - `+0x0CC`: `float farPlane`
  - `+0x0D0`: `float aspect`
  - `+0x0EA`: `uint8_t reversedZ` (used by `Frustum` builder in `RenderView::update`)
  - `+0x0EC`: `uint8_t infiniteFarPlane`
  - `+0x0ED`: `uint8_t useCustomProj` (branch between `buildProjection` vs cached `projMatrix`)
  - `+0x0EE`: `uint8_t subpixelOffsetEnable`
  - `+0x0F0`: `uint32_t dirtyFlags` (`0x1` = proj, `0x2` = view, `0x4` = fovScale, `0x8` = frustum)
  - `+0x100`: `Frustum` (`+0x60` inside `Frustum` holds the 8 near/far `float4` corners: `BL, TL, BR, TR` pairs)
  - `+0x330`: `float projectionMatrix[16]`

---

## 4. `WorldRenderModule::setupViews` & `WorldViewDesc` (`size = 0x2E10`)

- **`WorldRenderModule::setupViews`**: `void (uintptr_t wrm, uint32_t view_count, uint32_t frame_idx, uintptr_t view_params_array)`
- **`WorldRenderModule::m_views`** (`eastl::fixed_vector<WorldViewDesc, 8>`, inline capacity `0x17080` bytes):
  - `+0xAA80`: `begin`
  - `+0xAA88`: `end`
  - `+0xAA90`: `cap` (`begin + 8 * 0x2E10`)
- **`WorldViewDescVector::push_back`**: `void (uintptr_t vec, uintptr_t src_wvd)` — constructs a complete `0x2E10`-byte `WorldViewDesc` copy in place at `vec->end` (pre-reserved capacity = 8).
- **`WorldViewDesc` fields (`0x2E10` bytes, verified via `0x140BB4116..0x140BB41CC`, `0x140E9E5C9`, `0x140EADF03`, `0x1415087FC..0x141508D1C`)**:
  - `+0x0008`: `const char* name`
  - `+0x0010`: `uint32_t viewType` (`0` = main world view)
  - `+0x0020`: `uint32_t renderWidth`
  - `+0x0024`: `uint32_t renderHeight`
  - `+0x0028`: `uintptr_t resScaleTable` (from `ViewParams + 0xF10`; when non-null, `WorldRenderer` overrides `renderWidth`/`renderHeight` with desktop screen resolution table — zero for custom per-eye RT!)
  - `+0x0030`: `uintptr_t outputColor` (`Dx11RenderTargetView*` from `ViewParams + 0xEF8`)
  - `+0x0038`: `uintptr_t outputColorTex` (`Dx11Texture*` color texture from `ViewParams + 0xF00`, format `0x12`)
  - `+0x0040`: `uint8_t enableResScale` (`0` for custom RT, `1` for screen)
  - `+0x0048`: `ViewportRect { uint16_t x, y, w, h; }` (from `ViewParams + 0xF18`; `+0x4C = w`, `+0x4E = h`)
  - `+0x0060`: `MainView` (`RenderView`, `0x4F0`)
  - `+0x0550`: `CullView` (`RenderView`, `0x4F0`)
  - `+0x0A40`: `PrevView` (`RenderView`, `0x4F0`)
  - `+0x0F30`: `ShadowCullView` (`RenderView`, `0x4F0`)
  - `+0x1420`: `ForegroundView` (`RenderView`, `0x4F0`)
  - `+0x2D01`: `uint8_t foregroundEnable`
  - `+0x2D10`: `float firstPersonTransform[16]` (`Matrix4`, 64 bytes)
  - `+0x2D50`: `float prevFirstPersonTransform[16]` (`Matrix4`, 64 bytes)
  - `+0x2D90`: `float customFirstPersonFov` (`-1.0f` disables flat-screen 1P weapon FOV override cleanly without needing a separate mesh hook!)

---

## 5. Native Per-Eye D3D11 Render Targets (`Dx11Renderer`)

- `Dx11Texture::create`: `uintptr_t (uintptr_t arena, const void* tex_desc_0xB0)`
  - `Dx11Texture + 0xF8`: `ID3D11Texture2D*`
  - `AddRef`: vtable `+0x10`, `Release`: vtable `+0x18`
- `RenderTargetViewDesc::ctor`: `uintptr_t (void* rtv_desc_0xE0)`
  - `+0x10`: `colorTex[0]` (`Dx11Texture*`)
  - `+0x50`: `depthTex` (`Dx11Texture*`)
- `Dx11RTV::create`: `uintptr_t (uintptr_t dx11_renderer, uintptr_t arena, const void* rtv_desc)`
  - `+0x10`: `uint32_t colorCount`
  - `+0x18`: `ID3D11RenderTargetView* rtv[0]`
  - `+0x70`: `uint32_t width`
  - `+0x74`: `uint32_t height`
- `TextureCreateDesc` (`0xB0` bytes, verified against `Dx11Texture::create` `0x141617108..0x1416172A5`):
  - `+0x00`: `const char* name`, `+0x08`: `uint32_t nameLen`
  - `+0x10`: `uint64_t usage = 1` (`D3D11_USAGE_DEFAULT`), `+0x20`: `TextureType_2d (0)`
  - `+0x24`: `fb_format` (`0x12` = R8G8B8A8_UNORM_SRGB color; `0x7A` = D32_FLOAT_S8X24_UINT / `0x78` = D24_UNORM_S8_UINT depth)
  - `+0x28`: `bind_flags` (`(tier >= 4) ? 0xA8 : 0x28` color; `0x48` depth)
  - `+0x2C`: `width`, `+0x30`: `height`, `+0x34`: `arraySize = 1`
  - `+0x38`: `SampleDesc.Count = 1` (MUST be `1` for both color and depth!)
  - `+0x3C`: `SampleDesc.Quality = 0`, `+0x40`: `MipLevels = 1`
  - `+0x68`: `hasInitialData = 0`, `+0x70`: `D3D11_SUBRESOURCE_DATA* pInitialData = nullptr` (MUST stay zeroed!)

---

## 6. Projective Skybox & Screen-Quad EyeVec Hooks

All 3 Frostbite sky/atmosphere passes share `kFrustumCornersOffset = 0x60`:

1. **`BuildSkyQuad`**: `void (uintptr_t frustum, uintptr_t a2, uintptr_t rv, float* out_verts)`
   - 6 vertices, stride 6 floats (`0x18` bytes), ray at `+3` floats (`+0x0C` bytes), order `BL, BR, TR, TL, BL, TR`.
2. **`PhysicalSky::AerialPersp`**: `void (uintptr_t self, uintptr_t ctx, uintptr_t a3, uintptr_t a4, uintptr_t a5, float a6, uintptr_t a7, uintptr_t frustum)` (8 arguments — `frustum` is the 8th arg at `[rsp+0x40]`)
   - `RenderContext::setComputeShader`: vtable `+0x348`, shader hash `0xF7360720`.
   - Constant buffer corner rays on `self` (float3 each, preserve `.w` at `+0x0C`):
     - `TL = +0x3E8`, `TR = +0x3F8`, `BL = +0x408`, `BR = +0x418`.
3. **`ScreenQuadEyeVec`**: `void (uintptr_t screen_renderer, uintptr_t frustum)`
   - `screen_renderer + 0x30`: `RenderContext*`
   - `RenderContext::drawImmediateQuad`: vtable `+0x1D0`
   - `draw_desc`: `+0x00 = name_ptr` (`"screenRenderQuadPlusEyeVecTex2d"`), `+0x10 = prim_type (3)`, `+0x18 = vcount (3)`, `+0x20 = vdata`.
   - **SWBF2017 Fullscreen Triangle** (3 vertices, stride `0x20`, ray at `+0x10`):
     - Vertex 0: `tl`
     - Vertex 1: `2 * tr - tl`
     - Vertex 2: `2 * bl - tl`

---

## 7. Decoupled 6DOF Aiming (`AimAssist::update`)

- **`AimAssist::update`**: `void (float dt /*xmm0*/, uintptr_t state /*rdx*/, uintptr_t aimer /*r8*/)`
  - `aimer + 0x68`: `float yaw` (wrapped `[0, 2*PI)`)
  - `aimer + 0x6C`: `float pitch` (clamped `[-85°, +85°]`)
  - Post-call detour updates `yaw` & `pitch` immediately before the caller builds the aim transform in the same simulation tick.
  - Naturally pauses during cutscenes, menus, and Starfighter cockpits when `AimAssist::update` is not ticked (`live = false`), leaving pure 6DOF head-tracking active.

---

## 8. Additional Stability & Quality Hooks

- **`ModelRenderCache::draw`**: Intercepts 1P weapon viewmodels (`isFirstPerson != 0` at `mrc-0x14`, `weaponFov >= 0.0002f` at `mrc-0x18`) to suppress flat-screen weapon FOV overrides (`kMrcDirtyCacheFlag = 0x10`) and apply true 6DOF world-space blaster + arm transforms while skipping non-weapon 1P lower-body meshes (`weaponFov == -1.0f`).
- **`CalculateExposure`**: Locks per-eye exposure parity across `Root0`/`Root1` views in StereoSBS.
- **`Dx11::EmitStateBlock` / `Dx11::CompileAndPinStateBlock` / `Dx11Cmd::*SetShader`**: Pins direct `ID3D11*Shader*` COM pointers into Frostbite state transition blocks and sanitizes freed slab wrappers during level transitions and shutdown.
- **`Client::enterState`**: Detects exact Frostbite lifecycle transitions (`LeaveIngame`, `WaitingForUnload`, `StartLoadingLevel`, `Ingame`) for immediate VR state resets and menu focus restoration.
