#!/usr/bin/env python3
"""
SWBF2017-VR Static Analysis & AOB Signature Verification Tool (TalzorMod)
Verifies that every build-independent AOB signature matches uniquely (count == 1)
against a Star Wars Battlefront II (2017) executable.
"""
import argparse
import struct
import sys


AOB_SIGNATURES = [
    # (name, section, pattern, rip_info: None or (instr_off, disp_off, instr_len))
    ("TypeInfo::register", ".text",
     "48 89 11 B8 FF FF 00 00 48 C7 41 08 00 00 00 00 0F 10 05 ?? ?? ?? ?? 0F 11 41 10 0F 10 0D ?? ?? ?? ?? 66 44 89 49 30",
     (0x36, 3, 7)),  # +0x36: 48 8B 05 xx xx xx xx -> TypeInfo::m_first
    ("SettingsManager::getObject", ".text",
     "40 57 48 83 EC 30 48 C7 44 24 20 FE FF FF FF 48 89 5C 24 40 48 89 74 24 48 48 8B FA 48 8B F1 48 8D 59 40",
     None),
    ("SettingsManager::globalRef", ".text",
     "48 8B 05 ?? ?? ?? ?? 48 85 C0 75 0C E8 ?? ?? ?? ?? 48 89 05 ?? ?? ?? ?? 4C 8D 0D ?? ?? ?? ?? 48 89 6C 24 20",
     (0, 3, 7)),  # +0x00: 48 8B 05 xx xx xx xx -> SettingsManager*
    ("WorldRenderModule::setupViews", ".text",
     "40 55 56 57 41 54 41 55 41 56 41 57 48 8D AC 24 20 10 FF FF B8 E0 F0 00 00 E8 ?? ?? ?? ?? 48 2B E0",
     None),
    ("WorldViewDescVector::push_back", ".text",
     "48 89 5C 24 08 48 89 6C 24 10 48 89 74 24 18 48 89 7C 24 20 41 56 48 83 EC 20 48 8B 71 08 4C 8B F2 48 8D 86 10 2E 00 00",
     None),
    ("RenderView::update", ".text",
     "4C 8B DC 53 56 48 81 EC B8 00 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 84 24 80 00 00 00 41 8B C0 49 89 6B 18 23 81 F0 00 00 00",
     None),
    ("GameRenderer::globalRef", ".text",
     "48 8B 1D ?? ?? ?? ?? 49 8D 53 B8 33 C0 C6 44 24 40 00 C7 44 24 70 80 00 00 00 45 33 C9 C7 44 24 74 FF 00 00 00",
     (0, 3, 7)),  # +0x00: 48 8B 1D xx xx xx xx -> GameRenderer* (s_instance)
    ("Dx11Texture::create", ".text",
     "40 55 56 57 41 54 41 55 41 56 41 57 48 8B EC 48 83 EC 70 48 C7 45 C0 FE FF FF FF 48 89 9C 24 C0 00 00 00 48 8B 05",
     None),
    ("Dx11RTV::create", ".text",
     "48 89 5C 24 08 48 89 74 24 10 57 48 83 EC 20 B9 A8 00 00 00 49 8B F0 48 8B FA E8 ?? ?? ?? ?? 48 89 44 24 48",
     None),
    ("RenderTargetViewDesc::ctor", ".text",
     "33 C0 48 89 01 89 41 08 48 89 41 10 48 89 41 58 48 89 41 18 48 89 41 20 48 89 41 60 48 89 41 28 48 89 41 30",
     None),
    ("Dx11Renderer::globalRef", ".text",
     "41 FF 52 48 85 C0 79 3C 48 8B 0D ?? ?? ?? ?? 48 85 C9 74 13 45 33 C9 4C 8D 05 ?? ?? ?? ?? 8B D0 E8",
     (8, 3, 7)),  # +0x08: 48 8B 0D xx xx xx xx -> g_dx11Renderer*
    ("BuildSkyQuad", ".text",
     "48 89 5C 24 08 48 89 74 24 10 48 89 7C 24 20 55 48 8B EC 48 83 EC 70 41 80 B8 EC 00 00 00 00 49 8B D9",
     None),
    ("PhysicalSky::AerialPersp", ".text",
     "48 8B C4 55 41 54 41 55 41 56 41 57 48 8D 68 B8 48 81 EC 20 01 00 00 48 C7 44 24 30 FE FF FF FF 48 89 58 08 48 89 70 10",
     None),
    ("ScreenQuadEyeVec", ".text",
     "48 8B C4 55 48 8D 68 E8 48 81 EC 10 01 00 00 0F 29 70 E8 0F 29 78 D8 44 0F 29 40 C8 44 0F 29 48 B8 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 C0 F3 0F 10 59 20",
     None),
    ("RenderContext::drawImmediateQuad", ".text",
     "48 89 5C 24 18 55 56 57 48 83 EC 50 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 44 24 40 48 8B F9 48 8B F2 48 8B CA E8 ?? ?? ?? ?? 48 8B 5E 08 48 8B CF",
     None),
    ("RenderContext::setComputeShader", ".text",
     "40 53 48 83 EC 20 89 91 F8 83 0A 00 48 8B D9 44 89 81 0C 84 0A 00 48 8B 0D ?? ?? ?? ?? 48 8B 01 FF 50 28 48 89 83 D0 83 0A 00",
     None),
    ("AimAssist::update", ".text",
     "48 8B C4 55 53 57 48 8D 68 A1 48 81 EC B0 00 00 00 0F 29 70 D8 49 8B D8 0F 29 78 C8 48 8B FA 44 0F 29 40 B8 44 0F 28 C0",
     None),
    ("CalculateExposure", ".text",
     "48 8B C4 4C 89 40 18 55 53 41 55 41 56 48 8D 68 A8 48 81 EC 38 01 00 00 4C 8B 72 30 0F 29 70 B8",
     None),
    ("ModelRenderCache::draw", ".text",
     "48 8B C4 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 88 FB FF FF 48 81 EC 40 05 00 00 48 C7 85 B8 01 00 00 FE FF FF FF 48 89 58 18",
     None),
    ("ModelRenderCache::applyViewFilterToMeshModel", ".text",
     "48 89 5C 24 18 55 56 41 56 48 83 EC 20 4C 8B 09 48 8B EA 48 8B 9A 10 01 00 00 4C 8B F1 45 0F B6 01 41 F6 C0 04",
     None),
    ("ModelRenderCache::uploadSkinningBones", ".text",
     "48 8B C4 55 41 54 41 56 41 57 48 81 EC 38 01 00 00 4C 8B 7A 08 48 89 58 D8 48 89 70 D0 49 8B F1 48 89 78 C8 49 8B F8 45 8B A7 B8 01 00 00",
     None),
    ("Cloth::getRenderStream", ".text",
     "48 8B C4 57 48 83 EC 70 48 C7 40 A8 FE FF FF FF 48 89 58 10 48 89 68 18 48 89 70 20 49 8B E8 48 8B F2 48 8B F9 48 8D 1D ?? ?? ?? ?? 48 89 58 08 48 8B CB E8 ?? ?? ?? ?? 90 80 BF 90 02 00 00 00",
     None),
    ("ClothWrappingGPU::submitCS", ".text",
     "48 89 5C 24 10 48 89 74 24 18 55 57 41 54 41 55 41 57 48 8D 6C 24 B0 48 81 EC 50 01 00 00 48 8B 81 70 03 00 00 45 33 ED",
     None),
    ("GameRenderer::merge", ".text",
     "48 8B C4 55 53 56 57 41 54 41 55 41 56 41 57 48 8D A8 88 FD FF FF 48 81 EC 38 03 00 00 48 C7 85 30 01 00 00 FE FF FF FF",
     None),
    ("Dx11Cmd::PSSetShader", ".text",
     "48 8B 02 4C 8B D2 48 8B 51 10 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF 60 48",
     None),
    ("Dx11Cmd::VSSetShader", ".text",
     "48 8B 02 4C 8B D2 48 8B 51 20 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF 60 58",
     None),
    ("Dx11Cmd::HSSetShader", ".text",
     "48 8B 02 4C 8B D2 48 8B 51 10 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF A0 E0 01 00 00",
     None),
    ("Dx11Cmd::DSSetShader", ".text",
     "48 8B 02 4C 8B D2 48 8B 51 10 45 33 C9 45 33 C0 49 8B CA 48 8B 12 48 FF A0 00 02 00 00",
     None),
    ("Dx11::EmitStateBlock", ".text",
     "40 55 53 56 57 41 56 48 8D 6C 24 C9 48 81 EC A0 00 00 00 48 C7 45 F7 FE FF FF FF 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 2F 49 8B F0",
     None),
    ("Dx11::CompileAndPinStateBlock", ".text",
     "41 54 41 56 41 57 48 83 EC 30 41 BC FF FF 00 00 4D 8B F0 4C 8B FA 66 44 39 21 0F 84 40 01 00 00 48 89 5C 24 58 48 89 6C 24 60",
     None),
    ("Dx11::Pass1AllocFn", ".text",
     "4C 8B D9 4D 85 C9 74 03 49 89 11 4D 8D 50 FF 4C 03 51 10 49 8D 40 FF 48 F7 D0 4C 23 D0 48 8B 41 18",
     None),
    ("Dx11::Pass2AllocFn", ".text",
     "4D 85 C9 74 03 49 89 11 48 8B 01 48 FF C8 49 03 C0 49 FF C8 49 F7 D0 49 23 C0 48 03 D0 48 89 11 C3",
     None),
    ("Client::enterState", ".text",
     "40 55 53 56 57 41 56 48 8D 6C 24 F0 48 81 EC 10 01 00 00 48 C7 44 24 28 FE FF FF FF 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 00 41 8B D8 4C 63 F2 48 8B F1",
     None),
    ("SoldierThirdPersonCamera::computeTransform", ".text",
     "48 8B C4 F3 0F 11 48 10 55 53 56 57 41 54 41 56 41 57 48 8D 6C 24 90 48 81 EC 70 01 00 00 F3 41 0F 10 90 68 01 00 00",
     None),
    ("SoldierCameraComponent::fillThirdPersonSimState", ".text",
     "48 8B C4 57 48 81 EC B0 00 00 00 48 C7 44 24 20 FE FF FF FF 48 89 58 18 48 89 70 20 0F 29 70 E8 0F 29 78 D8 44 0F 29 40 C8 48 8B FA 48 8B F1 48 8B 89 20 02 00 00",
     None),
    ("MeshModelManager::globalRef", ".text",
     "66 83 4C 24 64 40 89 5C 24 5C 48 8B 0D ?? ?? ?? ?? 48 8B 01 4C 8D 44 24 30 8B 17 FF 90 F0 00 00 00",
     (10, 3, 7)),
    ("SkeletonManager::globalRef", ".text",
     "8B 43 24 85 C0 74 34 48 8B 0D ?? ?? ?? ?? 83 C0 FE 8B D0 48 83 E9 80 E8 ?? ?? ?? ?? 4C 8B C7 48 8B CB 8B 50 64",
     (7, 3, 7)),
    ("SpatialCullTree::updateSphere", ".text",
     "0F B7 93 90 02 00 00 0F 58 C6 48 8B 0D ?? ?? ?? ?? 4C 8D 44 24 30 0F 29 44 24 30 E8 ?? ?? ?? ?? 48 8D 8B E0 02 00 00",
     (27, 1, 5)),
    ("ClientSoldierWeapon::updateSocketTransforms", ".text",
     "48 89 5C 24 10 48 89 6C 24 18 57 48 83 EC 70 48 8B B9 40 01 00 00 48 8B DA 48 8B A9 48 01 00 00 48 3B FD 0F 84 ?? ?? ?? ??",
     None),
    ("SocketAttachment::updateChildren", ".text",
     "48 8B C4 55 57 41 56 48 8D A8 58 FF FF FF 48 81 EC 90 01 00 00 48 8B 3A 4C 8B 72 08 49 3B FE 0F 84 ?? ?? ?? ??",
     None),
    ("AntAnimatableInstance::getBoneTransform", ".text",
     "40 53 48 83 EC 70 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 44 24 60 80 79 48 00 49 8B D8 75 3B F3 0F 10 0D ?? ?? ?? ?? 66 0F",
     None),
    ("GameAnimatable::updateBoneOutputs", ".text",
     "4C 8B DC 57 48 81 EC A0 00 00 00 80 B9 C8 00 00 00 00 48 8B F9 0F 84 ?? ?? ?? ?? 8B 81 BC 00 00 00 39 81 C0 00 00 00",
     None),
    ("GameAnimatable::updateBoundEntity", ".text",
     "48 89 5C 24 10 48 89 74 24 18 55 57 41 54 41 56 41 57 48 8D 6C 24 C9 48 81 EC C0 00 00 00 4C 8B 49 08 33 DB 4D 8B E0 48 8B F2 4C 8B F1",
     None),
    ("MultiTransform::getBoneTransform", ".text",
     "40 53 56 57 48 81 EC 00 01 00 00 8B F2 49 8B D8 48 8B 91 E0 00 00 00 48 8B F9 48 85 D2 75 0D 32 C0 48 81 C4 00 01 00 00 5F 5E 5B C3",
     None),
    ("SubsetTransform::update", ".text",
     "40 55 53 48 8D AC 24 98 FC FF FF 48 81 EC 68 04 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 B0 02 00 00 48 8B D9 48 8B 49 18 48 85 C9 75 27",
     None),
    ("TransformQueryEntity::update", ".text",
     "40 53 48 83 EC 70 48 8B DA 48 8B 92 88 00 00 00 4C 8B 4A 38 4D 85 C9 0F 84",
     None),
    ("EmitterManager::globalRef", ".text",
     "48 8B 05 ?? ?? ?? ?? 48 8B B8 E8 09 00 00 48 2B B8 E0 09 00 00 48 C1 FF 03",
     (0, 3, 7)),
    ("EmitterMesh::build", ".text",
     "48 8B C4 55 56 57 41 54 41 55 41 56 41 57 48 8D A8 D8 F6 FF FF 48 81 EC 00 0A 00 00 48 C7 85 68 03 00 00 FE FF FF FF 48 89 58 18 0F",
     None),
    ("EmitterGraph::packGpuData", ".text",
     "48 89 5C 24 18 55 56 57 48 8D 6C 24 F0 48 81 EC 10 01 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 45 00 41 B9 40 00 00 00 C7 44 24 20",
     None),
]


def parse_pe_sections(data: bytes):
    pe_off = struct.unpack_from("<I", data, 0x3C)[0]
    num_sec = struct.unpack_from("<H", data, pe_off + 6)[0]
    timestamp = struct.unpack_from("<I", data, pe_off + 8)[0]
    opt_sz = struct.unpack_from("<H", data, pe_off + 20)[0]
    image_base = struct.unpack_from("<Q", data, pe_off + 24 + 24)[0]
    sec_off = pe_off + 24 + opt_sz
    sections = {}
    for i in range(num_sec):
        o = sec_off + i * 40
        name = data[o:o + 8].rstrip(b"\x00").decode("ascii", "ignore")
        vsize, vaddr, rsize, rptr = struct.unpack_from("<IIII", data, o + 8)
        sections[name] = (vaddr, vsize, rptr, rsize)
    return image_base, timestamp, sections


def scan_pattern(buf: bytes, pat_str: str):
    toks = pat_str.split()
    vals = []
    masks = []
    for t in toks:
        if t in ("?", "??"):
            vals.append(0)
            masks.append(False)
        else:
            vals.append(int(t, 16))
            masks.append(True)
    anchor_i = next(i for i, m in enumerate(masks) if m)
    anchor_b = bytes([vals[anchor_i]])
    hits = []
    pos = 0
    lim = len(buf) - len(vals)
    while pos <= lim:
        idx = buf.find(anchor_b, pos + anchor_i)
        if idx < 0:
            break
        cand = idx - anchor_i
        if cand > lim:
            break
        if all((not masks[j]) or buf[cand + j] == vals[j] for j in range(len(vals))):
            hits.append(cand)
            if len(hits) >= 4:
                break
        pos = cand + 1
    return hits


def main():
    parser = argparse.ArgumentParser(description="Verify SWBF2017-VR AOB signatures")
    parser.add_argument("exe", help="Path to starwarsbattlefrontii.exe")
    args = parser.parse_args()

    with open(args.exe, "rb") as f:
        data = f.read()

    image_base, timestamp, sections = parse_pe_sections(data)
    print(f"ImageBase=0x{image_base:X} Timestamp=0x{timestamp:08X} Sections={list(sections.keys())}")

    failures = 0
    for name, sec_name, pat, rip_info in AOB_SIGNATURES:
        vaddr, vsize, rptr, rsize = sections[sec_name]
        buf = data[rptr:rptr + min(vsize, rsize)]
        hits = scan_pattern(buf, pat)
        if len(hits) != 1:
            print(f"[FAIL] {name:32s}: matches={len(hits)} ({[hex(image_base + vaddr + h) for h in hits]})")
            failures += 1
            continue
        va = image_base + vaddr + hits[0]
        extra = ""
        if rip_info is not None:
            ioff, doff, ilen = rip_info
            disp = struct.unpack_from("<i", buf, hits[0] + ioff + doff)[0]
            target = va + ioff + ilen + disp
            extra = f" -> RIP target 0x{target:X}"
        print(f"[ OK ] {name:32s}: 0x{va:X}{extra}")

    # Also verify ScreenQuadEyeVec string pointer in .rdata
    rvaddr, rvsize, rrptr, rrsize = sections[".rdata"]
    rbuf = data[rrptr:rrptr + min(rvsize, rrsize)]
    sq_idx = rbuf.find(b"screenRenderQuadPlusEyeVecTex2d\x00")
    if sq_idx >= 0:
        print(f"[ OK ] {'ScreenQuadEyeVecName':32s}: 0x{image_base + rvaddr + sq_idx:X}")
    else:
        print("[FAIL] ScreenQuadEyeVecName not found in .rdata")
        failures += 1

    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
