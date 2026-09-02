# Asset and dependency license inventory

**Status:** Day 1 (P0) inventory · **Commit at inventory time:** `0ed38a2`

This file records provenance for every binary asset shipped in `assets/` and
for every third-party dependency linked into `drone-sim` / `drone-view`.

Project-owned source code is licensed under Apache-2.0 (`LICENSE`). The scope
of that grant is stated in `NOTICE`. Nothing in this file relicenses anything.

## How the entries below were established

Only these evidence sources were used. No upstream origin was guessed.

- `git log --oneline --diff-filter=A -- assets` — when each asset entered the
  repository and under which commit message.
- The glTF/GLB `asset` block (`generator`, `copyright`, `extras`) read directly
  out of each file.
- Embedded XMP/EXIF metadata in `grass.jpg`.
- The Radiance header of `sky.hdr`.
- For dependencies: the `LICENSE` file inside each CPM-fetched source tree at
  the pinned tag, and the SPDX header of the generated `third_party/glad`
  sources.

## 1. Binary assets under `assets/`

Every file below entered the repository in commit `f0078b7`
("assets: import world assets from the retired viewer under LFS"), which states
the files are byte-identical to the retired browser viewer's `public/assets`.
That commit records no upstream source, author, or license for any of them, and
none of the files carries an embedded copyright or license field.

**Consequence: no asset in this repository has established redistribution or
publication rights.** None of them may appear in a manuscript figure as-is.

| File | Bytes | Embedded metadata found | Upstream origin | License | Status |
|---|---:|---|---|---|---|
| `assets/drones/quadcopter.glb` | 10,912,560 | `generator: Khronos glTF Blender I/O v4.1.63`; no copyright field | Not established | Not established | **REPLACE** |
| `assets/environments/default/obstacles/house/variant-0.glb` | 543,488 | `generator: Khronos glTF Blender I/O v3.3.32`; no copyright field | Not established | Not established | **REPLACE** |
| `assets/environments/default/obstacles/house/variant-1.glb` | 8,562,228 | `generator: Khronos glTF Blender I/O v3.6.27`; no copyright field | Not established | Not established | **REPLACE** |
| `assets/environments/default/obstacles/tree/variant-0.glb` | 1,530,312 | `generator: glTF-Transform v4.3.0`; no copyright field | Not established | Not established | **REPLACE** |
| `assets/environments/default/obstacles/tree/variant-1.gltf` | 753,633 | `generator: Khronos glTF Blender I/O v1.8.19`; materials named `AM113_063_Tilia` and `AM113_063_Tilia_Bark`; node named `榕树11` | Not established. The `AM<number>_<number>` material naming is a commercial 3D-model-catalogue convention, so a paid or non-redistributable origin cannot be ruled out. | Not established | **DO-NOT-USE-IN-PAPER** |
| `assets/environments/default/obstacles/tree/variant-2.glb` | 2,878,676 | `generator: glTF-Transform v4.3.0`; no copyright field | Not established | Not established | **REPLACE** |
| `assets/environments/default/sky/sky.hdr` | 18,704,335 | Radiance `FORMAT=32-bit_rle_rgbe`, 4096×2048; no author or license field | Not established | Not established | **REPLACE** |
| `assets/environments/default/terrain/grass.jpg` | 4,654,477 | XMP `xmp:CreatorTool = Substance Designer`, source 8192×8192; no rights or creator field | Not established | Not established | **REPLACE** |
| `assets/environments/default/terrain/heightmap.png` | 1,517,104 | PNG `IHDR` and `sRGB` chunks only; no text chunks | Not established | Not established | **REPLACE** |

### Status vocabulary

- **REPLACE** — the file must be swapped for one with a written, verifiable
  license (a CC0 / CC-BY source with a recorded URL and download date, or an
  asset authored for this project) before it can appear in any published
  figure or in a Zenodo deposit.
- **DO-NOT-USE-IN-PAPER** — additionally, do not render this file into any
  figure, screenshot, or supplementary video pending an origin decision, and
  consider removing it from the release branch.

No asset is recorded as `UNKNOWN`, per the P0 rule: an unverifiable asset gets
an action status, not a placeholder.

### Assets currently visible in retained evidence images

`docs/evidence/r11-high-art-cuda-2000.png`, `r11-low-r7-cuda-2000.png`,
`r10-*.png`, `r9-*.png`, `r8-*.png`, and `r7-*.png` all render the default
environment pack, and therefore contain the assets listed above. **These images
are valid engineering acceptance evidence but are not cleared as manuscript
figures.** Any figure reusing them must be re-rendered after the assets are
replaced, or must be cropped to content that contains no third-party asset.

### Open blocker

Clearing the paper-figure path needs one of:

1. the original download URLs, licenses, and dates for the nine files above; or
2. replacement assets from a source with a written license; or
3. a figure plan that renders only project-authored geometry.

This is the single unresolved P0 item. It does not block Day 2 measurement
work, because scalability, RTF, and telemetry measurements do not depend on
asset provenance.

## 2. Third-party dependencies

Fetched at configure time through CPM at the pinned tags in `CMakeLists.txt`.
Each license below was read from the `LICENSE` file inside the fetched source
tree at that pinned tag — none is inferred from the project's reputation.

| Dependency | Pinned tag | License (verified from source tree) | Copyright line in that file |
|---|---|---|---|
| `machinezone/IXWebSocket` | `v12.0.1` | BSD-3-Clause | Machine Zone, Inc. (2018) |
| `g-truc/glm` | `1.0.1` | Happy Bunny License **or** MIT (dual, licensee's choice) | G-Truc Creation |
| `glfw/glfw` | `3.4` | zlib/libpng | Marcus Geelnard (2002–2006); Camilla Löwy (2006–2019) |
| `ocornut/imgui` | `docking` | MIT | Omar Cornut (2014–2026) |
| `CedricGuillemet/ImGuizmo` | `18cef5e0` | MIT | Cedric Guillemet (2016) |
| `nothings/stb` | `f0569113` | MIT **or** Unlicense (dual, licensee's choice) | Sean Barrett (2017) |
| `kazuho/picojson` | `v1.3.0` | BSD-2-Clause | Cybozu Labs, Inc. (2009–2010); Kazuho Oku (2011–2014) |
| `jkuhlmann/cgltf` | `v1.15` | MIT | Johannes Kuhlmann (2018–2021) |
| `catchorg/Catch2` | `v3.15.0` | BSL-1.0 | tests only; not linked into shipped binaries |

All nine are permissive and compatible with distributing this project's own
code under Apache-2.0, provided the license texts and copyright notices are
carried in the release archive.

### Vendored under `third_party/`

| Path | Origin | License |
|---|---|---|
| `third_party/glad/include/glad/gl.h`, `third_party/glad/src/` | Generated by glad 2.0.8 for `gl:core=4.5` | SPDX header in the file: `(WTFPL OR CC0-1.0) AND Apache-2.0` |
| `third_party/glad/include/KHR/khrplatform.h` | The Khronos Group Inc. (2008–2018) | MIT-style Khronos license, text embedded in the header |
| `third_party/imgui_target/CMakeLists.txt` | Project-authored build glue for the CPM-fetched Dear ImGui sources | Apache-2.0 (this project) |

### Vendored under `paper/proceedings/Definitions/`

| Path | Origin | License |
|---|---|---|
| `paper/proceedings/Definitions/mdpi.cls`, `mdpi*.bst`, `mdpi_apacite.sty`, `journalnames.tex`, `unicode.tex` | MDPI LaTeX article template, supplied by the publisher for author submissions (https://www.mdpi.com/authors/latex) | Publisher-supplied typesetting template, redistributed for use with MDPI submissions. Not project-authored and not covered by this repository's Apache-2.0 grant. |
| `paper/proceedings/Definitions/logo-mdpi.eps`, `logo-updates.eps`, `logo-orcid.pdf` (and their `-eps-converted-to.pdf` renderings) | Same template archive | Publisher and ORCID marks. Present only so the class file typesets; they are not project assets. |

These are a document class and its supporting files, not rendered scene
content, so claim C17 is unaffected by them. They are listed here because the
repository records provenance for every third-party file it ships.

### Reproducibility note on the Dear ImGui pin

`imgui` is pinned to the branch `docking`, not to a commit or tag. A branch is
a moving target, so two configures on different days can fetch different
sources. This is a reproducibility defect for a published artifact, not a
licensing one. Pin it to a commit before the Day 7 release candidate.

### CUDA

The CUDA Toolkit 12.9 is an external build and runtime prerequisite and is not
redistributed by this repository. It is governed by the NVIDIA CUDA Toolkit
EULA installed alongside the toolkit. CPU-only builds have no CUDA dependency.

## 3. What the release archive must carry

- `LICENSE` (Apache-2.0) and `NOTICE`.
- The upstream license text of each dependency in section 2.
- This file.
- Either cleared replacement assets, or an `assets/` tree excluded from the
  deposit with the exclusion stated in the Data Availability Statement.
