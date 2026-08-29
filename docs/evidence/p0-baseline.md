# P0 clean baseline

This records the state of the repository **before** any Day 1 publication-hygiene
edit, so that every later Day 1 result can be compared against a known-good
starting point.

- **Date:** 2026-08-21
- **Commit:** `0ed38a22dbe99ea4a9de2e05d9295c02b72f046f` (`0ed38a2`, "readme updated")
- **Branch:** `main`, up to date with `origin/main`

## Working tree at baseline

`git status --short` reported exactly two entries, both pre-existing user work
that Day 1 must preserve and must not fold into unrelated changes:

```
 M docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md
?? docs/superpowers/plans/2026-08-21-phase0-publication-hygiene.md
```

No other file was modified, staged, or untracked. Nothing was stashed, reset,
reverted, or discarded at any point during Day 1.

## Ownership inputs

| Question | Command | Result |
|---|---|---|
| Commit authors | `git log --format="%an <%ae>" \| Sort-Object -Unique` | A single author: `Duygu Can Gündoğan <canoyunda234@gmail.com>` |
| Repository URL | `git remote -v` | `origin  https://github.com/dcangundogan/droneproject.git` |
| History span | `git log --reverse --format=%ad --date=short` | 2026-08-01 to 2026-08-21 |

The four values required before writing `LICENSE` and `CITATION.cff` were
confirmed by the user on 2026-08-21 and are recorded in
`docs/evidence/p0-publication-hygiene.md`.

## Hardware and toolchain manifest

Everything measured on Day 1, and every earlier R3–R11 evidence file reused by
the manuscript, comes from this one machine. Hardware generalizability is
therefore a stated limitation.

| Item | Value |
|---|---|
| OS | Microsoft Windows 11 Pro, build 10.0.26200.0 |
| CPU | AMD Ryzen 7 7840HS with Radeon 780M Graphics |
| System memory | 31.3 GiB |
| Discrete GPU | NVIDIA GeForce RTX 4070 Laptop GPU, 8188 MiB |
| NVIDIA driver | 610.74 |
| Integrated GPU | AMD Radeon(TM) Graphics |
| CUDA compiler (`windows-cuda` preset) | `nvcc` release 12.9, V12.9.86, at `C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.9/bin/nvcc.exe` |
| CUDA architectures | `86;89` |
| `dev` preset compiler | `C:/Strawberry/c/bin/c++.exe` (MinGW GCC), `CMAKE_BUILD_TYPE=Debug`, Ninja |
| `windows-cuda` preset | Visual Studio 17 2022, x64, `Release` |

Note: a CUDA 11.8 `nvcc` is first on `PATH`. The `windows-cuda` preset pins the
12.9 compiler by absolute path, so the build does **not** use the `PATH` copy.
Any future reproduction must use the preset, not a bare `nvcc`.

## Baseline test matrices

Both matrices were run at commit `0ed38a2` before any edit.

### Developer matrix

```powershell
cmake --build --preset dev
ctest --preset dev --output-on-failure
```

```
100% tests passed, 0 tests failed out of 171
Total Test time (real) =  47.46 sec
```

### Windows CUDA matrix

```powershell
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
```

```
100% tests passed, 0 tests failed out of 176
Total Test time (real) =   8.28 sec
```

## Baseline test counts

| Matrix | Tests | Result |
|---|---:|---|
| `dev` | 171 | all passed |
| `windows-cuda` | 176 | all passed |

These are the same counts recorded in `docs/evidence/r11-acceptance.md`, so the
R11 gate and this baseline agree.

## Retained evidence at baseline

`docs/evidence/` contained 25 files at baseline, including the R11 set
(`r11-acceptance.md`, `r11-high-art-cuda-2000.png`, `r11-high-cuda-2000.csv`,
`r11-low-r7-cuda-2000.png`). None of them was modified during Day 1; this is
verified in `docs/evidence/p0-publication-hygiene.md`.

## Known conditions carried into Day 1

- No `LICENSE`, `NOTICE`, or `CITATION.cff` existed.
- No git tag existed anywhere in the repository.
- No asset in `assets/` had recorded provenance.
- Four sensor configuration fields in `src/core/config.hpp` were read by
  nothing in the code base.
- The Phase 0 `collision_radius` conflict was still open in
  `docs/cpp-port-notes.md`.
- `scripts/__pycache__/` was present in the working tree but is **not** tracked
  by git: `.gitignore:5` ignores `__pycache__/`, and `git ls-files
  scripts/__pycache__` returns nothing. It is a local artifact, not repository
  content, so no cleanup was needed. The action-plan note that claimed it was
  committed is incorrect.
