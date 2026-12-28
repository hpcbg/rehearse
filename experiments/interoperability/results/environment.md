# Environment

All values below were read from the machine on 28 December 2026 (commands in brackets). Nothing was installed system-wide, with `sudo`, or into Isaac Sim's bundled Python.

## Machine

| Item | Value | Source |
|---|---|---|
| CPU | Intel Core i7-13700K, 16 physical cores (8 performance + 8 efficiency), 24 threads | `lscpu` |
| Memory | 62 GiB | `free -h` |
| GPU | NVIDIA GeForce RTX 4090, 24 GB | `nvidia-smi` |
| GPU driver / CUDA | 580.196.07 / 13.0 | `nvidia-smi` |
| Operating system | Ubuntu 24.04.5 LTS, kernel 7.0.0-43-generic | `lsb_release -a`, `uname -r` |
| Free disk | 6.4 TB on `/data` | `df -h` |

## Simulators and tools

| Tool | Version | Where | Environment |
|---|---|---|---|
| Isaac Sim | 6.0.1 (`6.0.1-rc.7+release.42383.32955d8d.gl`) | existing local installation, not changed | its own `python.sh` |
| MuJoCo | 4.2.0 | PyPI | `.envs/mujoco` (Python 3.12.3) |
| mujoco-usd (MuJoCo's USD loader, Route B) | 4.2.0 | PyPI | `.envs/mujoco` |
| OpenUSD (`usd-core`) | 25.11 | PyPI | `.envs/mujoco` |
| Newton (Route C) | 1.9.0 with `[importers]`, newton-usd-schemas 0.9.0 | PyPI | `.envs/newton` (Python 3.12.3) |
| MuJoCo used by Newton | 4.1.0 (Newton 1.9.0 pins it) | PyPI | `.envs/newton` |
| MuJoCo Warp | 4.1.0 | PyPI | `.envs/newton` |
| Warp | 1.20.1 | PyPI | `.envs/newton` |
| Multiverse Parser (Route A) | Git commit `a11d0a8cb40210520cb595a32ec611ee95313083` (main, 20 November 2025) | `third_party/Multiverse-Parser`, cloned from github.com/Multiverse-Framework/Multiverse-Parser | `.envs/multiverse` (Python 3.10.22) |
| Blender (used by Multiverse Parser) | 4.5, downloaded by the parser's `setup.sh` | `third_party/Multiverse-Parser/ext/blender` | — |
| uv (environment manager) | 0.14.0 | `.envs/tools` | — |

Full pinned package lists: `envs/requirements-mujoco.txt`, `envs/requirements-newton.txt`, `envs/requirements-multiverse.txt`.

Two MuJoCo versions are in use. Newton 1.9.0 requires MuJoCo 4.1.0 and writes the MJCF with it; the experiments load that MJCF in MuJoCo 4.2.0. MuJoCo Warp 4.1.0 runs in the Newton environment.

## WISEPACK

| Item | Value |
|---|---|
| Source | local checkout of https://github.com/hpcbg/wisepack (read-only for this work; nothing was written, built or started there) |
| Commit | `d0df46aeef776aea0c414699dd335022fccc44bb`, working tree clean (`git status --short` printed nothing) |
| Working copy | `third_party/wisepack`, made with `rsync`; not modified |
| Scenario | preset `isaac_cylinders_smoke`, seed 42: four steel tubes, 150–200 mm long, 40–50 mm diameter, 0.68–1.11 kg |
| Robot | Franka Panda from the Isaac Sim asset library (NVIDIA asset, kept in `local_assets/`, not committed) |

## Not done

- No GPU driver, system package or Isaac Sim change.
- No download above 50 GB (Blender and Python packages only).
- No git commit and no push during the experiment.
