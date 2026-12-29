# Pre-publication audit

Final version, 28 December 2026, after the licensing decisions and the pre-commit audit of the same day. All publishable files are staged for the first commit. Nothing is committed or pushed, and no remote exists.

## Decisions applied

| Topic | Decision | Done |
|---|---|---|
| Licence | MIT for original REHEARSE code and materials of High Performance Creators Ltd | `LICENSE` |
| Franka Panda model | Apache 2.0 according to NVIDIA's Isaac Sim 6.0.1 robot asset catalogue; publish models, converted models and pictures | exports of both cells included; `THIRD_PARTY_NOTICES.md`, `licenses/Apache-2.0.txt` |
| Demonstrations with the robot | Include | Phase 0 screenshots and recordings no longer ignored; facility pictures, composite, walkthrough re-rendered with the robot; side-by-side picture, video and GIF of the packing task added |
| Walkthrough video | Include (22 MB) | `docs/videos/facility-walkthrough.mp4` |
| Absolute paths | Relative paths in public documents and configuration; raw measurements untouched | see below |

## Confirmation that the Panda is the Apache 2.0 model

| Evidence | Finding |
|---|---|
| Export manifest `experiments/interoperability/results/raw/export_manifest_panda_1bin.json` | source `Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd` from the Isaac Sim 6.0 asset server, variants `Gripper = AlternateFinger`, `Mesh = Performance` |
| NVIDIA Isaac Sim 6.0.1 robot asset catalogue (read on 28 December 2026 from a summary of the page, not checked word for word) | FrankaPanda at `FrankaRobotics/FrankaPanda/franka.usd` is labelled "License: Apache 2.0", with the licence linked to Franka's `franka_description` |
| Isaac Sim 6.0.1 installation | ships `PACKAGE-LICENSES/franka-LICENSE.txt`, the Apache License 2.0 text |

The model in the repository is therefore the catalogue's FrankaPanda asset.

Components handled separately:

| Component | Finding | Handling |
|---|---|---|
| Robotiq 2F-85 gripper | Separate catalogue entry under a "3D Content Sharing Agreement". Not selected in the export. The USD keeps empty placeholder prims with its name, without geometry. | Nothing of it is included. Noted in the notices. |
| `OmniPBR.mdl`, `wireframe-blue.png` | Isaac Sim files, named by the export | Not included |
| `steel_roughness.png` | Written by WISEPACK at run time to a temporary directory | Not included |

## What is excluded, and why

| Path | Size | Reason |
|---|---|---|
| `references/` | | confidential proposal and reference documents |
| `private/` | 0.6 MB | the raw records as recorded, before local directory names were replaced |
| `experiments/interoperability/third_party/` | 2.7 GB | WISEPACK and Multiverse Parser checkouts; each has its own repository |
| `experiments/interoperability/local_assets/panda/variants/`, `routes/`, `workcell_neutral_meshes.*`, `panda_1bin/routes/` | 410 MB | outputs of conversion routes that were not used; regenerable |
| `local_assets/` (root) | 20 MB | benchmark layers, flat exports, test shots; regenerable |
| `.venv/`, `.envs/`, caches | | local environments |
| `results/facility-inventory-from-usd.json`, `.csv` | 9 MB | duplicates written by `export_inventory.py` |

Exclusions removed in this pass: Phase 0 screenshots, recordings and logs, and the robot model exports.

## Checks on the staged set

| Check | Result |
|---|---|
| Size | 514 files, 226 MB. Largest: four robot USD exports of 35 MB each, walkthrough video 22 MB |
| Files over 50 MB (GitHub warns) or 100 MB (GitHub refuses) | none |
| Keys, passwords, tokens, private keys, e-mail addresses | none found. `token` appears as a USD attribute type and in an Isaac Sim command-line option inside the logs |
| Content of `references/` | none; one line in the Phase 0 README names the private instruction file |
| Machine-specific paths in documents, scripts, configuration and raw records | none (clean-copy test checks this) |
| Private IP addresses, host name, personal names | none; the only address is `127.0.0.1` |
| Raw records (29 logs, 4 JSON files) | local directory names replaced by `<repo>`, `<home>`, `<isaac-sim>` and `<tmp>`; no number or other content changed; the originals are kept in the private directory |
| Robot USD exports | unchanged. They name one Isaac Sim installation path and one temporary path for textures that are not shipped (no user name). Exported USD is not edited, and the published checksums refer to these files |
| README and report links | all resolve (clean-copy test) |
| Approved media not ignored | checked with `git check-ignore` |

## Tests after the changes

| Test | Result |
|---|---|
| `tests/test_facility.py` | 9 of 9 |
| `tests/clean_checkout_test.sh` with Isaac Sim, Newton and a WISEPACK checkout | 27 of 27 (the 22 earlier steps, plus licence files, path check, the robot experiment in MuJoCo for both cells, conversion of the cell with the robot, and the robot in Isaac Sim) |

## Remaining points

1. **Licence statements differ between two NVIDIA pages.** The catalogue labels the Franka assets Apache 2.0. The licence FAQ says in general that NVIDIA-provided assets fall under the "NVIDIA Isaac Sim Additional Software and Materials License" and may be redistributed only as their terms allow. This repository follows the per-asset label, as decided. The FAQ sentence about outputs covers running simulations and selling the outputs without an AI Enterprise licence; it does not mention publishing pictures explicitly.
2. **No copyright line for the robot model.** The licence file NVIDIA ships has none. The notices name Franka Robotics GmbH and `franka_description` as the upstream the catalogue links to. A NOTICE text from upstream, if one exists, was not looked up.
3. **Repository size, 226 MB**, of which 140 MB are four text USD exports. Git LFS or dropping the two-container exports would shrink it; neither was done.
4. **The robot is drawn in plain colours** outside Isaac Sim's own asset path, because its material file is not included.
5. **The WISEPACK clone command was not run**; the tests used the local checkout of the same commit.
6. **Not committed.** The files are staged. Commit and push are left to the owner.

## Addendum, 29 December 2026: scalability study and work packages with facility parts

Checked before publication of the changes after commit `fc7691a`:

- **Publishable set**: 1,012 files, 354 MB. New: the scalability reports, `results/hpc/` (raw records, tables), nine figures in `docs/figures/performance/`, the benchmark scripts, `hpc/slurm/` (examples, not run on a cluster), the skill scenes of work package `wp_npp_036_002`.
- **Private, ignored**: calculations that relate the measured cost to a funding proposal are kept in `private/`. The public reports hold the measurements, the assumptions of the projections and their limits. `scripts/make_hpc_tables.py --extra` repeats the calculation for other workloads without storing them in the repository.
- **No machine-specific paths, user names or e-mail addresses** in the new records, documents and scripts. The hardware block of each raw record holds the processor, memory, GPU, driver, kernel and Python version only.
- **Licences**: original material MIT. Nothing third-party was added to the repository. Matplotlib is used for the figures and is listed under software used, not redistributed.
- **Images**: every image and document link of `README.md` and of the new reports resolves. All figures are drawn by `scripts/plot_scalability.py` from the raw records.
- **Tests**: `tests/test_npp.py` 10 of 10, `tests/test_facility.py` passed, `tests/clean_checkout_test.sh` 44 of 44 with Isaac Sim, Newton and the WISEPACK source.
- **Remaining point**: commit `fc7691a` holds earlier versions of `scripts/make_hpc_tables.py`, `results/hpc/tables.md` and `results/hpc/derived.json` that include planning figures of the proposal. They are removed from the current files, not from the history.
