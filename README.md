# Daedalus Thread

Daedalus Thread turns mission requirements into a printable wing for a HeeWing T1-S Ranger. Phase 1 (DT-1 Icarus) keeps the stock motors, ESCs, servos, receiver, fuselage, and one flight battery, and replaces the wing.

The flight battery for every Phase 1 wing is an **Ovonic 4S 1550 mAh 100C** pack (14.8 V, 22.94 Wh, 184 g).

## Layout

| Path | Role |
| :--- | :--- |
| `model/` | SysML v2 requirements, airframe, sizing relations, and verification cases |
| `middleware/` | Requirement loading, wing sizing, FreeCAD bridge, verification |
| `configs/phase1_wings.json` | Three T1-S wing profiles |
| `cad/` | FreeCAD wing, section, mount, and fit-test scripts |
| `web/daedalus-thread/` | Project documentation site |
| `tests/` | Pytest suite |

## Prerequisites

- Python 3.11 or newer
- FreeCAD 1.1 with `freecadcmd` on `PATH` (or under `%LOCALAPPDATA%\Programs`)
- Docker, only if you want the SysML v2 API instead of the local `.sysml` files

```powershell
python -m pip install -e ".[dev]"
```

## Generate the baseline wing

Offline, using the SysML files in `model/` and a real FreeCAD run:

```powershell
python -m middleware.run_pipeline --offline --export-stl --export-step
```

That writes `output/phase1_run/` with `verification_report.json`, STEP solids at the run root, and a complete printable kit in both `right/` and `left/`. Each side directory contains the wing solids (`wing_main.stl`, `wing_aileron.stl`, `aileron_horn.stl`, `motor_mount_top.stl`, `motor_mount_bottom.stl`, `wing_assembly.stl`), spanwise sections and joiners (`wing_section_01.stl`, `wing_joiner_01.stl`, and so on), and the handed T1-S root mount (`mount_bracket.stl`). The left kit is the span mirror of the right kit.

Add `--mock-cad` to skip FreeCAD and write stand-in meshes. That path is what CI uses.

## Three Phase 1 wings

All three profiles use the same electronics and the Ovonic pack. Only the planform changes.

| Profile | Span | Intent |
| :--- | ---: | :--- |
| `icarus-baseline` | 800 mm | Default T1-S mission wing |
| `icarus-compact` | 730 mm | Higher cruise speed, stock-like span |
| `icarus-endurance` | 1000 mm | Lower cruise speed, more endurance |

```powershell
python -m middleware.run_pipeline --offline --all-profiles --export-stl --output-dir output/phase1_wings
```

`--output-dir` on a single run is the wing folder. `--all-profiles` always writes `output/phase1_wings/<profile-id>/`.

## SysML v2 API

```powershell
docker compose up -d
python docker/init_sysml_repo.py
python -m middleware.run_pipeline --export-stl
```

If the server has no numeric requirements yet, the pipeline keeps the values parsed from `model/` and still posts the verification verdict when the API accepts it.

## CAD in the FreeCAD GUI

Open `cad/MBSE_Params.FCStd` and run `cad/AssembleWingMount.FCMacro`. That rebuilds the wing, splits it into printable sections, and seats the Ranger clip on the root.

`cad/build_fit_test.py` writes the small coupons in `output/fit_test/` for the spar, servo, motor saddle, and wire channel.

## Tests

```powershell
python -m pytest
```

Tests that need FreeCAD skip themselves when `freecadcmd` is not installed.

## Documentation site

The project website and documentation live in `web/daedalus-thread/` (Astro + Starlight):

```powershell
cd web/daedalus-thread
npm ci
npm run dev
```

## License

Apache License 2.0. See `LICENSE`.
