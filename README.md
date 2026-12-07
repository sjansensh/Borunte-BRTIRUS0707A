# Borunte BRTIRUS0707A

Data for the Borunte BRTIRUS0707A six-axis robot arm at Steelhaus: identification, manuals, the PC control
toolbox, and the movement and function tests done on the real arm.

Use this repository for each project that uses this arm (for example, the welding cell and the sandblaster).
Keep project-specific work (welding, blasting) in the project's own repository.

## Source

All files come from `staitinger/welding-robot`, folder `Robot arm (Borunte 0707A)/` and two files from
`Cell design/software/`, at commit `dfabd52` (2026-11-26). Welding-only code and tests were removed (see
"What was removed"). The file history before this copy stays in `welding-robot`.

## The arm

| Item | Value | Source |
|---|---|---|
| Model | Borunte BRTIRUS0707A, six-axis | nameplate |
| Payload | 7 kg | nameplate |
| Reach | 700 mm | nameplate |
| Supply | 220 V, 50/60 Hz, 18.5 A full load | nameplate |
| Repeatability | ±0.03 mm | reseller listings (not measured) |
| Controller | Huacheng (HC) drive-and-control system, Borunte pendant | Borunte manual |
| PC link | JSON remote protocol over TCP, Monitor Ethernet port, port 9760; robot at 10.0.0.2 | measured 2026-11-13 |

Full details: [`arm-identification-and-interfaces-2026-11-13.md`](arm-identification-and-interfaces-2026-11-13.md).

## Ground rules

- Only one PC drives the robot (10.0.0.2:9760).
- The torque-feedback collision watch (`tools/borunte_watch.py`) is always on when the arm moves. It is a
  convenience, not a safety function. A person stays at the emergency stop.
- The controller cabinet stays closed (opening it voids the warranty).
- Mark every number as measured, datasheet or estimate.

## Folders

| Folder or file | Contents |
|---|---|
| `arm-identification-and-interfaces-2026-11-13.md` | Nameplate data, ports, pendant, network set-up, and the log of every test on the real arm |
| `manuals/` | Borunte robot manual and remote communication protocol manual (PDF, plus text copies for search) |
| `photos/` | Nameplate, controller, pendant and test photos (2026-11-13) |
| `tools/` | Scripts that were run on the real arm, and their logs (JSON, CSV) |
| `toolbox/` | `weldcell` Python package: protocol client, fake controller, kinematics, frames and calibration, job output, torque watch and contact detection. Offline tests. |
| `docs/flange-frame.md` | Definition of the flange (tool 0) frame and what is not known about it |
| `docs/kinematics.json` | Joint axes and positions at zero, joint limits and check poses, from the fitted arm model |

## Movement and function tests on the real arm (2026-11-13, bare flange)

Done (details and results in the identification file):

| Test | Script | Result |
|---|---|---|
| Status query (read-only) | `borunte_query.py` | Works |
| Single joint move from the PC | `borunte_move_test.py` | Works |
| Straight move in world Z | `borunte_move_test.py --linear` | Works |
| Streaming a path while the arm moves | `borunte_stream_test.py` | Works, exact end position |
| Set speed (action 51) | `borunte_speed_test.py` | Works |
| Square corners | `borunte_corner_test.py` | Works |
| Wrist-only and joint go-to | `borunte_wrist_goto.py`, `borunte_joint_goto.py` | Works |
| Arc instruction | `borunte_arc_test.py` | 0.24 mm off at 120 mm/s |
| Free-air torque sweep | `borunte_sweep.py` | Logs in `tools/sweep_*.json` |
| Torque watch | `borunte_guard.py`, `borunte_watch.py` | Works, 62 to 84 Hz poll |
| Impact and touch on the table | `borunte_impact.py`, `borunte_touch.py`, `borunte_touchcircle.py` | Touch repeats about 0.25 mm |
| Record hand-jogged poses | `borunte_record.py` | `teach_log.csv`, `teach_points.json` |
| Pen writing and circle | `borunte_write.py`, `borunte_circle.py` | Done |
| Kinematic fit | `toolbox/weldcell/kinematics/fit.py` | Fitted to 48 readbacks |

Not yet tested on the arm: outputs, stop or wait on an input, soft limits, torque limits with a tool fitted.

Scripts that move the arm are marked at the top of the file. Read that text before you run a script.

## Offline checks (no robot)

```
cd toolbox
python -m unittest discover -s tests        # 39 tests
python -m weldcell.kinematics.fit           # re-fit the link dimensions
cd ../tools
python -X utf8 test_contact.py              # contact-sensing checks
```

Needs Python 3 with numpy. OpenCV (`opencv-contrib-python`) is needed only for the marker target.

## What was removed

These parts of the `welding-robot` toolbox are for the weld cell, not for the arm. They stay in
`welding-robot`:

- `weldcell/paths/girth.py`, `plasma.py`, `contours.py`, `surfaces.py` (weld and cut paths on pipes and plates)
- `weldcell/cell/` (weld cell motions and the kinematics export), `weldcell/rotator.py`, `weldcell/preview.py`
- `toolbox/DESIGN.md` (weld and plasma cell design) and `toolbox/previews/`
- 33 tests for these parts (`test_cell.py`, `test_rotator.py`, and the path tests in the other test files)

The package name `weldcell` is not changed, so that code in `welding-robot` stays compatible.
