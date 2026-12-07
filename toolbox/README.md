# weldcell toolbox

In-house Python toolbox for the Borunte BRTIRUS0707A arm. This copy has only the parts for the arm. The weld and plasma path code, the weld cell motions and the design document (DESIGN.md) stay in `staitinger/welding-robot`.

Everything here runs offline. Nothing in this folder has been run against the real arm, and the network code refuses any address except this machine unless `WELDCELL_ALLOW_ROBOT=1` is set.

## Commands (run from this folder)

| Command | What it does |
|---|---|
| `python -m unittest discover -s tests -v` | 39 tests, a few seconds, no robot needed |
| `python -m weldcell.kinematics.fit` | Re-fits the link dimensions from `weldcell\data\observations.json` and prints the errors |

Needs Python with numpy. OpenCV (`opencv-contrib-python`) is needed only for the marker target.

## Layout

| Folder | Contents |
|---|---|
| `weldcell\protocol` | Frame builders, transports, `RobotClient`, look-ahead `PathStreamer`, and `FakeController` |
| `weldcell\kinematics` | Arm model, inverse kinematics, link-dimension fit, path pre-flight |
| `weldcell\frames` | Transforms and the controller's U/V/W convention; tool point, plane, pipe and camera calibration; marker target |
| `weldcell\paths` | `toolpath.py` only: the generic tool path (moves, signals, waits) that `post` turns into controller instructions |
| `weldcell\post` | Turns a tool path into controller instructions; lists the untested controller features a job relies on |
| `weldcell\safety` | Torque watch (a convenience, not a safety function) with its blind spots documented and tested; contact detector for finding a surface by a slow touch |
| `tests` | `test_toolbox.py` (per layer), `test_integration.py` (watch runner, touch, blind spots, marker target), `test_arcs.py` (arc instruction, alarms and the queue) |

## Adding a readback from the real arm

Append a row to `weldcell\data\observations.json` (six joint angles, world X Y Z, U V W, and how precisely it was recorded), then run the fit. The file now holds 48 rows, including sweep rows with J4 and J6 away from zero, which settled their turning directions.
