# Borunte BRTIRUS0707A: identification and interfaces

Captured 2026-11-13 from the nameplate photo and web research. Items marked **unverified** come from search snippets or third-party copies of manuals and have not been checked against this controller.

## What it is

| Item | Value | Source |
|---|---|---|
| Maker | Borunte Robot Co., Ltd. (Dongguan) | nameplate |
| Model | BRTIRUS0707A, six-axis | nameplate |
| Manufactured | 2024-06-21, version code 11 | nameplate |
| Supply | 220 V, 50/60 Hz, 18.5 A full load | nameplate |
| Payload | 7 kg | nameplate |
| Reach | 700 mm | nameplate |
| Arm weight | about 50 kg (listings say 55 kg) | nameplate, listings |
| Repeatability | ±0.03 mm | reseller listings |
| Controller | Huacheng ("HC") drive-and-control integrated system, Borunte-branded pendant | Borunte manual pages |

Photos are in `photos\`. The serial number is on the nameplate photo.

## Controller cabinet front panel

From the front panel photo (2026-11-13). Label: Borunte R6-0707A, model GCR6B1-S050205020302, "Made in China HC". The label warns that opening the cabinet yourself voids the warranty.

| Port | Type | Use |
|---|---|---|
| CAN1 | RJ45 | CAN plus the two RS485 channels: welder link, RS485 analog module, encoder |
| CAN2 | RJ45 | Second CAN port (multi-robot linking in the manual) |
| Monitor | RJ45 | Ethernet to a PC or camera: vision interface, remote protocol, Modbus TCP |
| HMI | circular | Teach pendant (connected) |
| I/O OUTPUT | circular, about 15 pins | The only I/O brought outside the cabinet; pinout not yet known |
| ENCODE, POWER LINE | cable glands | Encoder and motor cables to the arm |
| SPARE x3 | blanked | Unused cut-outs, likely for the axis 7/8 options |

The other side of the cabinet has the power breaker (Delixi C32), RUN / STOP / ALARM lamps and a second emergency stop button.

## Pendant

From the pendant photo (2026-11-13): key switch with AUTO / STOP / MANUAL positions, its own emergency stop, jog keys for J1 to J8, tabs Operation / order / Settings, a Login button top right and an About button bottom right. On first power-up it showed `Err7:ALARM_EMERGENCY_STOP` with the cabinet ALARM lamp lit. The pendant clock was a day ahead and on a different time zone.

## First connection attempt

2026-11-13: PC wired port set to 10.0.0.3/24, link up at 100 Mbps, zero packets received and no host found on 10.0.0.x.

Cause found on the pendant: Settings, Product Settings, Communication, Host Network Settings showed the network enabled, use "take photo", port 9760, mode Serve, but Local Addr 0.0.0.0. The page opens after logging in as 高级管理员 (Advanced Administrator, third in the user list); the factory default password from Borunte's manual was accepted. The same Communication page also has RS485 Settings and CAN Settings tabs. User levels in the login list: 操作员 operator, 管理员 administrator, 高级管理员 advanced administrator, 厂家技术员 manufacturer technician, szhcroot. `tools\borunte_query.py` (read-only status query) was written and tested against a stand-in server only.

## First successful connection

2026-11-13, after setting Local Addr to 10.0.0.2 on the pendant (no power cycle was needed):

- Robot answers ping at **10.0.0.2** (MAC B8-94-D9-CB-8C-1C) and serves the JSON protocol on **port 9760**. The PC's wired port is 10.0.0.3/24.
- Controller software version, as reported by the `version` query: **HC-QC-RX-7.8.07-master-F2.4.1**.
- `python tools\borunte_query.py 10.0.0.2` returned mode 3 (stop), origin 1, alarm 0, 6 axes, 1 I/O board, remote queue 0.
- Joints: 0.001, -0.021, -34.821, 0.001, 0.002, 0.001 degrees, matching the pendant display (J2 -0.020, J3 -34.821).
- World: X 469.18, Y -0.28, Z 554.55 mm; U 180.00, V 55.16, W 180.00 degrees.
- `input-0` 0, `output-0` 2 (one output bit on).

Protocol behaviour confirmed on this controller:
- A bare JSON object with no terminator is accepted; the reply is a bare JSON object.
- `reqType` in the reply is `query` (not `queryEcho`), and `packID` is echoed.
- `toolCoord` returns three values, so the reply array is longer than the request array; ask for it on its own.
- Positions come back as decimal strings in degrees and millimetres, six decimals.

## First motion attempt

2026-11-13, with the user at the emergency stop, key at STOP (mode 3), using `tools\borunte_move_test.py`:

- Sent one `AddRCC` instruction: action 4, target = current joints with J6 + 5 degrees, `ckStatus` "0x3F", speed 5.0, `oneshot` 1, `emptyList` 1.
- Controller replied `"cmdReply": ["AddRCC", "ok"]` and `RemoteCmdLen` went from 0 to 1.
- **The arm did not move** during 20 s in stop mode. The instruction stayed queued.
- Sent `AddRCC` with an empty `instructions` array and `emptyList` 1: no `cmdReply` in the answer, but `RemoteCmdLen` went back to 0. This works as a queue clear.

Repeated with the key at AUTO (mode 2, Start not pressed): same result. The instruction was accepted, `RemoteCmdLen` went to 1, the arm did not move in 25 s, and the queue was cleared afterwards.

Conclusions:
- `RemoteCmdLen` counts instructions waiting in the queue (it rises when one is added), not free space.
- The queue is not executed in stop mode (3) or in idle automatic mode (2). Mode 7, auto-running, has not been tried. What triggers execution is still unknown. My assumption, not confirmed: a teach program containing a "remote command" action (pendant: order tab, action menu, Vision and Remote) has to be running in auto mode.
- Do not press Start in AUTO to test this until the loaded program is known. The pendant's top bar shows a program named `Z-6zShouJi` loaded; its contents have not been looked at.

## How the remote queue gets executed (from the full manual)

Source: `manuals\manual_borunte_robot_v1_2_207_f1_2023_09_22_en.pdf` (152 pages, reseller copy; text in the `.txt` beside it), chapter 6, section 14 "Vision and distance", item 2 "Remote command". Not yet tried on this robot.

- "Remote command" is a **teach-program instruction**. It is inserted in the main program; when the program reaches it, the robot stops executing the rest of the task and waits for instructions from the PC, running them as they arrive.
- Any steps placed before it run once at start-up; steps after it never run.
- So the PC queue only runs while a program containing that instruction is running (Start pressed in AUTO, mode 7).
- Programs are called **mold numbers**. Tapping the program name in the top bar opens mold number management (administrator level or higher): New, Load, Copy, Delete, Export and Import to USB.
- The programming page has an **Action menu** button, then Insert and Save. Subprogram 8 runs automatically in every mode, so leave it alone.

## First PC-commanded move: worked

2026-11-13. Procedure as actually done on this pendant (software HC-QC-RX-7.8.07-master-F2.4.1):

1. Logged in as 高级管理员. Tapped the program name in the top bar, New, named it `pcremote`, Load.
2. Key to MANUAL, **order** tab, editing `main`. Bottom-left **Editor S/H** opens the command panel. In the vision panel: Data Source = `www.hc-system.com.HCRemoteCommand::[HID:100]`, tick **Long DIS CMD** only (this pendant's wording for "remote command"; the other boxes are Catch, Wait Data, get vision Data, vision remote). Select the Program End line, Insert, Save.
3. The program then reads `Wait Long Distance Command Data Source:www.hc-system.com.HCRemoteCommand... Lim:0.0` followed by `Program End`.
4. Key to AUTO, press START. Controller reported mode 7 (auto-running), not moving, queue 0. The arm stayed still.
5. From the PC: `python tools\borunte_move_test.py 10.0.0.2 --joint 6 --delta 5 --speed 5`.

Result: reply "ok", `isMoving` 1 immediately, J6 went 0.009 to 5.009 degrees in about 1.1 s and stopped exactly on target; no other joint changed; `RemoteCmdLen` went 1 then 0; mode stayed 7; no alarm.

Confirmed by this:
- `AddRCC` action 4 takes **joint angles in degrees** in `m0..m5`.
- `ckStatus` as the string "0x3F" is accepted.
- A `oneshot` 1 instruction is removed from the queue once it has run.
- The program keeps waiting after the move, so further instructions can be sent without touching the pendant.
- Peak J6 speed was roughly 7 degrees/s with `speed` 5.0 and the pendant's global speed at 10 %. How the two percentages combine has not been worked out.

## First straight-line move: worked

2026-11-13, same session, program `pcremote` still running: `python tools\borunte_move_test.py 10.0.0.2 --linear z --dist 10 --speed 5`.

- Sent `AddRCC` action 10 with `m0..m5` = current world pose (X, Y, Z in mm; U, V, W in degrees) and Z + 10, `tool` 0, `coord` 0.
- Z went 554.54 to 564.54 mm in about 0.9 s. X, Y and the three orientation angles did not change at the readout's 0.01 resolution. J2, J3 and J5 moved together to make the line. No alarm; queue back to 0.
- Peak speed was about 20 mm/s with `speed` 5.0 (pendant global speed 10 %). Weld travel speeds will need the physical-speed instruction (action 51) or much lower percentages.
- The arm was sitting at **J5 = 0, the wrist singularity** (J4 and J6 axes in line). The first sample of the move showed J4 at -0.39 and J6 at +0.39 degrees for an instant before settling. Weld poses should keep J5 well away from zero.

Confirmed: action 10 takes world coordinates in mm and degrees, and the `world-n` readback can be sent straight back as a target.

## Streaming test: pieces appended while moving do blend

2026-11-13, same session: `python tools\borunte_stream_test.py 10.0.0.2 --total 20 --pieces 4 --speed 1 --smooth 0,5,9,0`. A 20 mm straight line up in world Z, as four 5 mm action-10 pieces. Pieces 1 and 2 were queued together; piece 3 was appended at dZ = +5.00 mm and piece 4 at dZ = +8.16 mm, while the arm was travelling at about 7.8 mm/s. All four replies were "ok", no alarm, end position exactly +20.000 mm.

| Junction | `smooth` on the piece ending there | Slowest speed at the junction | Behaviour |
|---|---|---|---|
| 1 (5 mm) | 0 | 0 mm/s, about 0.3 s dwell | Full stop |
| 2 (10 mm) | 5 | 5.05 mm/s | Slows by about a third |
| 3 (15 mm) | 9 | 7.59 mm/s | No visible slowdown (cruise 7.9 mm/s) |

Conclusions:
- **The controller blends into pieces that are appended while it is moving**, provided the piece before the junction has a high `smooth` value. Junction 3 joined a piece that did not exist in the queue when the arm set off.
- `smooth` 0 is an exact stop, 9 is a full-speed pass-through, 5 is in between. The value belongs to the piece that ends at the junction.
- Mid-path correction from the PC is therefore possible in principle, with one piece of look-ahead: the piece being executed cannot be changed, the next one can.
- `speed` 1.0 gave a cruise of about 7.9 mm/s (pendant global speed 10 %). The field's resolution is 0.1, so percent speed moves in steps of about 0.8 mm/s here; weld travel speed should use action 51 instead.
- Status polling ran at about 40 Hz (24 ms per query round trip) over the direct cable.
- Reported sideways wander during the line: X 0.005 mm, Y 0.002 mm. This is the controller's own position readback, not an external measurement.
- `RemoteCmdLen` appeared to include the piece being executed.

## Set-speed test (action 51), first attempt: wrong scale, and what it revealed

2026-11-13, same session: `python tools\borunte_speed_test.py 10.0.0.2 --dz -10 --mmps 5 --percent 1`, which queued action 51 on with `speed` "5", an action-10 line 10 mm down, and action 51 off.

- The arm crept at **0.005 mm/s** (0.297 mm in 60 s). So the action-51 value is in **thousandths of a mm/s**: "5000" is 5 mm/s. The protocol manual's "1234 = 1.234 m/s" is wrong by a factor of 1000. The script now multiplies by 1000.
- Physical speed did override the line's percent speed (1.0 would have given about 7.9 mm/s), so action 51 is in force when on.
- **Emptying the queue does not stop a move that is already executing.** After `AddRCC` with an empty list, `RemoteCmdLen` read 0 but `isMoving` stayed 1 and the arm kept creeping. Clearing also removed the queued "action 51 off".
- **`actionStop` works.** `{"dsID": RemoteMonitor, "reqType": "command", "cmdData": ["actionStop"]}` replied `["actionStop", "ok"]`; the arm stopped within 0.8 s and the mode went from 7 to 2. The program is then stopped and has to be started again (START on the pendant; `startButton` from the PC is untested).
- The arm was left at Z 584.07, 0.47 mm below the top of the streaming test, with the program stopped.
- Unknown: whether the 0.005 mm/s physical-speed setting survives the program restart. Send action 51 explicitly before the next move.

## Set-speed test, corrected scale: accurate

2026-11-13, after START was pressed again on the pendant (mode 7), with the action-51 value sent as mm/s times 1000:

| Asked | Distance | Measured cruise (median) | Peak | Landed |
|---|---|---|---|---|
| 5.0 mm/s ("5000") | 10 mm down | 4.96 mm/s | 5.03 mm/s | -10.001 mm |
| 2.5 mm/s ("2500") | 19.53 mm down | 2.49 mm/s | 2.54 mm/s | -19.527 mm |

- Speed held within about ±0.05 mm/s through each move (controller readback sampled at about 40 Hz).
- The line's percent field was 1.0 in both; the set speed took priority.
- Action 51 on, the move, and action 51 off were sent as three instructions in one `AddRCC`.
- The arm finished at Z 554.543, back at its original height (554.54), J6 still at +5 degrees from the first test.

## Corner test: corners behave as expected, then a wrist-singularity alarm

2026-11-13: `python tools\borunte_corner_test.py 10.0.0.2 --side 10 --mmps 5 --smooth 9,5,0,0`. A 10 mm square in the world Y-Z plane (+Z, +Y, -Z, -Y) at a set 5 mm/s, all six instructions in one `AddRCC`.

| Corner | `smooth` on the side ending there | Closest approach to the ideal vertex | Slowest speed within 1 mm |
|---|---|---|---|
| 1 | 9 | 0.196 mm (rounded) | 3.35 mm/s |
| 2 | 5 | 0.136 mm (rounded) | 2.33 mm/s |
| 3 | 0 | 0.003 mm (sharp) | 0 mm/s (full stop) |

- Path speed: median 4.97 mm/s, peak 5.06 mm/s. Largest distance from the ideal outline 0.137 mm, all of it corner rounding. X wander 0.003 mm.
- So at a 90 degree corner `smooth` 9 cuts the corner by about 0.2 mm and slows to about two thirds speed; `smooth` 0 gives an exact corner with a stop. (On a straight line `smooth` 9 did not slow at all.)
- **Alarm 123 at the very end of side 4**, 0.02 mm from the start point. The manual lists Err120 to Err127 as "Axis 1 to 8 motion overspeed, track acceleration is too high", so 123 is **J4 overspeed**. J4 ended at -58.9 degrees and J6 at +63.7 degrees, with J5 at -0.002: the path ended on the **wrist singularity (J5 = 0)** and the controller spun J4 and J6 against each other to hold the orientation. Before the square they had already drifted to J4 +6.7, J6 -1.7.
- After the alarm: queue emptied from the PC (worked); `actionStop` replied "ok" but the mode stayed 7 and the alarm stayed set. The manual says to press the pendant's stop button to clear it.
- The "action 51 off" instruction never ran, so physical speed may still be on at 5 mm/s.
- Pressing STOP on the pendant cleared the alarm: the controller then read alarm 0, mode 2 (idle automatic), queue 0, joints unchanged (J4 -58.89, J5 -0.002, J6 +63.66).

Recovery, same day: after START was pressed again, `python tools\borunte_wrist_goto.py 10.0.0.2 --j4 0 --j5 30 --j6 0 --speed 5` moved only the wrist (J4 -58.9 to 0, J5 0 to +30, J6 +63.7 to 0) in 10 s, landing exactly, no alarm. J4 and J6 ran at about 6 degrees/s at `speed` 5.0.

Orientation convention worked out from the readbacks: with U = 180 and W = 180, **V = 55.16 + J5** at this J2/J3. At J5 = 0 the flange axis pointed forward and about 35 degrees below horizontal; at J5 = +30 it points forward about 5 degrees below horizontal and the flange rose 57 mm (world now X 489.73, Z 611.51, V 85.16). So **positive J5 tilts the flange up**, and J5 = -55.16 at this J2/J3 would point it straight down (V = 0). Avoid ending a pose near V = 90, where the U/V/W angles themselves become ambiguous.

## Joint torque readback (for touch sensing)

`curTorque-0..5` works on this controller. With the arm at rest (2580 = rated torque), 168 samples in 4 s:

| Joint | Mean | Std dev | Range |
|---|---|---|---|
| J1 | 4 | 5 | 0 to 22 |
| J2 | 245 | 16 | 214 to 295 |
| J3 | 452 | 17 | 398 to 500 |
| J4 | 51 | 8 | 35 to 75 |
| J5 | 128 | 8 | 106 to 149 |
| J6 | 133 | 7 | 116 to 151 |

Values look unsigned. Noise is about 0.6 % of rated on J2 and J3. Whether a light contact (a pen on the table) shows above that noise has not been tested.

## Pen-writing demo (in progress)

2026-11-13: the user taped a paint marker to the flange, drew a box about 90 mm square on the table to one side of the base, and asked for "Steve" to be drawn in it (photo in `photos\`).

- `tools\borunte_write.py` holds a small stroke font (S, t, e, v, T, E, V), a planner and the robot streaming loop. Subcommands: `teach 1|2`, `preview`, `dry`, `draw`.
- The robot cannot see the box, so its position comes from two taught points: pen tip on the bottom-left corner, then the bottom-right corner, moving between them with the X/Y/Z jog keys only so the tool angle does not change. Those two points also give the table height.
- `preview --text Steve` writes `tools\write_preview.png`: six strokes, 82 points, 196 mm of line, letters 21.7 mm tall in a 90 mm box.
- Planned run: dry pass 8 mm above the surface first, then draw at 15 mm/s with the pen 0.5 mm below the taught height.
- Not yet done: the dry pass, the drawing.
- The user declined to teach the corners by jogging and asked for the box to be located from the photo (tape measure for scale), with the PC moving the arm there and finding the table by torque feedback.

Photo estimate of the box (2026-11-13, from `photos\2026-11-13 marker taped on, box on table.jpg`). All of this is my reading of one perspective photo, good to perhaps ±30 mm and ±8 degrees:
- The tape lies along the table's front edge, reading upward toward the robot; its case sits just left of the base. The arm at J1 = 0 points along the table toward the laptop end, so the tape runs along robot -X. Assumed, not measured: that the robot's X axis is parallel to the table's long edge, and that +Y is the wall side.
- Box: about 80 mm square (3.05 to 3.25 in). Its near edge spans tape readings 4.0 to 7.05 in and sits about 2.8 in behind the tape centreline.
- Base centre (J1 axis): about tape reading 21.75 in, about 3.0 in behind the tape centreline.
- Box centre in robot coordinates: about **X -413 mm, Y +34 mm**, that is 414 mm from the J1 axis at an azimuth of about **175 degrees: almost directly behind the robot**.
- Text direction for a reader standing at the front of the table: along +X (toward the robot), with "up" toward the wall (+Y).
- Consequences: J1 has to turn nearly half a turn, close to its travel limit (this model's J1 limit has not been confirmed; ±170 to ±174 is typical). The plan is to tuck the arm, rotate, point the pen down, find the table by torque, make one test dot, and correct from a photo of the dot before writing.

### Move to the box and first torque touch (2026-11-13)

All PC-driven, user at the emergency stop, program `pcremote` running throughout, no alarms:

1. `borunte_joint_goto.py --j3 -29.82`: 5 degree test. **Positive J3 raises the forearm** (flange Z +39 mm). The flange is about 476 mm from the J3 axis; the J3 axis sits about 50 mm out from the J1 axis at world Z of about 795 (with J2 = 0).
2. `--j3 60`: arm tucked, pen straight up, flange at radius 195 mm, Z 1248. J3 ran at about 16 degrees/s at `speed` 5.
3. `--j1 10`: Y went to +33.7, so **positive J1 turns toward +Y** (ordinary right-handed frame).
4. `--j1 168 --speed 3`: 158 degrees in 25 s (about 6.4 degrees/s), accepted. J1 = 168 is inside the soft limit.
5. `--j3 -34.82 --j5 -85.18`: pen pointing down and 30 degrees inward. Readback orientation U 180, V -30.02, W -12 (W = J1 - 180).
6. `borunte_touch.py lin`: straight out to flange X -472.40, Y 100.71, then down to Z 341. **Negative J2 leans the arm forward** (J2 went to -42). Tool pitch from vertical-up follows 90 - J2 - J3 - J5.
7. `borunte_touch.py touch --mmps 4 --max 300`: tripped on J2 after 76.3 mm, at flange Z 264.66; the arm stopped 1.66 mm later at Z 263.00 with the program still running. Then lifted to Z 275.

Touch-sensing observations:
- Polling ran at about 60 Hz with the seven-value query.
- The torque values are unsigned and depend on direction of travel: descending at 4 mm/s J2 read about 480 and J3 about 690; at rest after lifting they read 710 and 275. So moving and stationary readings cannot be compared with each other.
- Free-air wander during the learning stretch was J2 73, J3 320, J5 42 counts, which set trip levels of 146, 640 and 84. The J3 figure is inflated by the start-up transient, so J3 was effectively deaf; the learning window should start after the first second.
- **Not yet confirmed that the trip was the pen touching the table.** The contact height is about 140 mm higher than a table at world Z = 0 would give with a 140 mm pen; either the table surface is near world Z +100 to +145, the pen sticks out further than assumed, or something else was touched. Needs the user's eyes or a photo.

### Corrections from the user and a second photo (2026-11-13)

- **The torque trip was the user's hand, not the table.** They pushed on the arm during the descent to see if it would be felt. So torque sensing does detect a hand push during slow steady motion; the pen has not touched the table and the table height is still unknown.
- **My robot-frame assumption was wrong by about 90 degrees.** The photo taken from the front of the table with J1 at 168 shows the arm pointing at the wall, slightly right. So the arm's zero direction (+X) points at the **front of the table** (the nameplate side of the base; cables exit toward the wall), and +Y points at the right-hand end (laptop end). The base looks mounted square to the table.
- Re-estimate of the box from that photo, using the pen's known position as the scale: about 280 mm to the left of the base centre and about 260 mm toward the wall, so roughly **robot X -263, Y -280: azimuth about -133 degrees, radius about 385 mm**. The tape-measure photo gave a radius of 414 mm. Treat the direction as good to ±20 degrees.
- User's requirement: a torque watch must be on **at all times**, not only during the touch step. They intend to test it by pushing.
- User asked which open-source libraries to use or learn from for this kind of work.

### Always-on torque watch

- `tools\borunte_guard.py` (detector) and `tools\borunte_watch.py` (background process on its own connection; the controller accepts at least two clients, and the 15-value poll runs at 62 to 84 Hz).
- Three regimes from measured joint speed: rest (compare with the average 0.5 to 1.5 s earlier), steady (compare with the recent trend), transient (coarse limit only). On a trip: `actionStop` plus queue clear; the program then needs START.
- It writes a heartbeat to `tools\watch_status.json`; `borunte_joint_goto.py`, `borunte_touch.py` and `borunte_write.py` refuse to move unless the heartbeat is under 2 s old and the mode is "on". The earlier test scripts (`move_test`, `stream_test`, `speed_test`, `corner_test`, `wrist_goto`) do not have this check.
- Limits set from one logged three-joint move at 5 % (worst seen: rest 38, steady 160, transient 870 counts): **rest 100, steady 280, transient 1400**. With the first version's fixed rest baseline the reading drifted 258 counts after a stop, which is why the rest check now uses a sliding reference.
- Known gaps: blind for about 1.5 s after every stop; nearly blind while accelerating or decelerating; a slow, steady lean will not trip the rest check; unsigned torque and no dynamic model. It is a convenience, not a safety function.
- Armed at 14:48 on 2026-11-13; a 20 degree wrist move out and back ran without a trip (rest 26, steady 101, transient 555).
- **First trip, 14:48:39:** rest regime, deviation 106 against a limit of 100, a few seconds after the wrist move ended. It stopped the program (mode 2), and I did not notice before telling the user the arm was live. Not known whether this was the user pushing or holding torque still relaxing after the stop; 106 against 100 is marginal either way. The next commanded move was correctly refused because the controller was no longer in mode 7.
- After that: blind time after a stop raised from 1.5 s to 3 s, rest limit raised from 100 to 130, watch restarted.
- Lesson: after any pause, read the watch status (`trips`) and the controller mode before saying the arm is live.
- **The restarted watch then exited** on a single reply that did not arrive within 3 s (`TimeoutError`); the controller was reachable straight afterwards, so one request was dropped. `borunte_watch.py` now reconnects on any connection or parse error and counts `drops` in the status file; while it is reconnecting the heartbeat goes stale and the motion scripts refuse to start. Restarted at 14:51 and confirmed alive for 12 s (rest 29 of 130, no trips, no drops).
- Open risk: if a reply is dropped while the arm is moving, the watch is blind for up to about 2.5 s.

### Second approach and hand-teach (2026-11-13, about 14:52 to 14:57)

- The user confirmed the 14:48:39 trip was them pushing on the stationary arm, so the at-rest check works.
- With the watch armed: J1 168 to -133 in 29 s (10.7 degrees/s at `speed` 5), no trips (steady worst 84 of 280). Then pen down, straight out to flange X -320.5, Y -343.7 and down to Z 341. The arm is holding there, over the estimated box position; the table has still not been touched.
- The user then asked for "the setting" that lets them move the arm to the right place while the PC records. This arm has no hand-guiding mode that I know of; the way to do it is the pendant in MANUAL with the jog keys. For that the watch was switched to **monitor-only** (so it cannot interrupt their jogging, and the PC motion tools refuse to move while they are hands-on) and `tools\borunte_record.py` was started: read-only, ten samples a second to `teach_log.csv`, and every pose where the arm pauses for 2.5 s after moving is saved to `teach_points.json`.
- **Re-arm the watch (`--mode on`) before any further PC-driven motion.**
- A separate session, "Robot toolbox for welding and plasma cutting", was started at the user's request to design and begin an in-house toolbox under `Robot arm (Borunte 0707A)\toolbox\`, offline only.

### First hand-taught corner (2026-11-13, 15:03)

- Jogging in MANUAL needs the three-position enable switch on the back of the pendant held at its middle position; without it the controller raises `Err42:ALARM_SERVO_NOT_ON_ERR`.
- The user jogged the pen tip onto the box's outer bottom corner, just touching. Recorded: flange **X -4.40, Y -487.13, Z 123.00**, U 180.00, V 2.28, W 89.46; joints J1 -90.48, J2 -65.72, J3 -12.90, J4 0.01, **J5 -9.11**, J6 0.04.
- So the box corner is at azimuth about **-90.5 degrees, 487 mm out**: straight out to the robot's -Y side. My second photo estimate (-133 degrees, 385 mm) was wrong by about 43 degrees and 100 mm. Both photo estimates failed; perspective photos are not a usable way to locate things for this arm.
- The table surface is near world Z = 0 (flange Z 123 with the pen roughly vertical).
- **Problem 1:** with the pen vertical here J5 is only 9 degrees from the wrist singularity, and moving toward the robot across the box would take it through zero. Writing in this orientation would repeat the J4 overspeed alarm.
- **Problem 2:** a close crop of the front-view photo shows the marker is taped to the **edge** of the flange and angled about 18 degrees off the flange axis: the tip is roughly 100 mm along the axis and 60 mm to one side. So I cannot re-tilt the wrist and compute where the tip went; the tool offset is unknown. A tool-point calibration (same point touched in several orientations) would fix that properly.
- Torque touch is a poor fit for this pen: it is held by plastic wrap and has a spring-valve nib, so the force needed to register would shift it or flood paint.
- Way forward chosen: ask the user to tilt the wrist to about J5 = -40 and re-touch the corner, so the taught orientation itself is clear of the singularity and the drawing needs only translations.

### Re-taught corner with the pen leaning (2026-11-13, 15:09)

- The user tilted J5 to -40.12 and jogged J2 and J3 to bring the tip back onto the corner. Recorded flange **X -4.76, Y -527.50, Z 107.95**, U -179.98, V -17.91, W 89.44; joints J1 -90.49, J2 -74.12, J3 6.32, J4 0.00, J5 -40.12, J6 0.07. The pen leans 17.9 degrees toward the robot.
- Only this one corner was taught. `tools\write_job.json` holds it as corner 1, with corner 2 **assumed** 80 mm away along robot +Y at the same height (box taken as 80 mm square and square to the robot). Text direction is +Y (left to right for a reader at the front of the table) with "up" toward the wall (-X). The assumption that "outer bottom corner" means bottom-left for that reader has not been confirmed.
- Text margin raised to 15 % of the box, giving letters 16.9 mm tall and 153 mm of line, to leave room for the box being smaller or turned.
- Recorder and monitor-only watch stopped; watch re-armed (`--mode on`) at about 15:11. The controller was in manual mode (1) at that point, so the program needs AUTO and START again.

### Dry runs of "Steve" (2026-11-13, 15:11 to 15:18)

- **First dry run: the torque watch false-tripped 7 times**, each time stopping the program (the user saw the controller "kicked out of auto/run mode almost right away each time" and kept pressing START). One trip was "rest" (235) at the instant a move began, while the joints had barely started turning; six were "steady" (322 to 349 against 280) on the letter curves. The writer did not notice the stops and resumed after each START, so parts of the path were skipped. It was a dry run, so no harm.
- Causes and fixes in `borunte_guard.py`: (1) on slow curvy paths some joints crawl or reverse, their friction flips, and with unsigned torque that looks like a force; the steady check now ignores any joint that reversed or moved slower than 0.5 degrees/s over the window. (2) A move that is commanded or queued (`isMoving` 1 or `RemoteCmdLen` > 0) is never treated as rest.
- `borunte_write.py` now abandons a run if the watch's trip count changes or its heartbeat goes stale, rather than carrying on with a hole in the path.
- **Second dry run: completed in 35.5 s with no trips.** Worst readings: rest 25 of 130, steady **276 of 280**, transient 556 of 1400. The steady margin is too thin; the inked run may well trip on the extra friction of the pen on the table, and a hand push like the user's earlier one (about 166 counts on J2) would not trip the steady check.
- Ended at flange X -44.76, Y -487.50, Z 135.95 (20 mm above the planned box centre, pen leaning). Whether the traced path sat inside the box and read the right way round has not been confirmed by the user.

### Inked run of "Steve" (2026-11-13, about 15:19 to 15:20)

- The first attempt was refused: `require_watch` read `watch_status.json` while the watch was rewriting it and took the parse error as "not running". It now retries for up to 0.5 s.
- `borunte_write.py draw --mmps 15 --press 0.5 --lift 8`: 121 instructions. **The watch tripped in the "v"** (stroke 5 of 6, about 118 of 153 mm of line, 77 %): steady regime, J6, 321 against 280. The pen was down on the surface, so this was most likely real drag from the pen on the table twisting the wrist roll, not noise; the earlier free-air dry run never exceeded 276. The writer stopped streaming at the same moment because the watch's heartbeat paused during its post-trip settle.
- Left state: controller mode 2, **pen down** at flange X -46.78, Y -472.15, Z 107.45, eight instructions still queued. I cleared the queue from the PC (confirmed 0) so that pressing START cannot resume the path with a gap in it. Lifting the pen needs START first.
- Lesson: after a stop the controller keeps whatever is still queued, and START runs it. Always clear the queue after a stop before asking anyone to press START.

### Name finished, and torque-based height adjust built (2026-11-13, about 15:21 to 15:40)

- After START, the pen was lifted 20 mm. `borunte_write.py --start-mm 116 --press 0` drew the rest of the "v" and the last "e" in 19.8 s with no trip (steady worst 79 of 280). Pressing 0 mm instead of 0.5 mm removed the drag that had tripped J6. The user has not yet sent a photo of the result.
- The user asked whether the arm could adjust its angle live from torque, then asked for it to be built. **Angle cannot be changed safely until the pen tip is calibrated** (it is taped off-centre and angled, so tilting the wrist moves the tip by an unknown amount). The pendant's own six-point tool calibration is the simplest route; its result can then be used as `tool` 1 in the remote instructions (untested). What was built is **height** adjust from torque, with the orientation fixed.
- New `tools\borunte_contact.py`: path tracker (distance along the path from XY), free-air baseline builder, a hinge fit for a stationary probe, and a press estimator. Command: `probe <ip>` lowers the pen in 0.25 mm steps from +1 to -1 mm at a spot 6 mm in from corner 1, averaging 1 s of torque at rest at each step, and saves `probe.json` (contact height and counts per mm of press per joint; a joint is used if 1 mm of press moves it by at least twice its noise at rest). It leaves a dot.
- `tools\borunte_write.py` changes: every run now logs position and all six torques to `write_log_<dry|draw>_<time>.json`; drawing moves are split into 2 mm pieces; `dry --hover 2 --baseline-out <file>` saves a free-air baseline indexed by distance along the path; `draw --adjust --baseline <file>` keeps only one or two pieces queued and, before sending each pen-down piece, moves the pen height by up to 0.1 mm toward a target press of 0.3 mm past first contact, never deeper than 1.0 mm below the taught surface. Old version kept in the session scratchpad.
- `tools\test_contact.py`: offline checks (tracker, baseline, probe fit, estimator, convergence of the update rule on a simulated table 0.4 mm lower than taught). All pass. Planning was also smoke-tested against a dead local port. Nothing in the adjust path has run on the robot.
- Known limits: the baseline trick assumes the inked run repeats the dry run's motion; pen drag adds a sideways force the estimate partly mistakes for press; a marker's contact force may be below what the joint torques can resolve, which the probe will show.

### Contact probe result, and the switch to touch-off (2026-11-13, about 15:29 to 15:45)

- `borunte_contact.py probe` at box u = 6, v = 6 mm (flange X -10.76, Y -521.50, taught Z 107.95), nine steps from +1.0 to -1.0 mm, 1.5 s settle and about 83 samples per step. No watch trips, no alarms.
- **Only J6 felt the pen.** J6 averaged about 378 above the surface and 417 to 442 below; the jump came between +0.50 and +0.25 mm, so **first contact is about +0.4 mm above the taught height** (the hand-taught "just touching" point was really about 0.4 mm into the nib). J6 senses it because the pen sits about 60 mm off the wrist axis, so the table's push twists the wrist.
- J2 and J3 were useless: their holding torque settles 20 to 30 counts differently after every small move, regardless of contact. Any rigid, centred tool would have to be sensed through those joints, so torque touch-off would not work for one; for the torch the standard is electrical wire-touch sensing (and ohmic sensing for plasma).
- `fit_probe` now takes the noise as the larger of within-step jitter and between-step scatter, and requires a real shift between readings above and well below contact. Refit of the stored data: J6 usable (+40 counts per mm, noise 13), everything else not.
- The user suggested touching off like a 3D-printer bed probe; that is the approach adopted instead of live adjustment, which the probe suggests would drown in noise while moving.
- New `borunte_contact.py touchoff <ip>`: at four spots 6 mm in from the box corners, steps down from +1.5 mm in 0.15 mm steps (1.0 s settle, 0.6 s average each) using the probe's best joint; contact is two consecutive readings more than max(25 counts, 4x free-air scatter) from the first three free-air readings; lifts, fits a plane, refuses to save if residuals exceed 0.5 mm or the tilt exceeds 3 mm, and saves `surface_map.json`. Each touch leaves a dot.
- `borunte_write.py --map` takes heights from that plane (refuses if it is more than 3 mm from the taught height or made for a different box). Offline checks pass, including detection on the real J6 readings; planning smoke-tested with a temporary fake map, then deleted. Touch-off has not run on the robot.

### Touch-off failed; circle drawn (2026-11-13, about 15:46 to 15:55)

- `borunte_contact.py touchoff` (J6, 0.15 mm steps, 1.0 s settle, 0.6 s average): **J6 at rest in free air swung 100 to 240 counts between steps** (spot 2: 232, 186, 45, 34, 97, 138...). Spots 1 and 2 found no contact down to -1.0 mm; the "contacts" at spots 3 and 4 came from those swings (spot 3 tripped on a drop, the opposite sign to real contact). Fewer than three points, so nothing was saved, as designed.
- So at-rest torque after a small move is dominated by how the servo happens to settle (stiction and the position loop), not by contact. The clean J6 readings in the probe (373 to 381 in free air) were the exception; longer settling there (1.5 s, and moves at 1 mm/s) may have helped, but that is unproven. **Torque touch-off at rest is not reliable on this arm.**
- At the user's request ("draw a circle on the table 4in away from the name cw") I read "cw" as the direction around the robot base: the name centre (X -44.8, Y -487.5, azimuth -95.2 degrees, 490 mm out) was swung 101.6 mm of arc clockwise seen from above, giving a centre of X -144.2, Y -467.8 (azimuth -107.1). New `tools\borunte_circle.py` drew a 25.4 mm radius (2 inch diameter) circle there, also clockwise, with the pen 0.2 mm below the taught height, travelling 40 mm above the table. 39.5 s, no trips, smallest |J5| 30.1 degrees. Ended 40 mm above the circle's start point (X -136.77, Y -443.55, Z 147.95). The circle size was my choice; the user gave none.
- Next, at the user's request: torque feedback with the bare steel flange (pen removed). The table is roughly 100 mm below the flange when the pen touched, and with the flange tilted about 18 degrees its rim, not its face, would touch first. Rigid contact needs a slow continuous descent with tiny pieces and an immediate `actionStop`, not stepping at rest.

### Result photo (2026-11-13, `photos\2026-11-13 Steve and circle result.jpg`)

- "Steve" is legible but blobby, and sits in the **top-left of the drawn box**, not centred; my assumed box frame (80 mm square, square to the robot, corner 1 as bottom-left) was off. A large paint blot sits just outside the box's bottom-left corner, where the probe and touch-off pressed up to 1 mm past the taught height.
- The circle is only about three quarters drawn: **the pen dug in at the start** (heavy streak) and **skipped on the far side**. The table is not flat at the scale of a millimetre over 100 mm, so the flat-table assumption fails there. The user's verdict: "Pen dug in. Too much force down."
- The user removed the pen to test torque feedback with the bare steel flange.
- Lessons for touching tools: a rigid pen height cannot be held to fractions of a millimetre over an uneven table without either compliance in the holder or a sensor that measures the surface (touch-off that works, a laser distance sensor, or a camera). For welding this is what wire-touch sensing and seam tracking are for.
- `borunte_touch.py touch --hard` added for the flange test: on contact it sends `actionStop` immediately instead of letting the current piece finish; requires speed <= 1.5 mm/s and pieces <= 0.25 mm. `--skip` ignores the first seconds when learning free-air noise (the earlier run let the start transient make J3 deaf).

### Bare steel flange touching the steel table (2026-11-13, about 15:40 to 15:53)

Pen removed. Spot: flange X -136.76, Y -443.55, orientation U -180, V -17.9, W 89.4 (flange tilted about 18 degrees, so its rim touches first). New `tools\borunte_impact.py`.

- **First touch overloaded the arm and I misreported it.** At 0.5 mm/s from Z 60 the detector compared each joint with its own recent trend. Contact began near Z 7.3 and the force ramped steadily, which a trend fit absorbs; it only tripped at Z -2.1, about 9 mm later. J2's torque magnitude went 600 to 198 to 3,337 (the unsigned value passed through zero, so the load reversed), J3 1,943, J5 2,149: **about 130 % of rated on J2**. No alarm. I first reported "268 counts, 10 %" because I measured from 0.6 s before the trip, when the arm was already heavily loaded.
- The watch then tripped (steady, J2 327) while lifting off at 5 mm/s: at slow speeds a deceleration counted as "steady". Fixed by including the newest joint velocity in the steadiness check.
- **Fixed detector:** learn each joint's free-air torque over 1.5 s of the descent (after skipping the first 1.5 s), then trip when the 3-sample average of J2, J3 or J5 is more than max(150, 5 x free-air spread) away from it for two polls, and send `actionStop` plus queue clear. Peak load is now measured against the free-air level. Replayed on the bad run's log, it would have tripped at Z 7.0 with 150 counts.
- **Contact-expected window** (the user's suggestion): motion scripts write `tools\watch_expect.json` with an end time and raised limits (rest 400, steady 600, transient 1400); the watch uses them while the window is open. No watch trips during the series below.
- `startButton` from the PC restarts the program after a stop (reply `["startButton", "ok"]`, mode 2 to 7). The script only sends it with no alarm and an empty queue.

Results, all from about 10 mm above the table, no alarms:

| Speed | Tripped at Z | Ended at Z | Past first contact | Peak load vs free air | % of rated |
|---|---|---|---|---|---|
| 0.5 mm/s | 6.90 | 6.83 | (unreliable onset) | J2 233 | 9 % |
| 1.0 mm/s | 6.82 | 6.75 | 0.18 mm | J2 230 | 9 % |
| 1.5 mm/s | 6.77 | 6.66 | 0.29 mm | J3 260 | 10 % |
| 2.0 mm/s | 6.74 | 6.53 | 0.32 mm | J2 285 | 11 % |
| 3.0 mm/s | 6.66 | 6.39 | 0.41 mm | J2 305 | 12 % |

- Contact height repeated within about 0.25 mm at this spot (trip Z 6.66 to 6.90), with the trip creeping lower as speed rises because the detector needs a fixed load to trip and the arm travels further in the detection delay.
- Load rises slowly with speed: about 1 % of rated per 0.5 mm/s in this range. 3 mm/s was the highest tried (the script's cap); nothing here suggests overload, but faster has not been tested.
- "First sign of contact" at 60 counts was noise at 0.5 mm/s (spread 22); 100 counts gave consistent onsets.
- Interpretation (mine): a torque touch against a rigid surface works for finding a surface to a few tenths of a millimetre, as long as it is a slow descent compared against free air learned in the same move. It is not a substitute for electrical wire-touch sensing for weld seams.
- The pendant's running screen shows "40.7 % speed" on start. Photo (`photos\2026-11-13 auto speed override 40.7.jpg`): it is the **automatic-mode speed override**, the same number as the badge in the top bar, set by a 0.1 to 100 % slider ("current Speed Setting 40.7 %", plus a jog "click speed" of 0.1 %, add/clear/save speed buttons). A separate "Speed En V" checkbox next to it was unticked. Not set by me (no `modifyGSPD` sent). Its effect on our moves is inferred, not tested: the action-51 mm/s moves came out at the requested speed, so they appear not to be scaled by it; the percent-speed moves (joint moves, `speed` field) probably are. Left at 40.7 % as a cap on percent-speed moves.

### Correction: the touches ran at about 55 % of the requested speed

Measured from the descent in the touch logs (free-air part): asked 1.0, 1.5, 2.0, 3.0, 3.0 mm/s, measured 0.56, 0.83, 1.11, 1.66, 1.67 mm/s, a steady 55 %. So the "3 mm/s" touch was really about 1.7 mm/s, and the touch table above should be read with that in mind. The earlier speed test, one long straight line per move, hit 99 %. My explanation, not yet proven: very short streamed pieces (0.1 to 0.45 mm, about 0.15 s each) never reach cruise; it is not the 40.7 % override, which would give 41 %.

### Free-air torque sweep (2026-11-13, from about 15:56)

- User request: torque from minimum to maximum speed in 10 steps, on a circle and a square in the air, at mid reach, near full extension and near the base. `tools\borunte_sweep.py`: location at a given radius on the arm's current azimuth (-107.1 degrees), flange Z 150, current tool orientation kept; circle radius 50 mm (72 blended pieces), square 100 mm (exact corners); 10 speeds geometric from 10 to 250 mm/s (250 mm/s chosen as the cap: the usual reduced-speed limit for people near a robot); logs angle and torque of every joint each poll to `sweep_<name>_<time>.json`, and reports the 90th-percentile measured speed.
- First attempt at mid reach (464 mm): the 10 mm/s circle measured 10.0 mm/s, then the **watch tripped on J6** (steady, 292 against 280) with the wrist turning continuously. The sweep stopped, as designed.
- Changed: the sweep now opens the watch's expected-contact window with limits rest 260, steady 600, transient 2800 for each run (watch still armed); it no longer restarts the program itself, so after a watch trip a person must press START.
- All the logs (sweep, impact, write, teach, probe, surface) are files in `tools\`, on this PC only.

**Mid reach** (`sweep_mid_20261113-160226.json`; centre 464 mm out at azimuth -113.3, Z 150, orientation U -180, V -17.9, W 89.4; circle in 72 pieces): complete, no watch trips at the raised limits.
- **Remote-instruction throughput cap: about 7 instructions per second (about 0.15 s each).** The 72-piece circle (4.4 mm pieces) topped out at 32.9 mm/s however fast it was asked to go (asked 10, 14, 20, 29, 42, 60, 86, 122, 175, 250 mm/s; measured 10.0, 12.9, 14.5, 16.4, 18.4, 20.8, 23.0, 26.2, 29.4, 32.9). This is also why the streamed touches ran at 55 %. Curved paths fed as short lines are capped near piece length x 7 per second; faster curves need longer pieces or the arc instruction (action 17, untested).
- The square's 100 mm sides reached the asked speed up to 122 mm/s, then 165.5 and 204.3 at the top two steps (sides too short to reach full speed between exact-stop corners).
- Peak torques barely changed on the circle (J2 926 to 951). On the square they rose with speed: J1 384 to 725, J3 723 to 1,288, J5 300 to 401; J2 stayed about 950 to 990.
- Replaying the normal watch limits on the logs: the steady check is worst at the **slowest** speeds (294 at 10 mm/s on the circle, 261 on the square, falling to about 115 at 60 to 120 mm/s): stick-slip friction at low joint speed. The transient check grows with speed (circle about 330; square 370 at 10 mm/s to 642 at 204 mm/s), well under its 1,400 limit. Rest never triggered.

**Near the base** (`sweep_near_20261113-161008.json`; 300 mm out, Z 150; circle in 24 pieces):
- With the mid-reach orientation the wrist sat at J5 -10 at the first circle point and the sweep's J5 guard stopped it (no alarm). Restarted from the PC (the stop was the script's own geometric guard, not the watch), tilted the wrist to J5 -45 with a joint move (orientation became U -163.5, V -50.4, W 83.8), and reran at azimuth -124.7. Complete, no trips; min |J5| 38.5.
- 24-piece circle (13 mm pieces): measured 10.0 up to 29.1, then 38.3, 43.2, 48.2, 54.9, 61.7, 69.0 mm/s. Square as before: 122.0, 167.9, 206.1 at the top.
- Peak torques: J2 about 815 to 860 throughout; J1 402 to 621 (circle) and 415 to 869 (square); J3 456 to 531 (circle), 515 to 859 (square).
- Normal-limit replay: steady 206 to 242 at 10 mm/s falling to about 100 at speed; transient up to 587 at 206 mm/s. All runs under the normal limits.

### Extended-reach sweep and the first touch circle (2026-11-13, about 16:18 to 16:26)

User: base is about 1 m from the left wall and about 700 mm from the back wall; extended test toward the left is fine.

**Far** (`sweep_far_20261113-161825.json`; 560 mm out at azimuth -90, toward the table's left end, Z 250; orientation U -163.5, V -50.4, W 83.8; 24-piece circle): complete, no trips; J5 stayed about -85 to -101. Circle top speeds as at near reach (69 mm/s at the top step); square 121.8, 165.8, 200.6 at the top three steps. Highest loads of the three locations: J2 about 1,100 to 1,240, J3 899 to 1,144 (circle) and 906 to 1,496 (square, 58 % of rated at 200 mm/s). Normal-limit replay: steady 253 at 10 mm/s falling to about 115 to 135 at speed; transient 607 to 813, higher than at the other two locations but under 1,400.

Summary of the three sweeps for the watch: the steady check needs a higher limit at low speed (about 300 below 20 mm/s) and can be much tighter at speed (about 150 above 40 mm/s); the transient check could come down from 1,400 to about 1,000 everywhere tested. Not yet applied.

**Touch circle** (`tools\borunte_touchcircle.py`, user request: touch the table at 10 points around a circle, moving as fast as possible to about 2 mm above it). Flange over X -137, Y -444 at Z 120 with J5 -68.9; circle radius 60 mm.
- Point 1 (X -77, Y -444): slow touch from Z 60, contact tripped at **Z 30.14** after 55.7 s; peak load 206 (8 %) on J3; program restarted from the PC.
- Point 2 (36 degrees round, X -88.5, Y -408.7): travel, fast approach to Z 32.64, slow touch down to Z 24.1: **no contact** within 8.5 mm; the script stopped. No alarm, no watch trip; arm left at Z 70 above the centre.
- Point 1 is doubtful. With the flange tilted 50 degrees the rim should reach about 15 mm lower than at the 18-degree tilt (contact 6.8 there), predicting contact near Z 21. Either something other than the table (an object on it, or another part of the wrist) was touched at point 1, or the free-air torque drifted by more than 150 counts over the 30 mm descent and it was a false trip. The per-touch torque record was not saved; `borunte_touchcircle.py` now saves it.

**Touch circle, second run (16:31, `touchcircle_20261113-163139.json`): worked.** User asked for a quick short rerun. Point 1 started at Z 34 (short slow descent).

| Point | Contact Z | Predicted | Error | Peak load (% rated) |
|---|---|---|---|---|
| 1 | 21.03 | (first) | | 8 % J3 |
| 2 | 20.92 | 21.03 | -0.12 | 9 % J5 |
| 3 | 20.63 | 20.92 | -0.28 | 11 % J5 |
| 4 | 20.57 | 20.29 | +0.28 | 8 % J2 |
| 5 | 20.33 | 20.53 | -0.20 | 11 % J6 |
| 6 | 20.52 | 20.36 | +0.15 | 13 % J6 |
| 7 | 20.75 | 20.64 | +0.10 | 8 % J3 |
| 8 | 21.05 | 20.93 | +0.12 | 9 % J5 |
| 9 | 21.15 | 21.17 | -0.02 | 10 % J3 |
| 10 | 21.20 | 21.20 | -0.00 | 12 % J6 |

- **10 contacts in 108 s (10.8 s per point); plane residuals all within ±0.10 mm.** Plane slope +4.69 mm/m along X and -4.56 mm/m along Y (table and/or base tilt, about 6.5 mm/m overall). No alarms, no watch trips.
- Point 1 at Z 21.03 matches the geometric prediction for the 50-degree tilt, so **the first run's Z 30.14 at point 1 was a false trip**, most likely the free-air torque drifting more than 150 counts during a 30 mm, 55 s slow descent. Lesson: keep slow touch descents short (a few mm); approach fast to a few mm above the expected surface first.
- Every touch is the same speed and direction, so any constant overtravel cancels out of the relative heights; the absolute heights carry a small constant offset (about 0.1 to 0.2 mm at this speed) from the detection delay.
- Time per point is dominated by the slow touch (about 6 s at the real 0.55 mm/s plus 1.5 s of free-air learning). With predictions this good (within 0.3 mm after point 3), a 1 mm gap and a faster touch could roughly halve it. Not tried.

### Watch limits set from the sweep data (2026-11-13, about 16:40)

- Replayed the steady check on every sweep sample, binned by each judged joint's own speed: worst deviation 289 at 0.5 to 1 deg/s, 188 at 1 to 2, then 130 or less at every speed from 2 to 40 deg/s.
- `borunte_guard.py` now: rest 130 (unchanged); **steady 170 for a joint turning at 2.5 deg/s or faster, scaled up smoothly to 2.12x (360) at 0.5 deg/s** (`steady_factor`); **transient 1,000** (was 1,400; worst seen 813). Trip records now include the raw deviation. Backup of the previous version in the session scratchpad.
- Replay of all sweep runs with the new limits: no run would trip (worst steady 142 after scaling, transient 813). Watch restarted armed with these limits.
- **All of today's torque numbers are with a bare flange (no tool, no added weight)**, as the user pointed out. A torch, clutch and bracket (3 to 4 kg estimated) will raise the holding torque on J2, J3 and J5 and the accelerating torques on every joint, so the sweep limits must be re-measured with the real tool fitted (rerun `borunte_sweep.py` at the same three locations), and the controller's own tool-load setting should be filled in. The touch detector learns free air in each move, so it adapts by itself.
- Compared with before: about 1.6 times more sensitive to a push on a joint moving at working speed, and more tolerant of slow crawling joints, which caused most of today's false trips. Not yet tested against a deliberate push.

### Arc instruction (AddRCC action 17) tested (2026-11-13, about 16:50 to 17:00)

`tools\borunte_arc_test.py`, 100 mm circle (centre X -137, Y -444, r 50) at flange Z 150, orientation U -163.5, V -50.4, W 0. Logs `arc_test_*.json`.

**Fields:** `m0..m5` = a point on the arc between start and end (the "middle" point), `m0_p..m5_p` = the end pose; start = where the arm is. Swapping them made the arc pass through our "end" on the way to our "middle" (the long way round), confirming the reading.

**Quirks found:**
1. **The end tool yaw W is driven to 0 regardless of what is sent.** The first run started at W 83.8 and W fell along the arc; a half circle starting at W 71.5 ended at exactly W 0.00 although 71.51 was sent in both m5 and m5_p. U and V were held. Work at W = 0 for arcs (or find the right field); not resolved.
2. **The first arc of a batch often goes the long way round.** Same command, different results: half circles went +180 or -180; four quarter-circle arcs per circle went -270 then +270 (first arc long way, the rest right) in 7 of 8 runs. **Fix: a short straight lead-in (action 10) in the same `AddRCC` batch before the arcs. With a 5 mm lead-in from inside the circle, 8 of 8 full circles went the right way** at 30, 60, 120 and 250 mm/s (two runs each).
3. The very first run (W changing from 83.8, arm arriving from the circle centre) left the circle by 3 mm inward and rose 2 mm in Z within 20 degrees, and was stopped by the 3 mm check. Not reproduced since; cause unknown (perhaps the degenerate case of the previous point, start and end being in line).
4. After **alarm 221** (`ALARM_ROUTE_REPLAN_ERR`, the swapped-order run, stopped at -135 degrees with J4 about 34 and J6 about 30), the remaining queued arc **ran by itself once the alarm cleared**, moving the arm without a new command (the user had not been asked to press STOP; unclear what cleared it). The arc test, the sweep and the background watch now empty the queue the moment an alarm appears.
5. `clearAlarm` from the PC replied `["clearAlarm", "err", "Wrong cmdData size!"]` with no arguments; the right form is unknown.

**Performance with the lead-in, measured on the circle itself (lead-in excluded):**

| Speed asked | Measured top | Time for lead-in + circle | Max off circle | RMS | Slowest at arc joins |
|---|---|---|---|---|---|
| 30 mm/s | 30.0 | 11.7 s | 0.02 mm | 0.00 | 28 |
| 60 mm/s | 60.0 | 6.2 s | 0.06 mm | 0.01 | 54 to 57 |
| 120 mm/s | 120.0 | 3.5 s | 0.24 mm | 0.08 | 103 to 113 |
| 250 mm/s | 227 | 2.1 s | 0.77 mm | 0.35 (mean -0.22, i.e. cutting slightly inside) | 208 to 221 |

So arcs remove the 7-instructions-per-second cap: a 100 mm circle at 120 mm/s is round to 0.24 mm, against a 33 mm/s ceiling for the same circle as 72 straight pieces. Z held within 0.01 mm throughout.

Lesson: the home pose this arm was delivered in (J4 = J5 = J6 = 0) is singular. Do not run straight-line moves through it. Tilt J5 to a working angle first (a joint move), and keep weld poses well away from J5 = 0.

Not yet tried: outputs, stop-on-input, curves (action 17), `rewriteData`, `startButton`, `clearAlarm`. Blending at a corner (a change of direction) has not been tried either; the streaming test was a straight line.

## Welding functions already in the controller

From Borunte's manual, chapters 8.5 and 8.6:

- **Welder link.** Two paths are documented: an RS485 analog module (example: Megmeet Ehave CM350) and a digital CAN link at 125 kbps (Megmeet Artsen series, the only digital make listed). Both use the cabinet's CAN1 RJ45 port; RS485-1 is on pins 4/5/6 and RS485-2 on pins 7/8/6.
- **Arc sequencing.** Pre-gas and post-gas times, arc-established detection, arc-loss detection with return to the break point, anti-stick, crater fill, torch collision input.
- **Parameter files.** Ten weld parameter files (0 to 9), selected per weld in the program.
- **Weave.** Z-shaped, circular and sinusoidal, with frequency, amplitude, left and right dwell.
- **Stitch welding.** By time or distance.
- **Multi-layer multi-bead.** Teach the root path once, then define up to 100 beads per file, each with its own current, voltage, speed, weave, an XYZ offset and a gun-angle offset.
- **External axes.** Axis 7 and 8 modules for a positioner, with a three-point calibration per axis. The manual cites 1.8 kW per module.
- **Tool calibration.** Six-point and 23-point TCP routines.

Not found in these chapters: laser seam tracking, through-arc tracking, wire touch sensing.

## Ways for a PC to talk to it

- **Program files.** Programs are JSON action lists, imported and exported by USB from the pendant. RoboDK has a BRTIRUS 0707A model and a Borunte post-processor.
- **Vision interface.** In the pendant under Programming, Action Menu, Vision and Remote. The robot sends a "photo" request as JSON; the PC answers with an `AddPoints` message carrying X, Y, Z, U, V and angle for each point. The program waits for that data and moves to it. Data source name: `www.hc-system.com.cam`.
- **Remote command protocol.** JSON over TCP on the Monitor port. Read from the manual on 2026-11-13; see the next section.
- **Modbus TCP (register map not read).** Port 502. The register map is in a separate Borunte manual, "Modbus TCP Communication Protocol V1.1", which has not been obtained.

## Remote protocol, from the manual

Source: `manuals\borunte_remote_communication_protocol_manual_v1_0_2023_8_1_en.pdf` (reseller copy from model-r.ru; extracted text is the `.txt` beside it). Nothing here has been tried on this robot yet.

**Setup.** Pendant: Stop Mode, Product Settings, Communication Configuration, Host Network Settings (needs the super administrator login). Enable the network, leave the robot as server, port 9760 for the JSON protocol, 502 for Modbus. PC and robot must be on the same subnet. The manual warns that CAN1 and CAN2 are not network ports.

**Framing.** Each message is one JSON object in ASCII. `packID` is echoed in the reply; leave it out and there is no reply. Three `dsID` values:

| dsID | Purpose |
|---|---|
| `www.hc-system.com.RemoteMonitor` | Status queries and simple commands |
| `www.hc-system.com.HCRemoteCommand` | Motion and I/O instructions queued from the PC (`AddRCC`) |
| `www.hc-system.com.cam` | Vision: `photo` request and `AddPoints` reply |

**Queries** (`reqType: query`, list in `queryAddr`): `version`, `curMode`, `axis-0..7` (joint positions), `world-0..7` (X, Y, Z, U, V, W), `isMoving`, `curAlarm`, `input-n`, `output-n`, `M-n`, `curTorque-n`, `curSpeed-n`, `origin`, `toolCoord`, `RemoteCmdLen` (remote instructions still queued), `Addr-800..900` (general data addresses), counters.

**Commands** (`reqType: command`, list in `cmdData`): `startButton`, `stopButton`, `actionStop`, `actionPause`, `actionSingleCycle`, `clearAlarm`, `clearAlarmContinue`, `modifyGSPD` (global speed), `modifyOutput`, `modifyCounter`, `modifyAccDec`, `switchTool`, `modifyTool` (values times 1000), `switchCoordinate`, `rewriteData` and `rewriteDataList` (write the general addresses 800 to 900).

**Queued instructions** (`reqType: AddRCC`, array in `instructions`; `emptyList` 1 clears the queue first, 0 appends; `oneshot` 1 deletes the instruction after it runs):

| action | Meaning | Main fields |
|---|---|---|
| 4 | Free path (joint move) | `m0..m7`, `ckStatus` axis mask (0x3F for six axes), `speed` %, `delay`, `smooth` 0 to 9 |
| 10 | Straight line in pose | same, plus `tool`, `coord` |
| 17 | Curve in pose | same, plus end point `m0_p..m7_p` |
| 51 | Use physical speed | `isUse`, `speed` (the example gives 1234 as 1.234 m/s) |
| 52 | Stop the move when an input changes | `isUse`, `ioNumber` 0 to 31, `io_status` |
| 100 | Wait for input or pure delay | `type`, `point`, `io_status`, `limit`, `isUnlimit` |
| 200 / 204 | Set an output | `type`, `point`, `io_status`, `delay` |
| 800 | Switch workbench | `cnt_id` |

**Heartbeat.** Optional. Once started it must repeat at least every 10 s or the controller alarms. The field is spelled `heartbreak`.

**Version notes.** Features are tagged with pendant versions ("206 master F1", "207beta25", "207beta91"). Reply format changed at 2.0.2.1 / 1.6.4. `curMold`, `switchMold` and `curAccount` are not supported on the mainboard network port.

**What the manual does not say.**
- How many instructions the queue holds, and whether appended moves blend into a move already running.
- Which robot mode (manual, auto) is needed for queued instructions to execute.
- Anything about welding: no arc-on, weave or weld-file instruction exists in this protocol. Arc control from the PC would have to go through an output, or through a taught program.
- The scaling of values written with `rewriteData` (the example writes "10123", which looks like thousandths).

## Open questions

1. How version HC-QC-RX-7.8.07-master-F2.4.1 maps onto the manual's feature tags ("206 master F1", "207beta91"); each tagged feature needs trying.
2. Pinout of the I/O OUTPUT connector, and how many of the 32 inputs and 32 outputs it carries.
3. Which welding power source will be used, and whether it takes 0 to 10 V analog commands.
4. Whether appended AddRCC moves blend into a running move (the manual allows appending with `emptyList` 0 but does not describe the motion), which decides if mid-weld correction is possible or only scan-then-weld.
5. Whether a taught program can read the general addresses 800 to 900 as points or offsets, so the PC can shift a taught weld path while keeping the built-in weave and multi-pass functions.

## Sources

- [Borunte manual 8.5, welding process](https://www.borunte.net/info/borunte-robot-instructions-chapter8-operation-74067495.html)
- [Borunte manual 8.6, multi-layer multi-bead](https://www.borunte.net/info/borunte-robot-instructions-chapter8-operation-74096066.html)
- [Borunte manual 8.4, follow process and vision data](https://www.borunte.net/info/borunte-robot-instructions-chapter8-74038501.html)
- [Borunte HC manual, board port definitions](https://www.borunte.net/info/borunte-industrial-robot-english-hc-instructi-61741020.html)
- [Borunte Remote Communication Protocol Manual V1.0 (reseller copy)](https://www.model-r.ru/docs/borunte_remote_communication_protocol_manual_modbus_tcp_v1_0_2023_8_1_en.pdf)
- [RoboDK forum, Borunte program format](https://robodk.com/forum/Thread-Borunte-Robot-Arm-Project-setup?pid=18669)
- [RoboDK robot library, BRTIRUS 0707A](https://robodk.com/robot/BORUNTE/BRTIRUS-0707A-v21)
- [Reseller spec listing](https://www.epower.co.th/en/product/58963-80536/borunte-brtirus0707a-efficient-six-axis-versatile-robot)
