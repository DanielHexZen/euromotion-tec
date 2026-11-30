# Course survey — Jardín de las Carreras

Input for `tools/course_jardin.yaml` (spec §7.18.5, OQ-3) and the open field items F-1 … F-15 of the
Technical Reference (§ open items). Two parts on the same day: the **tape survey** (the numbers the
course table needs) and a **drive log** (shape and headings, D-92). The tape survey is authoritative;
the drive log is a cross-check and a sketch.

## Kit

- 30 m tape, 5 m tape, carpenter's square, chalk, phone (photos with the tape in the frame)
- this sheet printed, pen; laptop with USB cable, vehicle charged, firmware with D-92 (`POSE` lines)

## 1. Reference frame

1. Mark the **start point** with chalk (cross) and the **start heading** with a 1 m chalk line along
   the path. This defines the course frame: origin at the cross, x along the line, y to the left.
2. Photograph both with the tape in the frame.

| Item | Value |
|---|---|
| Start point description (fixed features nearby, distances to two of them) | |
| Start heading: direction of travel, fixed feature it points at | |

## 2. Field items

Priority: **B** blocking, **H** high, **M** medium (Technical Reference).

| # | Prio | Measure | Value / notes |
|---|---|---|---|
| F-7 | B | Length of every stretch **without** edge or landmark on the right, especially the last stretch before each waypoint (m, from–to) | |
| F-11 | H | Total circuit length; length of every leg (start, corners, waypoints) | |
| F-12 | H | Heading of every leg: angle at every corner (square + tape: 3-4-5 triangle, or offsets) | |
| F-10 | M | Waste bins: for each, leg, distance along the leg from its start, distance of the face from the path edge, face length, face from/to height (bottom ≈ 150 mm, top ≈ 1 m) | |
| F-8 | B | Benches/tables: position ±5 cm (two tape distances to two fixed points), face direction ±0.5° | |
| F-9 | H | Posts: position (as F-8), diameter | |
| F-4 | H | Edging: height above the paving, constant or not, flush or proud; grass height above the paving at the edge | |
| F-5 | H | Narrowest path width (where) | |
| F-6 | M | Residual width beside furniture (where) | |
| F-1 | B | Ramp lip height | |
| F-2 | H | Ramp gradient (rise over 1 m) | |
| F-3 | H | Sidewalk width at the ramp entry | |
| F-13 | H | Steps: height, position, crossed or not | |
| F-14 | M | Surface per leg (paving, concrete, edging type) | |
| F-15 | L | Radio: where echoes go missing (note the place during the drive) | |
| — | — | Waypoints 1–3: position (as F-8), what marks them | |

Trilateration for F-8/F-9/F-10 and waypoints: measure each point from **two** fixed points whose
positions are known (start cross, a corner already measured) and note both distances; a third
distance is the check.

## 3. Drive log (D-92)

1. Laptop on USB, `screen -L -Logfile tools/data/<date>/track.log /dev/cu.usbmodem* 115200`.
   USB, not the radio: status and `POSE` together are ≈ 130 bytes every 250 ms, more than the
   128-byte radio TX buffer takes at once, so the radio drops `POSE` lines when the status line is long.
2. Vehicle on the start cross, aligned with the chalk line. `P637=1`, then `a` (auto-print on:
   status and `POSE` every 250 ms), then the note `#START`.
3. Drive with `V<mm/s>`, `D<mm>` and `W<deg>` along the path line, walking beside the vehicle.
   Type a note at every feature, **always with a leading `#`**: `#WP1`, `#WP2`, `#WP3`, `#bin`,
   `#bench`, `#post`, `#ramp`, `#step`, `#corner`. The console answers `ERR unknown`; that is
   intended. Without the `#` a note can be a command (`WP1` is read as `W`, `RUN` starts AUTO,
   `post` and `ramp` are harmless only by luck).
4. At the end drive back onto the start cross and type `#END`; the distance of the last pose from
   the origin is the drift of the drive.
5. Evaluate: `python3 tools/track_plot.py tools/data/<date>/track.log --out tools/data/<date>/track.png`
   (leg list, notes in the course frame, YAML `legs:` lines, plot; needs matplotlib).

Expect about 1–2 m drift over the circuit (encoders + gyro, no aiding in `BENCH`): good for shape,
headings and the order of features, not for landmark positions.
