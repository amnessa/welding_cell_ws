# Hand measurements at the pen's dots: where to measure, and what happens to the numbers

*Written 2026-11-27. The pen's contact tells how wrong the registration is on the surface it
touched. It cannot tell how far the other part of the joint really is, and it cannot see a
standing part's lean. A ruler and an angle gauge close both. The numbers are for evaluation
only: nothing here goes back into the pipeline.*

*2026-12-03: the sheet is OPTIONAL. The user decided not to fill it for the view study: tacks
come on opposite sides of a part, and two touches on opposite sides give the part's error across
the seam by themselves (half the difference of their two distances from the part; the pen length
drops out). `multiview_view_study.py` reports that as "opposite pairs". What only the sheet
would add is a standing part's lean, which the multi-view measures and which matters little for
the seam's position.*

## When

After a marking run in `stroke_mode:=dot`, before anything on the table is touched or moved.
One marking run per sheet (a second run's dots would cover the first's).

## Steps

1. Make the sheet for the run:
   `python scripts/hand_sheet.py make <save_dir>/marks_history/tack_marks_<stamp>.json`
   It writes `tack_marks_<stamp>_hand.json` beside the record, one entry per dot, in the
   order the robot made them. It shows no number of the registration, on purpose.
2. Measure each dot (table below) and type the values into the sheet.
3. `python scripts/hand_sheet.py report <the same record>` prints each error and, per part,
   the shift, the turn about the vertical and the tilt that explain them, each with a ±.
4. `scripts/multiview_view_study.py <capture> --marks <the same record>` finds the filled
   sheet by itself. It prints the same distances and angles for the SAVED pose (one view,
   before the multi-view) and for the multi-view result of all views, then scores every view
   subset on both parts of the joint at every dot.

## What to measure at each dot

| field | what | how | resolution to aim for |
|---|---|---|---|
| `dot_is_on` | the part the dot sits on | one of the two names listed under `parts`; `"root"` when the dot is in the corner and touches both | |
| `to_root_mm` | from the **centre** of the dot to the **seam root** (the line where the two parts meet), **along the surface the dot is on, square to the seam** | dot on the plate: caliper flat on the plate, from the wall's foot to the dot centre. Dot on the wall: from the plate up along the wall to the dot centre. `0` for a dot in the root | 0.2 mm; measure to both edges of the dot and take the middle |
| `open_angle_deg` | the angle of the joint on the side the pen stood | zero the angle gauge on one part beside the dot, lay it on the other part, square to the seam. 90 for a square corner | 0.1° |
| `note` | anything odd | a smeared dot, a dot on an edge | |

Leave `null` what was not measured. An entry may hold the ruler reading only, the angle only,
or both.

## What each reading gives

- **A dot on the plate, with its distance to the wall's foot**: the plate's height there
  (from the contact) and the wall's real position (from the ruler), also when the wall is
  farther away than registered, which the contact alone cannot see.
- **A dot on the wall, with its height above the plate**: the wall's position (contact) and
  the plate's height (ruler).
- **Two dots on one straight wall**, as far apart as the seam allows: the part's turn about
  the vertical. One dot in the middle of each wall gives the shift but not the turn.
- **The angle gauge** on two sides that are square to each other: the standing part's lean,
  which no dot at the root can see.
- A round tube's spin is not measured and does not matter for the seam.

## How good it is

The dot is where the pen tip really was; the record holds where the robot's TCP was. The
difference between the two is the pen tip's own error (0.6–1.1 mm to the side on
2026-11-27, `notebooks/tcp_check.json`), and it is the floor of everything measured this
way. Do the TCP check of the day before a measured run, and keep its result with the run.
