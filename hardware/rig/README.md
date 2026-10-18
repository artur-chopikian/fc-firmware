# Test gimbal

A three-axis bench gimbal for the Angel30 (3", 149 mm wheelbase, ~362 g), after the
[CircuitDigest mini-drone rig](https://circuitdigest.com/tutorial/how-to-build-testing-rigs-for-mini-drones),
redrawn larger and stiffer. That rig's mid ring is ~218 mm across; this drone reaches 113 mm from its centre to a prop
tip, so it needs a mid ring of at least 250 mm inside.

`rig.scad` is parametric: every size is a variable at the top. Open it in OpenSCAD and press F5 to see the assembly;
`make rig` exports one STL per part to `stl/`.

Checked in OpenSCAD for collisions at 0–270° on each axis: mid ring against outer ring (roll), holder against mid
ring (pitch), the props against the mid ring and the holder, outer ring against the base (yaw).

## Print

PETG preferred, 4 perimeters, 30–40 % infill, rings flat on the bed. The largest part is 217 mm, so a 220 mm bed
takes it straight; the holder (247 × 50 mm) goes diagonally.

| Part | Count | Size, mm |
|------|------:|---------|
| `outer_ring_pivot` — roll bearing seat | 2 | 217 × 53 × 16 |
| `outer_ring_top` | 1 | 217 × 53 × 12 |
| `outer_ring_bottom` — yaw block | 1 | 217 × 61 × 30 |
| `mid_ring_pin` — roll bolt and nut | 2 | 196 × 49 × 16 |
| `mid_ring_bearing` — pitch bearing seat | 2 | 196 × 49 × 16 |
| `holder` | 1 | 247 × 50 × 33 |
| `base` — the foot: yaw post on a strip for a clamp | 1 | 140 × 60 × 33 |
| `outer_splice` | 8 | 64 × 15 × 4 |
| `mid_splice` | 8 | 58 × 15 × 4 |
| `collar` — spacer, M3 | 4 | Ø5.5 × 11 |

Each ring is four quarters joined at 45° + k·90°, a splice plate on both faces of every joint.

## Hardware

| Item | Count | Where |
|------|------:|-------|
| 623ZZ bearing, 3 × 10 × 4 | 4 | roll and pitch pivots |
| 608ZZ bearing, 8 × 22 × 7 | 1 | yaw, in the base |
| M3 × 30 + nut | 2 | roll pivots |
| M3 × 35 + nut | 2 | pitch pivots |
| M3 × 25 + nut | 32 | splices: 8 joints × 4 |
| M8 × 30 + nut + washer | 1 | yaw; the washer is the collar on the inner race |
| Velcro strap, 25 mm | 2 | drone to the holder |
| zip ties, ≤ 3.6 mm | a few | locking an axis |
| clamp (струбцина), ≥ 60 mm opening | 1 | the foot to the table edge |
| or wood screws, Ø4 | 4 | the foot to a board, instead of the clamp |

Not checked: that 623ZZ are easy to buy here. They are the common 3D-printer idler bearing; 603ZZ (3 × 9 × 5)
would need the seat changed (`brg_d`, `brg_w`).

## Assembly notes

- A pivot: the bearing presses into the outer member's seat, open to the outside. The bolt goes in from outside,
  through the bearing's inner race, the collar and the inner member, into its nut. Tightened, it clamps the inner
  race between the bolt head and the collar, so only the bearing turns
- The yaw bolt goes up from under the base, through the 608 and the washer, into the nut trapped inside the outer
  ring's bottom block
- **Centre of mass on the axes.** `drop` (20 mm) is how far the holder plate sits below the pitch axis: it must equal
  the drone's CoM height above its frame bottom, battery on. Balance it: a correct drone stays where it is put on
  pitch and roll. Off, the gimbal tips on its own and I has to hold it up
- **Locking axes for single-axis tuning.** Each pivot has zip-tie holes either side of it on both members; a tie
  through both stops that axis. For roll alone, lock pitch and yaw
- Clamp the foot's free end to the table edge, or screw it down: the gimbal stands ~350 mm tall on a 60 mm strip
  and will not stand on its own
