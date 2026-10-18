# Test gimbal

A three-axis bench gimbal for the Angel30 (3", 149 mm wheelbase, ~362 g), after the
[CircuitDigest mini-drone rig](https://circuitdigest.com/tutorial/how-to-build-testing-rigs-for-mini-drones),
redrawn larger and stiffer. That rig's mid ring is ~218 mm across; this drone measures ~230 mm prop tip to prop tip,
and may be slid ±10 mm fore and aft to balance it, so the mid ring is 266 mm inside.

`rig.scad` is parametric: every size is a variable at the top. Open it in OpenSCAD and press F5 to see the assembly;
`make rig` exports one STL per part to `stl/`.

Mid ring 266 mm inside, outer ring 330 mm outside, ~370 mm tall on its foot. What was checked is at the end.

## Print

**First print the two tests**, and fit the real hardware to them. Every printer prints holes a little differently,
so the press fits are measured on this printer, not guessed.

1. `fit_test` (116 × 138 × 8 mm): labelled rows, columns 0–3 going up by 0.1 mm —
   `623` seats 9.9–10.2, `M3` holes 3.2–3.5, `N3` M3 nut traps 5.6–5.9 across flats, `M8` holes 8.3–8.6,
   `N8` M8 nut traps 13.1–13.4, `608` seats 22.0–22.3. Pick the smallest seat a bearing presses into by thumb
   without a hammer, the smallest hole a screw passes freely, the smallest trap a nut drops into. Set `brg_d`,
   `m3`, `m3_nut`, `m8`, `m8_nut`, `yaw_d` in `rig.scad` and run `make rig`
2. `pivot_test` (two blocks, 27 × 22 × 16 mm), printed after step 1 with the chosen sizes, with one `shim` and one
   `collar_pitch`: assemble a real pivot — M3 × 35, shim (step to the bearing), 623 in the seat, collar (step to the
   bearing), inner block, nut. Tightened, it must turn freely with no play. If it does, all eight pivots will

PETG preferred, 4 perimeters, 30–40 % infill, rings flat on the bed, 0.4 mm nozzle. The outer ring quarters are
233 mm long: diagonally on a 220 mm bed (they need ~211 mm of diagonal room), straight on 240 mm or more. The holder
(260 × 44 mm) needs ~215 mm diagonally — tight on a 220 mm bed. ~620 cm³ solid, roughly 470 g at those settings —
the slicer will say exactly.

| Part | Count | Size, mm |
|------|------:|---------|
| `outer_ring_pivot` — roll bearing seat | 2 | 233 × 57 × 16 |
| `outer_ring_top` | 1 | 233 × 57 × 12 |
| `outer_ring_bottom` — yaw block | 1 | 233 × 65 × 30 |
| `mid_ring_pin` — roll screw and nut | 2 | 205 × 51 × 16 |
| `mid_ring_bearing` — pitch bearing seat | 2 | 205 × 51 × 16 |
| `holder` | 1 | 260 × 44 × 51 |
| `spacer_5` — under the frame, to set the CoM height | 4 | 44 × 80 × 5 |
| `spacer_2` | 3 | 44 × 80 × 2 |
| `base` — the foot: yaw post on a strip for a clamp | 1 | 140 × 60 × 33 |
| `outer_splice` | 8 | 69 × 15 × 4 |
| `mid_splice` | 8 | 60 × 15 × 4 |
| `collar_roll`, step up | 2 | Ø6.5 × 16 |
| `collar_pitch`, step up | 2 | Ø6.5 × 11 |
| `shim` — under each pivot screw head | 4 (+2 spare) | Ø7 × 2 |
| `yaw_spacer` — either side of the 608 | 2 | Ø15 × 2.5 |
| `fit_test` — first | 1 | 116 × 138 × 8 |
| `pivot_test` — second, with a `shim` and a `collar_pitch` | 1 | 27 × 22 × 16 |

Each ring is four quarters joined at 45° + k·90°, a splice plate on both faces of every joint.

## Hardware

Everything is on epicentrk.ua (checked 2026-10-18; "marketplace" is a third-party seller there). Pan-head DIN 7985
screws everywhere M3 is called for; no washers — the printed shims and spacers take their place.

| Item | Need | Buy | ₴ |
|------|-----:|-----|--:|
| 623 bearing, 3 × 10 × 4 | 4 | [CX 623 2RS](https://epicentrk.ua/ua/shop/mplc-pidsipnik-cx-623-2rs-p480-1edac418-3ac8-69e6-b29c-754453cae729.html), marketplace, 30 each | 120 |
| 608ZZ bearing, 8 × 22 × 7 | 1 | [EXL 608 ZZ](https://epicentrk.ua/ua/shop/pidshypnyk-radialnyi-kulkovyi-608-zz.html) | 10 |
| M3 × 25 — splices, 8 joints × 4 | 32 | [DIN 7985, 25 pcs](https://epicentrk.ua/ua/shop/vint-metricheskiy-din-7985-3x25-mm-25-sht-expert-fix.html) × 2 | 56 |
| M3 × 35 — the four pivots | 4 | [DIN 7985, 20 pcs](https://epicentrk.ua/ua/shop/vint-metricheskiy-tsb-din7985-3x35-mm-20-sht-expert-fix.html) | 28 |
| M3 nut | 36 | [DIN 934, 130 pcs](https://epicentrk.ua/ua/shop/gayka-shestigrannaya-m3-130-sht-expert-fix.html) | 34 |
| M8 × 30 — yaw | 1 | [DIN 912, 6 pcs](https://epicentrk.ua/ua/shop/bolt-metricheskiy-din-912-8x30-mm-6-sht-expert-fix.html) | 45 |
| M8 nut | 1 | [DIN 934, 12 pcs](https://epicentrk.ua/ua/shop/gayka-shestigrannaya-m8-12-sht-expert-fix.html) | 20 |
| Velcro strap, 25 mm — drone to the holder | 2 | [Vorel 25 × 300, 10 pcs](https://epicentrk.ua/ua/shop/khomut-lypuchka-vorel-25-x-300-mm-10-sht-73843-bilyi.html) | 85 |
| zip ties — locking an axis | a few | [HausMark 2.5 × 150, 100 pcs](https://epicentrk.ua/ua/shop/stiazhka-dlia-kabeliu-hausmark-2-5kh150-mm-100-sht-chornyi.html) | 52 |
| clamp — the foot to the table edge | 1 | [Expert 2301, G-type, 75 mm](https://epicentrk.ua/ua/shop/strubtsina-expert-tools-2301.html) | 100 |
| **Total** | | | **≈ 550** |

The 623 2RS has rubber seals, which drag a little more than shields (ZZ). Fine for a test gimbal; if it feels sticky,
[NSK 623 ZZ](https://epicentrk.ua/ua/shop/mplc-pidsipnik-kul-kovij-nsk-623-zz-3x10x4-mm-ua3d-623zz-1f1492d0-0062-634a-8845-dfbbf6148f3c.html)
is the same size at 103 each.

## Why the shims and collars are stepped

A sealed bearing's seal is fixed to the **outer** ring. Anything that turns with the screw may touch only the inner
ring, or it rubs the seal. Per the SKF catalogue figures (623-2RS1: inner ring 4.8 mm, abutment 4.2–5.1; 608-2RSH:
abutment 10–10.5), a DIN 7985 head (6.0), an M3 washer (7) or an M8 washer (16) would all reach the seal. So every
part on an inner ring ends in a step: 4.8 mm on the 623s, 10.2 mm on the 608. These figures come from a retailer's
copy of the SKF data; CX and EXL bearings are the same standard sizes, but measure an inner ring with a caliper if
one is at hand.

## Assembly

- **A pivot, outside in:** M3 × 35 → shim (step towards the bearing) → bearing inner race → collar (step towards the
  bearing) → inner member → nut in its trap. The bearing presses into the seat on the outer member's outer face.
  Tightened, the inner race is clamped between shim and collar, so only the bearing turns
  - roll (outer ring ↔ mid ring): `collar_roll`, 16 mm; the screw ends 1 mm past the nut, inside the mid ring
  - pitch (mid ring ↔ holder): `collar_pitch`, 11 mm; the nut drops into the slot on top of the holder's end block
- **Yaw, bottom up:** M8 × 30 head → `yaw_spacer` (flange down) → 608 inner race → `yaw_spacer` (flange up) → the
  outer ring's bottom block → the nut, dropped into the deep hex from inside the ring; it rests where the bolt ends
- **Centre of mass on the axes.** The holder plate sits 35 mm below the pitch axis (`drop`), deeper than the drone's
  CoM will be above its frame bottom with the battery on top. Spacers (5 and 2 mm) go under the frame until the CoM
  is on the axis. Find it by letting go of the drone tilted on pitch: tipping further over — CoM above the axis,
  take a spacer out; swinging back like a pendulum — below, add one; staying where it was put — done. Then the
  same fore and aft, by sliding the frame before the straps are pulled tight. A pendulum would level the drone by
  itself and hide what the PID does; a top-heavy drone would fight it
- **The drone on the holder: two Velcro straps** through the plate's and the spacers' slots, around the frame's
  centre. Slide the
  frame fore and aft before the final pull to balance pitch. A thin rubber or anti-slip pad under the frame stops
  it creeping when the PID shakes it. Backup, not drawn yet: the frame's two side tabs line up with the holder's
  arms and could take M3 screws into posts with fore-aft slots — the owner measured ~36 mm between the tab holes,
  by eye; tab height above the bottom plate, thickness and hole size are still to measure before drawing them
- **Locking axes for single-axis tuning.** Each pivot has zip-tie holes either side of it on both members; a tie
  through both stops that axis. For roll alone, lock pitch and yaw
- Clamp the foot's free end to the table edge, or screw it down: the gimbal stands ~360 mm tall on a 60 mm strip
  and will not stand on its own

## Checked in OpenSCAD

- Collisions at 16 angles from 0 to 315° on each axis, with screw heads, shims, nuts and screw tips modelled: mid
  ring against outer ring (roll), holder against mid ring (pitch), outer ring against the foot (yaw)
- The drone against the mid ring and the holder at the same angles, with the measured 115 mm prop reach, the props
  anywhere from 0 to 25 mm above the axis, and the drone slid −10, 0 and +10 mm fore and aft
- Each pivot stack: nothing that turns touches the fixed member; the bearings sit in their seats
- Not checked by any model: how this printer prints holes — that is what `fit_test` is for; the bearings' inner
  ring sizes on the actual CX / EXL parts; the drone's CoM height (`drop`) and the battery; the strength of the
  printed rings under full thrust; whether the slicer wants supports
