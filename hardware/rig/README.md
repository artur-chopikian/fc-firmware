# Test gimbal

A three-axis bench gimbal for the Angel30 (3", 149 mm wheelbase, ~362 g), after the
[CircuitDigest mini-drone rig](https://circuitdigest.com/tutorial/how-to-build-testing-rigs-for-mini-drones),
redrawn larger and stiffer. That rig's mid ring is ~218 mm across; this drone measures ~230 mm prop tip to prop tip,
and may be slid ±10 mm fore and aft to balance it, so the mid ring is 266 mm inside.

`rig.scad` is parametric: every size is a variable at the top. Open it in OpenSCAD and press F5; pick a view in
Window → Customizer (`assembly`, `print_all`, or any single part). `make rig` exports one STL per part to `stl/`.
`make rig-share` packs them for whoever prints into `share/gimbal-print.zip`: each part once, named with how many to
print (`2x_outer_ring_pivot.stl`), in two folders by infill, with notes in Ukrainian.

Mid ring 266 mm inside, outer ring 330 mm outside, ~380 mm tall on its foot. What was checked is at the end.

## Print

**First print the two tests**, and fit the real hardware to them. Every printer prints holes a little differently,
so the press fits are measured on this printer, not guessed.

1. `fit_test` (82 × 86 × 18 mm, ~45 cm³): bars with the holes **lying down**, as the rings print them — a horizontal
   hole comes out smaller than a vertical one. Columns 0–3 go up by 0.1 mm: `623` seats 9.9–10.2, `N3` M3 nut traps
   5.6–5.9 across flats, `M3` holes 3.2–3.5, `N8` M8 nut traps 13.1–13.4, `M8` holes 8.3–8.6; and a plate with three
   `608` seats 22.0–22.2 **standing**, as in the foot. Pick the smallest seat a bearing presses into by thumb
   without a hammer, the smallest hole a screw passes freely, the smallest trap a nut slides into. Set `brg_d`,
   `m3_nut`, `m3`, `m8_nut`, `m8`, `yaw_d` in `rig.scad` and run `make rig`
   **Result, 2026-10-26** (Ender 3 SE, PETG): 608 → 22.2, N8 → 13.2, N3 → 5.8, M8 → 8.3, M3 → 3.4, all set. The 623
   went into none of the seats, not even 10.2 with the sagging top cut away; the seats now have a 45° teardrop top
   that prints without a bridge, and `fit_623` (10.2–10.6) set 623 → 10.2: pressed by thumb, 10.3 falls out
2. `pivot_test` (two blocks, 27 × 22 × 18 mm), printed after step 1 with the chosen sizes, with one `shim` and one
   `collar_pitch`: assemble a real pivot — M3 × 35, shim (step to the bearing), 623 in the seat, collar (step to the
   bearing), inner block, nut. Tightened, it must turn freely with no play. If it does, so will the four ring pivots.
   **Result, 2026-10-30:** turns smoothly once tightened; the slight wobble is the bare 623's own. The short and long
   collars look the same as the nominal one, so they now carry one and two grooves down the side

Printer: Ender 3 SE, 220 × 220 mm bed, 0.4 mm nozzle, PETG. **Every STL is exported lying as it goes on the bed** —
nothing to rotate or support in the slicer: a ring quarter turned to run corner to corner fits a 165 mm square, the
holder lies diagonally with ~7 mm to spare a side (so keep the skirt close or off). Checked for overhangs steeper than
45°: what is left are the tops of holes lying down (≤ 10 mm, bridged) and the roofs of nut slots — no supports.
PETG, 4 perimeters, 30–40 % infill; the shims, collars and yaw spacers are best printed 100 % solid.
~810 cm³ solid in 58 pieces, roughly 570–620 g at those settings — the slicer will say exactly.

| Part | Count | Size, mm |
|------|------:|---------|
| `outer_ring_pivot` — roll bearing seat | 2 | 165 × 165 × 18 on the bed |
| `outer_ring_top` | 1 | 165 × 165 × 18 |
| `outer_ring_bottom` — yaw block | 1 | 165 × 165 × 18 |
| `mid_ring_pin` — roll screw and nut | 2 | 145 × 145 × 18 |
| `mid_ring_bearing` — pitch bearing seat | 2 | 145 × 145 × 18 |
| `holder` — lies diagonally | 1 | 207 × 207 × 52 |
| `base` — the foot: yaw post on a strip for a clamp | 1 | 155 × 60 × 38 |
| `yaw_cap` — over the 608, takes the thrust | 1 | Ø44 × 2 |
| `outer_splice` | 8 | 69 × 15 × 4 |
| `mid_splice` | 8 | 60 × 15 × 4 |
| `collar_roll` · `_short` · `_long` (16, 15.7, 16.3) | 2 each | Ø6.5 |
| `collar_pitch` · `_short` · `_long` (11, 10.7, 11.3) | 2 each | Ø6.5 |
| `shim` — under each pivot screw head | 4 (+2 spare) | Ø7 × 2 |
| `yaw_spacer` — either side of the 608 | 2 | Ø15 × 3.5 |
| `spacer_5` · `spacer_2` · `spacer_1` — under the frame | 4 · 3 · 2 | 44 × 80 |
| `fit_test` — first | 1 | 82 × 86 × 18 |
| `pivot_test` — second | 1 | 27 × 22 × 18 |

Each ring is four quarters joined at 45° + k·90°, a splice plate on both faces of every joint. Rings and bosses are
one thickness (18 mm), so every quarter lies flat on the bed.

## Hardware

Everything is on epicentrk.ua (checked 2026-10-18; "marketplace" is a third-party seller there). Pan-head DIN 7985
screws everywhere M3 is called for; no washers — the printed shims and spacers take their place.

| Item | Need | Buy | ₴ |
|------|-----:|-----|--:|
| 623 bearing, 3 × 10 × 4 | 4 | [CX 623 2RS](https://epicentrk.ua/ua/shop/mplc-pidsipnik-cx-623-2rs-p480-1edac418-3ac8-69e6-b29c-754453cae729.html), marketplace, 30 each | 120 |
| 608ZZ bearing, 8 × 22 × 7 | 1 | [180018 (608 ZZ)](https://epicentrk.ua/ua/shop/pidshipnik-kulk-y-radialniy-odnoryadniy-2-zakhisni-shaybi-180018-608-zz.html) | 22 |
| M3 × 25 — splices (8 joints × 4) and the yaw cap (3) | 35 | [DIN 7985, 25 pcs](https://epicentrk.ua/ua/shop/vint-metricheskiy-din-7985-3x25-mm-25-sht-expert-fix.html) × 2 | 56 |
| M3 × 35 — the four pivots | 4 | [DIN 7985, 20 pcs](https://epicentrk.ua/ua/shop/vint-metricheskiy-tsb-din7985-3x35-mm-20-sht-expert-fix.html) | 28 |
| M3 nut | 39 | [DIN 934, 130 pcs](https://epicentrk.ua/ua/shop/gayka-shestigrannaya-m3-130-sht-expert-fix.html) | 34 |
| M8 × 30 — yaw | 1 | [DIN 912, 6 pcs](https://epicentrk.ua/ua/shop/bolt-metricheskiy-din-912-8x30-mm-6-sht-expert-fix.html) | 45 |
| M8 nut | 1 | [DIN 934, 12 pcs](https://epicentrk.ua/ua/shop/gayka-shestigrannaya-m8-12-sht-expert-fix.html) | 20 |
| Velcro strap, 25 mm — drone to the holder | 2 | [Vorel 25 × 300, 10 pcs, black](https://epicentrk.ua/ua/shop/khomut-lypuchka-vorel-25-x-300-mm-10-sht-73853-chornyi.html) | 85 |
| zip ties — locking an axis | a few | [HausMark 2.5 × 150, 100 pcs](https://epicentrk.ua/ua/shop/stiazhka-dlia-kabeliu-hausmark-2-5kh150-mm-100-sht-chornyi.html) | 52 |
| clamp — the foot to the table edge | 1 | [Tolsen 10201, quick F-clamp, 150 mm, soft non-marking pads](https://epicentrk.ua/ua/shop/strubtsina-tolsen-10201.html) | 252 |
| **Total** | | | **≈ 700** |

Also: an anti-slip pad under the frame (on hand). The 623 2RS has rubber seals, which drag a little more than shields
(ZZ); if it feels sticky,
[NSK 623 ZZ](https://epicentrk.ua/ua/shop/mplc-pidsipnik-kul-kovij-nsk-623-zz-3x10x4-mm-ua3d-623zz-1f1492d0-0062-634a-8845-dfbbf6148f3c.html)
is the same size at 103 each.

## Why the shims and collars are stepped

A sealed bearing's seal is fixed to the **outer** ring. Anything that turns with the screw may touch only the inner
ring, or it rubs the seal. Per the SKF catalogue figures (623-2RS1: inner ring 4.8 mm, abutment 4.2–5.1; 608-2RSH:
abutment 10–10.5), a DIN 7985 head (6.0), an M3 washer (7) or an M8 washer (16) would all reach the seal. So every
part on an inner ring ends in a step: 4.8 mm on the 623s, 10.2 mm on the 608. These figures come from a retailer's
copy of the SKF data; CX and EXL bearings are the same standard sizes, but measure an inner ring with a caliper if
one is at hand.

## Assembly, in this order

1. **Foot.** 608 into its seat from the top. Three M3 nuts slide into the side slots of the post; `yaw_cap` on top,
   three M3 × 25 through it into the nuts — the cap presses only the bearing's outer race
2. **Outer ring.** Join the four quarters with splice plates on both faces (M3 × 25, nuts on the plate). Press the
   two roll 623s into the seats on its outer face
3. **Yaw.** M8 nut dropped into the deep hex inside the bottom block, from inside the ring. M8 × 30 from under the
   foot, up through the hole: head → `yaw_spacer` (flange down) → 608 inner race → `yaw_spacer` (flange up) → block
   → nut
4. **Mid ring.** Join its quarters the same way. Press the two pitch 623s into its seats at ±90°
5. **Holder into the mid ring**, before any collar is in: the collars end exactly at the holder's faces. Drop the
   pitch nuts into the slots on top of the holder's end blocks. From outside, through each pitch seat: `collar_pitch`
   (step to the bearing), then shim and M3 × 35 into the nut
6. **Mid ring into the outer ring:** turn it into the outer ring's plane to pass it in, then line up the roll pivots.
   Hold each roll nut in its trap on the mid ring's inner face (a finger, or a bit of tape), and from outside:
   `collar_roll` (step to the bearing), shim, M3 × 35
7. **Fit the collars.** Each pivot is clamped from both sides, so the ring's real size decides the fit: if an axis
   has play, swap in the `_long` pair; if it binds, the `_short` pair. It should turn freely with no play
8. **Clamp the foot** to the table edge — the gimbal is ~380 mm tall on a 60 mm strip and will not stand on its own

## Using it

- **The drone on the holder: two Velcro straps**, crossing — one through the slots at y = ±24, the other through
  the slots at x = ±17 — around the frame's bottom plate or below the battery, on an anti-slip pad. A 300 mm strap is
  enough around the frame itself; if a path turns out longer, Epicentr has the same strap at 450 mm. Backup, not
  drawn yet: the frame's two side tabs line up with the holder's arms and could take M3 screws into posts — the owner
  measured ~36 mm between the tab holes, by eye; tab height, thickness and hole size are still to measure
- **Centre of mass on the axes.** The holder plate sits 35 mm below the pitch axis (`drop`), deeper than the drone's
  CoM will be above its frame bottom with the battery on top. Spacers (5, 2 and 1 mm: any height from 0 to 28 mm) go
  under the frame until the CoM is on the axis. Let go of the drone tilted on pitch: tipping further over — CoM
  above the axis, take spacers out; swinging back like a pendulum — below, add some; staying where it was put —
  done. Then the same fore and aft, by sliding the frame before the straps are pulled tight. The holder and spacers
  hang below the axis too, so the drone's own CoM ends up a few mm above it; the let-go test balances the whole,
  which is what counts
- **Locking an axis for single-axis tuning.** Pitch: a zip tie through the holder's end block and the mid ring's
  boss holes (4–5 mm apart, close enough for a tie). Yaw: ties from the holes in the outer ring's bottom block to the holes across the post.
  Roll: the outer ring's holes run across the mid ring's, so use **two** ties per side, one through the upper and one
  through the lower hole of the outer ring's boss, each wrapped round the mid ring next to its pivot; pulling against
  each other they hold it. For roll alone, lock pitch and yaw

## Checked in OpenSCAD

- Collisions at 16 angles from 0 to 315° on each axis, with screw heads, shims, nuts and screw tips modelled: mid
  ring against outer ring (roll), holder against mid ring (pitch), outer ring against the foot (yaw), and the yaw
  cap against everything that turns
- The drone against the mid ring and the holder at the same angles, with the measured 115 mm prop reach, the props
  anywhere from 20 mm below to 25 mm above the axis, and the drone slid −10, 0 and +10 mm fore and aft
- Each pivot stack: nothing that turns touches the fixed member; the bearings sit in their seats
- Screw lengths: roll and pitch M3 × 35 pass their nuts by 1.6 and 3.6 mm; splice M3 × 25 by 2.6 mm; the cap screws
  reach their nuts 18 mm down; the M8 × 30's tip is asserted in the model to stay inside the yaw block
- Every STL is a closed solid; every ring quarter is flat on one face (18 mm thick throughout); each part's smallest
  footprint fits 220 × 220 (the holder with 6.8 mm a side); no face points down steeper than 45° except hole tops
  and nut-slot roofs
- Reviewed independently (fresh eyes) for screw lengths, assembly order, printability and the parts list; the
  findings are fixed above
- Not checked by any model: how this printer prints holes — that is what `fit_test` is for; the bearings' inner
  ring sizes on the actual CX / EXL parts; the strength of the printed rings under full thrust; whether the slicer
  wants supports anywhere; how the straps run round this frame

## Single-axis variant

The simple one, for when the gimbal's large parts are a problem to print: the drone turns about one axis between two
towers, and every part is smaller than the bed and prints flat. `make rig` exports `single_tower`, `single_tower_mirror` and `single_holder`;
`make rig-share` packs `share/single-print.zip`. In OpenSCAD the view is `single_assembly`.

- **Towers** stand 100 mm either side of the centre: turning about Y, a prop disc never reaches past |y| = 93 mm, nor
  93.5 mm from the axis, at any angle, so they can be far closer than the gimbal's rings. Axis 115 mm above the table:
  21 mm under the props' sweep, 16 over the feet. Each prints on its side (130 × 80 × 75), the 623 seat horizontal with
  its teardrop up, as calibrated
- **Margins**: 6.8 mm from a prop to a tower, 13 to an ear, with the drone square and centred on the plate. Strap it
  on straight: turned 8° on the plate, or 7 mm off-centre along the axis, a prop reaches a tower
- **Holder**: the gimbal holder's plate, strap slots and `drop`, with an arm each way to a 20 mm ear on the axis
  (194 × 44 × 56, fits the bed straight). The arms are 12 deep past the frame's body, 3× as stiff against thrust as
  the plate's 8. The spacers are the gimbal's
- **Pivots** are exactly the `pivot_test` stack: M3 × 35, `shim`, 623 in the tower, `collar_pitch`, ear, nut
- **Base**: the table itself, the axis along its edge and each tower held by its own clamp, so two clamps. Each foot
  has a flat 45 × 80 mm wing beside the post, its end at the table edge; the clamp's 40 × 30 pad slides into a 42 × 42 × 3
  socket in the wing, open to the table edge, right beside the post and outboard of |y| 100, where no prop reaches.
  The two towers are mirror images, so both wings face the same edge. The four 4.5 mm holes per foot still
  take wood screws, for a board instead. Assemble
  the holder between the towers first and clamp the towers after: the holder lines the two bearings up, and with the
  towers placed by it nothing is pushed sideways, so the short and long collars are not needed
- Roll is tested by strapping the drone on turned 90°; the straps cross both ways

| Part | Count |
|------|------:|
| `single_tower` · `single_tower_mirror` (a left and a right: mirrored so both wings face the table edge) | 1 · 1 |
| `single_holder` | 1 |
| `collar_pitch` (100 %) | 2 |
| `shim` (100 %) | 2 (+2 spare) |
| `spacer_5` · `spacer_2` · `spacer_1` | 4 · 3 · 2 |

Hardware: 2 × 623, 2 × M3 × 35 with nuts, 2 clamps (the gimbal's Tolsen 10201 and one more).
