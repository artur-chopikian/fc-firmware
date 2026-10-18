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

Everything is on epicentrk.ua (checked 2026-10-18; "marketplace" is a third-party seller there). Pan-head DIN 7985
screws work everywhere a bolt is called for.

| Item | Need | Buy | ₴ |
|------|-----:|-----|--:|
| 623 bearing, 3 × 10 × 4 | 4 | [CX 623 2RS](https://epicentrk.ua/ua/shop/mplc-pidsipnik-cx-623-2rs-p480-1edac418-3ac8-69e6-b29c-754453cae729.html), marketplace, 30 each | 120 |
| 608ZZ bearing, 8 × 22 × 7 | 1 | [EXL 608 ZZ](https://epicentrk.ua/ua/shop/pidshypnyk-radialnyi-kulkovyi-608-zz.html) | 10 |
| M3 × 25 — splices, 8 joints × 4 | 32 | [DIN 7985, 25 pcs](https://epicentrk.ua/ua/shop/vint-metricheskiy-din-7985-3x25-mm-25-sht-expert-fix.html) × 2 | 56 |
| M3 × 30 — roll pivots | 2 | [DIN 7985, 25 pcs](https://epicentrk.ua/ua/shop/vint-metricheskiy-din-7985-3x30-mm-25-sht-expert-fix.html) | 27 |
| M3 × 35 — pitch pivots | 2 | [DIN 7985, 20 pcs](https://epicentrk.ua/ua/shop/vint-metricheskiy-tsb-din7985-3x35-mm-20-sht-expert-fix.html) | 28 |
| M3 nut | 36 | [DIN 934, 130 pcs](https://epicentrk.ua/ua/shop/gayka-shestigrannaya-m3-130-sht-expert-fix.html) | 34 |
| M3 washer — under each pivot head, on the inner race | 4 | [DIN 125, 330 pcs](https://epicentrk.ua/ua/shop/shayba-ploskaya-m3-330-sht-expert-fix.html) | 44 |
| M8 × 30 — yaw | 1 | [DIN 912, 6 pcs](https://epicentrk.ua/ua/shop/bolt-metricheskiy-din-912-8x30-mm-6-sht-expert-fix.html) | 45 |
| M8 nut | 1 | [DIN 934, 12 pcs](https://epicentrk.ua/ua/shop/gayka-shestigrannaya-m8-12-sht-expert-fix.html) | 20 |
| M8 washer, 16 mm — either side of the 608's inner race | 2 | [DIN 125, 25 pcs](https://epicentrk.ua/ua/shop/shayba-ploskaya-m8-25-sht-expert-fix.html) | 20 |
| Velcro strap, 25 mm — drone to the holder | 2 | [Vorel 25 × 300, 10 pcs](https://epicentrk.ua/ua/shop/khomut-lypuchka-vorel-25-x-300-mm-10-sht-73843-bilyi.html) | 85 |
| zip ties — locking an axis | a few | [HausMark 2.5 × 150, 100 pcs](https://epicentrk.ua/ua/shop/stiazhka-dlia-kabeliu-hausmark-2-5kh150-mm-100-sht-chornyi.html) | 52 |
| clamp — the foot to the table edge | 1 | [Expert 2301, G-type, 75 mm](https://epicentrk.ua/ua/shop/strubtsina-expert-tools-2301.html) | 100 |
| **Total** | | | **≈ 640** |

The 623 2RS has rubber seals, which drag a little more than shields (ZZ). Fine for a test gimbal; if it feels sticky,
[NSK 623 ZZ](https://epicentrk.ua/ua/shop/mplc-pidsipnik-kul-kovij-nsk-623-zz-3x10x4-mm-ua3d-623zz-1f1492d0-0062-634a-8845-dfbbf6148f3c.html)
is the same size at 103 each. Not fitted, but sold there and cheap if the design ever moves to them: 624ZZ 4 × 13 × 5
(32), 625ZZ 5 × 16 × 5 (25), 626ZZ 6 × 19 × 6 (6–7) — `brg_d`, `brg_w` and the bolt size would change.

## Assembly notes

- A pivot: the bearing presses into the outer member's seat, open to the outside. The bolt goes in from outside with
  a washer, through the bearing's inner race, the collar and the inner member, into its nut. Tightened, it clamps the inner
  race between the bolt head and the collar, so only the bearing turns
- The yaw bolt goes up from under the foot: head, washer, the 608's inner race, a second washer, then the nut trapped
  inside the outer ring's bottom block
- **Centre of mass on the axes.** `drop` (20 mm) is how far the holder plate sits below the pitch axis: it must equal
  the drone's CoM height above its frame bottom, battery on. Balance it: a correct drone stays where it is put on
  pitch and roll. Off, the gimbal tips on its own and I has to hold it up
- **Locking axes for single-axis tuning.** Each pivot has zip-tie holes either side of it on both members; a tie
  through both stops that axis. For roll alone, lock pitch and yaw
- Clamp the foot's free end to the table edge, or screw it down: the gimbal stands ~350 mm tall on a 60 mm strip
  and will not stand on its own
