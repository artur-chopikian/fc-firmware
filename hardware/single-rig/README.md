# Single-axis test stand

The simple one, for when the gimbal in [`../rig`](../rig/README.md) is a problem to print: the drone turns about one
axis between two towers clamped to a table edge, and every part is smaller than the bed and prints flat.
Everything is a parameter in `single_rig.scad`; open it in OpenSCAD and press F5 to see it whole.
`make single` exports one STL per part to `stl/` and the picture; `make single-share` packs `share/single-print.zip`.

![assembly](share/assembly.png)

- **Towers** stand 100 mm either side of the centre: turning about Y, a prop disc never reaches past |y| = 93 mm, nor
  93.5 mm from the axis, at any angle. Axis 115 mm above the table: 21 mm under the props' sweep, 13 over the feet.
  Each prints on its side (130 × 80 × 75), the 623 seat horizontal with its teardrop up, as calibrated
- **Margins**: 6.8 mm from a prop to a tower, 13 to an ear, with the drone square and centred on the plate. Strap it
  on straight: turned 8° on the plate, or 7 mm off-centre along the axis, a prop reaches a tower
- **Holder**: the gimbal holder's plate, strap slots and `drop`, with an arm each way to a 20 mm ear on the axis
  (194 × 44 × 56, fits the bed straight). The arms are 12 deep past the frame's body, 3× as stiff against thrust as
  the plate's 8
- **Pivots** are exactly the gimbal's `pivot_test` stack: M3 × 35, `shim`, 623 in the tower, `collar_pitch`, ear, nut.
  The fit values are the gimbal's except the 623 seat, 10.3 not 10.2: a print shop makes it with no test piece first,
  and most printers make holes small. A loose bearing takes a drop of CA or epoxy on the outer race only
- **Base**: the table itself, the axis along its edge and each tower held by its own clamp, so two clamps. Each foot
  has a flat 45 × 80 mm wing beside the post, its end at the table edge; the clamp's 40 × 30 pad slides into a
  42 × 42 × 3 socket in the wing, open to the table edge, right beside the post and outboard of |y| 100, where no prop
  reaches. The two towers are mirror images, so both wings face the same edge. Assemble the holder between the towers
  first and clamp the towers after: the holder lines the two bearings up, and nothing is pushed sideways
- Roll is tested by strapping the drone on turned 90°; the straps cross both ways

| Part | Count |
|------|------:|
| `single_tower` · `single_tower_mirror` (a left and a right: mirrored so both wings face the table edge) | 1 · 1 |
| `single_holder` | 1 |
| `collar_pitch` (100 %) | 2 |
| `shim` (100 %) | 2 (+2 spare) |
| `spacer_5` · `spacer_2` · `spacer_1` | 4 · 3 · 2 |

Hardware: 2 × 623, 2 × M3 × 35 with nuts, 2 clamps (the gimbal's Tolsen 10201 and one more).
