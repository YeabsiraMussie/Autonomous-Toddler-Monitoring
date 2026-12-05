# Phase 2R playroom design review

The interior is 5.00 × 4.00 m with a 2.50 m ceiling and 150 mm walls. The enclosed room uses warm cream walls, oak plank flooring, a sage two-seater under the north window and low furniture along the perimeter. The oatmeal rug defines the central play area. The doorway is an open, cased passage on the south wall. The toy blocks are on the table, the bear sits on the cubbies, and the ball sits near the rug edge.

## Review files

- [Editable Sweet Home 3D home](toddler_playroom.sh3d)
- [Dimensioned Sweet Home 3D plan](floor-plan.svg)
- [View toward the sofa and storage](interior-doorway.png)
- [View toward the activity table](interior-table.png)
- [Asset credits](ASSET_LICENSES.md)

Both PNGs are 1000 × 700 photo renders of the reopened SH3D file using the bundled SunFlow renderer. Sweet Home 3D produced the SVG from the same file. The project has four walls, one floor and ceiling room, 19 furniture records including grouped instances and two light sources, and two saved camera positions. It embeds the model and texture resources needed to open offline.

## Furniture and openings

Coordinates are in centimetres in the Sweet Home 3D plan. The origin is the northwest interior corner. X increases east and Y increases south. Z is elevation above the finished floor. Dimensions are nominal width × depth × height in each item's local frame before rotation.

| Object or group | Dimensions (cm) | Plan center (X, Y) | Z (cm) |
| --- | --- | --- | ---: |
| Two-seater sofa | 176 × 76 × 76 | 236, 48 | 0 |
| Toy cubbies with six bins | 114 × 36 × 59 | 23, 230 | 0 |
| Children's book display | 68 × 25 × 65 | 69, 17 | 0 |
| Round activity table | 72 × 72 × 50 | 435, 271 | 0 |
| Two child chairs | 29 × 28 × 50 each | 434, 221 and 434, 321 | 0 |
| Oval play rug | 208 × 150 × 0.73 | 247, 205 | 0 |
| Woven basket | 41 × 41 × 30 | 56, 335 | 0 |
| Ball | 14 × 14 × 14 | 320, 256 | 0.73 |
| Four stacked blocks | 22 × 16 × 9 | 430, 271 | 50 |
| Teddy bear | 24 × 19 × 30 | 24, 230 | 59 |
| Double casement window | 168 × 32 × 106 | 260, −7.5 | 104 |
| Two framed prints | 30 × 2.4 × 37 each | 394, 1.4 and 431, 1.4 | 142 and 137 |
| Bunting | 132 × 0.5 × 24 | 261, 1.2 | 216 |
| Potted plant | 44 × 39 × 62 | 466, 42 | 0 |
| Open door frame | 104 × 21 × 213 | 100, 407.5 | 0 |

The narrowest opening inside the frame is about **91.5 cm wide and 207 cm high**, calculated from the scaled OBJ's inner jamb and header vertices. The model has no threshold. The native model retains wall openings for both openings, with baseboards along the room perimeter.

## Preliminary JetHexa clearance

The installed vendor `DEFAULT_POSE` gives a foot-center span of 327 × 387 mm and a maximum foot-center radius of 223 mm. An offline calculation exercised the installed `kinematics` library's `cmd_vel_basic_data`, `cmd_vel_aep_pep` and `cmd_vel_new_point` at all 40 phases of the 0.8 s supervisor gait period. At gait 1 and 40 mm lift, the calculation sampled 0 and 40 mm/s translation, headings at one-degree intervals and yaw rates of −0.18, 0 and +0.18 rad/s, including simultaneous turning and translation. The sampled foot-center envelope was approximately **380 × 419 mm**, with a maximum radius of **240 mm**. It describes commanded foot centers. Full leg mesh extent, tracking error and floor contact require Gazebo validation.

The review layout reserves a **0.70 m planning diameter**, with approximately 0.11 m radial allowance beyond the sampled foot centers. The nominal doorway leaves about 0.21 m total over that allowance. A proposed spawn center at (235, 300) has about 0.89 m to the ball's footprint and 1.00 m to the south wall before subtracting the planning radius. The 0.29 m gap behind the table and the gaps between the table and chairs are excluded from through routes. Treat all values as layout checks before a swept collision and tracking test.

## VM and tooling

The VM reported Ubuntu 18.04.6, four logical CPUs, 7.7 GiB RAM, 97 GiB available disk, ROS Melodic and Gazebo 9.0.0. X11 exposed GLX with a VMware SVGA II adapter. No system Java was found in PATH or in `/usr/lib/jvm`. The official **Sweet Home 3D 7.5 Linux x64** archive ran with its bundled Java 8u202. Native archive save and reopen, SVG export and software photo rendering worked on this VM. This did not measure interactive OpenGL or Gazebo graphics performance. The archive SHA-256 was `53487eed09650d5cd4310733e3ec80434633ed9df372793acd6fab2c319c2322`.

- [Official download](https://www.sweethome3d.com/download/)
- [Official Linux archive](https://sourceforge.net/projects/sweethome3d/files/SweetHome3D/SweetHome3D-7.5/SweetHome3D-7.5-linux-x64.tgz/download)
- [Desktop user guide](https://www.sweethome3d.com/users-guide/)
- [Plug-in developer guide](https://www.sweethome3d.com/plug-in-developers-guide/)
- [Native recorder API](https://www.sweethome3d.com/javadoc/com/eteks/sweethome3d/io/HomeFileRecorder.html)

Open the review copy from the VM desktop terminal:

```zsh
~/.local/opt/SweetHome3D-7.5/SweetHome3D \
  ~/jethexa_vm/phase-2r/design/phase-2r/toddler_playroom.sh3d
```

Use **3D view → Virtual visit** to inspect the interior and **3D view → Go to point of view** to select a saved view. To regenerate the review artifacts, use the user-local app plus ECJ 3.26.0 and the VM's existing Python 3 and Pillow. The script saves the native project through `HomeFileRecorder`, reopens it, then uses `PlanComponent` and `PhotoRenderer`. Regeneration writes over the generated review files, so save any manual edits under a separate filename first.

```zsh
cd ~/jethexa_vm/phase-2r/design/phase-2r
curl -fL https://repo.maven.apache.org/maven2/org/eclipse/jdt/ecj/3.26.0/ecj-3.26.0.jar \
  -o /tmp/phase2r-ecj.jar
./build_review.sh ~/.local/opt/SweetHome3D-7.5 /tmp/phase2r-ecj.jar
```

The desktop command supports opening a file. The design builder uses Java library calls pinned to 7.5. The supported desktop export path for Stage C is **3D view → Export to OBJ format**, which writes the OBJ, MTL and used textures. The verified Java API also exposes `HomePane.exportToOBJ(String,Object3DFactory)`. The approved design remains at commit `3713e47`. The Stage C tool
reopens this file with the native recorder, renders its Java3D object branches
into OBJ/MTL through `OBJWriter` and writes every used texture. It corrects the
custom assets' inward-facing back-face export option in memory. The SH3D
file remains as approved.

## Gazebo conversion

The [whole-room export](export/toddler_playroom.obj) uses centimetres with X
east, Y up and Z south. Conversion maps source coordinates `(x, up, south)`
to `((x-250)/100, (200-south)/100, up/100)` metres and rotates normals without
reflection. The internal bounds are X ±2.50 m, Y ±2.00 m and Z 0 to 2.50 m.
The [COLLADA mesh](../../models/realistic_playroom/meshes/playroom.dae)
groups 27,012 triangles into 22 material batches, with one 512 × 512 oak texture.
The visual includes the approved ceiling. The Gazebo camera starts inside
the room. The landing apron is additional Gazebo geometry outside the doorway.

The [collision model](../../models/realistic_playroom/model.sdf) uses static
primitive bodies for the walls, frame, window, slab and furniture. The
doorway exposes the clear 0.915 m opening above the slab between the jambs.
Table and chair legs have separate cylinders, sofa clearance remains open
below the seat apart from its legs, and the rug has no collision. The toy
ball, basket and plant pot have collision proxies. Books, tabletop play
blocks, the teddy, artwork and bunting are part of the parent visual scene.

Run these generators from the design directory to reproduce the committed
assets. Gazebo uses the generated files directly at startup.

```zsh
cd ~/jethexa_vm/phase-2r/design/phase-2r
./export_room.sh ~/.local/opt/SweetHome3D-7.5 /tmp/phase2r-ecj.jar
python3 convert_room.py
python3 build_collisions.py
```

The [acceptance report](../../evidence/phase-2r/ACCEPTANCE.md) records the
Gazebo captures, measured sensor coverage, leg-envelope exercise, benchmark
method and results. The [launch instructions](../../README.md#phase-2r-realistic-playroom)
document both variants and the six independent props.
