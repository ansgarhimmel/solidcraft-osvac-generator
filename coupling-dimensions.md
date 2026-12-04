# osVAC neo 32 mm coupling: dimensions measured from reference meshes

Source: `32mm-Files/H46M32.stl` and `H46F32.stl` from github.com/lied/osvac (no licence file;
README credits Hobbyhimmel and odul). Values come from vertices of coarse meshes: about +-0.1 mm.
Use as functional interface dimensions only; do not copy mesh geometry, text or logos.
Angles: viewed from the open end looking into the part, counter-clockwise positive; the phase
is arbitrary (3-fold symmetry, 120 deg period). Z values are the STL's own Z.

## Male end (M32), about 32 mm long (z 40 to 72)
- Bore: diameter 32.0 (r 16.00)
- Outer wall: diameter 37.8 (r 18.9)
- Bayonet lugs: 3, 120 deg pitch, each 28 deg wide, outer diameter 41.8 (r 20.9, 2.0 mm proud)
- Lug band: z 62.9 to 69.0 (about 6 mm tall); top edge 3.0 mm from the tip (z 72)
- Lug profile (CONFIRMED from vertices): flat at full radius from z 63.77 to the top edge at 69.0
  (5.2 mm, square top). Towards the base a chamfer, 1.8 mm tall and 2.0 mm deep, runs down to
  the wall at z 62.0 (a slightly rounded line). Its flanks in plan are rounded too (about 0.6 mm
  at the root, 0.9 mm at the outer corner); the generator rounds the outer corners (0.9 mm, vertical edges only) with a fillet at the end of
  the build. The root rounding and the slanted chamfer edges are not built: the kernel's fillet
  refuses the root edge (it meets the chamfer) and fails on the slanted edge of a mirrored end.

## Female end (F32), about 32 mm deep (rim z 73.5, socket floor about z 41)
- Socket: diameter 38.2 (r 19.1) = 0.2 mm radial clearance over the male wall
- Bore at socket base: diameter 32.0 (r 16.0)
- Outer wall: diameter 48 to 49
- Entry channels (CONFIRMED by vertices and top view): 3, each 28 deg wide (e.g. 16 to 44 deg),
  outer diameter 42.2 (r 21.1), from the rim down to z 46.7 (26.8 mm deep)
- Circumferential slots (CONFIRMED by slicing the mesh at z 47.5, 49.5 and 52.0): 3, z 46.7 to
  52.5 (5.8 mm, matches the 6 mm lug), r 21.1, about 98 to 129 deg, ends rounded (a few deg).
  Slot centre is about 35 deg clockwise of its channel centre (seen from the open end).
- Detent ridge (CONFIRMED, user also confirms it is a detent): between slot and channel, about
  9 to 14 deg (about 5 deg wide), the wall narrows from r 21.1 to r about 20.7 (0.4 mm tall).
  The lug (r 20.9) therefore has about 0.2 mm radial interference and snaps over it. Slicing
  resolution was 3 deg, so angles are +-1.5 deg. The ridge runs the whole slot height
  (z 46.7 to 52.5); above the slot (z 55) only the channel remains at r 21.1.
- Locked pocket per 120 deg sector at slot height: continuous r 21.1 pocket from about 98 deg
  through the ridge to about 45 deg (68 deg: slot about 31 deg, ridge about 6 deg, channel
  28 deg). Lock = lug in channel, push to depth, twist about 35 deg clockwise over the ridge.
- Lug seating check: with the male tip at about z 43.6 the lug band lands at z 46.6 to 52.7,
  inside the slot band. Consistent.

- Twist relief (CONFIRMED by slicing at 1 deg): above the slot the roof is a cone from r 21.1 at the
  slot top down to the socket radius about 1.2 mm higher (slope 0.6), over the slot and the ridge.
  The channel's side wall on the slot side is bevelled along its socket edge, about 1.2 mm along the
  socket and 1.8 mm across the wall (starts about 4 deg before the wall). Over the last 3.5 mm above
  the roof the bevel fans out to about 3.2 mm along the socket (the corner the user pointed out in a
  screenshot of the original). The generator builds all three.

## Hose end (H46 example), about 34 mm long (z 0 to 34)
- Outer diameter 61.5 (r 30.75)
- Bore: diameter 50.4 at the open end tapering to 46.5, then a short shoulder down to the
  32 mm bore (z 34 to 40)

## Other coupling sizes (25, 36, 40, 50, 52 mm)

Source: the upstream Fusion 360 master (`osVACneoMaster`, parameters `FemaleDiameterInner`,
`MaleDiameterInner`, `MaleMaterialWidth`, `FemaleMaterialWidth`, `MaleFemaleGapSize`,
`GeneralBayonetNoseWidth`; the parameter names are readable, the values are not) and the 52 mm
reference meshes (`52mm-Files/F52H52.stl`, `H52M52_slip_ring_03mm.stl`), sliced at 0.5 deg.
The whole coupling is one design driven by the bore diameter D:
- Bore r = D/2, male wall r = D/2 + 2.9, lug r = male wall + 2.0, socket r = male wall + 0.2,
  pocket r = socket + 2.0, female outer r = socket + 5.4. Checked at D = 32 and 52.
- Axial dimensions do not change with D: male tip, lug band, female rim, floor, slot band (z 46.7
  to 52.5 in mesh coordinates) are the same on the 32 and 52 mm meshes.
- Every angle is an arc of constant length (the nose width is linear). Measured: channel 29 deg at
  r 21.1 and 20 deg at r 31.1 (10.7 and 10.9 mm), full pocket 65.5 deg and 44 deg (24.1 and
  23.9 mm). The generator scales the lug, slot and ridge sweeps and the slot and ridge centres'
  distance from the lug by 20.9 / lug r; the lug's own centre stays.
- Sizes offered: 25, 32, 36, 40, 50 and 52 mm. 25 is the size the upstream documentation
  recommends for hand tools. Only 32 and 52 were measured; the others follow the same rules.
- Reducer: a straight extender may have a different size on end B (`coupling_size_b`). The body
  keeps the larger end's outer radius, with the existing 45 degree cone down to the smaller end;
  the bore changes size in a 45 degree cone at the start of the run (so the length must be at least
  the difference of the bore radii), or in a step without chamfers. Not yet printed or checked
  against a reference. Elbows, Y/T branches, hoses, swivels and tool ports still have one size.
  Parameters of a size other than 32 are named `neo<size>_*`, so a design can hold adapters (and
  the two ends of a reducer) of several sizes.

## Swivel (F32-H32 reference, user's two-part design, measured from two STL files)

Source: `F32-H32-Bottom.stl` (stem) and `F32-H32-Top.stl` (housing), supplied by the user. Both are
revolved about one axis; shifting the top part +20 mm along it lines up every mating feature.
Values come from slicing the meshes (+-0.1 mm).
- Stem: hose end below (thread-on socket, outer r 23.5), collar r 23.0 for 1.2 mm, then a cone
  (r 23.0 to 19.35 over 2.55 mm, 0.7 mm axial per mm radial), the neck r 19.35 with the bore r 16.0,
  a tip chamfer to r 16.3 (also 0.7). Neck length from the start of the shoulder cone to the tip: 9.4 mm.
- Housing: open face with a 0.2 mm flat at r 23.0, bevel cone to the bore r 19.64 (neck r + 0.29,
  slope 0.7), bore up to a seat cone down to r 16.0 (slope 0.7), then the F32 socket (floor 1 mm).
  Outer r 23.0 over the bell, 24.5 over the coupling.
- Axial gap: housing face 0.5 mm above the stem's shoulder start. Seat start equals the neck's tip
  chamfer start.
- Filament channel: both parts carry a round groove of radius 1.0 mm, centre on r 19.5 (halfway
  between neck and bore), 4.9 mm above the shoulder start (4.4 mm above the housing face).
  Together a ring channel of 2.0 mm diameter for 1.75 mm filament.
- Filament hole: in the housing only, a straight cylinder of the channel's diameter, tangent to the
  ring at angle 0 (the +X axis), running along +Y out through the bell's wall.
- The generator builds both parts side by side (housing left, stem right), each with its free end
  male, female or a hose socket. The dimensions above are parameters (`neck_r`, `gap`, `filament`,
  ...); the cone slope (0.7), the collar, the axial gap and the groove height are fixed.

## Not yet extracted
- Detent ridge profile in z (flat or chamfered ends) and exact angles (finer slicing)
- Lug tip chamfer (about 3 mm above the lug band)
- Grip ribs of the originals (the generator uses 24 ribs of 0.8 x 1.6 mm as its own design), text recesses
