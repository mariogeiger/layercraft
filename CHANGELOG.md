# Changelog

All notable user-visible changes to this project are documented here.

## 0.33.1

### Fixed

- A plate of separate pieces costs the regions stage no more than its pieces do. One wide skin on a
  layer had the infill of every other piece there searched for bands to run across: on sixteen
  pieces the stage took 311 s, and takes 185 s now, for the same regions. A rounded corner of
  infill within 2 mm of such a band no longer cuts a notch in the skin that runs on across it.

## 0.33.0

### Added

- `--brim MM` lays loops on the plate round the foot of what stands on it, as far out as asked, to
  hold down a tall or thin part; they are peeled off after. One local law draws them: a place takes
  plastic when it lies within that reach of the foot, a tenth of a millimetre off it. Holes narrower
  than the reach stay clear. Asked for after a lampshade 217 mm tall on an edge 1 mm wide: 5 mm of
  brim give its foot ten times the plastic on the plate, for half a gram.

## 0.32.0

### Changed

- Every layer goes round the plate's islands the same way, from where the last one began. It went on
  from where the last one ended, to and fro, so that every other time the nozzle came back to an
  island as soon as it had left it: on three posts printed in 8.6 s a layer, the hastiest twentieth
  of the beads got the next one after 2.9 s, and gets it after 8.7 s now, for 1 % more time.

## 0.31.0

### Changed

- A part's own frame, which sets the way of its full layers' lines, takes the way most of its walls
  run, each wall voting with its length, rather than its axis of inertia, which every gram turns. A
  wing at one end of a 140 mm bar turned the lines of all its top layers, end to end, by 6°; now
  they stay. Walls that run no way more than half their length leave it to the inertia as before.
- The breath that sets the infill going where no corner does is a million times fainter, just over
  the arithmetic's rounding. Laid from the part's centre, it won over the corners' waves in the
  middle of a long bar: lengthened at one end by 20 mm, the bar's infill moved by half a millimetre
  30 mm from the other. Now it moves there by a hundredth. A disc is filled as before.

## 0.30.0

### Changed

- Seams melt away. A loop that starts where the wall is as smooth as anywhere has no corner to hide
  its seam in: its first 20 mm now grow from nothing to a whole bead, the nozzle climbing with them,
  and its end thins to nothing over them, so that the two lay one bead together and nothing starts or
  stops. Such a loop is laid before the walls beside it, which the nozzle, starting low, would
  plough. A loop keeps its seam in a corner, under 40 mm long, on the bed, on or over a bent layer,
  where it hangs past its middle, and where another bead lies too close. The owner found the seam of
  a round rosette "very visible"; it takes as much plastic as before, and a minute more in thirty.
- A program's beads say when the nozzle lays them on its way up through the layer (`climbs`), and
  `verify` lets those alone be laid under their layer's top, where no bead of the layer is touched.

## 0.29.0

### Changed

- Sparse infill grows from the walls, and nothing in it is left to chance. The rolls' field starts
  from nothing, pushed where a wall's normal turns: every corner sends a wave along its walls, so
  what is near a place shapes its lines and what is far hardly does. It started from noise laid in
  the part's own frame, which any change to the part moves whole: a wing added at one end of a
  140 mm bar moved the lines at the other by 0.8 mm on average, as much as unrelated lines lie
  apart, and by 0.08 mm now. Where the walls say nothing, as in a disc, a breath a hundred thousand
  times fainter settles it, straight lines square to the part's first axis. The owner asked for
  local laws, as physics has them, and chaos rather than chance (2026-12-29).

### Fixed

- A narrow area that begins above the first layers gets lines as far apart as any other. The noise
  lay on the first layer only, so under the petals of a wall lamp each new area was filled nearly
  solid for about seven layers, up to three times the infill asked for.

## 0.28.6

### Added

- `layercraft simulate part.gcode.3mf` foresees a print's flaws from its program, layercraft's or
  another slicer's, in under a second: how hot each layer still is when the next lands on it, and
  how long the nozzle stands off the part, oozing. On a lamp shade whose tip came out with strings
  it names the 28 layers that waited. Against the tip's heat simulated cell by cell, 0.2 mm apart, it
  reads low, by up to 15 °C on layers given their time to cool and more on those given none, 82 °C
  for 116 °C: it ranks a part's layers, and does not measure them.

## 0.28.5

### Fixed

- A tip ends clean, without a tuft of strings. A layer still too short to cool with its beads at
  their slowest, as at a cone's tip or a chimney's top, now slows whole, down to 1 mm/s, and the
  nozzle never leaves it. It went to wait beside the part, up to 6 s a layer, oozed there whatever
  its filament was pulled back, and laid the string on the part as it came back. Printed in PETG,
  the last 12 mm of a lamp shade had strings on the layers that waited and on no other; laid slowly,
  in the same time, they have none. A simulation of the part's heat has them as cool either way.

### Removed

- The wait beside the part and its `wait_retraction`.

## 0.28.4

### Fixed

- A nozzle waiting for a small layer to cool holds its filament back 2 mm, as at a filament change,
  and pushes it back once over the next bead's start (`wait_retraction`); it held back 0.4 mm, a
  travel's retraction. Meant against the tuft of strings on the tip of a PETG lamp shade, where the
  nozzle waits up to 6 s a layer, it does not remove it: the tip printed with it still has one.

## 0.28.3

### Fixed

- The band left between a wall's beads takes one bead from end to end, which widens and thins with
  it. It took a stroke of its own for every 0.012 mm the band's thickness changed, 0.2 mm long: up to
  300 on a layer of a lamp's fluted wall, 1.7 mm thick, and 174,000 in the part. What a mesh's facets
  add to the width, under 0.024 mm, is evened out.
- A part whose layers bend, with walls holding such a band, no longer fails verification by a few
  micrometres. Layers bend as far as the nozzle's face, passing over the widest bead, allows; the
  bead alone in a band, up to 0.82 mm wide, was not counted.

## 0.28.2

### Fixed

- A wall that leans out from the bed keeps its foot. The first layer is drawn in by 0.15 mm against
  its squash, and a chamfer on the bed leans out by a layer's height more, so the second layer's
  outer bead hung by nearly its whole width and came off as a loose string round a PETG ring. The
  first layer is now drawn in from the outline it makes with the layer above, so what stands on it
  hangs by the shrink or by the wall's own lean, never by both. Two colours side by side on the bed
  meet there too, with no gap between them.

## 0.28.1

### Fixed

- A finely faceted mesh no longer compiles in a time that grows with the square of its fineness. The
  inside of a layer moved further in than a curve's radius sent every facet's edge across every other
  one's; what those facets sweep is now united by halves. A disc 78 mm wide with two screw holes, 5 mm
  high, of 32,768 triangles takes a quarter of the work, and twice the facets 1.4 times as much
  instead of 2.2.
- An inset or a growth follows a gentle curve's corners, under 5°, to their point as it does the
  others', where it cut them off and doubled their number: up to 5 µm at the reach that tells wide
  skins from narrow ones, under 1 µm at the walls. Where a band is just as wide as such a limit, the
  sparse and the solid infill can meet a few hundredths of a millimetre elsewhere.
- The seam round a small round hole keeps to its place on the part however the part is turned: corners
  equally deep but for the rounding to a nanometre are equal.

## 0.28.0

### Added

- Spiral walls. Where a ring one bead wide is all that layer after layer holds, the nozzle climbs
  along it without end, instead of closing each loop and stepping up: no seam, no lift, no
  retraction, no stop. The height grows evenly along each turn, and each turn runs between its
  layer's ring and the one below, so a leaning or a pleated wall stays smooth. The first turn
  swells from nothing on the flat layer that carries it, and one more, level, thins out under the
  rim: together they lay what the loops would. The drawing decides, no setting: a wall 0.32 to
  0.79 mm thick with the 0.4 mm nozzle, leaning up to about 45°, at least 80 mm round, alone on
  its layers. Other layers print as before, under the spiral and over it. The agent's proposal,
  for a lampshade; the owner's answer: « Excellente idée, j'aime beaucoup cette idée ».
- `merge` refuses to lay another program on the layers of a spiral, which the nozzle never leaves.

### Changed

- The paths and program stages say how a pass climbs (`climb`), and a path how its bead changes on
  its way (`stations`); the regions stage keeps the shapes one bead wide apart (`slender`).

### Fixed

- A wall too thin for two beads side by side is one bead, as wide as it is drawn. Under 0.42 mm it
  was left out without a word, and from there to 0.8 mm it was laid as two beads over each other,
  up to twice its plastic. A wall under 0.32 mm (`thinnest_wall`) still takes none.

## 0.27.0

### Changed

- The nozzle goes round a layer once. An island's walls are laid hole by hole, each hole's inner
  wall then its outer one, where the nozzle went round every hole for the inner walls, then round
  them all again for the outer ones; a loop still comes after the loops it leans on. The islands
  follow the shortest way round, not the nearest one each time, and the last lines of one end
  toward the next.

### Fixed

- No more crumbs: what lines and insets leave between them takes a bead only where it covers more
  than the nozzle's opening. Smaller, it cost a travel, a lift and a retraction for less plastic
  than the nozzle holds back. The owner's remark, on a robot's chassis: with the changes above it
  takes 265.1 min instead of 273.5, for 0.02 % less plastic, its nozzle lifting 17,497 times
  instead of 20,340, with 2,213 strokes of solid infill under 3 mm instead of 5,387.

## 0.26.0

### Changed

- A skin runs on under narrow ribs and posts. Where a post or a thin wall rises from a floor, the
  floor's top layers stopped round it, for the inside goes on there: every strand was cut in two,
  and under a wall 2 mm thick a slit split the whole skin. A top or bottom shell wider than
  10 mm (`skin_span`) now crosses, solid, any sparse infill narrower than that. The ring under a
  slope is no such skin, and a cone's core stays sparse. The owner's remark, on a robot's chassis.
- A band narrower than the gap between sparse lines, 2.7 mm at 15 %, is solid. It held scraps of
  lines: a post 9 mm across round its screw's pilot hole now is full rings for the screw to bite
  in. With the changes below, that chassis takes 273.5 min instead of 294.1, 2.7 % more filament,
  and 42,637 strokes instead of 61,569.

### Fixed

- No more flecks in sparse infill: the strips too thin for dense lines were sought in the sparse
  areas too, and left strokes under a millimetre along round walls, and some in the open.
- What is narrower than a width is found next to sharp corners too (`opening`): the mitre of the
  cusp where a neck begins ran on into the neck, which so passed for wide.

## 0.25.1

### Fixed

- No more hairs at the free end of a thin wall: the nozzle never lifts with its filament under
  pressure. A short travel that crosses a laid bead (0.14.2) lifted over it with nothing pulled
  back, on the grounds that it stayed inside the part; at a part's edge the lift's helix swung the
  nozzle 2.4 mm out over the air and drew a hair there. Off a robot's suspension test piece, 239
  lifts were so made, 123 of them on the end of one curved wall, where the owner found the hairs.
  A travel that crosses a bead now retracts first, however short.

## 0.25.0

### Changed

- Each support column is laid, over its whole height, in the filament the part prints on the most
  of its layers, the first on a tie, so that it adds no filament change of its own; under a part
  of one material nothing changes. In the USB-C cable support (grey and pink PETG, a PLA
  interface) the columns, which stand on the pink, are pink: 3 filament changes during the print
  instead of 23. `compile --support N` still lays every column in filament N, and with no
  `--support-interface` the interface follows its column. The owner's choice: "Automatically",
  rather than the first filament by default.
- Stage files: a region's `supports.column_material` is optional, none choosing each column's.

## 0.24.0

### Changed

- The supports' columns are laid in the first filament up to their interface, `compile
  --support N` in filament N; on the interface's layers the whole top of a column, its loop and
  its lines, is the interface's filament, so that the lines weld to the loop they end on. The
  columns went with whichever filament began each layer before. In the USB-C cable support (grey
  and pink PETG, a PLA interface) they were pink and are now grey: its 19 layers that print only
  pink take a grey pass too, 27 filament changes instead of 7; `--support 2` keeps them pink.
  The owner's choice.
- A bridge's strands follow one rule in both stages (`bridge_strands`): each gap in its own frame,
  every direction tried on lines through its centroid, ties going to its own axis. The region
  stage, which decides what needs supports, so lays the strands as the path stage prints them,
  and a gap's direction no longer depends on where it lies on the plate or on the layer's infill
  angle. The test bridges print the same; the quarter-turn part's two small bridges at z 10.2 keep
  their direction, their strands shifted onto lines through each gap's centre.
- Convection rolls follow each island's own parameters (a `--tune` density or tilt applies to
  them as to lines), relax once a layer over a part's areas in every filament, and a part too
  large for their grid takes straight lines instead of none.
- Parameters are read at each shape's centroid, not its box's centre, so a `--tune` box picks
  the same shapes of a turned part.
- No top or bottom shell layers, or no support interface, is refused: a part was all solid, and a
  hollow column left its roof over air.
- Stage files: regions and paths list `passes` (was `layers`), a role says what it `rest`s on (was
  `support`); old files still read. A region pass's `support` alias of `below` is gone.
  `RegionLayer`, `PathLayer` and `Support` are `RegionPass`, `PathPass` and `Rest`;
  `SupportParams` has `column_material`, and `Regions` and `Paths` give their `layers()`.

## 0.23.0

### Fixed

- A layer printed in several passes cools as one layer: its beads, every pass's, are slowed
  together to the layer's time, each to its own material's slowest speed, and it waits off the
  part once, after its last pass. Each pass was cooled as a layer of its own, with the first
  material's settings: in the USB-C cable support (PETG with a PLA interface) the two layers in
  two filaments took 16 s of beads each instead of 8, their surfaces slowed too, and the print
  is 16 s shorter.
- What the nozzle's face planes off a bent layer is given back to the layer over it from every
  pass of that layer, and each pass stands on the cuts of the layer below, not of the pass before.
- `verify` holds each pass to its own filament's melt limit: a print whose first filament melts
  slower than another (PETG, then PLA) was refused where the second ran faster than the first
  allows. On a bent layer, a pass of another material may iron the layer's own beads as its
  first pass may.
- `merge` keeps each pass's material and free strands: programs of several materials merge (they
  were refused), and a free layer stays free. A warp that does not fit the joined carrier is an
  error, no longer a flat layer.
- G-code read back follows a filament change (`M620 S…` to `M621`): the pass after it prints the
  filament its `T…` loads, and the frame's temperatures and detectors are known. layercraft's own
  prints in several filaments read back.
- The motion parameters are checked whole, each one out of range named: the bridge's speed,
  every acceleration, the overhang fan, the wipe and the share retracted before it were not.

### Changed

- The program stage is a list of passes, `"passes"` (a file with `"layers"` still reads), each a
  `Pass` of one material of a layer; `Program::layers()` gives each layer as its passes. A
  violation names the layer by its index and the pass by its place.
- In the API: `finish` is `summarize`, from the planner's times and each material's `Filament`
  (its diameter and melt limit, which was `MoveLimits`); `limit` takes the Z axis's speed apart;
  `verify` takes each material's filament, which the `Envelope` no longer holds; `merge` returns
  a `Result`; `layercraft_gcode::write` takes the summary and the times, and its `Header` each
  material's filament; `layercraft_view::Kind` is `PropertyKind`.
- `merge --colour` takes one colour per material, as `compile` does; the commands share their
  `--out`, `--quality`, `--material`, `--bed` and `--tune`, and `view` takes `--bed` too.
- The thumbnail shades a layer alike in all its passes, and draws arcs as chords within 0.05 mm.

## 0.22.2

### Fixed

- A 3MF transform with a word that is not a number is refused. Before, the word was dropped and
  the other numbers shifted one place: 13 words with one bad word still made the 12 numbers a
  transform needs, and the object was placed wrong without a warning.
- A section that stops at more than 1024 cracks is now an error: the mesh is broken. Before, those
  chains were dropped from the layer, and the warning still said each had been joined.

### Changed

- The sections' stage file names the mesh triangles the leaves could not cut `unsplit_triangles`.
  Files that still say `unsplit_cells` read as before.

## 0.22.1

### Changed

- Bridges, strands over air (the supports' interface among them) and walls hanging past a share
  of their bead get the filament's overhang fan: PETG 90 % from a tenth over air (its fan is 40 %
  elsewhere), PLA 100 % from a half, as its fan already is. The materials declared it, but the
  maker's switch for it was never in their profiles, so it was never applied; the owner chose to
  turn it on.

## 0.22.0

### Changed

- Every default is hard-coded in one file, `apps/layercraft/src/defaults.rs`: the X2D's
  measurements, limits and plates, each quality's and each material's settings, layercraft's own
  choices (bending layers, convection rolls) and the command line's defaults, as typed values
  written in plain units, the qualities and materials each written as another with what differs.
  The owner asked for every setting in one place. Nothing is read from Bambu Studio any more:
  compiles work without it, and the dogfood tests no longer skip. The G-code is the same as
  0.21.1's for every quality, material and plate.
- In a print of several filaments, the chamber is cooled for the one that softens first, at the
  strongest auxiliary fan any asks (PLA's in a PETG print with a PLA interface): it was the first
  filament's alone.
- The settings block a `.gcode.3mf` declares holds what the printer's G-code reads and what the
  print is (38 settings), not the 459 of the maker's profiles.
- `--bed` takes `Textured PEI Plate`, `Cool Plate`, `Engineering Plate` or `High Temp Plate`
  and refuses any other name and a plate the material does not hold to (PETG on the Cool
  Plate); an unknown name printed on the textured plate's temperatures before.
- The template language is its own crate, `layercraft-template` (was `layercraft-machine`); the
  filament-change template reads each filament's pull-backs from per-filament lists.

## 0.21.1

### Changed

- A filament change flushes nothing, and the X2D pulls the old filament back out of the nozzle,
  10 mm for our filaments, before it cuts it (`long_retractions_when_cut`, the printer's way to
  waste less): what little wets the nozzle mixes into the new pass's first beads, the inner
  walls. The owner found even 60 mm³ a change too much purge, three times; this is the setting
  for every print.

## 0.21.0

### Added

- `compile --support-interface N` lays the supports' interface in filament N, in a pass of its
  own on the layers that have it: a filament that does not weld to the part, as PLA under PETG,
  lets the columns come off it by hand. The PETG supports of the USB-C cable support took
  pliers to remove, and the part broke.
- `--material` names one filament per material, comma separated, the last standing for those
  past them (`--material petg-tr,petg-tr,pla`). Each filament prints with its own settings: its
  temperatures, its own item in the printer templates' per-filament lists, its speeds, flow,
  fan and melt limit, and its type, code and density in the package. A change between two
  filaments of one colour but two kinds flushes.

### Changed

- `layercraft_motion::compile` takes one motion field per material and `limit` one set of move
  limits per material, the last standing for those past them. `Settings::heat_for`,
  `scope_for` and `flush` are `Filaments::heat`, `scope` and `flush`, over each filament's
  settings. `SupportParams` has `interface_material`.

## 0.20.1

### Changed

- The first pass after a filament change goes without the part fan, the nozzle as hot as on the
  first layer, back to the filament's own temperature on the next layer: it lays its beads on
  plastic the change, a minute or two, left to cool, and must melt into it. The USB-C cable
  support printed in two PETG broke at its colour boundary, a flat, smooth separation.

## 0.20.0

### Changed

- A support's column is a thin shell: one loop along its edge, stacked layer on layer, and no
  lines inside. Its interface is laid across it the short way, every line running from the loop
  to the loop, so that each rests on the shell at both ends; the first layer of the interface
  spans the column over air, slowly, as a strand on air hangs (`Support::Air`), the next rest on
  it. Before, the interface was hatched over the whole column while the lines under it, 2.5 mm
  apart, did not follow its edge: lines hung past the last one into the air.
- A roof standing on a column is laid as solid, a layer thick, `top_gap` above the column, all of
  it at one height. Before, its middle was laid as hanging strands and the column stopped a
  strand's depth lower, leaving the roof's walls 0.4 mm over the column instead of 0.2.
- The X2D's qualities let a strand held at both ends bridge any length (`bridge_no_support`), as
  the owner has seen the printer do slowly: only what hangs from one side stands on supports.
  A 1.4 mm slot bridged between two posts stood on its own columns before.
- `SupportLines` has no `gap` any more, and `support_base_pattern_spacing` is not read.

## 0.19.0

### Changed

- Supports are no option: whatever a layer cannot bridge stands on columns, always. The
  `--supports` switch of `compile` and `view` and the qualities' `enable_support` are gone, and
  the region and path stages require their support settings. A part that needed supports printed
  without them before, its overhangs laid into the air.
- A part that would hang where no support can stand is refused: when a roof is left over air past
  the columns under it (columns kept on the plate, a gap too wide), the regions stage fails
  naming the layer, its height and the area left hanging, instead of writing a print that would
  surely fail.

## 0.18.4

### Changed

- The X2D's filament change is layercraft's own (`printers/bambu-lab-x2d/filament-change.gcode`)
  instead of the maker's: the same commands for every setting tried, without the maker's
  comments and commented-out commands. Each material and the printer now state the settings it
  reads (the cooling before the new filament prints, the retractions when the filament is cut
  and when it leaves the extruder, the retraction at a change). No G-code of the maker's is used
  any more.
- A colour change flushes 60 mm³ (25 mm of filament) whatever the colours, only enough to prime
  the nozzle, instead of 250 mm³ plus up to 600 more towards a lighter colour: the old colour
  mixes into the new one's first beads, the inner walls, as the owner prefers to wasting
  filament. Grey to pink flushed about 450 mm³ before.
- A filament has no G-code of its own: the `filament_start_gcode` and `filament_end_gcode` hooks
  are gone from the frame, the printer's sequences reading the filament's settings instead. The
  frame no longer gives the variables only the maker's change read (`toolchange_count`, the
  position after the change, the travel points, the feed rates, the prime tower), nor the
  placeholders only its other templates read.

## 0.18.3

### Changed

- The X2D's start is layercraft's own (`printers/bambu-lab-x2d/start.gcode`) instead of the
  maker's: the same commands in the same order, the tune and the logo lamp kept, for every plate
  and its temperature, every part height and every filament type tried, without the maker's
  comments and commented-out commands. Printed on the X2D in PLA: every stage ran in order, from
  the plate checks to the purge line, and the print finished without error.

## 0.18.2

### Changed

- The X2D's layer change is layercraft's own (`printers/bambu-lab-x2d/layer-change.gcode`)
  instead of the maker's: at each layer the same commands, the layer counter, the auxiliary part
  fans held through the filament's first layers, then the printer's own chamber cooling, without
  the maker's comments and empty lines. Each material now states the three settings it reads:
  `close_additional_fan_first_x_layers`, `first_x_layer_fan_speed` and
  `additional_fan_full_speed_layer`. Printed on the X2D in PLA: the auxiliary fans ran at 40 %
  through layer 1 and at 70 % from layer 2, under the printer's chamber cooling.
- In the G-code templates, `{# … #}` is a comment for the template's reader that prints nothing,
  and a line holding only branches and comments leaves no empty line: the maker's start and
  filament change lose their empty lines.

## 0.18.1

### Changed

- The X2D's end is layercraft's own (`printers/bambu-lab-x2d/end.gcode`) instead of the maker's:
  the same heaters and fans off, filament back into the AMS, parked head, lowered plate (now to
  80 mm, or 10 mm under the top of a taller part), reset scales and detectors and air
  purification, with a tune of its own and without the timelapse. Printed on the X2D.

## 0.18.0

### Changed

- The X2D's settings, the printer's, two qualities' and two materials', are layercraft's own, in
  `printers/bambu-lab-x2d/`, and built into it: every computer prints with the same, and there is
  nothing to import or keep in step. `--quality 0.20|0.12` and `--material pla|petg-tr` replace
  `--machine` (`--machine x2d-hq-petg-tr` is now `--quality 0.12 --material petg-tr`), and
  `layercraft machine import` and `machine show` are gone. Until layercraft writes its own
  G-code, the maker's profiles, read from an installed Bambu Studio at each compile, bring the
  start, end, layer-change and filament-change templates. A part compiles to the same file, byte
  for byte, as with the descriptions imported before.

## 0.17.5

### Changed

- Sparse infill is convection rolls by default: `compile` and `view` lay what `--infill rolls`
  laid, and `--infill lines` lays straight lines as before. On a Benchy the print takes 42.5 min
  of motion against 42.6 and 3791 mm of filament against 3809; compiling it takes 108 s against
  92 and holds 1.54 GB against 1.42.

## 0.17.4

### Changed

- A bridge's strands now cross the air as slowly as a wall wholly over it, at the profile's
  last overhang speed (10 mm/s with `0.20mm Standard @BBL X2D`) instead of its bridge speed
  (50 mm/s): on a test of spans from 20 to 200 mm, the strands sagged at 50 mm/s while the walls
  beside them, at 10 mm/s, stayed straight. The bridge speed still caps them. A bridge layer
  takes longer: that test's, 47 min instead of 16.

## 0.17.3

### Fixed

- The nozzle and the bed now take each layer's temperature. The first layer's held for the whole
  print, as nothing set the others: PETG Translucent printed at 250 °C instead of 245 °C.
  The second layer sets the filament's and the plate's other-layer temperatures (`M104`,
  `M140`), and a filament change waits for the new filament's own (`M109`), where the X2D's
  change left the nozzle at the 235 °C its cut cooled it to for the rest of the print.
- A machine description whose nozzle temperatures lie outside the filament's own range is
  refused instead of printed.

## 0.17.2

### Changed

- The README points to SolidCraft's own `main` to look at the stages' `.ply` files, now that it
  draws their edges, faces and named numbers, instead of a branch of a fork.

## 0.17.1

### Changed

- Compiling is much faster again. The Benchy takes 29 s with `--flat` (45 s at 0.12.0, 479 s at
  0.16.1, same machine, same 3606 mm of filament) and 103 s with bent layers (about 8 min at
  0.17.0, same 3578 mm), and no longer spends its time offsetting. A disc offset now goes in
  stages of 0.25 mm, whose erosions add up, so that what is thin dies early instead of its edges
  all crossing; a curve's gentle turns keep one vertex each instead of doubling at every stage;
  and a band's insets each go on from the one before.
- An offset stays within a micrometre of the exact one on both sides, no longer only inside it.

### Fixed

- A `.ply` of the sections, regions or paths draws a bent layer on its bend, as the program's did:
  sections and regions halfway between the layer's top and the one below, beads half their height
  under the top. The README's pictures of the Benchy now show it with its bent layers.
- A band of a dense area could keep a needle a nanometre thin along the area's edge, up to 27 mm
  long, joining two bands into one and changing which beads filled them with the part's rotation.

## 0.17.0

### Fixed

- The 3DBenchy compiles with bent layers again, as any mesh whose top facets overlap on the plate
  or whose outlines run close together does. Since 0.15.0 such a mesh could stop with `a warp is
  not zero along its triangles' outer edges`: the leaves' triangles left gaps up to 13 mm long and
  a micrometre wide between neighbouring pieces, which simplified their shared edges each on its
  own, and overlapped elsewhere. The Benchy lays 3578 mm of filament in 37.8 min of moves (3606 mm
  and 37.6 min with `--flat`); its compile takes 8 min and 2.1 GB.

### Changed

- All the facets' edges now make one planar subdivision, computed in one pass, so that neighbours
  share every corner. Each chain of edges between two junctions is walked once in its fewest
  straight pieces, within a micrometre: Boolean operations move corners up to half of one, which
  a tolerance of a few nanometres mistook for corners of the part.
- Which Delaunay triangles lie on one circle follows from the in-circle determinant's own
  gradient, not a fixed distance: on the test parts, such corners and others lie a thousand times
  apart by this measure.

### Removed

- `layercraft_geom::triangulate_evenly` takes an outline, lines and what to fill, not cells, and
  `Triangles` says how many triangles lie in filled faces and a point inside each face.

## 0.16.2

### Documentation

- The README is rewritten around a table: each thing that sets layercraft apart, beside a
  screenshot of SolidCraft showing the `.ply` files layercraft wrote.

## 0.16.1

### Changed

- A top surface shows no joins it can avoid. There an inset now costs its bending energy,
  `(s/2)∫κ²`, about `π/2` at each corner, and a line's end against the wall a quarter of an end,
  up to a whole one on a bead as short as it is wide. A square or notched top about the crossing
  width, which lay in insets with a diagonal join at each corner, now lies in one family of
  lines. A Scrabble board's cells do, and the rings round their inlays; its ribs keep their insets.
  Solid infill and the first layer are laid as before.

## 0.16.0

### Changed

- A stage file holds its print's triangles once. The section, region, path and program stages
  hold one `carrier`, its `points` and `triangles`: those of the triangulation where some layer
  is bent. Each bent layer's `warp` is its value at each of the carrier's corners, a plain list;
  it held triangles of its own (0.15.0). The ramps' section stage takes 11 MB instead of 30
  (6.8 in 0.14.2), and a wavy plate 100 mm square's 66 MB instead of 176 (45). What is left is
  the values: one at every corner of the carrier for each bent layer, zero where that layer is
  flat. The section stage takes as long and holds as much as before, 289 MB on the wavy plate,
  most of it while the leaves are found.
- Older stage files with bent layers are refused, to be made again; those whose layers are all
  flat still load.
- `merge` joins the programs' carriers. A merged layer is bent where any of its pieces is, their
  warps added on the carriers joined, where their triangles are the same or lie apart on the
  plate. A program whose triangles overlap another's otherwise keeps its bends out, and its beads
  then fail verification.
- `verify` reports a layer whose warp does not fit its program's carrier, and checks its beads as
  on a flat layer.

### Added

- `layercraft_geom::Warp`: a layer's value at each corner of a carrier, flat when it holds none.
  `Carrier::relief` makes it a `Relief`; `Carrier::trim` keeps the triangles where some warp is
  not zero, with the warps on them; `Carrier::union` joins two carriers and tells where the
  other's corners went; `Carrier::len` counts the corners.
- `Sections`, `Regions`, `Paths` and `Program` gain `carrier`, and their layers' `warp` is a
  `Warp`. `MotionError::Geometry` reports a warp that does not fit its carrier.

### Removed

- `Relief::combine`: warps on one carrier add value by value.

## 0.15.0

### Changed

- Bent layers bend on triangles of the part's own, not on a grid laid on the plate. One
  triangulation per print holds the edges and corners of every top facet a leaf may follow and
  reaches as far past them as a leaf may bend; between them it is cut evenly, a cell (0.25 mm on
  the X2D) wide, from an equilateral lattice along each piece's own axes. Every leaf is linear on
  it, so a followed top is met exactly, its creases and ridges too, which the grid's triangles
  cut across: a wedge and a gable lie within a nanometre of their leaves. A part turned, moved or
  mirrored on the plate has its triangles, and its leaves, turned, moved or mirrored with it, to
  0.01 µm: runs of outline points along one line are merged, and ties between equally good
  triangles are broken by the shape itself, corners on one circle fanned from their centre,
  not by the order of the points.
- The mesh is cut along the leaves' triangles by an exact walk: each of its edges is traced
  through them with exact orientation tests, and each of its triangles cut into its parts over
  theirs from those traces alone, so the cut mesh is closed by construction. A triangle seen
  edge-on, its shadow a nanometre wide, is fanned through the points of its edges.
- The face's bounds between two leaves come from the triangles themselves. To a corner `l` off,
  the leaf below may fall `h − t + t·l²/R²` from the one above, `t` the thinnest slab and
  `R² = ρ² + S_v + S_w` the face's reach `ρ` widened by the spreads of the triangles at both
  corners, as the exact mean of the squared distances between two triangles' corners gives it;
  the bound was piecewise linear in `l`, its reach found by bisection on the grid (0.80 mm).
  Under a steep followed top the slabs thicken only as much as these pairs ask. The ironing
  holds a leaf to its depth over `R` per mm between any two corners under the face, and its
  slope to its depth over the coarsest triangles' `R`; it held the slope to its depth over the
  longest path along the grid within the face's reach.
- A top surface on a bent layer is hatched along the fall line of the triangles under it, each
  weighed by its area, where the slope was sampled at points.
- A layer's `warp` in the stage files holds `points`, `triangles` and `values`: the triangles
  where it is not zero, their corners and its value at each. Older files' blocks on a grid read
  as those squares split by their diagonals. Each bent layer holding its own triangles, the files
  grow: the ramps' section stage takes 30 MB instead of 6.8.
- The section stage takes about as long as before, 1.8 s against 1.9 on the ramps, run side by
  side, and 22 s against 25 on a wavy plate 100 mm square, where it holds 289 MB against 169.

### Added

- `layercraft_geom::Carrier`: triangles over the plate that any number of reliefs share
  (`Carrier::new`, `Carrier::relief`), each relief holding only its value at every corner.
  `Relief::new` and `Relief::from_grid` make a relief on a carrier of its own; `facets` and
  `facets_over` give its triangles and their slopes, `values` its values at its carrier's
  corners.
- `layercraft_geom::triangulate_evenly` (`Triangles`): cells of the plate, sharing edges, cut
  into even triangles that meet; `Buckets`, which find the triangles near a point or along a
  segment; and `orientation`, the exact side of a line a point lies on.

### Removed

- `layercraft_geom::Grid`, `Lines`, `Crossing`, `MAX_VALUES` and `levels`: reliefs are on
  triangles of their own.

## 0.14.2

### Fixed

- No more strings across infill: every travel longer than the retraction's minimum retracts and
  lifts, wherever it runs. Moves under the layer above used to go on with the filament under
  pressure, up to 118 mm at a time on a Scrabble board quarter, on the grounds that what oozed
  would be buried; it drew fine strings across the open cells of the sparse infill.
- The nozzle no longer strikes beads it has just laid: a travel that crosses a bead's centre line
  at its own height lifts over it, however short, and the tours avoid such moves first.

### Changed

- The path stage no longer marks moves as staying inside the part (`travel_inside`); it marks the
  moves that cross a laid bead (`travel_crosses`). Length decides retraction in the motion stage.
  
## 0.14.1

### Changed

- A layer's beads are put in order in a fraction of the time, with no more retractions and less
  travel. The search still tries every reversal of a run of beads and every move of up to three
  of them elsewhere, either way round, and now goes on until none shortens the tour, where it
  gave up after 32 passes; but each end of a bead looks only at the ends nearer than its own
  move, and, where that move retracts, at those a hidden move from it reaches, which misses no
  change that shortens the tour. On the board 120 mm square under 16 + 16 ridges, the paths
  stage takes 4 s instead of 169 s, run alongside, its moves retracting 1,651 times instead of
  1,654, over 21.9 m of travel instead of 29.4 m.

## 0.14.0

### Changed

- A lift's helix turns the way the nozzle turns from its last move to the travel it sets off
  into (to the left where it goes straight on or back), so a mirrored part's lifts are
  mirrored; the nozzle's first heading is set by its first move, not by the plate's x axis.
- A layer too short to cool waits at the point nearest the nozzle that lies the clearance from
  every bead, by the hull of its beads, not 10 mm past their x/y box along x or y: turned,
  moved or mirrored with the part, ties going the way the nozzle was heading.
- Convection rolls are made for each solid, over its own sparse areas and in its own frame,
  not one set over the whole plate: a part's rolls no longer change with what else stands on
  the plate, and two parts do not share a grid.
- Seams follow the part, not the plate: a wall loop starts at the concave corner nearest the
  seam of its solid on the layer below, else at the vertex nearest it; on a solid's first layer,
  at the point of its outline farthest along its frame's axis. Holes, inner walls and closed
  beads follow the island's outer seam, and the loops of a mirrored part run the other way. The
  next island is the one whose first bead starts nearest the nozzle, and equally long sweeps are
  ordered by their ends' distance to it, not by plate angle. A solid's islands on one layer
  follow the seams of the layer below, not each other's, each the nearest to its outline; the
  corners of a small round hole, all alike deep, are all candidates for the seam.
- Sparse lines, bridge strands, support lines and the region stage's roofs take their direction
  and phase from the part's own frame (a roof's piece, its own axis and centre), not the plate's
  axes and origin: a part turned, moved or mirrored on the plate has them turned, moved or
  mirrored with it. `bridge_angle` counts its extra 15° candidates from the preferred direction
  and takes the phase of its strands' grid.
- What a part's frame settles is settled by its solid's: what holds together, its islands
  touching on one layer and from each layer to the next, all its layers weighing at once, so it
  stays the same from layer to layer and changes with nothing else on the plate. A frame's
  second axis is the quarter turn its areas skew towards, so a mirrored part has a mirrored
  frame: the dense lines' ties and the line of a symmetric piece of gap fill follow it. Two
  ways along a line tie only where moving the boundary a micrometre could swap them, weighed by
  how far the boundary spreads along that line, so a part that skews only slightly, as two
  posts of unequal depth under a beam, still has its frame mirrored with it.

## 0.13.0

### Changed

- Dense areas are laid alike whichever way the part lies on the plate: every direction their
  beads take comes from the part. Each piece of a top surface or of solid infill takes the
  family of curves that leaves the fewest bead ends, at its edge and against its neighbours,
  and lays least along the dense beads of the layer below: a band narrower than its beads'
  crossing width `W* = v²/a`, across which a bead never reaches its speed (20 mm for the X2D's
  top surface, 6.25 mm inside), in insets of its edge; a wider piece in straight lines along or
  across its own edges, its neighbours' or the beads below it, crossing the layer below. Lines
  of one direction run on from piece to piece, placed by their part. On a Scrabble board each
  ridge was hatched at its own piece's angle, three lines along the ridges one way and dots
  across them the other; every ridge is now laid alike. This replaces the angle chosen for each
  piece among the layer's and its four longest edges' (0.4.10).
- What the insets leave, and any strip no longer than twice as thick as it is, takes one bead
  through its centroid along its own line: its axis of greatest spread or, where it spreads
  alike every way as a square's middle does, the side nearest its part's frame. A square's
  middle was laid in bits whose direction the lattice's rounding chose.
- A part's frame, which turns the convection rolls and settles the dense lines' ties, takes its
  edges' own lines where its areas spread alike every way, as a square's do, instead of the
  plate's axes, and of those the way its areas skew the most.
- On a board 120 mm square and 2 mm thick under 16 + 16 ridges 1.2 mm wide, the paths stage lays
  17,581 beads instead of 25,813 for 301.4 m of bead (303.6 m), in 154 s instead of 216 s run
  side by side: the tour of the plate's top layer, quadratic in its beads, takes nearly all of it.
- `PathParams` gains `crossing` (`Crossing { top, inside, first_layer }`), read from the
  process's speeds and accelerations; `resolution` no longer chooses hatch angles.
  `layercraft_geom::hatch` takes the phase of its lines, and `chordal_axis` the axis of the
  part's frame at a point (`axis_at`), which settles the line of a symmetric piece.

### Added

- `layercraft_geom::disc_offset` and `disc_opening`: a region grown or shrunk with round
  corners, its Minkowski sum with a disc, each arc cut into equal chords within
  `RESOLUTION_MM` of it, the same chords however the region is turned or mirrored.
- `layercraft_geom::Moments`: a region's area, centroid, own lines (`Axes`) and skew, from its
  moments; a moment vanishes where moving the boundary by `RESOLUTION_MM` could cancel it.

### Fixed

- `clip_lines` keeps a ring in one piece through its start.
- The chordal axis turns with its region: triangles whose four corners lie on one circle, as
  along an arc, make one cell, where the lattice's rounding chose the chord between them.

## 0.12.0

### Added

- Several colours on one plate. Each colour the 3MF gives its objects (base materials or colour
  groups, parts of one object included) is a material, printed with its own AMS filament: a
  layer is printed in one pass per material, each walled alone but judged against the whole
  layer (what another material covers is no top surface), and the X2D's own filament change runs
  between passes of different materials, a layer starting with the material the one before
  ended with. The flush grows with how much lighter the new colour is than the old. The plate's
  summary lists every filament, all fed to the first extruder; `--colour` takes one colour per
  material, the 3MF's by default. Merging programs in several materials is not supported yet.

### Changed

- A bare `[name]` of a per-extruder list in the machine's templates prints the item of the
  extruder in use, as the maker's templates expect, not the whole list.

## 0.11.2

### Fixed

- Supports came off only by force: their top stood where the roof's first strands, laid as a
  bridge and hanging a strand's width below the nozzle, land, so the roof was laid hot straight
  onto the interface. The gap `support_top_z_distance` is now air under the lowest strand: with
  0.4 mm strands on 0.2 mm layers, the columns end one layer lower.

## 0.11.1

### Fixed

- A mesh with cracks, where two faces meet along a seam cut into different edges (SolidCraft's
  exports along circles), no longer loses loops: the section chains that stop at a crack are
  joined end to start, the shortest gaps first, instead of being dropped. A layer crossing such a
  seam kept its outline and filled its holes; the clip's screw hole was closed on one layer and
  got supports. The warning names how wide the widest crack closed was.

## 0.11.0

### Added

- Supports. `--supports on` (on `compile` and `view`; by default the process's `enable_support`)
  stands columns under what nothing else holds up. A bead stands while its centre line lies over
  the layer below, so a layer may reach half a bead past it; beyond, it hangs. Strands are laid
  across each hanging piece the way a bridge's are: one held at both ends and no longer than
  the process's `max_bridge_length` bridges (any length with `bridge_no_support`; with the X2D's
  0, every strand is held up), and the band of any other is a roof. Under each roof a column
  stands down to the plate, or onto the part (only the plate with
  `support_on_build_plate_only`), its top `support_top_z_distance` under the roof, which is
  where a strand round from the nozzle, hanging below its layer, lands; `support_bottom_z_distance`
  over the part it stands on, and `support_object_xy_distance` beside it. The columns' top
  `support_interface_top_layers` are their interface. The body is laid in lines
  `support_base_pattern_spacing` apart past their tiling spacing, the same way on every layer,
  so each stands on the one below; the interface across them, `support_interface_spacing` apart;
  both `support_line_width` wide, at `support_speed` and `support_interface_speed`. The regions
  stage holds them as `supports` and `support_interface`, the paths and program stages as the
  roles `support` and `support interface` (codes 10 and 11 in the pictures), and the G-code
  names them as Bambu Studio does. Over the supports the part's first layer is laid as a bridge.
- `compare` and `merge` read Bambu Studio's G-code with supports: its `Support` and
  `Support interface` lines were unknown features.

### Changed

- The regions stage's `support`, the section of the layer below, is now `below`; files with
  `support` still read.

## 0.10.0

### Added

- Free layers. A program's layer may be `"free": true`: its beads follow no top, and each rests
  on the plate or on the beads of the layers before it. This is how a strand climbs over another:
  a plait, a weave, a bead laid across a bead. `z` is the highest the nozzle goes in it, and
  everything else of a layer stays. `verify` holds a free bead to what it rests on, at the end of
  each move and halfway: its tip one bead's height over it, or up to two where the bead is
  stretched across a gap. A free bead through a bead already laid, or hanging higher, is refused,
  and the beads that may be rested on are kept longer. The nozzle's clearance is the same as
  ever. Free layers are written by hand or by an agent as a program stage (`--from program=`);
  nothing in the chain makes them yet.

Releases 0.1.0 to 0.9.0, the pipeline built stage by stage, are in
[docs/changelog-0.1-to-0.9.md](docs/changelog-0.1-to-0.9.md).
