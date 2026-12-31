# Changelog

Versions are numbered MAJOR.MINOR.PATCH. Before 1.0, MINOR means new functions and PATCH fixes, and the file format can change between MINOR versions. The manual in `docs/` describes the functions in full.

## 0.3.0

### Name and licence
- The program is now called ctrl3CAD, before it was ctrl3D. Files (`.ctrl3d`, `.ctrl3dasm`, `.ctrl3ddrw`), settings, the library and the name of the executable stay as they were. OPC UA nodes are called `ctrl3CAD.<name>`.
- The program is under the GNU LGPL 2.1 or later.

### Chains, belts and cable carriers
- Roller chains (ISO 606), conveyor chains (ISO 1977), leaf chains (ISO 4347), Gall chains (DIN 8150), timing belts, V-belts and cable carriers: designed, rated and led round any number of wheels, moving link by link with the joints.
- Sprockets, pulleys, sheaves and taper bushes as parts, with drawings and DXF.
- MCP: `chain`, `belt`, `lift_chain`, `cable_carrier`.

### Machine elements
- A Machine tab with what a machine is built of, worked out and modelled: shafts (DIN 743, deflection, critical speed, workshop drawing), bearing life (ISO 281), keys, press fits, splines, clamping elements, jaw, bellows and disc couplings, preloaded bolts (VDI 2230), O-ring grooves, springs, gas springs, shock absorbers, pneumatic cylinders, grippers and suction cups.
- Belt, roller and chain conveyors from length, width, load and speed, with a geared motor chosen from the library, legs, drive, guards over the points that draw in, and drawing.
- Machine fences with doors, safety distances (ISO 13857, ISO 13855) and tolerance chains.
- Strength of a part by finite elements: stresses, movement, buckling and natural frequencies of the open part, its faces held and loaded.
- The library has bearings of all kinds, shaft nuts, collars, seals, springs, cylinders with their mountings, grippers, clamps, plungers, handles, hinges, feet and castors.
- A cylinder's model moves: its rod slides in the body, with a motion there and back.
- MCP: `stress_analysis` and one tool for every machine element.

### Parts and the window
- Colours of single faces: saved, written to STEP, and kept on their face when a later change renumbers the faces.
- Opacity of parts, 5 to 100 %. Glass and clear plastics among the materials. Videos of a motion show it too.
- Properties of parts and assemblies (File > Properties): part number, description, finish, supplier and your own.
- Features can be dragged to another place in the tree, but not before what they depend on.
- Several faces can be selected with Shift or Ctrl. Linear patterns can follow the directions of the sketch.
- View cube, with its corner and the place of the view bar chosen in the settings.
- The toolbar is split into Assembly, Piping, HVAC, Electrical, Hydraulics and Motion tabs, so nothing is hidden. A checked icon is orange.
- An imported STEP file can be turned and shifted (MCP `import_step`: `turn`, `shift`).
- Open takes STEP files; files on the command line or double-clicked are opened.
- Patterns of many holes and forms are many times faster.
- Drawings of large assemblies no longer end the program on macOS: the threads that work them out had too little stack.

### Assemblies
- A STEP assembly can be taken apart into parts and sub-assemblies with their names and colours (MCP `import_step_assembly`).
- Mates to straight and round edges and to corners, in any pair with faces. A component is first only shifted to its place and turned only when it has to be.
- STEP export of assemblies with names, colours and sub-assemblies, every part once: the file of a hall is almost ten times smaller.
- Interference lists all components that run into each other; parts that only touch are no longer reported. How deep a part may go into another follows from the mesh at that place, not from the size of the parts, so a screw through a large plate without a hole is found, and a part wholly inside another one too. Clashes checks routes, ducts, trays, platforms and equipment with their clearance.

### Sheet metal
- Edge flanges on every kind of edge: walls on walls, tabs in windows, round edges, collars on holes, rolled parts and sheets drawn from their edge; with gaps, mitres, reliefs, return lips, gussets and corner closing.
- Hems: open, teardrop and rolled, also on round edges, on each other and all the way round.
- Sketched bends, jogs, a box in one step, and forms: round, louver, slot, bridge or an outline of your own.
- Patterns and mirrors of walls, bends and forms.
- Any plate, several features or a STEP import, can be turned into sheet. Imported bent, rolled and conical parts unfold.
- Cuts drawn on the flat pattern stay when the part is bent, across bends and on round edges too.
- Bend data for the press brake, K-factor from the bend deduction, messages about walls that run into the sheet.
- Nesting of flat patterns for laser, plasma and water jet, with DXF and PDF for every sheet.

### Weldments and steel
- Welded frames as separate bars: ends fitted to the bars they run into, corners where one bar runs through, I beams and channels, end caps and gussets, a bill with cutting plan and weld list, and an assembly with the welds as solids.
- Sections with all their properties as in the steel tables: IPE, IPN, HEA, HEB, HEM, UPE, UPN, square, rectangular and round tubes, angles and flats, with their rounded corners.
- Members checked to EN 1993-1-1, classes 1 to 4, with buckling, lateral torsional buckling and bending with compression.
- Joint Check to EN 1993-1-8: bolts, welds, end plates, fin plates, web angles, header plates, beam and column splices, column bases with anchors to EN 1992-4, bracing, and the eaves and ridge of a frame. Each with a report in PDF, a 3D model and a drawing.
- Steel Structures: a whole hall from one set of inputs. Loads to EN 1991 with earthquake and impact, second order analysis, sizes found by themselves, all joints, secondary steel, cladding, gates and windows, gutters, foundations with reinforcement, floor slab and fire resistance.
- Monopitch and duopitch roofs, several naves, bays of different length, lean-tos, and mezzanines with stairs.
- A bill with your own prices, saved as a workbook with formulas.
- Crane runways with fatigue, tube trusses and joints, beams on concrete walls, stairs and platforms on their own.
- NC files (DSTV) of bars and plates, and wrap-around templates for round tubes.
- IFC4 export for architects and structural engineers.
- Overlaps in the models of halls and joints removed: bars of a strip foundation in the bends of their hoops, bars of a block in each other's bends, cleats of the jambs without a hole for one of the rail's bolts, washers on a neighbouring diagonal when the cells of a bracing differ, nuts in the web plates of a column between two aisles, the lowest purlins in the box gutter, bolts of sag rods in a rail of thicker sheet, and posts of a sloped truss that went into its top chord.
- A hall or a frame as a structural model (IFC4) for a structural program: bars, hinges, supports, load cases and combinations.
- A hall's wall with several crosses over one another has a strut between them; without it the columns between two naves were bent.

### Drawings
- Drawings as documents (`*.ctrl3ddrw`) with sheets by ISO, ASME, DIN, STN and JIS; output to PDF, DXF, DWG, SVG and paper.
- Projected, section, offset, aligned, half, broken-out, removed, revolved, detail, auxiliary, broken, cropped and exploded views, flat patterns, and alternate positions of assemblies.
- Smart, automatic, model, baseline, chain, ordinate and chamfer dimensions, hole callouts and tables, tolerances and fits to ISO 286.
- Geometric tolerances, datums, surface finish, welding symbols, weld beads, threads to ISO 6410, centre lines, hatching by material.
- Parts lists of your own shape with sub-assemblies, balloons by themselves, tables, revision tables.
- Title Block Editor, templates, layers, drawing by hand, and DXF and DWG files laid on a sheet.
- Bodies that are only a mesh, robots among them, are drawn in views with their outlines and hidden lines.
- A view whose exact outlines cannot be worked out is made from the mesh instead of staying empty, and lines that came out far off the body are left out.
- Dimensions that lost their edge after a change of the model are found and put back.
- The threads of screws, nuts and holes hidden behind other parts are no longer drawn over them; with the view's hidden lines on they are dashed.
- Auto Balloons keeps the balloons apart where the sheet's edge cuts their rows and columns off.
- Drawings of large assemblies: projections side by side and kept on the disk, a sheet that zooms at once.
- Greek letters are written properly in PDF; texts on the screen keep their width as in the PDF.
- The signs of depth, counterbore and countersink are drawn in tables and every other text of a sheet, not only in notes; the exports wrote a question mark for them.

### Piping and plant
- Pipes, fittings, flanges, gaskets, bolts, valves, supports and equipment to EN and ASME, with a flange generator.
- Pipe routes through points, picked and dragged in the model or found by the program, several lines at once. Butt-welded steel, PE, PVC, threaded steel and copper; bent pipe, weldolets, insulation, supports, springs, slope, vents and drains, instruments.
- Pipe racks, with supports of the routes on their beams.
- Checks of collisions, wall thickness, expansion, supports, stresses, nozzle loads and pressure test, and a finite element analysis with friction and wind.
- Isometrics, spools, weld logs, material lists, line lists, PCF, and an editable P&ID of the plant.
- Flow and pressure loss, and the operating point of a pump with its NPSH.
- HVAC ducts, cable trays with cable lengths, hydraulics with power units and ISO 1219 diagrams, electrical panels with wiring and an export for plan32.
- Platforms, stairs and ladders to EN ISO 14122, and layout drawings of the plant.

### Motion
- Timeline of the motion through the poses: poses dragged in time, values of joints changed by the mouse, standing in a pose, running through without a stop, even speed, and times fitted to the speeds of the joints.
- Move Tool: the end of an arm brought to a place and a direction, typed, in steps or square onto a clicked face, also in a straight line. Arms dragged by the mouse can keep their direction.
- Revolute and prismatic joints, coupled by ratios; arms dragged by their end; poses and motion between them; collisions while moving, with a stop.
- Drives from motor to load: steady state, sizing in time, winders, diagrams with ISO 3952-1 symbols.
- Motion studies with video, growing rolls, running belts and states of sensors.
- Rails, carriages, ball screws and whole linear axes with their life; motors, servo motors and planetary gearboxes in the library.
- Gears: spur, helical, internal, bevel, worm, racks and planetary sets with an exact involute and strength to ISO 6336.
- Sensors that switch by the geometry, a signal bus with exchange for TIA Portal, PLCopen XML, ctrl32 and plan32.
- Virtual drives (CiA 402, PROFIdrive) and virtual commissioning over Modbus TCP and OPC UA, encrypted too; the ctrl32 project of the machine's PLC.
- G-code (LinuxCNC / ISO, Fanuc, Marlin) on the machine in the assembly.

### Robots
- 79 robots of KUKA, ABB, FANUC, Universal Robots, Yaskawa, Stäubli and Kawasaki, six of them delta robots, in their makers' colours.
- Robot programs taught on the model, with grippers, tools, frames, external axes, conveyors, cameras, calibration, and paths planned around collisions.
- Welding with weaving, painting, drilling, machining and 3D printing from G-code.
- Export for KUKA, ABB, FANUC, Universal Robots, Yaskawa, Stäubli, Kawasaki, Denso, Epson, Comau, Nachi, Mitsubishi and Doosan, and as G-code.
- Live links to KUKA RSI, ABB EGM, FANUC Stream Motion and Universal Robots, tried against simulated controllers.
- ROS: import of URDF and xacro, export of a ROS 2 package, a live link over rosbridge.

### Library and render
- Choosing a variant in Library to Download, as a maker's configurator does it: a box for size, power, torque, speed, ratio, mounting, brake and what else the maker offers; each choice leaves on the others only what goes with it (MCP `library_choose`).
- A maker's own model is fetched when it is looked at, without downloading its package. A package can keep its models apart, in a store of its maker's; they come one by one, or all of them with *With all 3D models*.
- Save As in Library to Download: the model as STEP, a maker's own one just as the maker gave it, or the drawing as PDF, DXF, DWG or SVG.
- The Parker NX and SMH servo motors of the library in their variants, 1821 in all: feedback, brake, connection, protection, flange and shaft; 1031 of them with Parker's own 3D models.
- A product's model as a small `*.glb` for web pages (MCP `library_product`, `view`).
- Library to Download: robots, motors, gearboxes and aluminium profiles with their makers' values, searched, downloaded and updated from the program (Tools menu; MCP `library`, `drive_sizing`).
- Every product of the library has a 3D model to turn and a drawing with its main dimensions; motors and gearboxes go into an assembly as parts (MCP `library_product`).
- A package can carry the maker's own model of a motor or a gearbox: it is shown, drawn with its dimensions and placed instead of the simplified one, with its STEP file beside the part. The library says of every drive whether its 3D model is original or generated, can show only packages with original ones, and the part keeps it in its property *3D model*.
- An imported STEP file that has changed on the disk is read again, without starting the program anew.
- Parker SMH and NX servo motors with Parker's own 3D models. Dimensions of a drawing hold on to the broken edges of such a model and still say what the maker's dimension sheet does.
- Geared motors: with feet or a flange, the housing of their gears, the motor behind it and its terminal box at the side, in the model and the drawing. *Drive Sizing* takes them by the torque and the speed of their output. NORD NORDBLOC.1, sizes SK 072 to SK 973, 0.12 to 37 kW.
- Motors with a tapped face (B14) in the drawing, the torque of their own brake among the values, the terminal box where the catalogue has it. NORD IE3 anew from the current catalogue: 65 motors with 2, 4 and 6 poles, 0.12 to 55 kW, B3, B5 and B14, with and without a brake.
- Flanges with more than four holes. NORD UNICASE geared motors in the library, SK 02 to SK 103 with two and three stages, 0.12 to 55 kW, with feet or a flange.
- Geared motors with their output beside the motor or square to it, with a solid or a hollow shaft, a flange, feet, threads in the side or an eye against turning, in the model and the drawing. In the library: NORD parallel shaft SK 0182.1 to SK 11382.1, helical bevel NORDBLOC.1 and UNICASE SK 9012.1 to SK 9096.1, helical worm SK 02040.1 to SK 43125 and UNIVERSAL worm SK 1SMI.
- The other builds of these motors: a single stage, gears before the gears, in line or as a worm across, a shrink disc under its cover, feet at the sides for a wall, threads in the face at any angles, a square flange with slots. In the library: NORD NORDBLOC.1 SK 071.1 to SK 1071.1, UNIVERSAL SK 1SI, and the double helical, parallel shaft, bevel and worm geared motors down to a tenth of a turn a minute.
- IEC motors in the library, with feet (B3) or a flange (B5): one motor in the list for each mounting.
- Drive Sizing chooses from the downloaded motors and gearboxes.
- 65 aluminium profiles with T-slots by item, Bosch Rexroth, MiniTec and OpenBuilds: a piece of any length with its drawing and section values, and bars of a Structural Member.
- Aluminium Frame (Weldments tab; MCP `profile_frame`): posts, beams on every level, brackets with screws and T-nuts, feet and caps, with the cut list, the bars to buy, the mass and the sag under load.
- My parts: parts and bodies of your own in the library, in categories.
- Render with a choice of lights and backgrounds, a transparent one too, glass, and a better smoothing of the grain.

### Fixes
- Drawings: of circles about one centre each dimension shows its own diameter; before, a second one could show the size of the first.
- Drawings: threads repeated by a pattern or a mirror are drawn, and Auto Dimension calls them by the thread (6× M6). It puts the diameters where they cover least.
- An assembly with a robot can be moved to another folder or computer and the robot still moves.
- MCP: a missing argument is named.
- Suppressing the only wall a mirror or pattern repeated no longer crashes the program.
- The server's answers are no longer broken by a note of the geometry kernel at STEP export.
- Long notes in the Parameters panel are no longer cut off, and the panel does not push the model aside.
- Fields that are switched off are grey.

## 0.2.0

### Parts
- Smart Dimension: the straight distance of two points, a point and a line or two parallel lines, the angle of two lines, and dimensions between two things made by clicking the second.
- Dimensions from straight edges of the model in a sketch. A slanted line can be dimensioned horizontally or vertically; dimension texts can be dragged.
- Driven dimensions, and colours that show what the sketch still leaves free.
- The first dimension of a new part scales the sketch to the typed size (can be switched off).
- A sketch on a face follows the face, and dimensions from the model follow the model.
- Faint guide lines while drawing.
- Measuring of parts and assemblies with Smart Dimension outside a sketch.
- Ribs, threads with a real helix, tapped holes.
- Sheet metal: base flange, flat pattern and DXF. Weldments: structural members with mitred corners and a cut list.
- STL export for 3D printing. Duplicating of sketches, planes and features.
- After a change a part is rebuilt only from the changed feature on.

### Assemblies
- Tangent mate, also from inside.
- A click always picks the component under the cursor. Dragging shows a live preview in very large assemblies.
- Hiding, showing and moving components of large assemblies is several times faster. Meshes are kept on the disk, so a large assembly opens again quickly, and a click on a model with millions of triangles no longer freezes.
- FreeCAD import of bodies with a long history is many times faster (80 features: 51 s to 4.7 s).
- Library of standard parts: screws, nuts, washers, pins, keys, retaining rings, bearings, bearing units and steel sections, ISO or DIN, with pictures.

### Program
- Installer for Windows, also without administrator rights.
- Photorealistic render with studio light, soft shadows, reflections and smoothing of the grain; it runs in the background.
- On laptops with two graphics cards the faster one is asked for.
- Green tick to confirm the work in hand, a menu on the right button in the tree, panning with the right button.
- Base planes hide after the first sketch. Zoom to fit centres the model.

## 0.1.0

The first numbered release. A test build for Windows; Linux and macOS were built in CI only.

### Parts
- Sketches with lines, rectangles, circles, arcs, slots, trimming, corner fillets, offsets, mirroring and construction lines, dimensions and relations, on any flat face or reference plane.
- Extrude, cut, revolve, sweep, loft, holes, fillet, chamfer, shell, draft, patterns, mirror, reference planes.
- Material, colour, volume, mass, measuring.

### Assemblies
- Components from parts, assemblies and STEP files; coincident, distance, concentric, parallel, perpendicular and angle mates; dragging.
- STEP import, and export of parts and assemblies.
- FreeCAD import with the feature history where it can be converted.

### Program
- Display by the graphics card, several open documents, a settings window, a small toolbar at the cursor.
- English, Slovak, Czech, German, Polish, Hungarian, French, Spanish and Italian.
- MCP server for AI agents.

### Known limits
- No ribs, tangent mates, sheet metal, weldments or final render.
- A sketch does not follow the face it was drawn on.
- Translations other than Slovak and English were not checked by native speakers.
