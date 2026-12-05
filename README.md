# CenterScribe Pro

CenterScribe Pro is a rigid two-pin twist-to-center marking jig with an integrated downward end lip for parallel edge-offset scribing. It is an unprinted parametric prototype. Its theoretical continuous geometric stock range is 16.821 mm to 94 mm, computed from the fixed pin spans, 6.0 mm pin diameter, and documented 65 degree maximum twist. That range is not a measured accuracy claim.

## What is included

- `cad/centerscribe_body.stl` - rigid beam with downward end lip, center bore, four guide bores, and four offset lead holes, 4388 triangles
- `cad/centerscribe_guide_pins.stl` - spaced pair of shouldered guide pins, 2240 triangles
- `cad/centerscribe_pencil_collet.stl` - split pinch-clamp hex collet with an M3 screw clearance bore and captive hex-nut pocket, 580 triangles
- `cad/centerscribe_zero_support_plate.3mf` - three-object print-orientation plate candidate
- `cad/generate_centerscribe.py` - parametric generator using deterministic custom meshing plus manifold3d boolean geometry for the collet
- `cad/dimensions.json` - dimensions, tolerances, hardware data, mesh statistics, plate layout, and print settings
- `cad/render_centerscribe_hero.py` - Blender script for the labeled CAD hero render
- `docs/render_hero_cad.png` - explicitly labeled CAD render, not printed-part evidence
- `tests/verify_stls.py` - pure Python binary STL and 3MF geometry verification suite
- `index.html`, `styles.css`, `app.js` - offline interactive SVG geometry explorer

## Mechanical design

### Rigid two-pin centering

The beam has two symmetric pairs of guide bores. The inner pair is centered at x = +/-27 mm for a 54 mm pin-center span. The outer pair is centered at x = +/-50 mm for a 100 mm pin-center span. Both pairs are on y = 0, and the center bore is at x = 0, exactly midway between either symmetric pair.

The model uses vertical 6.0 mm diameter pins contacting vertical board edges. For a selected pin span, the transverse pin-center span is the stock width plus one pin diameter. Twisting the rigid beam reduces the transverse span. The documented geometric limit is 65 degrees of twist.

| Pin pair | Pin-center span | Geometric width range | Intended use |
| --- | ---: | ---: | --- |
| Inner | 54 mm | 16.821 mm to 48 mm | narrow stock |
| Outer | 100 mm | 36.262 mm to 94 mm | wide stock |

The ranges overlap, so the theoretical geometric coverage is continuous from 16.821 mm through 94 mm. Physical grip, printed bore size, pin straightness, user pressure, and marking accuracy remain untested.

### Downward lip edge reference

The edge-reference feature is not a recessed pocket. It is an integrated downward end lip. The reference plane is x = -64 mm. The lip material occupies x = -68 mm to -64 mm, y = 0 mm to 20 mm, and z = -6 mm to 0 mm in use coordinates. That gives a 20 mm long vertical contact band extending 6 mm below the board-contact face, with 120 mm2 of nominal vertical contact area.

Four small through-holes at y = 10 mm are provided for a nominal 2.0 mm lead or scriber. Their printed diameter is 2.6 mm. Their centers are exactly 5, 10, 15, and 20 mm inside the lip reference plane. They are intentionally not full-size pencil bores because four full-size bores spaced 5 mm apart cannot have printable walls.

During centering, the lip end should trail outside the stock so it does not become an unintended reference. During edge-offset marking, register the lip reference face flush against the board edge and use the selected small lead hole.

### Pinch-clamp pencil collet

The center collet is no longer only a split slip-fit sleeve. It has a parallel 1.045869 mm split running from the hex pencil socket through the positive-x clamp face. The rectangular upper boss forms the two clamp ears. A standard M3 screw passes across the split through a printable teardrop clearance bore with a 3.4 mm nominal circular target and a 3.41 mm minimum inscribed diameter in the CAD mesh. The screw threads into a standard M3 hex nut seated in a 5.8 mm across-flats hex pocket. Tightening the screw draws the ears together and closes the split around the pencil.

The nut pocket is open on the outer clamp face so the nut can be inserted. Its hex shape resists nut rotation, and the engaged screw captures the nut axially. The nominal screw path requires 15.5 mm to pass through a 2.4 mm thick nut, so an M3x16 mm screw is the nominal minimum. Hardware is not part of the printed mesh. Screw length, nut fit, clamping force, and pencil slip resistance are unmeasured and must be checked on a real print.

The M3 clearance bore uses a compensated 24-facet circular arc spanning 270 degrees, closed by two steep 48.3 degree facets into a pointed floor in use coordinates. The collet is inverted for printing, so that pointed floor becomes the bore ceiling. The polygon is compensated so its chord flats preserve the 3.4 mm nominal clearance circle after binary STL serialization; its widest faceted extent is 3.4265 mm. The nut pocket keeps upper hex flats for anti-rotation while its lower pointed floor is steepened to 47 degrees, so the inverted print orientation has zero strict over-45-degree downward area in the verification scan. This is still only a geometric zero-support candidate until a real slicer preview and print are checked.

## Fits and printable features

| Feature | Nominal CAD dimension |
| --- | ---: |
| Beam thickness | 8.0 mm |
| Beam overall plan including lip | 132 x 40 mm |
| Beam overall height including downward lip | 14.0 mm |
| Center bore | 12.4 mm diameter |
| Collet lower shank | 12.0 mm diameter |
| Center bore radial slip clearance | 0.2 mm nominal |
| Guide bores | 6.4 mm diameter |
| Guide pin unribbed shafts | 6.0 mm diameter |
| Guide pin shaft radial clearance | 0.2 mm nominal |
| Guide pin rib crests | 6.5 mm diameter |
| Guide pin rib nominal radial interference | 0.05 mm |
| Guide pin positive shoulder | flat annular seat at z = 8 mm |
| Guide pin full-diameter contact below board face | 11.5 mm |
| Collet height | 20.0 mm |
| Collet clamp boss plan | 20.2 x 16.0 mm |
| Collet hex socket | 7.4 mm across flats |
| Nominal hex pencil size | 7.0 mm across flats |
| Minimum collet shank wall at a hex corner | 1.727608 mm |
| Minimum load-bearing collet wall or clearance wall | 1.5 mm |
| Parallel collet split width | 1.045869 mm |
| M3 clearance bore nominal circular target | 3.4 mm diameter |
| M3 clearance bore minimum inscribed circle | 3.41 mm diameter |
| M3 clearance bore widest faceted extent | 3.4265 mm |
| M3 nut pocket | 5.8 mm across flats x 2.9 mm deep |
| Standard M3 hex nut assumed | 5.5 mm across flats x 2.4 mm thick |
| Nut pocket flat clearance | 0.15 mm per side |

The collet has a straight vertical hex socket through the full part height. The rectangular upper clamp boss forms a broad positive shoulder at z = 8 mm. The guide pins also have flat positive shoulders at z = 8 mm, so their protrusion depth does not depend on the small retention ribs.

## Print notes

- Material. PETG preferred for the body and pins. PETG or a nylon-like flexible filament is preferred for the collet. PLA is acceptable for a first fit check but may be less tolerant of repeated clamping.
- Layer height. 0.2 mm.
- Body. 4 perimeters and 35 percent infill.
- Pins. 60 percent infill.
- Collet. 4 perimeters and 30 percent infill.
- Orientation. Use the orientations in `cad/centerscribe_zero_support_plate.3mf` and `cad/dimensions.json`.
- Supports. The supplied 3MF is arranged as a zero-support orientation candidate. Open it in a slicer and inspect the actual sliced preview before printing, especially the horizontal M3 bore and nut pocket.
- Fit work. Lightly deburr bore rims, test-fit one pin and the collet on scrap, and measure printed features with calipers before use. Do not force the M3 nut into a shrunken pocket; measure and correct the print honestly.

The STL files are already in print orientation with zmin exactly zero on broad planar faces. Use-coordinate dimensions remain documented in `cad/dimensions.json`: z = 0 is the board-contact face, positive z passes upward through the beam, and negative z protrudes below the board-contact face. The 3MF uses the same print-oriented meshes.

## Use sequence

1. Print one body, one guide-pin pair file, and one collet. Provide one M3 hex nut and one M3x16 mm screw separately.
2. Measure the printed bores, pin shafts, collet shank, nut pocket, clamp bore, and lip before assembly.
3. Press the two guide pins into either the inner pair or the outer pair until their flat shoulders seat on the beam top.
4. Insert the M3 hex nut into the collet pocket and start the M3 screw from the opposite clamp face. Keep the clamp loose while inserting the pencil.
5. Push the collet shank into the center bore until its shoulder seats. Tighten the M3 screw only enough to stop pencil slip, then measure and record any sanding, reaming, or hardware substitution.
6. For centering, place the beam on the stock with the lip end trailing outside the stock edge. Twist the beam until the two pins contact opposite edges, then mark through the center bore or clamped collet.
7. For edge-offset marking, place the lip reference face flush against the board edge. Put a nominal 2.0 mm lead or scriber through the selected 5, 10, 15, or 20 mm hole and pull along the edge.
8. Check the first line with a ruler or calipers before relying on the jig.

## Verification

Run both commands from the project folder. Generation requires Python 3 with the `numpy` and `manifold3d` packages; the shipped STL and 3MF files can be used without regenerating them.

```sh
python3 cad/generate_centerscribe.py
python3 tests/verify_stls.py
```

The verification suite parses the binary STL files and the 3MF archive directly. It checks exact byte lengths, degenerate triangles, manifold edge counts, winding and stored normals, positive signed volumes, connected component counts, guide-bore symmetry, center and offset hole geometry, downward lip geometry, pin shoulder and contact geometry, collet shoulder and wall dimensions, split width and alignment, M3 clearance-bore geometry, direct multi-plane maximum-inscribed-circle measurement of that bore against an M3 screw cylinder, captive-nut pocket depth and screw reach, print-orientation horizontal downfaces, 3MF object placement, ASCII text, offline behavior, and honesty placeholders.

## Offline geometry explorer

Open `index.html` in a browser. The page has no external fonts, scripts, images, or network calls. Use the "Run 30s Judge Demo" button to see 18 mm plywood, a 38 mm 2x4, a 72 mm rail, and all four edge-offset holes. The animation is a geometric concept model, not evidence of physical accuracy.

## Status

Unprinted parametric prototype. Mesh geometry is programmatically verified, and the 3MF placement is geometrically checked. Slicing, printing, measurement, physical fit, clamping force, pencil slip resistance, and marked-line accuracy evidence are still required before relying on the jig or publishing print-performance claims.
