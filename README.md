# CenterScribe Pro

CenterScribe Pro is a rigid two-pin twist-to-center marking jig with an integrated downward end lip for parallel edge-offset scribing. It is an unprinted parametric prototype. Its theoretical continuous geometric stock range is 16.821 mm to 94 mm, computed from the fixed pin spans, 6.0 mm pin diameter, and documented 65 degree maximum twist. That range is not a measured accuracy claim.

## What is included

- `cad/centerscribe_body.stl` - rigid beam with downward end lip, center bore, four guide bores, and four offset lead holes, 3332 triangles
- `cad/centerscribe_guide_pins.stl` - spaced pair of shouldered guide pins, 2240 triangles
- `cad/centerscribe_pencil_collet.stl` - split slip-fit hex collet with straight vertical socket, 1438 triangles
- `cad/centerscribe_zero_support_plate.3mf` - three-object print-orientation plate candidate
- `cad/generate_centerscribe.py` - pure Python standard-library parametric generator
- `cad/dimensions.json` - dimensions, tolerances, mesh statistics, plate layout, and print settings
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

## Fits and printable features

| Feature | Nominal CAD dimension |
| --- | ---: |
| Beam thickness | 8.0 mm |
| Beam overall plan including lip | 132 x 40 mm |
| Beam overall height including downward lip | 14.0 mm |
| Center bore | 11.8 mm diameter |
| Collet lower shank | 11.4 mm diameter |
| Center bore radial slip clearance | 0.2 mm nominal |
| Guide bores | 6.4 mm diameter |
| Guide pin unribbed shafts | 6.0 mm diameter |
| Guide pin shaft radial clearance | 0.2 mm nominal |
| Guide pin rib crests | 6.5 mm diameter |
| Guide pin rib nominal radial interference | 0.05 mm |
| Guide pin positive shoulder | flat annular seat at z = 8 mm |
| Guide pin full-diameter contact below board face | 11.5 mm |
| Collet height | 14.0 mm |
| Collet hex socket | 7.4 mm across flats |
| Nominal hex pencil size | 7.0 mm across flats |
| Minimum collet shank wall at a hex corner | 1.428 mm |
| Minimum split chord width at the socket flat | 0.825 mm |

The collet has a straight vertical hex socket through the full part height. It has no internal funnel or internal overhang. The wider upper head forms a positive shoulder at z = 8 mm. The guide pins also have flat positive shoulders at z = 8 mm, so their protrusion depth does not depend on the small retention ribs.

## Print notes

- Material. PETG preferred for the body and pins. PETG or a nylon-like flexible filament is preferred for the collet. PLA is acceptable for a first fit check.
- Layer height. 0.2 mm.
- Body. 4 perimeters and 35 percent infill.
- Pins. 60 percent infill.
- Collet. 4 perimeters and 30 percent infill.
- Orientation. Use the orientations in `cad/centerscribe_zero_support_plate.3mf` and `cad/dimensions.json`.
- Supports. The supplied 3MF is arranged as a zero-support orientation candidate. Open it in a slicer and inspect the actual sliced preview before printing.
- Fit work. Lightly deburr bore rims, test-fit one pin and the collet on scrap, and measure printed features with calipers before use.

The STL files use work coordinates rather than print orientation. In those coordinates z = 0 is the board-contact face, positive z passes upward through the beam, and negative z protrudes below the board-contact face. The 3MF rotates the parts so broad flat faces are on the plate.

## Use sequence

1. Print one body, one guide-pin pair file, and one collet.
2. Measure the printed bores, pin shafts, collet shank, and lip before assembly.
3. Press the two guide pins into either the inner pair or the outer pair until their flat shoulders seat on the beam top.
4. For centering, place the beam on the stock with the lip end trailing outside the stock edge. Twist the beam until the two pins contact opposite edges, then mark through the center bore or collet.
5. For edge-offset marking, place the lip reference face flush against the board edge. Put a nominal 2.0 mm lead or scriber through the selected 5, 10, 15, or 20 mm hole and pull along the edge.
6. Check the first line with a ruler or calipers before relying on the jig.

## Verification

Run both commands from the project folder.

```sh
python3 cad/generate_centerscribe.py
python3 tests/verify_stls.py
```

The verification suite parses the binary STL files and the 3MF archive directly. It checks exact byte lengths, degenerate triangles, manifold edge counts, winding and stored normals, positive signed volumes, connected component counts, guide-bore symmetry, center and offset hole geometry, downward lip geometry, pin shoulder and contact geometry, collet wall dimensions, 3MF object placement, ASCII text, offline behavior, and honesty placeholders.

## Offline geometry explorer

Open `index.html` in a browser. The page has no external fonts, scripts, images, or network calls. Use the "Run 30s Judge Demo" button to see 18 mm plywood, a 38 mm 2x4, a 72 mm rail, and all four edge-offset holes. The animation is a geometric concept model, not evidence of physical accuracy.

## Status

Unprinted parametric prototype. Mesh geometry is programmatically verified, and the 3MF placement is geometrically checked. Slicing, printing, measurement, physical fit, and marked-line accuracy evidence are still required before relying on the jig or publishing print-performance claims.
