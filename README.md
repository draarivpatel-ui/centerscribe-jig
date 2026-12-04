# CenterScribe Pro

Auto-centering and parallel edge-offset marking jig for workshop stock from 12 mm to 90 mm wide.

## What is included

- `cad/centerscribe_body.stl` - symmetric dual-leg scribe body, 7280 triangles
- `cad/centerscribe_guide_pins.stl` - spaced pair of stepped press-fit guide pins, 2048 triangles
- `cad/centerscribe_pencil_collet.stl` - split friction collet, 1292 triangles
- `cad/generate_centerscribe.py` - pure Python standard-library parametric generator
- `cad/dimensions.json` - dimensions, tolerances, mesh statistics, and print settings
- `tests/verify_stls.py` - pure Python binary STL geometry verification suite
- `index.html`, `styles.css`, `app.js` - offline interactive SVG judge demo

## Key dimensions

- Board width range: 12 mm to 90 mm
- Body thickness: 8.0 mm
- Body print orientation: large flat face on the build plate
- Spring form: mirrored 5.0 mm wide serpentine flex legs
- Center bore: 7.4 mm diameter
- Center bore design clearance: 0.2 mm radial clearance around a nominal 7.0 mm pencil
- Guide bores: 6.5 mm diameter at x = +/-45.0 mm
- Guide pin shafts: 6.0 mm nominal diameter
- Guide pin print clearance: 0.25 mm radial clearance
- Edge offset reference planes: exactly 5, 10, 15, and 20 mm from the x=0 scribe centerline
- Edge offset recesses: 6.0 mm deep from the top, with a continuous 2.0 mm lower floor
- Collet shank: 7.2 mm diameter lower shank
- Collet pencil socket: 7.2 mm across flats for a nominal 7.0 mm hex pencil
- Collet lead channel: 2.2 mm diameter for a nominal 2.0 mm lead holder

## Print notes

- Material: PETG preferred for the body, pins, and collet; PLA is acceptable for a first fit check
- Layer height: 0.2 mm
- Supports: none
- Body perimeters: 4
- Body infill: 35 percent
- Pin infill: 60 percent
- Collet perimeters: 3
- Print all parts in the orientations stored in `cad/dimensions.json`
- Test-fit one pin and the collet before marking a workpiece
- Lightly deburr the bore edges; do not ream the bores unless the printed fit is too tight

## Use sequence

1. Press the two guide pins into the mirrored guide bores.
2. Place the body flat on the board with the pins touching opposite edges.
3. Let the mirrored flex legs settle against the stock.
4. Put a pencil or lead holder through the center bore or collet.
5. Pull the jig along the board to draw the centerline.
6. For edge-offset marking, register the required 5, 10, 15, or 20 mm stepped reference plane against the edge.

## Verification

Run both commands from the project folder:

```sh
python3 cad/generate_centerscribe.py
python3 tests/verify_stls.py
```

The verification suite parses the binary STL files directly. It checks exact byte lengths, degenerate triangles, manifold edge counts, winding and stored normals, positive signed volumes, connected component counts, guide-bore symmetry, bore diameters, pin clearance geometry, collet features, and exact 5/10/15/20 mm reference planes.

## Offline demo

Open `index.html` in a browser. The page has no external fonts, scripts, images, or network calls. Use the "Run 30s Judge Demo" button to see 18 mm plywood, a 38 mm 2x4, a 72 mm rail, and all four edge-offset steps.

## Status

Parametric prototype. The mesh is programmatically verified, but a real printed test fit is still required before relying on the jig for accurate layout work.
