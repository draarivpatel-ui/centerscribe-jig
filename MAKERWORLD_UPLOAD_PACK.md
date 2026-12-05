# MakerWorld Upload Pack - CenterScribe Pro

This is a draft upload pack only. Unprinted parametric prototype. Replace every photo placeholder with real printed-part photographs and edit every claim so it matches the measured physical build. No print photos are fabricated here. The CAD render in `docs/render_hero_cad.png` is not printed-part evidence.

## Title options

- CenterScribe Pro - Rigid Two-Pin Centering and Offset Marking Jig
- CenterScribe Pro - Twist-to-Center Scribe with Pinch-Clamp Pencil Collet
- Rigid Two-Pin Workshop Scribe for Narrow and Wide Stock

## Student voice prompts

The student must rewrite these in their own words before posting. They are prompts, not paste-ready personal statements.

- What workshop measuring problem motivated the jig?
- Why did the design move away from flexible legs and toward a rigid symmetric two-pin beam?
- Why does the center bore sit midway between the selected pin pair?
- Why does the edge-offset feature use a real downward lip instead of recessed top planes?
- Why are the offset features small lead holes rather than closely spaced full-size pencil bores?
- Why does the collet use an M3 pinch screw and nut instead of relying on a loose slip fit?
- What changed after measuring the first printed body, pins, collet, and clamp hardware?
- What still needs improvement after real use on scrap stock?

## Short description draft bullets

Edit these only after comparing them with the printed part.

- Rigid symmetric two-pin twist-to-center workshop marking jig concept
- Inner 54 mm and outer 100 mm pin-center spans
- Theoretical continuous geometric stock range of 16.821 mm to 94 mm, not a measured accuracy claim
- Integrated downward end lip with a 20 mm long vertical contact band
- 5, 10, 15, and 20 mm edge-offset holes for a nominal 2.0 mm lead or scriber
- Split pinch-clamp collet for a nominal 7.0 mm hex pencil
- Uses one separate M3 hex nut and one M3x16 mm screw to close the collet split
- Three-object 3MF arranged as a zero-support orientation candidate

## Required real photo placeholders

[INSERT REAL PRINTED PHOTO 1]

Caption placeholder. Top view of the printed body, guide pins, collet, M3 screw, and M3 nut laid out on a real board.

[INSERT REAL PRINTED PHOTO 2]

Caption placeholder. The two guide pins contacting opposite edges while a clamped pencil or collet marks the centerline.

[INSERT REAL PRINTED PHOTO 3]

Caption placeholder. Close view of the downward lip registered against a board edge with a lead or scriber in one offset hole.

## Suggested detail shots after real printing

- Calipers across the center bore
- Calipers across one guide pin shaft and one rib crest
- Calipers across the collet shank
- Calipers or a fit check across the M3 nut pocket and clearance bore
- Guide pin shoulder seated flat on the beam top
- Collet shoulder seated flat on the beam top
- M3 nut seated in the hex pocket and M3 screw installed across the split
- Pencil clamping check, including any measured slip or movement
- Downward lip flush against a board edge
- One marked centerline on 18 mm plywood
- One marked centerline on a 38 mm 2x4
- One marked centerline on a 72 mm rail
- One offset line using the 10 mm hole
- A measured comparison between the marked line and the intended center or offset

## Upload description bullets

Do not paste these until the printed part has been measured and the wording is still true.

- Rigid beam with no flexible centering members
- Two symmetric pin pairs at +/-27 mm and +/-50 mm from the beam centerline
- 6.4 mm guide bores for nominal 6.0 mm pin shafts
- Flat positive pin shoulders control protrusion depth
- Two shallow 6.5 mm rib crests per pin provide light nominal retention interference
- Theoretical continuous geometric stock range of 16.821 mm to 94 mm under the documented 65 degree twist model
- Integrated downward end lip protrudes 6 mm below the board-contact face
- Lip reference face has a 20 mm long vertical contact band
- 2.6 mm offset holes for a nominal 2.0 mm lead or scriber at exactly 5, 10, 15, and 20 mm from the lip face
- 12.4 mm center bore with a 12.0 mm collet shank, a nominal 0.2 mm radial slip clearance
- Split collet uses a straight vertical 7.4 mm across-flats hex socket for a nominal 7.0 mm hex pencil
- Parallel 1.045869 mm collet split is closed by one M3 screw across the clamp ears
- 3.4 mm nominal teardrop M3 clearance bore with a 3.41 mm minimum inscribed diameter in the CAD mesh, plus a 5.8 mm across-flats captive hex-nut pocket
- Requires one separate M3 hex nut and one M3x16 mm screw; hardware fit is untested
- Minimum collet shank wall at a hex corner is 1.727608 mm in CAD
- Binary STL meshes are watertight and manifold in the included verification suite
- Parametric Python generator included; regeneration uses numpy and manifold3d

## Print settings to paste after slicer validation

- Material. PETG preferred for the body and pins. PETG or a nylon-like flexible filament for the collet. PLA is acceptable for a first fit check.
- Layer height. 0.2 mm.
- Supports. The supplied 3MF is arranged as a zero-support orientation candidate. Confirm the real sliced preview before printing or publishing this line, especially the horizontal M3 bore and nut pocket.
- Body. 4 perimeters and 35 percent infill.
- Pins. 60 percent infill.
- Collet. 4 perimeters and 30 percent infill.
- Orientation. Use the orientations in `centerscribe_zero_support_plate.3mf` and `dimensions.json`.
- Post-processing. Light deburring only unless measured printed fits require otherwise. Record any reaming or sanding honestly.

## Assembly notes

1. Print one body, one guide-pin pair file, and one collet. Provide one M3 hex nut and one M3x16 mm screw separately.
2. Remove the parts only after the bed has cooled.
3. Measure printed holes, shafts, the collet nut pocket, and the clearance bore before assembly.
4. Deburr bore rims lightly.
5. Press the guide pins into either the inner or outer mirrored bore pair until the flat shoulders seat on the beam top.
6. Insert the M3 nut into the hex pocket and start the screw from the opposite clamp face. Keep it loose while inserting the pencil.
7. Push the collet shank into the center bore until its shoulder seats, then tighten the M3 screw only enough to stop pencil slip. Record the actual hardware length and any fit correction.
8. For centering, twist the rigid beam until the pins contact opposite board edges. Keep the lip end trailing outside the stock.
9. For edge offsets, register the downward lip face against the edge and use the selected small lead hole.
10. Test on scrap stock and measure the first line before marking a final workpiece.

## Accuracy note bullets to include

- Printed workshop jig, not a precision metrology tool
- STL geometry is verified programmatically, but geometry verification is not physical accuracy evidence
- The 16.821 mm to 94 mm range is a theoretical geometric capacity calculation, not a precision claim and not a measured marking-accuracy claim
- Printer scaling, material shrinkage, bore fit, pin straightness, nut-pocket fit, clamping force, user pressure, and lead diameter can affect the final mark
- Measure a test line before production use

## License decision placeholder

MIT, matching the root `LICENSE` file, unless the student chooses a different license before upload.

## Do not include

- Invented print photos
- Claims that a physical print was tested before it really was
- Claims that the zero-support orientation succeeded before the sliced result and printed part are checked
- Claims that the collet clamps tightly or resists pencil slip before that is measured
- Claims of measured centering accuracy without caliper or ruler evidence
- School name, home address, or other personal information
- Local computer paths
- Contest registration claims unless the student actually submits it
