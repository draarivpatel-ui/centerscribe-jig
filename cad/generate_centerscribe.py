#!/usr/bin/env python3
"""Parametric STL and 3MF generator for CenterScribe Pro.

The generator uses manifold3d boolean geometry for the pinch-clamp collet and
otherwise uses deterministic standard-library mesh construction.  It writes
three binary STL files, a zero-support print-plate 3MF, and dimensions.json.
Meshes are validated for paired edges, consistent winding, positive signed
volume, and non-degenerate triangles before any file is written.

STL coordinates are print coordinates: each printable part is rotated from
its use pose onto a broad flat face and translated so its minimum z is exactly
zero.  The use-coordinate dimensions remain documented in dimensions.json.
The 3MF uses the same print-oriented meshes and lays them out on one plate.
"""

import argparse
import json
import math
import struct
import zipfile
from collections import defaultdict
from pathlib import Path

try:
    import numpy as np
    from manifold3d import CrossSection, FillRule, Manifold, OpType
except ImportError as exc:
    raise SystemExit("CenterScribe generation requires the numpy and manifold3d Python packages") from exc

# Body design, millimetres.  x is along the rigid beam and across the board
# when the beam is untwisted, y is along the beam width, and z is upward from
# the board-contact face in use.
BODY_THICKNESS = 8.0
PLATE_XMIN = -64.0
PLATE_XMAX = 64.0
PLATE_YMIN = -20.0
PLATE_YMAX = 20.0
LIP_XMIN = -68.0
LIP_REFERENCE_X = -64.0
LIP_YMIN = 0.0
LIP_YMAX = 20.0
LIP_ZMIN = -6.0
LIP_CONTACT_LENGTH = LIP_YMAX - LIP_YMIN
LIP_DEPTH = -LIP_ZMIN

# The rigid twist-to-center beam has two symmetric pin spans.  The pins are
# 6.0 mm diameter cylinders, so the transverse pin-center span must be the
# stock width plus one pin diameter.
INNER_PIN_X = 27.0
OUTER_PIN_X = 50.0
PIN_CENTER_Y = 0.0
INNER_PIN_SPAN = INNER_PIN_X * 2.0
OUTER_PIN_SPAN = OUTER_PIN_X * 2.0
GUIDE_PIN_SHAFT_DIAMETER = 6.0
GUIDE_PIN_SHAFT_RADIUS = GUIDE_PIN_SHAFT_DIAMETER / 2.0
MAX_TWIST_DEGREES = 65.0
GUIDE_BORE_DIAMETER = 6.4
GUIDE_BORE_RADIUS = GUIDE_BORE_DIAMETER / 2.0
GUIDE_RIB_CREST_DIAMETER = 6.5
GUIDE_RIB_CREST_RADIUS = GUIDE_RIB_CREST_DIAMETER / 2.0
GUIDE_SHAFT_RADIAL_CLEARANCE = round((GUIDE_BORE_DIAMETER - GUIDE_PIN_SHAFT_DIAMETER) * 0.5, 6)
GUIDE_RIB_RADIAL_INTERFERENCE = round((GUIDE_RIB_CREST_DIAMETER - GUIDE_BORE_DIAMETER) * 0.5, 6)

# The center collet is deliberately larger than the original prototype so its
# hex socket keeps a true 1.5 mm minimum shank wall at the hex corners.
CENTER_BORE_DIAMETER = 12.4
CENTER_BORE_RADIUS = CENTER_BORE_DIAMETER / 2.0
CENTER_BORE_FACETS = 48
COLLET_SHANK_DIAMETER = 12.0
COLLET_SHANK_RADIUS = COLLET_SHANK_DIAMETER / 2.0
COLLET_RADIAL_CLEARANCE = round((CENTER_BORE_DIAMETER - COLLET_SHANK_DIAMETER) * 0.5, 6)
COLLET_HEIGHT = 20.0
COLLET_SHANK_LENGTH = BODY_THICKNESS
COLLET_HEAD_XMIN = -7.0
COLLET_HEAD_XMAX = 13.2
COLLET_HEAD_HALF_WIDTH_Y = 8.0
COLLET_SHANK_SEGMENTS = 72
COLLET_SLIT_HALF_WIDTH = COLLET_SHANK_RADIUS * math.sin(2.0 * math.pi / COLLET_SHANK_SEGMENTS)
COLLET_SLIT_WIDTH = COLLET_SLIT_HALF_WIDTH * 2.0
PENCIL_HEX_ACROSS_FLATS = 7.4
NOMINAL_PENCIL_ACROSS_FLATS = 7.0

# M3 pinch-clamp hardware.  The screw axis is y, tangent to the parallel split,
# so tightening the screw pulls the two slit faces toward one another.
PINCH_SCREW_CENTER_X = 8.2
PINCH_SCREW_CENTER_Z = 14.5
M3_SCREW_MAJOR_DIAMETER = 3.0
M3_CLEARANCE_RADIUS = 1.7
M3_CLEARANCE_FACET_MARGIN = 0.005
M3_CLEARANCE_INSCRIBED_RADIUS = M3_CLEARANCE_RADIUS + M3_CLEARANCE_FACET_MARGIN
M3_CLEARANCE_ARC_SEGMENTS = 24
M3_CLEARANCE_ARC_SPAN_RAD = 1.5 * math.pi
M3_CLEARANCE_INSCRIBED_COMPENSATION = 1.0 / math.cos(
    M3_CLEARANCE_ARC_SPAN_RAD / (2.0 * M3_CLEARANCE_ARC_SEGMENTS)
)
M3_CLEARANCE_POLYGON_RADIUS = M3_CLEARANCE_INSCRIBED_RADIUS * M3_CLEARANCE_INSCRIBED_COMPENSATION
M3_CLEARANCE_APEX_DEPTH = 1.5 * M3_CLEARANCE_POLYGON_RADIUS
M3_NUT_ACROSS_FLATS = 5.5
NUT_POCKET_ACROSS_FLATS = 5.8
NUT_POCKET_DEPTH = 2.9
NUT_POCKET_BACK_Y = COLLET_HEAD_HALF_WIDTH_Y - NUT_POCKET_DEPTH
NUT_POCKET_FLAT_CLEARANCE = round((NUT_POCKET_ACROSS_FLATS - M3_NUT_ACROSS_FLATS) * 0.5, 6)
NUT_POCKET_CIRCUMRADIUS = NUT_POCKET_ACROSS_FLATS / math.sqrt(3.0)
NUT_POCKET_SAFE_CHAMFER_DEGREES = 47.0
NUT_POCKET_LOWER_APEX_DEPTH = (
    NUT_POCKET_CIRCUMRADIUS * 0.5
    + (NUT_POCKET_ACROSS_FLATS * 0.5) * math.tan(math.radians(NUT_POCKET_SAFE_CHAMFER_DEGREES))
)
M3_NUT_NOMINAL_THICKNESS = 2.4
M3_MINIMUM_SCREW_LENGTH = 16.0

# The four small offset holes are for a 2.0 mm lead or scribe point.  Their
# centers are exactly 5, 10, 15, and 20 mm inside the fixed lip reference
# face.  They are intentionally not full-size pencil bores: four full-size
# bores spaced 5 mm apart cannot coexist with printable walls.
OFFSET_HOLE_DIAMETER = 2.6
OFFSET_HOLE_RADIUS = OFFSET_HOLE_DIAMETER / 2.0
OFFSET_HOLE_Y = 10.0
OFFSET_DISTANCES = [5.0, 10.0, 15.0, 20.0]
OFFSET_HOLE_XS = [LIP_REFERENCE_X + value for value in OFFSET_DISTANCES]

LARGE_HOLE_FACETS = 24
SMALL_HOLE_FACETS = 8

# Orthogonal union rectangles: (xmin, xmax, ymin, ymax).  The upper layer is
# the rectangular beam plus the vertical end flange.  The lower layer is only
# the downward edge-registration lip.
UPPER_RECTS = [
    (PLATE_XMIN, PLATE_XMAX, PLATE_YMIN, PLATE_YMAX),
    (LIP_XMIN, LIP_REFERENCE_X, LIP_YMIN, LIP_YMAX),
]
LOWER_RECTS = [
    (LIP_XMIN, LIP_REFERENCE_X, LIP_YMIN, LIP_YMAX),
]

CENTER_HOLE = {
    "name": "center_bore",
    "cx": 0.0,
    "cy": 0.0,
    "radius": CENTER_BORE_RADIUS,
    "square_half": 7.4,
    "facets": CENTER_BORE_FACETS,
}
GUIDE_HOLES = []
for pair_name, xpos in (("inner", INNER_PIN_X), ("outer", OUTER_PIN_X)):
    for side, sign in (("left", -1.0), ("right", 1.0)):
        GUIDE_HOLES.append(
            {
                "name": side + "_" + pair_name + "_guide_bore",
                "cx": sign * xpos,
                "cy": PIN_CENTER_Y,
                "radius": GUIDE_BORE_RADIUS,
                "square_half": 4.3,
                "facets": LARGE_HOLE_FACETS,
            }
        )
OFFSET_HOLES = []
for index, xpos in enumerate(OFFSET_HOLE_XS):
    OFFSET_HOLES.append(
        {
            "name": "offset_%d_mm_lead_hole" % int(OFFSET_DISTANCES[index]),
            "cx": xpos,
            "cy": OFFSET_HOLE_Y,
            "radius": OFFSET_HOLE_RADIUS,
            "square_half": 1.9,
            "facets": SMALL_HOLE_FACETS,
        }
    )
BODY_HOLES = [CENTER_HOLE] + GUIDE_HOLES + OFFSET_HOLES


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vcross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vlength(a):
    return math.sqrt(vdot(a, a))


def clean_float(value):
    rounded = round(float(value), 6)
    return 0.0 if rounded == -0.0 else rounded


class Mesh:
    def __init__(self, name):
        self.name = name
        self.vertices = []
        self.triangles = []
        self._vertex_index = {}

    def vertex(self, point):
        key = tuple(clean_float(axis) for axis in point)
        index = self._vertex_index.get(key)
        if index is None:
            index = len(self.vertices)
            self._vertex_index[key] = index
            self.vertices.append(key)
        return index

    def add_triangle(self, a, b, c):
        ia = self.vertex(a)
        ib = self.vertex(b)
        ic = self.vertex(c)
        if ia == ib or ib == ic or ic == ia:
            return
        pa = self.vertices[ia]
        pb = self.vertices[ib]
        pc = self.vertices[ic]
        if vlength(vcross(vsub(pb, pa), vsub(pc, pa))) < 1.0e-9:
            return
        self.triangles.append((ia, ib, ic))

    def add_oriented_quad(self, corners, outward_normal):
        normal = vcross(vsub(corners[1], corners[0]), vsub(corners[2], corners[0]))
        ordered = list(corners)
        if vdot(normal, outward_normal) < 0.0:
            ordered = [corners[0], corners[3], corners[2], corners[1]]
        self.add_triangle(ordered[0], ordered[1], ordered[2])
        self.add_triangle(ordered[0], ordered[2], ordered[3])

    def bounding_box(self):
        xs = [p[0] for p in self.vertices]
        ys = [p[1] for p in self.vertices]
        zs = [p[2] for p in self.vertices]
        return {
            "min": [min(xs), min(ys), min(zs)],
            "max": [max(xs), max(ys), max(zs)],
            "size": [max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)],
        }

    def signed_volume(self):
        volume = 0.0
        for ia, ib, ic in self.triangles:
            a = self.vertices[ia]
            b = self.vertices[ib]
            c = self.vertices[ic]
            volume += vdot(a, vcross(b, c)) / 6.0
        return volume

    def validate(self):
        problems = []
        undirected = defaultdict(int)
        directed = defaultdict(int)
        adjacency = defaultdict(list)
        for triangle_index, tri in enumerate(self.triangles):
            for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
                key = (a, b) if a < b else (b, a)
                undirected[key] += 1
                directed[(a, b)] += 1
                adjacency[key].append(triangle_index)

        open_edges = [edge for edge, count in undirected.items() if count != 2]
        if open_edges:
            problems.append("edge count is not exactly two on %d edges" % len(open_edges))
        mismatched = 0
        for (a, b), count in directed.items():
            if directed.get((b, a), 0) != count:
                mismatched += 1
        if mismatched:
            problems.append("directed edge winding mismatch on %d edges" % mismatched)

        parent = list(range(len(self.triangles)))

        def find(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def union(a, b):
            ra = find(a)
            rb = find(b)
            if ra != rb:
                parent[rb] = ra

        for triangles in adjacency.values():
            if len(triangles) == 2:
                union(triangles[0], triangles[1])
        components = len({find(index) for index in range(len(self.triangles))}) if self.triangles else 0
        volume = self.signed_volume()
        if volume <= 0.0:
            problems.append("signed volume is not positive")
        return {
            "watertight_edge_pairs": not open_edges,
            "consistent_outward_winding": mismatched == 0,
            "positive_signed_volume": volume > 0.0,
            "signed_volume_mm3": round(volume, 3),
            "connected_components": components,
            "problems": problems,
        }


def write_binary_stl(mesh, path):
    header_text = ("CenterScribe Pro " + mesh.name).encode("ascii", "replace")[:80]
    header = header_text + b" " * (80 - len(header_text))
    with open(str(path), "wb") as handle:
        handle.write(header)
        handle.write(struct.pack("<I", len(mesh.triangles)))
        for ia, ib, ic in mesh.triangles:
            a = mesh.vertices[ia]
            b = mesh.vertices[ib]
            c = mesh.vertices[ic]
            normal = vcross(vsub(b, a), vsub(c, a))
            length = vlength(normal)
            unit = (normal[0] / length, normal[1] / length, normal[2] / length)
            handle.write(struct.pack("<12fH", *(unit + a + b + c), 0))
    return 84 + len(mesh.triangles) * 50


def unique_sorted(values):
    result = sorted({clean_float(value) for value in values})
    filtered = []
    for value in result:
        if not filtered or abs(value - filtered[-1]) > 1.0e-6:
            filtered.append(value)
    return filtered


def inside_rect(x, y, rect):
    return rect[0] < x < rect[1] and rect[2] < y < rect[3]


def inside_any_rect(x, y, rects):
    return any(inside_rect(x, y, rect) for rect in rects)


def radial_square_insertions(hole):
    """Return x and y coordinates needed on a square hole boundary."""
    cx = hole["cx"]
    cy = hole["cy"]
    half = hole["square_half"]
    segments = hole["facets"]
    x_values = []
    y_values = []
    for index in range(segments):
        theta = 2.0 * math.pi * index / segments
        c = math.cos(theta)
        s = math.sin(theta)
        scale = half / max(abs(c), abs(s))
        bx = cx + scale * c
        by = cy + scale * s
        if abs(c) >= abs(s) - 1.0e-12:
            y_values.append(by)
        if abs(s) >= abs(c) - 1.0e-12:
            x_values.append(bx)
    return x_values, y_values


def locate_line(lines, value):
    target = clean_float(value)
    best = min(range(len(lines)), key=lambda index: abs(lines[index] - target))
    if abs(lines[best] - target) > 1.0e-5:
        raise RuntimeError("required grid line %r is missing" % target)
    return best


def perimeter_loop(xs, ys, x0, x1, y0, y1):
    xv = [x for x in xs if x0 - 1.0e-7 <= x <= x1 + 1.0e-7]
    yv = [y for y in ys if y0 - 1.0e-7 <= y <= y1 + 1.0e-7]
    if len(xv) < 2 or len(yv) < 2:
        raise RuntimeError("hole square is not represented in the grid")
    loop = []
    for x in xv:
        loop.append((x, y0))
    for y in yv[1:]:
        loop.append((x1, y))
    for x in reversed(xv[:-1]):
        loop.append((x, y1))
    for y in reversed(yv[1:-1]):
        loop.append((x0, y))

    deduplicated = []
    for point in loop:
        key = (clean_float(point[0]), clean_float(point[1]))
        if not deduplicated or key != deduplicated[-1]:
            deduplicated.append(key)
    if len(deduplicated) > 1 and deduplicated[0] == deduplicated[-1]:
        deduplicated.pop()
    if len(deduplicated) < 8:
        raise RuntimeError("hole perimeter has too few points")
    return deduplicated


def body_grid_and_holes():
    x_values = []
    y_values = []
    for rect in UPPER_RECTS:
        x_values.extend([rect[0], rect[1]])
        y_values.extend([rect[2], rect[3]])
    for hole in BODY_HOLES:
        cx = hole["cx"]
        cy = hole["cy"]
        half = hole["square_half"]
        x_values.extend([cx - half, cx + half])
        y_values.extend([cy - half, cy + half])
        insert_x, insert_y = radial_square_insertions(hole)
        x_values.extend(insert_x)
        y_values.extend(insert_y)

    xs = unique_sorted(x_values)
    ys = unique_sorted(y_values)
    hole_blocks = []
    hole_cell_set = set()
    for hole in BODY_HOLES:
        cx = hole["cx"]
        cy = hole["cy"]
        half = hole["square_half"]
        x0 = cx - half
        x1 = cx + half
        y0 = cy - half
        y1 = cy + half
        ix0 = locate_line(xs, x0)
        ix1 = locate_line(xs, x1)
        iy0 = locate_line(ys, y0)
        iy1 = locate_line(ys, y1)
        block = (ix0, ix1, iy0, iy1, hole)
        hole_blocks.append(block)
        for ix in range(ix0, ix1):
            for iy in range(iy0, iy1):
                hole_cell_set.add((ix, iy))
                xm = (xs[ix] + xs[ix + 1]) * 0.5
                ym = (ys[iy] + ys[iy + 1]) * 0.5
                if not inside_any_rect(xm, ym, UPPER_RECTS):
                    raise RuntimeError(hole["name"] + " reinforcing square is not fully inside the body")
    return xs, ys, hole_blocks, hole_cell_set


def add_circular_hole(mesh, xs, ys, block, z0, z1, emit_bottom, emit_top):
    ix0, ix1, iy0, iy1, hole = block
    cx = hole["cx"]
    cy = hole["cy"]
    radius = hole["radius"]
    x0 = xs[ix0]
    x1 = xs[ix1]
    y0 = ys[iy0]
    y1 = ys[iy1]
    boundary = perimeter_loop(xs, ys, x0, x1, y0, y1)
    circle = []
    for px, py in boundary:
        theta = math.atan2(py - cy, px - cx)
        circle.append((cx + radius * math.cos(theta), cy + radius * math.sin(theta)))

    count = len(boundary)
    for index in range(count):
        nxt = (index + 1) % count
        b0 = boundary[index]
        b1 = boundary[nxt]
        c0 = circle[index]
        c1 = circle[nxt]
        if emit_top:
            mesh.add_oriented_quad(
                [(b0[0], b0[1], z1), (b1[0], b1[1], z1), (c1[0], c1[1], z1), (c0[0], c0[1], z1)],
                (0.0, 0.0, 1.0),
            )
        if emit_bottom:
            mesh.add_oriented_quad(
                [(b0[0], b0[1], z0), (b1[0], b1[1], z0), (c1[0], c1[1], z0), (c0[0], c0[1], z0)],
                (0.0, 0.0, -1.0),
            )

        midx = (c0[0] + c1[0]) * 0.5
        midy = (c0[1] + c1[1]) * 0.5
        inward = (cx - midx, cy - midy, 0.0)
        mesh.add_oriented_quad(
            [(c0[0], c0[1], z0), (c1[0], c1[1], z0), (c1[0], c1[1], z1), (c0[0], c0[1], z1)],
            inward,
        )


def build_body_mesh():
    xs, ys, hole_blocks, hole_cell_set = body_grid_and_holes()
    nx = len(xs) - 1
    ny = len(ys) - 1
    mesh = Mesh("centerscribe_body")

    layers = [
        {
            "z0": LIP_ZMIN,
            "z1": 0.0,
            "rects": LOWER_RECTS,
            "holes": False,
        },
        {
            "z0": 0.0,
            "z1": BODY_THICKNESS,
            "rects": UPPER_RECTS,
            "holes": True,
        },
    ]

    def cell_xy(ix, iy):
        return (xs[ix] + xs[ix + 1]) * 0.5, (ys[iy] + ys[iy + 1]) * 0.5

    def in_hole_block(ix, iy):
        return (ix, iy) in hole_cell_set

    def regular_solid(layer_index, ix, iy):
        if ix < 0 or iy < 0 or ix >= nx or iy >= ny:
            return False
        layer = layers[layer_index]
        if layer["holes"] and in_hole_block(ix, iy):
            return False
        xm, ym = cell_xy(ix, iy)
        return inside_any_rect(xm, ym, layer["rects"])

    def connected_material(layer_index, ix, iy):
        if ix < 0 or iy < 0 or ix >= nx or iy >= ny:
            return False
        layer = layers[layer_index]
        if layer["holes"] and in_hole_block(ix, iy):
            return True
        xm, ym = cell_xy(ix, iy)
        return inside_any_rect(xm, ym, layer["rects"])

    for layer_index, layer in enumerate(layers):
        z0 = layer["z0"]
        z1 = layer["z1"]
        for iy in range(ny):
            y0 = ys[iy]
            y1 = ys[iy + 1]
            for ix in range(nx):
                if not regular_solid(layer_index, ix, iy):
                    continue
                x0 = xs[ix]
                x1 = xs[ix + 1]

                above = layer_index + 1 < len(layers) and connected_material(layer_index + 1, ix, iy)
                below = layer_index > 0 and connected_material(layer_index - 1, ix, iy)
                if not above:
                    mesh.add_oriented_quad(
                        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],
                        (0.0, 0.0, 1.0),
                    )
                if not below:
                    mesh.add_oriented_quad(
                        [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)],
                        (0.0, 0.0, -1.0),
                    )

                if not connected_material(layer_index, ix + 1, iy):
                    mesh.add_oriented_quad(
                        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],
                        (1.0, 0.0, 0.0),
                    )
                if not connected_material(layer_index, ix - 1, iy):
                    mesh.add_oriented_quad(
                        [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],
                        (-1.0, 0.0, 0.0),
                    )
                if not connected_material(layer_index, ix, iy + 1):
                    mesh.add_oriented_quad(
                        [(x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)],
                        (0.0, 1.0, 0.0),
                    )
                if not connected_material(layer_index, ix, iy - 1):
                    mesh.add_oriented_quad(
                        [(x0, y0, z0), (x0, y0, z1), (x1, y0, z1), (x1, y0, z0)],
                        (0.0, -1.0, 0.0),
                    )

        if layer["holes"]:
            for block in hole_blocks:
                ix0, ix1, iy0, iy1, _hole = block
                any_above = False
                any_below = False
                for ix in range(ix0, ix1):
                    for iy in range(iy0, iy1):
                        if layer_index + 1 < len(layers) and connected_material(layer_index + 1, ix, iy):
                            any_above = True
                        if layer_index > 0 and connected_material(layer_index - 1, ix, iy):
                            any_below = True
                add_circular_hole(mesh, xs, ys, block, z0, z1, not any_below, not any_above)

    return mesh


def profile_point(profile, index, segment, segments):
    radius, z = profile[index]
    theta = 2.0 * math.pi * segment / segments
    return (radius * math.cos(theta), radius * math.sin(theta), z)


def add_revolved_profile(mesh, profile, segments):
    def nonzero(index):
        return profile[index][0] > 1.0e-7

    for band in range(len(profile) - 1):
        lower_nonzero = nonzero(band)
        upper_nonzero = nonzero(band + 1)
        for segment in range(segments):
            nxt = (segment + 1) % segments
            tri2 = None
            if lower_nonzero and upper_nonzero:
                p00 = profile_point(profile, band, segment, segments)
                p01 = profile_point(profile, band, nxt, segments)
                p11 = profile_point(profile, band + 1, nxt, segments)
                p10 = profile_point(profile, band + 1, segment, segments)
                tri1 = (p00, p01, p11)
                tri2 = (p00, p11, p10)
            elif lower_nonzero and not upper_nonzero:
                tri1 = (
                    profile_point(profile, band, segment, segments),
                    profile_point(profile, band, nxt, segments),
                    profile_point(profile, band + 1, 0, segments),
                )
            elif not lower_nonzero and upper_nonzero:
                tri1 = (
                    profile_point(profile, band, 0, segments),
                    profile_point(profile, band + 1, nxt, segments),
                    profile_point(profile, band + 1, segment, segments),
                )
            else:
                continue
            mesh.add_triangle(*tri1)
            if tri2 is not None:
                mesh.add_triangle(*tri2)


def shifted_copy(mesh, source, dx):
    for ia, ib, ic in source.triangles:
        pa = source.vertices[ia]
        pb = source.vertices[ib]
        pc = source.vertices[ic]
        mesh.add_triangle((pa[0] + dx, pa[1], pa[2]), (pb[0] + dx, pb[1], pb[2]), (pc[0] + dx, pc[1], pc[2]))


def build_single_guide_pin():
    # Use coordinates.  The positive flange shoulder is the flat annular
    # surface at z=8, exactly on the top face of the 8 mm beam.  The shaft
    # passes through the beam and the full-diameter contact cylinder extends
    # 11.5 mm below the board-contact face before the lead-in taper.
    profile = [
        (0.0, -13.0),
        (1.2, -12.8),
        (2.4, -12.2),
        (3.0, -11.5),
        (3.0, 3.2),
        (GUIDE_RIB_CREST_RADIUS, 3.45),
        (GUIDE_RIB_CREST_RADIUS, 4.05),
        (3.0, 4.3),
        (3.0, 5.2),
        (GUIDE_RIB_CREST_RADIUS, 5.45),
        (GUIDE_RIB_CREST_RADIUS, 6.05),
        (3.0, 6.3),
        (3.0, 8.0),
        (4.8, 8.0),
        (4.8, 11.0),
        (0.0, 11.0),
    ]
    mesh = Mesh("guide_pin_single")
    add_revolved_profile(mesh, profile, 40)
    return mesh


def build_guide_pins_mesh():
    single = build_single_guide_pin()
    mesh = Mesh("centerscribe_guide_pins")
    shifted_copy(mesh, single, -10.0)
    shifted_copy(mesh, single, 10.0)
    return mesh


def close_loop(points):
    loop = [tuple(float(value) for value in point) for point in points]
    if loop[0] != loop[-1]:
        loop.append(loop[0])
    return loop


def signed_area_2d(points):
    loop = close_loop(points)
    total = 0.0
    for index in range(len(loop) - 1):
        x0, y0 = loop[index]
        x1, y1 = loop[index + 1]
        total += x0 * y1 - x1 * y0
    return total * 0.5


def positive_loop(points):
    loop = close_loop(points)
    if signed_area_2d(loop) < 0.0:
        loop = list(reversed(loop))
        loop = close_loop(loop)
    return loop


def cross_section(points, label):
    section = CrossSection([positive_loop(points)], FillRule.Positive)
    if section.is_empty() or section.area() <= 0.0:
        raise RuntimeError(label + " cross-section is empty")
    return section


def check_solid(solid, label):
    if solid.is_empty():
        raise RuntimeError(label + " is empty")
    if str(solid.status()) != "Error.NoError":
        raise RuntimeError(label + " failed with " + str(solid.status()))
    if solid.volume() <= 0.0:
        raise RuntimeError(label + " has non-positive volume")
    return solid


def add_all(parts, label):
    solids = [part for part in parts if part is not None and not part.is_empty()]
    if not solids:
        raise RuntimeError(label + " has no input solids")
    return check_solid(Manifold.batch_boolean(solids, OpType.Add), label)


def subtract_all(base, cutters, label):
    solids = [base] + [part for part in cutters if part is not None and not part.is_empty()]
    return check_solid(Manifold.batch_boolean(solids, OpType.Subtract), label)


def box_at(size, lower):
    return Manifold.cube(tuple(float(value) for value in size), False).translate(
        tuple(float(value) for value in lower)
    )


def extrude_xy(points, z0, z1, label):
    section = cross_section(points, label)
    solid = Manifold.extrude(section, z1 - z0).translate((0.0, 0.0, z0))
    return check_solid(solid, label)


def extrude_xz(points, y0, y1, label):
    section = cross_section(points, label)
    matrix = np.array(
        (
            (1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0, y0),
            (0.0, 1.0, 0.0, 0.0),
        ),
        dtype=float,
    )
    solid = Manifold.extrude(section, y1 - y0).transform(matrix)
    return check_solid(solid, label)


def hex_points_xy(across_flats):
    circumradius = across_flats / math.sqrt(3.0)
    return [
        (
            circumradius * math.cos(math.radians(30.0 + 60.0 * index)),
            circumradius * math.sin(math.radians(30.0 + 60.0 * index)),
        )
        for index in range(6)
    ]


def teardrop_xz_points(cx, cz):
    radius = M3_CLEARANCE_POLYGON_RADIUS
    points = [(cx, cz - M3_CLEARANCE_APEX_DEPTH)]
    start_angle = -math.pi / 4.0
    for index in range(M3_CLEARANCE_ARC_SEGMENTS + 1):
        angle = start_angle + M3_CLEARANCE_ARC_SPAN_RAD * index / M3_CLEARANCE_ARC_SEGMENTS
        points.append((cx + radius * math.cos(angle), cz + radius * math.sin(angle)))
    return points


def printable_nut_pocket_xz_points(cx, cz, across_flats):
    # The upper hexagon sides still key the nut against rotation.  The two
    # lower shallow hex edges are replaced by a deeper steep-sided pointed
    # floor.  In use coordinates that floor is below the nut; after the part
    # is inverted for printing it becomes a 47-degree chamfered cavity ceiling,
    # which is inside the strict 45-degree overhang gate with margin.
    circumradius = across_flats / math.sqrt(3.0)
    half_flat = across_flats * 0.5
    lower_apex_z = cz - NUT_POCKET_LOWER_APEX_DEPTH
    return [
        (cx, cz + circumradius),
        (cx - half_flat, cz + circumradius * 0.5),
        (cx - half_flat, cz - circumradius * 0.5),
        (cx, lower_apex_z),
        (cx + half_flat, cz - circumradius * 0.5),
        (cx + half_flat, cz + circumradius * 0.5),
    ]


def mesh_from_manifold(solid, name):
    solid = check_solid(solid, name)
    mesh_data = solid.to_mesh()
    vertices = np.asarray(mesh_data.vert_properties, dtype=np.float32)[:, :3]
    faces = np.asarray(mesh_data.tri_verts, dtype=np.uint32)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) == 0:
        raise RuntimeError(name + " produced invalid vertices")
    if faces.ndim != 2 or faces.shape[1] != 3 or len(faces) == 0:
        raise RuntimeError(name + " produced invalid triangles")
    mesh = Mesh(name)
    for face in faces:
        a = tuple(float(value) for value in vertices[int(face[0])])
        b = tuple(float(value) for value in vertices[int(face[1])])
        c = tuple(float(value) for value in vertices[int(face[2])])
        mesh.add_triangle(a, b, c)
    if len(mesh.triangles) != len(faces):
        raise RuntimeError(name + " produced degenerate triangles during STL indexing")
    validation = mesh.validate()
    if validation["problems"]:
        raise RuntimeError(name + " failed validation: " + "; ".join(validation["problems"]))
    return mesh


def build_pencil_collet_mesh():
    # A parallel split runs from the hex socket through the +x clamp face.  The
    # rectangular upper boss is the split-ear clamp: an M3 screw passes along y
    # through a printable clearance bore and into a hexagonal captive-nut pocket.
    shank = Manifold.cylinder(
        COLLET_SHANK_LENGTH + 0.2,
        COLLET_SHANK_RADIUS,
        COLLET_SHANK_RADIUS,
        COLLET_SHANK_SEGMENTS,
        False,
    )
    head = box_at(
        (
            COLLET_HEAD_XMAX - COLLET_HEAD_XMIN,
            COLLET_HEAD_HALF_WIDTH_Y * 2.0,
            COLLET_HEIGHT - COLLET_SHANK_LENGTH,
        ),
        (COLLET_HEAD_XMIN, -COLLET_HEAD_HALF_WIDTH_Y, COLLET_SHANK_LENGTH),
    )
    base = add_all([shank, head], "collet shank and clamp boss")

    socket = extrude_xy(
        hex_points_xy(PENCIL_HEX_ACROSS_FLATS),
        -0.3,
        COLLET_HEIGHT + 0.3,
        "through hex pencil socket",
    )
    slit = box_at(
        (
            COLLET_HEAD_XMAX + 1.0,
            COLLET_SLIT_WIDTH,
            COLLET_HEIGHT + 0.6,
        ),
        (0.0, -COLLET_SLIT_HALF_WIDTH, -0.3),
    )
    screw_clearance = extrude_xz(
        teardrop_xz_points(PINCH_SCREW_CENTER_X, PINCH_SCREW_CENTER_Z),
        -COLLET_HEAD_HALF_WIDTH_Y - 0.3,
        NUT_POCKET_BACK_Y + 0.05,
        "printable M3 pinch clearance bore",
    )
    nut_pocket = extrude_xz(
        printable_nut_pocket_xz_points(PINCH_SCREW_CENTER_X, PINCH_SCREW_CENTER_Z, NUT_POCKET_ACROSS_FLATS),
        NUT_POCKET_BACK_Y,
        COLLET_HEAD_HALF_WIDTH_Y + 0.3,
        "M3 captive hex nut pocket",
    )
    solid = subtract_all(
        base,
        [socket, slit, screw_clearance, nut_pocket],
        "split pinch-clamp pencil collet",
    )
    return mesh_from_manifold(solid, "centerscribe_pencil_collet")

def rounded_box(box):
    return {
        "min": [round(v, 3) for v in box["min"]],
        "max": [round(v, 3) for v in box["max"]],
        "size": [round(v, 3) for v in box["size"]],
    }


def mesh_record(mesh, byte_length):
    return {
        "triangle_count": len(mesh.triangles),
        "vertex_count": len(mesh.vertices),
        "byte_length": byte_length,
        "bounding_box_mm": rounded_box(mesh.bounding_box()),
        "validation": mesh.validate(),
    }


def print_oriented_copy(mesh, use_top_z):
    # Rotate the use-coordinate mesh 180 degrees about x, then translate z so
    # the broad use-top face sits exactly on z=0.  The rotation determinant is
    # +1, so outward winding and positive signed volume are preserved.
    oriented = Mesh(mesh.name)
    transformed = []
    for ia, ib, ic in mesh.triangles:
        pa = mesh.vertices[ia]
        pb = mesh.vertices[ib]
        pc = mesh.vertices[ic]
        transformed.append(
            (
                (pa[0], -pa[1], use_top_z - pa[2]),
                (pb[0], -pb[1], use_top_z - pb[2]),
                (pc[0], -pc[1], use_top_z - pc[2]),
            )
        )
    min_z = min(point[2] for triangle in transformed for point in triangle)
    for pa, pb, pc in transformed:
        oriented.add_triangle(
            (pa[0], pa[1], pa[2] - min_z),
            (pb[0], pb[1], pb[2] - min_z),
            (pc[0], pc[1], pc[2] - min_z),
        )
    validation = oriented.validate()
    if validation["problems"]:
        raise RuntimeError(mesh.name + " print orientation failed validation: " + "; ".join(validation["problems"]))
    box = oriented.bounding_box()
    if box["min"][2] != 0.0:
        raise RuntimeError(mesh.name + " print orientation minimum z is " + repr(box["min"][2]))
    return oriented


def transformed_vertices(mesh, transform):
    if transform == "identity":
        return [tuple(point) for point in mesh.vertices]
    raise RuntimeError("unknown transform " + transform)


def xml_number(value):
    return ("%.6f" % clean_float(value)).rstrip("0").rstrip(".")


def write_zero_support_3mf(meshes, path):
    # The committed STLs are already in their inverted print orientations,
    # so the plate only translates them in x and y.
    object_specs = [
        {
            "filename": "centerscribe_body.stl",
            "object_name": "centerscribe_body_inverted_zero_support",
            "transform": "identity",
            "translation": (75.0, 35.0, 0.0),
        },
        {
            "filename": "centerscribe_guide_pins.stl",
            "object_name": "centerscribe_guide_pins_inverted_zero_support",
            "transform": "identity",
            "translation": (22.0, 8.0, 0.0),
        },
        {
            "filename": "centerscribe_pencil_collet.stl",
            "object_name": "centerscribe_pencil_collet_inverted_zero_support",
            "transform": "identity",
            "translation": (22.0, 65.5, 0.0),
        },
    ]

    object_xml = []
    build_xml = []
    records = []
    for object_id, spec in enumerate(object_specs, 1):
        mesh = meshes[spec["filename"]]
        vertices = transformed_vertices(mesh, spec["transform"])
        tx, ty, tz = spec["translation"]
        min_x = min(point[0] for point in vertices) + tx
        max_x = max(point[0] for point in vertices) + tx
        min_y = min(point[1] for point in vertices) + ty
        max_y = max(point[1] for point in vertices) + ty
        min_z = min(point[2] for point in vertices) + tz
        max_z = max(point[2] for point in vertices) + tz
        if min_z < -1.0e-6:
            raise RuntimeError(spec["object_name"] + " is below the print plate")
        records.append(
            {
                "object": spec["object_name"],
                "source_stl": spec["filename"],
                "orientation": "print-oriented STL, flat broad face on plate",
                "translation_mm": [tx, ty, tz],
                "placed_bounding_box_mm": {
                    "min": [round(min_x, 3), round(min_y, 3), round(min_z, 3)],
                    "max": [round(max_x, 3), round(max_y, 3), round(max_z, 3)],
                },
            }
        )

        parts = ['<object id="%d" type="model" name="%s"><mesh><vertices>' % (object_id, spec["object_name"])]
        for point in vertices:
            parts.append(
                '<vertex x="%s" y="%s" z="%s"/>'
                % (xml_number(point[0]), xml_number(point[1]), xml_number(point[2]))
            )
        parts.append("</vertices><triangles>")
        for ia, ib, ic in mesh.triangles:
            parts.append('<triangle v1="%d" v2="%d" v3="%d"/>' % (ia, ib, ic))
        parts.append("</triangles></mesh></object>")
        object_xml.append("".join(parts))
        build_xml.append(
            '<item objectid="%d" transform="1 0 0 0 1 0 0 0 1 %s %s %s"/>'
            % (object_id, xml_number(tx), xml_number(ty), xml_number(tz))
        )

    model_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>'
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
        '<metadata name="Title">CenterScribe Pro zero-support plate</metadata>'
        '<metadata name="Designer">CenterScribe Pro parametric prototype</metadata>'
        '<metadata name="Description">Print-orientation plate. Geometry is validated, but the prototype has not been physically printed.</metadata>'
        "<resources>"
        + "".join(object_xml)
        + "</resources><build>"
        + "".join(build_xml)
        + "</build></model>"
    )
    content_types = (
        '<?xml version="1.0" encoding="UTF-8"?>'
        '<Types xmlns="http://schemas.microsoft.com/3dmanufacturing/content/2013/02">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="model" ContentType="application/vnd.microsoft.3dmanufacturing.3dmodel+xml"/>'
        "</Types>"
    )
    rels = (
        '<?xml version="1.0" encoding="UTF-8"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
        "</Relationships>"
    )
    with zipfile.ZipFile(str(path), "w", compression=zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("[Content_Types].xml", content_types)
        archive.writestr("_rels/.rels", rels)
        archive.writestr("3D/3dmodel.model", model_xml)
    return records


def capacity_mm(span):
    widest = span - GUIDE_PIN_SHAFT_DIAMETER
    narrowest = span * math.cos(math.radians(MAX_TWIST_DEGREES)) - GUIDE_PIN_SHAFT_DIAMETER
    return narrowest, widest


def write_outputs(output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    use_meshes = {
        "centerscribe_body.stl": build_body_mesh(),
        "centerscribe_guide_pins.stl": build_guide_pins_mesh(),
        "centerscribe_pencil_collet.stl": build_pencil_collet_mesh(),
    }
    use_top_z = {
        "centerscribe_body.stl": BODY_THICKNESS,
        "centerscribe_guide_pins.stl": 11.0,
        "centerscribe_pencil_collet.stl": COLLET_HEIGHT,
    }
    meshes = {
        filename: print_oriented_copy(mesh, use_top_z[filename])
        for filename, mesh in use_meshes.items()
    }
    byte_lengths = {}
    for filename, mesh in meshes.items():
        validation = mesh.validate()
        if validation["problems"]:
            raise RuntimeError(filename + " failed validation: " + "; ".join(validation["problems"]))
        byte_lengths[filename] = write_binary_stl(mesh, output_dir / filename)

    plate_records = write_zero_support_3mf(meshes, output_dir / "centerscribe_zero_support_plate.3mf")
    inner_min, inner_max = capacity_mm(INNER_PIN_SPAN)
    outer_min, outer_max = capacity_mm(OUTER_PIN_SPAN)
    overall_min = min(inner_min, outer_min)
    overall_max = max(inner_max, outer_max)
    hex_corner_radius = PENCIL_HEX_ACROSS_FLATS / math.sqrt(3.0)
    min_collet_wall = COLLET_SHANK_RADIUS - hex_corner_radius
    nut_pocket_circumradius = NUT_POCKET_ACROSS_FLATS / math.sqrt(3.0)
    teardrop_floor_depth = M3_CLEARANCE_APEX_DEPTH
    collet_wall_clearances = {
        "shank_at_hex_corner": round(min_collet_wall, 6),
        "pinch_bore_to_hex_socket_x": round(PINCH_SCREW_CENTER_X - M3_CLEARANCE_POLYGON_RADIUS - PENCIL_HEX_ACROSS_FLATS * 0.5, 6),
        "pinch_bore_to_outer_x": round(COLLET_HEAD_XMAX - (PINCH_SCREW_CENTER_X + M3_CLEARANCE_POLYGON_RADIUS), 6),
        "pinch_bore_below": round(PINCH_SCREW_CENTER_Z - teardrop_floor_depth - COLLET_SHANK_LENGTH, 6),
        "pinch_bore_above": round(COLLET_HEIGHT - (PINCH_SCREW_CENTER_Z + M3_CLEARANCE_POLYGON_RADIUS), 6),
        "nut_pocket_to_hex_socket_x": round(PINCH_SCREW_CENTER_X - NUT_POCKET_ACROSS_FLATS * 0.5 - PENCIL_HEX_ACROSS_FLATS * 0.5, 6),
        "nut_pocket_to_outer_x": round(COLLET_HEAD_XMAX - (PINCH_SCREW_CENTER_X + NUT_POCKET_ACROSS_FLATS * 0.5), 6),
        "nut_pocket_below": round(PINCH_SCREW_CENTER_Z - NUT_POCKET_LOWER_APEX_DEPTH - COLLET_SHANK_LENGTH, 6),
        "nut_pocket_above": round(COLLET_HEIGHT - (PINCH_SCREW_CENTER_Z + nut_pocket_circumradius), 6),
    }
    minimum_collet_wall = min(collet_wall_clearances.values())

    dimensions = {
        "units": "mm",
        "generator": "cad/generate_centerscribe.py",
        "coordinate_system": "committed STLs are print coordinates with zmin exactly 0; use-coordinate dimensions are x follows the rigid beam, y follows beam width, z=0 is the board-contact face, positive z passes up through the beam, negative z protrudes below the board-contact face",
        "design_status": "unprinted parametric prototype; geometry is validated, but slicing, printing, measurement, and physical test-fit evidence are still required",
        "centering_system": {
            "type": "rigid symmetric two-pin twist-to-center beam",
            "flex_members": "none",
            "center_rule": "the scribe center is exactly midway between the two symmetric pin centers in the beam coordinate system",
            "pin_contact_model": "vertical 6.0 mm diameter cylindrical pins contact vertical board edges; pin-center transverse span equals stock width plus one pin diameter",
            "maximum_documented_twist_degrees": MAX_TWIST_DEGREES,
            "pin_pairs": {
                "inner": {
                    "hole_centers_x_mm": [-INNER_PIN_X, INNER_PIN_X],
                    "center_span_mm": INNER_PIN_SPAN,
                    "geometric_width_range_mm": [round(inner_min, 3), round(inner_max, 3)],
                    "recommended_use": "narrow stock up to 48 mm",
                },
                "outer": {
                    "hole_centers_x_mm": [-OUTER_PIN_X, OUTER_PIN_X],
                    "center_span_mm": OUTER_PIN_SPAN,
                    "geometric_width_range_mm": [round(outer_min, 3), round(outer_max, 3)],
                    "recommended_use": "wide stock above 48 mm",
                },
            },
            "theoretical_geometric_capacity_mm": [round(overall_min, 3), round(overall_max, 3)],
            "capacity_is_continuous": inner_max >= outer_min,
            "capacity_note": "computed from fixed pin spans, 6.0 mm pin diameter, and a documented 65 degree maximum twist; not a measured accuracy claim",
        },
        "body_design": {
            "type": "rigid rectangular beam with a downward end lip",
            "thickness_mm": BODY_THICKNESS,
            "main_plate_plan_mm": [PLATE_XMAX - PLATE_XMIN, PLATE_YMAX - PLATE_YMIN],
            "overall_plan_including_lip_mm": [PLATE_XMAX - LIP_XMIN, PLATE_YMAX - PLATE_YMIN],
            "overall_height_including_lip_mm": BODY_THICKNESS + LIP_DEPTH,
            "centerline": "beam x=0 and pin midpoint",
            "center_bore": {
                "diameter_mm": CENTER_BORE_DIAMETER,
                "radius_mm": CENTER_BORE_RADIUS,
                "center_xy_mm": [0.0, 0.0],
                "collet_shank_diameter_mm": COLLET_SHANK_DIAMETER,
                "radial_clearance_mm": COLLET_RADIAL_CLEARANCE,
                "diametral_clearance_mm": round(COLLET_RADIAL_CLEARANCE * 2.0, 6),
                "clearance_note": "0.2 mm nominal radial slip clearance; measure printed parts and deburr before use",
            },
            "guide_bores": {
                "diameter_mm": GUIDE_BORE_DIAMETER,
                "radius_mm": GUIDE_BORE_RADIUS,
                "centers_xy_mm": [[-INNER_PIN_X, 0.0], [INNER_PIN_X, 0.0], [-OUTER_PIN_X, 0.0], [OUTER_PIN_X, 0.0]],
                "nominal_pin_shaft_diameter_mm": GUIDE_PIN_SHAFT_DIAMETER,
                "radial_print_clearance_mm": GUIDE_SHAFT_RADIAL_CLEARANCE,
                "diametral_print_clearance_mm": round(GUIDE_SHAFT_RADIAL_CLEARANCE * 2.0, 6),
            },
            "edge_offset_lip": {
                "type": "integrated downward end lip, not a recessed pocket",
                "reference_plane_x_mm": LIP_REFERENCE_X,
                "material_x_range_mm": [LIP_XMIN, LIP_REFERENCE_X],
                "contact_y_range_mm": [LIP_YMIN, LIP_YMAX],
                "contact_length_along_y_mm": LIP_CONTACT_LENGTH,
                "downward_depth_below_board_face_mm": LIP_DEPTH,
                "vertical_contact_z_range_mm": [LIP_ZMIN, 0.0],
                "contact_area_mm2": LIP_CONTACT_LENGTH * LIP_DEPTH,
                "use_note": "during centering, twist so the lip end trails outside the stock; the lip is for edge-offset mode",
            },
            "edge_offset_holes": {
                "diameter_mm": OFFSET_HOLE_DIAMETER,
                "nominal_lead_or_scriber_mm": 2.0,
                "radial_clearance_mm": round((OFFSET_HOLE_DIAMETER - 2.0) * 0.5, 6),
                "row_y_mm": OFFSET_HOLE_Y,
                "offsets_from_lip_mm": OFFSET_DISTANCES,
                "centers_xy_mm": [[xpos, OFFSET_HOLE_Y] for xpos in OFFSET_HOLE_XS],
                "note": "small lead or scribe holes are used because full-size pencil bores spaced 5 mm apart cannot have printable walls",
            },
        },
        "guide_pin_design": {
            "count_in_stl": 2,
            "print_spacing_center_x_mm": 20.0,
            "overall_height_mm": 24.0,
            "flange_diameter_mm": 9.6,
            "positive_shoulder": {
                "z_mm": BODY_THICKNESS,
                "inner_diameter_mm": GUIDE_PIN_SHAFT_DIAMETER,
                "outer_diameter_mm": 9.6,
                "note": "flat annular flange shoulder seats on the beam top and controls protrusion depth",
            },
            "unribbed_shaft_diameter_mm": GUIDE_PIN_SHAFT_DIAMETER,
            "shaft_radial_clearance_mm": GUIDE_SHAFT_RADIAL_CLEARANCE,
            "rib_crest_diameter_mm": GUIDE_RIB_CREST_DIAMETER,
            "rib_count": 2,
            "rib_nominal_radial_interference_mm": GUIDE_RIB_RADIAL_INTERFERENCE,
            "rib_style": "two shallow annular light-interference retention ribs; flange seating does not depend on them",
            "full_diameter_edge_contact_below_board_mm": 11.5,
        },
        "pencil_collet_design": {
            "type": "split pinch-clamp hex collet with M3 screw and captive hex-nut pocket",
            "overall_height_mm": COLLET_HEIGHT,
            "lower_shank_diameter_mm": COLLET_SHANK_DIAMETER,
            "shank_length_mm": COLLET_SHANK_LENGTH,
            "body_bore_diameter_mm": CENTER_BORE_DIAMETER,
            "body_bore_radial_clearance_mm": COLLET_RADIAL_CLEARANCE,
            "clamp_boss_x_range_mm": [COLLET_HEAD_XMIN, COLLET_HEAD_XMAX],
            "clamp_boss_y_range_mm": [-COLLET_HEAD_HALF_WIDTH_Y, COLLET_HEAD_HALF_WIDTH_Y],
            "clamp_boss_z_range_mm": [COLLET_SHANK_LENGTH, COLLET_HEIGHT],
            "positive_shoulder_z_mm": COLLET_SHANK_LENGTH,
            "hex_socket_across_flats_mm": PENCIL_HEX_ACROSS_FLATS,
            "hex_socket_nominal_pencil_mm": NOMINAL_PENCIL_ACROSS_FLATS,
            "hex_socket_flat_clearance_mm": round((PENCIL_HEX_ACROSS_FLATS - NOMINAL_PENCIL_ACROSS_FLATS) * 0.5, 6),
            "hex_corner_radius_mm": round(hex_corner_radius, 6),
            "minimum_shank_wall_at_hex_corner_mm": round(min_collet_wall, 6),
            "parallel_split": {
                "orientation": "parallel x-z slot opening through the +x clamp face",
                "width_mm": round(COLLET_SLIT_WIDTH, 6),
                "half_width_mm": round(COLLET_SLIT_HALF_WIDTH, 6),
                "closing_travel_mm": round(COLLET_SLIT_WIDTH, 6),
                "note": "the slot is the intended void closed by the pinch screw; it is not a load-bearing wall",
            },
            "compression_mechanism": {
                "type": "M3 pinch screw through split ears with a captive hex nut pocket",
                "action": "tightening the screw draws the two ear regions toward one another and closes the parallel split around the pencil",
                "required_hardware": "one M3 hex nut and one M3x16 mm screw; hardware is not part of the printed mesh and fit is unmeasured",
                "minimum_screw_length_mm": M3_MINIMUM_SCREW_LENGTH,
                "screw_axis": "y",
                "screw_center_xz_mm": [PINCH_SCREW_CENTER_X, PINCH_SCREW_CENTER_Z],
                "clearance_bore": {
                    "nominal_circular_diameter_mm": round(M3_CLEARANCE_RADIUS * 2.0, 6),
                    "minimum_inscribed_diameter_mm": round(M3_CLEARANCE_INSCRIBED_RADIUS * 2.0, 6),
                    "polygon_circumscribed_diameter_mm": round(M3_CLEARANCE_POLYGON_RADIUS * 2.0, 6),
                    "radial_clearance_for_m3_mm": round(M3_CLEARANCE_RADIUS - M3_SCREW_MAJOR_DIAMETER * 0.5, 6),
                    "minimum_inscribed_radial_clearance_for_m3_mm": round(M3_CLEARANCE_INSCRIBED_RADIUS - M3_SCREW_MAJOR_DIAMETER * 0.5, 6),
                    "arc_segments": M3_CLEARANCE_ARC_SEGMENTS,
                    "profile": "compensated 24-facet 270-degree circular arc with a steep 48.3-degree pointed floor in use orientation",
                    "print_orientation_note": "the part is inverted for printing, so the pointed floor becomes the bore ceiling",
                    "floor_apex_depth_below_center_mm": round(teardrop_floor_depth, 6),
                    "floor_plane_angle_above_horizontal_degrees": 48.3,
                    "center_xz_mm": [PINCH_SCREW_CENTER_X, PINCH_SCREW_CENTER_Z],
                },
                "captive_nut_pocket": {
                    "standard_nut_across_flats_mm": M3_NUT_ACROSS_FLATS,
                    "standard_nut_nominal_thickness_mm": M3_NUT_NOMINAL_THICKNESS,
                    "pocket_across_flats_mm": NUT_POCKET_ACROSS_FLATS,
                    "flat_clearance_per_side_mm": NUT_POCKET_FLAT_CLEARANCE,
                    "depth_along_y_mm": NUT_POCKET_DEPTH,
                    "back_y_mm": NUT_POCKET_BACK_Y,
                    "opening": "positive-y outer clamp face",
                    "retention_note": "the upper hex flats resist nut rotation and the engaged screw captures the nut axially; the insertion mouth is intentionally open",
                    "print_safe_lower_chamfer_degrees": NUT_POCKET_SAFE_CHAMFER_DEGREES,
                    "lower_apex_depth_below_center_mm": round(NUT_POCKET_LOWER_APEX_DEPTH, 6),
                },
            },
            "wall_clearances_mm": collet_wall_clearances,
            "minimum_load_bearing_wall_mm": round(minimum_collet_wall, 6),
            "internal_overhangs": "no strict over-45-degree downward area in the supplied inverted print orientation; validate in a slicer because no physical print exists yet",
        },
        "zero_support_plate": {
            "file": "cad/centerscribe_zero_support_plate.3mf",
            "format": "3MF core, millimeter units, compressed zip",
            "validation_scope": "parts are oriented with broad flat faces on z=0 and checked for nonnegative print z; geometric support-free orientation, not a sliced or printed result",
            "objects": plate_records,
        },
        "mesh_construction": {
            "center_bore_facets": CENTER_BORE_FACETS,
            "large_hole_facets": LARGE_HOLE_FACETS,
            "small_offset_hole_facets": SMALL_HOLE_FACETS,
            "collet_geometry_kernel": "manifold3d boolean geometry",
            "vertex_coordinate_quantization_mm": 0.000001,
            "stl_format": "binary little-endian float32",
            "note": "Circular bores are regular faceted polygons whose vertices lie on the stated radius.",
        },
        "print_settings": {
            "layer_height_mm": 0.2,
            "supports": "none required in the supplied 3MF orientations; validate in a slicer before printing",
            "body_material": "PETG preferred, PLA acceptable for first fit check",
            "pin_material": "PETG preferred",
            "collet_material": "PETG or nylon-like flexible filament",
            "body_perimeters": 4,
            "body_infill_percent": 35,
            "pin_infill_percent": 60,
            "collet_perimeters": 4,
            "collet_infill_percent": 30,
            "orientation": {
                "cad_stls": "print orientation with zmin exactly 0 on a broad planar face",
                "centerscribe_body": "beam inverted from use orientation so its broad top face is on the plate and the end lip points upward",
                "centerscribe_guide_pins": "flange faces are on the plate and the shafts point upward",
                "centerscribe_pencil_collet": "broad clamp-head face is on the plate and the shank points upward",
            },
            "estimated_print_time_minutes": {
                "centerscribe_body": 110,
                "centerscribe_guide_pins": 34,
                "centerscribe_pencil_collet": 45,
            },
        },
        "files": {
            filename: mesh_record(mesh, byte_lengths[filename]) for filename, mesh in meshes.items()
        },
    }
    dimensions["files"]["centerscribe_zero_support_plate.3mf"] = {
        "byte_length": (output_dir / "centerscribe_zero_support_plate.3mf").stat().st_size,
        "object_count": len(plate_records),
    }

    with open(str(output_dir / "dimensions.json"), "w", encoding="ascii", newline="\n") as handle:
        json.dump(dimensions, handle, indent=2, sort_keys=True)
        handle.write("\n")

    return dimensions


def main():
    parser = argparse.ArgumentParser(description="Generate CenterScribe Pro STL files and print plate")
    parser.add_argument("--out", default=str(Path(__file__).resolve().parent), help="output directory")
    args = parser.parse_args()
    output_dir = Path(args.out).resolve()
    dimensions = write_outputs(output_dir)
    for filename in sorted(dimensions["files"]):
        record = dimensions["files"][filename]
        if "triangle_count" in record:
            print(
                "%s: %d triangles, %d vertices, %d bytes"
                % (filename, record["triangle_count"], record["vertex_count"], record["byte_length"])
            )
        else:
            print("%s: %d bytes" % (filename, record["byte_length"]))
    print("dimensions.json written")


if __name__ == "__main__":
    main()
