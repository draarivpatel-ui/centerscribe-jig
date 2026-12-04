#!/usr/bin/env python3
"""Parametric STL generator for CenterScribe Pro.

The generator uses only the Python standard library.  It writes three binary
STL files and a dimensions.json file.  Meshes are validated for paired edges,
consistent winding, positive signed volume, and non-degenerate triangles
before any file is written.
"""

import argparse
import json
import math
import struct
from collections import defaultdict
from pathlib import Path

# Body design, millimetres.  x is across the board, y is along the board,
# and z is upward from the print bed.
BODY_THICKNESS = 8.0
CENTER_BORE_DIAMETER = 7.4
CENTER_BORE_RADIUS = CENTER_BORE_DIAMETER / 2.0
GUIDE_BORE_DIAMETER = 6.5
GUIDE_BORE_RADIUS = GUIDE_BORE_DIAMETER / 2.0
GUIDE_PIN_SHAFT_DIAMETER = 6.0
GUIDE_PRINT_CLEARANCE = (GUIDE_BORE_DIAMETER - GUIDE_PIN_SHAFT_DIAMETER) * 0.5
GUIDE_BORE_X = 45.0
GUIDE_BORE_Y = 38.0
HOLE_FACETS = 32

CENTER_HOLE = {
    "name": "center_bore",
    "cx": 0.0,
    "cy": 0.0,
    "radius": CENTER_BORE_RADIUS,
    "square_half": 5.5,
}
GUIDE_HOLES = [
    {
        "name": "left_guide_bore",
        "cx": -GUIDE_BORE_X,
        "cy": GUIDE_BORE_Y,
        "radius": GUIDE_BORE_RADIUS,
        "square_half": 4.4,
    },
    {
        "name": "right_guide_bore",
        "cx": GUIDE_BORE_X,
        "cy": GUIDE_BORE_Y,
        "radius": GUIDE_BORE_RADIUS,
        "square_half": 4.4,
    },
]
BODY_HOLES = [CENTER_HOLE] + GUIDE_HOLES

# Orthogonal union rectangles: (xmin, xmax, ymin, ymax).
BODY_RECTS = [
    (-18.0, 18.0, -20.0, 22.0),   # palm hub around the scribe bore
    (-24.0, 24.0, -46.0, -28.0),  # front hand grip
    (-12.0, 12.0, -34.0, 24.0),   # central spine
    (-14.0, 14.0, 18.0, 44.0),    # rear spine / thumb rest
    (14.0, 28.0, -38.0, -24.0),   # right spring root
    (23.0, 28.0, -38.0, -8.0),    # right serpentine stem
    (23.0, 46.0, -8.0, -3.0),     # right lower spring run
    (41.0, 46.0, -8.0, 18.0),     # right outer spring riser
    (24.0, 46.0, 18.0, 23.0),     # right return spring run
    (24.0, 29.0, 18.0, 34.0),     # right inner spring riser
    (24.0, 46.0, 29.0, 34.0),     # right upper spring run
    (22.0, 52.0, 30.0, 46.0),     # right guide-pin pad
    (-28.0, -14.0, -38.0, -24.0), # left spring root
    (-28.0, -23.0, -38.0, -8.0),  # left serpentine stem
    (-46.0, -23.0, -8.0, -3.0),   # left lower spring run
    (-46.0, -41.0, -8.0, 18.0),   # left outer spring riser
    (-46.0, -24.0, 18.0, 23.0),   # left return spring run
    (-29.0, -24.0, 18.0, 34.0),   # left inner spring riser
    (-46.0, -24.0, 29.0, 34.0),   # left upper spring run
    (-52.0, -22.0, 30.0, 46.0),   # left guide-pin pad
]

# Mirrored step slots.  The reference end plane of each pair is exactly
# offset millimetres from the x=0 scribe centerline.
EDGE_OFFSETS = [5.0, 10.0, 15.0, 20.0]
EDGE_STEP_BANDS = [
    (5.0, -46.0, -43.0),
    (10.0, -41.0, -38.0),
    (15.0, -36.0, -33.0),
    (20.0, -31.0, -28.0),
]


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


def edge_step_rects():
    rects = []
    for offset, y0, y1 in EDGE_STEP_BANDS:
        rects.append((-32.0, -offset, y0, y1))
        rects.append((offset, 32.0, y0, y1))
    return rects


def body_lower_solid(x, y):
    return any(inside_rect(x, y, rect) for rect in BODY_RECTS)


def body_solid(x, y):
    """Upper-layer occupancy: base outline minus the stepped recesses."""
    if any(inside_rect(x, y, rect) for rect in edge_step_rects()):
        return False
    return body_lower_solid(x, y)


def radial_square_insertions(hole, segments):
    """Return x and y coordinates needed on a square hole boundary."""
    cx = hole["cx"]
    cy = hole["cy"]
    half = hole["square_half"]
    x_values = []
    y_values = []
    for index in range(segments):
        theta = 2.0 * math.pi * index / segments
        c = math.cos(theta)
        s = math.sin(theta)
        scale = half / max(abs(c), abs(s))
        bx = cx + scale * c
        by = cy + scale * s
        # Points on vertical sides contribute y divisions; points on
        # horizontal sides contribute x divisions.  At a corner both are
        # already present as the square boundary, so duplicate insertion is
        # harmless after unique_sorted.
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


def build_body_mesh():
    x_values = []
    y_values = []
    for rect in BODY_RECTS + edge_step_rects():
        x_values.extend([rect[0], rect[1]])
        y_values.extend([rect[2], rect[3]])
    for hole in BODY_HOLES:
        cx = hole["cx"]
        cy = hole["cy"]
        half = hole["square_half"]
        x_values.extend([cx - half, cx + half])
        y_values.extend([cy - half, cy + half])
        insert_x, insert_y = radial_square_insertions(hole, HOLE_FACETS)
        x_values.extend(insert_x)
        y_values.extend(insert_y)

    xs = unique_sorted(x_values)
    ys = unique_sorted(y_values)
    nx = len(xs) - 1
    ny = len(ys) - 1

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
                if not body_solid(xm, ym):
                    raise RuntimeError(hole["name"] + " reinforcing square is not fully inside the body")

    floor_z = 2.0
    top_z = BODY_THICKNESS
    mesh = Mesh("centerscribe_body")

    def in_hole_block(ix, iy):
        return (ix, iy) in hole_cell_set

    def cell_xy(ix, iy):
        return (xs[ix] + xs[ix + 1]) * 0.5, (ys[iy] + ys[iy + 1]) * 0.5

    def lower_regular_solid(ix, iy):
        if ix < 0 or iy < 0 or ix >= nx or iy >= ny or in_hole_block(ix, iy):
            return False
        xm, ym = cell_xy(ix, iy)
        return body_lower_solid(xm, ym)

    def upper_regular_solid(ix, iy):
        if ix < 0 or iy < 0 or ix >= nx or iy >= ny or in_hole_block(ix, iy):
            return False
        xm, ym = cell_xy(ix, iy)
        return body_solid(xm, ym)

    def add_layer(z0, z1, solid_fn, include_bottom, include_top_fn, include_hole_top):
        def regular_solid(ix, iy):
            if ix < 0 or iy < 0 or ix >= nx or iy >= ny or in_hole_block(ix, iy):
                return False
            xm, ym = cell_xy(ix, iy)
            return solid_fn(xm, ym)

        def connected_material(ix, iy):
            if ix < 0 or iy < 0 or ix >= nx or iy >= ny:
                return False
            if in_hole_block(ix, iy):
                return True
            return regular_solid(ix, iy)

        for iy in range(ny):
            y0 = ys[iy]
            y1 = ys[iy + 1]
            for ix in range(nx):
                if not regular_solid(ix, iy):
                    continue
                x0 = xs[ix]
                x1 = xs[ix + 1]
                if include_top_fn(ix, iy):
                    mesh.add_oriented_quad(
                        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],
                        (0.0, 0.0, 1.0),
                    )
                if include_bottom:
                    mesh.add_oriented_quad(
                        [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)],
                        (0.0, 0.0, -1.0),
                    )

                if not connected_material(ix + 1, iy):
                    mesh.add_oriented_quad(
                        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],
                        (1.0, 0.0, 0.0),
                    )
                if not connected_material(ix - 1, iy):
                    mesh.add_oriented_quad(
                        [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],
                        (-1.0, 0.0, 0.0),
                    )
                if not connected_material(ix, iy + 1):
                    mesh.add_oriented_quad(
                        [(x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)],
                        (0.0, 1.0, 0.0),
                    )
                if not connected_material(ix, iy - 1):
                    mesh.add_oriented_quad(
                        [(x0, y0, z0), (x0, y0, z1), (x1, y0, z1), (x1, y0, z0)],
                        (0.0, -1.0, 0.0),
                    )

        # Add horizontal annular end faces only when requested.  The vertical
        # cylindrical wall is always part of this layer.  Perimeter points use
        # every grid line on the reinforcing square, creating exact edge
        # continuity with the rectangular mesh around the hole.
        for ix0, ix1, iy0, iy1, hole in hole_blocks:
            cx = hole["cx"]
            cy = hole["cy"]
            radius = hole["radius"]
            x0 = xs[ix0]
            x1 = xs[ix1]
            y0 = ys[iy0]
            y1 = ys[iy1]
            perimeter = perimeter_loop(xs, ys, x0, x1, y0, y1)
            boundary = [(px, py) for px, py in perimeter]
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
                if include_hole_top:
                    mesh.add_oriented_quad(
                        [(b0[0], b0[1], z1), (b1[0], b1[1], z1), (c1[0], c1[1], z1), (c0[0], c0[1], z1)],
                        (0.0, 0.0, 1.0),
                    )
                if include_bottom:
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

    # The lower 2 mm is continuous beneath the stepped recesses.  Its top is
    # emitted only where the upper layer is absent, which creates the visible
    # pocket floors without duplicate internal faces.  The upper 6 mm carries
    # the actual stepped notch walls and top surface.
    add_layer(
        0.0,
        floor_z,
        body_lower_solid,
        True,
        lambda ix, iy: not upper_regular_solid(ix, iy),
        False,
    )
    add_layer(
        floor_z,
        top_z,
        body_solid,
        False,
        lambda ix, iy: True,
        True,
    )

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
    # Radius-height profile.  The three small crests are annular thread-style
    # grip ribs.  The unribbed shaft is 6.0 mm in diameter.
    profile = [
        (0.0, 0.0),
        (4.8, 0.0),
        (4.8, 1.6),
        (3.9, 2.1),
        (3.0, 2.7),
        (3.0, 3.25),
        (3.25, 3.55),
        (3.0, 3.85),
        (3.0, 4.65),
        (3.25, 4.95),
        (3.0, 5.25),
        (3.0, 6.05),
        (3.25, 6.35),
        (3.0, 6.65),
        (3.0, 11.7),
        (2.55, 12.2),
        (1.65, 12.75),
        (0.0, 13.2),
    ]
    mesh = Mesh("guide_pin_single")
    add_revolved_profile(mesh, profile, 32)
    return mesh


def build_guide_pins_mesh():
    single = build_single_guide_pin()
    mesh = Mesh("centerscribe_guide_pins")
    shifted_copy(mesh, single, -8.0)
    shifted_copy(mesh, single, 8.0)
    return mesh


def hex_radius(theta, across_flats):
    apothem = across_flats * 0.5
    sector = (theta + math.pi / 6.0) % (math.pi / 3.0) - math.pi / 6.0
    return apothem / math.cos(sector)


def collet_inner_radius(theta, level):
    kind = level[2]
    if kind[0] == "round":
        return kind[1]
    if kind[0] == "hex":
        return hex_radius(theta, kind[1])
    raise RuntimeError("unknown collet inner profile kind")


def build_pencil_collet_mesh():
    # z, outer radius, inner profile.  The lower shank is a 7.2 mm diameter
    # cylinder for the 7.4 mm body bore.  The upper socket is hexagonal with
    # 7.2 mm across flats for a nominal 7.0 mm pencil, while the lower 2.2 mm
    # round channel accepts a 2.0 mm lead holder.
    levels = [
        (0.0, 3.6, ("round", 1.1)),
        (8.0, 3.6, ("round", 1.1)),
        (9.5, 4.7, ("hex", 7.2)),
        (17.0, 5.0, ("hex", 7.2)),
    ]
    angle_count = 73
    slit_angle = math.radians(9.0)
    half_gap = slit_angle * 0.5
    angles = [half_gap + (2.0 * math.pi - slit_angle) * index / (angle_count - 1) for index in range(angle_count)]
    # Include every hex midpoint and vertex angle so the hex socket flats are
    # represented exactly rather than being approximated by rotated chords.
    critical_angles = []
    for step in range(12):
        theta = math.radians(30.0 * step)
        if theta <= half_gap + 1.0e-9 or theta >= 2.0 * math.pi - half_gap - 1.0e-9:
            continue
        critical_angles.append(theta)
    def near_critical(theta):
        return any(abs(theta - critical) < math.radians(1.0) for critical in critical_angles)
    angles = [theta for theta in angles if not near_critical(theta)] + critical_angles
    angles.sort()

    mesh = Mesh("centerscribe_pencil_collet")

    def point(level, theta, outer):
        z, outer_radius, _kind = level
        radius = outer_radius if outer else collet_inner_radius(theta, level)
        return (radius * math.cos(theta), radius * math.sin(theta), z)

    # End faces of the C-shaped annulus.
    for level_index, upward in ((0, False), (len(levels) - 1, True)):
        level = levels[level_index]
        z_direction = (0.0, 0.0, 1.0 if upward else -1.0)
        for index in range(len(angles) - 1):
            nxt = index + 1
            o0 = point(level, angles[index], True)
            o1 = point(level, angles[nxt], True)
            i1 = point(level, angles[nxt], False)
            i0 = point(level, angles[index], False)
            mesh.add_oriented_quad([o0, o1, i1, i0], z_direction)

    # Outer and inner walls for every z band.
    for level_index in range(len(levels) - 1):
        lower = levels[level_index]
        upper = levels[level_index + 1]
        for index in range(len(angles) - 1):
            nxt = index + 1
            theta_mid = (angles[index] + angles[nxt]) * 0.5
            radial = (math.cos(theta_mid), math.sin(theta_mid), 0.0)
            mesh.add_oriented_quad(
                [
                    point(lower, angles[index], True),
                    point(lower, angles[nxt], True),
                    point(upper, angles[nxt], True),
                    point(upper, angles[index], True),
                ],
                radial,
            )
            mesh.add_oriented_quad(
                [
                    point(lower, angles[index], False),
                    point(lower, angles[nxt], False),
                    point(upper, angles[nxt], False),
                    point(upper, angles[index], False),
                ],
                (-radial[0], -radial[1], 0.0),
            )

        # The two radial slit planes close the C-shaped section.
        for is_start in (True, False):
            theta = angles[0] if is_start else angles[-1]
            tangential = (-math.sin(theta), math.cos(theta), 0.0)
            expected = (tangential[0], tangential[1], 0.0)
            if is_start:
                expected = (-expected[0], -expected[1], 0.0)
            mesh.add_oriented_quad(
                [
                    point(lower, theta, True),
                    point(lower, theta, False),
                    point(upper, theta, False),
                    point(upper, theta, True),
                ],
                expected,
            )

    return mesh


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


def write_outputs(output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    meshes = {
        "centerscribe_body.stl": build_body_mesh(),
        "centerscribe_guide_pins.stl": build_guide_pins_mesh(),
        "centerscribe_pencil_collet.stl": build_pencil_collet_mesh(),
    }
    byte_lengths = {}
    for filename, mesh in meshes.items():
        validation = mesh.validate()
        if validation["problems"]:
            raise RuntimeError(filename + " failed validation: " + "; ".join(validation["problems"]))
        byte_lengths[filename] = write_binary_stl(mesh, output_dir / filename)

    dimensions = {
        "units": "mm",
        "generator": "cad/generate_centerscribe.py",
        "coordinate_system": "x is across the board with x=0 on the scribe centerline, y follows board length, z=0 is the flat print-bed face",
        "design_status": "parametric prototype; test-fit printed parts before relying on them for layout work",
        "body_design": {
            "board_width_capacity_mm": [12.0, 90.0],
            "thickness_mm": BODY_THICKNESS,
            "overall_plan_mm": [104.0, 92.0],
            "centerline": "x=0",
            "dual_flex_leg": {
                "serpentine_path_centerline_length_mm": 121.5,
                "unconstrained_spring_length_mm": 107.5,
                "beam_width_mm": 5.0,
                "inner_gap_mm": 5.0,
                "pin_pad_plan_mm": [30.0, 16.0],
            },
            "center_bore": {
                "diameter_mm": CENTER_BORE_DIAMETER,
                "radius_mm": CENTER_BORE_RADIUS,
                "center_xy_mm": [0.0, 0.0],
                "pencil_nominal_mm": 7.0,
                "radial_clearance_mm": 0.2,
                "diametral_clearance_mm": 0.4,
                "collet_shank_diameter_mm": 7.2,
                "collet_shank_diametral_clearance_mm": 0.2,
            },
            "guide_bores": {
                "diameter_mm": GUIDE_BORE_DIAMETER,
                "radius_mm": GUIDE_BORE_RADIUS,
                "centers_xy_mm": [[-GUIDE_BORE_X, GUIDE_BORE_Y], [GUIDE_BORE_X, GUIDE_BORE_Y]],
                "nominal_pin_shaft_diameter_mm": GUIDE_PIN_SHAFT_DIAMETER,
                "radial_print_clearance_mm": GUIDE_PRINT_CLEARANCE,
                "diametral_print_clearance_mm": GUIDE_PRINT_CLEARANCE * 2.0,
            },
            "edge_offset_steps": {
                "offsets_mm": EDGE_OFFSETS,
                "reference_planes_x_mm": [-20.0, -15.0, -10.0, -5.0, 5.0, 10.0, 15.0, 20.0],
                "bands_y_mm": [[y0, y1] for _offset, y0, y1 in EDGE_STEP_BANDS],
                "slot_height_along_y_mm": 3.0,
                "recess_depth_from_top_mm": 6.0,
                "continuous_floor_under_recess_mm": 2.0,
                "note": "Each mirrored slot end plane is exactly the stated distance from x=0.",
            },
        },
        "guide_pin_design": {
            "count_in_stl": 2,
            "print_spacing_x_mm": 16.0,
            "overall_height_mm": 13.2,
            "head_diameter_mm": 9.6,
            "unribbed_shaft_diameter_mm": GUIDE_PIN_SHAFT_DIAMETER,
            "rib_crest_diameter_mm": GUIDE_BORE_DIAMETER,
            "rib_style": "three shallow annular press ribs, not a helical machine thread",
            "clearance_interpretation": "6.5 mm bore minus 6.0 mm shaft = 0.25 mm radial print clearance",
        },
        "pencil_collet_design": {
            "overall_height_mm": 17.0,
            "lower_shank_diameter_mm": 7.2,
            "upper_head_diameter_mm": 10.0,
            "hex_socket_across_flats_mm": 7.2,
            "hex_socket_nominal_pencil_mm": 7.0,
            "lead_channel_diameter_mm": 2.2,
            "lead_nominal_diameter_mm": 2.0,
            "split_angle_degrees": 9.0,
            "split_chord_width_at_outer_head_mm": round(2.0 * 5.0 * math.sin(math.radians(9.0) / 2.0), 3),
        },
        "mesh_construction": {
            "hole_facets_minimum": HOLE_FACETS,
            "vertex_coordinate_quantization_mm": 0.000001,
            "stl_format": "binary little-endian float32",
            "note": "Circular bores are regular faceted polygons whose vertices lie on the stated radius.",
        },
        "print_settings": {
            "layer_height_mm": 0.2,
            "supports": "none",
            "body_material": "PETG preferred, PLA acceptable",
            "pin_material": "PETG preferred for springy press ribs",
            "collet_material": "PETG or nylon-like flexible filament",
            "body_perimeters": 4,
            "body_infill_percent": 35,
            "pin_infill_percent": 60,
            "collet_perimeters": 3,
            "collet_infill_percent": 30,
            "orientation": {
                "centerscribe_body": "large flat face on build plate, stepped slots vertical",
                "centerscribe_guide_pins": "flange face on build plate, pins upright as a spaced pair",
                "centerscribe_pencil_collet": "small shank end on build plate, socket upward",
            },
            "estimated_print_time_minutes": {
                "centerscribe_body": 95,
                "centerscribe_guide_pins": 28,
                "centerscribe_pencil_collet": 24,
            },
        },
        "files": {
            filename: mesh_record(mesh, byte_lengths[filename]) for filename, mesh in meshes.items()
        },
    }

    with open(str(output_dir / "dimensions.json"), "w", encoding="ascii", newline="\n") as handle:
        json.dump(dimensions, handle, indent=2, sort_keys=True)
        handle.write("\n")

    return dimensions


def main():
    parser = argparse.ArgumentParser(description="Generate CenterScribe Pro STL files")
    parser.add_argument("--out", default=str(Path(__file__).resolve().parent), help="output directory")
    args = parser.parse_args()
    output_dir = Path(args.out).resolve()
    dimensions = write_outputs(output_dir)
    for filename in sorted(dimensions["files"]):
        record = dimensions["files"][filename]
        print(
            "%s: %d triangles, %d vertices, %d bytes"
            % (filename, record["triangle_count"], record["vertex_count"], record["byte_length"])
        )
    print("dimensions.json written")


if __name__ == "__main__":
    main()
