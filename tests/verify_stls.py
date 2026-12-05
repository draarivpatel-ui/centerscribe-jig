#!/usr/bin/env python3
"""Pure-Python verification suite for CenterScribe Pro.

Run with: python3 tests/verify_stls.py
The suite parses the binary STL files and the 3MF plate directly; it does not
trust the generator or use any third-party geometry library.
"""

import json
import math
import re
import struct
import sys
import unittest
import zipfile
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "cad"
STL_FILES = [
    "centerscribe_body.stl",
    "centerscribe_guide_pins.stl",
    "centerscribe_pencil_collet.stl",
]
EXPECTED_COMPONENTS = {
    "centerscribe_body.stl": 1,
    "centerscribe_guide_pins.stl": 2,
    "centerscribe_pencil_collet.stl": 1,
}
PLATE_FILE = "centerscribe_zero_support_plate.3mf"


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def length(a):
    return math.sqrt(dot(a, a))


def parse_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise AssertionError(path.name + " is too short to be a binary STL")
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    expected_length = 84 + triangle_count * 50
    if len(data) != expected_length:
        raise AssertionError(
            "%s byte length mismatch: actual %d, expected %d from header count %d"
            % (path.name, len(data), expected_length, triangle_count)
        )
    triangles = []
    for index in range(triangle_count):
        offset = 84 + index * 50
        normal = struct.unpack_from("<3f", data, offset)
        vertices = [struct.unpack_from("<3f", data, offset + 12 + vertex * 12) for vertex in range(3)]
        attribute = struct.unpack_from("<H", data, offset + 48)[0]
        triangles.append({"normal": normal, "vertices": vertices, "attribute": attribute})
    return {
        "path": path,
        "byte_length": len(data),
        "triangle_count": triangle_count,
        "triangles": triangles,
    }


def analyze_stl(parsed):
    vertex_ids = {}
    points = []
    indexed = []

    def vertex_id(point):
        if point not in vertex_ids:
            vertex_ids[point] = len(points)
            points.append(point)
        return vertex_ids[point]

    for triangle in parsed["triangles"]:
        indexed.append(tuple(vertex_id(point) for point in triangle["vertices"]))

    undirected = defaultdict(int)
    directed = defaultdict(int)
    adjacency = defaultdict(list)
    signed_volume = 0.0
    degenerate = []
    min_area = float("inf")
    min_normal_dot = 1.0

    for triangle_index, tri in enumerate(indexed):
        a, b, c = (points[tri[0]], points[tri[1]], points[tri[2]])
        normal_vector = cross(sub(b, a), sub(c, a))
        normal_length = length(normal_vector)
        area = normal_length * 0.5
        min_area = min(min_area, area)
        if tri[0] == tri[1] or tri[1] == tri[2] or tri[2] == tri[0] or normal_length <= 1.0e-8:
            degenerate.append(triangle_index)
        signed_volume += dot(a, cross(b, c)) / 6.0

        stored = parsed["triangles"][triangle_index]["normal"]
        stored_length = length(stored)
        if stored_length > 0.0 and normal_length > 0.0:
            min_normal_dot = min(min_normal_dot, dot(normal_vector, stored) / (normal_length * stored_length))

        for start, end in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            key = (start, end) if start < end else (end, start)
            undirected[key] += 1
            directed[(start, end)] += 1
            adjacency[key].append(triangle_index)

    bad_edge_counts = {edge: count for edge, count in undirected.items() if count != 2}
    winding_mismatches = 0
    for (start, end), count in directed.items():
        if directed.get((end, start), 0) != count:
            winding_mismatches += 1

    parent = list(range(len(indexed)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(a, b):
        ra = find(a)
        rb = find(b)
        if ra != rb:
            parent[rb] = ra

    for incident in adjacency.values():
        if len(incident) == 2:
            union(incident[0], incident[1])
    components = len({find(index) for index in range(len(indexed))}) if indexed else 0

    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    zs = [point[2] for point in points]
    return {
        "points": points,
        "indexed": indexed,
        "undirected": undirected,
        "directed": directed,
        "bad_edge_counts": bad_edge_counts,
        "winding_mismatches": winding_mismatches,
        "components": components,
        "signed_volume": signed_volume,
        "degenerate": degenerate,
        "min_area": min_area,
        "min_normal_dot": min_normal_dot,
        "bbox": {
            "min": (min(xs), min(ys), min(zs)),
            "max": (max(xs), max(ys), max(zs)),
        },
    }


USE_COORDINATE_TOP_Z = {
    "centerscribe_body.stl": 8.0,
    "centerscribe_guide_pins.stl": 11.0,
    "centerscribe_pencil_collet.stl": 20.0,
}


def print_triangle_to_use(triangle, use_top_z):
    vertices = [
        (point[0], -point[1], use_top_z - point[2])
        for point in triangle["vertices"]
    ]
    normal = triangle["normal"]
    return {
        "normal": (normal[0], -normal[1], -normal[2]),
        "vertices": vertices,
        "attribute": triangle["attribute"],
    }


def load_all():
    result = {}
    for filename in STL_FILES:
        parsed = parse_binary_stl(CAD / filename)
        # The committed STL is print-oriented.  Functional geometry checks use
        # the inverse x-axis rotation so they still measure the documented use
        # coordinate system; print orientation is checked separately below.
        use_top_z = USE_COORDINATE_TOP_Z[filename]
        use_parsed = dict(parsed)
        use_parsed["triangles"] = [
            print_triangle_to_use(triangle, use_top_z)
            for triangle in parsed["triangles"]
        ]
        result[filename] = {"parsed": use_parsed, "analysis": analyze_stl(use_parsed)}
    return result


MODELS = load_all()
DIMENSIONS = json.loads((CAD / "dimensions.json").read_text(encoding="ascii"))


def circle_vertices(points, cx, cy, radius, tolerance=4.0e-5):
    return [
        point
        for point in points
        if abs(math.hypot(point[0] - cx, point[1] - cy) - radius) <= tolerance
    ]


def triangle_area(vertices):
    return 0.5 * length(cross(sub(vertices[1], vertices[0]), sub(vertices[2], vertices[0])))


def constant_x_area(triangles, x_plane, y0, y1, z0, z1, tolerance=5.0e-5):
    total = 0.0
    count = 0
    for triangle in triangles:
        vertices = triangle["vertices"]
        xs = [point[0] for point in vertices]
        if max(xs) - min(xs) > tolerance:
            continue
        if abs((sum(xs) / 3.0) - x_plane) > tolerance:
            continue
        if not all(y0 - tolerance <= point[1] <= y1 + tolerance for point in vertices):
            continue
        if not all(z0 - tolerance <= point[2] <= z1 + tolerance for point in vertices):
            continue
        total += triangle_area(vertices)
        count += 1
    return total, count


def horizontal_shoulder_area(triangles, z, radial_test, tolerance=3.0e-5):
    total = 0.0
    count = 0
    for triangle in triangles:
        vertices = triangle["vertices"]
        if not all(abs(point[2] - z) <= tolerance for point in vertices):
            continue
        if not all(radial_test(point) for point in vertices):
            continue
        total += triangle_area(vertices)
        count += 1
    return total, count


def signed_area_xz(points):
    total = 0.0
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        total += point[0] * following[1] - following[0] * point[1]
    return total * 0.5


def solve_linear_3x3(matrix, rhs):
    rows = [list(row) for row in matrix]
    values = list(rhs)
    for column in range(3):
        pivot = max(range(column, 3), key=lambda row: abs(rows[row][column]))
        if abs(rows[pivot][column]) < 1.0e-10:
            return None
        if pivot != column:
            rows[column], rows[pivot] = rows[pivot], rows[column]
            values[column], values[pivot] = values[pivot], values[column]
        for row in range(column + 1, 3):
            factor = rows[row][column] / rows[column][column]
            for inner in range(column, 3):
                rows[row][inner] -= factor * rows[column][inner]
            values[row] -= factor * values[column]
    result = [0.0, 0.0, 0.0]
    for row in (2, 1, 0):
        if abs(rows[row][row]) < 1.0e-10:
            return None
        result[row] = (
            values[row] - sum(rows[row][column] * result[column] for column in range(row + 1, 3))
        ) / rows[row][row]
    return tuple(result)


def convex_loop_edges_xz(points):
    ordered = list(points)
    if signed_area_xz(ordered) < 0.0:
        ordered.reverse()
    edges = []
    for index, point in enumerate(ordered):
        following = ordered[(index + 1) % len(ordered)]
        dx = following[0] - point[0]
        dz = following[1] - point[1]
        edge_length = math.hypot(dx, dz)
        if edge_length <= 1.0e-9:
            continue
        nx = -dz / edge_length
        nz = dx / edge_length
        edges.append((nx, nz, nx * point[0] + nz * point[1]))
    return ordered, edges


def maximum_inscribed_circle_xz(points):
    ordered, edges = convex_loop_edges_xz(points)
    best_radius = -1.0
    best_center = None
    for first in range(len(edges)):
        for second in range(first + 1, len(edges)):
            for third in range(second + 1, len(edges)):
                matrix = []
                rhs = []
                for edge in (edges[first], edges[second], edges[third]):
                    matrix.append((edge[0], edge[1], -1.0))
                    rhs.append(edge[2])
                solution = solve_linear_3x3(matrix, rhs)
                if solution is None:
                    continue
                x_center, z_center, radius = solution
                slack = min(nx * x_center + nz * z_center - h - radius for nx, nz, h in edges)
                feasible_radius = radius + slack
                if feasible_radius > best_radius:
                    best_radius = feasible_radius
                    best_center = (x_center, z_center)
    if best_center is None:
        raise AssertionError("no feasible inscribed circle in convex bore cross-section")
    return best_radius, best_center, ordered


def point_segment_distance_xz(point, a, b):
    vx = b[0] - a[0]
    vz = b[1] - a[1]
    wx = point[0] - a[0]
    wz = point[1] - a[1]
    denominator = vx * vx + vz * vz
    if denominator <= 1.0e-12:
        return math.hypot(point[0] - a[0], point[1] - a[1])
    parameter = max(0.0, min(1.0, (wx * vx + wz * vz) / denominator))
    closest_x = a[0] + parameter * vx
    closest_z = a[1] + parameter * vz
    return math.hypot(point[0] - closest_x, point[1] - closest_z)


def point_loop_minimum_distance_xz(point, points):
    return min(
        point_segment_distance_xz(point, points[index], points[(index + 1) % len(points)])
        for index in range(len(points))
    )


def point_in_convex_loop_xz(point, points):
    _ordered, edges = convex_loop_edges_xz(points)
    return all(nx * point[0] + nz * point[1] - h >= -1.0e-7 for nx, nz, h in edges)


def triangle_plane_intersection_xz(vertices, y_plane):
    intersections = []
    for index in range(3):
        a = vertices[index]
        b = vertices[(index + 1) % 3]
        da = a[1] - y_plane
        db = b[1] - y_plane
        if abs(da) <= 1.0e-7:
            intersections.append((a[0], a[2]))
        if da * db < 0.0:
            fraction = da / (da - db)
            intersections.append((a[0] + fraction * (b[0] - a[0]), a[2] + fraction * (b[2] - a[2])))
    unique = []
    for point in intersections:
        if all(math.hypot(point[0] - other[0], point[1] - other[1]) > 1.0e-7 for other in unique):
            unique.append(point)
    if len(unique) < 2:
        return None
    best = None
    best_length = -1.0
    for first in range(len(unique)):
        for second in range(first + 1, len(unique)):
            segment_length = math.hypot(unique[first][0] - unique[second][0], unique[first][1] - unique[second][1])
            if segment_length > best_length:
                best_length = segment_length
                best = (unique[first], unique[second])
    return best


def m3_bore_cross_section(triangles, y_plane):
    boundary = []
    center_x = 8.2
    center_z = 14.5
    for triangle in triangles:
        vertices = triangle["vertices"]
        xs = [point[0] for point in vertices]
        zs = [point[2] for point in vertices]
        if max(xs) < 5.4 or min(xs) > 11.0 or max(zs) < 11.5 or min(zs) > 17.0:
            continue
        normal_vector = cross(sub(vertices[1], vertices[0]), sub(vertices[2], vertices[0]))
        normal_length = length(normal_vector)
        if normal_length <= 1.0e-9 or abs(normal_vector[1]) / normal_length > 1.0e-5:
            continue
        segment = triangle_plane_intersection_xz(vertices, y_plane)
        if segment is None:
            continue
        for point in segment:
            if math.hypot(point[0] - center_x, point[1] - center_z) > 2.8:
                continue
            if all(math.hypot(point[0] - other[0], point[1] - other[1]) > 2.0e-5 for other in boundary):
                boundary.append(point)
    boundary.sort(key=lambda point: math.atan2(point[1] - center_z, point[0] - center_x))
    return boundary


def measure_m3_bore_cross_sections(triangles):
    measurements = []
    for y_plane in (-8.0, -7.5, -4.0, -0.6, 0.6, 2.0, 4.0, 5.0):
        boundary = m3_bore_cross_section(triangles, y_plane)
        radius, center, ordered = maximum_inscribed_circle_xz(boundary)
        nominal_radius = point_loop_minimum_distance_xz((8.2, 14.5), ordered)
        measurements.append(
            {
                "y": y_plane,
                "point_count": len(boundary),
                "radius": radius,
                "diameter": radius * 2.0,
                "center": center,
                "nominal_inside": point_in_convex_loop_xz((8.2, 14.5), ordered),
                "nominal_radius": nominal_radius,
                "nominal_diameter": nominal_radius * 2.0,
                "area": abs(signed_area_xz(ordered)),
            }
        )
    return measurements


def m3_bore_wall_triangles(triangles):
    walls = []
    for triangle in triangles:
        vertices = triangle["vertices"]
        xs = [point[0] for point in vertices]
        ys = [point[1] for point in vertices]
        zs = [point[2] for point in vertices]
        if max(ys) > 5.1001:
            continue
        if max(xs) < 5.4 or min(xs) > 11.0 or max(zs) < 11.5 or min(zs) > 17.0:
            continue
        normal_vector = cross(sub(vertices[1], vertices[0]), sub(vertices[2], vertices[0]))
        normal_length = length(normal_vector)
        if normal_length <= 1.0e-9 or abs(normal_vector[1]) / normal_length > 1.0e-5:
            continue
        walls.append(triangle)
    return walls


def projected_m3_bore_contour(triangles):
    walls = m3_bore_wall_triangles(triangles)
    contour = []
    center_x = 8.2
    center_z = 14.5
    for triangle in walls:
        for vertex in triangle["vertices"]:
            point = (vertex[0], vertex[2])
            if math.hypot(point[0] - center_x, point[1] - center_z) > 2.8:
                continue
            if all(math.hypot(point[0] - other[0], point[1] - other[1]) > 2.0e-5 for other in contour):
                contour.append(point)
    contour.sort(key=lambda point: math.atan2(point[1] - center_z, point[0] - center_x))
    return walls, contour


def line_distance_and_parameter_xz(point, a, b):
    vx = b[0] - a[0]
    vz = b[1] - a[1]
    denominator = vx * vx + vz * vz
    if denominator <= 1.0e-12:
        return float("inf"), 0.0
    distance = abs(vx * (point[1] - a[1]) - vz * (point[0] - a[0])) / math.sqrt(denominator)
    parameter = ((point[0] - a[0]) * vx + (point[1] - a[1]) * vz) / denominator
    return distance, parameter


def merge_intervals(intervals, tolerance=2.0e-5):
    merged = []
    for start, end in sorted(intervals):
        if not merged or start > merged[-1][1] + tolerance:
            merged.append([start, end])
        else:
            merged[-1][1] = max(merged[-1][1], end)
    return merged


def m3_bore_edge_coverage(wall_triangles, contour):
    coverage = [[] for _point in contour]
    unmapped = []
    for triangle_index, triangle in enumerate(wall_triangles):
        vertices = triangle["vertices"]
        projected = [(vertex[0], vertex[2]) for vertex in vertices]
        ys = [vertex[1] for vertex in vertices]
        matches = []
        for edge_index, start in enumerate(contour):
            end = contour[(edge_index + 1) % len(contour)]
            if all(
                line_distance_and_parameter_xz(point, start, end)[0] <= 3.0e-5
                and -1.0e-5 <= line_distance_and_parameter_xz(point, start, end)[1] <= 1.0 + 1.0e-5
                for point in projected
            ):
                matches.append(edge_index)
        if len(matches) == 1:
            coverage[matches[0]].append((min(ys), max(ys)))
        else:
            unmapped.append(triangle_index)
    return coverage, unmapped


def measure_m3_bore_wall_continuity(triangles):
    wall_triangles, contour = projected_m3_bore_contour(triangles)
    radius, center, ordered = maximum_inscribed_circle_xz(contour)
    coverage, unmapped = m3_bore_edge_coverage(wall_triangles, contour)
    return {
        "wall_triangle_count": len(wall_triangles),
        "contour": ordered,
        "radius": radius,
        "diameter": radius * 2.0,
        "center": center,
        "nominal_inside": point_in_convex_loop_xz((8.2, 14.5), ordered),
        "nominal_radius": point_loop_minimum_distance_xz((8.2, 14.5), ordered),
        "nominal_diameter": point_loop_minimum_distance_xz((8.2, 14.5), ordered) * 2.0,
        "coverage": coverage,
        "unmapped": unmapped,
    }


def load_3mf():
    path = CAD / PLATE_FILE
    with zipfile.ZipFile(str(path)) as archive:
        bad = archive.testzip()
        if bad is not None:
            raise AssertionError("corrupt member in 3MF zip: " + bad)
        names = set(archive.namelist())
        xml_bytes = archive.read("3D/3dmodel.model")
    root = ET.fromstring(xml_bytes)
    return path, names, root


class CenterScribeVerification(unittest.TestCase):
    def test_required_files_exist_and_are_nonempty(self):
        required = [
            "LICENSE",
            "cad/generate_centerscribe.py",
            "cad/render_centerscribe_hero.py",
            "cad/dimensions.json",
            "cad/" + PLATE_FILE,
            "tests/verify_stls.py",
            "index.html",
            "styles.css",
            "app.js",
            "README.md",
            "MAKERWORLD_UPLOAD_PACK.md",
            "docs/render_hero_cad.png",
        ] + ["cad/" + name for name in STL_FILES]
        for relative in required:
            path = ROOT / relative
            self.assertTrue(path.is_file(), relative + " is missing")
            self.assertGreater(path.stat().st_size, 0, relative + " is empty")

    def test_generator_uses_only_documented_geometry_dependencies(self):
        source = (CAD / "generate_centerscribe.py").read_text(encoding="ascii")
        imports = re.findall(r"^\s*(?:from|import)\s+([a-zA-Z0-9_]+)", source, flags=re.MULTILINE)
        allowed = {"argparse", "json", "math", "struct", "zipfile", "collections", "pathlib", "numpy", "manifold3d"}
        self.assertTrue(imports, "generator has no imports")
        self.assertIn("manifold3d", imports, "collet boolean kernel import is missing")
        self.assertTrue(set(imports).issubset(allowed), "unexpected imports: " + repr(sorted(set(imports) - allowed)))
        self.assertNotRegex(source, r"^\s*(?:import|from)\s+(?:subprocess|ctypes|socket|urllib|requests|trimesh|cadquery|openscad)\b")
        self.assertIn("manifold3d boolean geometry", DIMENSIONS["mesh_construction"]["collet_geometry_kernel"])

    def test_exact_binary_stl_byte_lengths(self):
        for filename, model in MODELS.items():
            parsed = model["parsed"]
            self.assertEqual(parsed["byte_length"], 84 + parsed["triangle_count"] * 50, filename)
            self.assertEqual(parsed["byte_length"], (CAD / filename).stat().st_size, filename)
            self.assertEqual(parsed["byte_length"], DIMENSIONS["files"][filename]["byte_length"], filename)
            self.assertEqual(parsed["triangle_count"], DIMENSIONS["files"][filename]["triangle_count"], filename)

    def test_zero_degenerate_triangles_and_printable_mesh_quality(self):
        for filename, model in MODELS.items():
            analysis = model["analysis"]
            self.assertEqual(analysis["degenerate"], [], filename)
            self.assertGreater(analysis["min_area"], 0.01, filename + " has sliver triangles below 0.01 mm2")

    def test_every_edge_is_shared_by_exactly_two_triangles(self):
        for filename, model in MODELS.items():
            bad = model["analysis"]["bad_edge_counts"]
            self.assertEqual(bad, {}, filename + " has non-manifold or open edges: " + repr(list(bad.items())[:5]))

    def test_consistent_outward_winding_and_stored_normals(self):
        for filename, model in MODELS.items():
            analysis = model["analysis"]
            self.assertEqual(analysis["winding_mismatches"], 0, filename)
            self.assertGreater(analysis["min_normal_dot"], 0.999999, filename + " stored normal disagrees with winding")

    def test_positive_signed_volumes(self):
        for filename, model in MODELS.items():
            self.assertGreater(model["analysis"]["signed_volume"], 0.0, filename)
            self.assertGreater(DIMENSIONS["files"][filename]["validation"]["signed_volume_mm3"], 0.0, filename)

    def test_expected_connected_component_counts(self):
        for filename, expected in EXPECTED_COMPONENTS.items():
            self.assertEqual(MODELS[filename]["analysis"]["components"], expected, filename)

    def test_body_use_orientation_and_bbox(self):
        analysis = MODELS["centerscribe_body.stl"]["analysis"]
        bbox = analysis["bbox"]
        self.assertAlmostEqual(bbox["min"][0], -68.0, places=5)
        self.assertAlmostEqual(bbox["max"][0], 64.0, places=5)
        self.assertAlmostEqual(bbox["min"][1], -20.0, places=5)
        self.assertAlmostEqual(bbox["max"][1], 20.0, places=5)
        self.assertAlmostEqual(bbox["min"][2], -6.0, places=5)
        self.assertAlmostEqual(bbox["max"][2], 8.0, places=5)
        self.assertEqual(DIMENSIONS["body_design"]["main_plate_plan_mm"], [128.0, 40.0])
        self.assertEqual(DIMENSIONS["body_design"]["overall_plan_including_lip_mm"], [132.0, 40.0])

    def test_body_has_no_recessed_offset_pocket_z_levels(self):
        points = MODELS["centerscribe_body.stl"]["analysis"]["points"]
        z_levels = {round(point[2], 5) for point in points}
        self.assertEqual(z_levels, {-6.0, 0.0, 8.0})
        body_json = json.dumps(DIMENSIONS["body_design"])
        self.assertNotIn("continuous_floor_under_recess", body_json)
        self.assertNotIn("recess_depth_from_top", body_json)
        self.assertNotIn("edge_offset_steps", DIMENSIONS["body_design"])

    def test_downward_lip_registration_face_is_real_and_generous(self):
        triangles = MODELS["centerscribe_body.stl"]["parsed"]["triangles"]
        area, count = constant_x_area(triangles, -64.0, 0.0, 20.0, -6.0, 0.0)
        self.assertGreaterEqual(count, 2, "missing downward lip registration triangles")
        self.assertAlmostEqual(area, 120.0, delta=0.01)
        lip = DIMENSIONS["body_design"]["edge_offset_lip"]
        self.assertEqual(lip["type"], "integrated downward end lip, not a recessed pocket")
        self.assertEqual(lip["reference_plane_x_mm"], -64.0)
        self.assertEqual(lip["contact_y_range_mm"], [0.0, 20.0])
        self.assertGreaterEqual(lip["contact_length_along_y_mm"], 18.0)
        self.assertEqual(lip["downward_depth_below_board_face_mm"], 6.0)
        self.assertEqual(lip["vertical_contact_z_range_mm"], [-6.0, 0.0])

    def test_rigid_two_pin_centering_system_and_capacity_math(self):
        centering = DIMENSIONS["centering_system"]
        self.assertEqual(centering["type"], "rigid symmetric two-pin twist-to-center beam")
        self.assertEqual(centering["flex_members"], "none")
        self.assertEqual(centering["maximum_documented_twist_degrees"], 65.0)
        pin_diameter = 6.0
        inner_min = 54.0 * math.cos(math.radians(65.0)) - pin_diameter
        outer_min = 100.0 * math.cos(math.radians(65.0)) - pin_diameter
        self.assertAlmostEqual(inner_min, 16.82138613399777, places=9)
        self.assertAlmostEqual(outer_min, 36.261826174069945, places=9)
        self.assertEqual(centering["pin_pairs"]["inner"]["geometric_width_range_mm"], [round(inner_min, 3), 48.0])
        self.assertEqual(centering["pin_pairs"]["outer"]["geometric_width_range_mm"], [round(outer_min, 3), 94.0])
        self.assertEqual(centering["theoretical_geometric_capacity_mm"], [16.821, 94.0])
        self.assertTrue(centering["capacity_is_continuous"])
        self.assertIn("not a measured accuracy claim", centering["capacity_note"])

    def test_center_bore_is_exact_12_4_mm_faceted_circle(self):
        points = MODELS["centerscribe_body.stl"]["analysis"]["points"]
        bore = circle_vertices(points, 0.0, 0.0, 6.2)
        self.assertGreaterEqual(len(bore), 96)
        min_x = min(point[0] for point in bore)
        max_x = max(point[0] for point in bore)
        min_y = min(point[1] for point in bore)
        max_y = max(point[1] for point in bore)
        self.assertAlmostEqual(max_x - min_x, 12.4, delta=2.0e-5)
        self.assertAlmostEqual(max_y - min_y, 12.4, delta=2.0e-5)
        self.assertAlmostEqual((min_x + max_x) * 0.5, 0.0, delta=2.0e-5)
        self.assertAlmostEqual((min_y + max_y) * 0.5, 0.0, delta=2.0e-5)
        center = DIMENSIONS["body_design"]["center_bore"]
        self.assertEqual(center["diameter_mm"], 12.4)
        self.assertEqual(center["collet_shank_diameter_mm"], 12.0)
        self.assertEqual(center["radial_clearance_mm"], 0.2)

    def test_four_guide_bores_are_symmetric_inner_and_outer_pairs(self):
        points = MODELS["centerscribe_body.stl"]["analysis"]["points"]
        expected = [(-27.0, 0.0), (27.0, 0.0), (-50.0, 0.0), (50.0, 0.0)]
        for cx, cy in expected:
            vertices = circle_vertices(points, cx, cy, 3.2)
            self.assertGreaterEqual(len(vertices), 48, "missing guide bore at %g,%g" % (cx, cy))
            min_x = min(point[0] for point in vertices)
            max_x = max(point[0] for point in vertices)
            self.assertAlmostEqual(max_x - min_x, 6.4, delta=2.0e-5)
            self.assertAlmostEqual((min_x + max_x) * 0.5, cx, delta=2.0e-5)
        self.assertEqual(DIMENSIONS["body_design"]["guide_bores"]["radial_print_clearance_mm"], 0.2)

    def test_offset_lead_holes_are_exactly_indexed_from_lip(self):
        points = MODELS["centerscribe_body.stl"]["analysis"]["points"]
        expected = [(-59.0, 5.0), (-54.0, 10.0), (-49.0, 15.0), (-44.0, 20.0)]
        for cx, offset in expected:
            vertices = circle_vertices(points, cx, 10.0, 1.3)
            self.assertGreaterEqual(len(vertices), 12, "missing %g mm offset hole" % offset)
            min_x = min(point[0] for point in vertices)
            max_x = max(point[0] for point in vertices)
            self.assertAlmostEqual(max_x - min_x, 2.6, delta=2.0e-5)
            self.assertAlmostEqual(cx - (-64.0), offset, delta=1.0e-9)
        hole_data = DIMENSIONS["body_design"]["edge_offset_holes"]
        self.assertEqual(hole_data["offsets_from_lip_mm"], [5.0, 10.0, 15.0, 20.0])
        self.assertEqual(hole_data["diameter_mm"], 2.6)
        self.assertEqual(hole_data["radial_clearance_mm"], 0.3)

    def test_guide_pin_profile_shoulder_clearance_and_contact_length(self):
        analysis = MODELS["centerscribe_guide_pins.stl"]["analysis"]
        bbox = analysis["bbox"]
        self.assertAlmostEqual(bbox["min"][2], -13.0, places=5)
        self.assertAlmostEqual(bbox["max"][2], 11.0, places=5)
        self.assertAlmostEqual(bbox["max"][2] - bbox["min"][2], 24.0, places=5)

        points = analysis["points"]
        for center_x in (-10.0, 10.0):
            half = [point for point in points if (point[0] < 0.0) == (center_x < 0.0)]
            radii = [math.hypot(point[0] - center_x, point[1]) for point in half]
            self.assertTrue(any(abs(radius - 3.0) <= 4.0e-5 for radius in radii), "missing 6.0 mm shaft")
            self.assertTrue(any(abs(radius - 3.25) <= 4.0e-5 for radius in radii), "missing 6.5 mm rib crest")
            self.assertAlmostEqual(max(radii), 4.8, delta=4.0e-5)
            contact = [point for point in half if abs(math.hypot(point[0] - center_x, point[1]) - 3.0) <= 4.0e-5 and -11.5 <= point[2] <= 0.0]
            self.assertTrue(contact, "missing full-diameter edge-contact cylinder")

        def pin_shoulder_point(point):
            cx = -10.0 if point[0] < 0.0 else 10.0
            radius = math.hypot(point[0] - cx, point[1])
            return 2.95 <= radius <= 4.85

        triangles = MODELS["centerscribe_guide_pins.stl"]["parsed"]["triangles"]
        shoulder_area, shoulder_count = horizontal_shoulder_area(triangles, 8.0, pin_shoulder_point)
        self.assertGreater(shoulder_count, 40)
        self.assertGreater(shoulder_area, 80.0)
        pin = DIMENSIONS["guide_pin_design"]
        self.assertEqual(pin["shaft_radial_clearance_mm"], 0.2)
        self.assertEqual(pin["rib_nominal_radial_interference_mm"], 0.05)
        self.assertEqual(pin["positive_shoulder"]["z_mm"], 8.0)
        self.assertEqual(pin["full_diameter_edge_contact_below_board_mm"], 11.5)

    def test_collet_bbox_rectangular_clamp_boss_and_straight_hex_socket(self):
        analysis = MODELS["centerscribe_pencil_collet.stl"]["analysis"]
        bbox = analysis["bbox"]
        self.assertAlmostEqual(bbox["min"][0], -7.0, places=5)
        self.assertAlmostEqual(bbox["max"][0], 13.2, places=5)
        self.assertAlmostEqual(bbox["min"][1], -8.0, places=5)
        self.assertAlmostEqual(bbox["max"][1], 8.0, places=5)
        self.assertAlmostEqual(bbox["min"][2], 0.0, places=5)
        self.assertAlmostEqual(bbox["max"][2], 20.0, places=5)
        points = analysis["points"]

        circumradius = 7.4 / math.sqrt(3.0)
        expected_corners = []
        for index in range(6):
            theta = math.radians(30.0 + 60.0 * index)
            expected_corners.append((circumradius * math.cos(theta), circumradius * math.sin(theta)))
        xy_by_z = []
        for z in (0.0, 20.0):
            inner = [point for point in points if abs(point[2] - z) <= 3.0e-5 and math.hypot(point[0], point[1]) < 5.0]
            self.assertGreaterEqual(len(inner), 8, "missing hex socket vertices at z=%g" % z)
            for expected in expected_corners:
                self.assertTrue(
                    any(math.hypot(point[0] - expected[0], point[1] - expected[1]) <= 5.0e-5 for point in inner),
                    "missing hex corner %r at z=%g" % (expected, z),
                )
            xy_by_z.append({(round(point[0], 4), round(point[1], 4)) for point in inner})
        self.assertEqual(xy_by_z[0], xy_by_z[1], "hex socket is not straight through the collet")

        shank_outer = [math.hypot(point[0], point[1]) for point in points if -1.0e-5 <= point[2] <= 8.0 + 1.0e-5]
        self.assertTrue(any(abs(radius - 6.0) <= 4.0e-5 for radius in shank_outer), "missing 12.0 mm shank")

    def test_collet_positive_shoulder_wall_thickness_and_clearance(self):
        triangles = MODELS["centerscribe_pencil_collet.stl"]["parsed"]["triangles"]
        shoulder_area = 0.0
        shoulder_count = 0
        for triangle in triangles:
            vertices = triangle["vertices"]
            if not all(abs(point[2] - 8.0) <= 4.0e-5 for point in vertices):
                continue
            normal_vector = cross(sub(vertices[1], vertices[0]), sub(vertices[2], vertices[0]))
            if normal_vector[2] < 0.0:
                shoulder_area += triangle_area(vertices)
                shoulder_count += 1
        self.assertGreater(shoulder_count, 20)
        self.assertGreater(shoulder_area, 150.0)

        collet = DIMENSIONS["pencil_collet_design"]
        self.assertEqual(collet["body_bore_radial_clearance_mm"], 0.2)
        self.assertEqual(collet["minimum_load_bearing_wall_mm"], 1.6)
        self.assertGreaterEqual(collet["minimum_shank_wall_at_hex_corner_mm"], 1.5)
        self.assertAlmostEqual(collet["minimum_shank_wall_at_hex_corner_mm"], 1.727608, delta=0.000001)
        for name, value in collet["wall_clearances_mm"].items():
            self.assertGreaterEqual(value, 1.5, name + " is below 1.5 mm")
        self.assertIn("no strict over-45-degree downward area", collet["internal_overhangs"])

    def test_collet_parallel_split_is_real_aligned_and_closable(self):
        collet = DIMENSIONS["pencil_collet_design"]
        split = collet["parallel_split"]
        self.assertEqual(split["orientation"], "parallel x-z slot opening through the +x clamp face")
        self.assertAlmostEqual(split["width_mm"], 1.045869, delta=0.000001)
        self.assertGreaterEqual(split["closing_travel_mm"], 0.9)
        self.assertLessEqual(split["closing_travel_mm"], 1.2)

        points = MODELS["centerscribe_pencil_collet.stl"]["analysis"]["points"]
        half_width = split["half_width_mm"]
        for sign in (-1.0, 1.0):
            plane_points = [
                point
                for point in points
                if abs(point[1] - sign * half_width) <= 6.0e-5 and point[0] > 4.0
            ]
            self.assertGreaterEqual(len(plane_points), 12, "missing split boundary vertices")
            self.assertAlmostEqual(min(point[0] for point in plane_points), 5.977168, delta=0.0001)
            self.assertAlmostEqual(max(point[0] for point in plane_points), 13.2, delta=5.0e-5)
            self.assertAlmostEqual(min(point[2] for point in plane_points), 0.0, delta=5.0e-5)
            self.assertAlmostEqual(max(point[2] for point in plane_points), 20.0, delta=5.0e-5)

    def test_m3_pinch_clearance_bore_geometry_and_walls(self):
        points = MODELS["centerscribe_pencil_collet.stl"]["analysis"]["points"]
        mouth = [
            point
            for point in points
            if abs(point[1] + 8.0) <= 4.0e-5 and 5.4 <= point[0] <= 11.0 and 11.5 <= point[2] <= 17.0
        ]
        self.assertEqual(len(mouth), 26, "missing compensated teardrop clearance bore mouth vertices")
        min_x = min(point[0] for point in mouth)
        max_x = max(point[0] for point in mouth)
        min_z = min(point[2] for point in mouth)
        max_z = max(point[2] for point in mouth)
        self.assertAlmostEqual(max_x - min_x, 3.4265, delta=4.0e-5)
        self.assertAlmostEqual((min_x + max_x) * 0.5, 8.2, delta=4.0e-5)
        self.assertAlmostEqual(max_z, 16.21325, delta=4.0e-5)
        self.assertAlmostEqual(min_z, 11.930125, delta=4.0e-5)
        self.assertTrue(any(abs(point[0] - 8.2) <= 4.0e-5 and abs(point[2] - 11.930125) <= 4.0e-5 for point in mouth), "missing 45-degree teardrop apex")

        mechanism = DIMENSIONS["pencil_collet_design"]["compression_mechanism"]
        bore = mechanism["clearance_bore"]
        self.assertEqual(mechanism["screw_axis"], "y")
        self.assertEqual(bore["nominal_circular_diameter_mm"], 3.4)
        self.assertEqual(bore["minimum_inscribed_diameter_mm"], 3.41)
        self.assertEqual(bore["polygon_circumscribed_diameter_mm"], 3.4265)
        self.assertEqual(bore["radial_clearance_for_m3_mm"], 0.2)
        self.assertEqual(bore["minimum_inscribed_radial_clearance_for_m3_mm"], 0.205)
        self.assertEqual(bore["arc_segments"], 24)
        self.assertIn("270-degree circular arc", bore["profile"])
        self.assertIn("48.3-degree pointed floor", bore["profile"])
        self.assertEqual(bore["floor_apex_depth_below_center_mm"], 2.569875)
        walls = DIMENSIONS["pencil_collet_design"]["wall_clearances_mm"]
        self.assertEqual(walls["pinch_bore_to_hex_socket_x"], 2.78675)
        self.assertEqual(walls["pinch_bore_to_outer_x"], 3.28675)
        self.assertEqual(walls["pinch_bore_below"], 3.930125)
        self.assertEqual(walls["pinch_bore_above"], 3.78675)
        self.assertGreaterEqual(walls["pinch_bore_below"], 1.5)
        self.assertGreaterEqual(walls["pinch_bore_above"], 1.5)

    def test_m3_clearance_bore_inscribed_circle_passes_m3_through_bore(self):
        triangles = MODELS["centerscribe_pencil_collet.stl"]["parsed"]["triangles"]
        measurements = measure_m3_bore_cross_sections(triangles)
        self.assertEqual(len(measurements), 8)
        for measurement in measurements:
            self.assertGreaterEqual(measurement["point_count"], 24, "incomplete bore boundary at y=%g" % measurement["y"])
            self.assertAlmostEqual(measurement["area"], 9.984883, delta=0.002)
            self.assertAlmostEqual(measurement["center"][0], 8.2, delta=0.002)
            self.assertAlmostEqual(measurement["center"][1], 14.5, delta=0.002)
            self.assertGreaterEqual(measurement["diameter"], 3.4, "maximum inscribed diameter is too small at y=%g" % measurement["y"])
            self.assertGreaterEqual(measurement["radius"] - 1.5, 0.2, "M3 radial clearance is too small at y=%g" % measurement["y"])
            self.assertTrue(measurement["nominal_inside"], "nominal screw center is outside the bore at y=%g" % measurement["y"])
            self.assertGreaterEqual(measurement["nominal_diameter"], 3.4, "nominal screw axis is obstructed at y=%g" % measurement["y"])
        minimum_diameter = min(measurement["diameter"] for measurement in measurements)
        minimum_nominal_diameter = min(measurement["nominal_diameter"] for measurement in measurements)
        self.assertGreaterEqual(minimum_diameter, 3.4)
        self.assertGreaterEqual(minimum_nominal_diameter, 3.4)

        continuity = measure_m3_bore_wall_continuity(triangles)
        self.assertEqual(continuity["wall_triangle_count"], 104)
        self.assertEqual(len(continuity["contour"]), 26)
        self.assertEqual(continuity["unmapped"], [])
        self.assertTrue(continuity["nominal_inside"])
        self.assertGreaterEqual(continuity["diameter"], 3.4)
        self.assertGreaterEqual(continuity["nominal_diameter"], 3.4)
        self.assertAlmostEqual(continuity["center"][0], 8.2, delta=0.002)
        self.assertAlmostEqual(continuity["center"][1], 14.5, delta=0.002)
        for edge_coverage in continuity["coverage"]:
            merged = merge_intervals(edge_coverage)
            self.assertEqual(len(merged), 2, "one bore edge does not span both clamp ears")
            self.assertAlmostEqual(merged[0][0], -8.0, delta=5.0e-5)
            self.assertAlmostEqual(merged[0][1], -0.522934, delta=5.0e-5)
            self.assertAlmostEqual(merged[1][0], 0.522934, delta=5.0e-5)
            self.assertAlmostEqual(merged[1][1], 5.1, delta=5.0e-5)

    def test_m3_captive_nut_pocket_geometry_depth_and_screw_length(self):
        points = MODELS["centerscribe_pencil_collet.stl"]["analysis"]["points"]
        for y_plane, minimum_count in ((8.0, 6), (5.1, 6)):
            pocket = [
                point
                for point in points
                if abs(point[1] - y_plane) <= 4.0e-5 and 5.2 <= point[0] <= 11.2 and 9.5 <= point[2] <= 18.0
            ]
            self.assertGreaterEqual(len(pocket), minimum_count, "missing nut pocket contour at y=%g" % y_plane)
            min_x = min(point[0] for point in pocket)
            max_x = max(point[0] for point in pocket)
            min_z = min(point[2] for point in pocket)
            max_z = max(point[2] for point in pocket)
            self.assertAlmostEqual(max_x - min_x, 5.8, delta=4.0e-5)
            self.assertAlmostEqual((min_x + max_x) * 0.5, 8.2, delta=4.0e-5)
            self.assertAlmostEqual(min_z, 9.715815, delta=4.0e-5)
            self.assertAlmostEqual(max_z, 17.848632, delta=4.0e-5)

        pocket_data = DIMENSIONS["pencil_collet_design"]["compression_mechanism"]["captive_nut_pocket"]
        self.assertEqual(pocket_data["standard_nut_across_flats_mm"], 5.5)
        self.assertEqual(pocket_data["pocket_across_flats_mm"], 5.8)
        self.assertEqual(pocket_data["flat_clearance_per_side_mm"], 0.15)
        self.assertEqual(pocket_data["depth_along_y_mm"], 2.9)
        self.assertEqual(pocket_data["back_y_mm"], 5.1)
        screw_reach = pocket_data["back_y_mm"] - (-8.0) + pocket_data["standard_nut_nominal_thickness_mm"]
        self.assertAlmostEqual(screw_reach, 15.5, places=6)
        self.assertLessEqual(screw_reach, DIMENSIONS["pencil_collet_design"]["compression_mechanism"]["minimum_screw_length_mm"])
        walls = DIMENSIONS["pencil_collet_design"]["wall_clearances_mm"]
        self.assertEqual(walls["nut_pocket_to_outer_x"], 2.1)
        self.assertEqual(walls["nut_pocket_to_hex_socket_x"], 1.6)
        self.assertGreaterEqual(walls["nut_pocket_below"], 1.5)
        self.assertGreaterEqual(walls["nut_pocket_above"], 1.5)

    def test_print_orientation_has_no_horizontal_downfaces_above_bed(self):
        for filename in STL_FILES:
            parsed = parse_binary_stl(CAD / filename)
            zmin = min(point[2] for triangle in parsed["triangles"] for point in triangle["vertices"])
            strict_over45 = 0.0
            bed_contact = 0.0
            for triangle in parsed["triangles"]:
                vertices = triangle["vertices"]
                normal_vector = cross(sub(vertices[1], vertices[0]), sub(vertices[2], vertices[0]))
                normal_length = length(normal_vector)
                if normal_length <= 1.0e-9:
                    continue
                nx = normal_vector[0] / normal_length
                ny = normal_vector[1] / normal_length
                nz = normal_vector[2] / normal_length
                area = normal_length * 0.5
                horizontal = math.hypot(nx, ny)
                centroid_z = sum(point[2] for point in vertices) / 3.0
                if nz < 0.0 and math.degrees(math.atan2(-nz, horizontal)) > 45.0 and centroid_z > 0.25:
                    strict_over45 += area
                if nz < 0.0 and horizontal <= 1.0e-8 and all(abs(point[2] - zmin) <= 1.0e-6 for point in vertices):
                    bed_contact += area
            self.assertEqual(zmin, 0.0, filename + " is not seated exactly at z=0")
            self.assertGreater(bed_contact, 0.0, filename + " has no planar bed contact")
            self.assertEqual(strict_over45, 0.0, filename + " has strict over-45-degree downward area")
        _path, _names, root = load_3mf()
        namespace = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
        items = root.findall(".//m:item", namespace)
        transforms = {item.attrib["objectid"]: [float(value) for value in item.attrib.get("transform", "").split()] for item in items}
        for obj in root.findall(".//m:object", namespace):
            vertices_element = obj.find(".//m:vertices", namespace)
            triangles_element = obj.find(".//m:triangles", namespace)
            vertices = [
                (
                    float(vertex.attrib["x"]),
                    float(vertex.attrib["y"]),
                    float(vertex.attrib["z"]),
                )
                for vertex in vertices_element
            ]
            transform = transforms[obj.attrib["id"]]
            tz = transform[11]
            horizontal_area = 0.0
            shallowest_angle = 90.0
            for face in triangles_element:
                triangle = []
                for key in ("v1", "v2", "v3"):
                    point = vertices[int(face.attrib[key])]
                    triangle.append((point[0], point[1], point[2] + tz))
                normal_vector = cross(sub(triangle[1], triangle[0]), sub(triangle[2], triangle[0]))
                normal_length = length(normal_vector)
                if normal_length <= 1.0e-9:
                    continue
                nz = normal_vector[2] / normal_length
                if nz >= 0.0 or max(point[2] for point in triangle) <= 1.0e-5:
                    continue
                angle_above_horizontal = math.degrees(math.acos(min(1.0, abs(nz))))
                shallowest_angle = min(shallowest_angle, angle_above_horizontal)
                if angle_above_horizontal < 0.01:
                    horizontal_area += normal_length * 0.5
            self.assertEqual(horizontal_area, 0.0, obj.attrib["name"] + " has horizontal downfaces above the bed")
            if obj.attrib["name"] == "centerscribe_pencil_collet_inverted_zero_support":
                self.assertGreaterEqual(shallowest_angle, 29.999, "collet has an overhang shallower than the nut-pocket hex facets")

    def test_3mf_zip_xml_objects_triangle_counts_and_plate_z(self):
        path, names, root = load_3mf()
        self.assertEqual(names, {"[Content_Types].xml", "_rels/.rels", "3D/3dmodel.model"})
        self.assertEqual(root.attrib.get("unit"), "millimeter")
        namespace = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
        objects = root.findall(".//m:object", namespace)
        items = root.findall(".//m:item", namespace)
        self.assertEqual(len(objects), 3)
        self.assertEqual(len(items), 3)
        transforms = {item.attrib["objectid"]: [float(value) for value in item.attrib.get("transform", "").split()] for item in items}
        expected_names = {
            "centerscribe_body.stl": "centerscribe_body_inverted_zero_support",
            "centerscribe_guide_pins.stl": "centerscribe_guide_pins_inverted_zero_support",
            "centerscribe_pencil_collet.stl": "centerscribe_pencil_collet_inverted_zero_support",
        }
        seen_sources = set()
        placed_boxes = []
        for obj in objects:
            name = obj.attrib["name"]
            matched = [source for source, object_name in expected_names.items() if object_name == name]
            self.assertEqual(len(matched), 1, "unexpected 3MF object " + name)
            source = matched[0]
            seen_sources.add(source)
            vertices_element = obj.find(".//m:vertices", namespace)
            triangles_element = obj.find(".//m:triangles", namespace)
            vertices = [
                (
                    float(vertex.attrib["x"]),
                    float(vertex.attrib["y"]),
                    float(vertex.attrib["z"]),
                )
                for vertex in vertices_element
            ]
            triangles = list(triangles_element)
            self.assertEqual(len(vertices), DIMENSIONS["files"][source]["vertex_count"], source)
            self.assertEqual(len(triangles), DIMENSIONS["files"][source]["triangle_count"], source)
            transform = transforms[obj.attrib["id"]]
            self.assertEqual(len(transform), 12)
            tx = transform[9]
            ty = transform[10]
            tz = transform[11]
            placed_zs = [point[2] + tz for point in vertices]
            self.assertGreaterEqual(min(placed_zs), -1.0e-6, name + " dips below the print plate")
            self.assertAlmostEqual(min(placed_zs), 0.0, places=5, msg=name + " does not touch the print plate")
            box = (
                min(point[0] + tx for point in vertices),
                max(point[0] + tx for point in vertices),
                min(point[1] + ty for point in vertices),
                max(point[1] + ty for point in vertices),
            )
            self.assertGreaterEqual(box[0], 0.0, name + " leaves the plate at negative x")
            self.assertGreaterEqual(box[2], 0.0, name + " leaves the plate at negative y")
            self.assertLessEqual(box[1], 220.0, name + " leaves a 220 mm plate in x")
            self.assertLessEqual(box[3], 220.0, name + " leaves a 220 mm plate in y")
            placed_boxes.append((name, box))
        for first_index, (first_name, first_box) in enumerate(placed_boxes):
            for second_name, second_box in placed_boxes[first_index + 1:]:
                overlap_x = min(first_box[1], second_box[1]) - max(first_box[0], second_box[0])
                overlap_y = min(first_box[3], second_box[3]) - max(first_box[2], second_box[2])
                self.assertFalse(
                    overlap_x > 1.0e-6 and overlap_y > 1.0e-6,
                    first_name + " overlaps " + second_name + " in plate XY",
                )
        self.assertEqual(seen_sources, set(STL_FILES))
        self.assertEqual(path.stat().st_size, DIMENSIONS["files"][PLATE_FILE]["byte_length"])

    def test_dimensions_json_mesh_statistics_and_honest_print_settings(self):
        self.assertEqual(DIMENSIONS["units"], "mm")
        self.assertEqual(DIMENSIONS["mesh_construction"]["stl_format"], "binary little-endian float32")
        self.assertIn("unprinted parametric prototype", DIMENSIONS["design_status"])
        self.assertIn("not a sliced or printed result", DIMENSIONS["zero_support_plate"]["validation_scope"])
        for filename in STL_FILES:
            record = DIMENSIONS["files"][filename]
            analysis = MODELS[filename]["analysis"]
            self.assertEqual(record["vertex_count"], len(analysis["points"]), filename)
            validation = record["validation"]
            self.assertTrue(validation["watertight_edge_pairs"], filename)
            self.assertTrue(validation["consistent_outward_winding"], filename)
            self.assertTrue(validation["positive_signed_volume"], filename)
            self.assertEqual(validation["connected_components"], EXPECTED_COMPONENTS[filename], filename)
            self.assertEqual(validation["problems"], [], filename)
        self.assertIn("none required", DIMENSIONS["print_settings"]["supports"])
        self.assertIn("validate in a slicer", DIMENSIONS["print_settings"]["supports"])
        self.assertGreaterEqual(DIMENSIONS["print_settings"]["body_perimeters"], 3)

    def test_offline_html_css_js_contract_and_honest_visualization_language(self):
        html = (ROOT / "index.html").read_text(encoding="ascii")
        css = (ROOT / "styles.css").read_text(encoding="ascii")
        js = (ROOT / "app.js").read_text(encoding="ascii")
        for name, source in (("index.html", html), ("styles.css", css), ("app.js", js)):
            # index.html may carry absolute URLs only in its own first-party social preview meta tags.
            if name == "index.html":
                source = re.sub(
                    r'<meta (?:property|name)="(?:og:url|og:image|twitter:image)" content="https'
                    + r'://aariv\.xyz/centerscribe-jig/[^"]*">',
                    "",
                    source,
                )
                source = source.replace(
                    '<link rel="canonical" href="https' + '://aariv.xyz/centerscribe-jig/" />',
                    "",
                )
            self.assertNotRegex(source, r"https?://", name + " must not reference a network URL")
        self.assertEqual(html.count('<link rel="canonical" href="https' + '://aariv.xyz/centerscribe-jig/" />'), 1)
        self.assertNotRegex(js, r"fetch\s*\(|XMLHttpRequest|WebSocket|sendBeacon|import\s*\(")
        self.assertIn('src="app.js"', html)
        self.assertIn('href="styles.css"', html)
        self.assertIn("<svg", html)
        self.assertIn('id="demo-button"', html)
        self.assertIn("Run 30s Judge Demo", html)
        self.assertIn("concept visualization", (html + js).lower())
        self.assertIn("does not measure a printed part", html + js)
        self.assertIn("rigid beam", html.lower())
        self.assertIn("16.8", html + js)
        self.assertIn("94", html + js)
        self.assertIn("INNER_SPAN = 54.0", js)
        self.assertIn("OUTER_SPAN = 100.0", js)
        self.assertIn("PIN_DIAMETER = 6.0", js)
        self.assertNotIn("spring travel", (html + js).lower())
        self.assertNotIn("proven", (html + js).lower())
        self.assertNotIn("live proof", (html + js).lower())
        for required in ("18", "38", "72", "30000", "5 mm", "10 mm", "15 mm", "20 mm"):
            self.assertIn(required, js + html)

    def test_ascii_docs_placeholders_no_private_paths_and_no_overclaims(self):
        for relative in ("README.md", "MAKERWORLD_UPLOAD_PACK.md"):
            raw = (ROOT / relative).read_bytes()
            self.assertEqual(raw.decode("ascii").encode("ascii"), raw, relative + " must be ASCII-only")
            text = raw.decode("ascii")
            self.assertNotIn("/Users/", text)
            self.assertNotRegex(text.lower(), r"as an ai|ai-generated essay|lorem ipsum|proven")
            self.assertNotIn("12 mm to 90 mm", text)
        upload = (ROOT / "MAKERWORLD_UPLOAD_PACK.md").read_text(encoding="ascii")
        for index in (1, 2, 3):
            self.assertIn("[INSERT REAL PRINTED PHOTO %d]" % index, upload)
        self.assertIn("draft upload pack", upload)
        self.assertIn("not a measured accuracy claim", upload)
        self.assertNotRegex(upload, r"!\[[^]]*\]\((?!assets/|photos/)[^)]+\)")


def main():
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(CenterScribeVerification)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if result.wasSuccessful():
        print("100%% PASS: %d verification tests passed" % result.testsRun)
        for filename in STL_FILES:
            model = MODELS[filename]
            print(
                "%s: %d triangles, %d bytes, volume %.3f mm3"
                % (
                    filename,
                    model["parsed"]["triangle_count"],
                    model["parsed"]["byte_length"],
                    model["analysis"]["signed_volume"],
                )
            )
        print("%s: %d bytes" % (PLATE_FILE, (CAD / PLATE_FILE).stat().st_size))
        return 0
    print("FAIL: verification suite did not pass")
    return 1


if __name__ == "__main__":
    sys.exit(main())
