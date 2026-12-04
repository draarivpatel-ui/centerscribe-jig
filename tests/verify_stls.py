#!/usr/bin/env python3
"""Pure-Python verification suite for CenterScribe Pro.

Run with: python3 tests/verify_stls.py
The suite parses the binary STL files directly; it does not trust the generator
or use any third-party geometry library.
"""

import json
import math
import re
import struct
import sys
import unittest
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
EDGE_STEP_BANDS = [
    (5.0, -46.0, -43.0),
    (10.0, -41.0, -38.0),
    (15.0, -36.0, -33.0),
    (20.0, -31.0, -28.0),
]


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
        # Exact binary-file vertex identity.  The generator welds vertices
        # before writing, so identical float32 triples must share an index.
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


def load_all():
    result = {}
    for filename in STL_FILES:
        parsed = parse_binary_stl(CAD / filename)
        result[filename] = {"parsed": parsed, "analysis": analyze_stl(parsed)}
    return result


MODELS = load_all()
DIMENSIONS = json.loads((CAD / "dimensions.json").read_text(encoding="ascii"))


def circle_vertices(points, cx, cy, radius, tolerance=5.0e-6):
    return [
        point
        for point in points
        if abs(math.hypot(point[0] - cx, point[1] - cy) - radius) <= tolerance
    ]


def triangle_area(vertices):
    return 0.5 * length(cross(sub(vertices[1], vertices[0]), sub(vertices[2], vertices[0])))


def vertical_step_plane_groups(triangles, y0, y1, z0, z1, tolerance=4.0e-6):
    groups = defaultdict(lambda: {"area": 0.0, "count": 0, "xs": []})
    for triangle in triangles:
        vertices = triangle["vertices"]
        xs = [point[0] for point in vertices]
        if max(xs) - min(xs) > tolerance:
            continue
        if not all(y0 - tolerance <= point[1] <= y1 + tolerance for point in vertices):
            continue
        if not all(z0 - tolerance <= point[2] <= z1 + tolerance for point in vertices):
            continue
        x_mean = sum(xs) / 3.0
        key = round(x_mean, 5)
        groups[key]["area"] += triangle_area(vertices)
        groups[key]["count"] += 1
        groups[key]["xs"].extend(xs)
    return groups


class CenterScribeVerification(unittest.TestCase):
    def test_required_files_exist_and_are_nonempty(self):
        required = [
            "cad/generate_centerscribe.py",
            "cad/dimensions.json",
            "tests/verify_stls.py",
            "index.html",
            "styles.css",
            "app.js",
            "README.md",
            "MAKERWORLD_UPLOAD_PACK.md",
        ] + ["cad/" + name for name in STL_FILES]
        for relative in required:
            path = ROOT / relative
            self.assertTrue(path.is_file(), relative + " is missing")
            self.assertGreater(path.stat().st_size, 0, relative + " is empty")

    def test_generator_is_pure_python_stdlib(self):
        source = (CAD / "generate_centerscribe.py").read_text(encoding="ascii")
        imports = re.findall(r"^(?:from|import)\s+([a-zA-Z0-9_]+)", source, flags=re.MULTILINE)
        allowed = {"argparse", "json", "math", "struct", "collections", "pathlib"}
        self.assertTrue(imports, "generator has no imports")
        self.assertTrue(set(imports).issubset(allowed), "unexpected imports: " + repr(sorted(set(imports) - allowed)))
        self.assertNotRegex(source, r"^(?:import|from)\s+(?:subprocess|ctypes|socket|urllib|requests|numpy|trimesh|cadquery|openscad)\b")

    def test_exact_binary_stl_byte_lengths(self):
        for filename, model in MODELS.items():
            parsed = model["parsed"]
            self.assertEqual(parsed["byte_length"], 84 + parsed["triangle_count"] * 50, filename)
            self.assertEqual(parsed["byte_length"], (CAD / filename).stat().st_size, filename)
            self.assertEqual(parsed["byte_length"], DIMENSIONS["files"][filename]["byte_length"], filename)
            self.assertEqual(parsed["triangle_count"], DIMENSIONS["files"][filename]["triangle_count"], filename)

    def test_zero_degenerate_triangles(self):
        for filename, model in MODELS.items():
            analysis = model["analysis"]
            self.assertEqual(analysis["degenerate"], [], filename)
            self.assertGreater(analysis["min_area"], 1.0e-8, filename)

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

    def test_body_print_orientation_capacity_and_bbox(self):
        analysis = MODELS["centerscribe_body.stl"]["analysis"]
        bbox = analysis["bbox"]
        self.assertAlmostEqual(bbox["min"][2], 0.0, places=6)
        self.assertAlmostEqual(bbox["max"][2], 8.0, places=6)
        self.assertAlmostEqual(bbox["max"][0] - bbox["min"][0], 104.0, places=5)
        self.assertAlmostEqual(bbox["max"][1] - bbox["min"][1], 92.0, places=5)
        self.assertEqual(DIMENSIONS["body_design"]["board_width_capacity_mm"], [12.0, 90.0])
        self.assertEqual(DIMENSIONS["print_settings"]["supports"], "none")

    def test_center_bore_is_exact_7_4_mm_faceted_circle(self):
        points = MODELS["centerscribe_body.stl"]["analysis"]["points"]
        bore = circle_vertices(points, 0.0, 0.0, 3.7)
        self.assertGreaterEqual(len(bore), 64)
        min_x = min(point[0] for point in bore)
        max_x = max(point[0] for point in bore)
        min_y = min(point[1] for point in bore)
        max_y = max(point[1] for point in bore)
        self.assertAlmostEqual(max_x - min_x, 7.4, delta=1.0e-6)
        self.assertAlmostEqual(max_y - min_y, 7.4, delta=1.0e-6)
        self.assertAlmostEqual((min_x + max_x) * 0.5, 0.0, delta=1.0e-6)
        self.assertAlmostEqual((min_y + max_y) * 0.5, 0.0, delta=1.0e-6)
        self.assertEqual(DIMENSIONS["body_design"]["center_bore"]["radial_clearance_mm"], 0.2)

    def test_guide_bores_are_exactly_symmetric_about_centerline(self):
        points = MODELS["centerscribe_body.stl"]["analysis"]["points"]
        left = circle_vertices(points, -45.0, 38.0, 3.25)
        right = circle_vertices(points, 45.0, 38.0, 3.25)
        self.assertGreaterEqual(len(left), 64)
        self.assertGreaterEqual(len(right), 64)

        def center_x(vertices):
            return (min(point[0] for point in vertices) + max(point[0] for point in vertices)) * 0.5

        def center_y(vertices):
            return (min(point[1] for point in vertices) + max(point[1] for point in vertices)) * 0.5

        left_x = center_x(left)
        right_x = center_x(right)
        self.assertLess(abs(left_x + right_x), 1.0e-6)
        self.assertAlmostEqual(left_x, -45.0, delta=1.0e-6)
        self.assertAlmostEqual(right_x, 45.0, delta=1.0e-6)
        self.assertAlmostEqual(center_y(left), 38.0, delta=1.0e-6)
        self.assertAlmostEqual(center_y(right), 38.0, delta=1.0e-6)
        self.assertAlmostEqual(max(point[0] for point in right) - min(point[0] for point in right), 6.5, delta=1.0e-6)

    def test_edge_offset_steps_are_exact_5_10_15_20_mm(self):
        triangles = MODELS["centerscribe_body.stl"]["parsed"]["triangles"]
        for offset, y0, y1 in EDGE_STEP_BANDS:
            for sign in (-1.0, 1.0):
                expected_x = sign * offset
                groups = vertical_step_plane_groups(triangles, y0, y1, 2.0, 8.0)
                self.assertTrue(groups, "no vertical step faces in y band %g..%g" % (y0, y1))
                measured_x = min(groups.keys(), key=lambda value: abs(value - expected_x))
                self.assertAlmostEqual(measured_x, expected_x, delta=1.0e-6)
                group = groups[measured_x]
                self.assertGreaterEqual(group["count"], 2, "missing step face at x=%+g" % expected_x)
                self.assertAlmostEqual(group["area"], 18.0, delta=2.0e-5, msg="step face area at x=%+g" % expected_x)
                max_deviation = max(abs(x - expected_x) for x in group["xs"])
                self.assertLessEqual(max_deviation, 1.0e-6, "step plane x deviation at x=%+g" % expected_x)
        self.assertEqual(DIMENSIONS["body_design"]["edge_offset_steps"]["offsets_mm"], [5.0, 10.0, 15.0, 20.0])

    def test_guide_pin_pair_geometry_and_print_clearance(self):
        analysis = MODELS["centerscribe_guide_pins.stl"]["analysis"]
        bbox = analysis["bbox"]
        self.assertAlmostEqual(bbox["min"][2], 0.0, places=6)
        self.assertAlmostEqual(bbox["max"][2], 13.2, delta=1.0e-5)
        self.assertAlmostEqual(bbox["max"][0] - bbox["min"][0], 25.6, delta=1.0e-5)

        points = analysis["points"]
        pin_data = []
        for center_x in (-8.0, 8.0):
            half = [point for point in points if (point[0] < 0.0) == (center_x < 0.0)]
            radii = [math.hypot(point[0] - center_x, point[1]) for point in half]
            pin_data.append(radii)
            self.assertTrue(any(abs(radius - 3.0) <= 5.0e-6 for radius in radii), "missing 6.0 mm shaft")
            self.assertTrue(any(abs(radius - 3.25) <= 5.0e-6 for radius in radii), "missing 6.5 mm rib crest")
            self.assertAlmostEqual(max(radii), 4.8, delta=5.0e-6)
        self.assertAlmostEqual((6.5 - 6.0) * 0.5, 0.25, delta=1.0e-9)
        self.assertEqual(DIMENSIONS["guide_pin_design"]["clearance_interpretation"], "6.5 mm bore minus 6.0 mm shaft = 0.25 mm radial print clearance")

    def test_split_collet_dual_pencil_geometry(self):
        analysis = MODELS["centerscribe_pencil_collet.stl"]["analysis"]
        points = analysis["points"]
        bbox = analysis["bbox"]
        self.assertAlmostEqual(bbox["max"][2], 17.0, delta=1.0e-5)
        self.assertAlmostEqual(max(math.hypot(point[0], point[1]) for point in points), 5.0, delta=8.0e-3)

        bottom = [point for point in points if abs(point[2]) <= 5.0e-6]
        bottom_radii = sorted(math.hypot(point[0], point[1]) for point in bottom)
        self.assertAlmostEqual(min(bottom_radii), 1.1, delta=5.0e-6, msg="2.2 mm lead channel radius missing")
        self.assertTrue(any(abs(radius - 3.6) <= 5.0e-6 for radius in bottom_radii), "7.2 mm shank radius missing")

        top = [point for point in points if abs(point[2] - 17.0) <= 5.0e-6]
        inner_hex = [math.hypot(point[0], point[1]) for point in top if math.hypot(point[0], point[1]) < 4.5]
        self.assertTrue(inner_hex, "inner hex socket vertices missing")
        self.assertAlmostEqual(min(inner_hex) * 2.0, 7.2, delta=5.0e-6, msg="hex across-flats dimension")
        self.assertAlmostEqual(max(inner_hex), 7.2 / math.sqrt(3.0), delta=5.0e-6, msg="hex corner radius")

        angles = sorted(math.degrees(math.atan2(point[1], point[0])) % 360.0 for point in points if abs(point[2] - 17.0) <= 5.0e-6)
        near_zero = [angle for angle in angles if angle < 4.4 or angle > 355.6]
        self.assertEqual(near_zero, [], "split collet should have an open angular gap around zero degrees")

    def test_dimensions_json_mesh_statistics_and_print_settings(self):
        self.assertEqual(DIMENSIONS["units"], "mm")
        self.assertEqual(DIMENSIONS["mesh_construction"]["stl_format"], "binary little-endian float32")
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
        self.assertEqual(DIMENSIONS["print_settings"]["orientation"]["centerscribe_body"], "large flat face on build plate, stepped slots vertical")
        self.assertGreaterEqual(DIMENSIONS["print_settings"]["body_perimeters"], 3)

    def test_offline_html_css_js_contract(self):
        html = (ROOT / "index.html").read_text(encoding="ascii")
        css = (ROOT / "styles.css").read_text(encoding="ascii")
        js = (ROOT / "app.js").read_text(encoding="ascii")
        for name, source in (("index.html", html), ("styles.css", css), ("app.js", js)):
            self.assertNotRegex(source, r"https?://", name + " must not reference a network URL")
        self.assertNotRegex(js, r"fetch\s*\(|XMLHttpRequest|WebSocket|sendBeacon|import\s*\(")
        self.assertIn('src="app.js"', html)
        self.assertIn('href="styles.css"', html)
        self.assertIn("<svg", html)
        self.assertIn('id="demo-button"', html)
        self.assertIn("Run 30s Judge Demo", html)
        for required in ("18", "38", "72", "30000", "5 mm", "10 mm", "15 mm", "20 mm"):
            self.assertIn(required, js + html)

    def test_ascii_docs_placeholders_and_no_private_paths(self):
        for relative in ("README.md", "MAKERWORLD_UPLOAD_PACK.md"):
            raw = (ROOT / relative).read_bytes()
            self.assertEqual(raw.decode("ascii").encode("ascii"), raw, relative + " must be ASCII-only")
            text = raw.decode("ascii")
            self.assertNotIn("/Users/", text)
            self.assertNotRegex(text.lower(), r"as an ai|ai-generated essay|lorem ipsum")
        upload = (ROOT / "MAKERWORLD_UPLOAD_PACK.md").read_text(encoding="ascii")
        for index in (1, 2, 3):
            self.assertIn("[INSERT REAL PRINTED PHOTO %d]" % index, upload)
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
        return 0
    print("FAIL: verification suite did not pass")
    return 1


if __name__ == "__main__":
    sys.exit(main())
