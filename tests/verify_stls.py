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


def load_all():
    result = {}
    for filename in STL_FILES:
        parsed = parse_binary_stl(CAD / filename)
        result[filename] = {"parsed": parsed, "analysis": analyze_stl(parsed)}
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

    def test_generator_is_pure_python_stdlib(self):
        source = (CAD / "generate_centerscribe.py").read_text(encoding="ascii")
        imports = re.findall(r"^(?:from|import)\s+([a-zA-Z0-9_]+)", source, flags=re.MULTILINE)
        allowed = {"argparse", "json", "math", "struct", "zipfile", "collections", "pathlib"}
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

    def test_center_bore_is_exact_11_8_mm_faceted_circle(self):
        points = MODELS["centerscribe_body.stl"]["analysis"]["points"]
        bore = circle_vertices(points, 0.0, 0.0, 5.9)
        self.assertGreaterEqual(len(bore), 48)
        min_x = min(point[0] for point in bore)
        max_x = max(point[0] for point in bore)
        min_y = min(point[1] for point in bore)
        max_y = max(point[1] for point in bore)
        self.assertAlmostEqual(max_x - min_x, 11.8, delta=2.0e-5)
        self.assertAlmostEqual(max_y - min_y, 11.8, delta=2.0e-5)
        self.assertAlmostEqual((min_x + max_x) * 0.5, 0.0, delta=2.0e-5)
        self.assertAlmostEqual((min_y + max_y) * 0.5, 0.0, delta=2.0e-5)
        self.assertEqual(DIMENSIONS["body_design"]["center_bore"]["radial_clearance_mm"], 0.2)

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

    def test_collet_bbox_straight_hex_socket_and_vertical_walls(self):
        analysis = MODELS["centerscribe_pencil_collet.stl"]["analysis"]
        bbox = analysis["bbox"]
        self.assertAlmostEqual(bbox["min"][2], 0.0, places=5)
        self.assertAlmostEqual(bbox["max"][2], 14.0, places=5)
        points = analysis["points"]

        xy_by_z = []
        for z in (0.0, 8.0, 14.0):
            inner = [point for point in points if abs(point[2] - z) <= 3.0e-5 and math.hypot(point[0], point[1]) < 5.0]
            self.assertGreaterEqual(len(inner), 80, "missing hex socket vertices at z=%g" % z)
            radii = [math.hypot(point[0], point[1]) for point in inner]
            self.assertAlmostEqual(min(radii), 3.7, delta=4.0e-5)
            self.assertAlmostEqual(max(radii), 7.4 / math.sqrt(3.0), delta=4.0e-5)
            xy_by_z.append({(round(point[0], 4), round(point[1], 4)) for point in inner})
        self.assertEqual(xy_by_z[0], xy_by_z[1], "hex socket changes shape at the shoulder")
        self.assertEqual(xy_by_z[0], xy_by_z[2], "hex socket is not straight through the collet")

        shank_outer = [math.hypot(point[0], point[1]) for point in points if -1.0e-5 <= point[2] <= 8.0 + 1.0e-5]
        self.assertTrue(any(abs(radius - 5.7) <= 4.0e-5 for radius in shank_outer), "missing 11.4 mm shank")

    def test_collet_positive_shoulder_wall_thickness_split_width_and_clearance(self):
        triangles = MODELS["centerscribe_pencil_collet.stl"]["parsed"]["triangles"]

        def shoulder_radius(point):
            radius = math.hypot(point[0], point[1])
            return 5.65 <= radius <= 7.05

        area, count = horizontal_shoulder_area(triangles, 8.0, shoulder_radius)
        self.assertGreater(count, 40)
        self.assertGreater(area, 45.0)

        points = MODELS["centerscribe_pencil_collet.stl"]["analysis"]["points"]
        top_inner = [point for point in points if abs(point[2] - 14.0) <= 3.0e-5 and math.hypot(point[0], point[1]) < 5.0]
        angles = [math.degrees(math.atan2(point[1], point[0])) % 360.0 for point in top_inner]
        near_zero = [angle for angle in angles if angle < 6.35 or angle > 353.65]
        self.assertEqual(near_zero, [], "split collet should have an open angular gap around zero degrees")

        collet = DIMENSIONS["pencil_collet_design"]
        self.assertEqual(collet["body_bore_radial_clearance_mm"], 0.2)
        self.assertGreaterEqual(collet["minimum_shank_wall_at_hex_corner_mm"], 1.2)
        self.assertAlmostEqual(collet["minimum_shank_wall_at_hex_corner_mm"], 1.428, delta=0.001)
        self.assertGreaterEqual(collet["minimum_split_chord_width_at_socket_flat_mm"], 0.8)
        self.assertEqual(collet["internal_overhangs"], "none; the hex socket wall is vertical through the full height")
        independent_width = 2.0 * 3.7 * math.sin(math.radians(collet["split_angle_degrees"]) * 0.5)
        self.assertAlmostEqual(collet["minimum_split_chord_width_at_socket_flat_mm"], independent_width, places=5)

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
            tz = transform[11]
            placed_zs = [point[2] + tz for point in vertices]
            self.assertGreaterEqual(min(placed_zs), -1.0e-6, name + " dips below the print plate")
            self.assertAlmostEqual(min(placed_zs), 0.0, places=5, msg=name + " does not touch the print plate")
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
            self.assertNotRegex(source, r"https?://", name + " must not reference a network URL")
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
