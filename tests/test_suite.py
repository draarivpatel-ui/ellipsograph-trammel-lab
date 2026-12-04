#!/usr/bin/env python3
"""Deterministic verification suite for EllipsographLab.

Uses only the Python standard library. The STL checks parse the binary files on
disk rather than trusting generator-side metadata.
"""

import ast
import hashlib
import importlib.util
import json
import math
import re
import struct
import tempfile
import unittest
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
CAD_DIR = PROJECT_ROOT / 'cad'
GENERATOR_PATH = CAD_DIR / 'generate_ellipsograph.py'

spec = importlib.util.spec_from_file_location('ellipsograph_generator', GENERATOR_PATH)
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)

EXPECTED_STLS = (
    'ellipsograph_base_cross_track.stl',
    'ellipsograph_shuttle_x.stl',
    'ellipsograph_shuttle_y.stl',
    'ellipsograph_drawing_arm.stl',
)


def parse_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise AssertionError(path.name + ' is too short for binary STL')
    count = struct.unpack('<I', data[80:84])[0]
    if len(data) != 84 + count * 50:
        raise AssertionError(path.name + ' byte length does not match its triangle count')
    triangles = []
    for index in range(count):
        record = struct.unpack('<12fH', data[84 + index * 50:84 + (index + 1) * 50])
        vertices = [tuple(record[3 + corner * 3:6 + corner * 3]) for corner in range(3)]
        triangles.append(tuple(vertices))
    return data, triangles


def qpoint(point, digits=5):
    return tuple(round(value, digits) for value in point)


def mesh_volume(triangles):
    volume = 0.0
    for a, b, c in triangles:
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return volume


def mesh_bounds(triangles):
    xs = []
    ys = []
    zs = []
    for triangle in triangles:
        for vertex in triangle:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))


def manifold_report(triangles):
    undirected = {}
    directed = {}
    for triangle in triangles:
        for index in range(3):
            a = qpoint(triangle[index])
            b = qpoint(triangle[(index + 1) % 3])
            key = (a, b) if a <= b else (b, a)
            undirected[key] = undirected.get(key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    boundary = [edge for edge, count in undirected.items() if count != 2]
    misoriented = [edge for edge in directed if directed.get((edge[1], edge[0]), 0) != 1]
    return boundary, misoriented


def sub3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def printability_report(triangles):
    """Weld vertices and independently measure shell, edge, bed, and overhang quality."""
    vertex_ids = {}
    faces = []
    degenerate_count = 0
    for triangle in triangles:
        ids = []
        cross = cross3(sub3(triangle[1], triangle[0]), sub3(triangle[2], triangle[0]))
        if norm3(cross) <= 1e-12:
            degenerate_count += 1
        for point in triangle:
            key = qpoint(point, digits=6)
            if key not in vertex_ids:
                vertex_ids[key] = len(vertex_ids)
            ids.append(vertex_ids[key])
        faces.append(tuple(ids))

    edge_faces = {}
    directed = {}
    for face_index, ids in enumerate(faces):
        for edge_index in range(3):
            a = ids[edge_index]
            b = ids[(edge_index + 1) % 3]
            key = (a, b) if a <= b else (b, a)
            edge_faces.setdefault(key, []).append(face_index)
            directed[(a, b)] = directed.get((a, b), 0) + 1

    adjacency = [set() for _ in faces]
    boundary_edges = 0
    nonmanifold_edges = 0
    for face_list in edge_faces.values():
        if len(face_list) == 1:
            boundary_edges += 1
        elif len(face_list) == 2:
            first, second = face_list
            adjacency[first].add(second)
            adjacency[second].add(first)
        else:
            nonmanifold_edges += 1
    misoriented_edges = sum(
        1 for edge, count in directed.items()
        if count != 1 or directed.get((edge[1], edge[0]), 0) != 1
    )

    seen = set()
    shell_count = 0
    for face_index in range(len(faces)):
        if face_index in seen:
            continue
        shell_count += 1
        stack = [face_index]
        seen.add(face_index)
        while stack:
            current = stack.pop()
            for neighbor in adjacency[current]:
                if neighbor not in seen:
                    seen.add(neighbor)
                    stack.append(neighbor)

    zmin = min(vertex[2] for triangle in triangles for vertex in triangle)
    bed_contact_area = 0.0
    over45_area = 0.0
    max_downward_angle = 0.0
    for triangle in triangles:
        a, b, c = triangle
        cross = cross3(sub3(b, a), sub3(c, a))
        length = norm3(cross)
        if length <= 1e-12:
            continue
        area = length / 2.0
        normal = (cross[0] / length, cross[1] / length, cross[2] / length)
        if normal[2] >= 0.0:
            continue
        if all(abs(vertex[2] - zmin) <= 1e-5 for vertex in triangle):
            bed_contact_area += area
            continue
        angle = math.degrees(math.atan2(-normal[2], math.hypot(normal[0], normal[1])))
        max_downward_angle = max(max_downward_angle, angle)
        if angle > 45.0 + 1e-7:
            over45_area += area

    return {
        'shell_count': shell_count,
        'boundary_edges': boundary_edges,
        'nonmanifold_edges': nonmanifold_edges,
        'misoriented_edges': misoriented_edges,
        'degenerate_triangles': degenerate_count,
        'zmin_mm': zmin,
        'bed_contact_area_mm2': bed_contact_area,
        'over45_area_mm2': over45_area,
        'max_downward_angle_deg': max_downward_angle,
    }


class ExactKinematicsTests(unittest.TestCase):
    def test_exact_ellipse_locus_error_below_1e_minus_12_mm_over_360_poses(self):
        max_position_error = 0.0
        max_equation_error = 0.0
        for theta_deg in range(360):
            position_error, equation_error, _, _ = gen.ellipse_locus_errors(theta_deg)
            max_position_error = max(max_position_error, position_error)
            max_equation_error = max(max_equation_error, equation_error)
        self.assertLess(max_position_error, 1e-12)
        self.assertLess(max_equation_error, 1e-12)

    def test_pen_coordinates_match_independent_ellipse_parameterization(self):
        for theta_deg in range(360):
            pose = gen.trammel_pose(theta_deg)
            theta = math.radians(theta_deg)
            ideal_x = gen.SEMI_MAJOR_MM * math.cos(theta)
            ideal_y = -gen.SEMI_MINOR_MM * math.sin(theta)
            self.assertAlmostEqual(pose['pen'][0], ideal_x, delta=1e-12)
            self.assertAlmostEqual(pose['pen'][1], ideal_y, delta=1e-12)

    def test_indexed_hole_map_and_compact_axis_identity(self):
        self.assertEqual(gen.ARM_HOLE_COUNT, len(gen.ARM_HOLE_POSITIONS_MM))
        self.assertEqual(10, gen.ARM_HOLE_COUNT)
        self.assertEqual(0.0, gen.PEN_HOLE_U_MM)
        self.assertEqual(72.0, gen.X_PIVOT_HOLE_U_MM)
        self.assertEqual(108.0, gen.Y_PIVOT_HOLE_U_MM)
        self.assertAlmostEqual(
            gen.SEMI_MAJOR_MM - gen.SEMI_MINOR_MM,
            gen.PIVOT_SPACING_MM,
            delta=1e-12,
        )
        self.assertEqual(36.0, gen.PIVOT_SPACING_MM)

    def test_pivot_hole_alignment_and_bar_length_are_exact(self):
        max_alignment = 0.0
        max_bar_error = 0.0
        for theta_deg in range(360):
            pose = gen.trammel_pose(theta_deg)
            max_alignment = max(
                max_alignment,
                gen.distance_2d(pose['hole_world'](gen.X_PIVOT_HOLE_U_MM), pose['x_pivot']),
                gen.distance_2d(pose['hole_world'](gen.Y_PIVOT_HOLE_U_MM), pose['y_pivot']),
            )
            bar_length = gen.distance_2d(pose['x_pivot'], pose['y_pivot'])
            max_bar_error = max(max_bar_error, abs(bar_length - gen.PIVOT_SPACING_MM))
        self.assertLess(max_alignment, 1e-12)
        self.assertLess(max_bar_error, 1e-12)

    def test_eccentricity_and_foci_are_exactly_consistent(self):
        a = gen.SEMI_MAJOR_MM
        b = gen.SEMI_MINOR_MM
        eccentricity = math.sqrt(1.0 - (b / a) ** 2)
        focal_c = math.sqrt(a * a - b * b)
        self.assertAlmostEqual(eccentricity, math.sqrt(5.0) / 3.0, delta=1e-15)
        self.assertAlmostEqual(focal_c, math.sqrt(6480.0), delta=1e-12)
        self.assertAlmostEqual(focal_c / a, eccentricity, delta=1e-15)


class CollisionAndClearanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.audit = gen.audit_360_poses()

    def test_360_pose_collision_audit_reports_zero_collisions(self):
        self.assertEqual(360, self.audit['pose_count'])
        self.assertEqual(0, self.audit['collision_count'])
        self.assertEqual([], self.audit['collisions'])

    def test_dovetail_and_pin_functional_clearances_are_at_least_quarter_mm(self):
        clearances = self.audit['min_clearances_mm']
        self.assertGreaterEqual(clearances['dovetail_wall_normal'], 0.25)
        self.assertGreaterEqual(clearances['dovetail_floor_vertical'], 0.25)
        self.assertGreaterEqual(clearances['pin_to_bore_radial'], 0.25)

    def test_unintended_contact_margins_remain_positive(self):
        clearances = self.audit['min_clearances_mm']
        positive_keys = (
            'shuttle_body_conservative_horizontal',
            'pin_edge_to_edge',
            'pin_collar_edge_to_edge',
            'arm_to_base_vertical',
            'arm_to_shuttle_body_vertical',
            'arm_to_pin_collar_vertical',
            'nominal_pen_barrel_to_base_horizontal',
            'track_end_margin',
        )
        for key in positive_keys:
            with self.subTest(key=key):
                self.assertGreater(clearances[key], 0.0)

    def test_audit_max_locus_error_is_below_required_tolerance(self):
        self.assertLess(self.audit['max_errors']['ellipse_locus_position_mm'], 1e-12)
        self.assertLess(self.audit['max_errors']['ellipse_equation_residual'], 1e-12)
        self.assertLess(self.audit['max_errors']['pivot_hole_alignment_mm'], 1e-12)


class BinaryStlTests(unittest.TestCase):
    def test_expected_stl_files_exist_and_have_exact_binary_lengths(self):
        for filename in EXPECTED_STLS:
            with self.subTest(filename=filename):
                path = CAD_DIR / filename
                self.assertTrue(path.is_file())
                data, triangles = parse_binary_stl(path)
                self.assertEqual(len(data), 84 + len(triangles) * 50)
                self.assertGreater(len(triangles), 0)

    def test_stls_are_watertight_consistently_oriented_and_positive_volume(self):
        for filename in EXPECTED_STLS:
            with self.subTest(filename=filename):
                _, triangles = parse_binary_stl(CAD_DIR / filename)
                boundary, misoriented = manifold_report(triangles)
                self.assertEqual([], boundary)
                self.assertEqual([], misoriented)
                self.assertGreater(mesh_volume(triangles), 0.0)

    def test_stl_vertices_are_finite_and_xy_spans_fit_180mm_bed(self):
        for filename in EXPECTED_STLS:
            with self.subTest(filename=filename):
                _, triangles = parse_binary_stl(CAD_DIR / filename)
                for triangle in triangles:
                    for vertex in triangle:
                        self.assertTrue(all(math.isfinite(value) for value in vertex))
                xbounds, ybounds, _ = mesh_bounds(triangles)
                self.assertLessEqual(xbounds[1] - xbounds[0], 180.0)
                self.assertLessEqual(ybounds[1] - ybounds[0], 180.0)

    def test_direct_binary_stl_regression_single_shell_flat_bed_and_zero_overhang(self):
        for filename in EXPECTED_STLS:
            with self.subTest(filename=filename):
                _, triangles = parse_binary_stl(CAD_DIR / filename)
                report = printability_report(triangles)
                self.assertEqual(1, report['shell_count'])
                self.assertEqual(0, report['boundary_edges'])
                self.assertEqual(0, report['nonmanifold_edges'])
                self.assertEqual(0, report['misoriented_edges'])
                self.assertEqual(0, report['degenerate_triangles'])
                self.assertAlmostEqual(0.0, report['zmin_mm'], places=6)
                self.assertGreater(report['bed_contact_area_mm2'], 1.0)
                self.assertEqual(0.0, report['over45_area_mm2'])
                self.assertLessEqual(report['max_downward_angle_deg'], 45.0 + 1e-7)

    def test_dimensions_json_matches_binary_stl_metrics(self):
        manifest = json.loads((CAD_DIR / 'dimensions.json').read_text())
        by_name = {part['file']: part for part in manifest['parts']}
        self.assertEqual(set(EXPECTED_STLS), set(by_name))
        for filename in EXPECTED_STLS:
            with self.subTest(filename=filename):
                path = CAD_DIR / filename
                data, triangles = parse_binary_stl(path)
                entry = by_name[filename]
                self.assertEqual(len(data), entry['bytes'])
                self.assertEqual(len(triangles), entry['triangles'])
                self.assertEqual(hashlib.sha256(data).hexdigest(), entry['sha256'])
                self.assertAlmostEqual(mesh_volume(triangles), entry['signed_volume_mm3'], delta=0.01)

    def test_generator_is_deterministic_byte_for_byte(self):
        before = {name: (CAD_DIR / name).read_bytes() for name in EXPECTED_STLS}
        before_manifest = (CAD_DIR / 'dimensions.json').read_bytes()
        with tempfile.TemporaryDirectory() as temporary:
            regenerated = gen.generate(temporary)
            self.assertEqual(0, regenerated['audit_360']['collision_count'])
            for name, expected in before.items():
                with self.subTest(filename=name):
                    self.assertEqual(expected, (Path(temporary) / name).read_bytes())
            self.assertEqual(before_manifest, (Path(temporary) / 'dimensions.json').read_bytes())


class OfflineStudioTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.html = (PROJECT_ROOT / 'index.html').read_text()

    def test_html_is_self_contained_with_canvas_demo_and_svg_export(self):
        html = self.html
        self.assertIn('<canvas id="studio">', html)
        self.assertIn('const duration = 30000;', html)
        self.assertIn('Run 30 s judge demo', html)
        self.assertIn('Cancel demo', html)
        self.assertIn('Replay demo', html)
        self.assertIn('Export SVG', html)
        self.assertIn('new Blob', html)
        self.assertIn('requestAnimationFrame', html)

    def test_html_contains_required_math_and_no_external_resource_elements(self):
        html = self.html
        for needle in (
            '(x/a)² + (y/b)² = 1',
            'e = sqrt(1 − b²/a²)',
            'c = sqrt(a² − b²)',
            'astroid envelope',
            'involute branch',
        ):
            with self.subTest(needle=needle):
                self.assertIn(needle, html)
        forbidden = (
            '<script src',
            '<link rel="stylesheet"',
            '<iframe',
            '<img src="http',
            'cdn.',
            'googleapis',
            'unpkg',
            'jsdelivr',
        )
        for needle in forbidden:
            with self.subTest(needle=needle):
                self.assertNotIn(needle.lower(), html.lower())
        self.assertIn("connect-src 'none'", html)

    def test_title_stands_alone_and_reduced_motion_is_honored(self):
        html = self.html
        self.assertNotIn('class="eyebrow"', html)
        self.assertNotIn('class="tagline"', html)
        self.assertNotIn('Trammel of Archimedes exact ellipse-drawing geometry studio', html)
        self.assertIn('prefers-reduced-motion: reduce', html)

    def test_social_preview_metadata_and_rgb_png_card_are_exact(self):
        html = self.html
        base_url = 'https' + '://aariv.xyz/ellipsograph-trammel-lab/'
        image_url = base_url + 'docs/og-preview.png'
        for tag in (
            '<meta property="og:title" content="EllipsographLab - Trammel of Archimedes Geometry Kit">',
            '<meta property="og:description" content="Offline trammel of Archimedes geometry studio and printable CAD kit with exact elliptic motion, interference-checked parts, and deterministic STL files.">',
            '<meta property="og:url" content="' + base_url + '">',
            '<meta property="og:image" content="' + image_url + '">',
            '<meta name="twitter:card" content="summary_large_image">',
            '<meta name="twitter:image" content="' + image_url + '">',
        ):
            self.assertIn(tag, html)
        png = (PROJECT_ROOT / 'docs' / 'og-preview.png').read_bytes()
        self.assertEqual(b'\x89PNG\r\n\x1a\n', png[:8])
        self.assertEqual(1200, int.from_bytes(png[16:20], 'big'))
        self.assertEqual(630, int.from_bytes(png[20:24], 'big'))
        self.assertEqual(8, png[24])
        self.assertEqual(2, png[25])

    def test_html_has_no_console_blocking_markup_error_obvious_to_static_check(self):
        self.assertLess(self.html.count('<script'), 2)
        self.assertIn("'use strict';", self.html)
        self.assertIn('</html>', self.html)


class DocumentationAndDependencyHonestyTests(unittest.TestCase):
    def project_text_files(self):
        names = [
            'README.md',
            'INSTRUCTABLES_WORKSHEET.md',
            'index.html',
            'cad/generate_ellipsograph.py',
            'cad/ellipsograph_reference.scad',
        ]
        return [(name, (PROJECT_ROOT / name).read_text()) for name in names]

    def test_required_documentation_and_reference_files_exist(self):
        self.assertTrue((PROJECT_ROOT / 'README.md').is_file())
        self.assertTrue((PROJECT_ROOT / 'INSTRUCTABLES_WORKSHEET.md').is_file())
        self.assertTrue((CAD_DIR / 'ellipsograph_reference.scad').is_file())
        scad = (CAD_DIR / 'ellipsograph_reference.scad').read_text()
        for module in ('cross_track_base', 'shuttle_x', 'shuttle_y', 'drawing_arm'):
            self.assertIn('module ' + module, scad)

    def test_no_fabricated_physical_print_or_test_claims(self):
        forbidden_patterns = [
            r'\bi printed\b',
            r'\bi have printed\b',
            r'\bwe printed\b',
            r'\bi built\b',
            r'\bwe built\b',
            r'\bprint time\b',
            r'\bfilament used\b',
            r'\btested on my printer\b',
            r'\bas shown in my printed\b',
            r'\bphotograph of the printed\b',
            r'\bphysical prototype is complete\b',
        ]
        combined = '\n'.join(text.lower() for _, text in self.project_text_files())
        for pattern in forbidden_patterns:
            with self.subTest(pattern=pattern):
                self.assertIsNone(re.search(pattern, combined))

    def test_no_pii_or_hardcoded_local_paths_in_project_text(self):
        combined = '\n'.join(text for _, text in self.project_text_files())
        self.assertIsNone(re.search(r'[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}', combined))
        self.assertIsNone(re.search(r'/Users/[^\s)`]+', combined))
        self.assertIsNone(re.search(r'/home/[^\s)`]+', combined))
        self.assertIsNone(re.search(r'\b[A-Za-z]:\\\\Users\\\\', combined))
        self.assertIsNone(re.search(r'\b\d{3}[-. ]\d{3}[-. ]\d{4}\b', combined))

    def test_python_generator_uses_only_standard_library_imports(self):
        tree = ast.parse(GENERATOR_PATH.read_text())
        allowed = {'argparse', 'hashlib', 'json', 'math', 'struct', 'pathlib'}
        imports = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imports.update(alias.name.split('.')[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imports.add(node.module.split('.')[0])
        self.assertLessEqual(imports, allowed)

    def test_worksheet_states_contest_deadline_and_cad_only_status(self):
        worksheet = (PROJECT_ROOT / 'INSTRUCTABLES_WORKSHEET.md').read_text()
        self.assertIn('January 25, 2027', worksheet)
        self.assertIn('CAD render and software artifact only', worksheet)
        self.assertIn('zero physical build claims', worksheet)


if __name__ == '__main__':
    unittest.main()
