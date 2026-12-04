#!/usr/bin/env python3
"""Generate watertight binary STL parts for EllipsographLab.

Pure Python standard library only. All linear dimensions are millimetres.
The generated STLs are deterministic CAD artifacts; no physical print result is
claimed by this generator or by the project documentation.

The planar triangulation section below is a compact Python adaptation of the
ISC-licensed mapbox earcut algorithm, included so this generator remains
self-contained and dependency-free.
"""

import argparse
import hashlib
import json
import math
import struct
from pathlib import Path

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0
ROOT = Path(__file__).resolve().parent

# Fixed-size compact demonstration machine. The pivot spacing is intentionally
# small: the pen is outside the pivot segment, so the ellipse semi-axis lengths
# are the two pen-to-pivot distances while the shuttle travel amplitude is only
# their difference.
PLATE_WIDTH_MM = 110.0
PLATE_DEPTH_MM = 110.0
PLATE_THICKNESS_MM = 8.0
GROOVE_FLOOR_Z_MM = 3.0
GROOVE_TOP_HALF_WIDTH_MM = 4.0
GROOVE_BOTTOM_HALF_WIDTH_MM = 5.5
DOVETAIL_HORIZONTAL_CLEARANCE_MM = 0.35
DOVETAIL_FLOOR_CLEARANCE_MM = 0.40

SHUTTLE_LENGTH_MM = 20.0
SHUTTLE_BODY_HALF_WIDTH_MM = 6.0
SHUTTLE_BODY_TOP_Z_MM = 14.2
SHUTTLE_NECK_TOP_Z_MM = 8.8

PIN_RADIUS_MM = 2.5
PIN_TIP_RADIUS_MM = 2.1
PIN_COLLAR_RADIUS_MM = 4.0
PIN_SHOULDER_Z_MM = 15.0
PIN_CHAMFER_START_Z_MM = 23.0
PIN_TOP_Z_MM = 24.0
PIN_SEGMENTS = 64

PIN_RADIAL_CLEARANCE_MM = 0.35
IDEAL_BORE_RADIUS_MM = PIN_RADIUS_MM + PIN_RADIAL_CLEARANCE_MM
BORE_SEGMENTS = 48
INSCRIBED_BORE_COMPENSATION = 1.0 / math.cos(math.pi / BORE_SEGMENTS)
BORE_POLYGON_RADIUS_MM = IDEAL_BORE_RADIUS_MM * INSCRIBED_BORE_COMPENSATION

ARM_END_CENTER_SPAN_MM = 124.0
ARM_X_OFFSET_MM = -8.0
ARM_HALF_WIDTH_MM = 8.0
ARM_THICKNESS_MM = 5.0
ARM_HOLE_PITCH_MM = 12.0
ARM_HOLE_COUNT = 10
ARM_HOLE_POSITIONS_MM = [index * ARM_HOLE_PITCH_MM for index in range(ARM_HOLE_COUNT)]
ARM_UNDER_SIDE_ASSEMBLY_Z_MM = 17.5
ARM_CAP_SEGMENTS = 32

PEN_HOLE_U_MM = 0.0
X_PIVOT_HOLE_U_MM = 72.0
Y_PIVOT_HOLE_U_MM = 108.0
PIVOT_SPACING_MM = Y_PIVOT_HOLE_U_MM - X_PIVOT_HOLE_U_MM
SEMI_MINOR_MM = X_PIVOT_HOLE_U_MM - PEN_HOLE_U_MM
SEMI_MAJOR_MM = Y_PIVOT_HOLE_U_MM - PEN_HOLE_U_MM
if abs((SEMI_MAJOR_MM - SEMI_MINOR_MM) - PIVOT_SPACING_MM) > 1e-12:
    raise AssertionError('compact trammel semi-axis difference must equal pivot spacing')

NOMINAL_PEN_RADIUS_MM = 2.25
PEN_RADIAL_CLEARANCE_MM = 0.25
PEN_BORE_IDEAL_RADIUS_MM = NOMINAL_PEN_RADIUS_MM + PEN_RADIAL_CLEARANCE_MM
PEN_BORE_POLYGON_RADIUS_MM = PEN_BORE_IDEAL_RADIUS_MM * INSCRIBED_BORE_COMPENSATION
COLLET_INNER_RADIUS_MM = PEN_BORE_IDEAL_RADIUS_MM
COLLET_OUTER_RADIUS_MM = 5.0
COLLET_Z0_MM = ARM_THICKNESS_MM
COLLET_Z1_MM = 12.75
COLLET_SEGMENTS = 64

BED_LIMIT_X_MM = 180.0
BED_LIMIT_Y_MM = 180.0
AUDIT_POSES = 360


def signed_area(points):
    total = 0.0
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        total += point[0] * following[1] - following[0] * point[1]
    return total * 0.5


def subtract3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def normal_for(a, b, c):
    normal = cross3(subtract3(b, a), subtract3(c, a))
    length = math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
    if length <= 0.0:
        raise ValueError('zero-length triangle normal')
    return (normal[0] / length, normal[1] / length, normal[2] / length)


# The planar triangulator below is a compact adaptation of the ear slicing
# method popularized by the ISC-licensed mapbox earcut library. It is included
# here so the generator remains self-contained and uses only the Python standard
# library. Input loops are clean, non-intersecting, and oriented: outer CCW,
# holes clockwise.
class TriNode(object):
    __slots__ = ('index', 'x', 'y', 'prev', 'next', 'steiner')

    def __init__(self, index, x, y):
        self.index = index
        self.x = x
        self.y = y
        self.prev = None
        self.next = None
        self.steiner = False


def insert_node(index, x, y, last):
    node = TriNode(index, x, y)
    if last is None:
        node.prev = node
        node.next = node
    else:
        node.next = last.next
        node.prev = last
        last.next.prev = node
        last.next = node
    return node


def remove_node(node):
    node.next.prev = node.prev
    node.prev.next = node.next


def linked_ring(points, start, end):
    if end - start < 3:
        return None
    last = None
    for index in range(start, end):
        point = points[index]
        last = insert_node(index, point[0], point[1], last)
    if last is not None and same_node_point(last, last.next):
        remove_node(last)
        last = last.next
    return last


def ear_area(p, q, r):
    return (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y)


def same_node_point(a, b):
    return a.x == b.x and a.y == b.y


def filter_points(start, end=None):
    if start is None:
        return start
    if end is None:
        end = start
    node = start
    again = True
    while again or node != end:
        again = False
        if not node.steiner and (same_node_point(node, node.next) or ear_area(node.prev, node, node.next) == 0.0):
            remove_node(node)
            node = end = node.prev
            if node == node.next:
                return None
            again = True
        else:
            node = node.next
    return end


def point_in_ear_triangle(ax, ay, bx, by, cx, cy, px, py):
    return (
        (cx - px) * (ay - py) - (ax - px) * (cy - py) >= 0.0
        and (ax - px) * (by - py) - (bx - px) * (ay - py) >= 0.0
        and (bx - px) * (cy - py) - (cx - px) * (by - py) >= 0.0
    )


def is_ear(node):
    a = node.prev
    b = node
    c = node.next
    if ear_area(a, b, c) >= 0.0:
        return False
    scan = node.next.next
    while scan != node.prev:
        if (point_in_ear_triangle(a.x, a.y, b.x, b.y, c.x, c.y, scan.x, scan.y)
                and ear_area(scan.prev, scan, scan.next) >= 0.0):
            return False
        scan = scan.next
    return True


def earcut_linked(start, triangles, pass_number=0):
    if start is None:
        return
    ear = start
    stop = ear
    while ear.prev != ear.next:
        previous = ear.prev
        following = ear.next
        if is_ear(ear):
            triangles.append((previous.index, ear.index, following.index))
            remove_node(ear)
            ear = following.next
            stop = following.next
            continue
        ear = following
        if ear == stop:
            if pass_number == 0:
                earcut_linked(filter_points(ear), triangles, 1)
            elif pass_number == 1:
                ear = cure_local_intersections(ear, triangles)
                earcut_linked(ear, triangles, 2)
            elif pass_number == 2:
                split_earcut(ear, triangles)
            break


def segments_intersect(p1, q1, p2, q2):
    if (same_node_point(p1, q1) and same_node_point(p2, q2)) or (same_node_point(p1, q2) and same_node_point(p2, q1)):
        return True
    return ((ear_area(p1, q1, p2) > 0.0) != (ear_area(p1, q1, q2) > 0.0)
            and (ear_area(p2, q2, p1) > 0.0) != (ear_area(p2, q2, q1) > 0.0))


def locally_inside(a, b):
    if ear_area(a.prev, a, a.next) < 0.0:
        return ear_area(a, b, a.next) >= 0.0 and ear_area(a, a.prev, b) >= 0.0
    return ear_area(a, b, a.prev) < 0.0 or ear_area(a, a.next, b) < 0.0


def cure_local_intersections(start, triangles):
    node = start
    first = True
    while first or node != start:
        first = False
        a = node.prev
        b = node.next.next
        if (not same_node_point(a, b) and segments_intersect(a, node, node.next, b)
                and locally_inside(a, b) and locally_inside(b, a)):
            triangles.append((a.index, node.index, b.index))
            remove_node(node)
            remove_node(node.next)
            node = start = b
        node = node.next
    return node


def intersects_polygon(a, b):
    node = a
    first = True
    while first or node != a:
        first = False
        if (node.index != a.index and node.next.index != a.index
                and node.index != b.index and node.next.index != b.index
                and segments_intersect(node, node.next, a, b)):
            return True
        node = node.next
    return False


def middle_inside(a, b):
    node = a
    first = True
    inside = False
    px = (a.x + b.x) * 0.5
    py = (a.y + b.y) * 0.5
    while first or node != a:
        first = False
        if ((node.y > py) != (node.next.y > py)
                and px < (node.next.x - node.x) * (py - node.y) / (node.next.y - node.y) + node.x):
            inside = not inside
        node = node.next
    return inside


def valid_diagonal(a, b):
    return (a.next.index != b.index and a.prev.index != b.index
            and not intersects_polygon(a, b)
            and locally_inside(a, b) and locally_inside(b, a) and middle_inside(a, b))


def split_polygon(a, b):
    a2 = TriNode(a.index, a.x, a.y)
    b2 = TriNode(b.index, b.x, b.y)
    an = a.next
    bp = b.prev
    a.next = b
    b.prev = a
    a2.next = an
    an.prev = a2
    b2.next = a2
    a2.prev = b2
    bp.next = b2
    b2.prev = bp
    return b2


def split_earcut(start, triangles):
    a = start
    first_a = True
    while first_a or a != start:
        first_a = False
        b = a.next.next
        while b != a.prev:
            if a.index != b.index and valid_diagonal(a, b):
                c = split_polygon(a, b)
                a = filter_points(a, a.next)
                c = filter_points(c, c.next)
                earcut_linked(a, triangles)
                earcut_linked(c, triangles)
                return
            b = b.next
        a = a.next


def leftmost_node(start):
    node = start
    leftmost = start
    first = True
    while first or node != start:
        first = False
        if node.x < leftmost.x:
            leftmost = node
        node = node.next
    return leftmost


def find_hole_bridge(hole, outer_node):
    node = outer_node
    first = True
    hx = hole.x
    hy = hole.y
    qx = -float('inf')
    bridge = None
    while first or node != outer_node:
        first = False
        if hy <= node.y and hy >= node.next.y and node.next.y - node.y != 0.0:
            x = node.x + (hy - node.y) * (node.next.x - node.x) / (node.next.y - node.y)
            if x <= hx and x > qx:
                qx = x
                if x == hx:
                    if hy == node.y:
                        return node
                    if hy == node.next.y:
                        return node.next
                bridge = node if node.x < node.next.x else node.next
        node = node.next

    if bridge is None:
        return None
    if hx == qx:
        return bridge.prev

    stop = bridge
    mx = bridge.x
    my = bridge.y
    tangent_min = float('inf')
    node = bridge.next
    while node != stop:
        hx_or_qx = hx if hy < my else qx
        qx_or_hx = qx if hy < my else hx
        if (hx >= node.x and node.x >= mx
                and point_in_ear_triangle(hx_or_qx, hy, mx, my, qx_or_hx, hy, node.x, node.y)):
            tangent = abs(hy - node.y) / (hx - node.x)
            if (tangent < tangent_min or (tangent == tangent_min and node.x > bridge.x)) and locally_inside(node, hole):
                bridge = node
                tangent_min = tangent
        node = node.next
    return bridge


def eliminate_hole(hole, outer_node):
    bridge = find_hole_bridge(hole, outer_node)
    if bridge is not None:
        linked = split_polygon(bridge, hole)
        filter_points(linked, linked.next)


def eliminate_holes(points, hole_indices, outer_node):
    queue = []
    for position, start in enumerate(hole_indices):
        end = hole_indices[position + 1] if position + 1 < len(hole_indices) else len(points)
        hole_ring = linked_ring(points, start, end)
        if hole_ring == hole_ring.next:
            hole_ring.steiner = True
        queue.append(leftmost_node(hole_ring))
    queue.sort(key=lambda node: node.x)
    for hole in queue:
        eliminate_hole(hole, outer_node)
        outer_node = filter_points(outer_node, outer_node.next)
    return outer_node


def triangulate_face_with_holes(outer, holes):
    """Triangulate an oriented planar face with clockwise hole loops."""
    points = list(outer)
    hole_indices = []
    for hole in holes:
        hole_indices.append(len(points))
        points.extend(hole['points'])
    outer_node = linked_ring(points, 0, len(outer))
    if outer_node is None:
        raise ValueError('outer loop cannot be linked for triangulation')
    if hole_indices:
        outer_node = eliminate_holes(points, hole_indices, outer_node)
    raw = []
    earcut_linked(outer_node, raw)
    expected_count = len(points) + 2 * len(hole_indices) - 2
    if len(raw) != expected_count:
        raise ValueError('unexpected planar triangle count %d, expected %d' % (len(raw), expected_count))

    expected_area = signed_area(outer) + sum(signed_area(hole['points']) for hole in holes)
    checked = []
    triangle_area = 0.0
    for a_index, b_index, c_index in raw:
        triangle_points = [points[a_index], points[b_index], points[c_index]]
        area = signed_area(triangle_points)
        if area < 0.0:
            b_index, c_index = c_index, b_index
            area = -area
        if area <= 1.0e-12:
            raise ValueError('ear triangulation emitted a degenerate planar triangle')
        triangle_area += area
        checked.append((a_index, b_index, c_index))
    if abs(triangle_area - expected_area) > max(1.0e-7, abs(expected_area) * 1.0e-9):
        raise ValueError('planar triangulation area mismatch: expected %.12f got %.12f' % (expected_area, triangle_area))
    return points, checked, expected_area


def add_triangle(triangles, a, b, c):
    normal_for(a, b, c)
    triangles.append((a, b, c))


def extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness):
    triangles = []
    half = thickness / 2.0

    def point3(point, z):
        return (point[0], point[1], z)

    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        add_triangle(triangles, point3(a2, half), point3(b2, half), point3(c2, half))
        add_triangle(triangles, point3(a2, -half), point3(c2, -half), point3(b2, -half))

    def add_side_wall(loop):
        count = len(loop)
        for index in range(count):
            following = (index + 1) % count
            b0 = point3(loop[index], -half)
            b1 = point3(loop[following], -half)
            t0 = point3(loop[index], half)
            t1 = point3(loop[following], half)
            add_triangle(triangles, b0, b1, t1)
            add_triangle(triangles, b0, t1, t0)

    add_side_wall(outer)
    for hole in holes:
        add_side_wall(hole['points'])
    return triangles

# ---------------------------------------------------------------------------
# Mesh utilities used by the custom machine parts
# ---------------------------------------------------------------------------


def canonical_point(point):
    values = []
    for value in point:
        rounded = round(float(value), 9)
        if rounded == 0.0:
            rounded = 0.0
        values.append(rounded)
    return tuple(values)


def add_ctriangle(triangles, a, b, c):
    add_triangle(triangles, canonical_point(a), canonical_point(b), canonical_point(c))


def dot3(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def add_ctriangle_oriented(triangles, a, b, c, desired_normal):
    normal = normal_for(a, b, c)
    if dot3(normal, desired_normal) < 0.0:
        b, c = c, b
    add_ctriangle(triangles, a, b, c)


def add_quad_oriented(triangles, vertices, desired_normal):
    if len(vertices) != 4:
        raise ValueError('quad helper requires four vertices')
    q = list(vertices)
    normal = normal_for(q[0], q[1], q[2])
    if dot3(normal, desired_normal) < 0.0:
        q = [q[0], q[3], q[2], q[1]]
    add_ctriangle(triangles, q[0], q[1], q[2])
    add_ctriangle(triangles, q[0], q[2], q[3])


def mesh_volume(triangles):
    volume = 0.0
    for a, b, c in triangles:
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return volume


def orient_positive(triangles, label):
    volume = mesh_volume(triangles)
    if volume < 0.0:
        triangles = [(a, c, b) for a, b, c in triangles]
        volume = -volume
    if volume <= 0.0:
        raise AssertionError(label + ' has zero signed volume')
    return triangles, volume


def assert_manifold(triangles, label):
    undirected = {}
    directed = {}
    for triangle in triangles:
        normal_for(*triangle)
        for index in range(3):
            a = canonical_point(triangle[index])
            b = canonical_point(triangle[(index + 1) % 3])
            key = (a, b) if a <= b else (b, a)
            undirected[key] = undirected.get(key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    bad = [edge for edge, count in undirected.items() if count != 2]
    if bad:
        raise AssertionError('%s has %d non-manifold undirected edges' % (label, len(bad)))
    for edge in directed:
        if directed.get((edge[1], edge[0]), 0) != 1:
            raise AssertionError(label + ' has an inconsistently oriented edge')


def validate_mesh(triangles, label):
    if not triangles:
        raise AssertionError(label + ' is empty')
    for triangle in triangles:
        for vertex in triangle:
            if not all(math.isfinite(value) for value in vertex):
                raise AssertionError(label + ' contains a non-finite vertex')
    assert_manifold(triangles, label)
    triangles, volume = orient_positive(triangles, label)
    assert_manifold(triangles, label)
    return triangles, volume


def translate_triangles(triangles, offset):
    ox, oy, oz = offset
    return [
        (
            canonical_point((a[0] + ox, a[1] + oy, a[2] + oz)),
            canonical_point((b[0] + ox, b[1] + oy, b[2] + oz)),
            canonical_point((c[0] + ox, c[1] + oy, c[2] + oz)),
        )
        for a, b, c in triangles
    ]


def rotate_triangles_z(triangles, angle_radians):
    c = math.cos(angle_radians)
    s = math.sin(angle_radians)

    def rotate(point):
        return canonical_point((c * point[0] - s * point[1], s * point[0] + c * point[1], point[2]))

    return [(rotate(a), rotate(b), rotate(c)) for a, b, c in triangles]


def bounds_of(triangles):
    xs = []
    ys = []
    zs = []
    for triangle in triangles:
        for vertex in triangle:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return {
        'x_mm': [min(xs), max(xs)],
        'y_mm': [min(ys), max(ys)],
        'z_mm': [min(zs), max(zs)],
    }


def write_binary_stl(path, triangles, header_text):
    count = len(triangles)
    header = header_text.encode('ascii')[:80].ljust(80, b' ')
    with path.open('wb') as output:
        output.write(header)
        output.write(struct.pack('<I', count))
        for a, b, c in triangles:
            normal = normal_for(a, b, c)
            output.write(struct.pack('<3f', *normal))
            output.write(struct.pack('<3f', *a))
            output.write(struct.pack('<3f', *b))
            output.write(struct.pack('<3f', *c))
            output.write(struct.pack('<H', 0))
    expected_bytes = 84 + count * 50
    if path.stat().st_size != expected_bytes:
        raise AssertionError('binary STL byte length mismatch for ' + path.name)
    return count


def extrude_face_at_zero(outer, holes, thickness):
    planar_points, surface_triangles, planar_area = triangulate_face_with_holes(outer, holes)
    triangles = extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness)
    triangles = translate_triangles(triangles, (0.0, 0.0, thickness / 2.0))
    return triangles, planar_area, len(surface_triangles), len(planar_points)


def compensated_hole(center, ideal_radius=IDEAL_BORE_RADIUS_MM, segments=BORE_SEGMENTS, start_angle=0.0):
    """Clockwise polygon bore whose flats are tangent to the ideal circle."""
    polygon_radius = ideal_radius / math.cos(math.pi / segments)
    points = []
    for index in range(segments):
        angle = start_angle - TAU * index / segments
        points.append((
            center[0] + polygon_radius * math.cos(angle),
            center[1] + polygon_radius * math.sin(angle),
        ))
    if signed_area(points) >= 0.0:
        raise ValueError('bore loop is not clockwise')
    return {
        'points': points,
        'center': center,
        'ideal_radius_mm': ideal_radius,
        'polygon_radius_mm': polygon_radius,
        'segments': segments,
    }


def circle_loop(center, radius, segments, clockwise=False, start_angle=0.0):
    direction = -1.0 if clockwise else 1.0
    points = []
    for index in range(segments):
        angle = start_angle + direction * TAU * index / segments
        points.append((
            center[0] + radius * math.cos(angle),
            center[1] + radius * math.sin(angle),
        ))
    area = signed_area(points)
    if clockwise and area >= 0.0:
        raise ValueError('clockwise circular loop has the wrong orientation')
    if not clockwise and area <= 0.0:
        raise ValueError('counter-clockwise circular loop has the wrong orientation')
    return points


def add_planar_cap(triangles, outer, holes, z, upward):
    planar_points, surface_triangles, _area = triangulate_face_with_holes(outer, holes)
    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        a = (a2[0], a2[1], z)
        b = (b2[0], b2[1], z)
        c = (c2[0], c2[1], z)
        if upward:
            add_ctriangle(triangles, a, b, c)
        else:
            add_ctriangle(triangles, a, c, b)
    return len(surface_triangles)


def add_side_wall(triangles, loop, z_bottom, z_top):
    """Add vertical walls. CCW loops face outward; CW loops face into voids."""
    count = len(loop)
    for index in range(count):
        following = (index + 1) % count
        b0 = (loop[index][0], loop[index][1], z_bottom)
        b1 = (loop[following][0], loop[following][1], z_bottom)
        t0 = (loop[index][0], loop[index][1], z_top)
        t1 = (loop[following][0], loop[following][1], z_top)
        add_ctriangle(triangles, b0, b1, t1)
        add_ctriangle(triangles, b0, t1, t0)


def add_open_revolution_wall(triangles, profile, segments):
    """Add the outer wall of a bottom-to-top radial profile, without caps.

    Profile vertices are (radius, z). The bottom and top rings remain open so
    they can stitch into other surfaces of a fused single-shell part.
    """
    if segments < 24:
        raise ValueError('too few angular segments')

    def point(radius, z, index):
        angle = TAU * index / segments
        return canonical_point((radius * math.cos(angle), radius * math.sin(angle), z))

    for edge_index in range(len(profile) - 1):
        r0, z0 = profile[edge_index]
        r1, z1 = profile[edge_index + 1]
        if r0 < 0.0 or r1 < 0.0:
            raise ValueError('negative radius in open revolution wall')
        for index in range(segments):
            following = (index + 1) % segments
            p00 = point(r0, z0, index)
            p10 = point(r0, z0, following)
            p01 = point(r1, z1, index)
            p11 = point(r1, z1, following)
            add_ctriangle(triangles, p00, p10, p11)
            add_ctriangle(triangles, p00, p11, p01)


def distance_2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def capsule_outline(length, radius, cap_segments=ARM_CAP_SEGMENTS):
    """CCW stadium boundary whose end-center span is length."""
    if length <= radius * 1.5:
        raise ValueError('capsule is too short for its radius')
    points = []
    for step in range(cap_segments + 1):
        angle = math.pi / 2.0 + math.pi * step / cap_segments
        points.append((radius * math.cos(angle), radius * math.sin(angle)))
    for step in range(cap_segments + 1):
        angle = 3.0 * math.pi / 2.0 + math.pi * step / cap_segments
        points.append((length + radius * math.cos(angle), radius * math.sin(angle)))
    deduplicated = []
    for point in points:
        if not deduplicated or distance_2d(point, deduplicated[-1]) > 1e-12:
            deduplicated.append(point)
    if distance_2d(deduplicated[0], deduplicated[-1]) <= 1e-12:
        deduplicated.pop()
    if signed_area(deduplicated) <= 0.0:
        raise ValueError('capsule outline is not counter-clockwise')
    return deduplicated


# ---------------------------------------------------------------------------
# Base plate: exact seam-matched perpendicular dovetail cross-track mesh
# ---------------------------------------------------------------------------


def add_horizontal_rect(triangles, x0, x1, y0, y1, z, upward):
    desired = (0.0, 0.0, 1.0 if upward else -1.0)
    add_quad_oriented(
        triangles,
        [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)],
        desired,
    )


def build_base_mesh():
    triangles = []
    hx = PLATE_WIDTH_MM / 2.0
    hy = PLATE_DEPTH_MM / 2.0
    z0 = GROOVE_FLOOR_Z_MM
    z1 = PLATE_THICKNESS_MM
    sb = GROOVE_BOTTOM_HALF_WIDTH_MM
    st = GROOVE_TOP_HALF_WIDTH_MM

    xbreaks = [-hx, -sb, sb, hx]
    ybreaks = [-hy, -sb, sb, hy]

    # Bottom face, split so its perimeter segments exactly match the segmented
    # vertical sides of the shallow lower slab.
    for ix in range(3):
        for iy in range(3):
            add_horizontal_rect(
                triangles,
                xbreaks[ix], xbreaks[ix + 1],
                ybreaks[iy], ybreaks[iy + 1],
                0.0,
                upward=False,
            )

    # Exposed cross-shaped groove floor at z=z0. The plus-shaped pentomino
    # partition makes all internal and boundary edges line up exactly.
    plus_cells = [
        (-sb, sb, -sb, sb),      # center
        (-hx, -sb, -sb, sb),     # west arm
        (sb, hx, -sb, sb),       # east arm
        (-sb, sb, sb, hy),       # north arm
        (-sb, sb, -hy, -sb),     # south arm
    ]
    for x0, x1, y0, y1 in plus_cells:
        add_horizontal_rect(triangles, x0, x1, y0, y1, z0, upward=True)

    # Lower-slab vertical perimeter. The middle segment of each side is the
    # open end of one groove; the outer two segments stitch to the upper corner
    # material pieces.
    for xside, sx in ((hx, 1.0), (-hx, -1.0)):
        for iy in range(3):
            y0, y1 = ybreaks[iy], ybreaks[iy + 1]
            add_quad_oriented(
                triangles,
                [(xside, y0, 0.0), (xside, y1, 0.0), (xside, y1, z0), (xside, y0, z0)],
                (sx, 0.0, 0.0),
            )
    for yside, sy in ((hy, 1.0), (-hy, -1.0)):
        for ix in range(3):
            x0, x1 = xbreaks[ix], xbreaks[ix + 1]
            add_quad_oriented(
                triangles,
                [(x0, yside, 0.0), (x1, yside, 0.0), (x1, yside, z0), (x0, yside, z0)],
                (0.0, sy, 0.0),
            )

    # Four upper corner volumes. At height z the material in quadrant (sx,sy)
    # is the square corner satisfying |x| >= s(z) and |y| >= s(z). Omitting its
    # bottom face lets those boundaries stitch directly to the groove floor or
    # lower-slab perimeter, producing one closed external surface rather than a
    # pile of overlapping boxes.
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            xib = sx * sb
            yib = sy * sb
            xit = sx * st
            yit = sy * st
            xo = sx * hx
            yo = sy * hy

            b0 = (xib, yib, z0)
            b1 = (xo, yib, z0)
            b2 = (xo, yo, z0)
            b3 = (xib, yo, z0)
            t0 = (xit, yit, z1)
            t1 = (xo, yit, z1)
            t2 = (xo, yo, z1)
            t3 = (xit, yo, z1)

            add_quad_oriented(triangles, [b1, b2, t2, t1], (sx, 0.0, 0.0))
            add_quad_oriented(triangles, [b3, b2, t2, t3], (0.0, sy, 0.0))
            add_quad_oriented(triangles, [b0, b1, t1, t0], (0.0, -sy, 0.0))
            add_quad_oriented(triangles, [b0, b3, t3, t0], (-sx, 0.0, 0.0))
            add_quad_oriented(triangles, [t0, t1, t2, t3], (0.0, 0.0, 1.0))

    triangles, volume = validate_mesh(triangles, 'cross-track base plate')
    theoretical_box_volume = PLATE_WIDTH_MM * PLATE_DEPTH_MM * PLATE_THICKNESS_MM
    if volume >= theoretical_box_volume:
        raise AssertionError('base volume must be smaller than the uncut plate volume')
    return triangles, {
        'volume_mm3': volume,
        'groove_depth_mm': z1 - z0,
        'top_opening_width_mm': st * 2.0,
        'bottom_width_mm': sb * 2.0,
        'construction': 'single seam-matched external surface; crossing dovetail grooves are open at the plate ends',
    }


# ---------------------------------------------------------------------------
# Shuttle blocks and stepped vertical pivot pins
# ---------------------------------------------------------------------------


def groove_half_width_at_z(z):
    z0 = GROOVE_FLOOR_Z_MM
    z1 = PLATE_THICKNESS_MM
    return (GROOVE_BOTTOM_HALF_WIDTH_MM
            + (GROOVE_TOP_HALF_WIDTH_MM - GROOVE_BOTTOM_HALF_WIDTH_MM) * (z - z0) / (z1 - z0))


def shuttle_profile_points():
    z_key_bottom = GROOVE_FLOOR_Z_MM + DOVETAIL_FLOOR_CLEARANCE_MM
    z_plate_top = PLATE_THICKNESS_MM
    key_bottom_half = groove_half_width_at_z(z_key_bottom) - DOVETAIL_HORIZONTAL_CLEARANCE_MM
    key_top_half = groove_half_width_at_z(z_plate_top) - DOVETAIL_HORIZONTAL_CLEARANCE_MM
    body_half = SHUTTLE_BODY_HALF_WIDTH_MM
    if key_top_half >= body_half:
        raise AssertionError('shuttle body must be wider than the groove neck')
    z_body_bottom = SHUTTLE_NECK_TOP_Z_MM + (body_half - key_top_half)
    if z_body_bottom >= SHUTTLE_BODY_TOP_Z_MM:
        raise AssertionError('shuttle shoulder consumes the full body height')
    profile = [
        (-key_bottom_half, z_key_bottom),
        (key_bottom_half, z_key_bottom),
        (key_top_half, z_plate_top),
        (key_top_half, SHUTTLE_NECK_TOP_Z_MM),
        (body_half, z_body_bottom),
        (body_half, SHUTTLE_BODY_TOP_Z_MM),
        (-body_half, SHUTTLE_BODY_TOP_Z_MM),
        (-body_half, z_body_bottom),
        (-key_top_half, SHUTTLE_NECK_TOP_Z_MM),
        (-key_top_half, z_plate_top),
    ]
    if signed_area(profile) <= 0.0:
        profile.reverse()
    return profile, {
        'key_bottom_z_mm': z_key_bottom,
        'key_bottom_half_width_mm': key_bottom_half,
        'key_top_half_width_mm': key_top_half,
        'body_bottom_z_mm': z_body_bottom,
    }


def build_shuttle_body_mesh():
    profile, info = shuttle_profile_points()
    extruded, planar_area, surface_count, planar_count = extrude_face_at_zero(
        profile, [], SHUTTLE_LENGTH_MM)

    # extrude_face_at_zero treats the profile as XY and extrudes along Z. The
    # cyclic permutation (v,z,u) -> (u,v,z) makes u the shuttle travel axis X,
    # v the transverse axis Y, and z vertical.
    remapped = []
    half_length = SHUTTLE_LENGTH_MM / 2.0
    for tri in extruded:
        remapped.append(tuple(
            canonical_point((vertex[2] - half_length, vertex[0], vertex[1]))
            for vertex in tri
        ))
    triangles, volume = validate_mesh(remapped, 'x shuttle dovetail body')
    info.update({
        'volume_mm3': volume,
        'planar_area_mm2': planar_area,
        'profile_triangles': surface_count,
        'profile_vertices': planar_count,
        'length_mm': SHUTTLE_LENGTH_MM,
    })
    return triangles, info


def build_shuttle_meshes():
    body, body_info = build_shuttle_body_mesh()
    z_body_top = SHUTTLE_BODY_TOP_Z_MM

    # Start from the seam-matched prism, remove only its two rectangular top
    # triangles, and replace that surface with a rectangle containing the pin
    # collar boundary.  The pin then continues upward as an open revolution
    # wall stitched to the same ring, so there is no second shell and no
    # positive-volume interpenetration.
    fused = []
    removed_top_triangles = 0
    for triangle in body:
        if all(abs(vertex[2] - z_body_top) <= 1.0e-9 for vertex in triangle):
            removed_top_triangles += 1
        else:
            fused.append(triangle)
    if removed_top_triangles != 2:
        raise AssertionError('shuttle body top surface did not have the expected two triangles')

    half_length = SHUTTLE_LENGTH_MM / 2.0
    half_width = SHUTTLE_BODY_HALF_WIDTH_MM
    top_rectangle = [
        (-half_length, -half_width),
        (half_length, -half_width),
        (half_length, half_width),
        (-half_length, half_width),
    ]
    collar_hole = circle_loop((0.0, 0.0), PIN_COLLAR_RADIUS_MM, PIN_SEGMENTS, clockwise=True)
    add_planar_cap(fused, top_rectangle, [{'points': collar_hole}], z_body_top, True)

    visible_pin_profile = [
        (PIN_COLLAR_RADIUS_MM, z_body_top),
        (PIN_COLLAR_RADIUS_MM, PIN_SHOULDER_Z_MM),
        (PIN_RADIUS_MM, PIN_SHOULDER_Z_MM),
        (PIN_RADIUS_MM, PIN_CHAMFER_START_Z_MM),
        (PIN_TIP_RADIUS_MM, PIN_TOP_Z_MM),
    ]
    add_open_revolution_wall(fused, visible_pin_profile, PIN_SEGMENTS)
    tip_loop = circle_loop((0.0, 0.0), PIN_TIP_RADIUS_MM, PIN_SEGMENTS)
    add_planar_cap(fused, tip_loop, [], PIN_TOP_Z_MM, True)

    assembly, assembly_volume = validate_mesh(fused, 'fused x shuttle assembly')
    if assembly_volume <= body_info['volume_mm3']:
        raise AssertionError('fused shuttle volume must exceed the dovetail body volume')
    print_offset_z = -body_info['key_bottom_z_mm']
    x_print = translate_triangles(assembly, (0.0, 0.0, print_offset_z))
    y_print = rotate_triangles_z(x_print, math.pi / 2.0)
    x_print, x_volume = validate_mesh(x_print, 'fused x shuttle print STL')
    y_print, y_volume = validate_mesh(y_print, 'fused y shuttle print STL')
    info = {
        'body': body_info,
        'pin': {
            'pin_radius_mm': PIN_RADIUS_MM,
            'tip_radius_mm': PIN_TIP_RADIUS_MM,
            'collar_radius_mm': PIN_COLLAR_RADIUS_MM,
            'visible_collar_start_z_mm': z_body_top,
            'shoulder_z_mm': PIN_SHOULDER_Z_MM,
            'top_z_mm': PIN_TOP_Z_MM,
        },
        'assembly_volume_mm3': assembly_volume,
        'print_volume_mm3': x_volume,
        'rotated_print_volume_mm3': y_volume,
        'assembly_z_offset_mm': -print_offset_z,
        'construction': 'one fused external shell; the visible pin wall is stitched into a holed shuttle-body top surface',
    }
    return x_print, y_print, info


# ---------------------------------------------------------------------------
# Indexed drawing arm with exact through holes and integral pen collet
# ---------------------------------------------------------------------------


def build_arm_mesh():
    outer = capsule_outline(ARM_END_CENTER_SPAN_MM, ARM_HALF_WIDTH_MM)
    outer = [(x + ARM_X_OFFSET_MM, y) for x, y in outer]
    pivot_holes = [
        compensated_hole((u, 0.0))
        for u in ARM_HOLE_POSITIONS_MM
        if abs(u - PEN_HOLE_U_MM) > 1.0e-12
    ]
    pen_hole = compensated_hole((PEN_HOLE_U_MM, 0.0), ideal_radius=PEN_BORE_IDEAL_RADIUS_MM)
    collet_outer = circle_loop((PEN_HOLE_U_MM, 0.0), COLLET_OUTER_RADIUS_MM, COLLET_SEGMENTS)
    collet_outer_cw = list(reversed(collet_outer))

    first_pivot_u = min(u for u in ARM_HOLE_POSITIONS_MM if abs(u - PEN_HOLE_U_MM) > 1.0e-12)
    pivot_collet_gap = first_pivot_u - COLLET_OUTER_RADIUS_MM - BORE_POLYGON_RADIUS_MM
    if pivot_collet_gap <= 1.0:
        raise AssertionError('pen collet is too close to the first pivot bore')
    if COLLET_INNER_RADIUS_MM >= COLLET_OUTER_RADIUS_MM - 1.2:
        raise AssertionError('pen collet wall is below the structural thickness screen')

    z0 = 0.0
    z_plate = ARM_THICKNESS_MM
    z_collet_top = COLLET_Z1_MM
    if COLLET_Z0_MM != z_plate:
        raise AssertionError('fused collet must begin exactly at the arm plate top')

    triangles = []
    bottom_holes = pivot_holes + [pen_hole]
    top_plate_holes = pivot_holes + [{'points': collet_outer_cw}]
    bottom_surface_count = add_planar_cap(triangles, outer, bottom_holes, z0, False)
    top_surface_count = add_planar_cap(triangles, outer, top_plate_holes, z_plate, True)
    add_side_wall(triangles, outer, z0, z_plate)
    for hole in pivot_holes:
        add_side_wall(triangles, hole['points'], z0, z_plate)

    # The pen bore is one continuous void through the plate and sleeve.  The
    # sleeve begins exactly at the plate top, so there is no embedded second
    # shell, no overlapping positive volume, and no internal horizontal ledge.
    add_side_wall(triangles, pen_hole['points'], z0, z_collet_top)
    add_side_wall(triangles, collet_outer, z_plate, z_collet_top)
    collet_top_surface_count = add_planar_cap(triangles, collet_outer, [pen_hole], z_collet_top, True)

    arm, arm_volume = validate_mesh(triangles, 'fused indexed drawing arm with pen collet')
    return arm, {
        'volume_mm3': arm_volume,
        'bottom_surface_triangles': bottom_surface_count,
        'top_surface_triangles': top_surface_count,
        'collet_top_surface_triangles': collet_top_surface_count,
        'hole_count': len(pivot_holes) + 1,
        'hole_positions_mm': list(ARM_HOLE_POSITIONS_MM),
        'ideal_bore_radius_mm': IDEAL_BORE_RADIUS_MM,
        'pen_bore_ideal_radius_mm': PEN_BORE_IDEAL_RADIUS_MM,
        'pen_radial_clearance_mm': PEN_RADIAL_CLEARANCE_MM,
        'collet_inner_radius_mm': COLLET_INNER_RADIUS_MM,
        'collet_outer_radius_mm': COLLET_OUTER_RADIUS_MM,
        'collet_z_range_mm': [z_plate, z_collet_top],
        'construction': 'one fused external shell; the collet outer wall stitches to the plate top and the pen bore is continuous',
    }


# ---------------------------------------------------------------------------
# Exact trammel kinematics and deterministic 360-pose audit
# ---------------------------------------------------------------------------


def trammel_pose(theta_deg):
    theta = math.radians(theta_deg)
    c = math.cos(theta)
    s = math.sin(theta)
    L = PIVOT_SPACING_MM
    x_pivot = (L * c, 0.0)
    y_pivot = (0.0, L * s)
    unit_a_to_b = (-c, s)

    def hole_world(u):
        return (
            x_pivot[0] + (u - X_PIVOT_HOLE_U_MM) * unit_a_to_b[0],
            x_pivot[1] + (u - X_PIVOT_HOLE_U_MM) * unit_a_to_b[1],
        )

    pen = hole_world(PEN_HOLE_U_MM)
    return {
        'theta_deg': theta_deg,
        'x_pivot': x_pivot,
        'y_pivot': y_pivot,
        'unit_a_to_b': unit_a_to_b,
        'pen': pen,
        'hole_world': hole_world,
    }


def ellipse_locus_errors(theta_deg):
    pose = trammel_pose(theta_deg)
    theta = math.radians(theta_deg)
    ideal = (SEMI_MAJOR_MM * math.cos(theta), -SEMI_MINOR_MM * math.sin(theta))
    pen = pose['pen']
    position_error = math.hypot(pen[0] - ideal[0], pen[1] - ideal[1])
    equation_residual = abs((pen[0] / SEMI_MAJOR_MM) ** 2 + (pen[1] / SEMI_MINOR_MM) ** 2 - 1.0)
    x_alignment = distance_2d(pose['hole_world'](X_PIVOT_HOLE_U_MM), pose['x_pivot'])
    y_alignment = distance_2d(pose['hole_world'](Y_PIVOT_HOLE_U_MM), pose['y_pivot'])
    return position_error, equation_residual, x_alignment, y_alignment


def point_rectangle_distance_2d(point, half_x, half_y):
    dx = max(abs(point[0]) - half_x, 0.0)
    dy = max(abs(point[1]) - half_y, 0.0)
    return math.hypot(dx, dy)


def dovetail_wall_normal_clearance():
    depth = PLATE_THICKNESS_MM - GROOVE_FLOOR_Z_MM
    slope = abs(GROOVE_TOP_HALF_WIDTH_MM - GROOVE_BOTTOM_HALF_WIDTH_MM) / depth
    return DOVETAIL_HORIZONTAL_CLEARANCE_MM / math.sqrt(1.0 + slope * slope)


def audit_360_poses():
    hx = PLATE_WIDTH_MM / 2.0
    hy = PLATE_DEPTH_MM / 2.0
    half_len = SHUTTLE_LENGTH_MM / 2.0
    half_width = SHUTTLE_BODY_HALF_WIDTH_MM
    body_half_sum_x = half_len + half_width
    body_half_sum_y = half_width + half_len

    min_body_sep = float('inf')
    min_pin_edge = float('inf')
    min_collar_edge = float('inf')
    min_pen_base_edge = float('inf')
    max_locus_position_error = 0.0
    max_locus_equation_error = 0.0
    max_hole_alignment_error = 0.0
    collisions = []

    for theta_deg in range(AUDIT_POSES):
        pose = trammel_pose(theta_deg)
        ax, _ = pose['x_pivot']
        _, by = pose['y_pivot']
        dx = abs(ax)
        dy = abs(by)
        # Conservative axis-aligned rectangular envelopes of the two shuttle
        # bodies at their shared z heights. A negative value on both axes would
        # be an overlap; max() is the conservative signed separation.
        sep_x = dx - body_half_sum_x
        sep_y = dy - body_half_sum_y
        body_sep = max(sep_x, sep_y)
        min_body_sep = min(min_body_sep, body_sep)
        if body_sep <= 0.0:
            collisions.append({'theta_deg': theta_deg, 'pair': 'x/y shuttle bodies', 'separation_mm': body_sep})

        pivot_distance = distance_2d(pose['x_pivot'], pose['y_pivot'])
        pin_edge = pivot_distance - 2.0 * PIN_RADIUS_MM
        collar_edge = pivot_distance - 2.0 * PIN_COLLAR_RADIUS_MM
        min_pin_edge = min(min_pin_edge, pin_edge)
        min_collar_edge = min(min_collar_edge, collar_edge)
        if pin_edge <= 0.0 or collar_edge <= 0.0:
            collisions.append({'theta_deg': theta_deg, 'pair': 'vertical pivot pins/collars'})

        pen_rect_distance = point_rectangle_distance_2d(pose['pen'], hx, hy)
        pen_edge = pen_rect_distance - NOMINAL_PEN_RADIUS_MM
        min_pen_base_edge = min(min_pen_base_edge, pen_edge)
        if pen_edge <= 0.0:
            collisions.append({'theta_deg': theta_deg, 'pair': 'nominal pen barrel/base plate', 'separation_mm': pen_edge})

        pe, qe, xa, ya = ellipse_locus_errors(theta_deg)
        max_locus_position_error = max(max_locus_position_error, pe)
        max_locus_equation_error = max(max_locus_equation_error, qe)
        max_hole_alignment_error = max(max_hole_alignment_error, xa, ya)

    arm_base_gap = ARM_UNDER_SIDE_ASSEMBLY_Z_MM - PLATE_THICKNESS_MM
    arm_body_gap = ARM_UNDER_SIDE_ASSEMBLY_Z_MM - SHUTTLE_BODY_TOP_Z_MM
    arm_collar_gap = ARM_UNDER_SIDE_ASSEMBLY_Z_MM - PIN_SHOULDER_Z_MM
    if arm_base_gap <= 0.0:
        collisions.append({'pair': 'drawing arm/base plate', 'separation_mm': arm_base_gap})
    if arm_body_gap <= 0.0:
        collisions.append({'pair': 'drawing arm/shuttle body', 'separation_mm': arm_body_gap})
    if arm_collar_gap <= 0.0:
        collisions.append({'pair': 'drawing arm/pin collar', 'separation_mm': arm_collar_gap})

    track_end_margin = min(hx, hy) - (PIVOT_SPACING_MM + SHUTTLE_LENGTH_MM / 2.0)
    if track_end_margin <= 0.0:
        collisions.append({'pair': 'shuttle/track end reach', 'separation_mm': track_end_margin})

    return {
        'pose_count': AUDIT_POSES,
        'collision_count': len(collisions),
        'collisions': collisions,
        'min_clearances_mm': {
            'dovetail_wall_normal': dovetail_wall_normal_clearance(),
            'dovetail_floor_vertical': DOVETAIL_FLOOR_CLEARANCE_MM,
            'pin_to_bore_radial': PIN_RADIAL_CLEARANCE_MM,
            'shuttle_body_conservative_horizontal': min_body_sep,
            'pin_edge_to_edge': min_pin_edge,
            'pin_collar_edge_to_edge': min_collar_edge,
            'arm_to_base_vertical': arm_base_gap,
            'arm_to_shuttle_body_vertical': arm_body_gap,
            'arm_to_pin_collar_vertical': arm_collar_gap,
            'nominal_pen_barrel_to_base_horizontal': min_pen_base_edge,
            'track_end_margin': track_end_margin,
        },
        'max_errors': {
            'ellipse_locus_position_mm': max_locus_position_error,
            'ellipse_equation_residual': max_locus_equation_error,
            'pivot_hole_alignment_mm': max_hole_alignment_error,
        },
        'notes': [
            'Audit uses conservative rectangular shuttle envelopes and exact pin/cylinder clearances.',
            'Pin/bore and dovetail groove interfaces are functional clearance pairs, not unintended collisions.',
            'The nominal pen barrel is audited only as a vertical cylinder; paper and user-supplied pen geometry are outside the CAD artifact.',
        ],
    }


# ---------------------------------------------------------------------------
# Output manifest and CLI
# ---------------------------------------------------------------------------


def mesh_file_metrics(path, triangles):
    bounds = bounds_of(triangles)
    data = path.read_bytes()
    return {
        'file': path.name,
        'triangles': len(triangles),
        'bytes': len(data),
        'sha256': hashlib.sha256(data).hexdigest(),
        'signed_volume_mm3': mesh_volume(triangles),
        'bounds': bounds,
        'xy_span_mm': [
            bounds['x_mm'][1] - bounds['x_mm'][0],
            bounds['y_mm'][1] - bounds['y_mm'][0],
        ],
    }


def rounded(value, digits=9):
    if isinstance(value, float):
        return round(value, digits)
    if isinstance(value, list):
        return [rounded(item, digits) for item in value]
    if isinstance(value, dict):
        return {key: rounded(val, digits) for key, val in value.items()}
    return value


def generate(output_dir):
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)

    audit = audit_360_poses()
    if audit['collision_count'] != 0:
        raise AssertionError('collision audit failed before generation: ' + json.dumps(audit['collisions']))
    if audit['min_clearances_mm']['dovetail_wall_normal'] < 0.25:
        raise AssertionError('dovetail normal clearance below 0.25 mm')
    if audit['min_clearances_mm']['pin_to_bore_radial'] < 0.25:
        raise AssertionError('pin radial clearance below 0.25 mm')
    if audit['max_errors']['ellipse_locus_position_mm'] >= 1e-12:
        raise AssertionError('ellipse locus position error exceeds 1e-12 mm')

    base, base_info = build_base_mesh()
    shuttle_x, shuttle_y, shuttle_info = build_shuttle_meshes()
    arm, arm_info = build_arm_mesh()

    parts = [
        ('ellipsograph_base_cross_track.stl', base, 'EllipsographLab base cross-track', base_info),
        ('ellipsograph_shuttle_x.stl', shuttle_x, 'EllipsographLab x shuttle', shuttle_info),
        ('ellipsograph_shuttle_y.stl', shuttle_y, 'EllipsographLab y shuttle', shuttle_info),
        ('ellipsograph_drawing_arm.stl', arm, 'EllipsographLab indexed drawing arm', arm_info),
    ]

    manifest_parts = []
    for filename, triangles, header, info in parts:
        path = output / filename
        write_binary_stl(path, triangles, header)
        metrics = mesh_file_metrics(path, triangles)
        if metrics['xy_span_mm'][0] > BED_LIMIT_X_MM + 1e-9 or metrics['xy_span_mm'][1] > BED_LIMIT_Y_MM + 1e-9:
            raise AssertionError(filename + ' exceeds the 180 x 180 mm bed budget')
        metrics['design'] = rounded(info)
        manifest_parts.append(rounded(metrics))

    manifest = {
        'schema': 'ellipsographlab.dimensions.v1',
        'units': 'mm',
        'deterministic_generator': 'cad/generate_ellipsograph.py',
        'bed_limit_mm': [BED_LIMIT_X_MM, BED_LIMIT_Y_MM],
        'kinematics': {
            'semi_major_mm': SEMI_MAJOR_MM,
            'semi_minor_mm': SEMI_MINOR_MM,
            'pivot_spacing_mm': PIVOT_SPACING_MM,
            'pen_hole_u_mm': PEN_HOLE_U_MM,
            'x_pivot_hole_u_mm': X_PIVOT_HOLE_U_MM,
            'y_pivot_hole_u_mm': Y_PIVOT_HOLE_U_MM,
            'eccentricity': math.sqrt(1.0 - (SEMI_MINOR_MM / SEMI_MAJOR_MM) ** 2),
            'focal_distance_c_mm': math.sqrt(SEMI_MAJOR_MM ** 2 - SEMI_MINOR_MM ** 2),
        },
        'clearance_design': {
            'dovetail_horizontal_clearance_mm': DOVETAIL_HORIZONTAL_CLEARANCE_MM,
            'dovetail_floor_clearance_mm': DOVETAIL_FLOOR_CLEARANCE_MM,
            'pin_radial_clearance_mm': PIN_RADIAL_CLEARANCE_MM,
            'pin_diametral_clearance_mm': PIN_RADIAL_CLEARANCE_MM * 2.0,
            'ideal_bore_diameter_mm': IDEAL_BORE_RADIUS_MM * 2.0,
        },
        'audit_360': rounded(audit),
        'parts': manifest_parts,
    }

    manifest_path = output / 'dimensions.json'
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n')
    return manifest


def main():
    parser = argparse.ArgumentParser(description='Generate EllipsographLab binary STL artifacts.')
    parser.add_argument('--output-dir', default=str(ROOT), help='directory for STL files and dimensions.json')
    args = parser.parse_args()
    manifest = generate(args.output_dir)
    summary = {
        'parts': [
            {
                'file': part['file'],
                'triangles': part['triangles'],
                'bytes': part['bytes'],
                'signed_volume_mm3': part['signed_volume_mm3'],
                'xy_span_mm': part['xy_span_mm'],
                'sha256': part['sha256'],
            }
            for part in manifest['parts']
        ],
        'audit_360': manifest['audit_360'],
    }
    print(json.dumps(summary, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
