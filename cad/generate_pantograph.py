#!/usr/bin/env python3
"""Generate watertight binary STL parts for PantographLab.

Pure Python standard library only. The script writes print-ready binary STL
files and dimensions.json beside this file. All linear dimensions are in
millimetres. The STLs are CAD artifacts generated deterministically; no physical
print result is claimed by this generator.
"""

import json
import math
import struct
from pathlib import Path

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0
ROOT = Path(__file__).resolve().parent


def canonicalize_json(value):
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError('dimensions.json cannot contain a non-finite float')
        return float(format(value, '.12g'))
    if isinstance(value, list):
        return [canonicalize_json(item) for item in value]
    if isinstance(value, tuple):
        return [canonicalize_json(item) for item in value]
    if isinstance(value, dict):
        return dict((key, canonicalize_json(item)) for key, item in value.items())
    return value

# Pantograph geometry. The unit length is indexed along the long bars. For a
# ratio k, O-A=a, O-C=k*a, C-B=b, C-Q=k*b, A-P=b, and B-P=(k-1)*a.
UNIT_MM = 30.0
RATIOS = (2, 3, 4)
MAX_RATIO = max(RATIOS)
LONG_LINK_SPAN_MM = UNIT_MM * MAX_RATIO
ADJUSTABLE_LINK_SPAN_MM = UNIT_MM * (MAX_RATIO - 1)
SHORT_LINK_SPAN_MM = UNIT_MM

# Print and fit dimensions. Pivot bores have +0.30 mm diametral clearance over
# the nominal 6.0 mm pin/pilot diameter. Their polygonal holes are compensated
# so the flats do not cut inside the ideal circular bore.
PIN_NOMINAL_DIAMETER_MM = 6.0
PIN_DIAMETRAL_CLEARANCE_MM = 0.30
PIN_RADIAL_CLEARANCE_MM = PIN_DIAMETRAL_CLEARANCE_MM / 2.0
IDEAL_BORE_DIAMETER_MM = PIN_NOMINAL_DIAMETER_MM + PIN_DIAMETRAL_CLEARANCE_MM
IDEAL_BORE_RADIUS_MM = IDEAL_BORE_DIAMETER_MM / 2.0
BORE_SEGMENTS = 48
INSCRIBED_BORE_COMPENSATION = 1.0 / math.cos(math.pi / BORE_SEGMENTS)
BORE_POLYGON_RADIUS_MM = IDEAL_BORE_RADIUS_MM * INSCRIBED_BORE_COMPENSATION

LINK_THICKNESS_MM = 4.0
LINK_BOSS_RADIUS_MM = 9.0
LINK_CAP_SEGMENTS = 24
ANCHOR_THICKNESS_MM = 5.0
PIN_ANGULAR_SEGMENTS = 72
PIN_FLANGE_THICKNESS_MM = 2.4
PIN_NOSE_EXTENSION_AFTER_SHAFT_TOP_MM = 2.0
PIN_STACK_END_CLEARANCE_MM = 0.25
PIN_SLOT_LENGTH_MM = 4.0
PIN_RELIEF_DEPTH_MM = 0.8
JOINT_STACK_THICKNESS_MM = 2.0 * LINK_THICKNESS_MM
ANCHOR_STACK_THICKNESS_MM = ANCHOR_THICKNESS_MM + LINK_THICKNESS_MM
JOINT_PIN_SHAFT_TOP_MM = (
    JOINT_STACK_THICKNESS_MM - PIN_STACK_END_CLEARANCE_MM
    + PIN_FLANGE_THICKNESS_MM - PIN_NOSE_EXTENSION_AFTER_SHAFT_TOP_MM
)
ANCHOR_PIN_SHAFT_TOP_MM = (
    ANCHOR_STACK_THICKNESS_MM - PIN_STACK_END_CLEARANCE_MM
    + PIN_FLANGE_THICKNESS_MM - PIN_NOSE_EXTENSION_AFTER_SHAFT_TOP_MM
)
COLLET_ANGULAR_SEGMENTS = 64
COLLET_SHOULDER_CHAMFER_HEIGHT_MM = 5.5
MIN_STRUCTURAL_WALL_MM = 2.4
BED_LIMIT_X_MM = 180.0
BED_LIMIT_Y_MM = 180.0

# Collision-free design sweep. With a=b=30 mm, this tracer annulus maps to an
# included link angle phi in [50, 130] degrees. The closest same-height opposite
# bars are link 2 and link 3 at k=2 and phi=50 degrees.
SWEEP_PHI_MIN_DEG = 50.0
SWEEP_PHI_MAX_DEG = 130.0
TRACER_WORKSPACE_MIN_RADIUS_MM = 25.5
TRACER_WORKSPACE_MAX_RADIUS_MM = 54.0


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


def mesh_volume(triangles):
    volume = 0.0
    for a, b, c in triangles:
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return volume


def distance_2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def compensated_hole(center, segments=BORE_SEGMENTS, start_angle=0.0):
    """Clockwise regular-polygon bore whose flats are tangent to the ideal circle."""
    points = []
    for index in range(segments):
        angle = start_angle - TAU * index / segments
        points.append((
            center[0] + BORE_POLYGON_RADIUS_MM * math.cos(angle),
            center[1] + BORE_POLYGON_RADIUS_MM * math.sin(angle),
        ))
    if signed_area(points) >= 0.0:
        raise ValueError('bore loop is not clockwise')
    return {
        'points': points,
        'center': center,
        'ideal_diameter_mm': IDEAL_BORE_DIAMETER_MM,
        'polygon_radius_mm': BORE_POLYGON_RADIUS_MM,
        'segments': segments,
    }


def capsule_outline(length, radius, cap_segments=LINK_CAP_SEGMENTS):
    """CCW stadium boundary for a link whose end hole centers are (0,0), (L,0)."""
    if length <= radius * 1.5:
        raise ValueError('link is too short for its end bosses')
    points = []
    for step in range(cap_segments + 1):
        angle = math.pi / 2.0 + math.pi * step / cap_segments
        points.append((radius * math.cos(angle), radius * math.sin(angle)))
    for step in range(cap_segments + 1):
        angle = 3.0 * math.pi / 2.0 + math.pi * step / cap_segments
        points.append((length + radius * math.cos(angle), radius * math.sin(angle)))
    if signed_area(points) <= 0.0:
        raise ValueError('capsule outline is not counter-clockwise')
    return points


def rounded_rectangle(width, height, radius, corner_segments=8):
    """CCW rounded rectangle in the positive XY quadrant with lower-left at (0,0)."""
    if radius <= 0.0 or radius * 2.0 >= min(width, height):
        raise ValueError('invalid rounded-rectangle corner radius')
    half_pi = math.pi / 2.0
    corners = [
        (width - radius, radius, -half_pi),
        (width - radius, height - radius, 0.0),
        (radius, height - radius, half_pi),
        (radius, radius, math.pi),
    ]
    points = []
    for center_x, center_y, start_angle in corners:
        for step in range(corner_segments + 1):
            angle = start_angle + half_pi * step / corner_segments
            point = (center_x + radius * math.cos(angle), center_y + radius * math.sin(angle))
            if points and distance_2d(point, points[-1]) < 1.0e-12:
                continue
            points.append(point)
    if signed_area(points) <= 0.0:
        raise ValueError('rounded rectangle is not counter-clockwise')
    return points


def translate_triangles(triangles, offset):
    ox, oy, oz = offset
    return [
        (
            (a[0] + ox, a[1] + oy, a[2] + oz),
            (b[0] + ox, b[1] + oy, b[2] + oz),
            (c[0] + ox, c[1] + oy, c[2] + oz),
        )
        for a, b, c in triangles
    ]


def extrude_face_at_zero(outer, holes, thickness):
    planar_points, surface_triangles, planar_area = triangulate_face_with_holes(outer, holes)
    triangles = extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness)
    triangles = translate_triangles(triangles, (0.0, 0.0, thickness / 2.0))
    return triangles, planar_area, len(surface_triangles), len(planar_points)


def add_planar_surface(triangles, planar_points, surface_triangles, z, upward):
    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        a = (a2[0], a2[1], z)
        b = (b2[0], b2[1], z)
        c = (c2[0], c2[1], z)
        if upward:
            add_triangle(triangles, a, b, c)
        else:
            add_triangle(triangles, a, c, b)


def add_side_wall_range(triangles, loop, z_bottom, z_top):
    for index in range(len(loop)):
        following = (index + 1) % len(loop)
        b0 = (loop[index][0], loop[index][1], z_bottom)
        b1 = (loop[following][0], loop[following][1], z_bottom)
        t0 = (loop[index][0], loop[index][1], z_top)
        t1 = (loop[following][0], loop[following][1], z_top)
        add_triangle(triangles, b0, b1, t1)
        add_triangle(triangles, b0, t1, t0)


def circle_loop_ccw(center, radius, segments=16):
    points = []
    for index in range(segments):
        angle = TAU * index / segments
        points.append((
            center[0] + radius * math.cos(angle),
            center[1] + radius * math.sin(angle),
        ))
    if signed_area(points) <= 0.0:
        raise ValueError('recess loop is not counter-clockwise')
    return points


def extrude_face_with_recesses(outer, holes, thickness, recesses):
    """Extrude a plate with circular top recesses as one manifold shell."""
    bottom_points, bottom_surface, bottom_area = triangulate_face_with_holes(outer, holes)
    recess_holes = [{'points': list(reversed(item['loop']))} for item in recesses]
    top_points, top_surface, top_area = triangulate_face_with_holes(outer, holes + recess_holes)

    triangles = []
    add_planar_surface(triangles, bottom_points, bottom_surface, 0.0, upward=False)
    add_planar_surface(triangles, top_points, top_surface, thickness, upward=True)
    add_side_wall_range(triangles, outer, 0.0, thickness)
    for hole in holes:
        add_side_wall_range(triangles, hole['points'], 0.0, thickness)

    for item in recesses:
        loop_ccw = item['loop']
        loop_cw = list(reversed(loop_ccw))
        z_floor = thickness - item['depth']
        if z_floor < MIN_STRUCTURAL_WALL_MM:
            raise AssertionError('ratio recess leaves less than the structural wall budget')
        add_side_wall_range(triangles, loop_cw, z_floor, thickness)
        center = (item['center'][0], item['center'][1], z_floor)
        for index in range(len(loop_ccw)):
            following = (index + 1) % len(loop_ccw)
            a = (loop_ccw[index][0], loop_ccw[index][1], z_floor)
            b = (loop_ccw[following][0], loop_ccw[following][1], z_floor)
            add_triangle(triangles, center, a, b)
    return triangles, bottom_area, top_area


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


def assert_manifold(triangles, label):
    undirected = {}
    directed = {}
    for triangle in triangles:
        for index in range(3):
            a = triangle[index]
            b = triangle[(index + 1) % 3]
            undirected_key = (a, b) if a <= b else (b, a)
            undirected[undirected_key] = undirected.get(undirected_key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    bad = [edge for edge, count in undirected.items() if count != 2]
    if bad:
        raise AssertionError(label + ' has %d non-manifold undirected edges' % len(bad))
    for edge in directed:
        if directed.get((edge[1], edge[0]), 0) != 1:
            raise AssertionError(label + ' has an oriented boundary edge')


# ---------------------------------------------------------------------------
# Printable indexed links and anchor foot
# ---------------------------------------------------------------------------


def ratio_pip_recesses(pip_map):
    """Create small recessed tactile pips immediately before each ratio hole."""
    recesses = []
    if not pip_map:
        return recesses
    for target, count in sorted(pip_map.items()):
        for pip_index in range(count):
            x = target - 6.0 - 5.0 * (count - 1 - pip_index)
            center = (x, 0.0)
            radius = 0.8
            loop = circle_loop_ccw(center, radius, segments=16)
            recesses.append({
                'center': center,
                'radius_mm': radius,
                'depth': 0.7,
                'loop': loop,
                'ratio': count,
                'target_hole_x_mm': target,
            })
    return recesses


def build_indexed_link_mesh(span, hole_positions, pip_map=None):
    outer = capsule_outline(span, LINK_BOSS_RADIUS_MM)
    holes = [compensated_hole((x, 0.0)) for x in hole_positions]
    recesses = ratio_pip_recesses(pip_map or {})
    if recesses:
        triangles, planar_area, top_step_area = extrude_face_with_recesses(
            outer, holes, LINK_THICKNESS_MM, recesses)
        surface_count = None
        planar_count = None
    else:
        triangles, planar_area, surface_count, planar_count = extrude_face_at_zero(
            outer, holes, LINK_THICKNESS_MM)
        top_step_area = planar_area
    edge_wall = LINK_BOSS_RADIUS_MM - IDEAL_BORE_RADIUS_MM
    adjacent_wall = min(
        hole_positions[index + 1] - hole_positions[index] - IDEAL_BORE_DIAMETER_MM
        for index in range(len(hole_positions) - 1)
    )
    metadata = {
        'end_center_span_mm': span,
        'indexed_hole_x_mm': list(hole_positions),
        'thickness_mm': LINK_THICKNESS_MM,
        'boss_radius_mm': LINK_BOSS_RADIUS_MM,
        'radial_edge_wall_mm': edge_wall,
        'adjacent_hole_ligament_mm': adjacent_wall,
        'ratio_index_pips': [
            {
                'target_hole_x_mm': item['target_hole_x_mm'],
                'ratio': item['ratio'],
                'center_xy_mm': [item['center'][0], item['center'][1]],
                'radius_mm': item['radius_mm'],
                'depth_mm': item['depth'],
            }
            for item in recesses
        ],
        'planar_material_area_mm2': planar_area,
        'top_step_material_area_mm2': top_step_area,
        'surface_triangles': surface_count,
        'planar_points': planar_count,
    }
    return triangles, metadata


def transformed_point(point, offset):
    return (point[0] + offset[0], point[1] + offset[1])


def build_link_plate():
    long_mesh, long_metadata = build_indexed_link_mesh(
        LONG_LINK_SPAN_MM, [0.0, 30.0, 60.0, 90.0, 120.0],
        {60.0: 2, 90.0: 3, 120.0: 4})
    adjustable_mesh, adjustable_metadata = build_indexed_link_mesh(
        ADJUSTABLE_LINK_SPAN_MM, [0.0, 30.0, 60.0, 90.0],
        {30.0: 2, 60.0: 3, 90.0: 4})
    short_mesh, short_metadata = build_indexed_link_mesh(
        SHORT_LINK_SPAN_MM, [0.0, 30.0])

    specifications = {
        'long_indexed': {'mesh': long_mesh, 'metadata': long_metadata},
        'adjustable_indexed': {'mesh': adjustable_mesh, 'metadata': adjustable_metadata},
        'short_tracer': {'mesh': short_mesh, 'metadata': short_metadata},
    }
    placements = [
        ('long_link_1_O_to_C', 'long_indexed', 12.0, 15.0),
        ('long_link_2_C_to_Q', 'long_indexed', 12.0, 42.0),
        ('adjustable_link_4_B_to_P', 'adjustable_indexed', 12.0, 69.0),
        ('short_link_3_A_to_P', 'short_tracer', 12.0, 96.0),
    ]
    triangles = []
    layout = []
    for part, kind, x, y in placements:
        spec = specifications[kind]
        triangles.extend(translate_triangles(spec['mesh'], (x, y, 0.0)))
        hole_world = []
        for local_x in spec['metadata']['indexed_hole_x_mm']:
            hole_world.append([local_x + x, y])
        layout.append({
            'part': part,
            'kind': kind,
            'origin_xy_mm': [x, y],
            'end_center_span_mm': spec['metadata']['end_center_span_mm'],
            'indexed_hole_centers_world_xy_mm': hole_world,
            'thickness_mm': LINK_THICKNESS_MM,
            'radial_edge_wall_mm': spec['metadata']['radial_edge_wall_mm'],
            'adjacent_hole_ligament_mm': spec['metadata']['adjacent_hole_ligament_mm'],
        })
    metadata = {
        'layout': layout,
        'link_geometry': {
            'long_indexed': long_metadata,
            'adjustable_indexed': adjustable_metadata,
            'short_tracer': short_metadata,
        },
        'component_count': len(placements),
        'minimum_structural_wall_mm': MIN_STRUCTURAL_WALL_MM,
    }
    return triangles, metadata


def build_anchor_foot():
    width = 84.0
    height = 60.0
    outer = rounded_rectangle(width, height, 8.0, corner_segments=8)
    center = (width / 2.0, height / 2.0)
    holes = [compensated_hole(center)]
    triangles, planar_area, surface_count, planar_count = extrude_face_at_zero(
        outer, holes, ANCHOR_THICKNESS_MM)
    metadata = {
        'width_mm': width,
        'height_mm': height,
        'thickness_mm': ANCHOR_THICKNESS_MM,
        'anchor_bore_center_xy_mm': [center[0], center[1]],
        'planar_material_area_mm2': planar_area,
        'surface_triangles': surface_count,
        'planar_points': planar_count,
        'edge_wall_at_anchor_bore_mm': min(center[0], center[1]) - IDEAL_BORE_RADIUS_MM,
    }
    return triangles, metadata


# ---------------------------------------------------------------------------
# Slotted snap-fit pins
# ---------------------------------------------------------------------------


def slotted_pin_mesh(shaft_top, segments=PIN_ANGULAR_SEGMENTS):
    """Build one slotted snap-fit pin as a single manifold shell.

    Four 70-degree flexure fingers are separated by four 20-degree axial slots.
    Slots terminate in a horizontal floor inside the shaft and connect to a
    central relief bore. Geometry is generated on one cylindrical grid so slot
    walls, bore walls, outer walls, and floors share exact boundary edges.
    """
    if segments % 36 != 0:
        raise ValueError('pin angular segment count must align with the 10-degree slot grid')
    z_slot = shaft_top - PIN_SLOT_LENGTH_MM
    z_relief = z_slot - PIN_RELIEF_DEPTH_MM
    z_top = shaft_top + 2.0
    r_inner = 0.6
    r_shank = PIN_NOMINAL_DIAMETER_MM / 2.0
    profile = [
        (z_slot, r_shank),
        (shaft_top - 0.6, r_shank),
        (shaft_top - 0.35, r_shank - 0.22),
        (shaft_top + 0.75, r_shank - 0.22),
        (shaft_top + 1.42, r_shank + 0.38),
        (z_top - 0.4, r_shank - 0.20),
        (z_top, r_shank - 0.90),
    ]
    if r_shank - r_inner < MIN_STRUCTURAL_WALL_MM:
        raise AssertionError('snap finger wall is below the structural wall budget')
    if z_relief - PIN_FLANGE_THICKNESS_MM < 0.8:
        raise AssertionError('snap-pin relief floor leaves too little material above the flange')
    units = []
    for index in range(segments):
        angle = TAU * index / segments
        units.append((math.cos(angle), math.sin(angle)))

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    def material_segment(index):
        degrees = ((index + 0.5) * 360.0 / segments) % 90.0
        return 10.0 <= degrees < 80.0

    def boundary_kind(index):
        degrees = (index * 360.0 / segments) % 90.0
        if abs(degrees - 10.0) < 1.0e-8:
            return 'start'
        if abs(degrees - 80.0) < 1.0e-8:
            return 'end'
        return None

    def radius_at(z):
        for index in range(len(profile) - 1):
            z0, r0 = profile[index]
            z1, r1 = profile[index + 1]
            if abs(z - z0) < 1.0e-12:
                return r0
            if abs(z - z1) < 1.0e-12:
                return r1
            if z0 < z < z1:
                return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
        raise ValueError('pin profile interpolation outside slotted region')

    triangles = []

    center_bottom = (0.0, 0.0, 0.0)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_bottom, point(4.8, 0.0, following), point(4.8, 0.0, index))

    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(4.8, 0.0, index)
        p01 = point(4.8, 0.0, following)
        p10 = point(4.8, PIN_FLANGE_THICKNESS_MM, index)
        p11 = point(4.8, PIN_FLANGE_THICKNESS_MM, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    for index in range(segments):
        following = (index + 1) % segments
        inner_i = point(r_shank, PIN_FLANGE_THICKNESS_MM, index)
        inner_j = point(r_shank, PIN_FLANGE_THICKNESS_MM, following)
        outer_i = point(4.8, PIN_FLANGE_THICKNESS_MM, index)
        outer_j = point(4.8, PIN_FLANGE_THICKNESS_MM, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_shank, PIN_FLANGE_THICKNESS_MM, index)
        p01 = point(r_shank, PIN_FLANGE_THICKNESS_MM, following)
        p10 = point(r_shank, z_slot, index)
        p11 = point(r_shank, z_slot, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_inner, z_relief, index)
        p01 = point(r_inner, z_relief, following)
        p10 = point(r_inner, z_slot, index)
        p11 = point(r_inner, z_slot, following)
        add_triangle(triangles, p00, p11, p01)
        add_triangle(triangles, p00, p10, p11)

    center_relief = (0.0, 0.0, z_relief)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_relief, point(r_inner, z_relief, index), point(r_inner, z_relief, following))

    for level in range(len(profile) - 1):
        z0, r0 = profile[level]
        z1, r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r0, z0, index)
            p01 = point(r0, z0, following)
            p10 = point(r1, z1, index)
            p11 = point(r1, z1, following)
            add_triangle(triangles, p00, p01, p11)
            add_triangle(triangles, p00, p11, p10)

    for level in range(len(profile) - 1):
        z0, _r0 = profile[level]
        z1, _r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r_inner, z0, index)
            p01 = point(r_inner, z0, following)
            p10 = point(r_inner, z1, index)
            p11 = point(r_inner, z1, following)
            add_triangle(triangles, p00, p11, p01)
            add_triangle(triangles, p00, p10, p11)

    r_top_outer = profile[-1][1]
    for index in range(segments):
        if not material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_top, index)
        inner_j = point(r_inner, z_top, following)
        outer_i = point(r_top_outer, z_top, index)
        outer_j = point(r_top_outer, z_top, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    r_slot_outer = profile[0][1]
    for index in range(segments):
        if material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_slot, index)
        inner_j = point(r_inner, z_slot, following)
        outer_i = point(r_slot_outer, z_slot, index)
        outer_j = point(r_slot_outer, z_slot, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    z_levels = [z for z, _radius in profile]
    for index in range(segments):
        kind = boundary_kind(index)
        if kind is None:
            continue
        for level in range(len(z_levels) - 1):
            z0 = z_levels[level]
            z1 = z_levels[level + 1]
            r_outer0 = radius_at(z0)
            r_outer1 = radius_at(z1)
            inner_bottom = point(r_inner, z0, index)
            inner_top = point(r_inner, z1, index)
            outer_bottom = point(r_outer0, z0, index)
            outer_top = point(r_outer1, z1, index)
            if kind == 'start':
                add_triangle(triangles, inner_bottom, outer_bottom, outer_top)
                add_triangle(triangles, inner_bottom, outer_top, inner_top)
            else:
                add_triangle(triangles, inner_bottom, outer_top, outer_bottom)
                add_triangle(triangles, inner_bottom, inner_top, outer_top)

    return {
        'triangles': triangles,
        'shaft_top_z_mm': shaft_top,
        'overall_height_mm': z_top,
        'slot_floor_z_mm': z_slot,
        'relief_floor_z_mm': z_relief,
        'central_relief_bore_diameter_mm': r_inner * 2.0,
        'snap_ridge_max_diameter_mm': (r_shank + 0.38) * 2.0,
        'slot_count': 4,
        'slot_width_deg': 20.0,
        'finger_width_deg': 70.0,
        'minimum_finger_wall_mm': r_shank - r_inner,
        'slot_length_mm': PIN_SLOT_LENGTH_MM,
        'relief_depth_mm': PIN_RELIEF_DEPTH_MM,
    }


def build_pivot_pins():
    plans = [
        ('anchor_pin_O', 'anchor', 10.0, 10.0),
        ('joint_pin_A', 'joint', 23.0, 10.0),
        ('joint_pin_C', 'joint', 36.0, 10.0),
        ('joint_pin_B', 'joint', 49.0, 10.0),
        ('spare_joint_pin_1', 'joint', 62.0, 10.0),
        ('spare_joint_pin_2', 'joint', 23.0, 24.0),
    ]
    pin_specs = {
        'anchor': slotted_pin_mesh(ANCHOR_PIN_SHAFT_TOP_MM),
        'joint': slotted_pin_mesh(JOINT_PIN_SHAFT_TOP_MM),
    }
    triangles = []
    layout = []
    for name, kind, x, y in plans:
        spec = pin_specs[kind]
        triangles.extend(translate_triangles(spec['triangles'], (x, y, 0.0)))
        layout.append({
            'part': name,
            'kind': kind,
            'center_xy_mm': [x, y],
            'flange_diameter_mm': 9.6,
            'flange_thickness_mm': PIN_FLANGE_THICKNESS_MM,
            'shank_diameter_mm': PIN_NOMINAL_DIAMETER_MM,
            'shaft_top_z_mm': spec['shaft_top_z_mm'],
            'overall_height_mm': spec['overall_height_mm'],
            'central_relief_bore_diameter_mm': spec['central_relief_bore_diameter_mm'],
            'snap_ridge_max_diameter_mm': spec['snap_ridge_max_diameter_mm'],
            'slot_floor_z_mm': spec['slot_floor_z_mm'],
            'relief_floor_z_mm': spec['relief_floor_z_mm'],
            'slot_count': spec['slot_count'],
            'slot_width_deg': spec['slot_width_deg'],
            'finger_width_deg': spec['finger_width_deg'],
            'minimum_finger_wall_mm': spec['minimum_finger_wall_mm'],
        })
    return triangles, {'layout': layout, 'pin_count': len(plans)}


def pin_seating_audit(pin_metadata):
    rows = {}
    for kind, stack_thickness in (
        ('joint', JOINT_STACK_THICKNESS_MM),
        ('anchor', ANCHOR_STACK_THICKNESS_MM),
    ):
        item = next(entry for entry in pin_metadata['layout'] if entry['kind'] == kind)
        length_below_flange = item['overall_height_mm'] - PIN_FLANGE_THICKNESS_MM
        tip_recess = stack_thickness - length_below_flange
        ridge_depth_below_flange = item['shaft_top_z_mm'] + 1.42 - PIN_FLANGE_THICKNESS_MM
        ridge_recess = stack_thickness - ridge_depth_below_flange
        ridge_radius = item['snap_ridge_max_diameter_mm'] / 2.0
        rows[kind] = {
            'stack_thickness_mm': stack_thickness,
            'pin_length_below_flange_mm': length_below_flange,
            'tip_recess_above_lower_face_mm': tip_recess,
            'tip_protrusion_below_lower_face_mm': max(0.0, length_below_flange - stack_thickness),
            'snap_ridge_depth_below_flange_mm': ridge_depth_below_flange,
            'snap_ridge_recess_above_lower_face_mm': ridge_recess,
            'elastic_radial_interference_in_bore_mm': ridge_radius - IDEAL_BORE_RADIUS_MM,
        }
    verified = all(
        row['tip_recess_above_lower_face_mm'] > 0.0
        and row['tip_protrusion_below_lower_face_mm'] == 0.0
        and row['snap_ridge_recess_above_lower_face_mm'] > 0.0
        and row['snap_ridge_depth_below_flange_mm'] < row['stack_thickness_mm']
        and row['elastic_radial_interference_in_bore_mm'] > 0.0
        for row in rows.values()
    )
    return {
        'joints': rows,
        'joint_stack_thickness_mm': JOINT_STACK_THICKNESS_MM,
        'anchor_stack_thickness_mm': ANCHOR_STACK_THICKNESS_MM,
        'retention_method': 'shortened slotted snap pins remain inside the joint stack and retain by elastic interference in the bore rather than protruding barbs',
        'zero_tip_collision_verified': verified,
    }


# ---------------------------------------------------------------------------
# Stepped bore pencil and stylus collets
# ---------------------------------------------------------------------------


def surface_of_revolution(profile, segments):
    """Triangulate a closed nonzero-radius profile revolved about the Z axis."""
    if segments < 24:
        raise ValueError('too few angular segments')
    cache = {}

    def point(vertex, index):
        key = (vertex[0], vertex[1], index)
        if key not in cache:
            angle = TAU * index / segments
            cache[key] = (vertex[0] * math.cos(angle), vertex[0] * math.sin(angle), vertex[1])
        return cache[key]

    triangles = []
    for edge_index in range(len(profile)):
        p0 = profile[edge_index]
        p1 = profile[(edge_index + 1) % len(profile)]
        if p0 == p1:
            continue
        for index in range(segments):
            following = (index + 1) % segments
            p00 = point(p0, index)
            p01 = point(p1, index)
            p11 = point(p1, following)
            p10 = point(p0, following)
            add_triangle(triangles, p00, p01, p11)
            add_triangle(triangles, p00, p11, p10)
    volume = mesh_volume(triangles)
    if volume < 0.0:
        triangles = [(a, c, b) for a, b, c in triangles]
        volume = -volume
    if volume <= 0.0:
        raise ValueError('surface of revolution has zero signed volume')
    return triangles


def stepped_collet_profile(upper_bore_radius, pilot_length, total_height):
    outer_radius = 8.0
    pilot_radius = 2.9
    # The central opening is stepped like a simplified pencil cone: 1.0 mm at
    # the tip, then 2.4 mm, 4.0 mm, and finally the nominal tool bore.
    chamfer_top = pilot_length + COLLET_SHOULDER_CHAMFER_HEIGHT_MM
    profile = [
        (0.5, 0.0),
        (0.5, 2.0),
        (1.2, 2.0),
        (1.2, 4.0),
        (2.0, 4.0),
        (2.0, 6.0),
        (upper_bore_radius, 6.0),
        (upper_bore_radius, total_height),
        (outer_radius, total_height),
        (outer_radius, chamfer_top),
        (pilot_radius, pilot_length),
        (pilot_radius, 0.0),
    ]
    if pilot_radius - 0.5 < MIN_STRUCTURAL_WALL_MM - 1.0e-12:
        raise AssertionError('collet pilot tip wall is below 2.4 mm')
    if outer_radius - upper_bore_radius < MIN_STRUCTURAL_WALL_MM:
        raise AssertionError('collet upper wall is below 2.4 mm')
    if chamfer_top >= total_height:
        raise AssertionError('collet shoulder chamfer consumes the entire upper body')
    if (outer_radius - pilot_radius) / COLLET_SHOULDER_CHAMFER_HEIGHT_MM > 1.0:
        raise AssertionError('collet shoulder chamfer exceeds the 45-degree printability limit')
    return profile


def build_collets():
    pencil_spec = {
        'name': 'pencil_collet_Q',
        'upper_bore_radius': 3.9,
        'nominal_tool_diameter_mm': 7.5,
        'pilot_length_mm': 5.0,
        'total_height_mm': 18.0,
        'x': 12.0,
        'y': 12.0,
    }
    stylus_spec = {
        'name': 'stylus_collet_P',
        'upper_bore_radius': 2.65,
        'nominal_tool_diameter_mm': 5.0,
        'pilot_length_mm': 9.0,
        'total_height_mm': 17.0,
        'x': 34.0,
        'y': 12.0,
    }
    triangles = []
    layout = []
    for spec in (pencil_spec, stylus_spec):
        profile = stepped_collet_profile(
            spec['upper_bore_radius'], spec['pilot_length_mm'], spec['total_height_mm'])
        mesh = surface_of_revolution(profile, COLLET_ANGULAR_SEGMENTS)
        triangles.extend(translate_triangles(mesh, (spec['x'], spec['y'], 0.0)))
        layout.append({
            'part': spec['name'],
            'center_xy_mm': [spec['x'], spec['y']],
            'outer_diameter_mm': 16.0,
            'pilot_diameter_mm': 5.8,
            'pivot_bore_ideal_diameter_mm': IDEAL_BORE_DIAMETER_MM,
            'pilot_diametral_clearance_mm': IDEAL_BORE_DIAMETER_MM - 5.8,
            'nominal_tool_diameter_mm': spec['nominal_tool_diameter_mm'],
            'tool_bore_diameter_mm': spec['upper_bore_radius'] * 2.0,
            'tool_diametral_clearance_mm': round(spec['upper_bore_radius'] * 2.0 - spec['nominal_tool_diameter_mm'], 9),
            'pilot_length_mm': spec['pilot_length_mm'],
            'overall_height_mm': spec['total_height_mm'],
            'minimum_pilot_tip_wall_mm': 2.4,
            'upper_collet_wall_mm': 8.0 - spec['upper_bore_radius'],
            'shoulder_chamfer_height_mm': COLLET_SHOULDER_CHAMFER_HEIGHT_MM,
            'shoulder_chamfer_slope': (8.0 - 2.9) / COLLET_SHOULDER_CHAMFER_HEIGHT_MM,
            'construction': 'single revolved manifold shell with stepped through bore and support-free 45-degree-class shoulder chamfer',
        })
    return triangles, {'layout': layout, 'collet_count': 2}


# ---------------------------------------------------------------------------
# Exact pantograph kinematics and collision sweep
# ---------------------------------------------------------------------------


def vec_add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def vec_scale(a, scale):
    return (a[0] * scale, a[1] * scale)


def vec_norm(a):
    return math.hypot(a[0], a[1])


def cross2(a, b):
    return a[0] * b[1] - a[1] * b[0]


def pantograph_pose(theta_deg, phi_deg, ratio):
    theta = math.radians(theta_deg)
    phi = math.radians(phi_deg)
    u = (math.cos(theta), math.sin(theta))
    v = (math.cos(theta + phi), math.sin(theta + phi))
    a = UNIT_MM
    b = UNIT_MM
    o = (0.0, 0.0)
    joint_a = vec_scale(u, a)
    joint_c = vec_scale(u, ratio * a)
    joint_b = vec_add(joint_c, vec_scale(v, b))
    tracer_p = vec_add(joint_a, vec_scale(v, b))
    pen_q = vec_add(joint_c, vec_scale(v, ratio * b))
    return {
        'O': o,
        'A': joint_a,
        'C': joint_c,
        'B': joint_b,
        'P': tracer_p,
        'Q': pen_q,
        'u': u,
        'v': v,
        'theta_deg': theta_deg,
        'phi_deg': phi_deg,
        'ratio': ratio,
    }


def point_segment_distance(point, a, b):
    abx = b[0] - a[0]
    aby = b[1] - a[1]
    length_sq = abx * abx + aby * aby
    if length_sq <= 0.0:
        return distance_2d(point, a)
    t = ((point[0] - a[0]) * abx + (point[1] - a[1]) * aby) / length_sq
    t = max(0.0, min(1.0, t))
    closest = (a[0] + t * abx, a[1] + t * aby)
    return distance_2d(point, closest)


def orientation2(a, b, c):
    return cross2((b[0] - a[0], b[1] - a[1]), (c[0] - a[0], c[1] - a[1]))


def on_segment(a, b, point):
    return (min(a[0], b[0]) - 1.0e-12 <= point[0] <= max(a[0], b[0]) + 1.0e-12
            and min(a[1], b[1]) - 1.0e-12 <= point[1] <= max(a[1], b[1]) + 1.0e-12)


def segments_intersect_2d(a, b, c, d):
    o1 = orientation2(a, b, c)
    o2 = orientation2(a, b, d)
    o3 = orientation2(c, d, a)
    o4 = orientation2(c, d, b)
    if o1 * o2 < 0.0 and o3 * o4 < 0.0:
        return True
    if abs(o1) <= 1.0e-12 and on_segment(a, b, c):
        return True
    if abs(o2) <= 1.0e-12 and on_segment(a, b, d):
        return True
    if abs(o3) <= 1.0e-12 and on_segment(c, d, a):
        return True
    if abs(o4) <= 1.0e-12 and on_segment(c, d, b):
        return True
    return False


def segment_segment_distance_2d(a, b, c, d):
    if segments_intersect_2d(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance(a, c, d),
        point_segment_distance(b, c, d),
        point_segment_distance(c, a, b),
        point_segment_distance(d, a, b),
    )


def link_segments_from_pose(pose):
    """Physical centerline segments, including adjustment tails beyond active holes."""
    link1_end = vec_add(pose['O'], vec_scale(pose['u'], LONG_LINK_SPAN_MM))
    link2_end = vec_add(pose['C'], vec_scale(pose['v'], LONG_LINK_SPAN_MM))
    # Link 4 is printed as a 90 mm indexed bar with B at its x=0 hole. For
    # ratios below 4x the unused end therefore continues past P along -u.
    link4_end = vec_add(pose['B'], vec_scale(pose['u'], -ADJUSTABLE_LINK_SPAN_MM))
    return {
        'link1_OC': (pose['O'], link1_end),
        'link2_CQ': (pose['C'], link2_end),
        'link3_AP': (pose['A'], pose['P']),
        'link4_BP': (pose['B'], link4_end),
    }


def collision_audit():
    """Audit unintended contact over the continuous-design sweep envelope.

    Adjacent links meet only at intended pinned joints and are vertically
    face-to-face there. Opposite links 1 and 4 are separated by a 4.0 mm vertical
    gap. Opposite links 2 and 3 share the middle height, so their XY capsule
    clearance is checked densely and also has a closed-form angular lower bound.
    """
    link_z = {
        'link1_OC': (0.0, LINK_THICKNESS_MM),
        'link2_CQ': (LINK_THICKNESS_MM, 2.0 * LINK_THICKNESS_MM),
        'link3_AP': (LINK_THICKNESS_MM, 2.0 * LINK_THICKNESS_MM),
        'link4_BP': (2.0 * LINK_THICKNESS_MM, 3.0 * LINK_THICKNESS_MM),
    }
    adjacent = {
        tuple(sorted(('link1_OC', 'link2_CQ'))),
        tuple(sorted(('link2_CQ', 'link4_BP'))),
        tuple(sorted(('link4_BP', 'link3_AP'))),
        tuple(sorted(('link3_AP', 'link1_OC'))),
    }
    names = sorted(link_z)
    min_planar_margin = float('inf')
    min_vertical_gap = float('inf')
    collisions = 0
    samples = 0
    worst_candidates = []
    for ratio in RATIOS:
        for theta_index in range(24):
            theta = theta_index * 15.0
            for phi_index in range(41):
                phi = SWEEP_PHI_MIN_DEG + (SWEEP_PHI_MAX_DEG - SWEEP_PHI_MIN_DEG) * phi_index / 40.0
                pose = pantograph_pose(theta, phi, ratio)
                segments = link_segments_from_pose(pose)
                samples += 1
                for first_index, first in enumerate(names):
                    for second in names[first_index + 1:]:
                        pair = tuple(sorted((first, second)))
                        if pair in adjacent:
                            continue
                        z0a, z1a = link_z[first]
                        z0b, z1b = link_z[second]
                        vertical_gap = max(z0a, z0b) - min(z1a, z1b)
                        if vertical_gap > 0.0:
                            min_vertical_gap = min(min_vertical_gap, vertical_gap)
                            continue
                        distance = segment_segment_distance_2d(
                            segments[first][0], segments[first][1],
                            segments[second][0], segments[second][1])
                        margin = distance - 2.0 * LINK_BOSS_RADIUS_MM
                        if margin < min_planar_margin - 1.0e-9:
                            min_planar_margin = margin
                            worst_candidates = []
                        if margin <= min_planar_margin + 1.0e-9:
                            worst_candidates.append({
                                'ratio': ratio,
                                'theta_deg': theta,
                                'phi_deg': phi,
                                'pair': [first, second],
                                'centerline_distance_mm': distance,
                            })
                        if margin <= 0.0:
                            collisions += 1
    worst = min(
        worst_candidates,
        key=lambda item: (item['ratio'], item['phi_deg'], item['theta_deg'], tuple(item['pair'])),
    )
    analytic_centerline = (min(RATIOS) - 1.0) * UNIT_MM * math.sin(math.radians(SWEEP_PHI_MIN_DEG))
    analytic_margin = analytic_centerline - 2.0 * LINK_BOSS_RADIUS_MM
    return {
        'sample_count': samples,
        'theta_step_deg': 15.0,
        'phi_sample_count': 41,
        'phi_min_deg': SWEEP_PHI_MIN_DEG,
        'phi_max_deg': SWEEP_PHI_MAX_DEG,
        'link_width_mm': 2.0 * LINK_BOSS_RADIUS_MM,
        'unintended_collision_count': collisions,
        'min_same_height_planar_margin_mm': min_planar_margin,
        'worst_same_height_case': worst,
        'worst_case_tie_break': 'canonical lowest ratio, phi, theta, and link-pair key among numerically tied minimum-margin poses',
        'min_vertical_gap_for_separated_pairs_mm': min_vertical_gap,
        'analytic_parallel_centerline_mm': analytic_centerline,
        'analytic_parallel_margin_mm': analytic_margin,
        'adjacent_joint_pairs_are_intentional_interfaces': True,
    }


def kinematic_audit():
    samples = 0
    max_cross = 0.0
    max_ratio_error = 0.0
    max_closure_error = 0.0
    for ratio in RATIOS:
        for theta_index in range(24):
            theta = theta_index * 15.0
            for phi_index in range(17):
                phi = SWEEP_PHI_MIN_DEG + (SWEEP_PHI_MAX_DEG - SWEEP_PHI_MIN_DEG) * phi_index / 16.0
                pose = pantograph_pose(theta, phi, ratio)
                samples += 1
                max_cross = max(max_cross, abs(cross2(pose['P'], pose['Q'])))
                op = vec_norm(pose['P'])
                oq = vec_norm(pose['Q'])
                max_ratio_error = max(max_ratio_error, abs(oq / op - ratio))
                closure = [
                    abs(distance_2d(pose['O'], pose['A']) - UNIT_MM),
                    abs(distance_2d(pose['O'], pose['C']) - ratio * UNIT_MM),
                    abs(distance_2d(pose['C'], pose['B']) - UNIT_MM),
                    abs(distance_2d(pose['C'], pose['Q']) - ratio * UNIT_MM),
                    abs(distance_2d(pose['A'], pose['P']) - UNIT_MM),
                    abs(distance_2d(pose['B'], pose['P']) - (ratio - 1.0) * UNIT_MM),
                ]
                max_closure_error = max(max_closure_error, max(closure))
    return {
        'sample_count': samples,
        'max_abs_opq_cross_mm2': max_cross,
        'max_abs_ratio_error': max_ratio_error,
        'max_abs_link_closure_error_mm': max_closure_error,
        'cross_tolerance_mm2': 1.0e-9,
        'ratio_tolerance': 1.0e-12,
        'closure_tolerance_mm': 1.0e-12,
    }


def ratio_hole_map():
    result = {}
    for ratio in RATIOS:
        long_hole = UNIT_MM * ratio
        adjustable_end = UNIT_MM * (ratio - 1.0)
        result[str(ratio)] = {
            'link1_O_to_C': {'O_x_mm': 0.0, 'A_x_mm': UNIT_MM, 'C_x_mm': long_hole},
            'link2_C_to_Q': {'C_x_mm': 0.0, 'B_x_mm': UNIT_MM, 'Q_x_mm': long_hole},
            'link3_A_to_P': {'A_x_mm': 0.0, 'P_x_mm': UNIT_MM},
            'link4_B_to_P': {'B_x_mm': 0.0, 'P_x_mm': adjustable_end},
            'enlargement_ratio': float(ratio),
        }
    return result


def generate():
    kin_audit = kinematic_audit()
    if not kin_audit['max_abs_opq_cross_mm2'] < kin_audit['cross_tolerance_mm2']:
        raise AssertionError('collinearity residual exceeds tolerance')
    if not kin_audit['max_abs_ratio_error'] < kin_audit['ratio_tolerance']:
        raise AssertionError('ratio residual exceeds tolerance')
    if not kin_audit['max_abs_link_closure_error_mm'] < kin_audit['closure_tolerance_mm']:
        raise AssertionError('link closure residual exceeds tolerance')
    collision = collision_audit()
    if collision['unintended_collision_count'] != 0:
        raise AssertionError('collision sweep found an unintended collision')
    if collision['min_same_height_planar_margin_mm'] <= 0.0:
        raise AssertionError('same-height parallel-link clearance is non-positive')

    link_triangles, link_metadata = build_link_plate()
    anchor_triangles, anchor_metadata = build_anchor_foot()
    pin_triangles, pin_metadata = build_pivot_pins()
    pin_seating = pin_seating_audit(pin_metadata)
    if not pin_seating['zero_tip_collision_verified']:
        raise AssertionError('snap-pin seating audit failed')
    collet_triangles, collet_metadata = build_collets()

    outputs = [
        ('pantograph_links.stl', link_triangles, 'PantographLab indexed 4-bar link print plate', link_metadata),
        ('pantograph_anchor_foot.stl', anchor_triangles, 'PantographLab anchor foot', anchor_metadata),
        ('pantograph_pivot_pins.stl', pin_triangles, 'PantographLab slotted snap-fit pivot pin set', pin_metadata),
        ('pantograph_collets.stl', collet_triangles, 'PantographLab stepped pencil and stylus collets', collet_metadata),
    ]
    stl_metadata = {}
    for filename, triangles, header, metadata in outputs:
        assert_manifold(triangles, filename)
        volume = mesh_volume(triangles)
        if volume <= 0.0:
            raise AssertionError(filename + ' has non-positive signed volume')
        bounds = bounds_of(triangles)
        span_x = bounds['x_mm'][1] - bounds['x_mm'][0]
        span_y = bounds['y_mm'][1] - bounds['y_mm'][0]
        if span_x > BED_LIMIT_X_MM or span_y > BED_LIMIT_Y_MM:
            raise AssertionError(filename + ' exceeds the 180 x 180 mm bed budget')
        count = write_binary_stl(ROOT / filename, triangles, header)
        stl_metadata[filename] = {
            'triangles': count,
            'bytes': 84 + count * 50,
            'signed_volume_mm3': volume,
            'bounds_mm': bounds,
            'span_xy_mm': [span_x, span_y],
        }

    dimensions = {
        'schema': 'pantograph-scaling-lab.dimensions.v2',
        'units': 'mm',
        'pantograph': {
            'unit_a_mm': UNIT_MM,
            'unit_b_mm': UNIT_MM,
            'ratios': list(RATIOS),
            'vector_proof': 'P = a*u + b*v and Q = k*a*u + k*b*v = k*P, so O, P, Q are collinear and OQ/OP = k',
            'ratio_hole_map': ratio_hole_map(),
            'kinematic_audit': kin_audit,
        },
        'pin_fit': {
            'pin_nominal_diameter_mm': PIN_NOMINAL_DIAMETER_MM,
            'specified_diametral_clearance_mm': PIN_DIAMETRAL_CLEARANCE_MM,
            'effective_radial_clearance_mm': PIN_RADIAL_CLEARANCE_MM,
            'ideal_bore_diameter_mm': IDEAL_BORE_DIAMETER_MM,
            'ideal_bore_radius_mm': IDEAL_BORE_RADIUS_MM,
            'bore_segments': BORE_SEGMENTS,
            'inscribed_bore_compensation_factor': INSCRIBED_BORE_COMPENSATION,
            'bore_polygon_circumradius_mm': BORE_POLYGON_RADIUS_MM,
            'bore_polygon_apothem_mm': BORE_POLYGON_RADIUS_MM * math.cos(math.pi / BORE_SEGMENTS),
        },
        'link_geometry': {
            'thickness_mm': LINK_THICKNESS_MM,
            'boss_radius_mm': LINK_BOSS_RADIUS_MM,
            'width_mm': 2.0 * LINK_BOSS_RADIUS_MM,
            'cap_segments_per_end': LINK_CAP_SEGMENTS,
            'minimum_structural_wall_mm': MIN_STRUCTURAL_WALL_MM,
            'radial_edge_wall_mm': LINK_BOSS_RADIUS_MM - IDEAL_BORE_RADIUS_MM,
            'zero_support_orientation': 'all links and the anchor foot lie flat; pins and collets stand upright',
        },
        'workspace': {
            'tracer_radius_min_mm': TRACER_WORKSPACE_MIN_RADIUS_MM,
            'tracer_radius_max_mm': TRACER_WORKSPACE_MAX_RADIUS_MM,
            'phi_min_deg': SWEEP_PHI_MIN_DEG,
            'phi_max_deg': SWEEP_PHI_MAX_DEG,
            'collision_audit': collision,
        },
        'link_layout': link_metadata['layout'],
        'indexed_link_geometry': link_metadata['link_geometry'],
        'anchor_foot': anchor_metadata,
        'pin_layout': pin_metadata['layout'],
        'pin_seating_audit': pin_seating,
        'collet_layout': collet_metadata['layout'],
        'stl_files': stl_metadata,
        'bed_limit_xy_mm': [BED_LIMIT_X_MM, BED_LIMIT_Y_MM],
        'print_settings': {
            'material': 'PETG is the suggested starting point for flexing snap pins; PLA is a reasonable starting point for rigid links',
            'layer_height_mm': 0.2,
            'first_layer_height_mm': 0.24,
            'nozzle_diameter_mm': 0.4,
            'perimeters': 4,
            'top_solid_layers': 5,
            'bottom_solid_layers': 4,
            'infill_percent': 40,
            'brim_mm': 3,
            'orientation': 'links and anchor foot flat; pins and collets upright on their lowest annular or flange faces',
            'supports': 'none in the modeled orientations',
        },
        'openscad_reference': {
            'file': 'pantograph_reference.scad',
            'role': 'human-readable parametric reference model; checked-in binary STLs are emitted by generate_pantograph.py',
        },
    }
    text = json.dumps(canonicalize_json(dimensions), indent=2, sort_keys=True) + '\n'
    (ROOT / 'dimensions.json').write_text(text, encoding='ascii')
    print('Generated PantographLab CAD artifacts:')
    for filename in sorted(stl_metadata):
        print('  %s: %d triangles, %d bytes, volume %.3f mm^3, span %.2f x %.2f mm' % (
            filename,
            stl_metadata[filename]['triangles'],
            stl_metadata[filename]['bytes'],
            stl_metadata[filename]['signed_volume_mm3'],
            stl_metadata[filename]['span_xy_mm'][0],
            stl_metadata[filename]['span_xy_mm'][1],
        ))
    print('  dimensions.json')
    print('  kinematic audit: cross %.17g mm^2, ratio error %.17g over %d samples' % (
        kin_audit['max_abs_opq_cross_mm2'], kin_audit['max_abs_ratio_error'], kin_audit['sample_count']))
    print('  collision audit: %d unintended collisions, minimum planar margin %.6f mm over %d samples' % (
        collision['unintended_collision_count'],
        collision['min_same_height_planar_margin_mm'],
        collision['sample_count'],
    ))


if __name__ == '__main__':
    generate()
