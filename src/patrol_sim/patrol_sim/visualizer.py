"""Lightweight RViz scene overlay: studio-shaded 3D walls, patrol waypoints, trail and incidents."""
from collections import deque
import math
from pathlib import Path
import yaml

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from patrol_interfaces.msg import Incident, MissionStatus, TaskRecord
from patrol_sim.geometry import WALLS
from patrol_sim.runtime import run_node
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

DEFAULT_WAYPOINTS = [
    (1.0, 1.0, 0.0),
    (7.0, 1.0, 1.57),
    (7.0, 7.0, 3.14),
    (1.0, 7.0, -1.57),
]
TERMINAL_KINDS = frozenset({
    'completed',
    'failed',
    'expired',
    'pending_cancelled',
    'rejected',
})


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def make_marker(frame, stamp, ns, marker_id, marker_type):
    m = Marker()
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.ns = ns
    m.id = marker_id
    m.type = marker_type
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def append_shaded_box(marker, x0, y0, z0, sx, sy, sz, face_colors):
    """Append an unlit, outward-CCW 5-face box with pre-baked studio architectural shading."""
    x1, y1, z1 = x0 + sx, y0 + sy, z0 + sz
    b0 = Point(x=x0, y=y0, z=z0)
    b1 = Point(x=x1, y=y0, z=z0)
    b2 = Point(x=x1, y=y1, z=z0)
    b3 = Point(x=x0, y=y1, z=z0)
    t0 = Point(x=x0, y=y0, z=z1)
    t1 = Point(x=x1, y=y0, z=z1)
    t2 = Point(x=x1, y=y1, z=z1)
    t3 = Point(x=x0, y=y1, z=z1)

    faces = (
        ('top', (t0, t1, t2, t0, t2, t3)),      # +Z
        ('south', (b0, b1, t1, b0, t1, t0)),    # -Y
        ('north', (b2, b3, t3, b2, t3, t2)),    # +Y
        ('west', (b3, b0, t0, b3, t0, t3)),     # -X
        ('east', (b1, b2, t2, b1, t2, t1)),     # +X
    )
    for key, verts in faces:
        col = face_colors[key]
        marker.points.extend(verts)
        marker.colors.extend([col] * 6)


def append_flat_disc(marker, cx, cy, radius, z, color, segments=8):
    """Append an upward-CCW disc used for rounded vector stroke caps and joints."""
    center = Point(x=cx, y=cy, z=z)
    ring = [
        Point(
            x=cx + radius * math.cos(2.0 * math.pi * i / segments),
            y=cy + radius * math.sin(2.0 * math.pi * i / segments),
            z=z,
        )
        for i in range(segments)
    ]
    for i in range(segments):
        marker.points.extend((center, ring[i], ring[(i + 1) % segments]))
        marker.colors.extend((color, color, color))


def append_flat_stroke(marker, p0, p1, thickness, z, color):
    """Append an upward-CCW flat vector line segment with exact width."""
    x0, y0 = p0
    x1, y1 = p1
    dx, dy = x1 - x0, y1 - y0
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return
    half_w = thickness * 0.5
    nx, ny = -(dy / dist) * half_w, (dx / dist) * half_w
    q0 = Point(x=x0 - nx, y=y0 - ny, z=z)
    q1 = Point(x=x1 - nx, y=y1 - ny, z=z)
    q2 = Point(x=x1 + nx, y=y1 + ny, z=z)
    q3 = Point(x=x0 + nx, y=y0 + ny, z=z)
    marker.points.extend((q0, q1, q2, q0, q2, q3))
    marker.colors.extend([color] * 6)


# Normalized vector stencil glyphs: (advance_width, tuple of polylines in [0..adv] x [0..1]).
VECTOR_GLYPHS = {
    'W': (0.92, (
        ((0.00, 1.00), (0.20, 0.00), (0.46, 0.62), (0.72, 0.00), (0.92, 1.00)),
    )),
    'P': (0.56, (
        ((0.00, 0.00), (0.00, 1.00)),
        ((0.00, 1.00), (0.35, 1.00), (0.50, 0.92), (0.56, 0.76), (0.50, 0.60), (0.35, 0.52), (0.00, 0.52)),
    )),
    '0': (0.56, (
        ((0.28, 1.00), (0.46, 0.92), (0.56, 0.70), (0.56, 0.30), (0.46, 0.08),
         (0.28, 0.00), (0.10, 0.08), (0.00, 0.30), (0.00, 0.70), (0.10, 0.92), (0.28, 1.00)),
    )),
    '1': (0.44, (
        ((0.06, 0.80), (0.24, 1.00), (0.24, 0.00)),
        ((0.04, 0.00), (0.44, 0.00)),
    )),
    '2': (0.56, (
        ((0.02, 0.78), (0.10, 0.94), (0.28, 1.00), (0.46, 0.94), (0.54, 0.78),
         (0.50, 0.58), (0.00, 0.00), (0.56, 0.00)),
    )),
    '3': (0.56, (
        ((0.04, 0.86), (0.16, 0.98), (0.34, 1.00), (0.48, 0.92), (0.54, 0.78), (0.46, 0.60), (0.24, 0.53)),
        ((0.24, 0.53), (0.48, 0.46), (0.56, 0.28), (0.48, 0.08), (0.32, 0.00), (0.12, 0.04), (0.02, 0.16)),
    )),
    '4': (0.58, (
        ((0.42, 1.00), (0.00, 0.32), (0.58, 0.32)),
        ((0.42, 1.00), (0.42, 0.00)),
    )),
    '5': (0.56, (
        ((0.52, 1.00), (0.06, 1.00), (0.04, 0.56), (0.32, 0.60), (0.50, 0.50),
         (0.56, 0.30), (0.48, 0.10), (0.28, 0.00), (0.08, 0.06), (0.00, 0.18)),
    )),
    '6': (0.56, (
        ((0.50, 0.88), (0.34, 1.00), (0.14, 0.92), (0.02, 0.66), (0.00, 0.30),
         (0.10, 0.08), (0.28, 0.00), (0.48, 0.08), (0.56, 0.28), (0.48, 0.48),
         (0.28, 0.56), (0.08, 0.46), (0.00, 0.30)),
    )),
    '7': (0.54, (
        ((0.00, 1.00), (0.54, 1.00), (0.18, 0.00)),
    )),
    '8': (0.56, (
        ((0.28, 0.53), (0.10, 0.60), (0.04, 0.78), (0.12, 0.94), (0.28, 1.00),
         (0.44, 0.94), (0.52, 0.78), (0.46, 0.60), (0.28, 0.53), (0.08, 0.44),
         (0.00, 0.26), (0.10, 0.06), (0.28, 0.00), (0.46, 0.06), (0.56, 0.26),
         (0.48, 0.44), (0.28, 0.53)),
    )),
    '9': (0.56, (
        ((0.06, 0.12), (0.22, 0.00), (0.42, 0.08), (0.54, 0.34), (0.56, 0.70),
         (0.46, 0.92), (0.28, 1.00), (0.08, 0.92), (0.00, 0.72), (0.08, 0.52),
         (0.28, 0.44), (0.48, 0.54), (0.56, 0.70)),
    )),
}


def append_vector_text(marker, text, cx, cy, z, height, thickness, color):
    """Append crisp rounded-cap vector floor text centered at (cx, cy, z)."""
    gap = 0.22
    glyphs = [VECTOR_GLYPHS[ch] for ch in text if ch in VECTOR_GLYPHS]
    if not glyphs:
        return
    total_norm_w = sum(adv for adv, _ in glyphs) + gap * (len(glyphs) - 1)
    cursor_x = cx - 0.5 * total_norm_w * height
    base_y = cy - 0.5 * height
    radius = thickness * 0.5

    for adv, polylines in glyphs:
        for poly in polylines:
            world_pts = [(cursor_x + px * height, base_y + py * height) for px, py in poly]
            for i in range(len(world_pts) - 1):
                append_flat_stroke(marker, world_pts[i], world_pts[i + 1], thickness, z, color)
            for px, py in world_pts:
                append_flat_disc(marker, px, py, radius, z, color)
        cursor_x += (adv + gap) * height


def load_waypoints(mission_file):
    if not mission_file:
        return list(DEFAULT_WAYPOINTS)
    try:
        data = yaml.safe_load(Path(mission_file).read_text(encoding='utf-8')) or {}
        params = data.get('mission_manager', {}).get('ros__parameters', {})
        flat = params.get('waypoints', [])
        if flat and len(flat) % 3 == 0:
            return [
                (float(flat[i]), float(flat[i + 1]), float(flat[i + 2]))
                for i in range(0, len(flat), 3)
            ]
    except Exception:
        pass
    return list(DEFAULT_WAYPOINTS)


def circle_points(cx, cy, radius, z, segments=36):
    pts = []
    for i in range(segments + 1):
        ang = 2.0 * math.pi * i / segments
        pts.append(Point(x=cx + radius * math.cos(ang), y=cy + radius * math.sin(ang), z=z))
    return pts


def dashed_segment_points(p0, p1, z, dash=0.22, gap=0.18):
    """Build point pairs for LINE_LIST dashed guide lines."""
    x0, y0 = p0
    x1, y1 = p1
    dist = math.hypot(x1 - x0, y1 - y0)
    if dist < 1e-6:
        return []
    ux, uy = (x1 - x0) / dist, (y1 - y0) / dist
    pts = []
    step = dash + gap
    pos = 0.0
    while pos < dist:
        end = min(pos + dash, dist)
        pts.append(Point(x=x0 + ux * pos, y=y0 + uy * pos, z=z))
        pts.append(Point(x=x0 + ux * end, y=y0 + uy * end, z=z))
        pos += step
    return pts


class SceneVisualizer(Node):
    """Publishes pure visual overlays for RViz without affecting simulation or Nav2."""

    def __init__(self):
        super().__init__('scene_visualizer')
        self.frame = str(self.declare_parameter('global_frame', 'map').value)
        mission_file = str(self.declare_parameter('mission_file', '').value)
        self.waypoints = load_waypoints(mission_file)

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.walls_pub = self.create_publisher(MarkerArray, 'patrol/walls', latched)
        self.mission_pub = self.create_publisher(MarkerArray, 'patrol/mission_markers', latched)
        self.trail_pub = self.create_publisher(NavPath, 'patrol/trail', latched)

        self.status = None
        self.incidents = {}  # confirmed active/pending id -> (x, y, priority)
        self.candidates = {}  # awaiting mission_manager accepted record
        self.accepted_ids = set()
        self.fallback_incident = None  # (id, x, y, priority) recovered from /plan or /odom
        self.robot_xy = None
        # Keep ~17.6 m (~3/4 lap) as a clean dynamic comet tail without multi-lap overlap.
        self.trail = deque(maxlen=220)
        self.last_trail_xy = None
        self.dirty = True
        self._patrol_loop_points = []
        if len(self.waypoints) >= 2:
            n = len(self.waypoints)
            for i in range(n):
                x0, y0, _ = self.waypoints[i]
                x1, y1, _ = self.waypoints[(i + 1) % n]
                self._patrol_loop_points.extend(
                    dashed_segment_points((x0, y0), (x1, y1), z=0.012)
                )

        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(NavPath, 'plan', self.on_plan, 10)
        self.create_subscription(MissionStatus, 'patrol/status', self.on_status, 10)
        self.create_subscription(Incident, 'patrol/incidents', self.on_incident, 50)
        self.create_subscription(TaskRecord, 'patrol/records', self.on_record, 100)

        self.publish_walls()
        self.publish_mission_markers()
        self.create_timer(0.2, self.on_timer)

    def publish_walls(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        clear_walls = make_marker(self.frame, stamp, '', 0, Marker.CUBE)
        clear_walls.action = Marker.DELETEALL
        arr.markers.append(clear_walls)

        # Single unlit TRIANGLE_LIST with pre-baked studio directional shading eliminates
        # pitch-black vertical faces under RViz's single camera headlight at every angle.
        mesh = make_marker(self.frame, stamp, 'walls', 1, Marker.TRIANGLE_LIST)
        mesh.scale.x = 1.0
        mesh.scale.y = 1.0
        mesh.scale.z = 1.0
        mesh.color = rgba(1.0, 1.0, 1.0, 1.0)

        outer_body = {
            'top': rgba(0.50, 0.59, 0.69, 1.0),
            'south': rgba(0.35, 0.43, 0.53, 1.0),
            'east': rgba(0.30, 0.38, 0.48, 1.0),
            'north': rgba(0.27, 0.34, 0.44, 1.0),
            'west': rgba(0.23, 0.30, 0.39, 1.0),
        }
        outer_cap = {
            'top': rgba(0.56, 0.65, 0.75, 1.0),
            'south': rgba(0.44, 0.53, 0.63, 1.0),
            'east': rgba(0.40, 0.48, 0.58, 1.0),
            'north': rgba(0.37, 0.45, 0.55, 1.0),
            'west': rgba(0.34, 0.42, 0.52, 1.0),
        }
        partition_body = {
            'top': rgba(0.55, 0.65, 0.76, 1.0),
            'south': rgba(0.38, 0.47, 0.58, 1.0),
            'east': rgba(0.33, 0.41, 0.52, 1.0),
            'north': rgba(0.29, 0.37, 0.47, 1.0),
            'west': rgba(0.25, 0.33, 0.43, 1.0),
        }
        partition_cap = {
            'top': rgba(0.61, 0.71, 0.82, 1.0),
            'south': rgba(0.48, 0.58, 0.69, 1.0),
            'east': rgba(0.43, 0.52, 0.63, 1.0),
            'north': rgba(0.40, 0.49, 0.60, 1.0),
            'west': rgba(0.36, 0.45, 0.56, 1.0),
        }
        block_body = {
            'top': rgba(0.46, 0.63, 0.73, 1.0),
            'south': rgba(0.33, 0.45, 0.56, 1.0),
            'east': rgba(0.28, 0.39, 0.49, 1.0),
            'north': rgba(0.25, 0.35, 0.45, 1.0),
            'west': rgba(0.22, 0.31, 0.41, 1.0),
        }
        block_cap = {
            'top': rgba(0.52, 0.70, 0.80, 1.0),
            'south': rgba(0.41, 0.56, 0.66, 1.0),
            'east': rgba(0.37, 0.51, 0.61, 1.0),
            'north': rgba(0.34, 0.47, 0.57, 1.0),
            'west': rgba(0.31, 0.43, 0.53, 1.0),
        }

        cap_h = 0.022
        for a, b, w, h in WALLS:
            is_outer = a <= 0.01 or b <= 0.01 or (a + w) >= 7.99 or (b + h) >= 7.99
            # Trim west/east perimeter segments so corners meet flush without z-fighting.
            x0, y0, sx, sy = a, b, w, h
            if is_outer and sx < 0.25 and sy > 7.5:
                y0 += 0.15
                sy -= 0.30

            if is_outer:
                height, body_c, cap_c = 0.32, outer_body, outer_cap
            elif min(sx, sy) <= 0.25:
                height, body_c, cap_c = 0.52, partition_body, partition_cap
            else:
                height, body_c, cap_c = 0.44, block_body, block_cap

            append_shaded_box(mesh, x0, y0, 0.0, sx, sy, height, body_c)
            append_shaded_box(mesh, x0, y0, height, sx, sy, cap_h, cap_c)

        arr.markers.append(mesh)
        self.walls_pub.publish(arr)

    def active_incident_id(self):
        if self.status is None:
            return ''
        aid = self.status.active_id
        if aid and not aid.startswith('patrol/'):
            return aid
        return ''

    def on_odom(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        self.robot_xy = (x, y)
        aid = self.active_incident_id()
        if (
            aid
            and aid not in self.incidents
            and self.status is not None
            and self.status.state == 'HANDLING_EVENT'
            and (self.fallback_incident is None or self.fallback_incident[0] != aid)
        ):
            self.fallback_incident = (aid, x, y, int(self.status.active_priority))
            self.dirty = True
        if self.last_trail_xy is not None:
            dx = x - self.last_trail_xy[0]
            dy = y - self.last_trail_xy[1]
            if dx * dx + dy * dy < 0.08 * 0.08:
                return
        self.last_trail_xy = (x, y)

        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = msg.header.stamp
        pose.pose = msg.pose.pose
        self.trail.append(pose)

        path = NavPath()
        path.header.frame_id = self.frame
        path.header.stamp = msg.header.stamp
        path.poses = list(self.trail)
        self.trail_pub.publish(path)

    def on_plan(self, msg):
        if self.status is None or self.status.state != 'RESPONDING':
            return
        aid = self.active_incident_id()
        if not aid or aid in self.incidents or not msg.poses:
            return
        if msg.header.frame_id and msg.header.frame_id != self.frame:
            return
        goal = msg.poses[-1].pose.position
        gx, gy = float(goal.x), float(goal.y)
        if not (math.isfinite(gx) and math.isfinite(gy)):
            return
        prio = int(self.status.active_priority)
        if self.fallback_incident is None or self.fallback_incident[0] != aid:
            self.fallback_incident = (aid, gx, gy, prio)
            self.dirty = True
        else:
            _, px, py, pp = self.fallback_incident
            if math.hypot(gx - px, gy - py) > 0.05 or prio != pp:
                self.fallback_incident = (aid, gx, gy, prio)
                self.dirty = True

    def on_status(self, msg):
        prev = self.status
        self.status = msg
        aid = self.active_incident_id()
        if self.fallback_incident is not None and self.fallback_incident[0] != aid:
            self.fallback_incident = None
            self.dirty = True
        if (
            aid
            and aid not in self.incidents
            and msg.state == 'HANDLING_EVENT'
            and self.robot_xy is not None
            and (self.fallback_incident is None or self.fallback_incident[0] != aid)
        ):
            self.fallback_incident = (aid, self.robot_xy[0], self.robot_xy[1], int(msg.active_priority))
            self.dirty = True
        if (
            prev is None
            or prev.state != msg.state
            or prev.active_id != msg.active_id
            or prev.active_priority != msg.active_priority
            or prev.patrol_index != msg.patrol_index
            or prev.paused != msg.paused
            or prev.fault != msg.fault
        ):
            self.dirty = True

    def on_incident(self, msg):
        if msg.target.header.frame_id != self.frame:
            return
        x = msg.target.pose.position.x
        y = msg.target.pose.position.y
        if not (math.isfinite(x) and math.isfinite(y) and msg.id):
            return
        # Never let a duplicate/replayed message overwrite an already accepted incident.
        if msg.id in self.incidents:
            return
        entry = (x, y, int(msg.priority))
        if msg.id in self.accepted_ids:
            self.incidents[msg.id] = entry
            if self.fallback_incident is not None and self.fallback_incident[0] == msg.id:
                self.fallback_incident = None
            self.dirty = True
        else:
            if len(self.candidates) >= 256:
                self.candidates.pop(next(iter(self.candidates)))
            self.candidates[msg.id] = entry

    def on_record(self, msg):
        if msg.kind == 'accepted':
            self.accepted_ids.add(msg.task_id)
            if msg.task_id in self.candidates and msg.task_id not in self.incidents:
                self.incidents[msg.task_id] = self.candidates.pop(msg.task_id)
                if self.fallback_incident is not None and self.fallback_incident[0] == msg.task_id:
                    self.fallback_incident = None
                self.dirty = True
        elif msg.kind in ('duplicate', 'rejected'):
            self.candidates.pop(msg.task_id, None)
        elif msg.kind in TERMINAL_KINDS:
            self.candidates.pop(msg.task_id, None)
            self.accepted_ids.discard(msg.task_id)
            if msg.task_id in self.incidents:
                del self.incidents[msg.task_id]
                self.dirty = True
            if self.fallback_incident is not None and self.fallback_incident[0] == msg.task_id:
                self.fallback_incident = None
                self.dirty = True

    def on_timer(self):
        if self.dirty:
            self.publish_mission_markers()
            self.dirty = False

    def active_waypoint_index(self):
        if self.status is None:
            return 0
        aid = self.status.active_id
        if aid.startswith('patrol/'):
            try:
                return int(aid.split('/', 1)[1])
            except ValueError:
                return int(self.status.patrol_index)
        if aid:
            return -1  # Handling an incident instead of a patrol waypoint
        return int(self.status.patrol_index)

    def publish_mission_markers(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        # Clear previous mission overlay atomically before re-populating all namespaces.
        clear_all = make_marker(self.frame, stamp, '', 0, Marker.CUBE)
        clear_all.action = Marker.DELETEALL
        arr.markers.append(clear_all)

        # 1. Dashed patrol circuit guide (distinct from solid cyan traveled trail)
        if self._patrol_loop_points:
            loop = make_marker(self.frame, stamp, 'patrol_loop', 0, Marker.LINE_LIST)
            loop.scale.x = 0.020
            loop.color = rgba(0.38, 0.48, 0.60, 0.55)
            loop.points = self._patrol_loop_points
            arr.markers.append(loop)

        # Compute centroid so each WP label offsets cleanly inward onto open floor,
        # never colliding with the pad, heading arrow, outer wall or arriving robot.
        if self.waypoints:
            cx = sum(p[0] for p in self.waypoints) / len(self.waypoints)
            cy = sum(p[1] for p in self.waypoints) / len(self.waypoints)
        else:
            cx, cy = 4.0, 4.0

        # 2. Waypoint pads, rings, heading micro-arrows and razor-sharp vector floor labels
        active_idx = self.active_waypoint_index()
        state = self.status.state if self.status is not None else 'WAITING'
        labels_mesh = make_marker(self.frame, stamp, 'wp_labels', 0, Marker.TRIANGLE_LIST)
        labels_mesh.scale.x = 1.0
        labels_mesh.scale.y = 1.0
        labels_mesh.scale.z = 1.0
        labels_mesh.color = rgba(1.0, 1.0, 1.0, 1.0)

        mid = 0
        for idx, (x, y, yaw) in enumerate(self.waypoints):
            is_active = idx == active_idx
            is_dwelling = is_active and state == 'DWELLING'

            if is_dwelling:
                ring_color = rgba(0.95, 0.60, 0.04, 1.0)
                pad_color = rgba(0.95, 0.60, 0.04, 1.0)
                text_color = rgba(0.84, 0.44, 0.00, 1.0)
                ring_radius = 0.34
                ring_width = 0.036
            elif is_active:
                ring_color = rgba(0.04, 0.78, 0.48, 1.0)
                pad_color = rgba(0.04, 0.78, 0.48, 1.0)
                text_color = rgba(0.00, 0.52, 0.34, 1.0)
                ring_radius = 0.32
                ring_width = 0.034
            else:
                ring_color = rgba(0.24, 0.56, 0.84, 0.85)
                pad_color = rgba(0.24, 0.56, 0.84, 1.0)
                text_color = rgba(0.14, 0.21, 0.32, 1.0)
                ring_radius = 0.25
                ring_width = 0.024

            ring = make_marker(self.frame, stamp, 'waypoints', mid, Marker.LINE_STRIP)
            mid += 1
            ring.scale.x = ring_width
            ring.color = ring_color
            ring.points = circle_points(x, y, ring_radius, 0.018)
            arr.markers.append(ring)

            if is_dwelling:
                # Concentric outer halo cleanly indicates dwelling without stretched bitmap text.
                halo = make_marker(self.frame, stamp, 'waypoints', mid, Marker.LINE_STRIP)
                mid += 1
                halo.scale.x = 0.022
                halo.color = rgba(0.98, 0.70, 0.14, 0.85)
                halo.points = circle_points(x, y, 0.43, 0.018)
                arr.markers.append(halo)

            pad = make_marker(self.frame, stamp, 'waypoints', mid, Marker.CYLINDER)
            mid += 1
            pad.pose.position.x = x
            pad.pose.position.y = y
            pad.pose.position.z = 0.008
            pad.scale.x = 0.15
            pad.scale.y = 0.15
            pad.scale.z = 0.012
            pad.color = pad_color
            arr.markers.append(pad)

            arrow = make_marker(self.frame, stamp, 'waypoints', mid, Marker.ARROW)
            mid += 1
            arrow.scale.x = 0.022
            arrow.scale.y = 0.052
            arrow.scale.z = 0.055
            arrow.color = ring_color
            arrow.points = [
                Point(x=x, y=y, z=0.024),
                Point(x=x + 0.27 * math.cos(yaw), y=y + 0.27 * math.sin(yaw), z=0.024),
            ]
            arr.markers.append(arrow)

            sx = 1.0 if cx >= x else -1.0
            sy = 1.0 if cy >= y else -1.0
            lx = x + sx * 0.62
            ly = y + sy * 0.44
            append_vector_text(
                labels_mesh,
                f'WP{idx + 1}',
                lx,
                ly,
                z=0.017,
                height=0.22,
                thickness=0.028,
                color=text_color,
            )

        if labels_mesh.points:
            arr.markers.append(labels_mesh)

        # 3. Active / pending incident alarm beacons
        inc_id = 1
        active_inc_id = self.active_incident_id()
        visible_incidents = dict(self.incidents)
        if (
            active_inc_id
            and active_inc_id not in visible_incidents
            and self.fallback_incident is not None
            and self.fallback_incident[0] == active_inc_id
        ):
            _, fx, fy, fprio = self.fallback_incident
            visible_incidents[active_inc_id] = (fx, fy, fprio)

        for task_id, (ix, iy, prio) in sorted(visible_incidents.items()):
            is_cur = task_id == active_inc_id
            is_handling = is_cur and state == 'HANDLING_EVENT'
            pillar_c = rgba(0.95, 0.20, 0.20, 1.0) if is_cur else rgba(0.96, 0.54, 0.14, 1.0)
            ring_c = rgba(0.98, 0.22, 0.22, 1.0) if is_cur else rgba(0.98, 0.62, 0.16, 1.0)
            label_c = rgba(0.95, 0.18, 0.18, 1.0) if is_cur else rgba(0.92, 0.46, 0.06, 1.0)

            pillar = make_marker(self.frame, stamp, 'incidents', inc_id, Marker.CYLINDER)
            inc_id += 1
            pillar.pose.position.x = ix
            pillar.pose.position.y = iy
            pillar.pose.position.z = 0.30
            pillar.scale.x = 0.20
            pillar.scale.y = 0.20
            pillar.scale.z = 0.60
            pillar.color = pillar_c
            arr.markers.append(pillar)

            iring = make_marker(self.frame, stamp, 'incidents', inc_id, Marker.LINE_STRIP)
            inc_id += 1
            iring.scale.x = 0.04
            iring.color = ring_c
            iring.points = circle_points(ix, iy, 0.36, 0.024)
            arr.markers.append(iring)

            if is_handling:
                ihalo = make_marker(self.frame, stamp, 'incidents', inc_id, Marker.LINE_STRIP)
                inc_id += 1
                ihalo.scale.x = 0.024
                ihalo.color = rgba(0.98, 0.45, 0.20, 0.85)
                ihalo.points = circle_points(ix, iy, 0.47, 0.024)
                arr.markers.append(ihalo)

            # Avoid spaces in TEXT_VIEW_FACING: RViz2 Humble MovableText renders spaces
            # at an unscaled ~1.2 m world width when scale.z is small.
            safe_id = '_'.join(task_id.split()) or 'alarm'
            ilabel = make_marker(self.frame, stamp, 'incidents', inc_id, Marker.TEXT_VIEW_FACING)
            inc_id += 1
            ilabel.pose.position.x = ix
            ilabel.pose.position.y = iy
            ilabel.pose.position.z = 1.02
            ilabel.scale.z = 0.20
            ilabel.color = label_c
            ilabel.text = f'{safe_id}[P{prio}]'
            arr.markers.append(ilabel)

        self.mission_pub.publish(arr)


def main():
    run_node(SceneVisualizer)
