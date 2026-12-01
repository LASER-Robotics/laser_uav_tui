import curses
import datetime
import time
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy

try:
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState, GetState
    HAS_LIFECYCLE_MSGS = True
    LIFECYCLE_TRANSITIONS = {
        'configure': Transition.TRANSITION_CONFIGURE,
        'activate': Transition.TRANSITION_ACTIVATE,
        'deactivate': Transition.TRANSITION_DEACTIVATE,
        'cleanup': Transition.TRANSITION_CLEANUP,
    }
except ImportError:
    Transition = None
    ChangeState = None
    GetState = None
    HAS_LIFECYCLE_MSGS = False
    LIFECYCLE_TRANSITIONS = {}


IGNORED_TOPICS = {
    '/rosout',
    '/parameter_events',
    '/clock',
    '/tf',
    '/tf_static',
}

IGNORED_TOPIC_SUFFIXES = (
    '/transition_event',
)

IGNORED_NODE_PREFIXES = (
    '_ros2cli',
    'ros2cli',
    'launch_ros',
    'transform_listener_impl',
)

IGNORED_NODE_NAMES = {
    'laser_uav_tui',
    '_NODE_NAME_UNKNOWN_',
}

# Flight-critical lifecycle nodes that must never be deactivated or cleaned up from the TUI.
PROTECTED_LIFECYCLE_NODES = {
    'control_manager',
    'estimation_manager',
    'px4_api',
    'ap_api',
}

PROTECTED_LIFECYCLE_ACTIONS = {
    'deactivate',
    'cleanup',
}


def is_lifecycle_action_blocked(node_name_or_full: str, action: str) -> bool:
    """Return True if a lifecycle transition is safety-locked for flight-critical nodes."""
    short = (node_name_or_full or '').rsplit('/', 1)[-1]
    return short in PROTECTED_LIFECYCLE_NODES and (action or '').lower() in PROTECTED_LIFECYCLE_ACTIONS

# Hints to order common UAV pipeline stages left-to-right when cycles exist.
STAGE_HINTS = (
    (('px4_dds', 'fmu_dds', 'bare_dds', 'mavlink', 'gazebo', 'bridge', 'driver', 'camera', 'lidar', 'gps', 'sensor'), 0),
    (('px4_api', 'ap_api', 'hw_api', 'imu_filter'), 1),
    (('vins', 'ov_msckf', 'fast_lio', 'laser_mapping', 'slam', 'estimation', 'estimator', 'state_est', 'ekf', 'ukf'), 2),
    (('mapping', 'map', 'octomap', 'voxblox', 'perception', 'detect', 'plan', 'traj', 'nav', 'mission', 'autostart'), 3),
    (('control', 'controller', 'track'), 4),
)


@dataclass
class TopicLink:
    topic: str
    qos_ok: bool = True
    qos_reason: str = ""
    full_topic: str = ""
    msg_type: str = ""


@dataclass
class GraphNodeInfo:
    full_name: str
    name: str
    namespace: str
    is_lifecycle: bool = False
    can_change_state: bool = False
    lifecycle_state: str = "RUN"  # ACTIVE, INACT, UNCONF, FINAL, TRANS, NO_RSP, RUN
    in_degree: int = 0
    out_degree: int = 0
    qos_errors: int = 0
    unpaired_pubs: List[str] = field(default_factory=list)
    unpaired_subs: List[str] = field(default_factory=list)
    in_topics: List[Tuple[str, str, bool, str]] = field(default_factory=list)
    out_topics: List[Tuple[str, str, bool, str]] = field(default_factory=list)

    @property
    def health(self) -> str:
        """Return one of: 'error', 'warn', 'ok'."""
        if self.qos_errors > 0:
            return 'error'
        if self.lifecycle_state in ('UNCONF', 'FINAL', 'NO_RSP', 'ERR'):
            return 'error'
        if self.lifecycle_state in ('INACT', 'INACTIVE', 'TRANS', 'WAIT'):
            return 'warn'
        if self.in_degree == 0 and self.out_degree == 0:
            return 'warn'
        return 'ok'


@dataclass
class GraphEdgeInfo:
    src: str
    dst: str
    topics: List[TopicLink] = field(default_factory=list)

    @property
    def qos_ok(self) -> bool:
        return all(t.qos_ok for t in self.topics)

    @property
    def primary_label(self) -> str:
        if not self.topics:
            return ""
        name = self.topics[0].topic.rsplit('/', 1)[-1]
        if len(self.topics) > 1:
            return f"{name}+{len(self.topics) - 1}"
        return name


@dataclass
class GraphSnapshot:
    scope_label: str = "ALL"
    nodes: Dict[str, GraphNodeInfo] = field(default_factory=dict)
    edges: Dict[Tuple[str, str], GraphEdgeInfo] = field(default_factory=dict)
    timestamp: float = 0.0


def _full_node_name(namespace: str, name: str) -> str:
    ns = (namespace or '/').rstrip('/')
    if not ns:
        return f"/{name.lstrip('/')}"
    return f"{ns}/{name.lstrip('/')}"


def _short_topic_name(topic: str, scope_prefix: Optional[str]) -> str:
    if scope_prefix and topic.startswith(scope_prefix + '/'):
        return topic[len(scope_prefix) + 1:]
    return topic.lstrip('/')


def _truncate(text: str, max_len: int) -> str:
    if max_len <= 0:
        return ""
    if len(text) <= max_len:
        return text
    if max_len <= 2:
        return text[:max_len]
    return text[: max_len - 2] + ".."


def check_qos_compatible(pub_qos, sub_qos) -> Tuple[bool, str]:
    """Check ROS 2 RxO QoS compatibility between offered (pub) and requested (sub)."""
    reasons = []
    if (
        pub_qos.reliability == QoSReliabilityPolicy.BEST_EFFORT
        and sub_qos.reliability == QoSReliabilityPolicy.RELIABLE
    ):
        reasons.append("Rel:BE!=REL")
    if (
        pub_qos.durability == QoSDurabilityPolicy.VOLATILE
        and sub_qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
    ):
        reasons.append("Dur:VOL!=TL")
    if reasons:
        return False, ",".join(reasons)
    return True, ""


def _lifecycle_label(state_label: str) -> str:
    s = (state_label or "").lower()
    if s == 'active':
        return 'ACTIVE'
    if s == 'inactive':
        return 'INACT'
    if s == 'unconfigured':
        return 'UNCONF'
    if s == 'finalized':
        return 'FINAL'
    if s in ('configuring', 'activating', 'deactivating', 'cleaningup', 'shuttingdown'):
        return 'TRANS'
    if s == 'errorprocessing':
        return 'ERR'
    return s.upper()[:6] if s else 'WAIT'


class GraphMonitor:
    """Non-blocking ROS 2 communication graph, QoS, and lifecycle monitor."""

    def __init__(self, ros_node, on_lifecycle_updated=None):
        self.node = ros_node
        self.on_lifecycle_updated = on_lifecycle_updated
        self.snapshot = GraphSnapshot()
        self._lifecycle_clients = {}
        self._change_state_clients = {}
        self._change_state_services: Dict[str, str] = {}
        self._lifecycle_states: Dict[str, str] = {}
        self._lifecycle_pending: Dict[str, float] = {}
        self._lifecycle_last_query: Dict[str, float] = {}

    def _is_ignored_node(self, name: str) -> bool:
        if not name or name in IGNORED_NODE_NAMES:
            return True
        return any(name.startswith(p) for p in IGNORED_NODE_PREFIXES)

    def _is_ignored_topic(self, topic: str) -> bool:
        if topic in IGNORED_TOPICS:
            return True
        return any(topic.endswith(suf) for suf in IGNORED_TOPIC_SUFFIXES)

    def _poll_lifecycle_states(self, lifecycle_services: Dict[str, str]):
        if not HAS_LIFECYCLE_MSGS:
            return
        now = time.time()

        stale = [k for k in self._lifecycle_clients if k not in lifecycle_services]
        for full_name in stale:
            try:
                self.node.destroy_client(self._lifecycle_clients.pop(full_name))
            except Exception:
                pass
            self._lifecycle_states.pop(full_name, None)
            self._lifecycle_pending.pop(full_name, None)
            self._lifecycle_last_query.pop(full_name, None)

        for full_name, srv_name in lifecycle_services.items():
            if full_name not in self._lifecycle_clients:
                try:
                    self._lifecycle_clients[full_name] = self.node.create_client(GetState, srv_name)
                    self._lifecycle_states[full_name] = 'WAIT'
                except Exception:
                    continue

            pending_since = self._lifecycle_pending.get(full_name)
            if pending_since is not None:
                if now - pending_since > 3.5:
                    self._lifecycle_states[full_name] = 'NO_RSP'
                    self._lifecycle_pending.pop(full_name, None)
                continue

            last_q = self._lifecycle_last_query.get(full_name, 0.0)
            if now - last_q < 2.0:
                continue

            client = self._lifecycle_clients[full_name]
            if not client.service_is_ready():
                continue

            try:
                self._lifecycle_pending[full_name] = now
                self._lifecycle_last_query[full_name] = now
                future = client.call_async(GetState.Request())
                future.add_done_callback(lambda fut, fn=full_name: self._on_lifecycle_reply(fn, fut))
            except Exception:
                self._lifecycle_pending.pop(full_name, None)

    def _on_lifecycle_reply(self, full_name: str, future):
        self._lifecycle_pending.pop(full_name, None)
        try:
            resp = future.result()
            if resp is not None and hasattr(resp, 'current_state'):
                new_label = _lifecycle_label(resp.current_state.label)
                self._lifecycle_states[full_name] = new_label
                if full_name in self.snapshot.nodes:
                    self.snapshot.nodes[full_name].lifecycle_state = new_label
                    if self.on_lifecycle_updated:
                        self.on_lifecycle_updated(self.snapshot)
        except Exception:
            self._lifecycle_states[full_name] = 'NO_RSP'

    def request_lifecycle_transition(self, full_name: str, action: str, on_done=None):
        """Trigger an async Lifecycle ChangeState transition on a node (call from ROS thread)."""
        if is_lifecycle_action_blocked(full_name, action):
            node_short = full_name.rsplit('/', 1)[-1]
            if on_done:
                on_done(False, f"LOCKED: {node_short} cannot {action}")
            return
        if not HAS_LIFECYCLE_MSGS:
            if on_done:
                on_done(False, "lifecycle_msgs unavailable")
            return
        trans_id = LIFECYCLE_TRANSITIONS.get(action.lower())
        if trans_id is None:
            if on_done:
                on_done(False, f"Unknown transition: {action}")
            return
        srv_name = self._change_state_services.get(full_name)
        if not srv_name:
            if on_done:
                on_done(False, f"{full_name} has no change_state service")
            return
        if full_name not in self._change_state_clients:
            try:
                self._change_state_clients[full_name] = self.node.create_client(ChangeState, srv_name)
            except Exception as exc:
                if on_done:
                    on_done(False, f"Client error: {exc}")
                return
        client = self._change_state_clients[full_name]
        if not client.service_is_ready():
            if on_done:
                on_done(False, f"{srv_name} not ready")
            return
        try:
            req = ChangeState.Request()
            req.transition = Transition(id=trans_id)
            future = client.call_async(req)

            def _after(fut):
                try:
                    resp = fut.result()
                    ok = bool(resp and resp.success)
                except Exception as exc:
                    if on_done:
                        on_done(False, f"{action.upper()} error: {exc}")
                    return
                # Force immediate re-poll of GetState on next refresh
                self._lifecycle_last_query[full_name] = 0.0
                node_short = full_name.rsplit('/', 1)[-1]
                if on_done:
                    if ok:
                        on_done(True, f"{action.upper()} -> {node_short}: OK")
                    else:
                        on_done(False, f"{action.upper()} -> {node_short}: REJECTED")

            future.add_done_callback(_after)
        except Exception as exc:
            if on_done:
                on_done(False, f"{action.upper()} failed: {exc}")

    def refresh(self, uav_name: Optional[str] = None) -> GraphSnapshot:
        """Build a fresh GraphSnapshot scoped to uav_name (or all nodes if None)."""
        scope_prefix = f"/{uav_name.strip('/')}" if uav_name else None
        scope_label = uav_name.upper() if uav_name else "ALL NODES"

        raw_nodes = self.node.get_node_names_and_namespaces()
        all_nodes: Dict[str, Tuple[str, str]] = {}
        for name, ns in raw_nodes:
            if self._is_ignored_node(name):
                continue
            full = _full_node_name(ns, name)
            all_nodes[full] = (name, ns or '/')

        lifecycle_services: Dict[str, str] = {}
        change_state_services: Dict[str, str] = {}
        try:
            for srv_name, srv_types in self.node.get_service_names_and_types():
                if 'lifecycle_msgs/srv/GetState' in srv_types and srv_name.endswith('/get_state'):
                    node_full = srv_name[:-len('/get_state')]
                    if node_full in all_nodes:
                        lifecycle_services[node_full] = srv_name
                elif 'lifecycle_msgs/srv/ChangeState' in srv_types and srv_name.endswith('/change_state'):
                    node_full = srv_name[:-len('/change_state')]
                    if node_full in all_nodes:
                        change_state_services[node_full] = srv_name
        except Exception:
            pass

        self._change_state_services = change_state_services
        stale_cs = [k for k in self._change_state_clients if k not in change_state_services]
        for fn in stale_cs:
            try:
                self.node.destroy_client(self._change_state_clients.pop(fn))
            except Exception:
                pass

        self._poll_lifecycle_states(lifecycle_services)

        scoped_nodes: Set[str] = set()
        for full, (_, ns) in all_nodes.items():
            if scope_prefix is None:
                scoped_nodes.add(full)
            elif ns == scope_prefix or ns.startswith(scope_prefix + '/'):
                scoped_nodes.add(full)

        edges: Dict[Tuple[str, str], GraphEdgeInfo] = {}
        node_unpaired_pubs: Dict[str, List[str]] = defaultdict(list)
        node_unpaired_subs: Dict[str, List[str]] = defaultdict(list)
        connected_external: Set[str] = set()

        try:
            topics_and_types = self.node.get_topic_names_and_types()
        except Exception:
            topics_and_types = []

        for topic_name, _ in topics_and_types:
            if self._is_ignored_topic(topic_name):
                continue

            try:
                pubs = [
                    p for p in self.node.get_publishers_info_by_topic(topic_name)
                    if not self._is_ignored_node(p.node_name)
                ]
                subs = [
                    s for s in self.node.get_subscriptions_info_by_topic(topic_name)
                    if not self._is_ignored_node(s.node_name)
                ]
            except Exception:
                continue

            if not pubs and not subs:
                continue

            pub_fulls = [(_full_node_name(p.node_namespace, p.node_name), p) for p in pubs]
            sub_fulls = [(_full_node_name(s.node_namespace, s.node_name), s) for s in subs]

            if scope_prefix is not None:
                topic_in_scope = topic_name.startswith(scope_prefix + '/')
                any_node_in_scope = any(fn in scoped_nodes for fn, _ in pub_fulls) or any(
                    fn in scoped_nodes for fn, _ in sub_fulls
                )
                if not topic_in_scope and not any_node_in_scope:
                    continue

            short_t = _short_topic_name(topic_name, scope_prefix)

            if pub_fulls and not sub_fulls:
                for p_full, _ in pub_fulls:
                    if scope_prefix is None or p_full in scoped_nodes:
                        if short_t not in node_unpaired_pubs[p_full]:
                            node_unpaired_pubs[p_full].append(short_t)
                continue

            if sub_fulls and not pub_fulls:
                for s_full, _ in sub_fulls:
                    if scope_prefix is None or s_full in scoped_nodes:
                        if short_t not in node_unpaired_subs[s_full]:
                            node_unpaired_subs[s_full].append(short_t)
                continue

            for p_full, p_info in pub_fulls:
                for s_full, s_info in sub_fulls:
                    if p_full == s_full:
                        continue
                    if scope_prefix is not None:
                        if p_full not in scoped_nodes and s_full not in scoped_nodes:
                            continue
                        if p_full not in scoped_nodes:
                            connected_external.add(p_full)
                        if s_full not in scoped_nodes:
                            connected_external.add(s_full)

                    if p_info.topic_type != s_info.topic_type:
                        qos_ok, qos_reason = False, "TypeMismatch"
                    else:
                        qos_ok, qos_reason = check_qos_compatible(
                            p_info.qos_profile, s_info.qos_profile
                        )

                    key = (p_full, s_full)
                    if key not in edges:
                        edges[key] = GraphEdgeInfo(src=p_full, dst=s_full)
                    existing = next((t for t in edges[key].topics if t.topic == short_t), None)
                    if existing is None:
                        edges[key].topics.append(
                            TopicLink(short_t, qos_ok, qos_reason, full_topic=topic_name, msg_type=p_info.topic_type)
                        )
                    elif not qos_ok and existing.qos_ok:
                        existing.qos_ok = False
                        existing.qos_reason = qos_reason

        final_node_keys = scoped_nodes | connected_external
        if not final_node_keys and all_nodes:
            final_node_keys = set(all_nodes.keys())

        nodes_map: Dict[str, GraphNodeInfo] = {}
        for full in sorted(final_node_keys):
            if full in all_nodes:
                name, ns = all_nodes[full]
            else:
                parts = full.rsplit('/', 1)
                ns = parts[0] or '/'
                name = parts[-1]
            if name == '_CREATED_BY_BARE_DDS_APP_':
                has_fmu = any(
                    'fmu/' in t.topic
                    for (s, d), e in edges.items()
                    if full in (s, d)
                    for t in e.topics
                )
                name = 'px4_dds' if has_fmu else 'bare_dds'
            is_lc = full in lifecycle_services
            can_cs = full in change_state_services
            lc_state = self._lifecycle_states.get(full, 'WAIT') if is_lc else 'RUN'
            nodes_map[full] = GraphNodeInfo(
                full_name=full,
                name=name,
                namespace=ns,
                is_lifecycle=is_lc,
                can_change_state=can_cs,
                lifecycle_state=lc_state,
                unpaired_pubs=sorted(node_unpaired_pubs.get(full, [])),
                unpaired_subs=sorted(node_unpaired_subs.get(full, [])),
            )

        for (src, dst), edge in edges.items():
            if src in nodes_map and dst in nodes_map:
                nodes_map[src].out_degree += 1
                nodes_map[dst].in_degree += 1
                for t in edge.topics:
                    nodes_map[src].out_topics.append(
                        (nodes_map[dst].name, t.topic, t.qos_ok, t.qos_reason)
                    )
                    nodes_map[dst].in_topics.append(
                        (nodes_map[src].name, t.topic, t.qos_ok, t.qos_reason)
                    )
                    if not t.qos_ok:
                        nodes_map[src].qos_errors += 1
                        nodes_map[dst].qos_errors += 1

        self.snapshot = GraphSnapshot(
            scope_label=scope_label,
            nodes=nodes_map,
            edges=edges,
            timestamp=time.time(),
        )
        return self.snapshot


# ---------------------------------------------------------------------------
# 2D ASCII Graph Layout & Canvas Renderer (rqt_graph style, 1-cell safe)
# ---------------------------------------------------------------------------

_BIT_U = 1
_BIT_R = 2
_BIT_D = 4
_BIT_L = 8

_MASK_TO_CHAR = {
    0: ' ',
    _BIT_U: '│',
    _BIT_D: '│',
    _BIT_U | _BIT_D: '│',
    _BIT_L: '─',
    _BIT_R: '─',
    _BIT_L | _BIT_R: '─',
    _BIT_D | _BIT_R: '┌',
    _BIT_D | _BIT_L: '┐',
    _BIT_U | _BIT_R: '└',
    _BIT_U | _BIT_L: '┘',
    _BIT_U | _BIT_D | _BIT_R: '├',
    _BIT_U | _BIT_D | _BIT_L: '┤',
    _BIT_L | _BIT_R | _BIT_D: '┬',
    _BIT_L | _BIT_R | _BIT_U: '┴',
    _BIT_U | _BIT_R | _BIT_D | _BIT_L: '┼',
}

_ARROW_CHARS = ('>', '<', '^', 'v')

# Distinct color pairs for topic wires (initialized by init_graph_color_pairs)
PAIR_WIRE_BLUE = 7
PAIR_WIRE_CYAN = 8
PAIR_WIRE_AMBER = 9
PAIR_WIRE_VIOLET = 10
PAIR_WIRE_MINT = 11
PAIR_WIRE_DIM = 12

WIRE_PALETTE = (
    PAIR_WIRE_BLUE,
    PAIR_WIRE_AMBER,
    PAIR_WIRE_VIOLET,
    PAIR_WIRE_CYAN,
    PAIR_WIRE_MINT,
)


def init_graph_color_pairs():
    """Initialize high-contrast color pairs for graph topic lines (256-color with 8-color fallback)."""
    if getattr(curses, 'COLORS', 0) >= 256:
        palette = {
            PAIR_WIRE_BLUE: 39,     # vivid sky blue
            PAIR_WIRE_CYAN: 51,     # bright aqua/cyan (focused IN)
            PAIR_WIRE_AMBER: 214,   # warm amber/orange (focused OUT)
            PAIR_WIRE_VIOLET: 177,  # bright violet (focused BI)
            PAIR_WIRE_MINT: 114,    # soft mint
            PAIR_WIRE_DIM: 242,     # muted gray (unfocused wires)
        }
    else:
        palette = {
            PAIR_WIRE_BLUE: curses.COLOR_BLUE,
            PAIR_WIRE_CYAN: curses.COLOR_CYAN,
            PAIR_WIRE_AMBER: curses.COLOR_YELLOW,
            PAIR_WIRE_VIOLET: curses.COLOR_MAGENTA,
            PAIR_WIRE_MINT: curses.COLOR_GREEN,
            PAIR_WIRE_DIM: curses.COLOR_WHITE,
        }
    for pair_id, color_id in palette.items():
        try:
            curses.init_pair(pair_id, color_id, -1)
        except curses.error:
            pass


class AsciiCanvas:
    """2D character + attribute buffer using strictly single-width glyphs."""

    def __init__(self, height: int, width: int):
        self.height = max(1, height)
        self.width = max(1, width)
        self.chars = [[' '] * self.width for _ in range(self.height)]
        self.attrs = [[0] * self.width for _ in range(self.height)]
        self.priorities = [[0] * self.width for _ in range(self.height)]
        self.line_masks = [[0] * self.width for _ in range(self.height)]
        self.locked = [[False] * self.width for _ in range(self.height)]

    def _in_bounds(self, y: int, x: int) -> bool:
        return 0 <= y < self.height and 0 <= x < self.width

    def put_text(self, y: int, x: int, text: str, attr: int = 0, priority: int = 10, lock: bool = False):
        if y < 0 or y >= self.height:
            return
        for i, ch in enumerate(text):
            cx = x + i
            if 0 <= cx < self.width:
                if self.locked[y][cx] and priority < self.priorities[y][cx]:
                    continue
                if priority >= self.priorities[y][cx]:
                    self.chars[y][cx] = ch
                    self.attrs[y][cx] = attr
                    self.priorities[y][cx] = priority
                    self.line_masks[y][cx] = 0
                    if lock:
                        self.locked[y][cx] = True

    def add_wire(self, y: int, x: int, mask: int, attr: int, priority: int = 1):
        if not self._in_bounds(y, x) or self.locked[y][x]:
            return
        if self.chars[y][x] in _ARROW_CHARS and priority <= self.priorities[y][x]:
            return
        self.line_masks[y][x] |= mask
        self.chars[y][x] = _MASK_TO_CHAR.get(self.line_masks[y][x], '┼')
        if priority >= self.priorities[y][x]:
            self.attrs[y][x] = attr
            self.priorities[y][x] = priority

    def put_arrow(self, y: int, x: int, arrow_ch: str, attr: int, priority: int = 5):
        if not self._in_bounds(y, x) or self.locked[y][x]:
            return
        if priority >= self.priorities[y][x] or self.chars[y][x] not in _ARROW_CHARS:
            self.chars[y][x] = arrow_ch
            self.attrs[y][x] = attr
            self.priorities[y][x] = priority

    def draw_h_seg(self, y: int, x1: int, x2: int, attr: int, priority: int = 1):
        if x1 == x2:
            return
        lo, hi = (x1, x2) if x1 < x2 else (x2, x1)
        for x in range(lo, hi + 1):
            mask = 0
            if x > lo:
                mask |= _BIT_L
            if x < hi:
                mask |= _BIT_R
            self.add_wire(y, x, mask, attr, priority)

    def draw_v_seg(self, x: int, y1: int, y2: int, attr: int, priority: int = 1):
        if y1 == y2:
            return
        lo, hi = (y1, y2) if y1 < y2 else (y2, y1)
        for y in range(lo, hi + 1):
            mask = 0
            if y > lo:
                mask |= _BIT_U
            if y < hi:
                mask |= _BIT_D
            self.add_wire(y, x, mask, attr, priority)


def _stage_hint(name: str) -> int:
    low = name.lower()
    for keywords, stage in STAGE_HINTS:
        if any(k in low for k in keywords):
            return stage
    return 3


def compute_node_layers(snapshot: GraphSnapshot) -> List[List[str]]:
    """Assign nodes into left-to-right topological columns (cycle-safe)."""
    nodes = list(snapshot.nodes.keys())
    if not nodes:
        return []

    adj: Dict[str, Set[str]] = {n: set() for n in nodes}
    rev: Dict[str, Set[str]] = {n: set() for n in nodes}
    for (src, dst) in snapshot.edges:
        if src in adj and dst in adj and src != dst:
            adj[src].add(dst)
            rev[dst].add(src)

    isolated = [n for n in nodes if not adj[n] and not rev[n]]
    connected = [n for n in nodes if adj[n] or rev[n]]

    remaining = set(connected)
    in_deg = {n: len(rev[n]) for n in connected}
    out_deg = {n: len(adj[n]) for n in connected}
    layers: List[List[str]] = []

    while remaining:
        roots = [n for n in remaining if in_deg[n] == 0]
        if not roots:
            min_stage = min(_stage_hint(snapshot.nodes[n].name) for n in remaining)
            stage_candidates = [n for n in remaining if _stage_hint(snapshot.nodes[n].name) == min_stage]
            best = min(
                stage_candidates,
                key=lambda n: (in_deg[n] - out_deg[n], snapshot.nodes[n].name),
            )
            roots = [best]
        elif len(layers) == 0:
            stage0_cycle = [
                n for n in remaining
                if n not in roots and _stage_hint(snapshot.nodes[n].name) == 0
            ]
            if stage0_cycle:
                roots = list(roots) + stage0_cycle

        roots.sort(key=lambda n: (_stage_hint(snapshot.nodes[n].name), snapshot.nodes[n].name))
        layers.append(roots)
        for r in roots:
            remaining.remove(r)
            for nxt in adj[r]:
                if nxt in remaining:
                    in_deg[nxt] = max(0, in_deg[nxt] - 1)

    if isolated:
        isolated.sort(key=lambda n: snapshot.nodes[n].name)
        layers.append(isolated)

    # Order within each column by barycenter of predecessors
    for _ in range(2):
        for col_idx in range(1, len(layers)):
            prev_pos = {n: idx for idx, n in enumerate(layers[col_idx - 1])}

            def _bary(node_key):
                preds = [prev_pos[p] for p in rev[node_key] if p in prev_pos]
                if preds:
                    return (sum(preds) / len(preds), snapshot.nodes[node_key].name)
                return (999.0, snapshot.nodes[node_key].name)

            layers[col_idx].sort(key=_bary)

    return layers


ZOOM_MIN_PCT = 10
ZOOM_MAX_PCT = 100
ZOOM_STEP_PCT = 10
ZOOM_DEFAULT_PCT = 60

# Smooth 10%..100% zoom table stepping by 10%
ZOOM_PRESETS = {
    10: {'box_h': 1, 'box_w': 9,  'gutter_w': 2,  'row_gap': 0, 'label_min_gutter': 999, 'port_step': 2},
    20: {'box_h': 1, 'box_w': 12, 'gutter_w': 3,  'row_gap': 1, 'label_min_gutter': 999, 'port_step': 2},
    30: {'box_h': 3, 'box_w': 11, 'gutter_w': 3,  'row_gap': 0, 'label_min_gutter': 999, 'port_step': 2},
    40: {'box_h': 3, 'box_w': 13, 'gutter_w': 4,  'row_gap': 1, 'label_min_gutter': 999, 'port_step': 2},
    50: {'box_h': 3, 'box_w': 15, 'gutter_w': 5,  'row_gap': 1, 'label_min_gutter': 999, 'port_step': 2},
    60: {'box_h': 4, 'box_w': 16, 'gutter_w': 6,  'row_gap': 1, 'label_min_gutter': 999, 'port_step': 3},
    70: {'box_h': 4, 'box_w': 18, 'gutter_w': 8,  'row_gap': 1, 'label_min_gutter': 9,   'port_step': 3},
    80: {'box_h': 4, 'box_w': 21, 'gutter_w': 10, 'row_gap': 2, 'label_min_gutter': 9,   'port_step': 3},
    90: {'box_h': 5, 'box_w': 24, 'gutter_w': 13, 'row_gap': 2, 'label_min_gutter': 8,   'port_step': 4},
    100: {'box_h': 5, 'box_w': 28, 'gutter_w': 16, 'row_gap': 2, 'label_min_gutter': 8,  'port_step': 4},
}


def compute_zoom_geometry(zoom_pct: int, num_cols: int, max_rows: int, max_name_len: int, view_h: int, view_w: int):
    """Compute exact graph geometry for zoom_pct in {10, 20, ..., 100}."""
    pct = max(ZOOM_MIN_PCT, min(ZOOM_MAX_PCT, (zoom_pct // ZOOM_STEP_PCT) * ZOOM_STEP_PCT))
    p = ZOOM_PRESETS[pct]
    box_h = p['box_h']
    box_w = p['box_w']
    gutter_w = p['gutter_w']
    row_gap = p['row_gap']
    top_pad = 0 if (pct <= 50 or view_h <= 12) else 1
    return box_h, box_w, gutter_w, row_gap, top_pad, p['label_min_gutter'], p['port_step']


def format_node_detail_line(node: GraphNodeInfo) -> Tuple[str, str]:
    """Return (text, severity) for the 3rd inner line in 90%–100% detail zoom."""
    bad = next(((p, t, r) for p, t, ok, r in (node.in_topics + node.out_topics) if not ok), None)
    if bad is not None:
        return f"!QoS {bad[2]}", 'error'
    if node.unpaired_subs:
        return f"NO-PUB: {node.unpaired_subs[0].rsplit('/', 1)[-1]}", 'warn'
    if node.out_topics:
        outs = sorted({t.rsplit('/', 1)[-1] for _, t, _, _ in node.out_topics})
        summary = ", ".join(outs[:2])
        if len(outs) > 2:
            summary += f"+{len(outs) - 2}"
        return f"-> {summary}", 'dim'
    if node.in_topics:
        ins = sorted({t.rsplit('/', 1)[-1] for _, t, _, _ in node.in_topics})
        summary = ", ".join(ins[:2])
        return f"<- {summary}", 'dim'
    return "no links", 'warn'


class GraphPanelRenderer:
    """Renders a GraphSnapshot as an interactive 2D ASCII rqt_graph inside curses."""

    def __init__(self):
        self.focused_node: Optional[str] = None
        self.zoom_pct: int = ZOOM_DEFAULT_PCT
        self.show_edge_hz: bool = True
        self.scroll_y = 0
        self.scroll_x = 0
        self._ordered_nodes: List[str] = []
        self._node_grid_pos: Dict[str, Tuple[int, int]] = {}
        self._layers: List[List[str]] = []
        self._canvas_cache_key = None
        self._canvas_cache_val = None

    @property
    def zoom_label(self) -> str:
        return f"{self.zoom_pct}%"

    def zoom_in(self) -> bool:
        if self.zoom_pct < ZOOM_MAX_PCT:
            self.zoom_pct = min(ZOOM_MAX_PCT, self.zoom_pct + ZOOM_STEP_PCT)
            return True
        return False

    def zoom_out(self) -> bool:
        if self.zoom_pct > ZOOM_MIN_PCT:
            self.zoom_pct = max(ZOOM_MIN_PCT, self.zoom_pct - ZOOM_STEP_PCT)
            return True
        return False

    def reset_zoom(self):
        self.zoom_pct = ZOOM_DEFAULT_PCT

    def move_selection(self, dy: int, dx: int):
        """Move highlighted node in the 2D graph using arrow keys."""
        if not self._layers:
            return
        if self.focused_node not in self._node_grid_pos:
            self.focused_node = self._layers[0][0]
            return

        col, row = self._node_grid_pos[self.focused_node]
        if dx != 0:
            new_col = (col + dx) % len(self._layers)
            new_row = min(row, len(self._layers[new_col]) - 1)
            self.focused_node = self._layers[new_col][new_row]
        elif dy != 0:
            col_nodes = self._layers[col]
            new_row = (row + dy) % len(col_nodes)
            self.focused_node = col_nodes[new_row]

    def _color_for_node(self, node: GraphNodeInfo) -> int:
        health = node.health
        if health == 'error':
            return curses.color_pair(6) | curses.A_BOLD  # Red
        if health == 'warn':
            return curses.color_pair(5) | curses.A_BOLD  # Yellow
        return curses.color_pair(1) | curses.A_BOLD  # Green

    def _format_hz_short(self, hz: float) -> str:
        if hz >= 1.0:
            return f"{hz:.0f}Hz"
        if hz > 0.05:
            return f"{hz:.1f}Hz"
        return "0Hz"

    def _edge_hz(
        self,
        edge: GraphEdgeInfo,
        rev_edge: Optional[GraphEdgeInfo],
        topic_hz_map: Dict[str, float],
    ) -> Optional[float]:
        if not topic_hz_map:
            return None
        rates = []
        links = list(edge.topics) + (list(rev_edge.topics) if rev_edge is not None else [])
        for t in links:
            if t.full_topic and t.full_topic in topic_hz_map:
                rates.append(topic_hz_map[t.full_topic])
        return max(rates) if rates else None

    def _build_canvas(
        self,
        snapshot: GraphSnapshot,
        view_h: int,
        view_w: int,
        panel_focused: bool,
        topic_hz_map: Optional[Dict[str, float]] = None,
    ) -> Tuple[AsciiCanvas, Dict[str, Tuple[int, int, int, int]], int]:
        hz_map = (topic_hz_map or {}) if self.show_edge_hz else {}
        layers = compute_node_layers(snapshot)
        self._layers = layers
        self._ordered_nodes = [n for col in layers for n in col]
        self._node_grid_pos = {
            n: (ci, ri) for ci, col in enumerate(layers) for ri, n in enumerate(col)
        }

        if self.focused_node not in snapshot.nodes:
            self.focused_node = self._ordered_nodes[0] if self._ordered_nodes else None

        if not layers:
            return AsciiCanvas(max(1, view_h), max(1, view_w)), {}, 0

        num_cols = len(layers)
        max_rows = max(len(col) for col in layers)
        max_name_len = max((len(snapshot.nodes[n].name) for n in self._ordered_nodes), default=10)
        box_h, box_w, gutter_w, row_gap, top_pad, label_min_gutter, port_step = compute_zoom_geometry(
            self.zoom_pct, num_cols, max_rows, max_name_len, view_h, view_w
        )

        # Classify edges: direct adjacent forward vs. long-span/feedback
        adj_edges: List[GraphEdgeInfo] = []
        long_edges: List[GraphEdgeInfo] = []
        for (src, dst), edge in snapshot.edges.items():
            if src not in self._node_grid_pos or dst not in self._node_grid_pos:
                continue
            sc, _ = self._node_grid_pos[src]
            dc, _ = self._node_grid_pos[dst]
            if dc == sc + 1:
                adj_edges.append(edge)
            elif sc == dc + 1 and (dst, src) in snapshot.edges:
                # Rendered together with forward edge as <->
                continue
            else:
                long_edges.append(edge)

        node_area_h = top_pad + max_rows * box_h + max(0, max_rows - 1) * row_gap
        # Determine how many bottom bus lanes fit cleanly inside view_h (never clip half-drawn buses!)
        avail_bus_rows = max(0, view_h - node_area_h - 1)

        # Sort long edges by importance: QoS errors first, then focused node's edges, then shorter spans
        def _long_prio(e: GraphEdgeInfo):
            touches_sel = panel_focused and self.focused_node in (e.src, e.dst)
            sc, _ = self._node_grid_pos[e.src]
            dc, _ = self._node_grid_pos[e.dst]
            return (
                0 if not e.qos_ok else 1,
                0 if touches_sel else 1,
                abs(dc - sc),
                snapshot.nodes[e.src].name,
                snapshot.nodes[e.dst].name,
            )

        long_edges.sort(key=_long_prio)
        if panel_focused:
            # When focused, only route long edges touching the focused node (plus any QoS errors) so it's crystal clear!
            visible_long = [
                e for e in long_edges
                if (not e.qos_ok) or (self.focused_node in (e.src, e.dst))
            ]
        else:
            visible_long = long_edges

        hidden_long = 0
        if len(visible_long) > avail_bus_rows:
            hidden_long = len(visible_long) - avail_bus_rows
            visible_long = visible_long[:avail_bus_rows]

        canvas_h = max(view_h, node_area_h + len(visible_long) + 1)
        canvas_w = max(view_w, 2 + num_cols * box_w + max(0, num_cols - 1) * gutter_w + 2)
        canvas = AsciiCanvas(canvas_h, canvas_w)

        # Compute box rectangles: full_name -> (y, x, h, w)
        rects: Dict[str, Tuple[int, int, int, int]] = {}
        max_total_h = max_rows * box_h + max(0, max_rows - 1) * row_gap
        for ci, col in enumerate(layers):
            col_x = 1 + ci * (box_w + gutter_w)
            col_total_h = len(col) * box_h + max(0, len(col) - 1) * row_gap
            start_y = top_pad + max(0, (max_total_h - col_total_h) // 2)
            for ri, full_name in enumerate(col):
                by = start_y + ri * (box_h + row_gap)
                rects[full_name] = (by, col_x, box_h, box_w)

        # 1. Draw all node boxes FIRST with priority=100, lock=True so NOTHING can draw inside them
        for full_name, (by, bx, bh, bw) in rects.items():
            node = snapshot.nodes[full_name]
            is_sel = panel_focused and full_name == self.focused_node
            border_attr = (curses.color_pair(3) | curses.A_BOLD) if is_sel else self._color_for_node(node)
            name_attr = (curses.color_pair(3) | curses.A_BOLD) if is_sel else (curses.color_pair(2) | curses.A_BOLD)

            if bh == 1:
                # 10%–20% ultra-compact single-row pill: [name] / <name>
                lbr, rbr = ('<', '>') if is_sel else ('[', ']')
                inner_w = max(1, bw - 2)
                if node.qos_errors > 0 or node.health == 'error':
                    lbl = _truncate(node.name, max(1, inner_w - 1)) + "!"
                    txt_attr = curses.color_pair(6) | curses.A_BOLD
                else:
                    lbl = _truncate(node.name, inner_w)
                    txt_attr = name_attr
                canvas.put_text(by, bx, lbr, border_attr, priority=100, lock=True)
                canvas.put_text(by, bx + 1, lbl.ljust(inner_w), txt_attr, priority=100, lock=True)
                canvas.put_text(by, bx + bw - 1, rbr, border_attr, priority=100, lock=True)
                continue

            tl, tr, bl, br, hz, vt = (
                ('╔', '╗', '╚', '╝', '═', '║') if is_sel else ('┌', '┐', '└', '┘', '─', '│')
            )

            canvas.put_text(by, bx, tl + hz * (bw - 2) + tr, border_attr, priority=100, lock=True)
            for r in range(1, bh - 1):
                canvas.put_text(by + r, bx, vt, border_attr, priority=100, lock=True)
                canvas.put_text(by + r, bx + 1, ' ' * (bw - 2), curses.A_NORMAL, priority=100, lock=True)
                canvas.put_text(by + r, bx + bw - 1, vt, border_attr, priority=100, lock=True)
            canvas.put_text(by + bh - 1, bx, bl + hz * (bw - 2) + br, border_attr, priority=100, lock=True)

            inner_w = bw - 4 if bw >= 12 else bw - 2
            text_x = bx + 2 if bw >= 12 else bx + 1

            if bh <= 3:
                # 30%–50% compact single-line inside 3-row box
                if node.qos_errors > 0 or node.health == 'error':
                    lbl = _truncate(node.name, max(1, inner_w - 2)) + " !"
                    canvas.put_text(by + 1, text_x, lbl, curses.color_pair(6) | curses.A_BOLD, priority=100, lock=True)
                else:
                    canvas.put_text(by + 1, text_x, _truncate(node.name, inner_w), name_attr, priority=100, lock=True)
            else:
                # Line 1: node name
                canvas.put_text(by + 1, text_x, _truncate(node.name, inner_w), name_attr, priority=100, lock=True)

                # Line 2: lifecycle state (+ link counts in 90%–100% detail zoom)
                if node.qos_errors > 0:
                    status_txt = f"[{node.lifecycle_state}] !QoS"
                    st_attr = curses.color_pair(6) | curses.A_BOLD
                elif node.in_degree == 0 and node.out_degree == 0:
                    status_txt = f"[{node.lifecycle_state}] IDLE"
                    st_attr = curses.color_pair(5) | curses.A_BOLD
                elif bh >= 5:
                    status_txt = f"[{node.lifecycle_state}] IN:{node.in_degree} OUT:{node.out_degree}"
                    st_attr = self._color_for_node(node)
                else:
                    status_txt = f"[{node.lifecycle_state}]"
                    st_attr = self._color_for_node(node)
                canvas.put_text(by + 2, text_x, _truncate(status_txt, inner_w), st_attr, priority=100, lock=True)

                # Line 3 (90%–100% detail zoom): primary topic or error summary
                if bh >= 5:
                    det_txt, det_sev = format_node_detail_line(node)
                    det_attr = (
                        curses.color_pair(6) | curses.A_BOLD
                        if det_sev == 'error'
                        else (curses.color_pair(5) if det_sev == 'warn' else curses.color_pair(2) | curses.A_DIM)
                    )
                    canvas.put_text(by + 3, text_x, _truncate(det_txt, inner_w), det_attr, priority=100, lock=True)

        def _edge_style(
            edge: GraphEdgeInfo,
            reverse_edge: Optional[GraphEdgeInfo] = None,
            palette_idx: int = 0,
        ):
            qos_bad = (not edge.qos_ok) or (reverse_edge is not None and not reverse_edge.qos_ok)
            if qos_bad:
                return curses.color_pair(6) | curses.A_BOLD, 9
            if panel_focused:
                if self.focused_node in (edge.src, edge.dst):
                    if reverse_edge is not None:
                        return curses.color_pair(PAIR_WIRE_VIOLET) | curses.A_BOLD, 8
                    if edge.dst == self.focused_node:
                        return curses.color_pair(PAIR_WIRE_CYAN) | curses.A_BOLD, 8
                    return curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD, 8
                return curses.color_pair(PAIR_WIRE_DIM) | curses.A_DIM, 1
            pair_id = WIRE_PALETTE[palette_idx % len(WIRE_PALETTE)]
            return curses.color_pair(pair_id), 3

        # Track occupied vertical wire x-columns in each gutter to prevent accidental wire fusion
        used_gutter_x: Set[int] = set()
        used_box_bottom_ports: Dict[str, List[int]] = defaultdict(list)

        def _alloc_bottom_port(full_name: str, prefer_side: int) -> int:
            """Allocate a spaced x-coordinate along the bottom border of a box."""
            _, bx, _, bw = rects[full_name]
            used = used_box_bottom_ports[full_name]
            candidates = list(range(bx + 2, bx + bw - 2, port_step))
            if not candidates:
                candidates = [bx + bw // 2]
            if prefer_side > 0:
                candidates = list(reversed(candidates))
            for cx in candidates:
                if cx not in used:
                    used.append(cx)
                    return cx
            for cx in range(bx + 2, bx + bw - 2):
                if cx not in used:
                    used.append(cx)
                    return cx
            return bx + bw // 2

        # 2. Draw adjacent column edges (sc -> sc + 1) cleanly in the gutter
        adj_edges.sort(key=lambda e: (not e.qos_ok, panel_focused and self.focused_node in (e.src, e.dst)))
        gutter_lane_idx: Dict[int, int] = defaultdict(int)
        adj_labels = []

        for adj_idx, edge in enumerate(adj_edges):
            rev_edge = snapshot.edges.get((edge.dst, edge.src))
            sy, sx, sh, sw = rects[edge.src]
            dy, dx, dh, dw = rects[edge.dst]
            sc, _ = self._node_grid_pos[edge.src]

            attr, prio = _edge_style(edge, rev_edge, palette_idx=adj_idx)
            bold_attr = attr | curses.A_BOLD
            start_x = sx + sw
            end_x = dx - 1
            port_sy = sy if sh == 1 else (sy + 1 if (sh <= 3 or dy <= sy) else sy + 2)
            port_dy = dy if dh == 1 else (dy + 1 if (dh <= 3 or sy <= dy) else dy + 2)

            if port_sy == port_dy:
                canvas.draw_h_seg(port_sy, start_x, end_x, attr, prio)
            else:
                lane_slot = gutter_lane_idx[sc]
                gutter_lane_idx[sc] += 1
                mid_x = min(end_x - 1, start_x + (0 if gutter_w <= 2 else 1) + lane_slot * (1 if gutter_w <= 5 else 2))
                while mid_x in used_gutter_x and mid_x < end_x - 1:
                    mid_x += 1
                used_gutter_x.add(mid_x)
                canvas.draw_h_seg(port_sy, start_x, mid_x, attr, prio)
                canvas.draw_v_seg(mid_x, port_sy, port_dy, attr, prio)
                canvas.draw_h_seg(port_dy, mid_x, end_x, attr, prio)

            canvas.put_arrow(port_dy, end_x, '>', bold_attr, prio + 1)
            if rev_edge is not None:
                canvas.put_arrow(port_sy, start_x, '<', bold_attr, prio + 1)

            # Queue live Hz (and topic name when wide) above straight horizontal arrows
            if port_sy == port_dy and port_sy - 1 >= 0 and gutter_w >= 5:
                qos_bad = (not edge.qos_ok) or (rev_edge is not None and not rev_edge.qos_ok)
                ehz = self._edge_hz(edge, rev_edge, hz_map)
                lbl_attr = bold_attr
                tag = ""
                if qos_bad:
                    tag = "!QoS"
                elif ehz is not None:
                    hz_s = self._format_hz_short(ehz)
                    if ehz <= 0.05:
                        lbl_attr = curses.color_pair(5) | curses.A_BOLD
                    if gutter_w >= 12:
                        name_max = gutter_w - len(hz_s) - 3
                        tag = f"{_truncate(edge.primary_label, name_max)} {hz_s}" if name_max >= 4 else hz_s
                    elif len(hz_s) <= gutter_w:
                        tag = hz_s
                elif gutter_w >= label_min_gutter:
                    tag = _truncate(edge.primary_label, gutter_w - 2)

                if tag:
                    lx = start_x + max(0, (gutter_w - len(tag)) // 2)
                    adj_labels.append((port_sy - 1, lx, tag, lbl_attr, prio + 2))

        for ly, lx, tag, attr, prio in adj_labels:
            if all(
                0 <= lx + k < canvas.width and canvas.chars[ly][lx + k] == ' ' and not canvas.locked[ly][lx + k]
                for k in range(len(tag))
            ):
                canvas.put_text(ly, lx, tag, attr, priority=prio)

        # 3. Draw non-adjacent & feedback edges along dedicated bottom bus lanes
        # Draw lower-priority buses first, higher-priority (focused / !QoS) last
        draw_order = list(reversed(visible_long))
        bus_base_y = node_area_h + 1
        bus_labels = []

        for idx, edge in enumerate(draw_order):
            sy, sx, sh, sw = rects[edge.src]
            dy, dx, dh, dw = rects[edge.dst]
            sc, sr = self._node_grid_pos[edge.src]
            dc, dr = self._node_grid_pos[edge.dst]
            attr, prio = _edge_style(edge, palette_idx=idx)
            bold_attr = attr | curses.A_BOLD

            bus_y = bus_base_y + idx
            if bus_y >= canvas.height:
                continue

            src_is_bottom = (sr == len(layers[sc]) - 1)
            dst_is_bottom = (dr == len(layers[dc]) - 1)
            going_right = dx >= sx

            # Pick exit x without colliding with adjacent-edge gutter wires or boxes underneath
            if src_is_bottom:
                src_x = _alloc_bottom_port(edge.src, 1 if going_right else -1)
                canvas.draw_v_seg(src_x, sy + sh, bus_y, attr, prio)
            else:
                # Exit cleanly from the side into a free gutter column
                cand_x = sx + sw + 1 if (sx + sw + 1 < canvas.width - 1) else max(0, sx - 2)
                while cand_x in used_gutter_x and cand_x < sx + sw + gutter_w - 2:
                    cand_x += 1
                used_gutter_x.add(cand_x)
                src_x = cand_x
                exit_y = sy + max(0, sh - 2)
                canvas.draw_h_seg(exit_y, sx + sw, src_x, attr, prio)
                canvas.draw_v_seg(src_x, exit_y, bus_y, attr, prio)

            if dst_is_bottom:
                dst_x = _alloc_bottom_port(edge.dst, -1 if going_right else 1)
                canvas.draw_v_seg(dst_x, dy + dh, bus_y, attr, prio)
                canvas.put_arrow(dy + dh, dst_x, '^', bold_attr, prio + 1)
            else:
                cand_x = max(0, dx - 2)
                while cand_x in used_gutter_x and cand_x > max(0, dx - gutter_w + 1):
                    cand_x -= 1
                used_gutter_x.add(cand_x)
                dst_x = cand_x
                enter_y = dy + max(0, dh - 2)
                canvas.draw_v_seg(dst_x, enter_y, bus_y, attr, prio)
                canvas.draw_h_seg(enter_y, dst_x, dx - 1, attr, prio)
                canvas.put_arrow(enter_y, dx - 1, '>', bold_attr, prio + 1)

            canvas.draw_h_seg(bus_y, src_x, dst_x, attr, prio)

            span = abs(dst_x - src_x)
            lbl_attr = bold_attr
            if not edge.qos_ok:
                tag = "!QoS"
            else:
                ehz = self._edge_hz(edge, None, hz_map)
                if ehz is not None:
                    hz_s = self._format_hz_short(ehz)
                    if ehz <= 0.05:
                        lbl_attr = curses.color_pair(5) | curses.A_BOLD
                    full_tag = f"{edge.primary_label} {hz_s}"
                    tag = full_tag if span >= len(full_tag) + 4 else hz_s
                else:
                    tag = edge.primary_label
            if span >= len(tag) + 4:
                lx = min(src_x, dst_x) + (span - len(tag)) // 2
                bus_labels.append((bus_y, lx, f" {tag} ", lbl_attr, prio + 3))

        for by, lx, label_txt, attr, prio in bus_labels:
            canvas.put_text(by, lx, label_txt, attr, priority=prio, lock=True)

        return canvas, rects, hidden_long

    def draw(
        self,
        stdscr,
        y: int,
        x: int,
        h: int,
        w: int,
        snapshot: GraphSnapshot,
        panel_focused: bool,
        sidebar_mode: str = "inspect",
        alerts_focused: bool = False,
        alert_scroll: int = 0,
        warn_count: int = 0,
        err_count: int = 0,
        topic_hz_map: Optional[Dict[str, float]] = None,
        alerts: Optional[List] = None,
    ):
        """Draw the bordered 2D node graph panel with tabbed Inspect/Alerts right sidebar."""
        max_y, max_x = stdscr.getmaxyx()
        if y >= max_y - 1 or w < 24:
            return
        h = min(h, max_y - 1 - y)
        w = min(w, max_x - x)

        if h < 7:
            msg = f" Node Graph [{snapshot.scope_label}]: {len(snapshot.nodes)} nodes (press [G] for full view) "
            try:
                stdscr.addstr(y, x, msg[:w].ljust(w), curses.color_pair(3) | curses.A_BOLD)
            except curses.error:
                pass
            return

        n_total = len(snapshot.nodes)
        n_err = sum(1 for n in snapshot.nodes.values() if n.health == 'error')
        n_warn = sum(1 for n in snapshot.nodes.values() if n.health == 'warn')
        n_ok = n_total - n_err - n_warn
        n_edges = len(snapshot.edges)
        n_qos_err = sum(1 for e in snapshot.edges.values() if not e.qos_ok)

        any_focused = panel_focused or alerts_focused
        border_col = (
            curses.color_pair(3) | curses.A_BOLD
            if any_focused
            else (
                curses.color_pair(6) | curses.A_BOLD
                if (n_err > 0 or n_qos_err > 0)
                else curses.color_pair(2) | curses.A_BOLD
            )
        )

        # Clear panel background row-by-row cleanly (covering watermark behind it)
        blank_row = ' ' * w
        for row in range(h):
            try:
                stdscr.addstr(y + row, x, blank_row)
            except curses.error:
                pass

        try:
            stdscr.attron(border_col)
            stdscr.addstr(y, x, '┌' + '─' * (w - 2) + '┐')
            for row in range(1, h - 1):
                stdscr.addstr(y + row, x, '│')
                stdscr.addstr(y + row, x + w - 1, '│')
            stdscr.addstr(y + h - 1, x, '└' + '─' * (w - 2) + '┘')

            focus_tag = " [FOCUSED]" if panel_focused else (" [ALERTS]" if alerts_focused else "")
            title = f" NODE GRAPH ({snapshot.scope_label}) [{self.zoom_label}]{focus_tag} "
            tx = x + max(2, (w - len(title)) // 2)
            stdscr.addstr(y, tx, title[: max(0, w - 4)])
            stdscr.attroff(border_col)
        except curses.error:
            pass

        summary = f" OK:{n_ok} WARN:{n_warn} ERR:{n_err} | Links:{n_edges}"
        if n_qos_err > 0:
            summary += f" QoS!:{n_qos_err}"
        summary += " "
        if len(summary) + 6 < w:
            sum_attr = (
                curses.color_pair(6) | curses.A_BOLD
                if (n_err > 0 or n_qos_err > 0)
                else curses.color_pair(1) | curses.A_BOLD
            )
            try:
                stdscr.addstr(y, x + w - len(summary) - 2, summary, sum_attr)
            except curses.error:
                pass

        inner_y = y + 1
        inner_x = x + 1
        inner_w = w - 2
        inner_h = h - 2

        # Side-by-side right sidebar (Inspect OR Alerts) without taking bottom space from the graph
        min_sidebar_w = 78 if sidebar_mode == "alerts" else 106
        use_sidebar = (sidebar_mode != "off") and inner_w >= min_sidebar_w and inner_h >= 6
        if use_sidebar:
            if sidebar_mode == "alerts" and inner_w < 106:
                insp_w = max(32, inner_w // 2)
            else:
                insp_w = max(36, min(46, inner_w // 3))
            graph_w = inner_w - insp_w - 1
            footer_h = 1 if panel_focused else 0
            view_h = max(1, inner_h - footer_h)
        else:
            insp_w = 0
            graph_w = inner_w
            footer_h = 2 if h >= 10 else 1
            view_h = max(1, inner_h - footer_h)

        if not snapshot.nodes:
            empty_msg = "Waiting for ROS 2 nodes..."
            try:
                stdscr.addstr(
                    inner_y + view_h // 2,
                    inner_x + max(0, (graph_w - len(empty_msg)) // 2),
                    empty_msg[:graph_w],
                    curses.color_pair(5) | curses.A_BOLD,
                )
            except curses.error:
                pass
            hidden_long = 0
        else:
            hz_key = (
                tuple(sorted((k, round(v, 1)) for k, v in (topic_hz_map or {}).items()))
                if self.show_edge_hz
                else ()
            )
            lc_key = tuple((k, n.lifecycle_state) for k, n in sorted(snapshot.nodes.items()))
            cache_key = (
                id(snapshot),
                snapshot.timestamp,
                lc_key,
                self.zoom_pct,
                self.focused_node,
                panel_focused,
                self.show_edge_hz,
                view_h,
                graph_w,
                hz_key,
            )
            if cache_key == self._canvas_cache_key and self._canvas_cache_val is not None:
                canvas, rects, hidden_long = self._canvas_cache_val
            else:
                canvas, rects, hidden_long = self._build_canvas(
                    snapshot, view_h, graph_w, panel_focused, topic_hz_map=topic_hz_map
                )
                self._canvas_cache_key = (
                    id(snapshot),
                    snapshot.timestamp,
                    lc_key,
                    self.zoom_pct,
                    self.focused_node,
                    panel_focused,
                    self.show_edge_hz,
                    view_h,
                    graph_w,
                    hz_key,
                )
                self._canvas_cache_val = (canvas, rects, hidden_long)

            if self.focused_node and self.focused_node in rects:
                by, bx, bh, bw = rects[self.focused_node]
                if by < self.scroll_y:
                    self.scroll_y = max(0, by)
                elif by + bh > self.scroll_y + view_h:
                    self.scroll_y = max(0, by + bh - view_h)
                if bx < self.scroll_x:
                    self.scroll_x = max(0, bx - 1)
                elif bx + bw > self.scroll_x + graph_w:
                    self.scroll_x = max(0, bx + bw - graph_w + 1)

            max_scroll_y = max(0, canvas.height - view_h)
            max_scroll_x = max(0, canvas.width - graph_w)
            self.scroll_y = max(0, min(self.scroll_y, max_scroll_y))
            self.scroll_x = max(0, min(self.scroll_x, max_scroll_x))

            # Blit visible canvas region (including spaces) so nothing underneath bleeds through
            for ry in range(view_h):
                cy = ry + self.scroll_y
                if cy >= canvas.height:
                    break
                row_chars = canvas.chars[cy]
                row_attrs = canvas.attrs[cy]
                run_start = 0
                while run_start < graph_w:
                    cx = run_start + self.scroll_x
                    if cx >= canvas.width:
                        break
                    cur_attr = row_attrs[cx]
                    run_end = run_start + 1
                    while (
                        run_end < graph_w
                        and (run_end + self.scroll_x) < canvas.width
                        and row_attrs[run_end + self.scroll_x] == cur_attr
                    ):
                        run_end += 1
                    chunk = ''.join(row_chars[run_start + self.scroll_x : run_end + self.scroll_x])
                    try:
                        stdscr.addstr(inner_y + ry, inner_x + run_start, chunk, cur_attr)
                    except curses.error:
                        pass
                    run_start = run_end

        if use_sidebar:
            div_x = inner_x + graph_w
            try:
                stdscr.addstr(y, div_x, '┬', border_col)
                for row in range(inner_h):
                    stdscr.addstr(inner_y + row, div_x, '│', border_col)
                stdscr.addstr(y + h - 1, div_x, '┴', border_col)
            except curses.error:
                pass
            if panel_focused and footer_h == 1:
                self._draw_legend_bar(stdscr, inner_y + view_h, inner_x, graph_w)
            self._draw_sidebar(
                stdscr,
                inner_y,
                div_x + 1,
                inner_h,
                insp_w,
                snapshot,
                panel_focused,
                sidebar_mode,
                alerts_focused,
                alert_scroll,
                warn_count,
                err_count,
                hidden_long,
                topic_hz_map or {},
                alerts or [],
            )
        elif snapshot.nodes:
            self._draw_footer(
                stdscr,
                inner_y + view_h,
                inner_x,
                footer_h,
                inner_w,
                snapshot,
                panel_focused,
                hidden_long,
            )

    def _draw_sidebar(
        self,
        stdscr,
        iy: int,
        ix: int,
        ih: int,
        iw: int,
        snapshot: GraphSnapshot,
        panel_focused: bool,
        sidebar_mode: str,
        alerts_focused: bool,
        alert_scroll: int,
        warn_count: int,
        err_count: int,
        hidden_long: int,
        topic_hz_map: Dict[str, float],
        alerts: List,
    ):
        """Draw the 2-tab header ([I] INSPECT | [L] ALERTS) and the active sidebar content."""
        if ih < 3 or iw < 16:
            return
        # Tab bar on row iy
        tab_insp = " [I] INSPECT "
        tab_alrt = f" [L] ALERTS({warn_count}/{err_count}) "
        insp_active = sidebar_mode == "inspect"
        alrt_active = sidebar_mode == "alerts"

        insp_attr = (
            (curses.color_pair(3) | curses.A_REVERSE | curses.A_BOLD)
            if (insp_active and panel_focused)
            else (curses.color_pair(3) | curses.A_BOLD if insp_active else curses.color_pair(2) | curses.A_DIM)
        )
        if alrt_active and alerts_focused:
            alrt_attr = curses.color_pair(3) | curses.A_REVERSE | curses.A_BOLD
        elif alrt_active:
            alrt_attr = curses.color_pair(3) | curses.A_BOLD
        elif err_count > 0:
            alrt_attr = curses.color_pair(6) | curses.A_BOLD
        elif warn_count > 0:
            alrt_attr = curses.color_pair(5) | curses.A_BOLD
        else:
            alrt_attr = curses.color_pair(2) | curses.A_DIM

        try:
            stdscr.addstr(iy, ix, tab_insp[:iw], insp_attr)
            ax = ix + len(tab_insp) + 1
            if ax < ix + iw:
                stdscr.addstr(iy, ax, tab_alrt[: max(0, ix + iw - ax)], alrt_attr)
            stdscr.addstr(iy + 1, ix, '─' * iw, curses.color_pair(2) | curses.A_DIM)
        except curses.error:
            pass

        body_y = iy + 2
        body_h = ih - 2
        if body_h < 1:
            return

        if sidebar_mode == "alerts":
            self._draw_side_alerts(
                stdscr, body_y, ix, body_h, iw, alerts, alerts_focused, alert_scroll
            )
        else:
            self._draw_side_inspector(
                stdscr,
                body_y,
                ix,
                body_h,
                iw,
                snapshot,
                panel_focused,
                hidden_long,
                topic_hz_map,
                alerts,
            )

    def _draw_side_alerts(
        self,
        stdscr,
        ay: int,
        ax: int,
        ah: int,
        aw: int,
        alerts: List,
        alerts_focused: bool,
        alert_scroll: int,
    ):
        pad = aw - 2
        end_row = ay + ah
        body_end = max(ay, end_row - 1)

        if not alerts:
            try:
                stdscr.addstr(ay, ax + 1, _truncate("No WARN/ERROR alerts yet.", pad), curses.color_pair(2) | curses.A_DIM)
            except curses.error:
                pass
        else:
            # Build wrapped display lines newest-last (tail style), then slice by alert_scroll
            display_lines: List[Tuple[str, int]] = []
            for entry in alerts:
                ts = datetime.datetime.fromtimestamp(entry.timestamp).strftime('%H:%M:%S')
                cnt = f" (x{entry.count})" if entry.count > 1 else ""
                lvl_tag = "ERR" if entry.level == "ERROR" else ("WRN" if entry.level == "WARN" else "INF")
                hdr_attr = (
                    curses.color_pair(6) | curses.A_BOLD
                    if entry.level == 'ERROR'
                    else (curses.color_pair(5) | curses.A_BOLD if entry.level == 'WARN' else curses.color_pair(2))
                )
                msg_attr = curses.color_pair(6) if entry.level == 'ERROR' else curses.color_pair(2)
                display_lines.append((_truncate(f"{ts} [{lvl_tag}] {entry.source}{cnt}", pad), hdr_attr))
                # Wrap message cleanly across up to 2 indented lines
                msg = entry.message
                wrap_w = max(8, pad - 2)
                chunk1 = msg[:wrap_w]
                display_lines.append((f"  {chunk1}", msg_attr))
                if len(msg) > wrap_w:
                    chunk2 = _truncate(msg[wrap_w:], wrap_w)
                    display_lines.append((f"  {chunk2}", msg_attr))

            avail_rows = max(0, body_end - ay)
            total_lines = len(display_lines)
            max_off = max(0, total_lines - avail_rows)
            scroll_off = max(0, min(alert_scroll * 2, max_off))
            end_idx = total_lines - scroll_off
            start_idx = max(0, end_idx - avail_rows)
            for idx, (txt, attr) in enumerate(display_lines[start_idx:end_idx]):
                try:
                    stdscr.addstr(ay + idx, ax + 1, txt[:pad], attr)
                except curses.error:
                    pass

        if end_row > ay:
            foot = "[Up/Dn]Scroll [C]Clear [Tab]Back" if alerts_focused else "[C]Clear [Tab]Scroll [L]Hide"
            try:
                stdscr.addstr(
                    end_row - 1,
                    ax + 1,
                    _truncate(foot, pad),
                    curses.color_pair(3) | curses.A_BOLD if alerts_focused else curses.color_pair(2) | curses.A_DIM,
                )
            except curses.error:
                pass

    def _draw_legend_bar(self, stdscr, fy: int, fx: int, fw: int):
        try:
            stdscr.addstr(fy, fx, '─' * fw, curses.color_pair(2) | curses.A_DIM)
            legend_items = [
                (" IN ", curses.color_pair(PAIR_WIRE_CYAN) | curses.A_BOLD),
                (" OUT ", curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD),
                (" BI ", curses.color_pair(PAIR_WIRE_VIOLET) | curses.A_BOLD),
                (" !QoS ", curses.color_pair(6) | curses.A_BOLD),
            ]
            lx = fx + 1
            for txt, l_attr in legend_items:
                if lx + len(txt) < fx + fw - 1:
                    stdscr.addstr(fy, lx, txt, l_attr)
                    lx += len(txt) + 1
        except curses.error:
            pass

    def _lookup_topic_hz(self, short_topic: str, scope_label: str, topic_hz_map: Dict[str, float]) -> Optional[float]:
        if not topic_hz_map:
            return None
        prefix = f"/{scope_label.lower()}/" if scope_label and scope_label != "ALL NODES" else "/"
        candidates = (
            f"{prefix}{short_topic}",
            f"/{short_topic}",
            short_topic,
        )
        for cand in candidates:
            if cand in topic_hz_map:
                return topic_hz_map[cand]
        for k, hz in topic_hz_map.items():
            if k.endswith('/' + short_topic):
                return hz
        return None

    def _draw_side_inspector(
        self,
        stdscr,
        iy: int,
        ix: int,
        ih: int,
        iw: int,
        snapshot: GraphSnapshot,
        panel_focused: bool,
        hidden_long: int,
        topic_hz_map: Dict[str, float],
        alerts: List,
    ):
        node = snapshot.nodes.get(self.focused_node) if self.focused_node else None
        if node is None:
            return
        target = node
        if not panel_focused:
            err_node = next((n for n in snapshot.nodes.values() if n.health == 'error'), None)
            if err_node is not None:
                target = err_node

        row = iy
        end_row = iy + ih
        pad = iw - 2

        def _put(text: str, attr: int = curses.A_NORMAL):
            nonlocal row
            if row >= end_row:
                return
            try:
                stdscr.addstr(row, ix + 1, _truncate(text, pad), attr)
            except curses.error:
                pass
            row += 1

        # Reserve last line for compact controls hint
        body_end = max(iy, end_row - 1)

        # Header: Node name + state
        hdr_attr = self._color_for_node(target)
        if row < body_end:
            _put(f"{target.name}", curses.color_pair(3) | curses.A_BOLD if panel_focused else curses.color_pair(2) | curses.A_BOLD)
        if row < body_end:
            ns_lbl = f"[{target.lifecycle_state}] {target.namespace}"
            _put(ns_lbl, hdr_attr)

        # Lifecycle quick controls if applicable
        if target.is_lifecycle and target.can_change_state and row < body_end:
            is_protected = target.name in PROTECTED_LIFECYCLE_NODES
            if panel_focused:
                if target.lifecycle_state == 'UNCONF':
                    lc_hint = "LC: [c]Configure"
                    lc_attr = curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD
                elif target.lifecycle_state == 'INACT':
                    lc_hint = "LC: [a]Activate (cln LOCK)" if is_protected else "LC: [a]Activate [x]Cleanup"
                    lc_attr = curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD
                elif target.lifecycle_state == 'ACTIVE':
                    if is_protected:
                        lc_hint = "LC: [LOCKED] flight-critical"
                        lc_attr = curses.color_pair(5) | curses.A_BOLD
                    else:
                        lc_hint = "LC: [d]Deactivate"
                        lc_attr = curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD
                else:
                    lc_hint = "LC: [c]Conf [a]Act (d/x LOCK)" if is_protected else "LC: [c]Conf [a]Act [d]Deact [x]Cln"
                    lc_attr = curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD
                _put(lc_hint, lc_attr)
            else:
                _put("Press [Tab] for Lifecycle cmds", curses.color_pair(2) | curses.A_DIM)

        if row < body_end:
            try:
                stdscr.addstr(row, ix, '─' * iw, curses.color_pair(2) | curses.A_DIM)
            except curses.error:
                pass
            row += 1

        # IN topics
        if row < body_end:
            _put(f"IN ({len(target.in_topics)}):", curses.color_pair(PAIR_WIRE_CYAN) | curses.A_BOLD)
            for peer, topic, ok, reason in sorted(target.in_topics, key=lambda x: (x[2], x[1])):
                if row >= body_end:
                    break
                hz = self._lookup_topic_hz(topic, snapshot.scope_label, topic_hz_map)
                hz_str = f" {hz:.0f}Hz" if hz is not None else ""
                if not ok:
                    _put(f" ! {topic} <- {peer} ({reason})", curses.color_pair(6) | curses.A_BOLD)
                else:
                    _put(f" < {topic}{hz_str} ({peer})", curses.color_pair(2))

        # OUT topics
        if row < body_end:
            _put(f"OUT ({len(target.out_topics)}):", curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD)
            for peer, topic, ok, reason in sorted(target.out_topics, key=lambda x: (x[2], x[1])):
                if row >= body_end:
                    break
                hz = self._lookup_topic_hz(topic, snapshot.scope_label, topic_hz_map)
                hz_str = f" {hz:.0f}Hz" if hz is not None else ""
                if not ok:
                    _put(f" ! {topic} -> {peer} ({reason})", curses.color_pair(6) | curses.A_BOLD)
                else:
                    _put(f" > {topic}{hz_str} ({peer})", curses.color_pair(2))

        # Unpaired topics (if any and space remains)
        if row < body_end and (target.unpaired_subs or target.unpaired_pubs):
            if target.unpaired_subs:
                _put("NO-PUB: " + ", ".join(target.unpaired_subs[:2]), curses.color_pair(5) | curses.A_BOLD)
            if row < body_end and target.unpaired_pubs:
                _put("NO-SUB: " + ", ".join(target.unpaired_pubs[:2]), curses.color_pair(2) | curses.A_DIM)

        # Node-specific recent WARN/ERROR alerts
        node_alerts = [
            a for a in reversed(alerts)
            if target.name in a.source or target.full_name.lstrip('/') in a.source
        ]
        if row < body_end and node_alerts:
            _put("RECENT ALERTS:", curses.color_pair(6) | curses.A_BOLD)
            for a in node_alerts[:2]:
                if row >= body_end:
                    break
                cnt = f" (x{a.count})" if a.count > 1 else ""
                a_attr = curses.color_pair(6) | curses.A_BOLD if a.level == 'ERROR' else curses.color_pair(5)
                _put(f" [{a.level[0]}] {a.message}{cnt}", a_attr)

        # Bottom line of sidebar: shortcuts / hidden links info
        if end_row > iy:
            if panel_focused:
                foot = "[Arrows]Move [I]Hide [Tab]Back"
            elif hidden_long > 0:
                foot = f"+{hidden_long} links | [Tab]Inspect [I]Hide"
            else:
                foot = "[Tab]Inspect [G]Layout [I]Hide"
            try:
                stdscr.addstr(
                    end_row - 1,
                    ix + 1,
                    _truncate(foot, pad),
                    curses.color_pair(3) | curses.A_BOLD if panel_focused else curses.color_pair(2) | curses.A_DIM,
                )
            except curses.error:
                pass

    def _draw_footer(
        self,
        stdscr,
        fy: int,
        fx: int,
        fh: int,
        fw: int,
        snapshot: GraphSnapshot,
        panel_focused: bool,
        hidden_long: int,
    ):
        node = snapshot.nodes.get(self.focused_node) if self.focused_node else None
        if node is None:
            return

        if fh >= 2:
            try:
                stdscr.addstr(fy, fx, '─' * fw, curses.color_pair(2) | curses.A_DIM)
                if panel_focused and fw >= 44:
                    legend_items = [
                        (" IN ", curses.color_pair(PAIR_WIRE_CYAN) | curses.A_BOLD),
                        (" OUT ", curses.color_pair(PAIR_WIRE_AMBER) | curses.A_BOLD),
                        (" BI ", curses.color_pair(PAIR_WIRE_VIOLET) | curses.A_BOLD),
                        (" !QoS ", curses.color_pair(6) | curses.A_BOLD),
                    ]
                    lx = fx + 2
                    for txt, l_attr in legend_items:
                        if lx + len(txt) < fx + fw - 1:
                            stdscr.addstr(fy, lx, txt, l_attr)
                            lx += len(txt) + 1
            except curses.error:
                pass
            text_y = fy + 1
        else:
            text_y = fy

        target = node
        if not panel_focused:
            err_node = next((n for n in snapshot.nodes.values() if n.health == 'error'), None)
            if err_node is not None:
                target = err_node

        parts = [f"{target.name} [{target.lifecycle_state}]"]
        qos_bad_list = [
            f"{peer}:{topic}({reason})"
            for peer, topic, ok, reason in (target.in_topics + target.out_topics)
            if not ok
        ]
        if qos_bad_list:
            parts.append("QoS! " + ", ".join(qos_bad_list[:2]))
        else:
            if target.in_topics:
                ins = ", ".join(sorted({f"{p}({t})" for p, t, _, _ in target.in_topics})[:3])
                parts.append(f"IN: {ins}")
            if target.out_topics:
                outs = ", ".join(sorted({f"{p}({t})" for p, t, _, _ in target.out_topics})[:3])
                parts.append(f"OUT: {outs}")
        if target.unpaired_subs:
            parts.append(f"NO-PUB: {', '.join(target.unpaired_subs[:2])}")
        elif target.unpaired_pubs and not target.out_topics:
            parts.append(f"NO-SUB: {', '.join(target.unpaired_pubs[:2])}")
        if hidden_long > 0 and not panel_focused:
            parts.append(f"+{hidden_long} links ([G] Full)")

        hint = " | [Arrows] Move [Tab] Back" if panel_focused else " | [Tab] Inspect [G] Layout"
        line = _truncate(" | ".join(parts), max(0, fw - len(hint) - 1))
        line_attr = (
            curses.color_pair(6) | curses.A_BOLD
            if qos_bad_list or target.health == 'error'
            else curses.color_pair(2) | curses.A_BOLD
        )
        try:
            stdscr.addstr(text_y, fx, f" {line}"[:fw], line_attr)
            if len(hint) < fw:
                stdscr.addstr(
                    text_y,
                    fx + fw - len(hint),
                    hint,
                    curses.color_pair(3) | curses.A_BOLD if panel_focused else curses.color_pair(2),
                )
        except curses.error:
            pass
