import math
import queue
import re
import threading
import time
from collections import deque
from typing import Dict, List, Optional, Set

import psutil
from laser_msgs.msg import ApiPx4Diagnostics
from laser_msgs.msg import EstimationManagerDiagnostics
from laser_msgs.msg import PoseWithHeading
from laser_msgs.msg import UavControlDiagnostics
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from laser_uav_tui.node_graph import GraphMonitor
from laser_uav_tui.state import SystemSnapshot, TuiStateStore, UavSnapshot


LOG_LEVEL_WARN = 30
LOG_LEVEL_ERROR = 40


def quaternion_to_euler(x, y, z, w):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)
    t2 = +2.0 * (w * y - z * x)
    t2 = 1.0 if t2 > 1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = math.asin(t2)
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    return roll, pitch, yaw


# Universal non-intrusive QoS compatible with both RELIABLE and BEST_EFFORT publishers.
# Larger depth (50) prevents DDS drops during brief executor pauses; smaller depth (5) for heavy PointCloud2/Image.
HZ_MONITOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=50,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

HZ_HEAVY_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

HEAVY_MSG_TYPES = (
    'sensor_msgs/msg/PointCloud2',
    'sensor_msgs/msg/Image',
    'sensor_msgs/msg/CompressedImage',
)


class TopicMonitor:
    """Sliding-window timestamp Hz monitor (stable like `ros2 topic hz`)."""

    WINDOW_SEC = 2.0

    def __init__(
        self,
        node: Optional[Node],
        topic_name: str,
        msg_type=None,
        raw: bool = False,
        heavy: bool = False,
        subscribe: bool = True,
    ):
        self.node = node
        self.topic_name = topic_name
        self.hz = 0.0
        self._timestamps: deque = deque(maxlen=1500)
        self._lock = threading.Lock()
        self.sub = None
        if subscribe and node is not None and msg_type is not None:
            qos = (HZ_HEAVY_QOS if heavy else HZ_MONITOR_QOS) if raw else 50
            self.sub = node.create_subscription(msg_type, topic_name, self.callback, qos, raw=raw)

    def callback(self, _msg):
        now = time.monotonic()
        with self._lock:
            self._timestamps.append(now)

    def update_hz(self) -> float:
        now = time.monotonic()
        cutoff = now - self.WINDOW_SEC
        with self._lock:
            while self._timestamps and self._timestamps[0] < cutoff:
                self._timestamps.popleft()
            n = len(self._timestamps)
            if n < 2:
                self.hz = 0.0
            else:
                span = self._timestamps[-1] - self._timestamps[0]
                self.hz = (n - 1) / span if span > 1e-6 else 0.0
        return self.hz

    def destroy(self):
        if self.sub is not None and self.node is not None:
            try:
                self.node.destroy_subscription(self.sub)
            except Exception:
                pass
            self.sub = None


class UavHandle:
    """Owns ROS 2 subscriptions, publishers, and service clients for a single UAV."""

    def __init__(self, node: Node, name: str, config_topics: List[str]):
        self.node = node
        self.name = name
        self.pos = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0, 'roll': 0.0, 'pitch': 0.0}
        self.ctrl_diag = None
        self.est_diag = None
        self.api_diag = None
        self.vins_feat = None
        self.fast_lio_feat = None
        self.fast_lio_last_time = 0.0
        self.fast_lio_active = False
        self.had_goal = False
        self.autostart_active = False
        self.rampdown_initial: Optional[float] = None
        self.rampdown_current: Optional[float] = None

        # Previous health states for edge-triggered alerts
        self.prev_preflight_ok: Optional[bool] = None
        self.prev_odom_alive: bool = False

        self.odom_topic = f'/{name}/estimation_manager/estimation'
        self.odom_monitor = TopicMonitor(node, self.odom_topic, subscribe=False)
        node.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        node.create_subscription(
            UavControlDiagnostics, f'/{name}/control_manager/diagnostics', self.ctrl_cb, 10
        )
        node.create_subscription(
            EstimationManagerDiagnostics, f'/{name}/estimation_manager/diagnostics', self.est_cb, 10
        )
        node.create_subscription(
            ApiPx4Diagnostics, f'/{name}/hw_api/diagnostics', self.api_cb, 10
        )
        node.create_subscription(
            Float64, f'/{name}/ov_msckf/num_points_slam', self.vins_feat_cb, 10
        )
        node.create_subscription(
            Float64, f'/{name}/fast_lio/num_points_effected', self.fast_lio_feat_cb, 10
        )

        self.clients = {
            'arm': node.create_client(Trigger, f'/{name}/hw_api/arm'),
            'disarm': node.create_client(Trigger, f'/{name}/hw_api/disarm'),
            'takeoff': node.create_client(Trigger, f'/{name}/control_manager/takeoff'),
            'land': node.create_client(Trigger, f'/{name}/control_manager/land'),
        }
        self.goto_pub = node.create_publisher(
            PoseWithHeading, f'/{name}/planning_manager/goto', 10
        )
        self.goto_relative_pub = node.create_publisher(
            PoseWithHeading, f'/{name}/planning_manager/goto_relative', 10
        )
        self.target_topics = list(config_topics)
        self.extra_monitors: Dict[str, TopicMonitor] = {}

    def check_and_subscribe_extras(self, available_topics_map):
        for topic in self.target_topics:
            if topic in self.extra_monitors:
                continue
            if self.name not in topic:
                continue
            if topic in available_topics_map:
                try:
                    type_str = available_topics_map[topic][0]
                    msg_class = get_message(type_str)
                    self.extra_monitors[topic] = TopicMonitor(
                        self.node,
                        topic,
                        msg_class,
                        raw=True,
                        heavy=(type_str in HEAVY_MSG_TYPES),
                    )
                except Exception:
                    pass

    def odom_cb(self, msg):
        self.odom_monitor.callback(msg)
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        self.pos['x'], self.pos['y'], self.pos['z'] = p.x, p.y, p.z
        self.pos['roll'], self.pos['pitch'], self.pos['yaw'] = quaternion_to_euler(
            o.x, o.y, o.z, o.w
        )

    def ctrl_cb(self, msg):
        self.ctrl_diag = msg
        if msg.have_goal:
            self.had_goal = True
        if hasattr(msg, 'current_control_rampdown'):
            val = msg.current_control_rampdown
            if math.isnan(val):
                self.rampdown_initial = None
                self.rampdown_current = None
            else:
                if self.rampdown_initial is None:
                    self.rampdown_initial = val if val > 0 else 1.0
                self.rampdown_current = val

    def est_cb(self, msg):
        self.est_diag = msg

    def api_cb(self, msg):
        self.api_diag = msg

    def vins_feat_cb(self, msg):
        self.vins_feat = msg

    def fast_lio_feat_cb(self, msg):
        self.fast_lio_feat = msg
        self.fast_lio_last_time = time.time()

    def to_snapshot(self) -> UavSnapshot:
        snap = UavSnapshot(
            name=self.name,
            pos=dict(self.pos),
            odom_hz=self.odom_monitor.hz,
            odom_source=self.est_diag.active_odometry_source if self.est_diag else ' ',
            had_goal=self.had_goal,
            rampdown_initial=self.rampdown_initial,
            rampdown_current=self.rampdown_current,
            vins_feat=float(self.vins_feat.data) if self.vins_feat is not None else None,
            fast_lio_feat=float(self.fast_lio_feat.data) if self.fast_lio_feat is not None else None,
            fast_lio_active=self.fast_lio_active,
            fast_lio_last_time=self.fast_lio_last_time,
            autostart_active=self.autostart_active,
        )
        if self.api_diag is not None:
            snap.has_api_diag = True
            snap.preflight_checks_passed = bool(
                getattr(self.api_diag, 'preflight_checks_passed', True)
            )
            snap.qty_satellites = str(getattr(self.api_diag, 'qty_satellites', 'N/A'))
            snap.rf_jamming = str(getattr(self.api_diag, 'rf_jamming', 'N/A'))
            snap.armed = bool(getattr(self.api_diag, 'armed', False))
            snap.offboard_mode = bool(getattr(self.api_diag, 'offboard_mode', False))
        if self.ctrl_diag is not None:
            snap.has_ctrl_diag = True
            snap.is_fly = bool(self.ctrl_diag.is_fly)
            snap.have_goal = bool(self.ctrl_diag.have_goal)
            snap.current_norm_speed = float(self.ctrl_diag.current_norm_speed)
            snap.estimated_mass = float(self.ctrl_diag.estimated_mass)
            snap.rmse = float(self.ctrl_diag.metrics.rmse)
            snap.std = float(self.ctrl_diag.metrics.std)
            snap.control_iteration_duration_ms = float(
                self.ctrl_diag.control_iteration_duration_ms
            )
        return snap


class LaserRosBackend(Node):
    """Dedicated ROS 2 backend running in a background thread, publishing snapshots to TuiStateStore."""

    def __init__(self, store: TuiStateStore, config_topics: Optional[List[str]] = None):
        super().__init__('laser_uav_tui')
        self.store = store
        self.config_topics = list(config_topics or [])
        self.uavs: Dict[str, UavHandle] = {}
        self.edge_monitors: Dict[str, TopicMonitor] = {}
        self.graph_monitor = GraphMonitor(self, on_lifecycle_updated=self.store.update_graph)
        self._selected_uav: Optional[str] = None
        self._cmd_queue: queue.Queue = queue.Queue()
        self._reported_qos_errors: Set[str] = set()

        self._executor: Optional[SingleThreadedExecutor] = None
        self._spin_thread: Optional[threading.Thread] = None
        self._sys_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

        # Subscribe to /rosout for real-time WARN/ERROR/FATAL alerts
        self.create_subscription(Log, '/rosout', self._rosout_cb, 50)

        # Timers all execute on the dedicated ROS thread (never blocking curses!)
        self.create_timer(2.0, self.discover_uavs)
        self.create_timer(2.0, self.update_node_graph)
        self.create_timer(1.0, self.update_system_stats)
        self.create_timer(0.05, self._publish_snapshots_and_drain_cmds)

        try:
            self.discover_uavs()
            self.update_node_graph()
        except Exception:
            pass

    # --- Thread-safe API called from the UI main thread ---

    def enqueue_service(self, uav_name: str, action: str):
        self._cmd_queue.put(('service', uav_name, action))

    def enqueue_goto(self, uav_name: str, mode: str, x: float, y: float, z: float, heading: float):
        self._cmd_queue.put(('goto', uav_name, mode, x, y, z, heading))

    def enqueue_lifecycle(self, full_node_name: str, action: str):
        self._cmd_queue.put(('lifecycle', full_node_name, action))

    def enqueue_select_uav(self, uav_name: Optional[str]):
        self._cmd_queue.put(('select_uav', uav_name))

    def start_background(self):
        if self._spin_thread is not None and self._spin_thread.is_alive():
            return
        self._stop_event.clear()
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._spin_thread = threading.Thread(
            target=self._spin_loop, name='laser_tui_ros_thread', daemon=True
        )
        self._spin_thread.start()
        self._sys_thread = threading.Thread(
            target=self._sys_stats_loop, name='laser_tui_sys_thread', daemon=True
        )
        self._sys_thread.start()

    def stop_background(self):
        self._stop_event.set()
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=1.5)
            self._spin_thread = None
        if self._sys_thread is not None:
            self._sys_thread.join(timeout=1.5)
            self._sys_thread = None
        if self._executor is not None:
            try:
                self._executor.remove_node(self)
                self._executor.shutdown(timeout_sec=0.5)
            except Exception:
                pass
            self._executor = None

    def _sys_stats_loop(self):
        """Run psutil CPU/RAM/process scans off the ROS callback thread so Hz counting never stalls."""
        while not self._stop_event.is_set():
            try:
                cpu = psutil.cpu_percent()
                mem = psutil.virtual_memory()
                ram_percent = mem.percent

                agent_running = False
                for p in psutil.process_iter(['name', 'cmdline']):
                    try:
                        name = p.info.get('name', '')
                        cmd = p.info.get('cmdline', [])
                        if (name and 'MicroXRCEAgent' in name) or (
                            cmd and any('MicroXRCEAgent' in c for c in cmd)
                        ):
                            agent_running = True
                            break
                    except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                        pass

                self.store.update_sys_info(
                    SystemSnapshot(
                        cpu=cpu,
                        ram_percent=ram_percent,
                        micro_agent_active=agent_running,
                    )
                )
            except Exception:
                pass
            self._stop_event.wait(1.0)

    def _spin_loop(self):
        while not self._stop_event.is_set():
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception:
                if self._stop_event.is_set():
                    break
                time.sleep(0.05)

    # --- ROS thread callbacks & timers ---

    def _rosout_cb(self, msg: Log):
        lvl = int(msg.level)
        if lvl < LOG_LEVEL_WARN:
            return
        src = (msg.name or 'ros').strip()
        if src == 'laser_uav_tui' or src.startswith('_ros2cli'):
            return
        level_str = 'ERROR' if lvl >= LOG_LEVEL_ERROR else 'WARN'
        self.store.add_alert(level_str, src, msg.msg)

    def _publish_snapshots_and_drain_cmds(self):
        # Drain pending UI commands
        while True:
            try:
                cmd = self._cmd_queue.get_nowait()
            except queue.Empty:
                break
            self._execute_cmd(cmd)

        # Publish lightweight telemetry snapshot to the UI store
        uav_snaps: Dict[str, UavSnapshot] = {}
        topic_hz_map: Dict[str, float] = {}
        for t_name, t_mon in self.edge_monitors.items():
            topic_hz_map[t_name] = t_mon.hz
        for name, u in self.uavs.items():
            snap = u.to_snapshot()
            uav_snaps[name] = snap
            topic_hz_map[u.odom_topic] = u.odom_monitor.hz
            for t_name, t_mon in u.extra_monitors.items():
                topic_hz_map[t_name] = t_mon.hz
        self.store.update_uavs(uav_snaps, topic_hz_map)

    def _execute_cmd(self, cmd):
        kind = cmd[0]
        if kind == 'select_uav':
            self._selected_uav = cmd[1]
            self.update_node_graph()
        elif kind == 'service':
            _, uav_name, action = cmd
            u = self.uavs.get(uav_name)
            if u is None or action not in u.clients:
                self.store.set_toast(f"{action.upper()} {uav_name}: unknown target", "ERROR")
                return
            cl = u.clients[action]
            if not cl.service_is_ready():
                msg = f"{action.upper()} {uav_name}: service unavailable"
                self.store.set_toast(msg, "WARN")
                self.store.add_alert("WARN", "tui", msg)
                return
            self.store.set_toast(f"Sending {action.upper()} -> {uav_name}...", "INFO", 2.0)
            fut = cl.call_async(Trigger.Request())

            def _on_srv(f, act=action, uname=uav_name):
                try:
                    resp = f.result()
                    if resp and resp.success:
                        detail = f" ({resp.message})" if resp.message else ""
                        self.store.set_toast(f"{act.upper()} {uname}: OK{detail}", "OK")
                    else:
                        reason = resp.message if resp and resp.message else "rejected"
                        msg_err = f"{act.upper()} {uname}: {reason}"
                        self.store.set_toast(msg_err, "WARN")
                        self.store.add_alert("WARN", uname, msg_err)
                except Exception as exc:
                    msg_err = f"{act.upper()} {uname} failed: {exc}"
                    self.store.set_toast(msg_err, "ERROR")
                    self.store.add_alert("ERROR", uname, msg_err)

            fut.add_done_callback(_on_srv)
        elif kind == 'goto':
            _, uav_name, mode, x, y, z, heading = cmd
            u = self.uavs.get(uav_name)
            if u is None:
                return
            msg = PoseWithHeading()
            msg.position.x = float(x)
            msg.position.y = float(y)
            msg.position.z = float(z)
            msg.heading = float(heading)
            if mode == "World":
                u.goto_pub.publish(msg)
            else:
                u.goto_relative_pub.publish(msg)
            self.store.set_toast(
                f"GoTo ({mode}) {uav_name}: [{x:.2f}, {y:.2f}, {z:.2f}, h={heading:.2f}]",
                "OK",
            )
        elif kind == 'lifecycle':
            _, full_name, action = cmd
            short = full_name.rsplit('/', 1)[-1]
            self.store.set_toast(f"Lifecycle {action.upper()} -> {short}...", "INFO", 2.0)

            def _on_lc(ok: bool, text: str):
                self.store.set_toast(text, "OK" if ok else "ERROR", 3.5)
                if not ok:
                    self.store.add_alert("ERROR", short, text)
                self.update_node_graph()

            self.graph_monitor.request_lifecycle_transition(full_name, action, on_done=_on_lc)

    def discover_uavs(self):
        try:
            names_types = self.get_topic_names_and_types()
        except Exception:
            return
        topics_map = {name: types for name, types in names_types}
        added = False
        for name, _ in names_types:
            match = re.match(r'/(uav\d+)/estimation_manager/estimation', name)
            if match:
                uav_name = match.group(1)
                if uav_name not in self.uavs and len(self.uavs) < 3:
                    self.uavs[uav_name] = UavHandle(self, uav_name, self.config_topics)
                    added = True
        for uav in self.uavs.values():
            uav.check_and_subscribe_extras(topics_map)
        if added and self._selected_uav is None:
            self._selected_uav = sorted(self.uavs.keys())[0]

    def update_node_graph(self):
        u_list = sorted(self.uavs.keys())
        target_uav = self._selected_uav if self._selected_uav in self.uavs else (u_list[0] if u_list else None)
        snap = self.graph_monitor.refresh(target_uav)
        self.store.update_graph(snap)

        # Edge-trigger QoS mismatch alerts once per broken link
        current_qos_keys: Set[str] = set()
        for (src, dst), edge in snap.edges.items():
            for t in edge.topics:
                if not t.qos_ok:
                    key = f"{src}->{dst}:{t.topic}:{t.qos_reason}"
                    current_qos_keys.add(key)
                    if key not in self._reported_qos_errors:
                        src_n = snap.nodes[src].name if src in snap.nodes else src
                        dst_n = snap.nodes[dst].name if dst in snap.nodes else dst
                        self.store.add_alert(
                            "ERROR",
                            src_n,
                            f"QoS mismatch to {dst_n} on {t.topic} ({t.qos_reason})",
                        )
        self._reported_qos_errors = current_qos_keys
        self._sync_edge_monitors(snap)

    def _sync_edge_monitors(self, snap):
        """Maintain lightweight raw=True BEST_EFFORT Hz monitors for all active graph edge topics."""
        already_monitored = set()
        for u in self.uavs.values():
            already_monitored.add(u.odom_topic)
            already_monitored.update(u.extra_monitors.keys())

        desired: Dict[str, str] = {}
        for edge in snap.edges.values():
            for t in edge.topics:
                if t.full_topic and t.msg_type and t.full_topic not in already_monitored:
                    desired[t.full_topic] = t.msg_type

        # Remove monitors for topics no longer on any active edge
        stale = [t for t in self.edge_monitors if t not in desired]
        for t in stale:
            self.edge_monitors.pop(t).destroy()

        # Subscribe to new edge topics (cap at 45 to stay ultra-lightweight)
        for full_topic, type_str in desired.items():
            if full_topic in self.edge_monitors:
                continue
            if len(self.edge_monitors) >= 45:
                break
            try:
                msg_class = get_message(type_str)
                is_heavy = type_str in HEAVY_MSG_TYPES
                self.edge_monitors[full_topic] = TopicMonitor(
                    self, full_topic, msg_class, raw=True, heavy=is_heavy
                )
            except Exception:
                pass

    def update_system_stats(self):
        try:
            active_nodes = self.get_node_names_and_namespaces()
        except Exception:
            active_nodes = []

        for mon in self.edge_monitors.values():
            mon.update_hz()

        now = time.time()
        for name, uav in self.uavs.items():
            hz = uav.odom_monitor.update_hz()
            if hz >= 5.0:
                uav.prev_odom_alive = True
            elif uav.prev_odom_alive and hz <= 0.5:
                uav.prev_odom_alive = False
                self.store.add_alert("ERROR", name, f"Odometry rate dropped to {hz:.1f} Hz")

            if uav.api_diag is not None:
                pf_ok = bool(getattr(uav.api_diag, 'preflight_checks_passed', True))
                if uav.prev_preflight_ok is True and not pf_ok:
                    self.store.add_alert("WARN", name, "Preflight checks FAILED")
                uav.prev_preflight_ok = pf_ok

            for mon in uav.extra_monitors.values():
                mon.update_hz()

            target_ns = f"/{name.lower().strip('/')}"
            found_as = False
            found_fl = False
            for node_name, node_ns in active_nodes:
                if node_ns == target_ns:
                    if node_name == 'autostart':
                        found_as = True
                    elif node_name == 'laser_mapping':
                        found_fl = True
            uav.autostart_active = found_as
            uav.fast_lio_active = found_fl
            if not found_fl and (now - uav.fast_lio_last_time >= 2.0):
                uav.fast_lio_feat = None
