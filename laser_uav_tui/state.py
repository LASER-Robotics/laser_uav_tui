import copy
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from laser_uav_tui.node_graph import GraphSnapshot


@dataclass
class AlertEntry:
    timestamp: float
    level: str  # "WARN", "ERROR", "INFO"
    source: str
    message: str
    count: int = 1


@dataclass
class UavSnapshot:
    name: str
    pos: Dict[str, float] = field(
        default_factory=lambda: {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0, 'roll': 0.0, 'pitch': 0.0}
    )
    odom_hz: float = 0.0
    odom_source: str = ' '
    has_api_diag: bool = False
    preflight_checks_passed: bool = True
    qty_satellites: str = 'N/A'
    rf_jamming: str = 'N/A'
    armed: bool = False
    offboard_mode: bool = False
    has_ctrl_diag: bool = False
    is_fly: bool = False
    have_goal: bool = False
    had_goal: bool = False
    current_norm_speed: float = 0.0
    estimated_mass: float = 0.0
    rmse: float = -1.0
    std: float = -1.0
    control_iteration_duration_ms: float = 0.0
    rampdown_initial: Optional[float] = None
    rampdown_current: Optional[float] = None
    vins_feat: Optional[float] = None
    fast_lio_feat: Optional[float] = None
    fast_lio_active: bool = False
    fast_lio_last_time: float = 0.0
    autostart_active: bool = False


@dataclass
class SystemSnapshot:
    cpu: float = 0.0
    ram_percent: float = 0.0
    micro_agent_active: bool = False


@dataclass
class TuiSnapshot:
    uavs: Dict[str, UavSnapshot] = field(default_factory=dict)
    sys_info: SystemSnapshot = field(default_factory=SystemSnapshot)
    graph: GraphSnapshot = field(default_factory=GraphSnapshot)
    alerts: List[AlertEntry] = field(default_factory=list)
    warn_count: int = 0
    err_count: int = 0
    toast_msg: str = ""
    toast_level: str = "INFO"  # "OK", "WARN", "ERROR", "INFO"
    toast_until: float = 0.0
    topic_hz_map: Dict[str, float] = field(default_factory=dict)


class TuiStateStore:
    """Thread-safe state bridge between the ROS 2 background thread and the curses UI thread."""

    MAX_ALERTS = 120

    def __init__(self):
        self._lock = threading.Lock()
        self._uavs: Dict[str, UavSnapshot] = {}
        self._sys_info = SystemSnapshot()
        self._graph = GraphSnapshot()
        self._alerts: deque = deque(maxlen=self.MAX_ALERTS)
        self._toast_msg = ""
        self._toast_level = "INFO"
        self._toast_until = 0.0
        self._topic_hz_map: Dict[str, float] = {}

    def update_uavs(self, uavs: Dict[str, UavSnapshot], topic_hz_map: Dict[str, float]):
        with self._lock:
            self._uavs = uavs
            self._topic_hz_map = topic_hz_map

    def update_sys_info(self, sys_info: SystemSnapshot):
        with self._lock:
            self._sys_info = sys_info

    def update_graph(self, snapshot: GraphSnapshot):
        with self._lock:
            self._graph = snapshot

    def add_alert(self, level: str, source: str, message: str):
        now = time.time()
        clean_msg = ' '.join((message or '').split())
        if not clean_msg:
            return
        with self._lock:
            # Collapse consecutive identical alert from same source within 15s
            if self._alerts:
                last = self._alerts[-1]
                if (
                    last.level == level
                    and last.source == source
                    and last.message == clean_msg
                    and (now - last.timestamp) <= 15.0
                ):
                    last.count += 1
                    last.timestamp = now
                    return
            self._alerts.append(AlertEntry(now, level, source, clean_msg, 1))

    def clear_alerts(self):
        with self._lock:
            self._alerts.clear()

    def set_toast(self, message: str, level: str = "INFO", duration: float = 3.5):
        with self._lock:
            self._toast_msg = message
            self._toast_level = level
            self._toast_until = time.time() + duration

    def get_snapshot(self) -> TuiSnapshot:
        with self._lock:
            alerts_list = [copy.copy(a) for a in self._alerts]
            warn_cnt = sum(1 for a in alerts_list if a.level == 'WARN')
            err_cnt = sum(1 for a in alerts_list if a.level == 'ERROR')
            return TuiSnapshot(
                uavs=dict(self._uavs),
                sys_info=copy.copy(self._sys_info),
                graph=self._graph,
                alerts=alerts_list,
                warn_count=warn_cnt,
                err_count=err_cnt,
                toast_msg=self._toast_msg,
                toast_level=self._toast_level,
                toast_until=self._toast_until,
                topic_hz_map=dict(self._topic_hz_map),
            )
