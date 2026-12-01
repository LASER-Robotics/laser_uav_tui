import curses
import time
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy

from laser_uav_tui.node_graph import (
    GraphEdgeInfo,
    GraphMonitor,
    GraphNodeInfo,
    GraphPanelRenderer,
    GraphSnapshot,
    TopicLink,
    check_qos_compatible,
    compute_node_layers,
    is_lifecycle_action_blocked,
)
from laser_uav_tui.ros_backend import TopicMonitor
from laser_uav_tui.state import TuiStateStore, UavSnapshot
from laser_uav_tui.tui import LaserUavTUI


class _FakeStdscr:
    def __init__(self, h=36, w=130):
        self.h = h
        self.w = w
        self.keys = []

    def nodelay(self, _v):
        pass

    def timeout(self, _v):
        pass

    def keypad(self, _v):
        pass

    def getmaxyx(self):
        return (self.h, self.w)

    def getch(self):
        return self.keys.pop(0) if self.keys else -1

    def erase(self):
        pass

    def refresh(self):
        pass

    def attron(self, _a):
        pass

    def attroff(self, _a):
        pass

    def move(self, _y, _x):
        pass

    def addstr(self, *args):
        pass


def test_qos_compatibility_rules():
    rel_vol = SimpleNamespace(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
    )
    be_vol = SimpleNamespace(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        durability=QoSDurabilityPolicy.VOLATILE,
    )
    rel_tl = SimpleNamespace(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )

    assert check_qos_compatible(rel_vol, be_vol) == (True, '')
    assert check_qos_compatible(rel_tl, rel_vol) == (True, '')

    ok, reason = check_qos_compatible(be_vol, rel_vol)
    assert not ok and 'BE!=REL' in reason

    ok, reason = check_qos_compatible(rel_vol, rel_tl)
    assert not ok and 'VOL!=TL' in reason


def test_compute_node_layers_handles_cycles_and_isolated():
    snap = GraphSnapshot(
        scope_label='UAV1',
        nodes={
            '/uav1/px4_api': GraphNodeInfo('/uav1/px4_api', 'px4_api', '/uav1'),
            '/uav1/estimation_manager': GraphNodeInfo(
                '/uav1/estimation_manager', 'estimation_manager', '/uav1'
            ),
            '/uav1/control_manager': GraphNodeInfo(
                '/uav1/control_manager', 'control_manager', '/uav1'
            ),
            '/uav1/idle_node': GraphNodeInfo('/uav1/idle_node', 'idle_node', '/uav1'),
        },
        edges={
            ('/uav1/px4_api', '/uav1/estimation_manager'): GraphEdgeInfo(
                '/uav1/px4_api',
                '/uav1/estimation_manager',
                [TopicLink('hw_api/odometry', True, '', '/uav1/hw_api/odometry')],
            ),
            ('/uav1/estimation_manager', '/uav1/control_manager'): GraphEdgeInfo(
                '/uav1/estimation_manager',
                '/uav1/control_manager',
                [TopicLink('estimation_manager/estimation', True, '', '/uav1/estimation_manager/estimation')],
            ),
            ('/uav1/control_manager', '/uav1/px4_api'): GraphEdgeInfo(
                '/uav1/control_manager',
                '/uav1/px4_api',
                [TopicLink('control_manager/cmd', True, '', '/uav1/control_manager/cmd')],
            ),
        },
        timestamp=1.0,
    )
    layers = compute_node_layers(snap)
    flat = [n for col in layers for n in col]
    assert set(flat) == set(snap.nodes.keys())
    # Isolated node placed in final column
    assert layers[-1] == ['/uav1/idle_node']


def test_topic_monitor_sliding_window_hz():
    mon = TopicMonitor(None, '/uav1/test', subscribe=False)
    now = time.monotonic()
    # Inject 11 timestamps spaced 0.1s apart (10.0 Hz)
    mon._timestamps.extend([now - 1.0 + i * 0.1 for i in range(11)])
    hz = mon.update_hz()
    assert 9.5 <= hz <= 10.5

    # Stale timestamps older than WINDOW_SEC drop cleanly to 0.0 Hz
    mon._timestamps.clear()
    mon._timestamps.extend([now - 5.0, now - 4.9])
    assert mon.update_hz() == 0.0


def test_graph_canvas_cache_hits_and_invalidates():
    snap = GraphSnapshot(
        scope_label='UAV1',
        nodes={'/uav1/px4_api': GraphNodeInfo('/uav1/px4_api', 'px4_api', '/uav1')},
        edges={},
        timestamp=123.0,
    )
    renderer = GraphPanelRenderer()
    scr = _FakeStdscr(30, 120)
    with patch('curses.color_pair', return_value=0):
        with patch.object(renderer, '_build_canvas', wraps=renderer._build_canvas) as spy:
            renderer.draw(scr, 0, 0, 25, 120, snap, False)
            renderer.draw(scr, 0, 0, 25, 120, snap, False)
            assert spy.call_count == 1  # second draw hit the cache

            renderer.zoom_in()
            renderer.draw(scr, 0, 0, 25, 120, snap, False)
            assert spy.call_count == 2  # zoom change invalidated cache


def test_tui_nonblocking_goto_zoom_hz_and_alerts():
    store = TuiStateStore()
    store.update_uavs({'uav1': UavSnapshot(name='uav1')}, {})
    store.add_alert('WARN', 'px4_api', 'Test warning')
    backend = MagicMock()
    scr = _FakeStdscr(36, 130)

    with patch('curses.color_pair', return_value=0), patch('curses.curs_set'):
        ui = LaserUavTUI(scr, store, backend)

        # Open menu -> GoTo -> select X -> edit '-2.5' -> Enter (non-blocking)
        scr.keys = [
            ord('m'),
            curses.KEY_DOWN, curses.KEY_DOWN, curses.KEY_DOWN, curses.KEY_DOWN,
            10,
            curses.KEY_DOWN,
            10,
            ord('-'), ord('2'), ord('.'), ord('5'),
            10,
        ]
        ui.step_once()
        assert ui.in_goto_menu and not ui.editing_goto_field
        assert ui.goto_vals[1] == -2.5

        # Exit menus -> test H (Hz toggle), +/-/0 (10%-100% zoom), L + C (clear alerts)
        scr.keys = [27, 27, ord('h'), ord('+'), ord('l'), ord('c')]
        ui.step_once()
        assert not ui.in_menu and not ui.in_goto_menu
        assert ui.graph_renderer.show_edge_hz is False
        assert ui.graph_renderer.zoom_pct == 70
        assert ui.sidebar_mode == 'alerts'
        assert len(store.get_snapshot().alerts) == 0


def test_multi_uav_scroll_menu_clamp_and_graph_scope():
    store = TuiStateStore()
    store.update_uavs(
        {
            'uav1': UavSnapshot(name='uav1'),
            'uav2': UavSnapshot(name='uav2'),
            'uav3': UavSnapshot(name='uav3'),
        },
        {},
    )
    backend = MagicMock()
    # Tight 28-row terminal: only 2 UAV cards (18 rows) + graph fit at once
    scr = _FakeStdscr(28, 120)
    rendered = []
    scr.addstr = lambda y, x, s, *a: rendered.append((y, x, str(s)))

    with patch('curses.color_pair', return_value=0), patch('curses.curs_set'):
        ui = LaserUavTUI(scr, store, backend)
        # Move selection down to uav3 and open Menu -> GoTo
        scr.keys = [
            curses.KEY_DOWN,
            curses.KEY_DOWN,
            ord('m'),
            curses.KEY_DOWN, curses.KEY_DOWN, curses.KEY_DOWN, curses.KEY_DOWN,
            10,
        ]
        ui.step_once()

        # Backend was notified to switch graph scope to uav3
        backend.enqueue_select_uav.assert_called_with('uav3')
        # uav3 was scrolled into the visible window
        assert 'uav3' in ui._uav_y_pos
        # GoTo popup stayed clamped within screen height (0 <= y < 28)
        assert any('GOTO' in txt for _, _, txt in rendered)
        assert all(0 <= y < 28 for y, _, _ in rendered)


def test_flight_critical_lifecycle_safety_lock():
    # Helper blocks deactivate/cleanup for flight-critical managers and hardware APIs
    for node_name in (
        '/uav1/control_manager',
        '/uav2/estimation_manager',
        '/uav1/px4_api',
        '/uav3/ap_api',
        'control_manager',
        'estimation_manager',
        'px4_api',
        'ap_api',
    ):
        assert is_lifecycle_action_blocked(node_name, 'deactivate') is True
        assert is_lifecycle_action_blocked(node_name, 'cleanup') is True
        assert is_lifecycle_action_blocked(node_name, 'configure') is False
        assert is_lifecycle_action_blocked(node_name, 'activate') is False

    for safe_node in ('/uav1/planning_manager', '/uav1/imu_filter'):
        assert is_lifecycle_action_blocked(safe_node, 'deactivate') is False
        assert is_lifecycle_action_blocked(safe_node, 'cleanup') is False

    # Backend GraphMonitor blocks before creating or calling any ROS client
    fake_node = MagicMock()
    mon = GraphMonitor(fake_node)
    mon._change_state_services['/uav1/control_manager'] = '/uav1/control_manager/change_state'
    results = []
    mon.request_lifecycle_transition('/uav1/control_manager', 'deactivate', on_done=lambda ok, msg: results.append((ok, msg)))
    mon.request_lifecycle_transition('/uav1/estimation_manager', 'cleanup', on_done=lambda ok, msg: results.append((ok, msg)))
    assert len(results) == 2
    assert all(ok is False and 'LOCKED' in msg for ok, msg in results)
    fake_node.create_client.assert_not_called()

    # TUI blocks d/x on protected nodes with WARN toast, allows a/c and allows d/x on planning_manager
    store = TuiStateStore()
    store.update_graph(
        GraphSnapshot(
            scope_label='UAV1',
            nodes={
                '/uav1/control_manager': GraphNodeInfo(
                    '/uav1/control_manager', 'control_manager', '/uav1',
                    is_lifecycle=True, can_change_state=True, lifecycle_state='ACTIVE',
                ),
                '/uav1/estimation_manager': GraphNodeInfo(
                    '/uav1/estimation_manager', 'estimation_manager', '/uav1',
                    is_lifecycle=True, can_change_state=True, lifecycle_state='ACTIVE',
                ),
                '/uav1/planning_manager': GraphNodeInfo(
                    '/uav1/planning_manager', 'planning_manager', '/uav1',
                    is_lifecycle=True, can_change_state=True, lifecycle_state='ACTIVE',
                ),
            },
            timestamp=1.0,
        )
    )
    backend = MagicMock()
    scr = _FakeStdscr(36, 130)
    with patch('curses.color_pair', return_value=0), patch('curses.curs_set'):
        ui = LaserUavTUI(scr, store, backend)
        snap = store.get_snapshot()

        for protected in ('/uav1/control_manager', '/uav1/estimation_manager'):
            ui.graph_renderer.focused_node = protected
            ui._trigger_lifecycle(snap, 'deactivate')
            ui._trigger_lifecycle(snap, 'cleanup')
        backend.enqueue_lifecycle.assert_not_called()
        assert store.get_snapshot().toast_level == 'WARN'
        assert 'Safety lock' in store.get_snapshot().toast_msg

        # Activate on estimation_manager is still allowed
        ui.graph_renderer.focused_node = '/uav1/estimation_manager'
        ui._trigger_lifecycle(snap, 'activate')
        backend.enqueue_lifecycle.assert_called_with('/uav1/estimation_manager', 'activate')

        # Deactivate/cleanup on planning_manager is still allowed
        ui.graph_renderer.focused_node = '/uav1/planning_manager'
        ui._trigger_lifecycle(snap, 'deactivate')
        backend.enqueue_lifecycle.assert_called_with('/uav1/planning_manager', 'deactivate')


