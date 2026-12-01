#!/usr/bin/env python3
import curses
import datetime
import math
import os
import sys
import time
from typing import Dict, List, Optional

import rclpy
import yaml

from laser_uav_tui.node_graph import (
    GraphPanelRenderer,
    init_graph_color_pairs,
    is_lifecycle_action_blocked,
)
from laser_uav_tui.ros_backend import LaserRosBackend
from laser_uav_tui.state import TuiSnapshot, TuiStateStore

os.environ.setdefault('ESCDELAY', '25')


def load_config_from_args(argv: Optional[List[str]] = None) -> List[str]:
    args = sys.argv if argv is None else argv
    if '--config' in args:
        try:
            idx = args.index('--config')
            if idx + 1 < len(args):
                config_path = args[idx + 1]
                if os.path.exists(config_path):
                    with open(config_path, 'r') as f:
                        data = yaml.safe_load(f)
                        if data and 'topics' in data:
                            return list(data['topics'])
        except Exception:
            pass
    return []


class LaserUavTUI:
    """Pure curses UI controller running on the main thread, reading snapshots from TuiStateStore."""

    def __init__(self, stdscr, store: TuiStateStore, backend: LaserRosBackend):
        self.stdscr = stdscr
        self.store = store
        self.backend = backend

        self.stdscr.nodelay(True)
        self.stdscr.keypad(True)

        self.selected_idx = 0
        self.in_menu = False
        self.in_goto_menu = False
        self.editing_goto_field = False
        self.goto_edit_buffer = ""
        self.menu_idx = 0
        self.goto_idx = 0
        self.menu_options = ["Arm", "Takeoff", "Land", "Disarm", "GoTo"]
        self.goto_options = ["Mode", "X", "Y", "Z", "Heading", "SEND"]
        self.goto_vals = ["World", 0.0, 0.0, 1.5, 0.0]

        self.graph_renderer = GraphPanelRenderer()
        self.graph_mode = "split"  # "split", "full", "off"
        self.sidebar_mode = "inspect"  # "inspect", "alerts", "off"
        self.focus_area = "telemetry"  # "telemetry", "graph", "alerts"
        self.alert_scroll = 0

        self.last_telemetry_bottom_y = 2
        self._uav_y_pos: Dict[str, int] = {}
        self._visual_rampdown: Dict[str, float] = {}
        self._blink_state = True
        self._last_blink = time.time()
        self._running = True
        self._last_snapshot = TuiSnapshot()

    def _active_focus_cycle(self) -> List[str]:
        areas = []
        if self.graph_mode != "full":
            areas.append("telemetry")
        if self.graph_mode != "off":
            areas.append("graph")
        if self.sidebar_mode == "alerts":
            areas.append("alerts")
        return areas or ["telemetry"]

    def _ensure_valid_focus(self):
        valid = self._active_focus_cycle()
        if self.focus_area not in valid:
            self.focus_area = valid[0]

    def _cycle_focus(self):
        valid = self._active_focus_cycle()
        if len(valid) <= 1:
            self.focus_area = valid[0]
            return
        if self.focus_area in valid:
            self.focus_area = valid[(valid.index(self.focus_area) + 1) % len(valid)]
        else:
            self.focus_area = valid[0]

    def handle_input(self, key: int, snapshot: TuiSnapshot):
        if key == curses.KEY_RESIZE:
            curses.update_lines_cols()
            return

        u_list = sorted(snapshot.uavs.keys())
        if u_list:
            self.selected_idx = min(self.selected_idx, len(u_list) - 1)
        else:
            self.selected_idx = 0

        if self.editing_goto_field:
            self.handle_goto_edit_input(key)
            return

        if self.in_goto_menu:
            if not u_list:
                self.in_goto_menu = False
                return
            if key == curses.KEY_UP:
                self.goto_idx = (self.goto_idx - 1) % len(self.goto_options)
            elif key == curses.KEY_DOWN:
                self.goto_idx = (self.goto_idx + 1) % len(self.goto_options)
            elif key in (10, 13, curses.KEY_ENTER):
                if self.goto_idx == 0:
                    self.goto_vals[0] = "Relative" if self.goto_vals[0] == "World" else "World"
                elif self.goto_idx == 5:
                    self.publish_goto(u_list[self.selected_idx])
                else:
                    self.start_editing_goto_field()
            elif key == 27:
                self.in_goto_menu = False
            return

        if self.in_menu:
            if not u_list:
                self.in_menu = False
                return
            if key == curses.KEY_UP:
                self.menu_idx = (self.menu_idx - 1) % len(self.menu_options)
            elif key == curses.KEY_DOWN:
                self.menu_idx = (self.menu_idx + 1) % len(self.menu_options)
            elif key in (10, 13, curses.KEY_ENTER):
                self.execute_action(u_list[self.selected_idx])
            elif key == 27:
                self.in_menu = False
            return

        # Global panel toggles
        if key in (ord('g'), ord('G')):
            modes = ("split", "full", "off")
            self.graph_mode = modes[(modes.index(self.graph_mode) + 1) % len(modes)]
            if self.graph_mode == "full":
                self.focus_area = "graph"
            elif self.graph_mode == "off" and self.focus_area == "graph":
                self.focus_area = "telemetry"
            self._ensure_valid_focus()
            return

        if key in (ord('i'), ord('I')) and self.graph_mode != "off":
            self.sidebar_mode = "off" if self.sidebar_mode == "inspect" else "inspect"
            self._ensure_valid_focus()
            return

        if key in (ord('+'), ord('=')) and self.graph_mode != "off":
            self.graph_renderer.zoom_in()
            return

        if key in (ord('-'), ord('_')) and self.graph_mode != "off":
            self.graph_renderer.zoom_out()
            return

        if key == ord('0') and self.graph_mode != "off":
            self.graph_renderer.reset_zoom()
            return

        if key in (ord('h'), ord('H')) and self.graph_mode != "off":
            self.graph_renderer.show_edge_hz = not self.graph_renderer.show_edge_hz
            return

        if key in (ord('l'), ord('L')):
            if self.sidebar_mode == "alerts":
                self.sidebar_mode = "off"
            else:
                self.sidebar_mode = "alerts"
                self.alert_scroll = 0
            self._ensure_valid_focus()
            return

        if key in (ord('c'), ord('C')) and self.sidebar_mode == "alerts" and self.focus_area != "graph":
            self.store.clear_alerts()
            self.alert_scroll = 0
            self.store.set_toast("Alerts cleared", "INFO", 2.0)
            return

        if key == 9:  # Tab
            self._cycle_focus()
            return

        # Graph focus input (navigation + Lifecycle transitions)
        if self.focus_area == "graph" and self.graph_mode != "off":
            if key == curses.KEY_UP:
                self.graph_renderer.move_selection(-1, 0)
            elif key == curses.KEY_DOWN:
                self.graph_renderer.move_selection(1, 0)
            elif key == curses.KEY_LEFT:
                self.graph_renderer.move_selection(0, -1)
            elif key == curses.KEY_RIGHT:
                self.graph_renderer.move_selection(0, 1)
            elif key in (ord('c'), ord('C')):
                self._trigger_lifecycle(snapshot, 'configure')
            elif key in (ord('a'), ord('A')):
                self._trigger_lifecycle(snapshot, 'activate')
            elif key in (ord('d'), ord('D')):
                self._trigger_lifecycle(snapshot, 'deactivate')
            elif key in (ord('x'), ord('X')):
                self._trigger_lifecycle(snapshot, 'cleanup')
            elif key == 27:
                if self.graph_mode == "full":
                    self.graph_mode = "split"
                self.focus_area = "telemetry"
            elif key in (ord('m'), ord('M')) and u_list:
                if self.graph_mode == "full":
                    self.graph_mode = "split"
                self.focus_area = "telemetry"
                self.in_menu = True
            return

        # Alerts sidebar/panel focus input
        if self.focus_area == "alerts" and self.sidebar_mode == "alerts":
            max_scroll = max(0, len(snapshot.alerts) - 1)
            if key == curses.KEY_UP:
                self.alert_scroll = min(max_scroll, self.alert_scroll + 1)
            elif key == curses.KEY_DOWN:
                self.alert_scroll = max(0, self.alert_scroll - 1)
            elif key in (ord('c'), ord('C')):
                self.store.clear_alerts()
                self.alert_scroll = 0
                self.store.set_toast("Alerts cleared", "INFO", 2.0)
            elif key == 27:
                self.focus_area = "telemetry"
                self._ensure_valid_focus()
            return

        # Telemetry focus input
        if not u_list:
            return

        if key == curses.KEY_UP:
            self.selected_idx = (self.selected_idx - 1) % len(u_list)
            self.backend.enqueue_select_uav(u_list[self.selected_idx])
        elif key == curses.KEY_DOWN:
            self.selected_idx = (self.selected_idx + 1) % len(u_list)
            self.backend.enqueue_select_uav(u_list[self.selected_idx])
        elif key in (ord('m'), ord('M')):
            self.in_menu = True

    def _trigger_lifecycle(self, snapshot: TuiSnapshot, action: str):
        focused = self.graph_renderer.focused_node
        if not focused or focused not in snapshot.graph.nodes:
            return
        node = snapshot.graph.nodes[focused]
        if not node.is_lifecycle or not node.can_change_state:
            self.store.set_toast(f"{node.name} is not a Lifecycle node", "WARN", 2.5)
            return
        if is_lifecycle_action_blocked(node.full_name, action):
            self.store.set_toast(f"Safety lock: cannot {action} {node.name}", "WARN", 3.0)
            return
        self.backend.enqueue_lifecycle(node.full_name, action)

    def start_editing_goto_field(self):
        self.editing_goto_field = True
        self.goto_edit_buffer = ""
        try:
            curses.curs_set(1)
        except curses.error:
            pass

    def stop_editing_goto_field(self):
        self.editing_goto_field = False
        self.goto_edit_buffer = ""
        try:
            curses.curs_set(0)
        except curses.error:
            pass

    def handle_goto_edit_input(self, key: int):
        if key in (10, 13, curses.KEY_ENTER):
            try:
                if self.goto_edit_buffer:
                    self.goto_vals[self.goto_idx] = float(self.goto_edit_buffer)
            except ValueError:
                pass
            self.stop_editing_goto_field()
        elif key == 27:
            self.stop_editing_goto_field()
        elif key in (curses.KEY_BACKSPACE, 127, 8):
            if self.goto_edit_buffer:
                self.goto_edit_buffer = self.goto_edit_buffer[:-1]
        elif 32 <= key <= 126:
            if len(self.goto_edit_buffer) < 10:
                self.goto_edit_buffer += chr(key)

    def publish_goto(self, uav_name: str):
        self.backend.enqueue_goto(
            uav_name,
            self.goto_vals[0],
            float(self.goto_vals[1]),
            float(self.goto_vals[2]),
            float(self.goto_vals[3]),
            float(self.goto_vals[4]),
        )
        self.in_goto_menu = False
        self.in_menu = False

    def execute_action(self, uav_name: str):
        actions = {0: 'arm', 1: 'takeoff', 2: 'land', 3: 'disarm'}
        if self.menu_idx in actions:
            self.backend.enqueue_service(uav_name, actions[self.menu_idx])
            self.in_menu = False
        elif self.menu_idx == 4:
            self.in_goto_menu = True
            self.goto_idx = 0

    # --- Drawing helpers ---

    def draw_watermark(self):
        h, w = self.stdscr.getmaxyx()
        art = [
            "  _        _     ____  _____ ____  ",
            " | |      / \\   / ___|| ____|  _ \\ ",
            " | |     / _ \\  \\___ \\|  _| | |_) |",
            " | |___ / ___ \\  ___) | |___|  _ < ",
            " |_____/_/   \\_\\|____/|_____|_| \\_\\",
        ]
        self.stdscr.attron(curses.color_pair(2) | curses.A_DIM | curses.A_BOLD)
        for i, line in enumerate(art):
            try:
                self.stdscr.addstr(h - 7 + i, w - len(line) - 2, line)
            except curses.error:
                pass
        self.stdscr.attroff(curses.color_pair(2) | curses.A_DIM | curses.A_BOLD)

    def draw_box(self, y, x, h, w, title, content, col_b, col_t, fill_ratio=None, fill_col=None):
        max_y, max_x = self.stdscr.getmaxyx()
        if y + h > max_y or x + w > max_x or w < 4 or h < 3:
            return
        try:
            for i in range(h):
                self.stdscr.addstr(y + i, x, " " * w)

            for i in range(h):
                current_col_b = col_b
                if fill_ratio is not None and fill_col is not None:
                    red_rows = int(math.ceil(h * (1.0 - fill_ratio)))
                    if i >= h - red_rows:
                        current_col_b = fill_col

                self.stdscr.attron(current_col_b | curses.A_BOLD)
                if i == 0:
                    self.stdscr.addstr(y, x, '╔' + '═' * (w - 2) + '╗')
                    if title:
                        self.stdscr.addstr(y, x + max(1, (w - len(title) - 2) // 2), f" {title} ")
                elif i == h - 1:
                    self.stdscr.addstr(y + h - 1, x, '╚' + '═' * (w - 2) + '╝')
                else:
                    self.stdscr.addstr(y + i, x, '║')
                    self.stdscr.addstr(y + i, x + w - 1, '║')
                self.stdscr.attroff(current_col_b | curses.A_BOLD)

            self.stdscr.attron(col_t | curses.A_BOLD)
            for i, line in enumerate(content):
                if i < h - 2:
                    self.stdscr.addstr(y + 1 + i, x + 2, line[: w - 4])
            self.stdscr.attroff(col_t | curses.A_BOLD)
        except curses.error:
            pass

    def draw_header(self, snapshot: TuiSnapshot):
        _, max_x = self.stdscr.getmaxyx()
        base = (
            f" LASER UAV SYSTEM | CPU: {snapshot.sys_info.cpu:.1f}% "
            f"| RAM: {snapshot.sys_info.ram_percent:.1f}% "
        )
        badge_w = f"W:{snapshot.warn_count}"
        badge_e = f"E:{snapshot.err_count}"
        total_len = len(base) + 2 + len(badge_w) + 1 + len(badge_e) + 1
        start_x = max(0, (max_x - total_len) // 2)
        try:
            self.stdscr.addstr(0, start_x, base[: max_x - 1], curses.color_pair(2) | curses.A_BOLD)
            bx = start_x + len(base)
            if bx + len(badge_w) + len(badge_e) + 3 < max_x:
                self.stdscr.addstr(0, bx, "| ", curses.color_pair(2) | curses.A_BOLD)
                bx += 2
                w_attr = (
                    curses.color_pair(5) | curses.A_BOLD
                    if snapshot.warn_count > 0
                    else curses.color_pair(2) | curses.A_DIM
                )
                e_attr = (
                    curses.color_pair(6) | curses.A_BOLD
                    if snapshot.err_count > 0
                    else curses.color_pair(2) | curses.A_DIM
                )
                self.stdscr.addstr(0, bx, badge_w, w_attr)
                bx += len(badge_w) + 1
                self.stdscr.addstr(0, bx, badge_e, e_attr)
        except curses.error:
            pass

    def draw_telemetry(self, snapshot: TuiSnapshot, max_bottom_y: int):
        _, max_x = self.stdscr.getmaxyx()
        u_list = sorted(snapshot.uavs.keys())
        box_h = 7
        block_height = 9
        current_y = 2
        self._uav_y_pos = {}

        if self.graph_mode != "full" and u_list:
            # Scroll visible UAV window so the selected UAV is always on screen in short terminals
            max_visible = max(1, (max_bottom_y - 2) // block_height)
            start_idx = max(0, self.selected_idx - max_visible + 1)
            visible_uavs = list(enumerate(u_list))[start_idx : start_idx + max_visible]

            for i, name in visible_uavs:
                if current_y + block_height > max_bottom_y:
                    break
                self._uav_y_pos[name] = current_y
                u = snapshot.uavs[name]

                frame_attr = (
                    curses.color_pair(1) | curses.A_BOLD
                    if u.preflight_checks_passed
                    else (curses.color_pair(5) | curses.A_BOLD if self._blink_state else curses.A_NORMAL)
                )
                self.stdscr.attron(frame_attr)
                try:
                    self.stdscr.addstr(current_y, 0, '┌' + '─' * (max_x - 2) + '┐')
                    if snapshot.sys_info.micro_agent_active:
                        self.stdscr.addstr(current_y, 2, " uXRCE: True ")
                    else:
                        self.stdscr.addstr(
                            current_y, 2, " uXRCE: False ", curses.color_pair(5) | curses.A_BOLD
                        )
                    total_block_h = block_height - 1
                    for row in range(1, total_block_h):
                        self.stdscr.addstr(current_y + row, 0, '│')
                        self.stdscr.addstr(current_y + row, max_x - 1, '│')
                    self.stdscr.addstr(current_y + total_block_h, 0, '└' + '─' * (max_x - 2) + '┘')
                    self.stdscr.addstr(current_y, (max_x - len(name) - 2) // 2, f" {name.upper()} ")
                    if not u.had_goal:
                        as_txt = f" AutoStart: {'True' if u.autostart_active else 'False'} "
                        self.stdscr.addstr(current_y, max_x - len(as_txt) - 4, as_txt)
                except curses.error:
                    pass
                self.stdscr.attroff(frame_attr)

                is_sel = i == self.selected_idx and self.focus_area == "telemetry"
                border_col = curses.color_pair(3) if is_sel else curses.color_pair(2)
                box_w = (max_x - 4) // 3

                self.draw_box(
                    current_y + 1,
                    2,
                    box_h,
                    box_w - 3,
                    f"Odom [{u.odom_hz:.1f}Hz]",
                    [
                        f"Source: {u.odom_source}",
                        f"X: {u.pos['x']:3.2f}",
                        f"Y: {u.pos['y']:3.2f}",
                        f"Z: {u.pos['z']:3.2f}",
                        f"Hdg: {u.pos['yaw']:3.2f}",
                    ],
                    border_col,
                    curses.color_pair(1),
                )

                midtxt = [f"Satellites: {u.qty_satellites}", f"RF Jamming: {u.rf_jamming}"]
                if u.vins_feat is not None:
                    midtxt.append(f"OV Features: {u.vins_feat:.0f}")
                if u.fast_lio_feat is not None and (
                    u.fast_lio_active or (time.time() - u.fast_lio_last_time < 2.0)
                ):
                    midtxt.append(f"FL Points: {u.fast_lio_feat:.0f}")
                self.draw_box(
                    current_y + 1, 2 + box_w - 3, box_h, box_w - 2, "", midtxt, border_col, curses.color_pair(4)
                )

                dtxt = []
                if u.has_api_diag:
                    dtxt.append(
                        f"Armed: {'YES' if u.armed else 'NO'} | Offb: {'YES' if u.offboard_mode else 'NO'}"
                    )
                if u.has_ctrl_diag:
                    dtxt.append(
                        f"Fly: {'YES' if u.is_fly else 'NO'} | Goal: {'YES' if u.have_goal else 'NO'}"
                    )
                    dtxt.append(f"Speed: {u.current_norm_speed:.2f} m/s")
                    dtxt.append(f"Estimated Mass: {u.estimated_mass:.2f} Kg")
                    rmse_s = f"{u.rmse:.2f}" if u.rmse >= 0 else " "
                    std_s = f"{u.std:.2f}" if u.std >= 0 else " "
                    dtxt.append(f"RMSE: {rmse_s} | STD: {std_s}")
                if u.rampdown_current is not None:
                    dtxt.append(f"Rampdown: {u.rampdown_current:.2f}")

                fill_ratio = None
                fill_col = curses.color_pair(6) | curses.A_BOLD
                ctrl_border_col = border_col
                vis = self._visual_rampdown.get(name, 1.0)
                if u.rampdown_current is not None and u.rampdown_initial is not None:
                    ctrl_border_col = curses.color_pair(3)
                    target_ratio = max(0.0, min(1.0, u.rampdown_current / u.rampdown_initial))
                    vis = max(target_ratio, vis - 0.03) if vis > target_ratio else target_ratio
                    fill_ratio = vis
                else:
                    vis = 1.0
                self._visual_rampdown[name] = vis

                if u.has_ctrl_diag:
                    self.draw_box(
                        current_y + 1,
                        (2 * box_w) - 3,
                        box_h,
                        max_x - (2 * box_w) + 1,
                        f"Control [{u.control_iteration_duration_ms:.1f}ms]",
                        dtxt,
                        ctrl_border_col,
                        curses.color_pair(3),
                        fill_ratio=fill_ratio,
                        fill_col=fill_col,
                    )

                current_y += block_height

        self.last_telemetry_bottom_y = current_y

    def draw_alerts_panel(self, snapshot: TuiSnapshot, y: int, h: int, w: int):
        if h < 4 or w < 24:
            return
        focused = self.focus_area == "alerts"
        border_col = (
            curses.color_pair(3) | curses.A_BOLD
            if focused
            else (
                curses.color_pair(6) | curses.A_BOLD
                if snapshot.err_count > 0
                else (curses.color_pair(5) | curses.A_BOLD if snapshot.warn_count > 0 else curses.color_pair(2))
            )
        )
        blank = ' ' * w
        for row in range(h):
            try:
                self.stdscr.addstr(y + row, 0, blank)
            except curses.error:
                pass
        try:
            self.stdscr.attron(border_col)
            self.stdscr.addstr(y, 0, '┌' + '─' * (w - 2) + '┐')
            for row in range(1, h - 1):
                self.stdscr.addstr(y + row, 0, '│')
                self.stdscr.addstr(y + row, w - 1, '│')
            self.stdscr.addstr(y + h - 1, 0, '└' + '─' * (w - 2) + '┘')
            focus_tag = " [FOCUSED]" if focused else ""
            title = f" ALERTS & /rosout (W:{snapshot.warn_count} E:{snapshot.err_count}){focus_tag} "
            self.stdscr.addstr(y, max(2, (w - len(title)) // 2), title[: max(0, w - 4)])
            if focused:
                hint = " [Up/Down] Scroll [C] Clear "
                if len(hint) + 4 < w:
                    self.stdscr.addstr(y, w - len(hint) - 2, hint)
            self.stdscr.attroff(border_col)
        except curses.error:
            pass

        inner_h = h - 2
        inner_w = w - 4
        if not snapshot.alerts:
            try:
                self.stdscr.addstr(
                    y + 1, 2, "No WARN/ERROR alerts captured yet.", curses.color_pair(2) | curses.A_DIM
                )
            except curses.error:
                pass
            return

        # Newest at bottom (tail style), offset upward by self.alert_scroll
        total = len(snapshot.alerts)
        end_idx = max(0, total - self.alert_scroll)
        start_idx = max(0, end_idx - inner_h)
        visible = snapshot.alerts[start_idx:end_idx]

        for idx, entry in enumerate(visible):
            ts = datetime.datetime.fromtimestamp(entry.timestamp).strftime('%H:%M:%S')
            cnt = f" (x{entry.count})" if entry.count > 1 else ""
            line = f"{ts} [{entry.level:<5}] {entry.source}: {entry.message}{cnt}"
            if len(line) > inner_w:
                line = line[: max(0, inner_w - 2)] + ".."
            attr = (
                curses.color_pair(6) | curses.A_BOLD
                if entry.level == 'ERROR'
                else (curses.color_pair(5) | curses.A_BOLD if entry.level == 'WARN' else curses.color_pair(2))
            )
            try:
                self.stdscr.addstr(y + 1 + idx, 2, line, attr)
            except curses.error:
                pass

    def draw_toast(self, snapshot: TuiSnapshot):
        if not snapshot.toast_msg or time.time() >= snapshot.toast_until:
            return
        max_y, max_x = self.stdscr.getmaxyx()
        if max_y < 5 or max_x < 20:
            return
        color_map = {
            'OK': curses.color_pair(1) | curses.A_REVERSE | curses.A_BOLD,
            'WARN': curses.color_pair(5) | curses.A_REVERSE | curses.A_BOLD,
            'ERROR': curses.color_pair(6) | curses.A_REVERSE | curses.A_BOLD,
            'INFO': curses.color_pair(3) | curses.A_REVERSE | curses.A_BOLD,
        }
        attr = color_map.get(snapshot.toast_level, curses.color_pair(3) | curses.A_REVERSE | curses.A_BOLD)
        txt = f" {snapshot.toast_msg} "
        if len(txt) > max_x - 4:
            txt = txt[: max_x - 6] + ".. "
        tx = max(1, max_x - len(txt) - 2)
        try:
            self.stdscr.addstr(max_y - 2, tx, txt, attr)
        except curses.error:
            pass

    def draw_status_bar(self, snapshot: TuiSnapshot):
        max_y, max_x = self.stdscr.getmaxyx()
        mode_lbl = self.graph_mode.upper()
        zoom_lbl = self.graph_renderer.zoom_label
        hz_lbl = "ON" if self.graph_renderer.show_edge_hz else "OFF"
        side_lbl = self.sidebar_mode.upper()
        if self.focus_area == "graph" and self.graph_mode != "off":
            footer_txt = (
                f" [Arrows] Node | [+/-] Zoom:{zoom_lbl} | [H] Hz:{hz_lbl} | [c/a/d/x] LC "
                f"| [I/L] Side:{side_lbl} | [G] Graph:{mode_lbl} | [Tab/Esc] Back "
            )
        elif self.focus_area == "alerts" and self.sidebar_mode == "alerts":
            footer_txt = (
                " [Up/Down] Scroll Alerts | [C] Clear | [I] Inspect | [L] Close Alerts "
                "| [Tab/Esc] Back | Ctrl+C Exit "
            )
        else:
            footer_txt = (
                f" [UP/DOWN] UAV | [M] Menu | [G] Graph:{mode_lbl} | [+/-] Zoom:{zoom_lbl} "
                f"| [H] Hz:{hz_lbl} | [I/L] Side:{side_lbl} | [Tab] Focus "
            )
        try:
            self.stdscr.addstr(
                max_y - 1, 1, footer_txt[: max_x - 2], curses.color_pair(2) | curses.A_BOLD
            )
        except curses.error:
            pass

    def draw_menu(self, snapshot: TuiSnapshot):
        h, w = self.stdscr.getmaxyx()
        u_list = sorted(snapshot.uavs.keys())
        if not u_list:
            return
        box_w_screen = (w - 4) // 3
        sys_center_x = 2 + box_w_screen + (box_w_screen // 2)
        menu_w = 18
        sel_name = u_list[self.selected_idx]
        anchor_y = self._uav_y_pos.get(sel_name, 2 + (self.selected_idx * 9))
        sy = min(anchor_y, max(2, h - 10))
        sx = max(2, sys_center_x - (menu_w // 2))
        u_name = sel_name.upper()
        self.draw_box(sy, sx, 9, menu_w, f"{u_name} MENU", [], curses.color_pair(3), curses.color_pair(2))
        for i, opt in enumerate(self.menu_options):
            attr = (
                (curses.A_REVERSE | curses.A_BOLD)
                if i == self.menu_idx and not self.in_goto_menu
                else (curses.A_NORMAL | curses.A_BOLD)
            )
            try:
                self.stdscr.addstr(sy + 2 + i, sx + 4, f" {opt} ", attr)
            except curses.error:
                pass
        if self.in_goto_menu:
            gy = min(sy + 2, max(2, h - 9))
            gx = min(sx + 21, max(2, w - 22))
            self.stdscr.attron(curses.color_pair(3) | curses.A_BOLD)
            try:
                self.stdscr.addstr(sy + 6, sx + menu_w - 2, " --> ")
            except curses.error:
                pass
            self.stdscr.attroff(curses.color_pair(3) | curses.A_BOLD)
            self.draw_goto_menu(gy, gx)

    def draw_goto_menu(self, y: int, x: int):
        box_w = 21
        self.draw_box(y, x, 8, box_w, "GOTO", [], curses.color_pair(3), curses.color_pair(2))
        inner_w = box_w - 4
        cursor_pos = None
        for i, opt in enumerate(self.goto_options):
            if self.editing_goto_field and i == self.goto_idx:
                text = self.goto_edit_buffer
                start_col = x + 2 + (inner_w - len(text)) // 2
                attr = curses.color_pair(3) | curses.A_BOLD
                try:
                    self.stdscr.addstr(y + 1 + i, x + 2, " " * inner_w, attr)
                    self.stdscr.addstr(y + 1 + i, start_col, text, attr)
                except curses.error:
                    pass
                cursor_pos = (y + 1 + i, start_col + len(text))
                continue

            attr = (
                (curses.A_REVERSE | curses.A_BOLD)
                if i == self.goto_idx
                else (curses.A_NORMAL | curses.A_BOLD)
            )
            if i == 0:
                content = f"{opt}: {self.goto_vals[i]}"
            elif i < 5:
                content = f"{opt}: {self.goto_vals[i]:.2f}"
            else:
                content = opt
            try:
                self.stdscr.addstr(y + 1 + i, x + 2, content.center(inner_w), attr)
            except curses.error:
                pass

        if cursor_pos is not None:
            try:
                self.stdscr.move(cursor_pos[0], cursor_pos[1])
            except curses.error:
                pass

    def step_once(self, wait_ms: int = 0):
        """Process pending keys (optionally waiting up to wait_ms for the first) and render one frame."""
        now = time.time()
        if now - self._last_blink >= 0.5:
            self._blink_state = not self._blink_state
            self._last_blink = now

        snapshot = self.store.get_snapshot()
        self._last_snapshot = snapshot

        if wait_ms > 0:
            self.stdscr.timeout(wait_ms)
            first_key = self.stdscr.getch()
            self.stdscr.nodelay(True)
            if first_key != -1:
                self.handle_input(first_key, snapshot)
                while True:
                    k = self.stdscr.getch()
                    if k == -1:
                        break
                    self.handle_input(k, snapshot)
        else:
            while True:
                k = self.stdscr.getch()
                if k == -1:
                    break
                self.handle_input(k, snapshot)

        max_y, max_x = self.stdscr.getmaxyx()
        content_bottom_y = max_y - 1

        self.stdscr.erase()
        self.draw_watermark()
        self.draw_header(snapshot)
        self.draw_telemetry(snapshot, content_bottom_y)

        if self.graph_mode != "off":
            start_y = 2 if self.graph_mode == "full" else self.last_telemetry_bottom_y
            avail_h = content_bottom_y - start_y
            if avail_h >= 1 and max_x >= 24:
                self.graph_renderer.draw(
                    self.stdscr,
                    start_y,
                    0,
                    avail_h,
                    max_x,
                    snapshot.graph,
                    self.focus_area == "graph",
                    sidebar_mode=self.sidebar_mode,
                    alerts_focused=(self.focus_area == "alerts"),
                    alert_scroll=self.alert_scroll,
                    warn_count=snapshot.warn_count,
                    err_count=snapshot.err_count,
                    topic_hz_map=snapshot.topic_hz_map,
                    alerts=snapshot.alerts,
                )
        elif self.sidebar_mode == "alerts":
            start_y = self.last_telemetry_bottom_y
            avail_h = content_bottom_y - start_y
            if avail_h >= 4:
                self.draw_alerts_panel(snapshot, start_y, avail_h, max_x)

        self.draw_status_bar(snapshot)
        self.draw_toast(snapshot)

        if self.in_menu:
            self.draw_menu(snapshot)

        self.stdscr.refresh()

    def run_loop(self):
        """Main-thread UI loop (~20 Hz, instant wake on keypress via timeout)."""
        while self._running:
            self.step_once(wait_ms=50)


def main():
    rclpy.init(args=sys.argv)
    config_topics = load_config_from_args(sys.argv)
    store = TuiStateStore()
    backend = LaserRosBackend(store, config_topics)
    backend.start_background()

    def run(stdscr):
        curses.curs_set(0)
        curses.start_color()
        curses.use_default_colors()
        for i, c in enumerate(
            [
                curses.COLOR_GREEN,
                curses.COLOR_WHITE,
                curses.COLOR_CYAN,
                curses.COLOR_MAGENTA,
                curses.COLOR_YELLOW,
                curses.COLOR_RED,
            ],
            1,
        ):
            curses.init_pair(i, c, -1)
        init_graph_color_pairs()

        ui = LaserUavTUI(stdscr, store, backend)
        try:
            ui.run_loop()
        except KeyboardInterrupt:
            pass

    try:
        curses.wrapper(run)
    except KeyboardInterrupt:
        pass
    finally:
        backend.stop_background()
        try:
            backend.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
