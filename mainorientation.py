"""Live visualization of the robot position reported by the Spike hub."""

import asyncio
import heapq
import itertools
import math
import queue
import re
import threading
import tkinter as tk
from tkinter import ttk
from tkinter.scrolledtext import ScrolledText
from pathlib import Path
from typing import Callable, List, Optional, Tuple

try:
    from .mapping2d import CELL_SIZE_MM, GRID_WIDTH, MAP_SIZE_MM
except ImportError:
    from mapping2d import CELL_SIZE_MM, GRID_WIDTH, MAP_SIZE_MM

HUB_PROGRAM_PATH = Path(__file__).with_name("mapping2d.py")

_POSITION_PATTERN = re.compile(
    r"^LOBBS_POS:([-+]?\d+(?:\.\d+)?),([-+]?\d+(?:\.\d+)?)$"
)
_POSE_PATTERN = re.compile(
    r"^LOBBS_POSE:([-+]?\d+(?:\.\d+)?),"
    r"([-+]?\d+(?:\.\d+)?),([-+]?\d+(?:\.\d+)?)$"
)


def parse_position(line: str) -> Optional[Tuple[float, float]]:
    """Extract the x/y pair printed by the hub's position matrix."""
    match = _POSITION_PATTERN.search(line)
    if match is None:
        return None
    return float(match.group(1)), float(match.group(2))


def parse_pose(line: str) -> Optional[Tuple[float, float, float]]:
    match = _POSE_PATTERN.search(line)
    if match is None:
        return None
    return tuple(float(match.group(index)) for index in range(1, 4))


def parse_cell_updates(
    line: str,
) -> Optional[List[Tuple[int, int, int]]]:
    if not line.startswith("LOBBS_CELLS:"):
        return None

    updates = []
    try:
        for item in line[len("LOBBS_CELLS:") :].split(";"):
            column, row, state = (int(value) for value in item.split(","))
            if not (0 <= column < GRID_WIDTH and 0 <= row < GRID_WIDTH):
                return None
            if state not in (-1, 0, 1):
                return None
            updates.append((column, row, state))
    except ValueError:
        return None
    return updates


def find_grid_path(start, goal, map_cells):
    if not all(
        0 <= coordinate < GRID_WIDTH
        for coordinate in (start[0], start[1], goal[0], goal[1])
    ):
        return None

    blocked = set()
    clearance_cells = 4
    for (column, row), state in map_cells.items():
        if state <= 0:
            continue
        for dx in range(-clearance_cells, clearance_cells + 1):
            for dy in range(-clearance_cells, clearance_cells + 1):
                if dx * dx + dy * dy > clearance_cells * clearance_cells:
                    continue
                nearby = (column + dx, row + dy)
                if (
                    0 <= nearby[0] < GRID_WIDTH
                    and 0 <= nearby[1] < GRID_WIDTH
                ):
                    blocked.add(nearby)

    blocked.discard(start)
    if goal in blocked:
        return None

    def heuristic(cell):
        dx = abs(goal[0] - cell[0])
        dy = abs(goal[1] - cell[1])
        diagonal = min(dx, dy)
        return 14 * diagonal + 10 * (max(dx, dy) - diagonal)

    frontier = []
    sequence = itertools.count()
    heapq.heappush(frontier, (heuristic(start), next(sequence), start))
    came_from = {}
    cost_so_far = {start: 0}
    visited = set()

    while frontier:
        _, _, current = heapq.heappop(frontier)
        if current in visited:
            continue
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path
        visited.add(current)

        for dx, dy in (
            (1, 0), (-1, 0), (0, 1), (0, -1),
            (1, 1), (1, -1), (-1, 1), (-1, -1),
        ):
            neighbor = current[0] + dx, current[1] + dy
            if (
                not (0 <= neighbor[0] < GRID_WIDTH)
                or not (0 <= neighbor[1] < GRID_WIDTH)
                or neighbor in blocked
                or neighbor in visited
            ):
                continue
            if dx and dy and (
                (current[0] + dx, current[1]) in blocked
                or (current[0], current[1] + dy) in blocked
            ):
                continue

            diagonal = bool(dx and dy)
            movement_cost = 14 if diagonal else 10
            if map_cells.get(neighbor) != -1:
                movement_cost += 20
            new_cost = cost_so_far[current] + movement_cost
            if new_cost >= cost_so_far.get(neighbor, float("inf")):
                continue

            cost_so_far[neighbor] = new_cost
            came_from[neighbor] = current
            priority = new_cost + heuristic(neighbor)
            heapq.heappush(frontier, (priority, next(sequence), neighbor))

    return None


def simplify_grid_path(path):
    if len(path) < 2:
        return []

    waypoints = []
    previous_direction = (
        path[1][0] - path[0][0],
        path[1][1] - path[0][1],
    )
    for index in range(2, len(path)):
        direction = (
            path[index][0] - path[index - 1][0],
            path[index][1] - path[index - 1][1],
        )
        if direction != previous_direction:
            waypoints.append(path[index - 1])
            previous_direction = direction
    waypoints.append(path[-1])
    return waypoints


async def _stream_hub_positions(
    events: "queue.Queue[Tuple[str, object]]",
    commands: "queue.Queue[str]",
    stop_requested: threading.Event,
    selection_ready: threading.Event,
    selected_hub: List[Optional[object]],
) -> None:
    from bleak import BleakScanner
    from pybricksdev.ble.pybricks import PYBRICKS_SERVICE_UUID
    from pybricksdev.connections.pybricks import PybricksHubBLE

    discovered = await BleakScanner.discover(timeout=6, return_adv=True)
    hubs = [
        device
        for device, advertisement in discovered.values()
        if PYBRICKS_SERVICE_UUID.lower()
        in {uuid.lower() for uuid in advertisement.service_uuids}
    ]
    hubs.sort(
        key=lambda device: (
            (getattr(device, "name", None) or "").casefold(),
            getattr(device, "address", ""),
        )
    )

    if not hubs:
        raise RuntimeError(
            "Kein Pybricks-Hub per BLE gefunden. Bluetooth am PC und Hub aktivieren."
        )

    if len(hubs) == 1:
        device = hubs[0]
    else:
        events.put(("hubs", hubs))
        while not selection_ready.is_set():
            if stop_requested.is_set():
                return
            await asyncio.sleep(0.1)
        device = selected_hub[0]
        if device is None:
            return

    hub = PybricksHubBLE(device)
    connected = False
    program_started = False

    try:
        await hub.connect()
        connected = True
        await hub.run(
            py_path=str(HUB_PROGRAM_PATH),
            wait=False,
            print_output=False,
        )
        program_started = True
        events.put(("status", "Verbunden; 2D-Mapping auf dem Spike gestartet ..."))

        loop = asyncio.get_running_loop()
        last_heartbeat = 0.0
        while not stop_requested.is_set():
            now = loop.time()
            if now - last_heartbeat >= 0.25:
                await hub.write_line("HB")
                last_heartbeat = now

            try:
                command = commands.get_nowait()
            except queue.Empty:
                command = None
            if command is not None:
                await hub.write_line(command)

            try:
                line = await asyncio.wait_for(hub.read_line(), timeout=0.05)
            except asyncio.TimeoutError:
                continue

            if line.startswith("LOBBS_STATUS:"):
                events.put(("status", line.partition(":")[2]))
                continue

            pose = parse_pose(line)
            if pose is not None:
                events.put(("pose", pose))
                continue

            cells = parse_cell_updates(line)
            if cells is not None:
                events.put(("cells", cells))
                continue

            if line == "LOBBS_WP_DONE":
                events.put(("waypoint_done", None))
                continue
            if line == "LOBBS_NAV_DONE":
                events.put(("nav_done", None))
                continue
            if line == "LOBBS_NAV_STOPPED":
                events.put(("nav_stopped", None))
                continue

            position = parse_position(line)
            if position is not None:
                events.put(("pose", (position[0], position[1], 0.0)))
            elif line.strip():
                events.put(("output", line.strip()))
    finally:
        if connected:
            try:
                if program_started:
                    await hub.write_line("STOP")
                    await asyncio.sleep(0.1)
                    await hub.stop_user_program()
            finally:
                await hub.disconnect()


class PositionWindow:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.events: "queue.Queue[Tuple[str, object]]" = queue.Queue()
        self.commands: "queue.Queue[str]" = queue.Queue()
        self.stop_requested = threading.Event()
        self.selection_ready = threading.Event()
        self.selected_hub: List[Optional[object]] = [None]
        self.hub_dialog: Optional[HubSelectionDialog] = None
        self.worker: Optional[threading.Thread] = None
        self.position: Optional[Tuple[float, float]] = None
        self.heading = 0.0
        self.map_cells = {}
        self.target_cell: Optional[Tuple[int, int]] = None
        self.route_cells: List[Tuple[int, int]] = []
        self.navigation_waypoints: List[Tuple[int, int]] = []
        self.closing = False
        self.redraw_pending = False

        root.title("LOBBS - 2D-Umgebungskarte")
        root.geometry("1080x820")
        root.minsize(720, 560)
        root.protocol("WM_DELETE_WINDOW", self.close)

        frame = ttk.Frame(root, padding=16)
        frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(
            frame,
            text="Live-2D-Karte",
            font=("Segoe UI", 20, "bold"),
        ).pack(anchor=tk.W)
        ttk.Label(
            frame,
            text=(
                f"Kartenbereich: {MAP_SIZE_MM / 1000:g} x {MAP_SIZE_MM / 1000:g} m"
                f"  |  Zellgröße: {CELL_SIZE_MM} mm"
                "  |  Motoren: B/D"
                "  |  ESP32: F, ToF-Multiplexer-Kanäle 4-7"
            ),
        ).pack(anchor=tk.W, pady=(4, 12))

        controls = ttk.Frame(frame)
        controls.pack(fill=tk.X, pady=(0, 8))
        self.start_button = ttk.Button(
            controls,
            text="Messung starten",
            command=self.toggle_measurement,
        )
        self.start_button.pack(side=tk.LEFT)
        self.drive_button = ttk.Button(
            controls,
            text="Zum Ziel fahren",
            command=self.start_navigation,
            state=tk.DISABLED,
        )
        self.drive_button.pack(side=tk.LEFT, padx=(8, 0))
        self.stop_drive_button = ttk.Button(
            controls,
            text="Fahrt STOPP",
            command=self.stop_navigation,
            state=tk.DISABLED,
        )
        self.stop_drive_button.pack(side=tk.LEFT, padx=(8, 0))
        self.status_label = ttk.Label(
            controls,
            text="Spike per BLE einschalten und Messung starten.",
        )
        self.status_label.pack(side=tk.LEFT, padx=12)

        self.canvas = tk.Canvas(frame, background="#f7f8fa", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", self.on_canvas_resize)
        self.canvas.bind("<Button-1>", self.select_target)

        ttk.Label(frame, text="Hub-Protokoll").pack(anchor=tk.W, pady=(8, 2))
        self.output_log = ScrolledText(
            frame,
            height=5,
            wrap=tk.WORD,
            state=tk.DISABLED,
            font=("Consolas", 9),
        )
        self.output_log.pack(fill=tk.X)

        self.position_label = ttk.Label(
            frame,
            text="Pose: warte auf Messdaten",
            font=("Segoe UI", 12, "bold"),
        )
        self.position_label.pack(anchor=tk.W, pady=(10, 0))

        ttk.Label(
            frame,
            text=(
                "Karte anklicken, dann „Zum Ziel fahren“; „Fahrt STOPP“ bricht "
                "sofort ab. Blau = geplante Route, dunkel = Hindernis, grün = "
                "als frei gemessener Bereich. Kartenstart ist die Mitte."
            ),
            wraplength=940,
        ).pack(anchor=tk.W, pady=(4, 0))

        self.draw_field()
        self.root.after(100, self.process_events)

    def toggle_measurement(self) -> None:
        if self.worker is not None and self.worker.is_alive():
            self._clear_pending_commands()
            self.stop_requested.set()
            self.start_button.configure(state=tk.DISABLED)
            self.status_label.configure(text="Messung wird beendet ...")
            return

        self.stop_requested.clear()
        self._clear_pending_commands()
        self.selection_ready.clear()
        self.selected_hub[0] = None
        self.map_cells.clear()
        self.position = None
        self.target_cell = None
        self.route_cells.clear()
        self.navigation_waypoints.clear()
        self.drive_button.configure(state=tk.DISABLED)
        self.stop_drive_button.configure(state=tk.DISABLED)
        self.schedule_redraw()
        self.start_button.configure(text="Messung beenden")
        self.status_label.configure(text="Suche Pybricks-Hubs per BLE ...")
        self.worker = threading.Thread(target=self.read_hub, daemon=True)
        self.worker.start()

    def read_hub(self) -> None:
        try:
            asyncio.run(
                _stream_hub_positions(
                    self.events,
                    self.commands,
                    self.stop_requested,
                    self.selection_ready,
                    self.selected_hub,
                )
            )
        except Exception as error:
            message = str(error) or error.__class__.__name__
            self.events.put(("error", message))
        finally:
            self.events.put(("finished", None))

    def process_events(self) -> None:
        redraw = False
        while True:
            try:
                event, payload = self.events.get_nowait()
            except queue.Empty:
                break

            if event == "status":
                self.status_label.configure(text=str(payload))
            elif event == "hubs" and isinstance(payload, list):
                self.hub_dialog = HubSelectionDialog(
                    self.root,
                    payload,
                    self.select_hub,
                )
            elif (
                event == "pose"
                and isinstance(payload, tuple)
                and len(payload) == 3
                and all(isinstance(value, (int, float)) for value in payload)
            ):
                x, y, self.heading = (
                    float(payload[0]),
                    float(payload[1]),
                    float(payload[2]),
                )
                self.position = (x, y)
                self.position_label.configure(
                    text=(
                        f"Pose: x = {x:g} mm, y = {y:g} mm, "
                        f"Richtung = {self.heading:.1f}°"
                    )
                )
                redraw = True
            elif event == "cells" and isinstance(payload, list):
                for column, row, state in payload:
                    key = (column, row)
                    if state == 0:
                        self.map_cells.pop(key, None)
                    else:
                        self.map_cells[key] = state
                redraw = True
            elif event == "waypoint_done":
                if self.navigation_waypoints:
                    self.navigation_waypoints.pop(0)
                    self.route_cells = list(self.navigation_waypoints)
                    redraw = True
            elif event == "nav_done":
                self.navigation_waypoints.clear()
                self.route_cells.clear()
                self.stop_drive_button.configure(state=tk.DISABLED)
                self.drive_button.configure(state=tk.DISABLED)
                self.status_label.configure(text="Ziel erreicht.")
                redraw = True
            elif event == "nav_stopped":
                self.navigation_waypoints.clear()
                self.route_cells.clear()
                self.stop_drive_button.configure(state=tk.DISABLED)
                redraw = True
            elif event == "error":
                self.status_label.configure(text=f"Fehler: {payload}")
            elif event == "output":
                self.status_label.configure(text=f"Hub-Ausgabe: {payload}")
                self.append_hub_output(str(payload))
            elif event == "finished":
                self.worker = None
                if self.closing:
                    self.root.destroy()
                    return
                self.start_button.configure(
                    text="Messung starten",
                    state=tk.NORMAL,
                )
                if self.stop_requested.is_set():
                    self.status_label.configure(text="Messung beendet.")

        if redraw:
            self.schedule_redraw()
        self.root.after(100, self.process_events)

    def schedule_redraw(self) -> None:
        if self.redraw_pending:
            return
        self.redraw_pending = True
        self.root.after(150, self.redraw_map)

    def redraw_map(self) -> None:
        self.redraw_pending = False
        self.draw_field()

    def append_hub_output(self, line: str) -> None:
        self.output_log.configure(state=tk.NORMAL)
        self.output_log.insert(tk.END, line + "\n")
        line_count = int(self.output_log.index("end-1c").split(".")[0])
        if line_count > 100:
            self.output_log.delete("1.0", f"{line_count - 100}.0")
        self.output_log.see(tk.END)
        self.output_log.configure(state=tk.DISABLED)

    def map_geometry(self, width, height):
        margin = 52
        scale = min(
            (width - 2 * margin) / MAP_SIZE_MM,
            (height - 2 * margin) / MAP_SIZE_MM,
        )
        field_width = MAP_SIZE_MM * scale
        field_height = MAP_SIZE_MM * scale
        left = (width - field_width) / 2
        top = (height - field_height) / 2
        return scale, left, top, left + field_width, top + field_height

    def select_target(self, event: tk.Event) -> None:
        if self.position is None:
            self.status_label.configure(text="Warte auf die erste Roboterposition.")
            return

        canvas_width = max(self.canvas.winfo_width(), 1)
        canvas_height = max(self.canvas.winfo_height(), 1)
        scale, left, top, right, bottom = self.map_geometry(
            canvas_width,
            canvas_height,
        )
        if not (left <= event.x <= right and top <= event.y <= bottom):
            return

        x_mm = (event.x - left) / scale
        y_mm = (bottom - event.y) / scale
        goal = (
            min(GRID_WIDTH - 1, int(x_mm // CELL_SIZE_MM)),
            min(GRID_WIDTH - 1, int(y_mm // CELL_SIZE_MM)),
        )
        start = (
            int(self.position[0] // CELL_SIZE_MM),
            int(self.position[1] // CELL_SIZE_MM),
        )
        path = find_grid_path(start, goal, self.map_cells)
        if path is None:
            self.status_label.configure(
                text="Kein sicherer Weg gefunden; Ziel liegt außerhalb der Karte."
            )
            return

        self.target_cell = goal
        self.navigation_waypoints = simplify_grid_path(path)
        self.route_cells = list(self.navigation_waypoints)
        if not self.navigation_waypoints:
            self.status_label.configure(text="Ziel liegt bereits an der Roboterposition.")
            self.drive_button.configure(state=tk.DISABLED)
        else:
            self.status_label.configure(
                text=(
                    f"Route mit {len(self.navigation_waypoints)} Wegpunkten geplant. "
                    "Zum Losfahren bestätigen."
                )
            )
            self.drive_button.configure(state=tk.NORMAL)
        self.schedule_redraw()

    def start_navigation(self) -> None:
        if not self.navigation_waypoints or self.worker is None:
            return

        self._clear_pending_commands()
        self.commands.put("NAV_CLEAR")
        for column, row in self.navigation_waypoints:
            x_mm = int((column + 0.5) * CELL_SIZE_MM)
            y_mm = int((row + 0.5) * CELL_SIZE_MM)
            self.commands.put(f"NAV_WAYPOINT {x_mm},{y_mm}")
        self.commands.put("NAV_START")
        self.drive_button.configure(state=tk.DISABLED)
        self.stop_drive_button.configure(state=tk.NORMAL)
        self.status_label.configure(text="Wegpunkte werden an den Spike übertragen ...")

    def stop_navigation(self) -> None:
        self._clear_pending_commands()
        self.commands.put("STOP")
        self.stop_drive_button.configure(state=tk.DISABLED)
        self.status_label.configure(text="Stoppbefehl an den Spike gesendet.")

    def _clear_pending_commands(self) -> None:
        while True:
            try:
                self.commands.get_nowait()
            except queue.Empty:
                return

    def on_canvas_resize(self, event: tk.Event) -> None:
        self.draw_field(event.width, event.height)

    def draw_field(
        self,
        width: Optional[int] = None,
        height: Optional[int] = None,
    ) -> None:
        self.canvas.delete("all")
        canvas_width = max(width or self.canvas.winfo_width(), 1)
        canvas_height = max(height or self.canvas.winfo_height(), 1)
        margin = 52
        scale = min(
            (canvas_width - 2 * margin) / MAP_SIZE_MM,
            (canvas_height - 2 * margin) / MAP_SIZE_MM,
        )
        field_width = MAP_SIZE_MM * scale
        field_height = MAP_SIZE_MM * scale
        left = (canvas_width - field_width) / 2
        top = (canvas_height - field_height) / 2
        right = left + field_width
        bottom = top + field_height

        self.canvas.create_rectangle(
            left,
            top,
            right,
            bottom,
            fill="#f3f5f7",
            outline="#68727d",
            width=2,
        )

        cell_pixels = CELL_SIZE_MM * scale
        for (column, row), state in self.map_cells.items():
            cell_left = left + column * cell_pixels
            cell_top = bottom - (row + 1) * cell_pixels
            self.canvas.create_rectangle(
                cell_left,
                cell_top,
                cell_left + cell_pixels + 1,
                cell_top + cell_pixels + 1,
                fill="#263238" if state > 0 else "#cdebd5",
                outline="",
            )

        for x_mm in range(0, MAP_SIZE_MM + 1, 500):
            x = left + x_mm * scale
            self.canvas.create_line(x, top, x, bottom, fill="#c5ccd3")
            self.canvas.create_text(
                x,
                bottom + 16,
                text=str(x_mm),
                fill="#46515c",
            )

        for y_mm in range(0, MAP_SIZE_MM + 1, 500):
            y = bottom - y_mm * scale
            self.canvas.create_line(left, y, right, y, fill="#c5ccd3")
            self.canvas.create_text(
                left - 22,
                y,
                text=str(y_mm),
                fill="#46515c",
            )

        self.canvas.create_text(
            (left + right) / 2,
            bottom + 38,
            text=f"x (mm), Start bei {MAP_SIZE_MM // 2}",
            fill="#263238",
        )
        self.canvas.create_text(
            left - 38,
            (top + bottom) / 2,
            text="y (mm)",
            angle=90,
            fill="#263238",
        )

        route_points = []
        if self.position is not None:
            route_points.extend(
                (
                    left + self.position[0] * scale,
                    bottom - self.position[1] * scale,
                )
            )
        for column, row in self.route_cells:
            route_points.extend(
                (
                    left + (column + 0.5) * CELL_SIZE_MM * scale,
                    bottom - (row + 0.5) * CELL_SIZE_MM * scale,
                )
            )
        if len(route_points) >= 4:
            self.canvas.create_line(
                *route_points,
                fill="#2474d2",
                width=3,
                dash=(7, 4),
                arrow=tk.LAST,
            )

        if self.target_cell is not None:
            target_x = left + (self.target_cell[0] + 0.5) * CELL_SIZE_MM * scale
            target_y = bottom - (self.target_cell[1] + 0.5) * CELL_SIZE_MM * scale
            self.canvas.create_oval(
                target_x - 7,
                target_y - 7,
                target_x + 7,
                target_y + 7,
                fill="#2474d2",
                outline="#174c8a",
                width=2,
            )

        if self.position is None:
            return

        x_mm, y_mm = self.position
        robot_x = left + x_mm * scale
        robot_y = bottom - y_mm * scale
        radius = 7
        self.canvas.create_oval(
            robot_x - radius,
            robot_y - radius,
            robot_x + radius,
            robot_y + radius,
            fill="#e05252",
            outline="#8f2525",
            width=2,
        )
        heading_radians = self.heading * 3.141592653589793 / 180
        arrow_length = 24
        self.canvas.create_line(
            robot_x,
            robot_y,
            robot_x + arrow_length * math.sin(heading_radians),
            robot_y - arrow_length * math.cos(heading_radians),
            fill="#8f2525",
            width=3,
            arrow=tk.LAST,
        )

    def close(self) -> None:
        self.closing = True
        if self.hub_dialog is not None:
            self.hub_dialog.cancel()
        if self.worker is not None and self.worker.is_alive():
            self.stop_requested.set()
            self.status_label.configure(text="Messung wird beendet ...")
            return
        self.root.destroy()

    def select_hub(self, device: Optional[object]) -> None:
        self.hub_dialog = None
        self.selected_hub[0] = device
        self.selection_ready.set()
        if device is None:
            self.status_label.configure(text="Hub-Auswahl abgebrochen.")
            return
        name = getattr(device, "name", None) or "Pybricks-Hub"
        self.status_label.configure(text=f"Verbinde mit {name} ...")


class HubSelectionDialog(tk.Toplevel):
    def __init__(
        self,
        root: tk.Tk,
        devices: List[object],
        on_select: Callable[[Optional[object]], None],
    ) -> None:
        super().__init__(root)
        self.devices = devices
        self.on_select = on_select

        self.title("Spike-Hub auswählen")
        self.resizable(False, False)
        self.transient(root)
        self.protocol("WM_DELETE_WINDOW", self.cancel)

        frame = ttk.Frame(self, padding=12)
        frame.pack(fill=tk.BOTH, expand=True)
        ttk.Label(frame, text="Mehrere Pybricks-Hubs gefunden:").pack(anchor=tk.W)

        self.device_list = tk.Listbox(frame, width=58, height=min(len(devices), 8))
        self.device_list.pack(fill=tk.BOTH, expand=True, pady=8)
        for device in devices:
            name = getattr(device, "name", None) or "Pybricks-Hub"
            address = getattr(device, "address", "Adresse unbekannt")
            self.device_list.insert(tk.END, f"{name}  ({address})")
        self.device_list.selection_set(0)

        buttons = ttk.Frame(frame)
        buttons.pack(fill=tk.X)
        ttk.Button(buttons, text="Verbinden", command=self.select).pack(
            side=tk.RIGHT
        )
        ttk.Button(buttons, text="Abbrechen", command=self.cancel).pack(
            side=tk.RIGHT,
            padx=(0, 8),
        )

        self.grab_set()
        self.focus_set()

    def select(self) -> None:
        selection = self.device_list.curselection()
        if not selection:
            return
        self.on_select(self.devices[selection[0]])
        self.destroy()

    def cancel(self) -> None:
        self.on_select(None)
        self.destroy()


def main() -> None:
    root = tk.Tk()
    PositionWindow(root)
    root.mainloop()


if __name__ == "__main__":
    main()