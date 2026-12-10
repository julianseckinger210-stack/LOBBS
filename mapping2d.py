"""Build and stream a 2D occupancy map using the Spike and four ToF sensors."""

import math


MAP_SIZE_MM = 12000
CELL_SIZE_MM = 50
GRID_WIDTH = MAP_SIZE_MM // CELL_SIZE_MM
MAP_ORIGIN_MM = MAP_SIZE_MM // 2
WHEEL_DIAMETER_MM = 62.6
AXLE_TRACK_MM = 156
MAX_SENSOR_RANGE_MM = 2000
SENSOR_LAYOUT = (
    (0, 85, 0),
    (132, 0, 90),
    (0, -82, 180),
    (-132, 0, 270),
)

_UNKNOWN_VALUE = 128
_MIN_VALUE = 48
_MAX_VALUE = 208
NAV_DRIVE_SPEED = 360
NAV_TURN_SPEED = 220
NAV_STOP_DISTANCE_MM = 250
NAV_WAYPOINT_TOLERANCE_MM = 35
NAV_WATCHDOG_MS = 1500


def wrap_angle(angle):
    return (angle + 180) % 360 - 180


def integrate_odometry(
    x_mm,
    y_mm,
    heading_deg,
    left_delta_deg,
    right_delta_deg,
    imu_heading_deg,
    imu_weight=0.85,
):
    left_distance = left_delta_deg * math.pi * WHEEL_DIAMETER_MM / 360
    right_distance = right_delta_deg * math.pi * WHEEL_DIAMETER_MM / 360

    encoder_turn = math.degrees(
        (left_distance - right_distance) / AXLE_TRACK_MM
    )
    predicted_heading = heading_deg + encoder_turn
    heading_error = wrap_angle(imu_heading_deg - predicted_heading)
    new_heading = predicted_heading + imu_weight * heading_error
    midpoint_heading = heading_deg + wrap_angle(new_heading - heading_deg) / 2
    distance = (left_distance + right_distance) / 2
    heading_radians = math.radians(midpoint_heading)

    return (
        x_mm + distance * math.sin(heading_radians),
        y_mm + distance * math.cos(heading_radians),
        wrap_angle(new_heading),
    )


class OccupancyGrid:
    def __init__(self):
        self._values = bytearray(GRID_WIDTH * GRID_WIDTH)
        for index in range(len(self._values)):
            self._values[index] = _UNKNOWN_VALUE

    @staticmethod
    def _cell_state(value):
        if value <= 112:
            return -1
        if value >= 144:
            return 1
        return 0

    def state_at(self, column, row):
        if not (0 <= column < GRID_WIDTH and 0 <= row < GRID_WIDTH):
            return 0
        return self._cell_state(self._values[row * GRID_WIDTH + column])

    def _update_cell(self, column, row, change):
        if not (0 <= column < GRID_WIDTH and 0 <= row < GRID_WIDTH):
            return None

        index = row * GRID_WIDTH + column
        previous_state = self._cell_state(self._values[index])
        self._values[index] = max(
            _MIN_VALUE,
            min(_MAX_VALUE, self._values[index] + change),
        )
        current_state = self._cell_state(self._values[index])
        if current_state != previous_state:
            return column, row, current_state
        return None

    def update_ray(self, origin_x, origin_y, heading_deg, distance_mm, hit=True):
        distance_mm = min(max(distance_mm, 0), MAX_SENSOR_RANGE_MM)
        angle = math.radians(heading_deg)
        direction_x = math.sin(angle)
        direction_y = math.cos(angle)
        updates = []
        previous_cell = None
        free_distance = max(0, distance_mm - CELL_SIZE_MM // 2) if hit else distance_mm

        for sample in range(0, int(free_distance) + 1, CELL_SIZE_MM // 2):
            x = origin_x + direction_x * sample
            y = origin_y + direction_y * sample
            column = int(x // CELL_SIZE_MM)
            row = int(y // CELL_SIZE_MM)
            cell = (column, row)
            if cell == previous_cell:
                continue
            previous_cell = cell
            update = self._update_cell(column, row, -8)
            if update is not None:
                updates.append(update)

        if hit:
            endpoint_x = origin_x + direction_x * distance_mm
            endpoint_y = origin_y + direction_y * distance_mm
            column = int(endpoint_x // CELL_SIZE_MM)
            row = int(endpoint_y // CELL_SIZE_MM)
            update = self._update_cell(column, row, 16)
            if update is not None:
                updates.append(update)

        return updates


def _map_sensor_origin(x_mm, y_mm, heading_deg, offset_x, offset_y):
    heading = math.radians(heading_deg)
    return (
        x_mm + offset_x * math.cos(heading) + offset_y * math.sin(heading),
        y_mm - offset_x * math.sin(heading) + offset_y * math.cos(heading),
    )


def _emit_cell_updates(updates):
    chunk_size = 12
    for start in range(0, len(updates), chunk_size):
        chunk = updates[start : start + chunk_size]
        payload = ";".join(
            "{},{},{}".format(column, row, state)
            for column, row, state in chunk
        )
        print("LOBBS_CELLS:" + payload)


class NavigationController:
    def __init__(self, left_motor, right_motor, stopwatch):
        self.left_motor = left_motor
        self.right_motor = right_motor
        self.stopwatch = stopwatch
        self.waypoints = []
        self.waypoint_index = 0
        self.active = False
        self.last_heartbeat = stopwatch.time()

    def process_command(self, command):
        command = command.strip()
        if command == "HB":
            self.last_heartbeat = self.stopwatch.time()
        elif command == "NAV_CLEAR":
            self.stop()
            self.waypoints = []
            self.waypoint_index = 0
        elif command.startswith("NAV_WAYPOINT "):
            coordinates = command[len("NAV_WAYPOINT ") :].split(",")
            if len(coordinates) != 2:
                print("LOBBS_STATUS:Ungueltiger Wegpunkt ignoriert.")
                return
            try:
                self.waypoints.append(
                    (float(coordinates[0]), float(coordinates[1]))
                )
            except ValueError:
                print("LOBBS_STATUS:Ungueltiger Wegpunkt ignoriert.")
        elif command == "NAV_START":
            if self.waypoints:
                self.waypoint_index = 0
                self.last_heartbeat = self.stopwatch.time()
                self.active = True
                print("LOBBS_STATUS:Zielfahrt gestartet.")
            else:
                print("LOBBS_STATUS:Keine Wegpunkte zum Anfahren.")
        elif command == "STOP":
            self.stop()
            self.waypoints = []
            self.waypoint_index = 0
            print("LOBBS_NAV_STOPPED")

    def stop(self):
        self.active = False
        self.left_motor.brake()
        self.right_motor.brake()

    def update(self, x_mm, y_mm, heading_deg, distances):
        if not self.active:
            return

        if self.stopwatch.time() - self.last_heartbeat > NAV_WATCHDOG_MS:
            self.stop()
            self.waypoints = []
            print("LOBBS_STATUS:BLE-Watchdog: Fahrt sicherheitshalber gestoppt.")
            print("LOBBS_NAV_STOPPED")
            return

        if any(30 <= distance < 160 for distance in distances):
            self.stop()
            self.waypoints = []
            print("LOBBS_STATUS:Hindernis zu nah zum sicheren Rangieren.")
            print("LOBBS_NAV_STOPPED")
            return

        target_x, target_y = self.waypoints[self.waypoint_index]
        delta_x = target_x - x_mm
        delta_y = target_y - y_mm
        distance_to_target = math.sqrt(delta_x * delta_x + delta_y * delta_y)
        if distance_to_target <= NAV_WAYPOINT_TOLERANCE_MM:
            self.left_motor.brake()
            self.right_motor.brake()
            self.waypoint_index += 1
            print("LOBBS_WP_DONE")
            if self.waypoint_index >= len(self.waypoints):
                self.active = False
                self.waypoints = []
                print("LOBBS_NAV_DONE")
            return

        target_heading = math.degrees(math.atan2(delta_x, delta_y))
        heading_error = wrap_angle(target_heading - heading_deg)
        if abs(heading_error) > 8:
            direction = 1 if heading_error > 0 else -1
            self.left_motor.run(direction * NAV_TURN_SPEED)
            self.right_motor.run(-direction * NAV_TURN_SPEED)
            return

        front_distance = distances[0]
        if 30 <= front_distance < NAV_STOP_DISTANCE_MM:
            self.stop()
            self.waypoints = []
            print("LOBBS_STATUS:Hindernis vor dem Roboter: Route gestoppt.")
            print("LOBBS_NAV_STOPPED")
            return

        correction = max(-120, min(120, heading_error * 4))
        self.left_motor.run(NAV_DRIVE_SPEED + correction)
        self.right_motor.run(NAV_DRIVE_SPEED - correction)


def _poll_host_commands(read_input_byte, navigation, buffer):
    while True:
        value = read_input_byte()
        if value is None:
            return buffer

        character = chr(value) if isinstance(value, int) else value
        if character in ("\r", "\n"):
            if buffer:
                navigation.process_command(buffer)
                buffer = ""
        elif len(buffer) < 80:
            buffer += character
        else:
            buffer = ""
            print("LOBBS_STATUS:Zu langer Steuerbefehl verworfen.")


def main():
    from pybricks.hubs import PrimeHub
    from pybricks.parameters import Direction, Port
    from pybricks.pupdevices import Motor
    from pybricks.tools import StopWatch, read_input_byte, wait

    from pupremote_hub import PUPRemoteHub

    hub = PrimeHub()
    left_motor = Motor(Port.B, Direction.COUNTERCLOCKWISE)
    right_motor = Motor(Port.D)

    for _ in range(100):
        if hub.imu.ready():
            break
        wait(50)
    else:
        raise RuntimeError("Die Spike-IMU wurde nicht rechtzeitig bereit.")

    left_motor.reset_angle(0)
    right_motor.reset_angle(0)
    previous_left_angle = left_motor.angle()
    previous_right_angle = right_motor.angle()
    imu_reference = hub.imu.heading()

    print("LOBBS_STATUS:Warte auf ESP32 an Port F ...")
    for _ in range(20):
        try:
            esp32 = PUPRemoteHub(Port.F)
            break
        except OSError as error:
            if not error.args or error.args[0] != 19:
                raise
            wait(500)
    else:
        raise RuntimeError(
            "Kein PUPRemote-ESP32 an Port F. ESP32-Programm und Kabel prüfen."
        )

    esp32.add_channel("chdst", "HHHH")
    print("LOBBS_STATUS:2D-Mapping gestartet; Startposition ist Kartenmitte.")

    x_mm = MAP_ORIGIN_MM
    y_mm = MAP_ORIGIN_MM
    heading_deg = 0
    grid = OccupancyGrid()
    stopwatch = StopWatch()
    stopwatch.reset()
    navigation = NavigationController(left_motor, right_motor, stopwatch)
    input_buffer = ""

    try:
        while True:
            input_buffer = _poll_host_commands(
                read_input_byte,
                navigation,
                input_buffer,
            )

            left_angle = left_motor.angle()
            right_angle = right_motor.angle()
            left_delta = left_angle - previous_left_angle
            right_delta = right_angle - previous_right_angle
            previous_left_angle = left_angle
            previous_right_angle = right_angle

            imu_heading = wrap_angle(hub.imu.heading() - imu_reference)
            x_mm, y_mm, heading_deg = integrate_odometry(
                x_mm,
                y_mm,
                heading_deg,
                left_delta,
                right_delta,
                imu_heading,
            )

            distances = esp32.call("chdst")
            updates = []
            for distance, (offset_x, offset_y, relative_heading) in zip(
                distances,
                SENSOR_LAYOUT,
            ):
                if distance < 30:
                    continue

                sensor_x, sensor_y = _map_sensor_origin(
                    x_mm,
                    y_mm,
                    heading_deg,
                    offset_x,
                    offset_y,
                )
                hit = distance <= MAX_SENSOR_RANGE_MM
                updates.extend(
                    grid.update_ray(
                        sensor_x,
                        sensor_y,
                        heading_deg + relative_heading,
                        min(distance, MAX_SENSOR_RANGE_MM),
                        hit=hit,
                    )
                )

            if updates:
                _emit_cell_updates(updates)

            navigation.update(
                x_mm,
                y_mm,
                heading_deg,
                distances,
            )
            print(
                "LOBBS_POSE:{:.1f},{:.1f},{:.1f}".format(
                    x_mm,
                    y_mm,
                    heading_deg,
                )
            )
            wait(100)
    finally:
        navigation.stop()


if __name__ == "__main__":
    main()
