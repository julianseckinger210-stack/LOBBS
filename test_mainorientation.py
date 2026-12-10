import contextlib
import io
import unittest

from LOBBS.mainorientation import (
    find_grid_path,
    parse_cell_updates,
    parse_pose,
    parse_position,
    simplify_grid_path,
)
from LOBBS.mapping2d import (
    MAP_SIZE_MM,
    NavigationController,
    OccupancyGrid,
    integrate_odometry,
)
from LOBBS.position_math import calculate_position


class ParsePositionTests(unittest.TestCase):
    def test_parses_reader_position_line(self) -> None:
        self.assertEqual(parse_position("LOBBS_POS:123,456"), (123.0, 456.0))

    def test_parses_negative_and_decimal_coordinates(self) -> None:
        self.assertEqual(parse_position("LOBBS_POS:-12.5,+67.25"), (-12.5, 67.25))

    def test_ignores_non_position_output(self) -> None:
        self.assertIsNone(parse_position("mat([[123], [456]])"))

    def test_parses_mapping_pose_and_cell_batch(self) -> None:
        self.assertEqual(parse_pose("LOBBS_POSE:3000,3100,-90"), (3000, 3100, -90))
        self.assertEqual(
            parse_cell_updates("LOBBS_CELLS:3,4,-1;5,6,1"),
            [(3, 4, -1), (5, 6, 1)],
        )

    def test_rejects_out_of_range_map_cell(self) -> None:
        self.assertIsNone(parse_cell_updates("LOBBS_CELLS:240,4,1"))

    def test_map_protocol_accepts_new_12_meter_edge(self) -> None:
        self.assertEqual(MAP_SIZE_MM, 12000)
        self.assertEqual(parse_cell_updates("LOBBS_CELLS:239,239,1"), [(239, 239, 1)])


class PositionMathTests(unittest.TestCase):
    def test_sensor_distances_reconstruct_known_field_position(self) -> None:
        position = calculate_position(
            distance_front=665,
            distance_right=1468,
            distance_back=168,
            distance_left=268,
        )
        self.assertEqual(position, (400.0, 250.0))


class MappingTests(unittest.TestCase):
    def test_odometry_moves_forward_and_fuses_heading(self) -> None:
        x, y, heading = integrate_odometry(3000, 3000, 0, 360, 360, 0)
        self.assertAlmostEqual(x, 3000)
        self.assertAlmostEqual(y, 3000 + 62.6 * 3.141592653589793)
        self.assertAlmostEqual(heading, 0)

    def test_occupancy_grid_marks_ray_endpoint_as_obstacle(self) -> None:
        grid = OccupancyGrid()
        grid.update_ray(3000, 3000, 0, 200)
        self.assertEqual(grid.state_at(60, 64), 1)

    def test_repeated_clear_rays_mark_cells_free_without_obstacle(self) -> None:
        grid = OccupancyGrid()
        for _ in range(2):
            grid.update_ray(1000, 1000, 0, 500, hit=False)

        self.assertEqual(grid.state_at(20, 25), -1)
        self.assertEqual(grid.state_at(20, 30), -1)

    def test_planner_routes_around_inflated_obstacles(self) -> None:
        obstacles = {(30, row): 1 for row in range(25, 36)}
        path = find_grid_path((20, 30), (40, 30), obstacles)

        self.assertIsNotNone(path)
        self.assertEqual(path[-1], (40, 30))
        self.assertTrue(any(row < 21 or row > 39 for _, row in path))
        self.assertEqual(simplify_grid_path([(1, 1), (2, 1), (3, 1)]), [(3, 1)])


class NavigationTests(unittest.TestCase):
    class Motor:
        def __init__(self) -> None:
            self.speed = None
            self.braked = False

        def run(self, speed: int) -> None:
            self.speed = speed
            self.braked = False

        def brake(self) -> None:
            self.speed = 0
            self.braked = True

    class Stopwatch:
        def __init__(self) -> None:
            self.now = 0

        def time(self) -> int:
            return self.now

    def setUp(self) -> None:
        self.left = self.Motor()
        self.right = self.Motor()
        self.stopwatch = self.Stopwatch()
        self.navigation = NavigationController(
            self.left,
            self.right,
            self.stopwatch,
        )

    def test_drives_toward_waypoint(self) -> None:
        self.navigation.process_command("NAV_WAYPOINT 3000,3500")
        self.navigation.process_command("NAV_START")

        self.navigation.update(3000, 3000, 0, [1000, 1000, 1000, 1000])

        self.assertEqual(self.left.speed, 360)
        self.assertEqual(self.right.speed, 360)

    def test_stops_for_front_obstacle(self) -> None:
        self.navigation.process_command("NAV_WAYPOINT 3000,3500")
        self.navigation.process_command("NAV_START")

        with contextlib.redirect_stdout(io.StringIO()):
            self.navigation.update(3000, 3000, 0, [200, 1000, 1000, 1000])

        self.assertFalse(self.navigation.active)
        self.assertTrue(self.left.braked)
        self.assertTrue(self.right.braked)

    def test_stops_when_heartbeat_times_out(self) -> None:
        self.navigation.process_command("NAV_WAYPOINT 3000,3500")
        self.navigation.process_command("NAV_START")
        self.stopwatch.now = 1501

        with contextlib.redirect_stdout(io.StringIO()):
            self.navigation.update(3000, 3000, 0, [1000, 1000, 1000, 1000])

        self.assertFalse(self.navigation.active)
        self.assertTrue(self.left.braked)
        self.assertTrue(self.right.braked)


if __name__ == "__main__":
    unittest.main()
