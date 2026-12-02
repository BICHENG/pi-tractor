import importlib.util
import math
from pathlib import Path
import sys
import unittest


HAS_VISION_LIBRARIES = all(importlib.util.find_spec(name) for name in ("cv2", "numpy"))
if HAS_VISION_LIBRARIES:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cvpilot"))
    import numpy as np

    from course_map import CELL_MM, TURN_RADII, Map, Pose
    from course_trial import TrialBlocked
    from lidar_nav import CourseEvidence, Waypoint, forward_sweep, get_plan


class StraightGoals:
    direction = 1
    heading = 0

    def __init__(self, *goals):
        self.goals = goals

    def candidates(self, pose, radii):
        return ((goal, False) for goal in self.goals)


@unittest.skipUnless(HAS_VISION_LIBRARIES, "LiDAR navigation requires OpenCV and NumPy")
class LidarNavigationTest(unittest.TestCase):
    def setUp(self):
        self.grid = Map(np.ones((120, 120), bool), np.zeros((120, 120), bool), (-1200, -1200))
        self.pose = Pose(-95, 0, 0)

    def test_close_side_return_remains_in_plan_map(self):
        angle = np.linspace(0, math.tau, 144, endpoint=False)
        ring = 800 * np.column_stack((np.cos(angle), np.sin(angle)))
        side_hit = (-48, 134)
        scan = np.vstack((ring, side_hit))
        evidence = CourseEvidence()
        pose = Pose(-95, 0, 0)

        evidence.observe(pose, [scan, scan.copy()])

        x, y = np.rint((np.array(side_hit) - evidence.origin) / CELL_MM).astype(int)
        self.assertGreater(evidence.values[y, x], 0)
        self.assertFalse(evidence.grid().clear(pose))

    def test_plan_can_choose_another_steer_for_a_live_obstacle(self):
        points = np.array([(140, -137)])
        goal = Waypoint(155, 0, 0, radius=48)

        target, _, path = get_plan(self.grid, self.pose, StraightGoals(goal), TURN_RADII, points)

        first = path[0]
        self.assertLess(first.steer, 0)
        self.assertFalse(forward_sweep(self.grid, self.pose, TURN_RADII, points, first.travel, 0))
        self.assertTrue(forward_sweep(self.grid, self.pose, TURN_RADII, points, first.travel, first.steer))
        self.assertTrue(target.reached(path[-1].end))

    def test_live_returns_in_parked_margin_block_departure(self):
        points = np.array([(-48, 134)])
        goals = StraightGoals(Waypoint(580, 30, 0), Waypoint(140, 0, 0))

        with self.assertRaises(TrialBlocked):
            get_plan(self.grid, self.pose, goals, TURN_RADII, points)

    def test_clear_straight_can_use_far_goal(self):
        points = np.array([(800, 500)])
        far = Waypoint(580, 30, 0)
        goals = StraightGoals(far, Waypoint(140, 0, 0))

        target, _, path = get_plan(self.grid, self.pose, goals, TURN_RADII, points)

        self.assertEqual(target, far)
        self.assertGreater(sum(step.travel for step in path), 650)
        self.assertTrue(target.reached(path[-1].end))


if __name__ == "__main__":
    unittest.main()
