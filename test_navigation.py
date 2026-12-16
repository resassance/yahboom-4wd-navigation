import unittest
from pathlib import Path

from robot_navigation import Hardware, load_config

from navigation import Config, Navigator

OPEN = {45: 100, 68: 100, 90: 100, 112: 100, 135: 100}
BLOCKED = {**OPEN, 90: 13}
CLOSE = {45: 6, 68: 10, 90: 9, 112: 10, 135: 6}
INCOMPLETE = {**BLOCKED, 112: None}


class FakeHardware:
    def __init__(self, fronts=(13,), scans=(BLOCKED,), inspection=None, sides=()):
        self.fronts = iter(fronts)
        self.scans = iter(scans)
        self.inspection = inspection or {"label": "unknown", "source": "camera"}
        self.sides = iter(sides)
        self.runtime = 0
        self.commands = []
        self.maneuver = False

    def brake(self, reason):
        pass

    def forward_runtime_seconds(self):
        return self.runtime

    def ir_blocked(self):
        return False

    def available_turn_sides(self):
        return next(self.sides, {"left", "right"})

    def wait_for_retry(self, seconds):
        pass

    def front_distance(self):
        return next(self.fronts, 100)

    def scan(self, angles):
        return dict(next(self.scans, OPEN))

    def turn(self, angle):
        self.commands.append(("turn", angle))

    def set_maneuver_mode(self, mode):
        self.maneuver = mode

    def advance(self, duration):
        self.commands.append(("forward", round(duration, 6)))
        self.runtime += duration

    def inspect_obstacle(self):
        return dict(self.inspection)

    def push_obstacle(self, label, source):
        self.commands.append(("push", label, source))
        return "time_limit"

    def refine_obstacle_scan(self, scan):
        # Legacy callback: if navigation calls it, it may look for different openings.
        result = dict(scan)
        if self.inspection["label"] == "unknown":
            result[45] = 15
        return {"scan": result, "geometry": None}


class NavigationTests(unittest.TestCase):
    def make_nav(self, hardware, mode="bypass", assist=False, config=None):
        self.events = []
        nav = Navigator(
            config or Config(sensor_forward_offset_cm=11, auto_left_command_for_45_deg=40,
                   auto_right_command_for_45_deg=46, bypass_segment_seconds=1.15,
                   return_probe_seconds=2, return_extra_pulses=3),
            hardware, lambda event, **details: self.events.append(event),
            obstacle_mode=mode, ir_assist=assist,
        )
        nav.config.validate(require_geometry=True)
        return nav

    def finish_encounter(self, nav):
        for _ in range(200):
            self.assertTrue(nav.tick())
            if nav.phase == "cruise":
                return
        self.fail("encounter did not return to cruise")

    def test_timeout_then_obstacle_returns_to_original_line(self):
        for mode, assist in (("bypass", False), ("bypass", True), ("camera", True)):
            with self.subTest(mode=mode, assist=assist):
                hardware = FakeHardware(fronts=(None,), scans=(INCOMPLETE, BLOCKED, BLOCKED))
                nav = self.make_nav(hardware, mode, assist)
                nav.tick()
                nav.tick()
                self.assertEqual(hardware.commands, [])
                nav.tick()
                self.assertTrue(nav.path.active)
                self.assertTrue(hardware.maneuver)
                self.finish_encounter(nav)
                self.assertIn("path_return_complete", self.events)
                self.assertEqual(hardware.commands[-2:], [("turn", 46), ("turn", 46)])

    def test_clear_after_timeout_checks_front_before_moving(self):
        hardware = FakeHardware(fronts=(None, 100), scans=(OPEN,))
        nav = self.make_nav(hardware)
        nav.tick()
        nav.tick()
        self.assertEqual(hardware.commands, [])
        self.assertEqual(nav.phase, "cruise")
        nav.tick()
        self.assertEqual(hardware.commands[0][0], "forward")

    def test_timeout_does_not_widen_the_allowed_cruise_corridor(self):
        tight = {**OPEN, 90: 20}
        hardware = FakeHardware(fronts=(None,), scans=(tight, tight))
        nav = self.make_nav(hardware)
        nav.tick()
        nav.tick()
        self.assertTrue(nav.path.active)
        self.assertEqual(hardware.commands, [("turn", 46)])

    def test_healthy_ultrasound_route_retains_return_and_turn_sequence(self):
        hardware = FakeHardware()
        nav = self.make_nav(hardware)
        self.finish_encounter(nav)
        self.assertEqual([a for kind, a in hardware.commands if kind == "turn"],
                         [46, 46, -40, -40, -40, -40, 46, 46])
        self.assertAlmostEqual(hardware.runtime, 4.60)
        self.assertEqual(self.events.count("path_memory_start"), 1)
        self.assertEqual(self.events.count("path_return_complete"), 1)

    def test_field_profile_turns_and_drive_trim(self):
        config = load_config(Path(__file__).with_name("robot_config.json"), auto=True)
        drive = Hardware(config, lambda *args, **kwargs: None, None)
        drive.set_maneuver_mode(True)
        self.assertEqual(drive.forward_pwm(), (18, 10))
        drive.set_maneuver_mode(False)
        drive.monitored_distance = 100
        self.assertEqual(drive.forward_pwm(), (28, 20))
        hardware = FakeHardware(fronts=(9,), scans=(CLOSE,), sides=({"left"}, {"left"}))
        nav = Navigator(config, hardware, lambda *args, **kwargs: None,
                        obstacle_mode="bypass", ir_assist=True)
        for _ in range(4):
            self.assertTrue(nav.tick())
        self.assertEqual(hardware.commands,
                         [("turn", 46), ("turn", -42), ("turn", -42), ("turn", -42)])

    def test_ir_before_cross_retraces_turns_and_retries(self):
        for sign, free, command in ((1, {"right"}, 46), (-1, {"left"}, -42)):
            for phase in ("trajectory_align", "trajectory_cross"):
                with self.subTest(sign=sign, phase=phase):
                    hw = FakeHardware(fronts=(), scans=(), sides=[free] * 4)
                    config = load_config(Path(__file__).with_name("robot_config.json"), auto=True)
                    nav = self.make_nav(hw, assist=True, config=config)
                    nav.path.begin(0)
                    nav.path.lateral_seconds = sign * 1.5
                    nav.path.lateral_target_seconds = -sign * 0.3
                    nav.phase = phase
                    nav.heading = -90 * sign
                    nav.return_attempts = 1
                    for _ in range(4):
                        self.assertTrue(nav.tick())
                    self.assertEqual(hw.commands, [("turn", command)] * 2)
                    self.assertEqual(nav.phase, "trajectory_follow")
                    self.assertEqual(nav.return_attempts, 2)
                    self.assertAlmostEqual(nav.path.lateral_error_seconds, sign * 1.8)
                    self.assertNotIn("return_rollback_start", self.events)
                    self.finish_encounter(nav)
                    self.assertAlmostEqual(hw.runtime, 1.0 + 1.8)
                    self.assertIn("path_return_complete", self.events)

    def test_back_out_checks_each_turn(self):
        for sides, scans, steps in (([set()] * 3, (), 0),
                                    ([{"right"}] * 3 + [set()], (), 1),
                                    ([{"right"}] * 4, (OPEN, OPEN, CLOSE), 1)):
            hw = FakeHardware(fronts=(), scans=scans, sides=sides)
            nav = self.make_nav(hw, assist=True)
            nav.heading = -90
            nav.phase = "trajectory_align"
            nav.path.begin(0)
            nav.path.lateral_seconds = 1.5
            for _ in range(steps + 1):
                self.assertTrue(nav.tick())
            self.assertFalse(nav.tick())
            self.assertEqual(hw.commands, [("turn", 46)] * steps)

    def test_back_out_does_not_drive_into_blocked_route_or_exceed_limit(self):
        for scan, exhausted in ((CLOSE, False), (OPEN, True)):
            hw = FakeHardware(scans=(scan,))
            nav = self.make_nav(hw, assist=True)
            nav.phase = "trajectory_back_out"
            nav.path.begin(0)
            nav.path.lateral_seconds = 1.5
            nav.return_attempts = nav.config.max_return_attempts if exhausted else 1
            self.assertFalse(nav.tick())
            self.assertEqual(hw.commands, [])

    def test_ir_after_cross_step_still_requires_rollback(self):
        hw = FakeHardware(sides=[{"right"}] * 2)
        nav = self.make_nav(hw, assist=True)
        nav.heading = -90
        nav.phase = "trajectory_cross"
        nav.trajectory.cross_pulses.append(0.1)
        self.assertTrue(nav.tick())
        self.assertEqual(nav.phase, "trajectory_rollback")
        self.assertIn("return_rollback_start", self.events)

    def test_existing_ir_probe_and_fallback_are_preserved(self):
        hardware = FakeHardware(fronts=(9,), scans=(CLOSE,), sides=({"left"}, {"left"}))
        nav = self.make_nav(hardware, assist=True)
        nav.tick()
        nav.tick()
        nav.tick()
        nav.tick()
        self.assertEqual(hardware.commands,
                         [("turn", 46), ("turn", -40), ("turn", -40), ("turn", -40)])

    def test_camera_does_not_choose_bypass_side(self):
        for assist in (False, True):
            for label in ("dangerous", "unknown"):
                with self.subTest(assist=assist, label=label):
                    hardware = FakeHardware(inspection={
                        "label": label, "source": "camera", "edge_side": "left",
                        "distance_after_cm": 13, "distance_tolerance_cm": 2,
                    })
                    nav = self.make_nav(hardware, "camera", assist)
                    nav.tick()
                    self.assertEqual(hardware.commands[0], ("turn", 46))

    def test_blue_requires_explicit_push_authorization(self):
        for assist in (False, True):
            for authorized in (False, True):
                with self.subTest(assist=assist, authorized=authorized):
                    hardware = FakeHardware(scans=(OPEN if authorized else BLOCKED,),
                                            inspection={"label": "permitted", "source": "camera",
                                                        "push_authorized": authorized})
                    nav = self.make_nav(hardware, "camera", assist)
                    nav.tick()
                    self.assertEqual(hardware.commands[0],
                                     ("push", "permitted", "camera") if authorized else ("turn", 46))

    def test_camera_missing_does_not_prevent_ir_bypass_if_range_is_valid(self):
        hardware = FakeHardware(inspection={"label": "unknown", "source": "camera",
                                            "reason": "camera_error", "distance_valid": True})
        nav = self.make_nav(hardware, "camera", True)
        nav.tick()
        self.assertTrue(nav.path.active)
        self.assertEqual(nav.phase, "escape_ir_check")
