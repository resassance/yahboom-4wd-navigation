import math
from dataclasses import replace


def side_wall_distance(scan, side, config):
    outer = config.servo_max_deg if side == "left" else config.servo_min_deg
    angles = (outer, round((outer + 90) / 2))
    projections = []
    for angle in angles:
        distance = scan.get(angle)
        if abs(angle - 90) < 10 or type(distance) not in (int, float) or not 0 < distance < config.max_distance_cm:
            return None
        projections.append(distance * abs(math.sin(math.radians(angle - 90))))
    if abs(projections[0] - projections[1]) > 2:
        return None
    return sum(projections) / 2


class PathMemory:
    def __init__(self, config, emit):
        self.config = config
        self.emit = emit
        self.active = False
        self.lateral_seconds = 0.0
        self.lateral_target_seconds = 0.0
        self.forward_seconds = 0.0
        self.runtime = 0.0
        self.segments = []
        self.side_wall_origin_cm = None
        self.range_anchor = None

    def begin(self, runtime):
        if self.active:
            return
        self.active = True
        self.runtime = runtime
        self.lateral_seconds = 0.0
        self.lateral_target_seconds = 0.0
        self.forward_seconds = 0.0
        self.segments = []
        self.side_wall_origin_cm = None
        self.range_anchor = None
        self.emit("path_memory_start", **self.details())

    @property
    def lateral_error_seconds(self):
        return self.lateral_seconds - self.lateral_target_seconds

    def details(self):
        speed = self.config.drive_speed_cm_s
        return {
            "path_active": self.active,
            "lateral_drive_seconds": round(self.lateral_seconds, 6),
            "lateral_target_seconds": round(self.lateral_target_seconds, 6),
            "lateral_error_seconds": round(self.lateral_error_seconds, 6),
            "forward_drive_seconds": round(self.forward_seconds, 6),
            "lateral_estimate_cm": None if speed is None else round(self.lateral_seconds * speed, 3),
            "forward_estimate_cm": None if speed is None else round(self.forward_seconds * speed, 3),
            "position_source": "motor_time_with_range_corrections" if any(segment["kind"] == "range_correction" for segment in self.segments) else "motor_time_estimate",
        }

    def update(self, runtime, heading):
        delta = max(0.0, runtime - self.runtime)
        self.runtime = runtime
        if not self.active or delta <= 0:
            return
        self.lateral_seconds += delta * math.sin(math.radians(heading))
        self.forward_seconds += delta * math.cos(math.radians(heading))
        if self.segments and self.segments[-1]["kind"] == "drive" and self.segments[-1]["heading_deg"] == heading:
            self.segments[-1]["motor_seconds"] += delta
        else:
            self.segments.append({"kind": "drive", "heading_deg": heading, "motor_seconds": delta})
        self.emit("path_progress", heading_deg=heading, motor_seconds=round(delta, 6), **self.details())

    def record_turn(self, previous, heading):
        self.range_anchor = None
        if self.active:
            self.segments.append({"kind": "turn", "from_deg": previous, "to_deg": heading})
            self.emit("path_turn", from_deg=previous, to_deg=heading, **self.details())

    def observe_scan(self, scan, runtime, heading):
        side = self.config.side_wall_reference
        if side is not None:
            if self.active and abs(heading) < 0.01:
                self.observe_side_wall(scan, side)
            return
        reference = self.config.range_reference_heading_deg
        if not self.active or reference is None or abs(heading - reference) > 0.01:
            self.range_anchor = None
            return
        rays = [(angle, scan.get(angle)) for angle in (68, 90, 112)]
        if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 < value <= self.config.max_distance_cm for _, value in rays):
            self.range_anchor = None
            return
        front = scan[90]
        if any(abs(value * math.cos(math.radians(90 - angle)) - front) > 2 for angle, value in rays):
            self.range_anchor = None
            self.emit("path_range_rejected", reason="reference_not_planar", heading_deg=heading)
            return
        anchor = self.range_anchor
        self.range_anchor = (front, runtime, heading)
        if anchor is None or anchor[2] != heading:
            return
        elapsed = runtime - anchor[1]
        if elapsed <= 0:
            return
        measured = anchor[0] - front
        expected = elapsed * self.config.drive_speed_cm_s
        if not 0 <= measured <= expected * 1.5 + 1 or abs(measured - expected) > max(2, expected * 0.5):
            self.emit("path_range_rejected", reason="inconsistent_reference_motion", measured_cm=measured, expected_cm=expected)
            return
        correction = measured / self.config.drive_speed_cm_s - elapsed
        self.lateral_seconds += correction * math.sin(math.radians(heading))
        self.forward_seconds += correction * math.cos(math.radians(heading))
        self.segments.append({"kind": "range_correction", "heading_deg": heading, "correction_seconds": correction})
        self.emit("path_range_correction", measured_cm=measured, expected_cm=expected, reference_heading_deg=heading, **self.details())

    def observe_side_wall(self, scan, side):
        distance = side_wall_distance(scan, side, self.config)
        if distance is None:
            self.emit("path_range_rejected", reason="side_wall_rays_disagree_or_invalid", side=side)
            return
        if self.side_wall_origin_cm is None:
            if not self.segments:
                self.side_wall_origin_cm = distance
                self.emit("side_wall_origin", side=side, distance_cm=distance)
            return
        if not self.segments:
            return
        speed = self.config.drive_speed_cm_s
        measured = (distance - self.side_wall_origin_cm) * (1 if side == "left" else -1)
        predicted = self.lateral_seconds * speed
        error = measured - predicted
        if abs(error) <= 2:
            return
        if abs(error) > max(3, abs(predicted) * 0.35):
            self.emit("path_range_rejected", reason="inconsistent_side_wall", side=side, measured_cm=measured, expected_cm=predicted)
            return
        self.lateral_seconds = measured / speed
        self.segments.append({"kind": "range_correction", "side": side, "correction_seconds": error / speed})
        self.emit("path_range_correction", side=side, measured_cm=measured, expected_cm=predicted, **self.details())

    def complete(self):
        self.active = False
        self.range_anchor = None
        self.emit("path_return_complete", segments=self.segments, **self.details())


class TrajectoryReturn:
    def __init__(self, navigator):
        self.nav = navigator
        self.follow_started = 0.0
        self.follow_seconds = navigator.config.return_probe_seconds
        self.observed_runtime = 0.0
        self.follow_observation_seconds = navigator.config.bypass_observation_seconds
        self.pending_phase = None
        self.cross_pulses = []
        self.rollback_free = set()

    def start(self, scan=None, retry=False):
        n = self.nav
        if retry and not n.begin_return_attempt():
            return False
        n.segment_started_runtime = None
        n.hardware.brake("trajectory_return_start")
        n.update_progress()
        if not retry and abs(n.path.lateral_seconds) > n.config.return_tolerance_seconds:
            extra = n.config.return_extra_pulses * n.config.step_seconds
            if extra:
                n.path.lateral_target_seconds = -math.copysign(extra, n.path.lateral_seconds)
        self.cross_pulses.clear()
        self.follow_seconds = n.config.return_retry_seconds if retry and n.ir_assist else n.config.return_probe_seconds
        self.follow_started = n.hardware.forward_runtime_seconds()
        self.observed_runtime = self.follow_started
        self.follow_observation_seconds = n.observation_interval_for(scan)
        n.phase = "trajectory_follow" if abs(n.path.lateral_error_seconds) > n.config.return_tolerance_seconds else "trajectory_restore"
        n.emit("trajectory_return_start", return_attempt=n.return_attempts, follow_seconds=self.follow_seconds,
               observation_seconds=self.follow_observation_seconds, **n.path.details())
        return True

    def wait(self, phase, reason):
        n = self.nav
        n.hardware.brake(reason)
        n.update_progress()
        if phase != "trajectory_wait":
            self.pending_phase = phase
        self.observed_runtime = -max(n.config.bypass_observation_seconds, self.follow_observation_seconds)
        n.phase = "trajectory_wait"
        n.transition("waiting", reason=reason)
        n.emit("trajectory_return_wait", resume_phase=phase, reason=reason, **n.path.details())
        return True

    def turn(self, target, scan, phase):
        n = self.nav
        if abs(n.heading - target) < 0.01:
            return True
        n.turn_towards(target, scan, "returning_to_trajectory")
        if n.phase == "waiting":
            if n.ir_assist and phase in ("trajectory_restore", "trajectory_back_out"):
                return n.halt(n.waiting_reason)
            resume = "trajectory_back_out" if phase == "trajectory_align" else phase
            return self.wait(resume, n.waiting_reason)
        return True

    def cross_clearance(self, scan):
        from navigation import route_clearance

        n = self.nav
        radius = math.hypot(n.config.robot_width_cm, n.config.robot_length_cm) / 2
        depth = n.config.resume_distance_cm
        if n.config.drive_speed_cm_s is not None:
            depth = max(depth, abs(n.path.lateral_error_seconds) * n.config.drive_speed_cm_s + radius - n.config.sensor_forward_offset_cm + n.config.clearance_margin_cm)
        corridor_config = replace(n.config, robot_width_cm=2 * radius)
        clear, details = route_clearance(scan, corridor_config, depth)
        n.emit("trajectory_cross_corridor", clear=clear, **details)
        return clear, details

    def confirmed_blocked(self):
        n = self.nav
        both = {"left", "right"}
        free = n.hardware.available_turn_sides()
        if free == both:
            return set()
        n.hardware.brake("return_ir_recheck")
        n.hardware.wait_for_retry(n.config.sample_interval_seconds)
        return both - n.hardware.available_turn_sides()

    def cancel_cross(self, reason, blocked):
        n = self.nav
        n.hardware.brake(reason)
        if not self.cross_pulses and reason == "cross_ir_blocked":
            n.phase = "trajectory_back_out"
            n.emit("return_before_cross_blocked", heading_deg=n.heading, blocked=sorted(blocked), **n.path.details())
            return True
        self.rollback_free = {"left", "right"} - blocked
        n.phase = "trajectory_rollback"
        n.emit("return_rollback_start", reason=reason, blocked=sorted(blocked),
               pulses=len(self.cross_pulses), **n.path.details())
        return True

    def rollback_tick(self):
        n = self.nav
        free = n.hardware.available_turn_sides()
        if self.rollback_free - free:
            return n.halt("rollback_new_ir_obstacle")
        self.rollback_free = free
        if not self.cross_pulses:
            if free != {"left", "right"}:
                return n.halt("rollback_rotation_ir_blocked")
            n.emit("return_rollback_complete", **n.path.details())
            n.phase = "trajectory_back_out"
            return True
        requested = self.cross_pulses[-1]
        elapsed = n.hardware.reverse_step(requested)
        if not isinstance(elapsed, (float, int)) or not math.isfinite(elapsed) or elapsed <= 0:
            return n.halt("rollback_duration_unknown")
        self.cross_pulses.pop()
        n.path.range_anchor = None
        n.path.lateral_seconds -= elapsed * math.sin(math.radians(n.heading))
        n.path.forward_seconds -= elapsed * math.cos(math.radians(n.heading))
        n.path.segments.append({"kind": "reverse", "heading_deg": n.heading, "motor_seconds": elapsed})
        n.emit("return_rollback_step", requested_seconds=requested, actual_seconds=elapsed,
               remaining_pulses=len(self.cross_pulses), **n.path.details())
        return True

    def tick(self):
        from navigation import route_clearance, scan_valid

        n = self.nav
        if n.phase == "trajectory_rollback":
            if not n.heading_known or abs(n.heading) != 90:
                return n.halt("rollback_heading_unknown")
            return self.rollback_tick()
        if n.phase == "trajectory_wait":
            n.hardware.wait_for_retry(n.config.retry_pause_seconds)
            n.phase = self.pending_phase
            return True
        if not n.heading_known:
            return self.wait(n.phase, "heading_unknown")
        if n.phase == "trajectory_follow":
            if abs(n.heading) > 0.01:
                return self.wait("trajectory_back_out", "unexpected_follow_heading")
            runtime = n.hardware.forward_runtime_seconds()
            if runtime - self.follow_started >= self.follow_seconds - 1e-6:
                n.hardware.brake("trajectory_inward_probe")
                n.update_progress()
                n.phase = "trajectory_align"
                return True
            if runtime - self.observed_runtime >= self.follow_observation_seconds - 1e-6:
                scan = n.scan()
                self.observed_runtime = n.hardware.forward_runtime_seconds()
                clear, details = route_clearance(scan, n.config)
                if not clear:
                    return self.wait("trajectory_follow", details["reason"])
                self.follow_observation_seconds = n.observation_interval_for(scan)
            front = n.hardware.front_distance()
            n.update_progress()
            if front is None or front <= n.config.forward_threshold():
                return self.wait("trajectory_align", "invalid_front_measurement" if front is None else "trajectory_front_obstacle")
            runtime = n.hardware.forward_runtime_seconds()
            until_probe = self.follow_started + self.follow_seconds - runtime
            until_scan = self.observed_runtime + self.follow_observation_seconds - runtime
            n.hardware.advance(min(n.config.forward_interval(front), max(1e-6, min(until_probe, until_scan))))
            return True
        if n.phase == "trajectory_cross":
            if n.ir_assist:
                blocked = self.confirmed_blocked()
                if blocked:
                    return self.cancel_cross("cross_ir_blocked", blocked)
            lateral_error = n.path.lateral_error_seconds
            remaining = abs(lateral_error)
            target = -90 if lateral_error > 0 else 90
            if remaining <= n.config.return_tolerance_seconds:
                n.hardware.brake("trajectory_lateral_target_reached")
                n.update_progress()
                n.phase = "trajectory_restore"
                return True
            if abs(n.heading - target) > 0.01:
                return self.wait("trajectory_restore", "return_direction_mismatch")
            if n.hardware.forward_runtime_seconds() - self.observed_runtime >= n.config.bypass_observation_seconds:
                scan = n.scan()
                self.observed_runtime = n.hardware.forward_runtime_seconds()
                if n.ir_assist and not scan_valid(scan, n.config):
                    scan = n.scan()
                    if not scan_valid(scan, n.config):
                        return n.halt("invalid_trajectory_scan")
                clear, details = self.cross_clearance(scan)
                if not clear:
                    if n.ir_assist:
                        return self.cancel_cross(details["reason"], set())
                    return self.wait("trajectory_back_out", details["reason"])
            lateral_error = n.path.lateral_error_seconds
            remaining = abs(lateral_error)
            new_target = -90 if lateral_error > 0 else 90
            if remaining <= n.config.return_tolerance_seconds or new_target != target:
                n.phase = "trajectory_restore"
                return True
            front = n.hardware.front_distance()
            n.update_progress()
            if n.ir_assist and front is None:
                front = n.hardware.front_distance()
                if front is None:
                    return n.halt("invalid_front_measurement")
            if front is None or front <= n.config.forward_threshold():
                if n.ir_assist:
                    return self.cancel_cross("trajectory_cross_obstacle", set())
                return self.wait("trajectory_cross" if front is None else "trajectory_back_out", "invalid_front_measurement" if front is None else "trajectory_cross_obstacle")
            before = n.hardware.forward_runtime_seconds() if n.ir_assist else None
            try:
                n.hardware.advance(min(n.config.step_seconds, remaining))
            finally:
                n.hardware.brake("trajectory_cross_step")
                n.update_progress()
            if n.ir_assist:
                duration = n.hardware.forward_runtime_seconds() - before
                if not 0 < duration <= 0.5:
                    return n.halt("cross_duration_unknown")
                self.cross_pulses.append(duration)
            return True
        phase = n.phase
        scan = n.scan()
        if n.ir_assist and not scan_valid(scan, n.config):
            scan = n.scan()
            if not scan_valid(scan, n.config):
                return n.halt("invalid_trajectory_scan")
        if not scan_valid(scan, n.config):
            return self.wait(phase, "invalid_trajectory_scan")
        if phase == "trajectory_align":
            lateral_error = n.path.lateral_error_seconds
            if abs(lateral_error) <= n.config.return_tolerance_seconds:
                n.phase = "trajectory_restore"
                return True
            target = -90 if lateral_error > 0 else 90
            if abs(n.heading - target) > 0.01:
                if n.ir_assist:
                    side = "left" if target < 0 else "right"
                    if side not in n.hardware.available_turn_sides():
                        n.emit("return_ir_veto", side=side, heading_deg=n.heading)
                        if n.heading == 0:
                            return self.start(scan, retry=True)
                        n.phase = "trajectory_back_out"
                        return True
                return self.turn(target, scan, phase)
            self.cross_pulses.clear()
            if n.ir_assist:
                blocked = self.confirmed_blocked()
                if blocked:
                    return self.cancel_cross("cross_ir_blocked", blocked)
            clear, details = self.cross_clearance(scan)
            if not clear:
                n.phase = "trajectory_back_out"
                return True
            n.phase = "trajectory_cross"
            self.observed_runtime = n.hardware.forward_runtime_seconds()
            n.emit("trajectory_cross_start", **n.path.details())
            return True
        if phase in ("trajectory_back_out", "trajectory_restore"):
            if abs(n.heading) > 0.01:
                if n.ir_assist and phase == "trajectory_back_out":
                    turn_side = "left" if n.heading > 0 else "right"
                    if turn_side not in n.hardware.available_turn_sides():
                        return n.halt("back_out_rotation_ir_blocked")
                if n.ir_assist and phase == "trajectory_restore":
                    blocked = self.confirmed_blocked()
                    if blocked:
                        if abs(n.heading) == 90:
                            return self.cancel_cross("restore_ir_blocked", blocked)
                        return n.halt("restore_ir_blocked")
                return self.turn(0, scan, phase)
            if phase == "trajectory_back_out":
                if n.ir_assist:
                    clear, details = route_clearance(scan, n.config)
                    if not clear:
                        return n.halt(details["reason"])
                return self.start(scan, retry=True)
            clear, details = route_clearance(scan, n.config, n.config.resume_distance_cm)
            if not clear:
                return self.wait(phase, details["reason"])
            if abs(n.path.lateral_error_seconds) > n.config.return_tolerance_seconds:
                return self.start(scan, retry=True)
            n.path.complete()
            return n.resume_course()
        return n.halt("unknown_trajectory_phase")
