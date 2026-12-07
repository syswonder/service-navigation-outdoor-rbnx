"""Ordered route station and feedback-confirmed gait requests; no motion-state changes."""

from copy import deepcopy
import math

from .guidance import distance, projection, gait_boundary_points, insert_checkpoints

FLAT = 0x3002
STAIRS = 0x3003
RAW_GAITS = {"flat": (0x1001, FLAT), "stairs": (0x1003, STAIRS)}


def chassis_prepared(body, received_age):
    """Mode and feedback permit a gait request; actual gait gates velocity later."""
    ages = ((received_age, 1.), (body.get("motion_feedback_age_s"), 1.),
            (body.get("usage_mode_age_s"), 3.))
    return (body.get("state") == 17 and body.get("usage_mode") == 1
            and body.get("gait_output_enabled") is True
            and all(type(age) in (int, float) and math.isfinite(age) and 0 <= age < limit
                    for age, limit in ages))


def route_length(reference):
    return sum(distance(a, b) for a, b in zip(reference, reference[1:]))


def validate_intervals(reference, intervals):
    if not isinstance(intervals, list) or len(intervals) > 8192:
        raise ValueError("intervals must be a bounded list")
    total, previous, result = route_length(reference), 0.0, []
    for raw in intervals:
        if not isinstance(raw, dict):
            raise ValueError("A gait interval must be an object")
        a, b = raw.get("start_m"), raw.get("end_m")
        if not all(type(x) in (int, float) and math.isfinite(x) for x in (a, b)):
            raise ValueError("Gait interval stations must be finite")
        if not 0 <= a < b <= total + 1e-6 or a < previous - 1e-6:
            raise ValueError("Gait intervals must follow the submitted route arc length")
        gait, code = raw.get("gait"), raw.get("gait_code")
        if gait not in (*RAW_GAITS, "unknown"):
            raise ValueError("Unknown gait annotation")
        if code is not None and (type(code) is not int or not 0 <= code <= 0xffffffff):
            raise ValueError("Invalid actual gait code")
        if gait in RAW_GAITS and code not in RAW_GAITS[gait]:
            raise ValueError("Gait label and recorded code disagree")
        if gait == "unknown" and any(code in codes for codes in RAW_GAITS.values()):
            raise ValueError("Known gait code cannot be labelled unknown")
        previous = b
        result.append({**deepcopy(raw), "start_m": float(a), "end_m": float(b)})
    return result


class RouteStation:
    """Reversible route projection; an implausible jump needs fresh confirmation."""

    def __init__(self, reference, checkpoints=(),
                 max_speed=math.inf, position_slack=1., confirm_s=1.):
        reference = insert_checkpoints(reference, checkpoints)
        self.points = [reference[0]]
        for point in reference[1:]:
            if distance(self.points[-1], point) > 1e-6:
                self.points.append(point)
        self.offsets = [0.]
        for a, b in zip(self.points, self.points[1:]):
            self.offsets.append(self.offsets[-1] + distance(a, b))
        self.index, self.station, self.high_water = 0, 0., 0.
        self.ready, self.revision = True, 0
        self.max_speed, self.position_slack, self.confirm_s = max_speed, position_slack, confirm_s
        self.previous = self.last_time = self.last_stamp = None
        self.pending = None

    def update(self, point, now=None):
        stamp = point.get('stamp_s')
        if stamp is not None and stamp == self.last_stamp:
            return self.station
        self.last_stamp = stamp
        if len(self.points) < 2:
            return 0.
        candidates = []
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            hit = projection(point, [a, b])
            candidates.append((hit['distance_m'], self.offsets[i]+hit['offset_m'], i))
        nearest = min(d for d, _, _ in candidates)
        # At crossings use continuity only as a tie-break, never as a forward latch.
        best = min((c for c in candidates if c[0] <= nearest+1e-6),
                   key=lambda c: abs(c[1]-self.station))
        moved = distance(point, self.previous) if self.previous is not None else 0.
        local = candidates[self.index]
        if (abs(best[2]-self.index) > 1 and local[0] <= nearest+self.position_slack
                and abs(best[1]-self.station) > moved+self.position_slack):
            best = local
        if (self.previous is not None and best[2] == self.index+1 and
                self.offsets[self.index] < local[1] < self.offsets[self.index+1] and
                local[0] <= self.position_slack and best[1]-self.offsets[best[2]] <= self.position_slack):
            # On the inside of a bend both projections are plausible. Keep the
            # incoming leg until it ends or the pose clearly follows the exit.
            best = local
        _, station, index = best
        elapsed = max(0., now-self.last_time) if now is not None and self.last_time is not None else None
        jumped = (self.previous is not None and abs(index-self.index) > 1 and
                  abs(station-self.station) > moved+self.position_slack)
        if self.previous is not None and elapsed is not None:
            jumped |= moved > self.max_speed*elapsed+self.position_slack
        if self.pending is not None and distance(point,self.pending[1]) <= self.position_slack:
            jumped = True
        if jumped:
            clock = now if now is not None else 0.
            if (self.pending is None or
                    distance(point, self.pending[1]) > self.position_slack):
                self.pending = (clock, dict(point))
            ambiguous = any(abs(s-station) > self.position_slack and d <= nearest+.05
                            for d,s,_ in candidates)
            if now is None or ambiguous or clock-self.pending[0] < self.confirm_s:
                self.ready = False
                return self.station
            self.revision += 1
            self.high_water = station
        elif station < self.high_water-self.position_slack:
            self.revision += 1
            self.high_water = station
        self.high_water = max(self.high_water, station)
        self.pending = None
        self.ready = True
        self.index, self.station = index, station
        self.previous, self.last_time = dict(point), now
        return station


class GaitSchedule:
    def __init__(self, reference, intervals, checkpoint_tolerance=.25, **tracking):
        self.turn_tolerance = checkpoint_tolerance
        self.intervals = validate_intervals(reference, intervals)
        self.route = RouteStation(reference, gait_boundary_points(reference, self.intervals), **tracking)
        self.stairs = []
        total = route_length(reference)
        for interval in self.intervals:
            if interval["gait"] != "stairs":
                continue
            # Enter stairs 1 m early, but leave stairs exactly at the recorded
            # boundary: staying in the stairs gait past the last step leaves the
            # chassis too sluggish to turn onto the following flat leg.
            a, b = max(0., interval["start_m"] - 1.), min(total, interval["end_m"])
            if self.stairs and a <= self.stairs[-1][1]:
                self.stairs[-1][1] = max(b, self.stairs[-1][1])
            else:
                self.stairs.append([a, b])
        self.target = None
        self.last_sent, self.attempts = -math.inf, 0
        self.switch_started = None
        self.prepare_started = None
        self.failed = False
        # Planned flat-ground turns can defer the next stairs interval.
        self.rotation_hold = False
        self.rotation_since = None

    def desired(self, station):
        if any(a <= station < b or (station == b == self.route.offsets[-1])
               for a, b in self.stairs):
            return STAIRS
        for item in self.intervals:
            if item["gait"] == "stairs":
                continue
            if item["start_m"] <= station <= item["end_m"]:
                return FLAT if item["gait"] == "flat" else None
        return None

    def tick(self, position, now, actual, feedback_age_s, eligible, stopped=False, timeout_s=5., prepare_timeout_s=15., rotating=False, flat_turn_station=None, hold_flat=False):
        station = self.route.update(position, now)
        if not self.route.ready:
            self.switch_started = self.prepare_started = None
            return None, dict(automatic=True, target_code=self.target, actual_code=actual,
                             confirmed=False, feedback_fresh=False, attempts=self.attempts,
                             route_progress_m=station, reason='route_position_unconfirmed',
                             failed=False, motion_allowed=False, local_avoidance_enabled=self.target != STAIRS,
                             rotation_hold=False)
        desired = self.desired(station)
        # The chassis turns in place in the stairs gait as well (field check
        # with the remote), so a rotation command must not trade the gait. The
        # old override flipped stairs<->flat every few seconds while climbing
        # and the robot never got up a step.
        self.rotation_hold = False
        target = desired
        # Do not enter stairs early while an approaching flat-ground corner is pending.
        if flat_turn_station is not None:
            for before, after in zip(self.intervals,self.intervals[1:]):
                boundary = after['start_m']
                if (before['gait'] == 'flat' and after['gait'] == 'stairs'
                        and boundary-1. <= flat_turn_station <= boundary+self.turn_tolerance
                        and boundary-1. <= station <= flat_turn_station+0.6):
                    target = FLAT
                    break
        # While a corner alignment is pending at the current station, keep the
        # flat gait — but only at a stairs entry, never mid-flight: forcing
        # flat while the robot still stands on the steps tilts the lidar into
        # the ground and blocks the path ahead.
        if hold_flat and target == STAIRS:
            for start, end in self.stairs:
                if start <= station < end:
                    if station <= start + 0.6:
                        target = FLAT
                    break
        if target != self.target:
            self.target, self.last_sent, self.attempts = target, -math.inf, 0
            self.switch_started = self.prepare_started = None
        fresh = math.isfinite(feedback_age_s) and 0 <= feedback_age_s < 1.
        confirmed = target is not None and fresh and actual == target
        if confirmed:
            self.switch_started = self.prepare_started = None
        elif self.prepare_started is None:
            self.prepare_started = now
        preparing_expired = (self.switch_started is None and self.prepare_started is not None
                             and now - self.prepare_started >= prepare_timeout_s)
        confirmation_expired = (self.switch_started is not None
                                and now - self.switch_started >= timeout_s)
        if target is None or preparing_expired or confirmation_expired:
            self.failed = True
        command = None
        if not self.failed and not confirmed and eligible and stopped and now - self.last_sent >= 1.:
            command, self.last_sent = target, now
            if self.switch_started is None:
                self.switch_started = now
            self.attempts += 1
        reason = ("unknown_route_gait" if target is None else
                  "gait_prepare_timeout" if self.failed and preparing_expired else
                  "gait_switch_timeout" if self.failed else
                  None if confirmed else
                  "stopping_before_gait_switch" if not stopped else
                  "waiting_for_eligible_state" if not eligible else
                  "gait_feedback_stale" if not fresh else "gait_not_confirmed_retrying")
        return command, {
            "automatic": True, "target_code": target, "actual_code": actual,
            "confirmed": confirmed, "feedback_fresh": fresh, "attempts": self.attempts,
            "route_progress_m": station, "reason": reason,
            "failed": self.failed, "motion_allowed": confirmed and not self.failed,
            "local_avoidance_enabled": target != STAIRS,
            "rotation_hold": self.rotation_hold,
        }
