"""Choose encoder targets within the braking and turning limits measured on this chassis."""

from bisect import bisect_right
from dataclasses import dataclass
from hashlib import sha256
import json
import math
from pathlib import Path

from course_trial import SCAN_DEADLINE_S

COUNTS_PER_MM = 4.85
LONGITUDINAL_MM_S2 = 600
FORWARD_STOP_MM = 48
FORWARD_COAST_MM = 35  # Rounded up from the measured travel after a zero speed command.
HIGH_RATE = 2000
HIGH_CURVATURE = 1 / 2500
MAX_STOP_SWEEP_MM = 3500
DEFAULT_CALIBRATION = Path("/var/lib/pi-tractor/course/speed-calibration.json")


def stopping_distance(rate, coast=FORWARD_COAST_MM):
    return max(FORWARD_STOP_MM, abs(rate) / COUNTS_PER_MM * SCAN_DEADLINE_S + coast)


def curvature(steer, radii):
    return abs(steer) / (radii[0] if steer < 0 else radii[1])


@dataclass(frozen=True)
class SpeedBand:
    target: int
    peak: float
    coast: float
    curvature: float

    @property
    def stopping(self):
        return stopping_distance(self.peak, self.coast)

    @property
    def preview(self):
        return 2 * self.stopping


@dataclass(frozen=True)
class SpeedCalibration:
    bands: tuple[SpeedBand, ...]
    chassis_signature: tuple[Path, str] | None = None
    mapped_line: bool = False
    line_limits: tuple[tuple[float, float, int], ...] = ()
    line_sha256: str | None = None

    @classmethod
    def load(cls, path: Path, chassis: Path, max_target: float, *, mapped_line: bool = False):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            digest = sha256(chassis.read_bytes()).hexdigest()
            if data["chassis_sha256"] != digest:
                raise ValueError("The calibration belongs to different chassis settings")
            bands = []
            for row in data["bands"]:
                target = row["target_cnt_s"]
                peak, coast, radius = (row[key] for key in ("peak_cnt_s", "coast_mm", "min_turn_radius_mm"))
                high_target = max_target if mapped_line else HIGH_RATE
                if (type(target) is not int or not (500 <= target <= 1500 or HIGH_RATE <= target <= high_target)
                        or target > max_target
                        or not all(type(value) in (int, float) and math.isfinite(value) for value in (peak, coast, radius))
                        or peak < target or coast < 0 or radius < 1):
                    raise ValueError("Invalid measured speed band")
                limit = 1 / radius
                if target == HIGH_RATE and not mapped_line:
                    limit = min(limit, HIGH_CURVATURE)
                band = SpeedBand(target, peak, max(coast, FORWARD_COAST_MM), limit)
                if band.stopping > MAX_STOP_SWEEP_MM:
                    raise ValueError("The measured stopping distance exceeds the LiDAR planning horizon")
                bands.append(band)
            bands.sort(key=lambda band: band.target)
            if not bands or bands[0].target > 1000 or len({band.target for band in bands}) != len(bands):
                raise ValueError("The calibration needs a measured low band and unique targets")
            limits = []
            for start, end, target in data.get("line_limits", ()):
                if (not mapped_line or not all(type(value) in (int, float) and math.isfinite(value) for value in (start, end))
                        or not 0 <= start < end or type(target) is not int
                        or not bands[0].target <= target <= bands[-1].target):
                    raise ValueError("Invalid speed limit on the fitted line")
                limits.append((start, end, target))
        except (KeyError, TypeError, OverflowError, ValueError) as error:
            raise ValueError(f"Invalid speed calibration: {error}") from error
        return cls(tuple(bands), (chassis, digest), mapped_line, tuple(limits), data.get("line_sha256"))

    def check_chassis(self):
        if self.chassis_signature is not None:
            path, digest = self.chassis_signature
            if sha256(path.read_bytes()).hexdigest() != digest:
                raise ValueError("Chassis settings changed since speed calibration")

    def target_band(self, target):
        if self.mapped_line:
            return next((band for band in self.bands if target <= band.target + .5), None)
        return next((band for band in self.bands if abs(band.target - target) <= .5), None)

    def rate_at_distance(self, distance_mm, reference=None):
        reference = self.bands[0].target if reference is None else reference
        return int(math.sqrt(reference**2 + 2 * LONGITUDINAL_MM_S2 * COUNTS_PER_MM**2 * distance_mm))

    def check_line(self, digest, length):
        if self.line_limits and (self.line_sha256 != digest or any(end >= length for _, end, _ in self.line_limits)):
            raise ValueError("The speed limits belong to a different fitted line")

    def line_rate(self, station, length):
        rate = self.bands[-1].target
        for start, end, target in self.line_limits:
            distance = 0 if start <= station <= end else min((start - station) % length, (station - end) % length)
            rate = min(rate, self.rate_at_distance(distance, target))
        return rate

    def rate_for_curve(self, bend):
        return int(max(band.target * math.sqrt(band.curvature / max(bend, band.curvature))
                       for band in self.bands))

    def curve_at_rate(self, rate):
        if rate <= 1:
            return math.inf
        top = self.bands[-1]
        turn = max(band.curvature * (band.target / rate)**2 for band in self.bands
                   if band.target >= rate or band is top)
        return min(turn, max(band.curvature for band in self.bands))

    def plan_line(self, stations, bends, length):
        squared = [min(self.rate_for_curve(abs(bend)), self.line_rate(station, length))**2
                   for station, bend in zip(stations, bends)]
        distances = [after - before for before, after in zip(stations, stations[1:])]
        distances.append(length - stations[-1])
        increments = [2 * LONGITUDINAL_MM_S2 * COUNTS_PER_MM**2 * gap for gap in distances]
        size = len(squared)
        for step in range(2 * size):
            i = step % size
            j = (i + 1) % size
            squared[j] = min(squared[j], squared[i] + increments[i])
        for step in reversed(range(2 * size)):
            i = step % size
            j = (i + 1) % size
            squared[i] = min(squared[i], squared[j] + increments[i])
        return tuple(int(math.sqrt(value)) for value in squared)

    def current_limits(self, measured, target):
        if not (math.isfinite(measured) and math.isfinite(target)) or measured < -1 or target < 0:
            raise ValueError("Invalid forward speed telemetry")
        observed = next((band for band in self.bands if band.peak >= measured), None) if measured > 1 else None
        commanded = self.target_band(target) if target else None
        if (measured > 1 and observed is None) or (target and commanded is None):
            raise ValueError("Chassis speed is outside the measured calibration")
        braking = max([stopping_distance(measured)] + [band.stopping for band in (observed, commanded) if band])
        if self.mapped_line:
            return braking, self.curve_at_rate(max(measured, target))
        return braking, min((band.curvature for band in (observed, commanded) if band), default=math.inf)

    def eligible(self, stations, curvatures, index, *, error, tracking, heading, seconds_left):
        remaining = stations[-1] - stations[index]
        for band in reversed(self.bands):
            if band.target >= HIGH_RATE:
                if error > 16 or tracking > 15 or heading > math.radians(5) or seconds_left < .08:
                    continue
            elif band.target > 1000 and (error > 25 or seconds_left < .05):
                continue
            if band is not self.bands[0] and remaining < band.preview:
                continue
            if route_curvature(stations, curvatures, index, band.preview) <= band.curvature:
                yield band


def route_curvature(stations, curvatures, index, distance):
    end = bisect_right(stations, stations[index] + distance, lo=index + 1)
    return max(curvatures[index:min(end + 1, len(curvatures))])
