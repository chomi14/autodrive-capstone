"""Immutable results from ONE source image; no ROS dependencies."""
from dataclasses import asdict, dataclass, field
import json
import math


@dataclass(frozen=True)
class Line:
    found: bool = False
    x: float = 0.0  # bottom intersection / image width (longitudinal lines)
    y: float = 0.0  # bottom anchor / image height (end/exit stripes)
    yaw: float = 0.0  # radians in BEV pixel axes: +x right, +y down

    def __post_init__(self):
        if type(self.found) is not bool or not all(math.isfinite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError('Line must have a boolean found and finite coordinates')
        if not (0 <= self.x <= 1 and 0 <= self.y <= 1 and -math.pi <= self.yaw <= math.pi):
            raise ValueError('Line needs normalized x/y and yaw in [-pi, pi]')


@dataclass(frozen=True)
class Vehicle:
    """One segmented vehicle in the ORIGINAL oriented image (not BEV).

    x/y is the mask's lowest pixel: the point of that vehicle nearest to this
    camera. truncated means the mask touches the left/right image border, so
    its nearest point may be the border rather than the vehicle.
    """
    x: float = 0.0
    y: float = 0.0
    truncated: bool = False

    def __post_init__(self):
        if type(self.truncated) is not bool or not all(math.isfinite(v) for v in (self.x, self.y)):
            raise ValueError('Vehicle needs finite coordinates and a boolean truncated flag')
        if not (0 <= self.x <= 1 and 0 <= self.y <= 1):
            raise ValueError('Vehicle point must be normalized')


@dataclass(frozen=True)
class Observation:
    stamp_ns: int
    camera: str
    frame_id: str = ''
    valid: bool = True  # successful inference, including genuine no-detection
    space_found: bool = False
    line: Line = field(default_factory=Line)
    space: Line = field(default_factory=Line)
    end: Line = field(default_factory=Line)
    outline: Line = field(default_factory=Line)
    error: str = ''
    tuning_revision: int = 0
    front_limit: Line = field(default_factory=Line)
    # Parallel parking inputs; empty when the model has no such classes.
    vehicles: tuple = ()
    roadside: Line = field(default_factory=Line)

    def __post_init__(self):
        if self.camera not in ('front', 'rear') or type(self.stamp_ns) is not int or self.stamp_ns <= 0:
            raise ValueError('Observation needs front/rear and a positive source stamp')
        if type(self.valid) is not bool or type(self.space_found) is not bool:
            raise ValueError('Observation flags must be booleans')
        if type(self.tuning_revision) is not int or self.tuning_revision < 0:
            raise ValueError('Invalid camera tuning revision')
        if not all(isinstance(getattr(self, k), Line)
                   for k in ('line', 'space', 'end', 'outline', 'front_limit', 'roadside')):
            raise ValueError('Invalid observation geometry')
        if type(self.vehicles) is not tuple or not all(isinstance(v, Vehicle) for v in self.vehicles):
            raise ValueError('vehicles must be a tuple of Vehicle')

    def to_json(self):
        return json.dumps(asdict(self), allow_nan=False)

    @classmethod
    def from_json(cls, payload):
        values = json.loads(payload)
        for key in ('line', 'space', 'end', 'outline'):
            values[key] = Line(**values[key])
        for key in ('front_limit', 'roadside'):
            if key in values:
                values[key] = Line(**values[key])
        if 'vehicles' in values:
            values['vehicles'] = tuple(Vehicle(**v) for v in values['vehicles'])
        return cls(**values)


def axis_error(yaw, target=math.pi / 2):
    """Unoriented lines are pi-periodic; vertical up and down are identical."""
    return (yaw - target + math.pi / 2) % math.pi - math.pi / 2
