"""Ultralytics segment adapter; actual class IDs are resolved from names."""
from pathlib import Path


def model_path(value):
    prefix = 'package://skku_track_drive_pkg/'
    if value.startswith(prefix):
        relative = Path(value[len(prefix):])
        if relative.is_absolute() or '..' in relative.parts or relative.parts[:2] != ('models', 'parking'):
            raise ValueError('Parking package model must be under models/parking')
        # Installed ROS packages work from any cwd. Source fallback also permits
        # offline evaluation before colcon build, without importing ROS eagerly.
        source = Path(__file__).resolve().parents[3] / relative
        try:
            from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
            try:
                path = Path(get_package_share_directory('skku_track_drive_pkg')) / relative
            except PackageNotFoundError:
                path = source
        except ImportError:
            path = source
        if not path.is_file() and source.is_file():
            path = source
    else:
        path = Path(value).expanduser()
    if not value or not path.is_file():
        raise FileNotFoundError('Parking segmentation model missing; set front/rear.model_path in camera YAML')
    if path.suffix.lower() not in ('.pt', '.onnx', '.engine'):
        raise ValueError('Use an Ultralytics segment .pt/.onnx/.engine export')
    return str(path.resolve())


class SegmentModel:
    def __init__(self, cfg, path_value=None, classes=None):
        # cfg is SHARED with the perception node, so live confidence/device
        # tuning reaches every model; path/classes may select a second model.
        self.classes = dict(cfg['classes'] if classes is None else classes)
        path = model_path(cfg['model_path'] if path_value is None else path_value)
        from ultralytics import YOLO
        self.model = YOLO(path, task='segment')
        if self.model.task != 'segment':
            raise ValueError('Parking requires a segmentation model, not a box-only checkpoint')
        self.cfg = cfg
        # Accessing names may initialize an exported backend. It deliberately
        # fails early if runtime dependencies or metadata are unavailable.
        names = self.model.names
        self.names = dict(enumerate(names)) if isinstance(names, list) else names
        missing = set(self.classes.values()) - set(self.names.values())
        if missing:
            raise ValueError(f'Model missing required segment classes {sorted(missing)}; actual={self.names}')
        self.canonical = {actual: canonical for canonical, actual in self.classes.items()}

    def predict(self, frame):
        result = self.model.predict(frame, device=self.cfg['model_device'],
                                    conf=self.cfg['confidence'], verbose=False)[0]
        polygons = {name: [] for name in self.classes}
        if result.boxes is None or len(result.boxes) == 0:
            return polygons
        if result.masks is None:
            raise RuntimeError('Model returned boxes without segmentation masks')
        if len(result.masks.xy) != len(result.boxes):
            raise RuntimeError('Mask/box count mismatch')
        for class_id, poly in zip(result.boxes.cls.cpu().tolist(), result.masks.xy):
            name = self.canonical.get(self.names[int(class_id)])
            if name is not None:
                polygons[name].append(poly)
        return polygons


class ParkingModels:
    """Main parking model plus the optional parallel-parking classes.

    Empty parallel_model_path: the parallel classes come from the main model
    (one merged model, recommended). Otherwise a second model runs on the
    SAME frame and its polygons are merged under their canonical names.
    """
    def __init__(self, cfg):
        parallel = cfg.get('parallel_classes') or {}
        extra = cfg.get('parallel_model_path', '')
        if extra:
            self.models = [SegmentModel(cfg), SegmentModel(cfg, extra, parallel)]
        else:
            self.models = [SegmentModel(cfg, classes={**cfg['classes'], **parallel})]
        self.names = [model.names for model in self.models]

    def predict(self, frame):
        polygons = {}
        for model in self.models:
            polygons.update(model.predict(frame))
        return polygons
