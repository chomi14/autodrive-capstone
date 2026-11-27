"""Parallel-parking helpers shared by the core, controller status and the GUI.

Pure functions with no ROS or OpenCV imports, so tests and the viewer's
teach buttons use exactly the same vehicle selection as the controller.
All coordinates are normalized ORIGINAL-image values (y: 0 top/far, 1 bottom/near).
"""

PARALLEL_STATES = (
    'PL_TURN', 'PL_APPROACH', 'PL_PAUSE', 'PL_ARC_LEFT', 'PL_ARC_RIGHT',
    'PL_ADJUST', 'PL_HOLD', 'PL_EXIT_RIGHT', 'PL_EXIT_LEFT', 'PL_TO_OUT', 'PL_OUT_OVERRUN',
)

# Teach buttons: name -> (label, {control field: (camera, value kind)}).
# value kind 'vehicle_x'/'vehicle_y' reads the nearest whole vehicle;
# 'roadside_x' reads the front BEV roadside line bottom x.
TEACH_ACTIONS = {
    'entry': ('진입점 저장 (후방: 앞 기준 차)', {
        'pl_entry_x': ('rear', 'vehicle_x'), 'pl_entry_y': ('rear', 'vehicle_y')}),
    'rear_stop': ('후진 정지 저장 (후방: 뒤 기준 차)', {
        'pl_rear_stop_y': ('rear', 'vehicle_y')}),
    'center': ('중앙 위치 저장 (전방·후방 기준 차)', {
        'pl_front_center_y': ('front', 'vehicle_y'), 'pl_rear_center_y': ('rear', 'vehicle_y')}),
    'min_gap': ('최소 거리 저장 (전방·후방 기준 차)', {
        'pl_front_min_y': ('front', 'vehicle_y'), 'pl_rear_min_y': ('rear', 'vehicle_y')}),
    'lane': ('주행 옆 간격 저장 (전방: 도로변 선)', {
        'pl_line_target_x': ('front', 'roadside_x')}),
}


def _get(item, key):
    return item[key] if isinstance(item, dict) else getattr(item, key)


def nearest_vehicle(vehicles, x_min=0.0, x_max=1.0):
    """Closest non-truncated vehicle whose nearest point x lies in [x_min, x_max].

    Accepts Vehicle objects or their dict form (controller status JSON).
    Returns the same kind of item, or None.
    """
    best = None
    for vehicle in vehicles or ():
        if _get(vehicle, 'truncated') or not x_min <= _get(vehicle, 'x') <= x_max:
            continue
        if best is None or _get(vehicle, 'y') > _get(best, 'y'):
            best = vehicle
    return best


def teach_values(action, observations, max_age_s=0.5):
    """Values for one teach button from the controller status 'observations'.

    Raises ValueError with a Korean message the GUI shows as-is.
    """
    if action not in TEACH_ACTIONS:
        raise ValueError(f'알 수 없는 티칭 항목: {action}')
    values = {}
    for key, (camera, kind) in TEACH_ACTIONS[action][1].items():
        label = '전방' if camera == 'front' else '후방'
        obs = (observations or {}).get(camera)
        if not obs or not obs.get('valid'):
            raise ValueError(f'{label} 인식 결과가 없습니다')
        if obs.get('arrival_age_s', 0.0) > max_age_s:
            raise ValueError(f'{label} 영상이 지연되었습니다 — 새 영상을 기다린 뒤 다시 누르세요')
        if kind == 'roadside_x':
            line = obs.get('roadside') or {}
            if not line.get('found'):
                raise ValueError(f'{label} 도로변 선(parallel_roadside_line)이 보이지 않습니다')
            values[key] = round(float(line['x']), 4)
            continue
        vehicle = nearest_vehicle(obs.get('vehicles', ()))
        if vehicle is None:
            raise ValueError(f'{label}에 화면 경계에 잘리지 않은 기준 차량이 없습니다')
        values[key] = round(float(vehicle['x' if kind == 'vehicle_x' else 'y']), 4)
    return values
