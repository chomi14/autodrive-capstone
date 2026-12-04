"""Parking controller and drive-gate diagnostics for the viewer."""

REASONS = {
    'ACTIVE': '주행 중',
    'AWAITING_START': 'W 입력 대기',
    'DISARMED': '구동 허가 해제',
    'OPERATOR_STOP': 'S 입력으로 정지',
    'RESET': 'R 입력으로 주차 상태 초기화',
    'TUNING_APPLIED': '설정 적용으로 주차 상태 초기화',
    'WAIT_BOTH_PERCEPTION_PIPELINES': '전·후방 인식 초기 관측 대기',
    'SAVE_AND_RESTART_FOR_CAMERA_CAPTURE_SETTINGS': '카메라 설정 저장 및 재시작 대기',
    'CALIBRATION_NOT_CONFIRMED': '카메라·조향 보정 확인 대기',
    'FRONT_BOUNDARY_MISSING': '탐색용 전방 경계선 미검출',
    'FRONT_LIMIT_REACHED': '전방 평행주차선 접근 — 후진 전환을 위해 정지',
    'DIRECTION_PAUSE': '전진→후진 전환 대기',
    'DIRECTION_PAUSE_COMPLETE': '전진→후진 전환 대기 완료',
    'REAR_PARKING_GEOMETRY_MISSING': '후방 칸 중심선 또는 정렬 구간의 종료선 미검출',
    'REAR_PARKING_COMMAND_HELD': '후방 추종선 미검출 — 이전 조향·PWM 유지',
    'REAR_END_REACHED': '후방 종료선 정지 기준 도달',
    'PARKED': '주차 완료 — 정지 유지',
    'PARKED_HOLD_COMPLETE': '주차 정지 유지 시간 완료',
    'ESCAPE_COMPLETE': '출차 첫 직진 시간 완료',
    'FINAL_STRAIGHT_COMPLETE': '마지막 직진 시간 완료 — 출차 종료',
    'PARALLEL_MODEL_SWITCH': '평행주차 모델 전환 — 새 인식 결과 대기',
    'PARKING_MODEL_WAIT_FRESH': '전환된 모델의 새 영상 대기',
    'PARALLEL_ROADSIDE_ACQUIRED': '전방 통로선 검출 — 우조향 종료 후 전진 추종',
    'PARALLEL_WAIT_REAR_ROADSIDE': '전방 통로선을 따라 전진하며 후방 통로선 확인',
    'PARALLEL_REAR_ROADSIDE_ACQUIRED': '후방 통로선 검출 — 후진 전환을 위해 정지',
    'PARALLEL_ROADSIDE_MISSING': '평행주차 통로선 미검출 — 직진하며 탐색',
    'PARALLEL_ROADSIDE_PAUSE_BEFORE_REVERSE': '전진→후진 전환 대기',
    'PARALLEL_ROADSIDE_REVERSE': '후방 통로선을 따라 후진',
    'PARALLEL_ROADSIDE_REVERSE_COMPLETE': '통로선 추종 후진 시간 완료 — 전진 전환을 위해 정지',
    'PARALLEL_ROADSIDE_PAUSE_BEFORE_FORWARD': '후진→전진 전환 대기',
    'PARALLEL_SEEK_TURN': '전방 통로선을 따라 전진하며 차량 확인',
    'PARALLEL_REAR_ROADSIDE_MISSING': '후방 통로선 미검출',
    'PARALLEL_ROADSIDE_LOST': '전·후방 통로선 미검출',
    'PARALLEL_FORWARD_USING_REAR_ROADSIDE': '전방 통로선 미검출 — 후방 통로선을 기준으로 전진',
    'PARALLEL_FRONT_VEHICLE_FOUND': '전방 차량 검출 — 통로선 추종 유지',
    'PARALLEL_WAIT_VEHICLE': '전방 통로선을 따라 전진하며 차량 첫 검출 대기',
    'PARALLEL_FRONT_CLEAR': '전방 차량 연속 미검출 확인 중',
    'PARALLEL_APPROACH_LIMIT': '출차 직진 구간 종료 — 평행주차 우회전 위치 미확보',
    'PARALLEL_TIMED_FORWARD_RIGHT': '평행주차 최대 우조향 전진 중',
    'PARALLEL_TIMED_FORWARD_COMPLETE': '평행주차 우회전 전진 완료 — 후진 전환을 위해 정지',
    'PARALLEL_TIMED_REVERSE_LEFT': '평행주차 최대 좌조향 후진 중',
    'PARALLEL_TIMED_REVERSE_LEFT_COMPLETE': '고정 좌조향 후진 완료 — 직진 후진 시작',
    'PARALLEL_TIMED_REVERSE_STRAIGHT': '평행주차 직진 후진 중',
    'PARALLEL_TIMED_REVERSE_STRAIGHT_COMPLETE': '직진 후진 시간 완료 — 후방 거리·각도 제어 시작',
    'PARALLEL_FAR_LINE_UNUSABLE_USING_ROADSIDE': '통로 쪽 선으로 후진 조향',
    'PARALLEL_REAR_GEOMETRY_MISSING': '후방 평행주차 깊이 또는 주차선 각도 미검출',
    'PARALLEL_REVERSE_COMMAND_HELD': '후방 선 미검출 — 이전 조향·PWM 유지',
    'PARALLEL_PARKED': '후방 차량 근접 기준 도달 — 평행주차 완료',
    'PARALLEL_EXIT_FIRST_RIGHT': '평행주차 출차 — 첫 우조향 전진',
    'PARALLEL_EXIT_REVERSE_LEFT': '평행주차 출차 — 좌조향 후진',
    'PARALLEL_EXIT_SECOND_RIGHT': '평행주차 출차 — 두 번째 우조향 전진',
    'PARALLEL_EXIT_FORWARD_LEFT': '평행주차 출차 — 좌조향 전진',
    'PARALLEL_EXIT_STRAIGHT': '평행주차 출차 — 마지막 직진',
    'PARALLEL_EXIT_COMPLETE': '평행주차 출차 완료 — 정지',
    'FINISHED': '출차 완료',
    'ROS_CLOCK_MOVED_BACKWARD_RESET_REQUIRED': 'ROS 시계 역행 — 초기화 필요',
    'UNKNOWN_STATE': '알 수 없는 주차 상태',
}

GATE_REASONS = {
    'startup': 'W 입력 및 구동 준비 대기',
    'operator/UI disarm': 'S 입력으로 정지',
    'serial fault': '시리얼 통신 오류',
    'calibration failed': '구동 장치 보정 실패',
    'controller shutdown': '제어기 종료',
    'controller process replaced': '제어기 프로세스 교체',
    'controller health timeout': '제어기 heartbeat 시간 초과',
    'control command timeout': '제어 명령 수신 시간 초과',
    'UI heartbeat timeout': 'GUI heartbeat 시간 초과',
    'UI heartbeat timeout during calibration': '보정 중 GUI heartbeat 시간 초과',
    'serial transmission gap exceeded firmware watchdog; fresh W required': '시리얼 명령 전송 지연 — W 입력 필요',
}

CAMERA_PROBLEMS = {
    'INPUT_MISSING': '영상 입력 없음',
    'INPUT_STALE': '영상 지연',
    'OBSERVATION_INVALID': '영상 인식 실패',
    'WAIT_FRESH': '새 영상 대기',
}


def reason_text(reason):
    code, _, detail = reason.partition(': ')
    if code == 'SPACE_MISSING':
        return f'전방 주차칸 연속 {detail}회 미검출'
    if code == 'FRONT_LIMIT_FALLBACK':
        duration = f'{detail}초' if detail else '설정 시간'
        return f'전방 평행주차선 미검출 — 좌회전 전진 {duration} 경과로 정지'
    if code == 'RIGHT_REVERSE_COMPLETE':
        return f'고정 우조향 후진 {detail}초 완료'
    if code == 'EXIT_RIGHT_COMPLETE':
        return f'출차 우조향 전진 {detail}초 완료'
    if code == 'PARALLEL_FRONT_CLEAR_COMPLETE':
        return f'차량 검출 후 전방 {detail}프레임 연속 미검출 — 최대 우조향 전진'
    if code == 'PARALLEL_EXIT_HOLD':
        return f'{reason_text(detail)} — 평행주차 출차 대기'
    if code == 'STATE_TIMEOUT':
        return f'상태 제한 시간 초과 ({detail})'
    if code == 'OBSERVATION_LOSS_TIMEOUT':
        return f'관측 상실 제한 시간 초과 — {reason_text(detail)}'
    camera, _, problem = code.partition('_')
    if camera in ('front', 'rear') and problem in CAMERA_PROBLEMS:
        label = '전방' if camera == 'front' else '후방'
        return f'{label} {CAMERA_PROBLEMS[problem]}'
    return REASONS.get(reason, reason)


def gate_reason_text(reason):
    if reason.startswith('perception stale: '):
        return '구동 게이트의 인식 지연 감지 — ' + reason.removeprefix('perception stale: ')
    return GATE_REASONS.get(reason, f'구동 게이트 정지 ({reason})')
