"""EPIC profile names and numeric boundary validation shared by launch and web."""
import math
import struct

DOORWAY_PROFILE = 'frontier_single_floor_doorway'
STAIRCASE_PROFILE = 'staircase'
COMMON_PROFILE = 'common'
PROFILE_FILES = {
    'gym': 'gym-hardware.yaml',
    COMMON_PROFILE: 'common-hardware.yaml',
    'frontier_whole': 'frontier_bounds.yaml',
    'frontier_single_floor': 'frontier-first-floor-sim.yaml',
    DOORWAY_PROFILE: 'frontier-first-floor-doorway.yaml',
    'forest': 'forest-launch-local.yaml',
    STAIRCASE_PROFILE: 'staircase-launch-local.yaml',
}
# EPIC eagerly allocates the region grid enclosing all boxes.
MAX_TOPOLOGY_REGIONS = 100_000


def profile_boxes(config):
    return [
        {edge: config[f'box_{index}.{edge}'] for edge in ('down', 'up')}
        for index in range(config['box_num'])
    ]


def validate_boxes(boxes, config):
    if not isinstance(boxes, list) or not 1 <= len(boxes) == config['box_num'] <= 4:
        raise ValueError('YAML에 지정된 경계 구역 수를 유지하세요.')
    clean = []
    for index, box in enumerate(boxes, 1):
        if not isinstance(box, dict) or set(box) != {'down', 'up'}:
            raise ValueError(f'구역 {index}의 최소·최대 좌표가 필요합니다.')
        coords = {}
        for edge, values in box.items():
            if not isinstance(values, list) or len(values) != 3:
                raise ValueError(f'구역 {index}에 X, Y, Z 좌표를 입력하세요.')
            try:
                if not all(type(value) in (int, float) and math.isfinite(value) for value in values):
                    raise ValueError
                # EPIC converts these coordinates to float32.
                struct.pack('3f', *values)
            except (ValueError, OverflowError, struct.error):
                raise ValueError(f'구역 {index}의 경계를 유효한 숫자로 입력하세요.') from None
            coords[edge] = [float(value) for value in values]
        low = struct.unpack('3f', struct.pack('3f', *coords['down']))
        high = struct.unpack('3f', struct.pack('3f', *coords['up']))
        if any(not math.isfinite(a) or not math.isfinite(b) or b - a <= .06
               for a, b in zip(low, high)):
            raise ValueError(f'구역 {index}의 각 축에서 최대값과 최소값의 차이는 0.06 m보다 커야 합니다.')
        clean.append(coords)
    floor = float(config.get('flight_height.min_z', .3))
    ceiling = float(config.get('flight_height.max_z', 9.5))
    if not any(min(box['up'][2], ceiling) - max(box['down'][2], floor) > .06 for box in clean):
        raise ValueError('입력한 높이 경계가 이 설정의 비행 고도와 겹쳐야 합니다.')
    spans = [max(box['up'][axis] for box in clean) - min(box['down'][axis] for box in clean)
             for axis in range(3)]
    cells = math.prod(math.ceil(span / float(config[f'bubble_topo.init_region_size_{axis}']))
                      for span, axis in zip(spans, 'xyz'))
    if cells > MAX_TOPOLOGY_REGIONS:
        raise ValueError('탐사 범위가 너무 넓습니다. 경계를 줄여 주세요.')
    return clean
