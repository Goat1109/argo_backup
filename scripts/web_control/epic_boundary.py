"""Persist per-profile boundary overrides independently of the default YAMLs."""
import json
from pathlib import Path
import sys

import yaml

try:
    from zav_real_control.epic_bounds import PROFILE_FILES, profile_boxes, validate_boxes
except ModuleNotFoundError as error:
    # The standalone demo server can run from source without a ROS overlay.
    if error.name not in ('zav_real_control', 'zav_real_control.epic_bounds'):
        raise
    sys.path.append(str(Path(__file__).resolve().parents[2] / 'src/zav_real_control'))
    from zav_real_control.epic_bounds import PROFILE_FILES, profile_boxes, validate_boxes


def profile_config(workspace, profile):
    if not isinstance(profile, str) or profile not in PROFILE_FILES:
        raise ValueError('허용된 EPIC 설정을 선택하세요.')
    path = workspace / 'src/epic_ros2/config' / PROFILE_FILES[profile]
    try:
        return yaml.safe_load(path.read_text())['/**']['ros__parameters']
    except (OSError, TypeError, KeyError, yaml.YAMLError) as error:
        raise ValueError('EPIC 기본 경계 YAML을 읽을 수 없습니다.') from error


def read_overrides(path):
    try:
        value = json.loads(path.read_text())
    except FileNotFoundError:
        return {}
    if not isinstance(value, dict):
        raise ValueError('저장된 EPIC 경계 파일을 확인하세요.')
    return value


def boundary_setting(config, boxes):
    default = profile_boxes(config)
    return {
        'boxes': default if boxes is None else validate_boxes(boxes, config),
        'default': default,
        'overridden': boxes is not None,
        'flight_height': [float(config.get('flight_height.min_z', .3)),
                          float(config.get('flight_height.max_z', 9.5))],
    }
