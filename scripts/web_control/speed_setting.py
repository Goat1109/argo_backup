"""Update the two scalar settings in place in the YAML text, preserving comments."""
import os
from pathlib import Path
import stat
import tempfile

import yaml

from .runtime import Rejected


def speed_setting(path, value=None):
    path = Path(path)
    if value is not None and (type(value) not in (int, float) or not 0 <= value <= 5):
        raise Rejected('최대 속도는 0~5.0 m/s 사이의 숫자로 입력하세요.')
    try:
        source = path.read_text()
        mapping = yaml.compose(source)
        for key in ('traj_opt', 'boundary'):
            mapping = next(node for name, node in mapping.value if name.value == key)
        nodes = {key.value: node for key, node in mapping.value}
        speed = nodes['max_vel']
        profile = nodes.get('use_profile_max_vel')
        if value is None:
            return dict(max_vel=float(speed.value), profile_default=profile is None or profile.value.lower() == 'true')
        value = float(value)
        # PyYAML requires a decimal point for a float written in exponent notation.
        literal = repr(value)
        if 'e' in literal and '.' not in literal:
            literal = literal.replace('e', '.0e')
        edits = [(speed, literal)]
        if profile is not None:
            edits.append((profile, 'false'))
        for node, replacement in sorted(edits, key=lambda item: item[0].start_mark.index, reverse=True):
            source = source[:node.start_mark.index] + replacement + source[node.end_mark.index:]
        if profile is None:
            line_start = source.rfind('\n', 0, speed.start_mark.index) + 1
            indent = ' ' * mapping.start_mark.column
            source = source[:line_start] + indent + 'use_profile_max_vel: false\n' + source[line_start:]
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as tmp:
            try:
                tmp.write(source)
                tmp.flush()
                info = path.stat()
                if os.geteuid() == 0:
                    os.fchown(tmp.fileno(), info.st_uid, info.st_gid)
                os.fchmod(tmp.fileno(), stat.S_IMODE(info.st_mode))
                os.fsync(tmp.fileno())
                os.replace(tmp.name, path)
            finally:
                Path(tmp.name).unlink(missing_ok=True)
        return dict(max_vel=value, profile_default=False)
    except (OSError, StopIteration, KeyError, ValueError, yaml.YAMLError) as error:
        raise Rejected('common.yaml의 속도 설정을 확인하세요.') from error
