"""Install the control nodes into the existing ament_python skeleton."""
import argparse
import ast
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent


def setup_update(text):
    tree = ast.parse(text)
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Name) and n.func.id == 'setup']
    if len(calls) != 1:
        raise ValueError('Expected one setup() call; integrate manually')
    kw = {x.arg: x.value for x in calls[0].keywords}
    data, ep = kw['data_files'], kw['entry_points']
    if not isinstance(data, ast.List) or not isinstance(ep, ast.Dict):
        raise ValueError('Nonstandard setup.py; integrate manually')
    scripts = next(v for k, v in zip(ep.keys, ep.values)
                   if isinstance(k, ast.Constant) and k.value == 'console_scripts')
    if not isinstance(scripts, ast.List):
        raise ValueError('Nonstandard console_scripts')
    lines = text.splitlines(keepends=True)
    offsets = [0]
    for line in lines:
        offsets.append(offsets[-1] + len(line))
    entries = ['cmd_vel_node = tennisbot_control.cmd_vel_node:main',
               'odometry_node = tennisbot_control.odometry_node:main']
    if any(s in text for s in entries) or 'config/control.yaml' in text:
        raise ValueError('Control entries already exist; inspect instead of overwriting')
    inserts = [(offsets[scripts.lineno - 1] + scripts.col_offset + 1,
                ''.join(f'\n            {s!r},' for s in entries)),
               (offsets[data.lineno - 1] + data.col_offset + 1,
                "\n        ('share/tennisbot_control/config', ['config/control.yaml']),")]
    for pos, val in sorted(inserts, reverse=True):
        text = text[:pos] + val + text[pos:]
    ast.parse(text)
    return text


def xml_update(text):
    root = ET.fromstring(text)
    existing = {(e.tag, (e.text or '').strip()) for e in root}
    deps = ('rclpy', 'rcl_interfaces', 'geometry_msgs', 'sensor_msgs', 'nav_msgs',
            'diagnostic_msgs', 'tf2_ros_py', 'tennisbot_interfaces')
    additions = ''.join(f'  <exec_depend>{d}</exec_depend>\n' for d in deps
                        if ('depend', d) not in existing and ('exec_depend', d) not in existing)
    out = text.replace('</package>', additions + '</package>', 1)
    ET.fromstring(out)
    return out


def install(workspace):
    src = workspace.expanduser().resolve() / 'src'
    dest = src / 'tennisbot_control'
    msg = src / 'tennisbot_interfaces/msg/WheelCommand.msg'
    expected = ['std_msgs/Header header', 'float64 left_rad_s', 'float64 right_rad_s']
    actual = [line.split('#', 1)[0].strip() for line in msg.read_text().splitlines()]
    if [line for line in actual if line] != expected:
        raise ValueError('WheelCommand does not match motor node contract')
    copies = {ROOT / 'tennisbot_control' / name: dest / 'tennisbot_control' / name
              for name in ('kinematics.py', 'common.py', 'cmd_vel_node.py', 'odometry_node.py')}
    copies[ROOT / 'config/control.yaml'] = dest / 'config/control.yaml'
    copies[ROOT / 'tests/test_kinematics.py'] = dest / 'test/test_kinematics.py'
    changes = {dest / 'setup.py': setup_update((dest / 'setup.py').read_text()),
               dest / 'package.xml': xml_update((dest / 'package.xml').read_text())}
    backups = {p: p.with_name(p.name + '.before_control_nodes') for p in changes}
    if any(p.exists() for p in (*copies.values(), *backups.values())):
        raise ValueError('Target file or backup already exists; refusing to overwrite')
    if not (dest / 'tennisbot_control/__init__.py').is_file():
        raise ValueError('Python package skeleton missing')
    if not all(p.is_file() for p in copies):
        raise ValueError('Release files missing')
    for p, b in backups.items():
        shutil.copy2(p, b)
    for p, content in changes.items():
        p.write_text(content)
    for source, target in copies.items():
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
    print('Installed control nodes; backed up setup.py and package.xml. Hardware unchanged.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workspace', type=Path)
    install(parser.parse_args().workspace)
