"""Add the motor node to the existing empty ROS packages; preserve metadata."""
import argparse
import ast
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent


def add_deps(path, deps, interface=False):
    text = path.read_text()
    tree = ET.fromstring(text)
    existing = {(el.tag, (el.text or '').strip()) for el in tree}
    tags = []
    for tag, dep in deps:
        if (tag, dep) not in existing and ('depend', dep) not in existing:
            tags.append(f'  <{tag}>{dep}</{tag}>')
    if interface and ('member_of_group', 'rosidl_interface_packages') not in existing:
        tags.append('  <member_of_group>rosidl_interface_packages</member_of_group>')
    if not tags:
        return text
    result = text.replace('</package>', '\n'.join(tags) + '\n</package>', 1)
    ET.fromstring(result)
    return result


def add_setup(path):
    text = path.read_text()
    tree = ast.parse(text)
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Name) and n.func.id == 'setup']
    if len(calls) != 1:
        raise ValueError('Nonstandard setup.py; use README manual instructions')
    kw = {x.arg: x.value for x in calls[0].keywords}
    data = kw['data_files']
    ep = kw['entry_points']
    if not isinstance(data, ast.List) or not isinstance(ep, ast.Dict):
        raise ValueError('Nonstandard setup.py; use README manual instructions')
    scripts = next(v for k, v in zip(ep.keys, ep.values)
                   if isinstance(k, ast.Constant) and k.value == 'console_scripts')
    if not isinstance(scripts, ast.List):
        raise ValueError('Nonstandard console_scripts')
    lines = text.splitlines(keepends=True)
    offsets = [0]
    for line in lines:
        offsets.append(offsets[-1] + len(line))
    inserts = []
    if 'motor_node = tennisbot_hardware.motor_node:main' not in text:
        inserts.append((offsets[scripts.lineno - 1] + scripts.col_offset + 1,
                        "\n            'motor_node = tennisbot_hardware.motor_node:main',"))
    if 'config/motors.yaml' not in text:
        inserts.append((offsets[data.lineno - 1] + data.col_offset + 1,
                        "\n        ('share/tennisbot_hardware/config', ['config/motors.yaml']),"))
    for pos, val in sorted(inserts, reverse=True):
        text = text[:pos] + val + text[pos:]
    ast.parse(text)
    return text


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('workspace', type=Path)
    a = p.parse_args()
    src = a.workspace.expanduser().resolve() / 'src'
    hw = src / 'tennisbot_hardware'
    interface = src / 'tennisbot_interfaces'
    copies = {ROOT / 'tennisbot_hardware' / name: hw / 'tennisbot_hardware' / name
              for name in ('motor_protocol.py', 'motor_node.py')}
    copies[ROOT / 'config/motors.yaml'] = hw / 'config/motors.yaml'
    copies[ROOT / 'msg/WheelCommand.msg'] = interface / 'msg/WheelCommand.msg'
    copies[ROOT / 'tests/test_motor_protocol.py'] = hw / 'test/test_motor_protocol.py'
    if any(d.exists() for d in copies.values()):
        raise SystemExit('Target application files already exist; refusing to overwrite.')
    cmake = interface / 'CMakeLists.txt'
    ctext = cmake.read_text()
    if 'rosidl_generate_interfaces' in ctext or ctext.count('ament_package()') != 1:
        raise SystemExit('Nonempty/nonstandard interfaces CMakeLists; merge manually (see README).')
    ctext = ctext.replace('ament_package()', '''find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WheelCommand.msg"
  DEPENDENCIES std_msgs
)
ament_export_dependencies(rosidl_default_runtime)

ament_package()''')
    changes = {cmake: ctext,
               hw / 'setup.py': add_setup(hw / 'setup.py'),
               hw / 'package.xml': add_deps(hw / 'package.xml', [('exec_depend', x) for x in
                  ('rclpy', 'rcl_interfaces', 'sensor_msgs', 'diagnostic_msgs', 'std_srvs',
                   'tennisbot_interfaces', 'python3-smbus2')]),
               interface / 'package.xml': add_deps(interface / 'package.xml', [
                  ('buildtool_depend', 'rosidl_default_generators'),
                  ('exec_depend', 'rosidl_default_runtime'), ('depend', 'std_msgs')], True)}
    backups = {path: path.with_name(path.name + '.before_motor_node') for path in changes}
    if any(path.exists() for path in backups.values()):
        raise SystemExit('Backup already exists; inspect previous installation before continuing.')
    # Validate all inputs before modifying any package.
    for source in copies:
        if not source.is_file():
            raise FileNotFoundError(source)
    for path, backup in backups.items():
        shutil.copy2(path, backup)
    for path, contents in changes.items():
        path.write_text(contents)
    for source, dest in copies.items():
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, dest)
    print('Installed motor node and WheelCommand interface. Original metadata backed up.')


if __name__ == '__main__':
    main()
