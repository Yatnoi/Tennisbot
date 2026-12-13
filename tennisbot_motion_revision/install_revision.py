"""Install or upgrade the existing TennisBot motion packages, preserving backups."""
import argparse
from datetime import datetime, timezone
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workspace', type=Path)
    args = parser.parse_args()
    ws = args.workspace.expanduser().resolve()
    src = ws / 'src'
    hw = src / 'tennisbot_hardware'
    ctrl = src / 'tennisbot_control'
    interface = src / 'tennisbot_interfaces'
    releases = [
        (ROOT / 'tennisbot_motor_ros', hw, 'motor_node',
         ['motor_node.py', 'motor_protocol.py'], 'motors.yaml', 'test_motor_protocol.py'),
        (ROOT / 'tennisbot_control_ros', ctrl, 'cmd_vel_node',
         ['cmd_vel_node.py', 'odometry_node.py', 'common.py', 'kinematics.py'],
         'control.yaml', 'test_kinematics.py'),
    ]
    for pkg in (hw, ctrl, interface):
        if not (pkg / 'package.xml').is_file():
            raise SystemExit(f'Existing ROS package missing: {pkg}')
    msg = interface / 'msg/WheelCommand.msg'
    expected = ['std_msgs/Header header', 'float64 left_rad_s', 'float64 right_rad_s']
    copies = {}
    fresh = []
    for release, dest, entry, modules, config, test in releases:
        files = {release / dest.name / m: dest / dest.name / m for m in modules}
        files[release / 'config' / config] = dest / 'config' / config
        files[release / 'tests' / test] = dest / 'test' / test
        present = [p.exists() for p in files.values()]
        if not any(present):
            fresh.append(release)
            continue
        if not all(present) or f'{entry} = {dest.name}.' not in (dest / 'setup.py').read_text():
            raise SystemExit(f'Partial/nonstandard install at {dest}; inspect before upgrading.')
        copies.update(files)
    if msg.exists():
        fields = [x.split('#', 1)[0].strip() for x in msg.read_text().splitlines()]
        if [x for x in fields if x] != expected:
            raise SystemExit('Existing WheelCommand schema differs; refusing upgrade.')
    elif ROOT / 'tennisbot_motor_ros' not in fresh:
        raise SystemExit('WheelCommand missing; refusing upgrade.')
    if ROOT / 'tennisbot_motor_ros' in fresh and msg.exists():
        raise SystemExit('Partial motor install: WheelCommand exists without hardware module.')
    if not all(p.is_file() for p in copies):
        raise SystemExit('Release incomplete.')
    backup = ws / 'revision_backups' / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    for dest in copies.values():
        saved = backup / dest.relative_to(ws)
        saved.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(dest, saved)
    for release in fresh:
        subprocess.run([sys.executable, str(release / 'install_into_workspace.py'), str(ws)], check=True)
    for source, dest in copies.items():
        shutil.copy2(source, dest)
    print('Motion revision installed. Rebuild both packages.')
    if copies:
        print(f'Original files (including YAML settings) backed up at {backup}')
        print('Review and merge any custom settings; this release uses the supplied defaults.')


if __name__ == '__main__':
    main()
