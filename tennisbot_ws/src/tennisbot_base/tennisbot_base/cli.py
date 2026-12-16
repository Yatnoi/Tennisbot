"""Bench tool for the wheel motors. Works without ROS running.

    ros2 run tennisbot_base motor_cli status
    ros2 run tennisbot_base motor_cli config          # show configuration and all settings
    ros2 run tennisbot_base motor_cli bringup         # configure, calibrate, arm, then stop
    ros2 run tennisbot_base motor_cli calibrate       # calibrate both again, even if calibrated
    ros2 run tennisbot_base motor_cli drive 60 60     # wheel RPM, left right, for 2 s
    ros2 run tennisbot_base motor_cli stop

Stop base_node first: only one program can use the motors at a time.
"""
import argparse
from pathlib import Path
import time

from .drive import DriveConfig, DualDrive
from .v4 import I2CBus, PARAMS


def default_config_path():
    source = Path(__file__).resolve().parent.parent / 'config' / 'base.yaml'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('tennisbot_base')) / 'config' / 'base.yaml'


def load(path):
    """Read the base_node section of the ROS parameter file."""
    import yaml
    values = yaml.safe_load(Path(path).read_text())['base_node']['ros__parameters']
    return values.get('i2c_bus', 1), DriveConfig.from_dict(values)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', help='parameter file (default: config/base.yaml)')
    commands = parser.add_subparsers(dest='action', required=True)
    for name in ('status', 'config', 'bringup', 'calibrate', 'stop'):
        commands.add_parser(name)
    drive_parser = commands.add_parser('drive')
    drive_parser.add_argument('left', type=float, help='left wheel RPM, positive = forward')
    drive_parser.add_argument('right', type=float)
    drive_parser.add_argument('--seconds', type=float, default=2.0)
    args = parser.parse_args()

    bus_number, config = load(args.config or default_config_path())
    bus = I2CBus(bus_number)
    drive = DualDrive(bus, config)
    sides = list(zip(('left ', 'right'), drive.motors))
    try:
        if args.action == 'status':
            for name, motor in sides:
                print(name, motor.status())
        elif args.action == 'config':
            for name, motor in sides:
                print(name, motor.read_config())
                print('     ', {param: motor.read_param(param) for param in PARAMS})
        elif args.action == 'stop':
            drive.stop()
        elif args.action == 'bringup':
            drive.bring_up()
            drive.stop()
            print('Both motors configured and calibrated.')
        elif args.action == 'calibrate':
            left, right = drive.recalibrate()
            drive.stop()
            print('\nTo use this calibration at every start-up (firmware V4.1), put these in '
                  'base.yaml under base_node:')
            for side, config in (('left', left), ('right', right)):
                print(f'    {side}_direction: {config.direction}')
                print(f'    {side}_zero_deg: {config.zero_deg:.2f}')
        elif args.action == 'drive':
            drive.bring_up()
            end = time.monotonic() + args.seconds
            while time.monotonic() < end:
                drive.command(args.left, args.right)
                print(' | '.join(str(t) for t in drive.read()), flush=True)
                time.sleep(0.04)
    finally:
        if args.action in ('bringup', 'calibrate', 'drive'):
            drive.stop()
        bus.close()


if __name__ == '__main__':
    main()
