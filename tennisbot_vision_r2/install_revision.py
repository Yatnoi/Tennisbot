"""Upgrade the existing vision package without touching tuned YAML."""
from pathlib import Path
import argparse
import shutil
import datetime
import ast

def install(ws):
    root=Path(__file__).resolve().parent
    dest=ws.expanduser().resolve()/'src/tennisbot_vision/tennisbot_vision'
    if not (dest/'detector.py').is_file() or not (dest/'ball_detector_node.py').is_file():
        raise RuntimeError('Existing Vision R1 installation required')
    names=('ball_detector_node.py','tracking.py','localization.py')
    for name in names: ast.parse((root/name).read_text())
    backup=ws.expanduser().resolve()/'revision_backups'/('vision_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True)
    for name in names:
        if (dest/name).exists(): shutil.copy2(dest/name,backup/name)
    for name in names: shutil.copy2(root/name,dest/name)
    print('Updated vision code. YAML unchanged. Backup:',backup)

if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('workspace',type=Path); install(p.parse_args().workspace)
