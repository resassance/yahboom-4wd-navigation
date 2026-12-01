import argparse
import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path


def collect(device='/dev/video0'):
    nodes = sorted(Path('/dev').glob('video*'))
    report = dict(python=sys.version, executable=sys.executable, platform=platform.platform(), effective_uid=os.geteuid(), device=device,
                  devices=[dict(path=str(p), readable=os.access(p, os.R_OK), writable=os.access(p, os.W_OK)) for p in nodes], commands=[])
    try:
        import cv2
        report['opencv_version'] = cv2.__version__
        report['video_io_build'] = [line for line in cv2.getBuildInformation().splitlines() if any(name in line for name in ('Video I/O', 'FFMPEG', 'GStreamer', 'v4l', 'avcodec', 'avformat'))]
    except Exception as exc:
        report['opencv_error'] = str(exc)
    commands = [['v4l2-ctl', '--list-devices'], ['v4l2-ctl', '-d', device, '--all', '--list-formats-ext']]
    if nodes:
        commands.append(['fuser', '-v'] + [str(p) for p in nodes[:16]])
    for command in commands:
        if shutil.which(command[0]) is None:
            report['commands'].append(dict(command=command, error='command_not_installed'))
            continue
        try:
            result = subprocess.run(command, capture_output=True, text=True, timeout=5)
            report['commands'].append(dict(command=command, exit_code=result.returncode, stdout=result.stdout[-12000:], stderr=result.stderr[-4000:]))
        except Exception as exc:
            report['commands'].append(dict(command=command, error=str(exc)))
    return report


def main():
    parser = argparse.ArgumentParser(description='Read-only camera/device diagnostics without GPIO or camera capture')
    parser.add_argument('--device', default='/dev/video0')
    parser.add_argument('--output', default='camera-diagnostics.json')
    args = parser.parse_args()
    path = Path(args.output)
    path.write_text(json.dumps(collect(args.device), ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(str(path.resolve()))


if __name__ == '__main__':
    main()
