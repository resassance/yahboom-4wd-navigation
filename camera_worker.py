import json
import sys
from pathlib import Path

from snapshot import SnapshotConfig


def open_camera(config):
    import cv2

    print('Opening camera device %s with backend %s' % (config.device, config.backend), file=sys.stderr, flush=True)
    capture = cv2.VideoCapture(config.device) if config.backend == 'default' else cv2.VideoCapture(config.device, cv2.CAP_V4L2)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError('Camera could not be opened: ' + str(config.device))
    return capture


def read_frame(capture):
    ok, frame = capture.read()
    if not ok or frame is None or frame.ndim != 3 or frame.shape[2] != 3:
        raise RuntimeError('Camera read failed')
    return frame


def capture_frames(config, camera=None):
    import cv2

    capture = camera
    frames = []
    last_frame = None
    error = None
    backend = None
    try:
        if capture is None:
            capture = open_camera(config)
        backend = capture.getBackendName()
        print('Camera opened with %s, reading frames' % backend, file=sys.stderr, flush=True)
        for index in range(config.warmup_frames + config.frames):
            last_frame = read_frame(capture).copy()
            if index == 0:
                print('First frame received', file=sys.stderr, flush=True)
            if index >= config.warmup_frames:
                frames.append(last_frame)
    except Exception as exc:
        if last_frame is None:
            raise
        error = str(exc)
        if not frames:
            frames = [last_frame]
    finally:
        if camera is None and capture is not None:
            capture.release()
    return frames, {'ok': True, 'complete': error is None and len(frames) == config.frames, 'error': error, 'backend': backend, 'opencv_version': cv2.__version__, 'frames': len(frames)}


def write_json(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data))
    temporary.replace(path)


def write_capture(response, frames, metadata):
    import cv2
    import numpy as np

    frames = [cv2.resize(frame, (640, max(1, round(frame.shape[0] * 640 / frame.shape[1])))) if frame.shape[1] > 640 else frame for frame in frames]
    np.savez_compressed(response.with_name('frames.npz'), **{'frame_%02d' % i: frame for i, frame in enumerate(frames)})
    write_json(response, metadata)


def serve(config, response):
    folder = response.parent
    request = folder / 'capture.request'
    shutdown = folder / 'shutdown'
    camera = open_camera(config)
    try:
        print('Camera opened with %s, waiting for the first frame' % camera.getBackendName(), file=sys.stderr, flush=True)
        read_frame(camera)
        write_json(folder / 'ready.json', {'backend': camera.getBackendName()})
        while not shutdown.exists():
            if request.exists():
                request.unlink()
                frames, metadata = capture_frames(config, camera)
                write_capture(response, frames, metadata)
            elif not camera.grab():
                raise RuntimeError('Camera stream stopped while waiting for capture')
    finally:
        camera.release()


def main():
    response = Path(sys.argv[2])
    live = '--live' in sys.argv[3:]
    try:
        config = SnapshotConfig(**json.loads(Path(sys.argv[1]).read_text()))
        config.validate()
        if live:
            serve(config, response)
        else:
            frames, metadata = capture_frames(config)
            write_capture(response, frames, metadata)
        return 0
    except Exception as exc:
        write_json(response.with_name('error.json') if live else response, {'ok': False, 'error': str(exc)})
        return 1


if __name__ == '__main__':
    sys.exit(main())
