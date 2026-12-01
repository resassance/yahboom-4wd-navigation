import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from dataclasses import asdict, dataclass
from pathlib import Path

from color_detection import ColorDetector
from camera_gimbal import validate_pose


class CameraShutdownError(RuntimeError):
    pass


def valid_distance(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value) and value > 0


@dataclass(frozen=True)
class SnapshotConfig:
    device: object = 0
    backend: str = "default"
    timeout_seconds: float = 8.0
    startup_wait_seconds: float = 0.0
    frames: int = 5
    warmup_frames: int = 3
    settle_seconds: float = 0.3
    distance_tolerance_cm: float = 2.0
    min_distance_cm: float = 5.0
    max_distance_cm: float = 60.0
    target_point: tuple = (0.5, 0.45)
    target_alignment_confirmed: bool = False
    calibration: dict = None
    pan_deg: float = 90.0
    tilt_deg: float = 90.0

    def validate(self):
        validate_pose(self.pan_deg, self.tilt_deg)
        if not ((type(self.device) is int and self.device >= 0) or (isinstance(self.device, str) and self.device)):
            raise ValueError("Camera device must be an index or a path")
        if self.backend not in ("default", "v4l2"):
            raise ValueError("Camera backend must be default or v4l2")
        for name, low, high in (("timeout_seconds", 0.1, 30), ("startup_wait_seconds", 0, 60), ("settle_seconds", 0, 2), ("distance_tolerance_cm", 0, 10), ("min_distance_cm", 1, 400), ("max_distance_cm", 1, 400)):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError("Invalid camera configuration: " + name)
        if type(self.frames) is not int or not 3 <= self.frames <= 8 or type(self.warmup_frames) is not int or not 0 <= self.warmup_frames <= 10:
            raise ValueError("Capture 3..8 frames after 0..10 warmup frames")
        if self.min_distance_cm >= self.max_distance_cm or type(self.target_alignment_confirmed) is not bool:
            raise ValueError("Invalid camera working range or alignment flag")
        if not isinstance(self.target_point, (list, tuple)) or len(self.target_point) != 2 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 < v < 1 for v in self.target_point):
            raise ValueError("Camera target point must contain two fractions within 0..1")
        if self.calibration is not None:
            c = self.calibration
            required = {"image_width", "image_height", "fx", "fy", "cx", "cy", "distortion", "ultrasound_origin_camera_cm", "ultrasound_direction_camera", "front_plane"}
            if not isinstance(c, dict) or set(c) != required:
                raise ValueError("Camera calibration fields are incomplete")
            for name in ("image_width", "image_height", "fx", "fy", "cx", "cy"):
                v = c[name]
                if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0 or (name in ("fx", "fy", "image_width", "image_height") and v == 0):
                    raise ValueError("Invalid camera calibration: " + name)
            for name, sizes in (("distortion", (4, 5, 8)), ("ultrasound_origin_camera_cm", (3,)), ("ultrasound_direction_camera", (3,))):
                values = c[name]
                if not isinstance(values, (list, tuple)) or len(values) not in sizes or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
                    raise ValueError("Invalid camera calibration: " + name)
            if abs(sum(v * v for v in c['ultrasound_direction_camera']) - 1) > 0.01 or type(c['front_plane']) is not bool:
                raise ValueError("Ultrasound direction must be a unit vector; front_plane must be boolean")


def load_snapshot_config(path):
    c = SnapshotConfig(**json.loads(Path(path).read_text(encoding="utf-8")))
    c.validate()
    return c


def target_projection(shape, distance, config):
    import cv2
    import numpy as np

    height, width = shape[:2]
    fallback = (width * config.target_point[0], height * config.target_point[1])
    c = config.calibration
    if c is None or not valid_distance(distance):
        return fallback, None
    sx, sy = width / c['image_width'], height / c['image_height']
    if abs(sx - sy) > 0.001:
        return None, None
    matrix = np.array([[c['fx'] * sx, 0, c['cx'] * sx], [0, c['fy'] * sy, c['cy'] * sy], [0, 0, 1]], dtype=float)
    point = np.array(c['ultrasound_origin_camera_cm']) + distance * np.array(c['ultrasound_direction_camera'])
    if point[2] <= 0:
        return None, None
    pixels, _ = cv2.projectPoints(point.reshape(1, 3).astype(float), np.zeros(3), np.zeros(3), matrix, np.array(c['distortion'], dtype=float))
    return tuple(float(v) for v in pixels.reshape(2)), (matrix, point[2])


def contains(box, point):
    return box is not None and point is not None and box[0] <= point[0] <= box[0] + box[2] and box[1] <= point[1] <= box[1] + box[3]


def box_inside_roi(box, roi):
    x, y, width, height = box
    left, top, roi_width, roi_height = roi
    return left < x and top < y and x + width < left + roi_width and y + height < top + roi_height


def nearest_red_edge(readings, target_x, image_width):
    side = None
    for reading in readings:
        box = reading['box']
        if box is None or not box_inside_roi(box, reading['roi_box']):
            return None
        left = target_x - box[0]
        right = box[0] + box[2] - target_x
        if abs(right - left) < image_width * 0.05:
            return None
        nearest = 'left' if left < right else 'right'
        if side is not None and side != nearest:
            return None
        side = nearest
    return side


def analyze_frames(frames, distance, config, color_config):
    import cv2
    import numpy as np

    result = dict(color="unknown", reason="insufficient_frames", box=None, width_cm=None, geometry_assumption=None, target_bound=False)
    if not frames:
        return result
    detector = ColorDetector(color_config)
    readings = [detector.process(frame) for frame in frames]
    final = readings[-1]
    colors = {r['candidate'] for r in readings if r['candidate'] != 'unknown'}
    point, metric = target_projection(frames[-1].shape, distance, config)
    color = final['label'] if len(colors) == 1 else 'unknown'
    if any(r['reason'] == 'ambiguous' for r in readings):
        color = 'unknown'
    box = final['box']
    bound = all(contains(r['box'], point) for r in readings[-color_config.confirm_frames:])
    if not bound:
        color = 'unknown'
    if color == 'unknown':
        gray = cv2.cvtColor(frames[-1], cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(cv2.GaussianBlur(gray, (3, 3), 0), 50, 150)
        contours = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        height, width = gray.shape
        candidates = [list(cv2.boundingRect(c)) for c in contours if cv2.contourArea(c) >= width * height * color_config.min_area_ratio]
        candidates = [b for b in candidates if contains(b, point) and b[0] > 0 and b[1] > 0 and b[0] + b[2] < width - 1 and b[1] + b[3] < height - 1]
        box = candidates[0] if len(candidates) == 1 else None
    edge_side = None
    if color == 'red':
        edge_side = nearest_red_edge(readings[-color_config.confirm_frames:], point[0], frames[-1].shape[1])
    width_cm = None
    roi = final['roi_box']
    clipped = color != 'unknown' and box is not None and not box_inside_roi(box, roi)
    if metric is not None and config.calibration['front_plane'] and contains(box, point) and not clipped:
        x, y, w, h = box
        height, width = frames[-1].shape[:2]
        if x > 0 and y > 0 and x + w < width - 1 and y + h < height - 1:
            matrix, depth = metric
            endpoints = np.array([[[x, y + h / 2]], [[x + w, y + h / 2]]], dtype=float)
            rays = cv2.undistortPoints(endpoints, matrix, np.array(config.calibration['distortion'], dtype=float)).reshape(2, 2)
            width_cm = float(abs(rays[1, 0] - rays[0, 0]) * depth)
    return dict(color=color, edge_side=edge_side, reason=final['reason'] if color != 'unknown' else 'unknown_or_unbound_target', box=box, width_cm=width_cm, geometry_assumption='front_plane' if width_cm is not None else None, target_bound=bound, target_pixel=list(point) if point is not None else None, frame_size=[frames[-1].shape[1], frames[-1].shape[0]], red_ratio=final['red_ratio'], blue_ratio=final['blue_ratio'])


def process_holds_device(pid, device):
    for descriptor in Path('/proc', str(pid), 'fd').iterdir():
        try:
            if descriptor.samefile(device):
                return True
        except OSError:
            continue
    return False


def release_camera_streamer(device, emit):
    try:
        result = subprocess.run(['fuser', str(device)], capture_output=True, text=True, timeout=1)
    except (OSError, subprocess.TimeoutExpired) as exc:
        emit('camera_release_error', device=str(device), error=str(exc))
        return
    for pid in (int(token) for token in result.stdout.split() if token.isdigit()):
        try:
            descriptor = os.pidfd_open(pid)
            try:
                executable = Path(os.readlink('/proc/%d/exe' % pid)).name
                if executable != 'mjpg_streamer' or not process_holds_device(pid, device):
                    emit('camera_owner_skipped', device=str(device), pid=pid, executable=executable)
                    continue
                signal.pidfd_send_signal(descriptor, signal.SIGTERM)
                emit('camera_streamer_stopping', device=str(device), pid=pid)
            finally:
                os.close(descriptor)
        except (OSError, AttributeError) as exc:
            emit('camera_release_error', device=str(device), pid=pid, error=str(exc))


class LiveCapture:
    def __init__(self, config, emit, stop, release_streamer=False):
        self.config = config
        self.emit = emit
        self.stop = stop
        self.release_streamer = release_streamer
        self.directory = None
        self.process = None
        self.error = None

    def start(self):
        wait_seconds = self.config.startup_wait_seconds
        deadline = time.monotonic() + wait_seconds
        device = self.config.device
        path = Path('/dev/video%d' % device if isinstance(device, int) else device)
        waiting_for_device = False
        release_pending = self.release_streamer
        while not self.stop.is_set():
            remaining = deadline - time.monotonic()
            if wait_seconds and remaining <= 0:
                if self.error is None:
                    self.error = TimeoutError('Camera device did not become ready: ' + str(path))
                    self.emit('camera_session_error', device=str(path), backend=self.config.backend, error=str(self.error))
                return
            present = path.is_char_device() if wait_seconds or release_pending else False
            if wait_seconds and not present:
                if not waiting_for_device:
                    self.emit('camera_waiting_for_device', device=str(path), timeout_seconds=wait_seconds)
                    waiting_for_device = True
                self.stop.wait(min(0.25, remaining))
                continue
            if release_pending and present:
                release_camera_streamer(path, self.emit)
                release_pending = False
                if self.stop.is_set():
                    break
            timeout = self.config.timeout_seconds
            if wait_seconds:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    continue
                timeout = min(timeout, remaining)
            self.open_once(timeout)
            remaining = deadline - time.monotonic()
            if self.error is None or remaining <= 0:
                return
            self.emit('camera_open_retry', device=str(path), remaining_seconds=round(remaining, 2))
            self.stop.wait(min(0.5, remaining))
        raise InterruptedError('Stop requested during camera startup')

    def open_once(self, timeout):
        self.error = None
        self.directory = tempfile.TemporaryDirectory(prefix='yahboom-camera-live-')
        self.folder = Path(self.directory.name)
        request = self.folder / 'config.json'
        request.write_text(json.dumps(asdict(self.config)), encoding='utf-8')
        worker = Path(__file__).with_name('camera_worker.py')
        self.emit('camera_session_opening', device=self.config.device, backend=self.config.backend)
        try:
            with (self.folder / 'stderr.log').open('wb') as stderr:
                self.process = subprocess.Popen(
                    [sys.executable, str(worker), str(request), str(self.folder / 'result.json'), '--live'],
                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=stderr,
                )
            metadata = self.wait_for('ready.json', 'camera_start_timeout', timeout)
            self.emit('camera_session_ready', device=self.config.device, **metadata)
        except InterruptedError:
            self.close()
            raise
        except (OSError, RuntimeError, TimeoutError) as exc:
            self.fail(exc)

    def wait_for(self, name, timeout_reason, timeout=None):
        deadline = time.monotonic() + (self.config.timeout_seconds if timeout is None else timeout)
        response = self.folder / name
        error = self.folder / 'error.json'
        while True:
            if self.stop.is_set():
                raise InterruptedError('Stop requested during camera session')
            if error.is_file():
                raise RuntimeError(json.loads(error.read_text())['error'])
            if response.is_file():
                return json.loads(response.read_text())
            if self.process.poll() is not None:
                message = json.loads(error.read_text())['error'] if error.is_file() else 'Camera session stopped'
                raise RuntimeError(message)
            if time.monotonic() >= deadline:
                raise TimeoutError(timeout_reason)
            self.stop.wait(0.02)

    def fail(self, error):
        self.error = error
        self.close()

    def capture(self):
        import numpy as np

        if self.error is not None:
            raise self.error
        response = self.folder / 'result.json'
        try:
            if response.exists():
                response.unlink()
            (self.folder / 'capture.request').touch()
            metadata = self.wait_for(response.name, 'camera_timeout')
            with np.load(self.folder / 'frames.npz', allow_pickle=False) as stored:
                frames = [stored[key].copy() for key in sorted(stored.files)]
            return frames, metadata
        except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
            self.fail(exc)
            raise

    def close(self):
        if self.directory is None:
            return
        process = self.process
        if process is not None and process.poll() is None:
            (self.folder / 'shutdown').touch()
            try:
                process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                try:
                    process.terminate()
                    process.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    try:
                        process.wait(timeout=1)
                    except subprocess.TimeoutExpired as exc:
                        raise CameraShutdownError('Camera process could not be stopped') from exc
        if self.error is not None:
            stderr = (self.folder / 'stderr.log').read_text(errors='replace')[-2000:].strip()
            self.emit('camera_session_error', device=self.config.device, backend=self.config.backend,
                      error=str(self.error), stderr=stderr)
        self.directory.cleanup()
        self.directory = None
        self.process = None
        self.emit('camera_session_closed')


class SnapshotInspector:
    def __init__(self, config, color_config, directory, emit, stop, save_images=False, allow_blue_push=False):
        config.validate()
        color_config.validate()
        if config.frames < color_config.confirm_frames:
            raise ValueError("Snapshot frames must cover color confirmation")
        self.config = config
        self.color_config = color_config
        self.directory = Path(directory)
        self.emit = emit
        self.stop = stop
        self.save_images = save_images
        self.allow_blue_push = allow_blue_push
        self.number = 0
        self.live_camera = None

    def start_camera(self, release_streamer=False):
        device = self.config.device
        if isinstance(device, int) or device.startswith('/dev/'):
            self.live_camera = LiveCapture(self.config, self.emit, self.stop, release_streamer)
            self.live_camera.start()

    def close(self):
        if self.live_camera is not None:
            self.live_camera.close()

    def capture(self):
        if self.live_camera is not None:
            return self.live_camera.capture()
        import numpy as np

        with tempfile.TemporaryDirectory(prefix='yahboom-shot-') as folder:
            folder = Path(folder)
            request, response = folder / 'request.json', folder / 'result.json'
            request.write_text(json.dumps(asdict(self.config)), encoding='utf-8')
            worker = Path(__file__).with_name('camera_worker.py')
            deadline = time.monotonic() + self.config.timeout_seconds
            self.emit('snapshot_opening', device=self.config.device, backend=self.config.backend)
            with (folder / 'stderr.log').open('wb') as stderr:
                process = subprocess.Popen([sys.executable, str(worker), str(request), str(response)], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=stderr)
                try:
                    while process.poll() is None:
                        if self.stop.is_set():
                            raise InterruptedError('Stop requested during snapshot')
                        if time.monotonic() >= deadline:
                            raise TimeoutError('camera_timeout')
                        self.stop.wait(0.02)
                finally:
                    if process.poll() is None:
                        try:
                            process.terminate()
                        except OSError:
                            pass
                        try:
                            process.wait(timeout=0.5)
                        except (OSError, subprocess.TimeoutExpired):
                            try:
                                process.kill()
                            except OSError:
                                pass
                            try:
                                process.wait(timeout=1)
                            except (OSError, subprocess.TimeoutExpired) as exc:
                                self.emit('snapshot_shutdown_failed', pid=process.pid)
                                raise CameraShutdownError('Camera process could not be stopped') from exc
                    self.emit('snapshot_closed', process_exit=process.returncode)
                    if process.returncode:
                        details = (folder / 'stderr.log').read_text(errors='replace')[-2000:].strip()
                        if details:
                            self.emit('snapshot_worker_error', device=self.config.device, backend=self.config.backend, stderr=details)
            if not response.is_file():
                error = (folder / 'stderr.log').read_text(errors='replace')[-1500:]
                raise RuntimeError('Camera worker failed: ' + error)
            metadata = json.loads(response.read_text())
            if not metadata.get('ok') or process.returncode != 0:
                raise RuntimeError(metadata.get('error', 'Camera worker failed'))
            with np.load(folder / 'frames.npz', allow_pickle=False) as stored:
                frames = [stored[key].copy() for key in sorted(stored.files)]
            return frames, metadata

    def inspect(self, distance_before=None, measure_after=None):
        self.number += 1
        base = dict(label='unknown', source='camera', push_authorized=False, camera_open=False, distance_before_cm=distance_before, distance_after_cm=None, reason='camera_error')
        try:
            frames, metadata = self.capture()
            if self.stop.is_set():
                raise InterruptedError('Stop requested after snapshot')
            after = measure_after() if measure_after is not None else distance_before
            stable = valid_distance(distance_before) and valid_distance(after) and abs(distance_before - after) <= self.config.distance_tolerance_cm
            in_range = stable and self.config.min_distance_cm <= after <= self.config.max_distance_cm
            analyzed = analyze_frames(frames, after if stable else None, self.config, self.color_config)
            result = {**base, **analyzed, 'distance_after_cm': after, 'distance_stable': stable, 'distance_tolerance_cm': self.config.distance_tolerance_cm, 'capture': metadata}
            result['camera_open'] = self.live_camera is not None
            if not in_range:
                result.update(width_cm=None, geometry_assumption=None, reason='invalid_or_changed_distance' if not stable else 'outside_working_range')
            complete = metadata.get('complete', True)
            if complete and stable and in_range and analyzed['color'] == 'red' and self.config.target_alignment_confirmed:
                result.update(label='dangerous', reason='confirmed_red')
            elif complete and stable and in_range and analyzed['color'] == 'blue' and self.config.target_alignment_confirmed:
                result.update(label='permitted', reason='confirmed_blue', push_authorized=self.allow_blue_push)
            elif analyzed['color'] in ('red', 'blue') and not self.config.target_alignment_confirmed:
                result['reason'] = 'target_alignment_not_confirmed'
            if not complete:
                result.update(label='unknown', push_authorized=False, width_cm=None, geometry_assumption=None, reason='camera_partial')
            if self.save_images and frames:
                import cv2
                image = frames[-1].copy()
                if analyzed['box']:
                    x, y, w, h = analyzed['box']
                    cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 255), 1)
                if analyzed.get('target_pixel') is not None:
                    target = tuple(round(v) for v in analyzed['target_pixel'])
                    if 0 <= target[0] < image.shape[1] and 0 <= target[1] < image.shape[0]:
                        cv2.drawMarker(image, target, (0, 255, 0), cv2.MARKER_CROSS, 16, 1)
                cv2.putText(image, analyzed['color'], (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
                text = 'US: %s cm | %s' % (after, result['reason'])
                cv2.putText(image, text, (10, image.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
                path = self.directory / ('snapshot-%03d.jpg' % self.number)
                path.parent.mkdir(parents=True, exist_ok=True)
                if not cv2.imwrite(str(path), image):
                    raise RuntimeError('Snapshot image could not be saved')
                result['image_file'] = path.name
        except (InterruptedError, CameraShutdownError):
            raise
        except Exception as exc:
            result = {**base, 'reason': 'camera_timeout' if isinstance(exc, TimeoutError) else 'camera_error', 'error': str(exc)}
        self.emit('snapshot_result', **result)
        return result
