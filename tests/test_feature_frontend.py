"""
Kiểm thử front-end:
1. Giải mã keypoint logits 65 kênh (XFeat/SuperPoint) bằng một mô hình ONNX tự dựng (SpaceToDepth)
   -> định vị chính xác các chấm sáng đã biết toạ độ.
2. KLT tracker (GFTT và learned detector) bám được chuyển động tịnh tiến đã biết.
"""

import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from vio_system.feature_tracker import FeatureTracker  # noqa: E402
from vio_system.learned_detector import LearnedKeypointDetector, decode_keypoint_logits  # noqa: E402


def _textured_image(seed=0, w=640, h=480):
    rng = np.random.default_rng(seed)
    img = np.full((h + 200, w + 200), 90, dtype=np.uint8)
    for _ in range(500):
        x, y = rng.integers(0, w + 200), rng.integers(0, h + 200)
        cv2.rectangle(img, (int(x), int(y)), (int(x + rng.integers(4, 18)), int(y + rng.integers(4, 18))),
                      int(rng.integers(0, 255)), -1)
    return cv2.GaussianBlur(img, (3, 3), 0)


def test_decode_depth_to_space_order():
    logits = np.full((65, 2, 3), -10.0, dtype=np.float32)
    # Cell (row=1, col=2), offset (dy=5, dx=3) -> pixel (y=13, x=19)
    logits[5 * 8 + 3, 1, 2] = 10.0
    heat = decode_keypoint_logits(logits)
    assert heat.shape == (16, 24)
    y, x = np.unravel_index(np.argmax(heat), heat.shape)
    assert (y, x) == (13, 19)


@pytest.fixture
def toy_onnx_model(tmp_path):
    onnx = pytest.importorskip("onnx")
    from onnx import TensorProto, helper
    H, W = 224, 320
    inp = helper.make_tensor_value_info("image", TensorProto.FLOAT, [1, 1, H, W])
    out_k = helper.make_tensor_value_info("keypoints", TensorProto.FLOAT, [1, 65, H // 8, W // 8])
    out_h = helper.make_tensor_value_info("heatmap", TensorProto.FLOAT, [1, 1, H // 8, W // 8])
    scale = helper.make_tensor("scale", TensorProto.FLOAT, [], [0.2])
    nodes = [
        helper.make_node("Mul", ["image", "scale"], ["scaled"]),
        helper.make_node("SpaceToDepth", ["scaled"], ["s2d"], blocksize=8),
        helper.make_node("ReduceMean", ["s2d"], ["dust"], axes=[1], keepdims=1),
        helper.make_node("Concat", ["s2d", "dust"], ["keypoints"], axis=1),
        helper.make_node("Sigmoid", ["dust"], ["heatmap"]),
    ]
    graph = helper.make_graph(nodes, "toy_detector", [inp], [out_k, out_h], initializer=[scale])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 11)])
    model.ir_version = 7
    path = str(tmp_path / "toy.onnx")
    onnx.save(model, path)
    return path


def test_learned_detector_localizes_points(toy_onnx_model):
    det = LearnedKeypointDetector(model_path=toy_onnx_model, threshold=0.05)
    assert det.is_loaded
    img = np.zeros((480, 640), dtype=np.uint8)
    truth = [(100, 80), (300, 200), (500, 400), (620, 30)]
    for x, y in truth:
        cv2.circle(img, (x, y), 3, 255, -1)
    pts = det.detect(img, None, 10, min_distance=10)
    assert pts is not None
    pts = pts.reshape(-1, 2)
    for x, y in truth:
        d = np.min(np.hypot(pts[:, 0] - x, pts[:, 1] - y))
        assert d < 3.0, f"Diem ({x},{y}) lech {d:.1f}px"


@pytest.mark.parametrize("use_learned", [False, True])
def test_klt_tracks_known_translation(use_learned, toy_onnx_model):
    big = _textured_image()
    tr = FeatureTracker(max_features=150, grid_rows=4, grid_cols=6,
                        detector="xfeat" if use_learned else "gftt", detector_model=toy_onnx_model)
    if use_learned:
        assert tr.detector_name == "xfeat"
        tr.learned.threshold = 0.0
    errs = []
    prev = None
    for k in range(8):
        dx, dy = 3 * k, 2 * k
        frame = big[100 + dy:580 + dy, 100 + dx:740 + dx]
        cur, lost = tr.track(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR))
        if prev is not None:
            for fid, (u, v) in cur.items():
                if fid in prev:
                    errs.append(np.hypot((prev[fid][0] - u) - 3, (prev[fid][1] - v) - 2))
        prev = cur
    assert len(cur) > 60
    assert np.median(errs) < 0.2


def test_threaded_camera_overlaps_io_and_processing():
    """Đọc camera ở luồng riêng: tổng thời gian ~ max(I/O, xử lý) thay vì I/O + xử lý."""
    import time
    from vio_system.xtion_rgbd import XtionRgbdCamera

    class FakeCam(XtionRgbdCamera):
        def _read_backend(self):
            time.sleep(0.03)                       # chờ USB 30 ms
            self.last_timestamp = time.time()
            return True, np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32), None

    def loop(threaded):
        cam = FakeCam(camera_id=-1, threaded=threaded)
        cam.is_running = True
        cam.backend_mode = "OPENNI2"
        t0 = time.time()
        for _ in range(15):
            ok, *_ = cam.read()
            assert ok
            time.sleep(0.025)                      # xử lý VIO 25 ms
        dt = (time.time() - t0) / 15
        cam.is_running = False
        if cam._grab_thread is not None:
            cam._grab_thread.join(timeout=1.0)
        return dt

    seq, thr = loop(False), loop(True)
    assert seq > 0.05
    assert thr < 0.042


def test_qvga_scales_intrinsics():
    from vio_system.xtion_rgbd import XtionRgbdCamera
    cam = XtionRgbdCamera(camera_id=-1, resolution="qvga")
    assert (cam.width, cam.height) == (320, 240)
    assert abs(cam.fx - 262.5) < 1e-9 and abs(cam.cx - 159.5) < 1e-9
