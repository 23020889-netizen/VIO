"""
Learned Keypoint Detector (XFeat / SuperPoint ONNX) - ISILAB VIO / UAV Project

Bộ phát hiện điểm đặc trưng học sâu chạy bằng ONNX, dùng THAY Shi-Tomasi chỉ ở bước phát hiện
(tracking vẫn bằng KLT -> chi phí mỗi khung trên Jetson Nano gần như không đổi, mạng chỉ chạy khi
cần bổ sung điểm).

Hỗ trợ mọi mô hình có đầu ra "keypoint logits" 65 kênh ở 1/8 độ phân giải (chuẩn SuperPoint):
    - XFeat (Potje et al., CVPR 2024): keypoints (1, 65, H/8, W/8) + heatmap tin cậy (1, 1, H/8, W/8)
    - SuperPoint (DeTone et al., 2018): semi (1, 65, H/8, W/8)
Giải mã: softmax 65 kênh -> bỏ kênh "dustbin" -> depth-to-space 8x8 -> NMS -> top-k theo lưới.

Backend: onnxruntime (CUDA / TensorRT EP nếu có trên Jetson) -> fallback OpenCV DNN.
Xuất mô hình: tools/export_xfeat_onnx.py
"""

import os
from typing import Optional, Tuple

import cv2
import numpy as np

try:
    import onnxruntime as ort
    ORT_AVAILABLE = True
except Exception:
    ort = None
    ORT_AVAILABLE = False


DEFAULT_MODEL_PATHS = [
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models", "xfeat_detector_320x224.onnx"),
    os.path.abspath("models/xfeat_detector_320x224.onnx"),
]


def find_default_model() -> Optional[str]:
    for p in DEFAULT_MODEL_PATHS:
        if os.path.exists(p):
            return os.path.abspath(p)
    return None


def decode_keypoint_logits(logits: np.ndarray, reliability: Optional[np.ndarray] = None) -> np.ndarray:
    """
    logits: (65, Hc, Wc) -> bản đồ điểm số toàn phân giải (Hc*8, Wc*8).
    Nếu có `reliability` (1, Hc, Wc) (XFeat), điểm số = xác suất keypoint * độ tin cậy (nội suy).
    """
    logits = logits.astype(np.float32)
    logits = logits - logits.max(axis=0, keepdims=True)
    e = np.exp(logits)
    prob = e / e.sum(axis=0, keepdims=True)
    prob = prob[:64]                                   # bỏ dustbin
    _, hc, wc = prob.shape
    heat = prob.reshape(8, 8, hc, wc).transpose(2, 0, 3, 1).reshape(hc * 8, wc * 8)
    if reliability is not None:
        rel = np.asarray(reliability, dtype=np.float32).reshape(hc, wc)
        rel_full = cv2.resize(rel, (wc * 8, hc * 8), interpolation=cv2.INTER_LINEAR)
        heat = heat * rel_full
    return heat


class LearnedKeypointDetector:
    def __init__(self, model_path: Optional[str] = None, input_size: Tuple[int, int] = (320, 224),
                 threshold: float = 0.005, nms_radius: int = 2, use_gpu: bool = True):
        """
        input_size: (W, H) của mạng (bội số 32). 320x224 ~ 1/2 ảnh 640x480 -> phù hợp Jetson Nano.
        threshold : ngưỡng điểm số sau khi nhân độ tin cậy.
        """
        self.model_path = model_path or find_default_model()
        self.input_w, self.input_h = input_size
        self.threshold = threshold
        self.nms_radius = nms_radius
        self.session = None
        self.net = None
        self.backend = "none"
        self.is_loaded = False
        if not self.model_path or not os.path.exists(self.model_path):
            return

        if ORT_AVAILABLE:
            try:
                providers = []
                if use_gpu:
                    avail = ort.get_available_providers()
                    for p in ("TensorrtExecutionProvider", "CUDAExecutionProvider"):
                        if p in avail:
                            providers.append(p)
                providers.append("CPUExecutionProvider")
                so = ort.SessionOptions()
                so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                self.session = ort.InferenceSession(self.model_path, sess_options=so, providers=providers)
                self.input_name = self.session.get_inputs()[0].name
                shape = self.session.get_inputs()[0].shape
                if isinstance(shape[2], int) and isinstance(shape[3], int):
                    self.input_h, self.input_w = int(shape[2]), int(shape[3])
                self.backend = "onnxruntime:" + self.session.get_providers()[0]
                self.is_loaded = True
            except Exception as e:
                print(f"[DETECTOR] onnxruntime khong nap duoc mo hinh ({e}), thu OpenCV DNN...")
                self.session = None

        if not self.is_loaded:
            try:
                self.net = cv2.dnn.readNetFromONNX(self.model_path)
                if use_gpu and hasattr(cv2.dnn, "DNN_BACKEND_CUDA"):
                    try:
                        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_CUDA)
                        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CUDA_FP16)
                    except Exception:
                        pass
                self.backend = "opencv_dnn"
                self.is_loaded = True
            except Exception as e:
                print(f"[DETECTOR] [WARN] Khong nap duoc mo hinh ONNX {self.model_path}: {e}")

        if self.is_loaded:
            print(f"[DETECTOR] Learned detector san sang: {os.path.basename(self.model_path)} "
                  f"({self.input_w}x{self.input_h}, backend={self.backend})")

    def _infer(self, gray: np.ndarray):
        img = cv2.resize(gray, (self.input_w, self.input_h), interpolation=cv2.INTER_AREA).astype(np.float32)
        blob = img[None, None, :, :]
        if self.session is not None:
            outs = self.session.run(None, {self.input_name: blob})
        else:
            self.net.setInput(blob)
            outs = self.net.forward(self.net.getUnconnectedOutLayersNames())
        outs = [np.asarray(o) for o in outs]
        logits = next(o for o in outs if o.ndim == 4 and o.shape[1] == 65)
        rel = next((o for o in outs if o.ndim == 4 and o.shape[1] == 1), None)
        return logits[0], (rel[0] if rel is not None else None)

    def score_map(self, gray: np.ndarray) -> np.ndarray:
        """Bản đồ điểm số ở độ phân giải ảnh gốc (H, W)."""
        logits, rel = self._infer(gray)
        heat = decode_keypoint_logits(logits, rel)
        h, w = gray.shape[:2]
        return cv2.resize(heat, (w, h), interpolation=cv2.INTER_LINEAR)

    def detect(self, gray: np.ndarray, mask: Optional[np.ndarray], max_corners: int,
               min_distance: int = 10) -> Optional[np.ndarray]:
        """
        Trả về mảng (N, 1, 2) float32 giống cv2.goodFeaturesToTrack (để dùng thay thế trực tiếp).
        NMS: giữ cực đại địa phương trong cửa sổ (2r+1)^2, rồi chọn tham lam theo `min_distance`.
        """
        if not self.is_loaded or max_corners <= 0:
            return None
        heat = self.score_map(gray)
        if mask is not None:
            heat = np.where(mask > 0, heat, 0.0).astype(np.float32)
        k = 2 * self.nms_radius + 1
        local_max = cv2.dilate(heat, np.ones((k, k), np.uint8))
        ys, xs = np.where((heat >= local_max) & (heat > self.threshold))
        if len(xs) == 0:
            return None
        order = np.argsort(-heat[ys, xs])
        ys, xs = ys[order], xs[order]
        taken = np.zeros(heat.shape, dtype=np.uint8)
        pts = []
        for x, y in zip(xs, ys):
            if taken[y, x]:
                continue
            pts.append((float(x), float(y)))
            cv2.circle(taken, (int(x), int(y)), min_distance, 1, -1)
            if len(pts) >= max_corners:
                break
        if not pts:
            return None
        return np.array(pts, dtype=np.float32).reshape(-1, 1, 2)
