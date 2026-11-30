"""
VIO KLT Feature Tracker Module - ISILAB VIO / UAV Project
Front-end theo chuẩn VINS-Mono (feature_tracker_node), tối ưu cho Jetson Nano:
1. CLAHE (clipLimit 3.0, tile 8x8)
2. KLT Pyramidal LK (21x21, 3 tầng) + Forward-Backward consistency check
3. Loại outlier bằng Fundamental-matrix RANSAC (VINS-Mono `rejectWithF`, ngưỡng 1 px)
4. Mặt nạ ưu tiên track sống lâu (VINS-Mono `setMask`): điểm bám lâu được giữ, điểm mới quá gần bị bỏ
5. Phát hiện điểm mới theo lưới (Grid bucketing) với bộ phát hiện tuỳ chọn:
     "gftt"  : Shi-Tomasi (mặc định, giống VINS-Mono)
     "xfeat" : mạng XFeat ONNX (learned_detector.py) - điểm lặp lại tốt hơn khi đổi sáng / mờ chuyển động
     "auto"  : dùng XFeat nếu có file models/xfeat_detector_320x224.onnx, ngược lại Shi-Tomasi
6. Tinh chỉnh sub-pixel (cornerSubPix) trên ảnh gốc độ phân giải đầy đủ
"""

import cv2
import numpy as np
from typing import Dict, List, Tuple, Optional


class FeatureTracker:
    def __init__(self, max_features: int = 200, grid_rows: int = 4, grid_cols: int = 5,
                 detector: str = "gftt", detector_model: Optional[str] = None,
                 min_distance: int = 20, f_threshold: float = 1.0, max_track_len: int = 60,
                 lk_win: int = 21, lk_levels: int = 3, fb_check: bool = True,
                 redetect_ratio: float = 0.85, detect_every: int = 5):
        """
        Tham số hiệu năng (Jetson Nano: lk_win=15, lk_levels=2, fb_check=False, redetect_ratio=0.7):
          fb_check       : KLT ngược để kiểm tra (x2 chi phí KLT). VINS-Mono gốc KHÔNG dùng, chỉ dựa F-RANSAC.
          redetect_ratio : chỉ phát hiện điểm mới khi số điểm < ratio * max_features.
          detect_every   : ngoài ra bổ sung định kỳ mỗi N khung.
        """
        self.max_features = max_features
        self.grid_rows = grid_rows
        self.grid_cols = grid_cols
        self.min_distance = min_distance          # VINS-Mono MIN_DIST (30 px @752x480; 20 px @640x480)
        self.f_threshold = f_threshold            # VINS-Mono F_THRESHOLD (px)
        self.max_track_len = max_track_len
        self.fb_check = fb_check
        self.redetect_ratio = redetect_ratio
        self.detect_every = max(1, int(detect_every))

        self.next_feature_id = 0
        self.prev_gray: Optional[np.ndarray] = None

        # CLAHE chuẩn VINS-Mono
        self.clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))

        # {feature_id: [(x, y), ...]} và vị trí hiện tại {feature_id: (x, y)}
        self.tracks: Dict[int, List[Tuple[float, float]]] = {}
        self.track_age: Dict[int, int] = {}
        self.current_points: Dict[int, Tuple[float, float]] = {}
        self.frame_counter = 0
        self.stats = {"fb_rejected": 0, "f_rejected": 0, "detected": 0}

        self.lk_params = dict(
            winSize=(int(lk_win), int(lk_win)),
            maxLevel=int(lk_levels),
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01)
        )
        self.subpix_criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01)

        # Bộ phát hiện điểm
        self.detector_name = detector.lower()
        self.learned = None
        if self.detector_name in ("xfeat", "auto"):
            try:
                from vio_system.learned_detector import LearnedKeypointDetector
                det = LearnedKeypointDetector(model_path=detector_model)
                if det.is_loaded:
                    self.learned = det
            except Exception as e:
                print(f"[TRACKER] Khong khoi tao duoc learned detector: {e}")
            if self.learned is None:
                if self.detector_name == "xfeat":
                    print("[TRACKER] [WARN] Khong tim thay mo hinh XFeat ONNX -> dung Shi-Tomasi (GFTT).")
                self.detector_name = "gftt"
            else:
                self.detector_name = "xfeat"

    # ------------------------------------------------------------------
    def track(self, frame_bgr: np.ndarray) -> Tuple[Dict[int, Tuple[float, float]], Dict[int, List[Tuple[float, float]]]]:
        """
        Theo dõi đặc trưng sang khung hiện tại.
        Trả về (current_points, lost_tracks) - lost_tracks: {fid: lịch sử pixel} của điểm vừa mất.
        """
        if frame_bgr.ndim == 3:
            raw_gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        else:
            raw_gray = frame_bgr
        gray = self.clahe.apply(raw_gray)
        h, w = gray.shape
        lost_tracks: Dict[int, List[Tuple[float, float]]] = {}

        if self.prev_gray is None or len(self.current_points) == 0:
            self._detect_features_in_grid(gray)
            self.prev_gray = gray
            self.frame_counter += 1
            return dict(self.current_points), lost_tracks

        prev_ids = list(self.current_points.keys())
        prev_pts = np.array([self.current_points[fid] for fid in prev_ids], dtype=np.float32).reshape(-1, 1, 2)

        # 1. Forward KLT
        next_pts, status, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, prev_pts, None, **self.lk_params)
        good = status.reshape(-1) == 1

        # 2. Backward KLT (Forward-Backward consistency)
        if self.fb_check and np.any(good):
            idx = np.where(good)[0]
            back_pts, back_status, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev_gray, next_pts[idx], None, **self.lk_params)
            fb_err = np.linalg.norm(prev_pts[idx, 0] - back_pts[:, 0], axis=1)
            fb_ok = (back_status.reshape(-1) == 1) & (fb_err < 1.0)
            self.stats["fb_rejected"] += int(np.sum(~fb_ok))
            good[idx[~fb_ok]] = False

        # 3. Trong khung hình (biên 12 px)
        p = next_pts.reshape(-1, 2)
        inside = (p[:, 0] >= 12) & (p[:, 0] < w - 12) & (p[:, 1] >= 12) & (p[:, 1] < h - 12)
        good &= inside

        # 4. Fundamental-matrix RANSAC (VINS-Mono rejectWithF)
        idx = np.where(good)[0]
        if len(idx) >= 8:
            try:
                _, fmask = cv2.findFundamentalMat(prev_pts[idx, 0].astype(np.float64), p[idx].astype(np.float64),
                                                  cv2.FM_RANSAC, self.f_threshold, 0.99)
                if fmask is not None:
                    f_ok = fmask.reshape(-1) == 1
                    self.stats["f_rejected"] += int(np.sum(~f_ok))
                    good[idx[~f_ok]] = False
            except cv2.error:
                pass

        new_current = {}
        for k, fid in enumerate(prev_ids):
            if good[k]:
                pos = (float(p[k, 0]), float(p[k, 1]))
                new_current[fid] = pos
                hist = self.tracks.setdefault(fid, [])
                hist.append(pos)
                if len(hist) > self.max_track_len:
                    del hist[0]
                self.track_age[fid] = self.track_age.get(fid, 1) + 1
            else:
                lost_tracks[fid] = self.tracks.pop(fid, [])
                self.track_age.pop(fid, None)

        self.current_points = new_current
        self.frame_counter += 1

        # 5. Ưu tiên track sống lâu + bổ sung điểm mới
        self._apply_track_priority_mask(gray.shape, lost_tracks)
        min_feature_thresh = int(self.max_features * self.redetect_ratio)
        if len(self.current_points) < min_feature_thresh or (self.frame_counter % self.detect_every == 0 and len(self.current_points) < self.max_features):
            self._detect_features_in_grid(gray)

        self.prev_gray = gray
        return dict(self.current_points), lost_tracks

    def _apply_track_priority_mask(self, shape, lost_tracks):
        """VINS-Mono setMask: duyệt theo tuổi track giảm dần, loại điểm nằm trong vùng MIN_DIST của điểm lâu hơn."""
        if len(self.current_points) < 2:
            return
        h, w = shape
        occupied = np.zeros((h, w), dtype=np.uint8)
        order = sorted(self.current_points.keys(), key=lambda f: -self.track_age.get(f, 1))
        r = max(1, self.min_distance // 2)
        kept = {}
        for fid in order:
            x, y = self.current_points[fid]
            ix, iy = int(round(x)), int(round(y))
            if occupied[min(h - 1, max(0, iy)), min(w - 1, max(0, ix))]:
                lost_tracks[fid] = self.tracks.pop(fid, [])
                self.track_age.pop(fid, None)
                continue
            kept[fid] = (x, y)
            cv2.circle(occupied, (ix, iy), r, 1, -1)
        self.current_points = kept

    def _detect_corners(self, cell_gray, cell_mask, n):
        if self.learned is not None:
            return self.learned.detect(cell_gray, cell_mask, n, min_distance=self.min_distance // 2)
        return cv2.goodFeaturesToTrack(cell_gray, maxCorners=int(n), qualityLevel=0.01,
                                       minDistance=self.min_distance // 2, mask=cell_mask,
                                       blockSize=3, useHarrisDetector=False, k=0.04)

    def _detect_features_in_grid(self, gray: np.ndarray):
        """Phát hiện điểm mới phân bố đều trên lưới (Grid Spatial Bucketing)."""
        needed = self.max_features - len(self.current_points)
        if needed <= 0:
            return

        h, w = gray.shape
        cell_h = h // self.grid_rows
        cell_w = w // self.grid_cols
        target_per_cell = max(2, int(np.ceil(self.max_features / float(self.grid_rows * self.grid_cols))))

        grid_counts = np.zeros((self.grid_rows, self.grid_cols), dtype=int)
        mask = np.full((h, w), 255, dtype=np.uint8)
        mask[:12, :] = 0
        mask[-12:, :] = 0
        mask[:, :12] = 0
        mask[:, -12:] = 0
        for (x, y) in self.current_points.values():
            ix, iy = int(round(x)), int(round(y))
            r = min(self.grid_rows - 1, max(0, iy // cell_h))
            c = min(self.grid_cols - 1, max(0, ix // cell_w))
            grid_counts[r, c] += 1
            cv2.circle(mask, (ix, iy), self.min_distance, 0, -1)

        # Với XFeat: chạy mạng MỘT lần trên toàn ảnh rồi chia lưới (rẻ hơn chạy từng ô)
        full_score = None
        if self.learned is not None:
            try:
                full_score = self.learned.score_map(gray)
            except Exception as e:
                print(f"[TRACKER] XFeat loi ({e}) -> chuyen sang Shi-Tomasi.")
                self.learned = None
                self.detector_name = "gftt"

        for r in range(self.grid_rows):
            for c in range(self.grid_cols):
                if len(self.current_points) >= self.max_features:
                    return
                cell_needed = min(target_per_cell - grid_counts[r, c], self.max_features - len(self.current_points))
                if cell_needed <= 0:
                    continue
                y1, y2 = r * cell_h, (r + 1) * cell_h
                x1, x2 = c * cell_w, (c + 1) * cell_w
                cell_gray = gray[y1:y2, x1:x2]
                cell_mask = mask[y1:y2, x1:x2]

                if full_score is not None:
                    corners = self._pick_from_score(full_score[y1:y2, x1:x2], cell_mask, cell_needed)
                else:
                    corners = self._detect_corners(cell_gray, cell_mask, cell_needed)
                if corners is None or len(corners) == 0:
                    continue
                try:
                    corners = cv2.cornerSubPix(cell_gray, corners.astype(np.float32), (5, 5), (-1, -1), self.subpix_criteria)
                except cv2.error:
                    pass

                for pt in corners:
                    gx = float(pt[0][0] + x1)
                    gy = float(pt[0][1] + y1)
                    ix, iy = int(round(gx)), int(round(gy))
                    if not (0 <= ix < w and 0 <= iy < h) or mask[iy, ix] == 0:
                        continue
                    fid = self.next_feature_id
                    self.next_feature_id += 1
                    self.current_points[fid] = (gx, gy)
                    self.tracks[fid] = [(gx, gy)]
                    self.track_age[fid] = 1
                    self.stats["detected"] += 1
                    cv2.circle(mask, (ix, iy), self.min_distance, 0, -1)

    def _pick_from_score(self, score: np.ndarray, mask: np.ndarray, n: int) -> Optional[np.ndarray]:
        thr = self.learned.threshold
        s = np.where(mask > 0, score, 0.0).astype(np.float32)
        local_max = cv2.dilate(s, np.ones((5, 5), np.uint8))
        ys, xs = np.where((s >= local_max) & (s > thr))
        if len(xs) == 0:
            return None
        order = np.argsort(-s[ys, xs])
        taken = np.zeros(s.shape, dtype=np.uint8)
        pts = []
        for i in order:
            x, y = xs[i], ys[i]
            if taken[y, x]:
                continue
            pts.append((float(x), float(y)))
            cv2.circle(taken, (int(x), int(y)), max(1, self.min_distance // 2), 1, -1)
            if len(pts) >= n:
                break
        return np.array(pts, dtype=np.float32).reshape(-1, 1, 2) if pts else None

    def draw_tracks(self, frame_bgr: np.ndarray) -> np.ndarray:
        """Vẽ trực quan các vệt chuyển động quang học lên khung hình."""
        vis = frame_bgr.copy()
        for fid, pts in self.tracks.items():
            if len(pts) < 1:
                continue
            cur = (int(pts[-1][0]), int(pts[-1][1]))
            if len(pts) >= 2:
                for j in range(max(0, len(pts) - 6), len(pts) - 1):
                    p1 = (int(pts[j][0]), int(pts[j][1]))
                    p2 = (int(pts[j + 1][0]), int(pts[j + 1][1]))
                    cv2.line(vis, p1, p2, (0, 255, 255), 1, cv2.LINE_AA)
            color = (0, 255, 0) if len(pts) >= 4 else (255, 200, 0)
            cv2.circle(vis, cur, 3, color, -1, cv2.LINE_AA)
        return vis
