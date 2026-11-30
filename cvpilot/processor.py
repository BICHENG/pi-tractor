import math
import time

import cv2
import numpy as np


NORMALIZED_FRAME_SIZE = (320, 240)
BEV_CANVAS_SIZE = (512, 512)
BEV_SRC_POINTS = ((0.0, 0.0), (0.0, 239.0), (319.0, 239.0), (319.0, 0.0))

FAR_MASK_RATIO = 0.5
NEAR_MASK_RATIO = 0.90
BORDER_THICKNESS_PX = 15
NATURAL_BEV_TOP_PINCH = 0.0

COLOR_DILATE_KERNEL_SIZE = (5, 1)
LUMA_LOW_PERCENTILE = 5.0
LUMA_HIGH_PERCENTILE = 95.0
SAT_DILATE_KERNEL_SIZE = (11, 1)
SOBEL_SPACING = 5
SOBEL_MAG_SCALE = 4.0
EDGE_HIGH_PERCENTILE = 80.0

SOBEL_BACKENDS = ("sep", "sparse", "filter2d")


def record_timing(timings: dict[str, float] | None, key: str, started: float) -> float:
    if timings is None:
        return started
    now = time.perf_counter()
    timings[key] = timings.get(key, 0.0) + now - started
    return now


class BevRoadProcessor:
    def __init__(self, config: dict | None = None, far_mask_ratio: float = FAR_MASK_RATIO, sobel_backend: str = "sep") -> None:
        cfg = config or {}
        self.far_mask_ratio = float(np.clip(cfg.get("far_mask_ratio", far_mask_ratio), 0.0, 1.0))
        self.near_mask_ratio = float(np.clip(cfg.get("near_mask_ratio", NEAR_MASK_RATIO), 0.0, 1.0))
        self.border_thickness_px = max(0, int(cfg.get("border_thickness_px", BORDER_THICKNESS_PX)))
        self.natural_bev_top_pinch = float(np.clip(cfg.get("natural_bev_top_pinch", NATURAL_BEV_TOP_PINCH), 0.0, 0.45))
        self.color_dilate_kernel_size = self._kernel_size(cfg.get("color_dilate_kernel_size", COLOR_DILATE_KERNEL_SIZE))
        self.luma_low_percentile = float(np.clip(cfg.get("luma_low_percentile", LUMA_LOW_PERCENTILE), 0.0, 100.0))
        self.luma_high_percentile = float(np.clip(cfg.get("luma_high_percentile", LUMA_HIGH_PERCENTILE), 0.0, 100.0))
        self.sat_dilate_kernel_size = self._kernel_size(cfg.get("sat_dilate_kernel_size", SAT_DILATE_KERNEL_SIZE))
        self.sobel_spacing = max(1, int(cfg.get("sobel_spacing", SOBEL_SPACING)))
        self.sobel_mag_scale = max(0.001, float(cfg.get("sobel_mag_scale", SOBEL_MAG_SCALE)))
        self.edge_high_percentile = float(np.clip(cfg.get("edge_high_percentile", EDGE_HIGH_PERCENTILE), 0.0, 100.0))
        self.sobel_backend = str(cfg.get("sobel_backend", sobel_backend))
        if self.sobel_backend not in SOBEL_BACKENDS:
            raise ValueError(f"unknown sobel backend: {self.sobel_backend}")
        self.normalized_frame_size = self._kernel_size(cfg.get("normalized_frame_size", NORMALIZED_FRAME_SIZE))
        self.bev_canvas_size = self._kernel_size(cfg.get("bev_canvas_size", BEV_CANVAS_SIZE))
        src_points = np.float32(cfg.get("bev_src_points", BEV_SRC_POINTS))
        dst_points = np.float32(cfg.get("bev_dst_points", self._full_rect(self.bev_canvas_size)))
        self.bev_matrix = cv2.getPerspectiveTransform(src_points, dst_points)
        self.bev_remap = self._bev_remap(self.bev_matrix)
        self.dilate_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, self.color_dilate_kernel_size)
        self.sat_kernel = np.ones(self.sat_dilate_kernel_size, dtype=np.uint8)
        self.sobel_x_kernel, self.sobel_y_kernel, self.sobel_anchor = self._sobel_kernels(self.sobel_spacing)
        self.sobel_deriv_row, self.sobel_smooth_row = self._sobel_sep_kernels(self.sobel_spacing)

    @staticmethod
    def _kernel_size(value) -> tuple[int, int]:
        width, height = value
        return max(1, int(width)), max(1, int(height))

    @staticmethod
    def _full_rect(size: tuple[int, int]) -> tuple[tuple[float, float], ...]:
        width, height = size
        return ((0.0, 0.0), (0.0, height - 1.0), (width - 1.0, height - 1.0), (width - 1.0, 0.0))

    @staticmethod
    def _u8_percentiles(values: np.ndarray, percentiles: tuple[float, ...]) -> list[float]:
        if percentiles == (0.0, 100.0):
            low, high, _, _ = cv2.minMaxLoc(values)
            return [low, high]
        hist = np.bincount(values.reshape(-1), minlength=256)
        cdf = np.cumsum(hist)
        count = int(values.size)
        out = []
        for percentile in percentiles:
            pos = (count - 1) * percentile / 100.0
            lo = int(math.floor(pos))
            hi = int(math.ceil(pos))
            lo_value = int(np.searchsorted(cdf, lo, side="right"))
            hi_value = int(np.searchsorted(cdf, hi, side="right"))
            out.append(float(lo_value if lo == hi else lo_value + (hi_value - lo_value) * (pos - lo)))
        return out

    @staticmethod
    def _luma_lut(low: float, high: float) -> np.ndarray:
        if high - low < 1:
            high = low + 1.0
        values = np.arange(256, dtype=np.float32)
        np.clip(values, low, high, out=values)
        values -= low
        values *= 255.0 / (high - low)
        return values.astype(np.uint8)

    @staticmethod
    def _f32_percentile(values: np.ndarray, percentile: float) -> float:
        flat = values.flatten()
        index = percentile / 100.0 * (flat.size - 1)
        below = math.floor(index)
        above = min(flat.size - 1, below + 1)
        flat.partition((below, above))
        lower, upper = flat[below], flat[above]
        difference = float(upper - lower)
        weight = index - below
        if weight < 0.5:
            return float(lower) + difference * weight
        return float(upper) - difference * (1.0 - weight)

    def _bev_remap(self, matrix: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        inv = np.linalg.inv(matrix)
        width, height = self.bev_canvas_size
        xs, ys = np.meshgrid(np.arange(width, dtype=np.float32), np.arange(height, dtype=np.float32))
        scale = inv[2, 0] * xs + inv[2, 1] * ys + inv[2, 2]
        map_x = ((inv[0, 0] * xs + inv[0, 1] * ys + inv[0, 2]) / scale).astype(np.float32)
        map_y = ((inv[1, 0] * xs + inv[1, 1] * ys + inv[1, 2]) / scale).astype(np.float32)
        p = self.natural_bev_top_pinch
        if p:
            src = np.float32(((width * p, 0), (0, height - 1), (width - 1, height - 1), (width * (1 - p), 0)))
            dst = np.float32(((0, 0), (0, height - 1), (width - 1, height - 1), (width - 1, 0)))
            natural_h = cv2.getPerspectiveTransform(src, dst)
            natural_y = cv2.warpPerspective(ys, natural_h, (width, height), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_REPLICATE)
            map_x = cv2.remap(map_x, xs, natural_y, cv2.INTER_AREA, borderMode=cv2.BORDER_REPLICATE)
            map_y = cv2.remap(map_y, xs, natural_y, cv2.INTER_AREA, borderMode=cv2.BORDER_REPLICATE)
        return cv2.convertMaps(map_x, map_y, cv2.CV_16SC2)

    @staticmethod
    def _sobel_kernels(s: int) -> tuple[np.ndarray, np.ndarray, tuple[int, int]]:
        kernel_size = 3 + (3 - 1) * (s - 1)
        sobel_x = np.zeros((kernel_size, kernel_size), dtype=np.float32)
        sobel_y = np.zeros((kernel_size, kernel_size), dtype=np.float32)
        base_x = np.array([[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]], dtype=np.float32)
        base_y = np.array([[-1, -2, -1], [0, 0, 0], [1, 2, 1]], dtype=np.float32)
        for i in range(3):
            for j in range(3):
                sobel_x[i * s, j * s] = base_x[i, j]
                sobel_y[i * s, j * s] = base_y[i, j]
        anchor = (kernel_size // 2, kernel_size // 2)
        return sobel_x, sobel_y, anchor

    @staticmethod
    def _sobel_sep_kernels(s: int) -> tuple[np.ndarray, np.ndarray]:
        kernel_size = 3 + (3 - 1) * (s - 1)
        deriv = np.zeros((1, kernel_size), dtype=np.float32)
        smooth = np.zeros((1, kernel_size), dtype=np.float32)
        deriv[0, 0] = -1.0
        deriv[0, 2 * s] = 1.0
        smooth[0, 0] = 1.0
        smooth[0, s] = 2.0
        smooth[0, 2 * s] = 1.0
        return deriv, smooth

    def _sparse_sobel(self, bright: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        s = self.sobel_spacing
        padded = cv2.copyMakeBorder(bright, s, s, s, s, cv2.BORDER_CONSTANT, value=0)
        h, w = bright.shape
        p00 = padded[0:h, 0:w]
        p01 = padded[0:h, s : s + w]
        p02 = padded[0:h, 2 * s : 2 * s + w]
        p10 = padded[s : s + h, 0:w]
        p12 = padded[s : s + h, 2 * s : 2 * s + w]
        p20 = padded[2 * s : 2 * s + h, 0:w]
        p21 = padded[2 * s : 2 * s + h, s : s + w]
        p22 = padded[2 * s : 2 * s + h, 2 * s : 2 * s + w]
        sobel_x = (p02 - p00) + 2.0 * (p12 - p10) + (p22 - p20)
        sobel_y = (p20 - p00) + 2.0 * (p21 - p01) + (p22 - p02)
        return sobel_x.astype(np.float32, copy=False), sobel_y.astype(np.float32, copy=False)

    def _sobel(self, bright: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        if self.sobel_backend == "sep":
            sobel_x = cv2.sepFilter2D(
                bright,
                -1,
                self.sobel_deriv_row,
                self.sobel_smooth_row.T,
                borderType=cv2.BORDER_CONSTANT,
            )
            sobel_y = cv2.sepFilter2D(
                bright,
                -1,
                self.sobel_smooth_row,
                self.sobel_deriv_row.T,
                borderType=cv2.BORDER_CONSTANT,
            )
            return sobel_x, sobel_y
        if self.sobel_backend == "filter2d":
            sobel_x = cv2.filter2D(
                bright,
                -1,
                self.sobel_x_kernel,
                anchor=self.sobel_anchor,
                borderType=cv2.BORDER_CONSTANT,
            )
            sobel_y = cv2.filter2D(
                bright,
                -1,
                self.sobel_y_kernel,
                anchor=self.sobel_anchor,
                borderType=cv2.BORDER_CONSTANT,
            )
            return sobel_x, sobel_y
        return self._sparse_sobel(bright)

    def process(self, frame_orig: np.ndarray, timings: dict[str, float] | None = None) -> dict[str, np.ndarray]:
        mark = time.perf_counter() if timings is not None else 0.0
        frame = cv2.resize(frame_orig, self.normalized_frame_size, interpolation=cv2.INTER_AREA)
        if timings is not None:
            mark = record_timing(timings, "resize", mark)
        frame = cv2.dilate(frame, self.dilate_kernel, iterations=1)
        if timings is not None:
            mark = record_timing(timings, "color_dilate", mark)

        hls = cv2.cvtColor(frame, cv2.COLOR_BGR2HLS)
        lightness = hls[:, :, 1]
        if timings is not None:
            mark = record_timing(timings, "bgr_to_hls", mark)
        low, high = self._u8_percentiles(lightness, (self.luma_low_percentile, self.luma_high_percentile))
        if timings is not None:
            mark = record_timing(timings, "luma_percentile", mark)
        hls[:, :, 1] = cv2.LUT(lightness, self._luma_lut(low, high))
        frame = cv2.cvtColor(hls, cv2.COLOR_HLS2BGR)
        if timings is not None:
            mark = record_timing(timings, "luma_normalize", mark)

        bev_frame = cv2.remap(frame, self.bev_remap[0], self.bev_remap[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        if timings is not None:
            mark = record_timing(timings, "bev_remap", mark)
        bright = cv2.extractChannel(bev_frame, 0).astype(np.float32)
        sobel_x, sobel_y = self._sobel(bright)
        sobel_norm = cv2.magnitude(sobel_x, sobel_y) / self.sobel_mag_scale
        if timings is not None:
            mark = record_timing(timings, "sobel", mark)
        edge_high = self._f32_percentile(sobel_norm, self.edge_high_percentile)
        if timings is not None:
            mark = record_timing(timings, "edge_percentile", mark)

        hsv = cv2.cvtColor(bev_frame, cv2.COLOR_BGR2HSV)
        saturation_u8 = cv2.extractChannel(hsv, 1)
        saturation_u8 = cv2.dilate(saturation_u8, self.sat_kernel, iterations=1)
        saturation = saturation_u8.astype(np.float32)
        if timings is not None:
            mark = record_timing(timings, "saturation", mark)
        score = sobel_norm - saturation
        road_mask = cv2.compare(score, edge_high, cv2.CMP_LE)
        road_mask = cv2.rectangle(road_mask, (0, 0), self.bev_canvas_size, 0, self.border_thickness_px)
        road_mask = cv2.rectangle(
            road_mask,
            (0, int(self.bev_canvas_size[1] * self.near_mask_ratio)),
            (self.bev_canvas_size[0], self.bev_canvas_size[1]),
            0,
            -1,
        )
        cutoff = int(self.bev_canvas_size[1] * self.far_mask_ratio)
        if cutoff > 0:
            road_mask[:cutoff, :] = 0
        if timings is not None:
            mark = record_timing(timings, "mask", mark)

        center_x = self.bev_canvas_size[0] // 2
        features = {
            "bev_bgr": bev_frame,
            "bev_hsv": hsv,
            "sobel_x": sobel_x.astype(np.float32, copy=False),
            "sobel_y": sobel_y.astype(np.float32, copy=False),
            "sobel_norm": sobel_norm.astype(np.float32, copy=False),
            "saturation": saturation.astype(np.float32, copy=False),
            "road_mask": road_mask,
            "center_column": bright[:, center_x].astype(np.float32, copy=False),
        }
        if timings is not None:
            record_timing(timings, "pack", mark)
        return features
