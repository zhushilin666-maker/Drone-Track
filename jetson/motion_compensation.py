"""Pure-rotation IMU Homography (GMC) and GPU/CPU aligned frame differencing."""

import numpy as np


def parse_imu_axes(spec):
    """Parse axis mapping string like '+x,+y,+z' or '-y,-x,+z' into a 3x3 rotation matrix.

    Row 0/1/2 of the returned matrix define camera optical X (right), Y (down), Z (forward)
    in terms of IMU axes (x, y, z).
    """
    parts = [p.strip().lower() for p in spec.split(",")]
    if len(parts) != 3:
        raise ValueError("imu-axes 必须为三个逗号分隔项，例如 '+x,+y,+z' 或 '-y,-x,+z'")
    axis_map = {"x": 0, "y": 1, "z": 2}
    matrix = np.zeros((3, 3), dtype=np.float64)
    used = set()
    for row, token in enumerate(parts):
        sign = 1.0
        if token.startswith("+"):
            token = token[1:]
        elif token.startswith("-"):
            sign = -1.0
            token = token[1:]
        if token not in axis_map or token in used:
            raise ValueError(f"无效或重复的 imu-axes 轴定义: {spec}")
        used.add(token)
        matrix[row, axis_map[token]] = sign
    return matrix


class MotionCompensator:
    """Computes pure-rotation homography H = K * R_dt^T * K^-1 and optional aligned frame diff."""

    def __init__(self, width, height, fx=None, fy=None, cx=None, cy=None,
                 imu_axes="+x,+y,+z", use_gpu=True):
        self.width = int(width)
        self.height = int(height)
        fx = float(fx) if fx is not None else float(self.width)
        fy = float(fy) if fy is not None else float(fx)
        cx = float(cx) if cx is not None else self.width * 0.5
        cy = float(cy) if cy is not None else self.height * 0.5
        self.K = np.array([[fx, 0.0, cx],
                           [0.0, fy, cy],
                           [0.0, 0.0, 1.0]], dtype=np.float64)
        self.K_inv = np.linalg.inv(self.K)
        self.R_cam_imu = parse_imu_axes(imu_axes)

        self._prev_gray = None
        self._prev_gray_gpu = None
        self._torch = None
        self._F = None
        self._device = None
        self._base_grid = None

        if use_gpu:
            try:
                import torch
                import torch.nn.functional as F
                if torch.cuda.is_available():
                    self._torch = torch
                    self._F = F
                    self._device = torch.device("cuda:0")
                    ys, xs = torch.meshgrid(
                        torch.arange(self.height, device=self._device, dtype=torch.float32),
                        torch.arange(self.width, device=self._device, dtype=torch.float32),
                        indexing="ij",
                    )
                    self._base_grid = torch.stack((xs, ys, torch.ones_like(xs)), dim=-1)  # (H, W, 3)
            except ImportError:
                pass

    def compute_homography(self, d_theta_imu, cv2):
        """Return 3x3 H mapping static pixel from frame t-1 to frame t."""
        if d_theta_imu is None:
            return None
        d_theta_cam = self.R_cam_imu @ np.asarray(d_theta_imu, dtype=np.float64)
        # Camera rotates by +d_theta_cam => static scene points rotate by -d_theta_cam in camera frame.
        R_scene, _ = cv2.Rodrigues(-d_theta_cam)
        H = self.K @ R_scene @ self.K_inv
        return (H / H[2, 2]).astype(np.float32)

    def aligned_frame_diff(self, frame_bgr, H, cv2):
        """Warp previous gray frame using H and return uint8 |gray_curr - warped_prev|."""
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        if self._torch is not None and gray.shape == (self.height, self.width):
            torch = self._torch
            curr_gpu = torch.from_numpy(gray).to(self._device, dtype=torch.float32).unsqueeze(0).unsqueeze(0)
            if self._prev_gray_gpu is None:
                self._prev_gray_gpu = curr_gpu
                return None
            if H is None:
                warped = self._prev_gray_gpu
            else:
                H_inv = np.linalg.inv(H.astype(np.float64)).astype(np.float32)
                H_inv_t = torch.from_numpy(H_inv).to(self._device)
                # Map current pixel coords back to previous frame coords.
                coords = self._base_grid @ H_inv_t.T  # (H, W, 3)
                w = coords[..., 2:3].clamp(min=1e-6)
                xy = coords[..., :2] / w
                norm_x = (xy[..., 0] / max(self.width - 1, 1)) * 2.0 - 1.0
                norm_y = (xy[..., 1] / max(self.height - 1, 1)) * 2.0 - 1.0
                grid = torch.stack((norm_x, norm_y), dim=-1).unsqueeze(0)
                warped = self._F.grid_sample(self._prev_gray_gpu, grid, mode="bilinear",
                                             padding_mode="border", align_corners=True)
            diff_gpu = (curr_gpu - warped).abs().clamp(0, 255).to(torch.uint8)
            self._prev_gray_gpu = curr_gpu
            return diff_gpu[0, 0].cpu().numpy()

        # CPU fallback
        if self._prev_gray is None:
            self._prev_gray = gray
            return None
        if H is None:
            warped = self._prev_gray
        else:
            warped = cv2.warpPerspective(self._prev_gray, H, (gray.shape[1], gray.shape[0]),
                                         flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        diff = cv2.absdiff(gray, warped)
        self._prev_gray = gray
        return diff

    @staticmethod
    def box_motion_energy(diff_gray, box_norm):
        """Compute 90th-percentile motion magnitude inside a normalized [x1, y1, x2, y2] box."""
        if diff_gray is None:
            return 255.0
        h, w = diff_gray.shape[:2]
        x1 = max(0, min(w - 1, int(box_norm[0] * w)))
        y1 = max(0, min(h - 1, int(box_norm[1] * h)))
        x2 = max(x1 + 1, min(w, int(box_norm[2] * w)))
        y2 = max(y1 + 1, min(h, int(box_norm[3] * h)))
        patch = diff_gray[y1:y2, x1:x2]
        if patch.size == 0:
            return 0.0
        return float(np.percentile(patch, 90))
