"""相机参数加载/保存工具"""

import os
import numpy as np
from typing import Tuple


def load_camera_params(root: str = '.') -> Tuple[np.ndarray | None, np.ndarray | None]:
    path_matrix = os.path.join(root, 'camera_matrix.npy')
    path_dist = os.path.join(root, 'dist_coeffs.npy')
    if os.path.exists(path_matrix) and os.path.exists(path_dist):
        return np.load(path_matrix), np.load(path_dist)
    return None, None


def save_camera_params(camera_matrix: np.ndarray, dist_coeffs: np.ndarray, root: str = '.') -> None:
    np.save(os.path.join(root, 'camera_matrix.npy'), camera_matrix)
    np.save(os.path.join(root, 'dist_coeffs.npy'), dist_coeffs)
