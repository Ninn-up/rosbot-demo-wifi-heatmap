"""Continuous Wi-Fi RSSI heatmap interpolation and map overlay utilities."""

from collections import namedtuple
from copy import copy

import cv2
import matplotlib
import matplotlib.cm as cm
from matplotlib.colors import LinearSegmentedColormap
import numpy as np
from scipy.interpolate import Rbf

try:
    from scipy.interpolate import RBFInterpolator
except ImportError:
    RBFInterpolator = None

RssiWaypoint = namedtuple('RssiWaypoint', 'x y rssi')

# Custom red (weak) -> yellow -> green (strong) colormap
cmapGR = LinearSegmentedColormap(
    'GreenRed',
    {
        'red': ((0.0, 1.0, 1.0),
                (0.5, 1.0, 1.0),
                (1.0, 0.0, 0.0)),
        'green': ((0.0, 0.0, 0.0),
                  (0.5, 1.0, 1.0),
                  (1.0, 1.0, 1.0)),
        'blue': ((0.0, 0.0, 0.0),
                 (0.5, 0.0, 0.0),
                 (1.0, 0.0, 0.0)),
    },
)


def rssi2rgb(data, cmap, minval=-100, maxval=0):
    """Convert a 2D array of RSSI values into a uint8 RGB image (H, W, 3)."""
    if minval == maxval:
        minval = minval - 1.0
        maxval = maxval + 1.0
    norm = matplotlib.colors.Normalize(vmin=minval, vmax=maxval, clip=True)
    mapper = cm.ScalarMappable(norm=norm, cmap=cmap)
    rgba = mapper.to_rgba(data, bytes=True)
    return np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)


def _interpolate_grid(xdata, ydata, valdata, width: int, height: int):
    """Interpolate discrete (x=col, y=row, rssi) samples over a (height, width) grid."""
    col_grid, row_grid = np.meshgrid(np.arange(0, width, 1), np.arange(0, height, 1))

    # Deduplicate identical pixel coordinates by averaging their RSSI values
    grouped = {}
    for x, y, v in zip(xdata, ydata, valdata):
        key = (int(x), int(y))
        grouped.setdefault(key, []).append(float(v))

    ux = np.array([k[0] for k in grouped.keys()], dtype=np.float64)
    uy = np.array([k[1] for k in grouped.keys()], dtype=np.float64)
    uv = np.array([sum(vs) / float(len(vs)) for vs in grouped.values()], dtype=np.float64)

    if len(uv) == 0:
        raise ValueError('No RSSI data points available to generate heatmap.')

    if len(uv) == 1:
        return np.full((height, width), uv[0], dtype=np.float64)

    if RBFInterpolator is not None and len(uv) >= 3:
        try:
            pts = np.stack((ux, uy), axis=-1)
            interp = RBFInterpolator(pts, uv)
            grid_pts = np.stack((col_grid.ravel(), row_grid.ravel()), axis=-1)
            return interp(grid_pts).reshape(col_grid.shape)
        except Exception:
            pass

    # Compatible with Ubuntu 20.04 / SciPy 1.3.3 (ROS 2 Foxy on Jetson Orin Nano)
    for func_name in ('thin_plate', 'linear', 'multiquadric'):
        try:
            rbf = Rbf(ux, uy, uv, function=func_name)
            return rbf(col_grid, row_grid)
        except Exception:
            continue

    # Fallback: nearest neighbor
    dist_sq = (col_grid[:, :, None] - ux[None, None, :]) ** 2 + (
        row_grid[:, :, None] - uy[None, None, :]
    ) ** 2
    nearest_idx = np.argmin(dist_sq, axis=2)
    return uv[nearest_idx]


def generate_heatmap(
    data,
    height: int,
    width: int,
    resize_coeff: int = 1,
    filtered: bool = False,
    relative: bool = False,
):
    """
    Generate a continuous RGB heatmap of shape (height * resize_coeff, width * resize_coeff, 3)
    from discrete RssiWaypoint(x=col, y=row, rssi) measurements.
    """
    if not data:
        raise ValueError('Cannot generate heatmap from empty RSSI data.')

    minrssi = float('inf')
    maxrssi = float('-inf')
    xdata, ydata, valdata = [], [], []
    for datapoint in data:
        if datapoint.rssi > maxrssi:
            maxrssi = datapoint.rssi
        if datapoint.rssi < minrssi:
            minrssi = datapoint.rssi
        xdata.append(datapoint.x)
        ydata.append(datapoint.y)
        valdata.append(datapoint.rssi)

    interp_data = _interpolate_grid(xdata, ydata, valdata, width=width, height=height)

    if relative:
        rgb_interp_data = rssi2rgb(interp_data, cmapGR, minrssi, maxrssi)
    else:
        rgb_interp_data = rssi2rgb(interp_data, cmapGR, -100, 0)

    if filtered:
        rgb_interp_data = cv2.medianBlur(rgb_interp_data, 7)

    if resize_coeff != 1:
        rgb_interp_data = cv2.resize(
            rgb_interp_data,
            (int(resize_coeff * width), int(resize_coeff * height)),
            interpolation=cv2.INTER_CUBIC,
        )

    return rgb_interp_data, (minrssi, maxrssi)


def add_heatmap(map_img, heatmap):
    """Overlay the RGB heatmap onto the free-space pixels of the occupancy grid map."""
    newmap = copy(map_img)
    if np.shape(map_img) != np.shape(heatmap):
        if (
            np.shape(map_img)[0] / float(np.shape(heatmap)[0])
            == np.shape(map_img)[1] / float(np.shape(heatmap)[1])
        ):
            resize_coeff = np.shape(heatmap)[0] / float(np.shape(map_img)[0])
            newmap = cv2.resize(
                newmap,
                (int(resize_coeff * len(newmap[0])), int(resize_coeff * len(newmap))),
                interpolation=cv2.INTER_AREA,
            )
        else:
            raise ValueError(
                f'Map sizes do not match: map is {np.shape(map_img)}, heatmap is {np.shape(heatmap)}'
            )

    free_mask = newmap[:, :, 0] >= 250
    newmap[free_mask] = heatmap[free_mask]
    return newmap


def add_waypoints(map_img, waypoints, radius: int = 2):
    """Draw measured RSSI waypoints (color-coded) onto a copy of the map."""
    newmap = copy(map_img)
    height, width = newmap.shape[:2]
    norm = matplotlib.colors.Normalize(vmin=-100, vmax=0, clip=True)
    mapper = cm.ScalarMappable(norm=norm, cmap=cmapGR)

    for wp in waypoints:
        col = max(0, min(width - 1, int(wp.x)))
        row = max(0, min(height - 1, int(wp.y)))
        color = tuple(int(c) for c in mapper.to_rgba(wp.rssi, bytes=True)[:3])
        if radius > 0:
            cv2.circle(newmap, (col, row), radius, color, -1)
        else:
            newmap[row, col] = color
    return newmap
