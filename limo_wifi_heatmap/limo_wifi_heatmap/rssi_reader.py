"""Native Linux Wi-Fi RSSI reader + optional Gazebo simulation propagation model."""

import math
import random
import re
import subprocess
import time
from typing import Callable, Optional, Tuple


def _read_from_proc_wireless(
    interface: Optional[str] = None,
    proc_path: str = '/proc/net/wireless',
) -> Optional[int]:
    """Read Wi-Fi RSSI (dBm) directly from /proc/net/wireless."""
    try:
        with open(proc_path, 'r', encoding='utf-8') as f:
            lines = f.readlines()
    except OSError:
        return None

    for line in lines[2:]:
        line = line.strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) < 4:
            continue

        iface = parts[0].rstrip(':')
        if interface and iface != interface:
            continue

        try:
            level = float(parts[3].rstrip('.'))
        except ValueError:
            continue

        rssi = int(round(level))
        if -120 <= rssi <= 0:
            return rssi

    return None


def _read_from_iw(interface: Optional[str] = None) -> Optional[int]:
    """Fallback RSSI reader using `iw dev <iface> link`."""
    try:
        if not interface:
            out = subprocess.check_output(
                ['iw', 'dev'], stderr=subprocess.STDOUT
            ).decode('utf-8', errors='ignore')
            match = re.search(r'Interface\s+(\S+)', out)
            if not match:
                return None
            interface = match.group(1)

        out = subprocess.check_output(
            ['iw', 'dev', interface, 'link'], stderr=subprocess.STDOUT
        ).decode('utf-8', errors='ignore')
        match = re.search(r'signal:\s*(-?\d+)\s*dBm', out)
        if match:
            rssi = int(match.group(1))
            if -120 <= rssi <= 0:
                return rssi
    except (OSError, subprocess.CalledProcessError):
        return None
    return None


def _read_from_iwconfig(interface: Optional[str] = None) -> Optional[int]:
    """Fallback RSSI reader using `iwconfig`."""
    cmd = ['iwconfig', interface] if interface else ['iwconfig']
    try:
        out = subprocess.check_output(
            cmd, stderr=subprocess.STDOUT
        ).decode('utf-8', errors='ignore')
        match = re.search(r'Signal level=(-?\d+)\s*dBm', out)
        if match:
            rssi = int(match.group(1))
            if -120 <= rssi <= 0:
                return rssi
    except (OSError, subprocess.CalledProcessError):
        return None
    return None


def read_rssi(
    interface: Optional[str] = None,
    proc_path: str = '/proc/net/wireless',
) -> Optional[int]:
    """Read a single Wi-Fi RSSI sample in dBm (typically -100 to 0)."""
    iface = interface.strip() if interface else None

    rssi = _read_from_proc_wireless(interface=iface, proc_path=proc_path)
    if rssi is not None:
        return rssi

    rssi = _read_from_iw(interface=iface)
    if rssi is not None:
        return rssi

    return _read_from_iwconfig(interface=iface)


def _count_wall_crossings(
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    map_img,
    origin: Tuple[float, float],
    resolution: float,
) -> int:
    """Count distinct occupied wall segments crossed between two world points."""
    if map_img is None:
        return 0

    height, width = map_img.shape[:2]
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    steps = max(2, int(dist / (resolution * 0.5)))

    crossings = 0
    in_wall = False
    for s in range(steps + 1):
        t = s / float(steps)
        wx = p1[0] + t * (p2[0] - p1[0])
        wy = p1[1] + t * (p2[1] - p1[1])
        col = int(round((wx - origin[0]) / resolution))
        row = (height - 1) - int(round((wy - origin[1]) / resolution))
        if 0 <= row < height and 0 <= col < width:
            is_occupied = int(map_img[row, col, 0]) < 50
            if is_occupied and not in_wall:
                crossings += 1
                in_wall = True
            elif not is_occupied:
                in_wall = False
    return crossings


def simulate_rssi_sample(
    robot_xy: Tuple[float, float],
    ap_xy: Tuple[float, float] = (2.0, 1.5),
    tx_power_1m: float = -34.0,
    path_loss_exp: float = 2.8,
    wall_loss_db: float = 7.0,
    noise_std_db: float = 1.5,
    map_img=None,
    origin: Tuple[float, float] = (0.0, 0.0),
    resolution: float = 0.05,
) -> int:
    """
    Simulate realistic indoor Wi-Fi RSSI (dBm) using a log-distance path loss model
    with wall attenuation and Gaussian fading noise.
    """
    dist = max(0.3, math.hypot(robot_xy[0] - ap_xy[0], robot_xy[1] - ap_xy[1]))
    walls = _count_wall_crossings(robot_xy, ap_xy, map_img, origin, resolution)
    rssi = (
        tx_power_1m
        - 10.0 * path_loss_exp * math.log10(dist)
        - walls * wall_loss_db
        + random.gauss(0.0, noise_std_db)
    )
    return int(round(max(-98.0, min(-20.0, rssi))))


def measure_mean_rssi(
    num_measurements: int = 10,
    interval_sec: float = 0.5,
    interface: Optional[str] = None,
    sleep_fn: Callable[[float], None] = time.sleep,
    should_stop_fn: Optional[Callable[[], bool]] = None,
    simulate: bool = False,
    robot_xy: Optional[Tuple[float, float]] = None,
    ap_xy: Tuple[float, float] = (2.0, 1.5),
    map_img=None,
    origin: Tuple[float, float] = (0.0, 0.0),
    resolution: float = 0.05,
) -> Optional[int]:
    """Average `num_measurements` RSSI samples separated by `interval_sec`."""
    samples = []
    count = int(num_measurements)
    for i in range(count):
        if should_stop_fn is not None and should_stop_fn():
            break
        if simulate and robot_xy is not None:
            val = simulate_rssi_sample(
                robot_xy=robot_xy,
                ap_xy=ap_xy,
                map_img=map_img,
                origin=origin,
                resolution=resolution,
            )
        else:
            val = read_rssi(interface=interface)
        if val is not None:
            samples.append(val)
        if i < count - 1:
            sleep_fn(interval_sec)

    if not samples:
        return None

    return int(round(sum(samples) / float(len(samples))))
