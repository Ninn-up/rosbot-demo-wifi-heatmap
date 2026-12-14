"""Native Linux Wi-Fi RSSI reader for AgileX LIMO PRO (Jetson Orin Nano, Ubuntu 20.04)."""

import re
import subprocess
import time
from typing import Callable, Optional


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


def measure_mean_rssi(
    num_measurements: int = 10,
    interval_sec: float = 0.5,
    interface: Optional[str] = None,
    sleep_fn: Callable[[float], None] = time.sleep,
    should_stop_fn: Optional[Callable[[], bool]] = None,
) -> Optional[int]:
    """Average `num_measurements` RSSI samples separated by `interval_sec`."""
    samples = []
    count = int(num_measurements)
    for i in range(count):
        if should_stop_fn is not None and should_stop_fn():
            break
        val = read_rssi(interface=interface)
        if val is not None:
            samples.append(val)
        if i < count - 1:
            sleep_fn(interval_sec)

    if not samples:
        return None

    return int(round(sum(samples) / float(len(samples))))
