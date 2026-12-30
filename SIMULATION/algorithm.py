"""Portable entry point for TrackDrive.compute_command. No simulator imports."""
import numpy as np


def scan_points(scan, front_deg=180):
    r = np.asarray(scan.ranges, dtype=float)
    theta = scan.angle_min + np.arange(r.size)*scan.angle_increment - np.deg2rad(front_deg)
    valid = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    return r[valid]*np.cos(theta[valid]), r[valid]*np.sin(theta[valid])


def compute_command(image, scan):
    """BGR uint8 HWC, raw LaserScan -> steer, speed, status."""
    return 90, 90, 'todo'
