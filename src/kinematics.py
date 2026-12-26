"""
kinematics.py - Core physics engine for Suspension Studio.
Solves double-wishbone suspension kinematics using rigid-body constraints.
"""
import numpy as np
from scipy.optimize import least_squares
from dataclasses import dataclass
from typing import Dict, List


@dataclass
class Hardpoints:
    """Stores all suspension hardpoint coordinates in mm.
    Coordinate system: X = Sideways (+ outboard), Y = Forward, Z = Up."""
    
    # Chassis points (fixed to car)
    cu_f: np.ndarray  # Upper arm, chassis front
    cu_r: np.ndarray  # Upper arm, chassis rear
    cl_f: np.ndarray  # Lower arm, chassis front
    cl_r: np.ndarray  # Lower arm, chassis rear
    ti: np.ndarray    # Tie rod, chassis end

    # Upright points (move with wheel)
    uu: np.ndarray    # Upper ball joint
    ul: np.ndarray    # Lower ball joint
    to: np.ndarray    # Tie rod, upright end
    wc: np.ndarray    # Wheel centre

    @classmethod
    def from_dict(cls, data: Dict[str, List[float]]) -> 'Hardpoints':
        """Create Hardpoints from a dictionary of lists."""
        return cls(**{k: np.array(v, dtype=float) for k, v in data.items()})


@dataclass
class WheelState:
    """Kinematic state of the wheel at a specific travel position."""
    travel_mm: float
    camber_deg: float
    toe_deg: float
    caster_deg: float
    kpi_deg: float
    
    # Internal geometry for derived calculations & 3D viz
    uu_pos: np.ndarray
    ul_pos: np.ndarray
    to_pos: np.ndarray
    wc_pos: np.ndarray
    axle_vector: np.ndarray


class KinematicSolver:
    """Non-linear kinematics solver for double-wishbone suspension."""

    def __init__(self, hp: Hardpoints):
        self.hp = hp
        self._validate_hardpoints()
        self._calculate_link_lengths()
        self._setup_static_frame()

    def _validate_hardpoints(self):
        """Ensure no two hardpoints occupy the same space."""
        points = [self.hp.cu_f, self.hp.cu_r, self.hp.cl_f, self.hp.cl_r,
                  self.hp.ti, self.hp.uu, self.hp.ul, self.hp.to, self.hp.wc]
        for i, p1 in enumerate(points):
            for j, p2 in enumerate(points):
                if i != j and np.linalg.norm(p1 - p2) < 1e-6:
                    raise ValueError(f"Hardpoints {i} and {j} are too close.")

    def _calculate_link_lengths(self):
        """Calculate fixed lengths of all suspension links."""
        dist = lambda a, b: float(np.linalg.norm(a - b))
        self.lengths = {
            'upper_f': dist(self.hp.uu, self.hp.cu_f),
            'upper_r': dist(self.hp.uu, self.hp.cu_r),
            'lower_f': dist(self.hp.ul, self.hp.cl_f),
            'lower_r': dist(self.hp.ul, self.hp.cl_r),
            'tie_rod': dist(self.hp.to, self.hp.ti),
            'uu_ul': dist(self.hp.uu, self.hp.ul),
            'to_ul': dist(self.hp.to, self.hp.ul),
            'to_uu': dist(self.hp.to, self.hp.uu)
        }
        self.scale = max(self.lengths.values())

    def _setup_static_frame(self):
        """Calculate upright's local frame and wheel vector at ride height."""
        self.R0 = self._get_upright_frame(self.hp.uu, self.hp.ul, self.hp.to)
        self.wc_local = self.R0.T @ (self.hp.wc - self.hp.ul)
        
        c, t = np.radians(-1.5), np.radians(0.0)
        axle0 = np.array([np.cos(c) * np.cos(t), np.cos(c) * np.sin(t), -np.sin(c)])
        self.axle_local = self.R0.T @ axle0

    @staticmethod
    def _get_upright_frame(uu: np.ndarray, ul: np.ndarray, to: np.ndarray) -> np.ndarray:
        """Creates a 3x3 rotation matrix representing the upright's orientation."""
        e1 = (uu - ul) / np.linalg.norm(uu - ul)
        v = to - ul
        e2 = v - np.dot(v, e1) * e1
        e2 = e2 / np.linalg.norm(e2)
        return np.column_stack((e1, e2, np.cross(e1, e2)))

    def _residuals(self, q: np.ndarray, wheel_z: float) -> np.ndarray:
        """Mathematical constraints the solver must satisfy (all must equal zero)."""
        uu, ul, to = q[0:3], q[3:6], q[6:9]
        wc = ul + self._get_upright_frame(uu, ul, to) @ self.wc_local
        
        sq = lambda a, b, length: (np.sum((a - b) ** 2) - length**2) / self.scale**2
        
        return np.array([
            sq(uu, self.hp.cu_f, self.lengths['upper_f']),
            sq(uu, self.hp.cu_r, self.lengths['upper_r']),
            sq(ul, self.hp.cl_f, self.lengths['lower_f']),
            sq(ul, self.hp.cl_r, self.lengths['lower_r']),
            sq(to, self.hp.ti, self.lengths['tie_rod']),
            sq(uu, ul, self.lengths['uu_ul']),
            sq(to, ul, self.lengths['to_ul']),
            sq(to, uu, self.lengths['to_uu']),
            (wc[2] - wheel_z) / self.scale
        ])

    def solve_travel(self, static_camber: float, static_toe: float,
                     travel_mm: float, n_points: int = 41) -> List[WheelState]:
        """Solve suspension kinematics from full droop to full bump."""
        
        c, t = np.radians(static_camber), np.radians(static_toe)
        axle0 = np.array([np.cos(c) * np.cos(t), np.cos(c) * np.sin(t), -np.sin(c)])
        self.axle_local = self.R0.T @ axle0

        offsets = np.linspace(-travel_mm, travel_mm, n_points)
        mid = n_points // 2
        q_static = np.concatenate([self.hp.uu, self.hp.ul, self.hp.to])
        
        poses = {mid: q_static}
        limit = {+1: None, -1: None}

        for step in (+1, -1):
            q = q_static
            i = mid + step
            while 0 <= i < n_points:
                sol = least_squares(self._residuals, q, args=(self.hp.wc[2] + offsets[i],),
                                    xtol=1e-12, ftol=1e-12, gtol=1e-12)
                if np.max(np.abs(sol.fun)) > 1e-8:
                    limit[step] = float(offsets[i - step])
                    break
                q = sol.x
                poses[i] = q
                i += step

        states = []
        for i in sorted(poses):
            uu, ul, to = poses[i][0:3], poses[i][3:6], poses[i][6:9]
            R = self._get_upright_frame(uu, ul, to)
            axle = R @ self.axle_local
            wc = ul + R @ self.wc_local

            camber = -np.degrees(np.arctan2(axle[2], np.hypot(axle[0], axle[1])))
            toe = np.degrees(np.arctan2(axle[1], axle[0]))
            kpi = np.degrees(np.arctan2(ul[0] - uu[0], uu[2] - ul[2]))
            caster = np.degrees(np.arctan2(ul[1] - uu[1], uu[2] - ul[2]))

            states.append(WheelState(
                travel_mm=offsets[i],
                camber_deg=camber,
                toe_deg=toe,
                caster_deg=caster,
                kpi_deg=kpi,
                uu_pos=uu, ul_pos=ul, to_pos=to, wc_pos=wc,
                axle_vector=axle
            ))

        return states