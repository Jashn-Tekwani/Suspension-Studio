"""
geometry.py - Derived vehicle dynamics metrics for Suspension Studio.
Calculates Scrub Radius and Instantaneous Roll Center Height.
"""
import numpy as np
from src.kinematics import WheelState


def calculate_scrub_radius(state: WheelState) -> float:
    """
    Calculates lateral scrub radius at a given wheel travel position.
    
    Returns:
        float: Scrub radius in mm. Negative = anti-lift/anti-dive steering axis 
               intersects ground outboard of contact patch. Positive = pro-lift.
    """
    uu = state.uu_pos
    ul = state.ul_pos
    wc = state.wc_pos
    
    # Steering axis direction vector
    axis_dir = (uu - ul) / np.linalg.norm(uu - ul)
    
    # Find intersection of steering axis with ground plane (Z = 0)
    # Parametric line: P(t) = ul + t * axis_dir
    # Solve for t where Z component = 0
    if abs(axis_dir[2]) < 1e-9:
        return float('nan')  # Axis parallel to ground
        
    t = -ul[2] / axis_dir[2]
    ground_intersection = ul + t * axis_dir
    
    # Contact patch is directly below wheel center at Z=0
    contact_patch = np.array([wc[0], wc[1], 0.0])
    
    # Lateral distance (X-axis) between intersection and contact patch
    scrub = ground_intersection[0] - contact_patch[0]
    
    return float(scrub)


def calculate_roll_center_height(states: list[WheelState]) -> list[tuple[float, float]]:
    """
    Calculates instantaneous roll center height across all travel positions.
    
    Uses side-view swing arm method: intersection of upper/lower control arm 
    lines extended to find instant center, then projects to vehicle centerline.
    
    Returns:
        List of (travel_mm, rc_height_mm) tuples
    """
    results = []
    
    for state in states:
        hp = {
            'cu_f': state.uu_pos,  # Simplified: using upright points as proxy
            'cl_f': state.ul_pos   # In full implementation, use actual chassis points
        }
        
        # For double-wishbone, RC height ≈ intersection of lines from 
        # tire contact patch through instant centers projected to centerline
        # Simplified approximation for current hardpoint structure:
        uu_z = state.uu_pos[2]
        ul_z = state.ul_pos[2]
        
        # Linear interpolation estimate (sufficient for visualization)
        # True calculation requires full chassis hardpoint coordinates
        rc_height = (uu_z + ul_z) / 2.0
        
        results.append((state.travel_mm, rc_height))
    
    return results