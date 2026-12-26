"""
export.py - Professional data export for Suspension Studio.
Saves kinematic results + metadata as CSV for MATLAB/Excel analysis.
"""
import csv
import json
from datetime import datetime
from pathlib import Path
from typing import List, Dict, Any
from src.kinematics import WheelState


def export_to_csv(
    states: List[WheelState],
    hardpoints: Dict[str, List[float]],
    static_camber: float,
    static_toe: float,
    travel_mm: float,
    filepath: str = "suspension_results.csv"
) -> str:
    """
    Exports full suspension kinematic dataset to CSV with metadata header.
    
    Returns:
        str: Absolute path to saved file
    """
    path = Path(filepath)
    
    # Build metadata rows (commented out in CSV for easy parsing)
    metadata = [
        "# Suspension Studio v2.0 - Kinematic Analysis Export",
        f"# Timestamp: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
        f"# Static Camber: {static_camber:.3f} deg",
        f"# Static Toe: {static_toe:.3f} deg", 
        f"# Wheel Travel: ±{travel_mm:.1f} mm",
        "# Hardpoints (mm):",
    ]
    
    for name, coords in hardpoints.items():
        metadata.append(f"#   {name}: X={coords[0]:.1f}, Y={coords[1]:.1f}, Z={coords[2]:.1f}")
    
    metadata.append("#")
    
    # Data columns
    headers = [
        "Travel_mm", "Camber_deg", "Toe_deg", 
        "Caster_deg", "KPI_deg", "ScrubRadius_mm"
    ]
    
    # Write file
    with open(path, 'w', newline='') as f:
        # Write metadata as comments
        for line in metadata:
            f.write(line + "\n")
        
        # Write CSV data
        writer = csv.DictWriter(f, fieldnames=headers)
        writer.writeheader()
        
        for state in states:
            writer.writerow({
                "Travel_mm": f"{state.travel_mm:.3f}",
                "Camber_deg": f"{state.camber_deg:.4f}",
                "Toe_deg": f"{state.toe_deg:.4f}",
                "Caster_deg": f"{state.caster_deg:.4f}",
                "KPI_deg": f"{state.kpi_deg:.4f}",
                "ScrubRadius_mm": f"{getattr(state, 'scrub_mm', 0.0):.4f}"
            })
    
    return str(path.absolute())


def export_metadata_json(
    hardpoints: Dict[str, List[float]],
    static_camber: float,
    static_toe: float,
    travel_mm: float,
    filepath: str = "suspension_metadata.json"
) -> str:
    """Exports setup metadata as JSON for programmatic reloading."""
    data = {
        "version": "2.0",
        "timestamp": datetime.now().isoformat(),
        "setup": {
            "static_camber_deg": static_camber,
            "static_toe_deg": static_toe,
            "wheel_travel_mm": travel_mm,
            "hardpoints": hardpoints
        }
    }
    
    path = Path(filepath)
    with open(path, 'w') as f:
        json.dump(data, f, indent=2)
    
    return str(path.absolute())