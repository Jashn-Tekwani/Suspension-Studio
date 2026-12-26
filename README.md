# Suspension Studio

An interactive, professional-grade kinematics analysis tool for double-wishbone suspension systems. Suspension Studio solves non-linear rigid-body constraints to predict wheel alignment behavior across full suspension travel, providing real-time 3D visualization and data export capabilities for vehicle dynamics engineering.

## Features

* **Rigid-Body Kinematic Solver:** Utilizes `scipy.optimize.least_squares` to solve 9 non-linear constraints simultaneously, ensuring exact link length preservation across bump and droop.
* **Real-Time 3D Visualization:** Interactive wireframe viewer with persistent orthographic projections (Front, Side, Top, Isometric) to inspect geometric changes dynamically.
* **Fixed-Axis 2D Analysis:** Camber, Toe, Caster, KPI, and Scrub Radius curves plotted against locked Y-axes to accurately visualize curve shape and bump steer rates without auto-scaling distortion.
* **Derived Vehicle Dynamics Metrics:** Calculates instantaneous Roll Center height and steering axis ground intersection (Scrub Radius).
* **Data Export:** Generates CSV files with embedded metadata headers for seamless integration with MATLAB, Excel, or Python post-processing pipelines.

## Technology Stack

* **Python 3.11+**
* **NumPy & SciPy:** Numerical computation and non-linear least-squares optimization.
* **Matplotlib:** 2D plotting and 3D wireframe rendering.
* **CustomTkinter:** Modern, dark-mode graphical user interface.

## Installation

1. Clone or download the repository.
2. Install the required dependencies:
   ```bash
   pip install -r requirements.txt
3. Run the application:
     ```bash
    python -m src.app
    
## Usage

1. Setup: Load a default preset (e.g., FSAE, Street Car) or manually input chassis and upright hardpoint coordinates (X: Sideways, Y: Forward, Z: Up).
2. Adjust Parameters: Use the sliders to modify Static Camber, Static Toe, and Wheel Travel limits.
3. Analyze Curves: Toggle between alignment metrics using the radio buttons above the 2D plot. Observe the fixed-axis graphs and the numerical bump steer/camber gain rates in the stats bar.
4. 3D Inspection: Use the view controls below the 3D viewport to lock the camera to Front, Side, or Top orthographic views while adjusting parameters.
5. Export: Navigate to the "Export Data" tab to save the complete kinematic dataset and setup metadata as a CSV or JSON file.

## Project Architecture

    src/kinematics.py: Core physics engine. Defines the Hardpoints and WheelState dataclasses and the KinematicSolver class.
    src/geometry.py: Calculates derived metrics, including Scrub Radius and Roll Center height.
    src/export.py: Handles serialization of kinematic data and setup metadata to CSV and JSON formats.
    src/app.py: Main application entry point. Manages the CustomTkinter UI, Matplotlib figure embedding, and solver event loops.
## License

Distributed under the MIT License.

## Author
Jashn