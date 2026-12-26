"""
app.py - Main GUI for Suspension Studio.
Features dark mode, live 2D kinematic plots, and real-time 3D suspension visualization.
"""
import customtkinter as ctk
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d import Axes3D
from src.geometry import calculate_scrub_radius, calculate_roll_center_height
from src.kinematics import KinematicSolver, Hardpoints, WheelState
from src.export import export_to_csv, export_metadata_json
import tkinter.filedialog as fd

# Global Theme Settings
ctk.set_appearance_mode("dark")
ctk.set_default_color_theme("blue")




# Add to existing METRICS or metric_var values
METRIC_OPTIONS = [
    ("Camber", "camber_deg"), 
    ("Toe", "toe_deg"), 
    ("Caster", "caster_deg"), 
    ("KPI", "kpi_deg"),
    ("Scrub Radius", "scrub_mm")  # New option
]
COLORS = {
    "bg": "#1e1e1e",
    "panel": "#2b2b2b",
    "accent": "#4db8ff",
    "warning": "#ff6b6b",
    "success": "#4ade80",
    "text": "#e0e0e0",
    "grid": "#444444"
}

PRESETS = {
    "FSAE Default": {
        "cu_f": [310, 100, 300], "cu_r": [310, -100, 300],
        "cl_f": [220, 140, 130], "cl_r": [220, -140, 130],
        "ti":   [230, 90, 130],
        "uu":   [560, -12, 335], "ul": [585, 0, 125],
        "to":   [570, 90, 120], "wc": [600, 0, 230]
    },
    "Lowered Street Car": {
        "cu_f": [300, 100, 250], "cu_r": [300, -100, 250],
        "cl_f": [210, 140, 100], "cl_r": [210, -140, 100],
        "ti":   [220, 90, 100],
        "uu":   [550, -12, 285], "ul": [575, 0, 95],
        "to":   [560, 90, 90], "wc": [590, 0, 190]
    }
}


class SuspensionStudioApp(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("Suspension Studio v2.0")
        self.geometry("1400x850")
        
        # State Variables
        self.solver = None
        self.current_states = []
        self.job = None
        
        # Slider Values (stored directly to avoid UI lag)
        self.vals = {"camber": -1.5, "toe": 0.0, "travel": 50.0}
        self.hp_entries = {}
        
        self._build_ui()
        self._load_preset("FSAE Default")
        self._update_solver()
        self.current_view = "default"  # Tracks active view mode

    def _build_ui(self):
        """Constructs the main tabbed interface."""
        self.tabview = ctk.CTkTabview(self, width=1380, height=830, 
                                      fg_color=COLORS["bg"], segmented_button_fg_color=COLORS["panel"])
        self.tabview.pack(padx=10, pady=10, fill="both", expand=True)
        
        self.tab_kinematics = self.tabview.add("Kinematics & 3D View")
        self.tab_geometry = self.tabview.add("Advanced Geometry") # Placeholder for Phase 2
        self.tab_export = self.tabview.add("Export Data") 
        self._build_kinematics_tab()
        self._build_export_tab()
        self._build_geometry_tab()

    def _build_kinematics_tab(self):
        """Builds the complete Kinematics tab: Left Controls + Right Visuals."""
        
        # === LEFT CONTROL PANEL ===
        left = ctk.CTkFrame(self.tab_kinematics, width=380, fg_color=COLORS["panel"], corner_radius=8)
        left.pack(side="left", fill="y", padx=(0, 10), pady=0)
        left.pack_propagate(False)
        
        ctk.CTkLabel(left, text="🏎️ Setup Controls", font=ctk.CTkFont(size=18, weight="bold")).pack(anchor="w", padx=20, pady=(20, 10))
        
        self.preset_var = ctk.StringVar(value="FSAE Default")
        preset_menu = ctk.CTkOptionMenu(left, values=list(PRESETS.keys()), variable=self.preset_var, 
                                        command=lambda x: self._load_preset(x),
                                        fg_color="#3a3a3a", button_color="#4a4a4a")
        preset_menu.pack(fill="x", padx=20, pady=(0, 15))
        
        slider_frame = ctk.CTkFrame(left, fg_color="transparent")
        slider_frame.pack(fill="x", padx=20, pady=10)
        self.sliders = {}
        self.slider_labels = {}
        
        slider_configs = [
            ("Static Camber (°)", -5, 2, 0.1, "camber"),
            ("Static Toe (°)", -1, 1, 0.05, "toe"),
            ("Wheel Travel ± (mm)", 10, 100, 5, "travel")
        ]
        
        for label, lo, hi, step, key in slider_configs:
            frame = ctk.CTkFrame(slider_frame, fg_color="transparent")
            frame.pack(fill="x", pady=5)
            
            header = ctk.CTkFrame(frame, fg_color="transparent")
            header.pack(fill="x")
            ctk.CTkLabel(header, text=label, font=ctk.CTkFont(size=12)).pack(side="left")
            lbl = ctk.CTkLabel(header, text=f"{self.vals[key]:.2f}", font=ctk.CTkFont(size=12, weight="bold"), text_color=COLORS["accent"])
            lbl.pack(side="right")
            self.slider_labels[key] = lbl
            
            s = ctk.CTkSlider(frame, from_=lo, to=hi, number_of_steps=int((hi-lo)/step))
            s.set(self.vals[key])
            s.configure(command=lambda val, k=key: self._on_slider_change(k, val))
            s.pack(fill="x", pady=(5, 10))
            self.sliders[key] = s

        hp_label = ctk.CTkLabel(left, text="Hardpoints (mm)", font=ctk.CTkFont(size=14, weight="bold"))
        hp_label.pack(anchor="w", padx=20, pady=(10, 5))
        
        scroll = ctk.CTkScrollableFrame(left, fg_color=COLORS["panel"], corner_radius=8)
        scroll.pack(fill="both", expand=True, padx=20, pady=10)
        
        groups = {
            "Chassis Frame": ["cu_f", "cu_r", "cl_f", "cl_r", "ti"],
            "Upright / Knuckle": ["uu", "ul", "to", "wc"]
        }
        
        for group_name, keys in groups.items():
            grp = ctk.CTkFrame(scroll, fg_color="#333333", corner_radius=6)
            grp.pack(fill="x", pady=(0, 10))
            ctk.CTkLabel(grp, text=group_name, font=ctk.CTkFont(size=12, weight="bold")).pack(anchor="w", padx=10, pady=5)
            
            hdr = ctk.CTkFrame(grp, fg_color="transparent")
            hdr.pack(fill="x", padx=10, pady=(0, 5))
            for t in ["Pt", "X", "Y", "Z"]:
                ctk.CTkLabel(hdr, text=t, width=40 if t != "Pt" else 120, anchor="center").pack(side="left")
                
            for k in keys:
                row = ctk.CTkFrame(grp, fg_color="transparent")
                row.pack(fill="x", padx=10, pady=2)
                ctk.CTkLabel(row, text=k.upper(), width=120, anchor="w").pack(side="left")
                self.hp_entries[k] = []
                for j in range(3):
                    e = ctk.CTkEntry(row, width=45, justify="center")
                    e.pack(side="left", padx=2)
                    e.bind("<FocusOut>", lambda ev, kp=k: self._schedule_update())
                    e.bind("<Return>", lambda ev, kp=k: self._schedule_update())
                    self.hp_entries[k].append(e)

        # === RIGHT VISUALIZATION PANEL ===
        right = ctk.CTkFrame(self.tab_kinematics, fg_color="transparent")
        right.pack(side="right", fill="both", expand=True)
        
        # 1. Metric Selector
        metric_frame = ctk.CTkFrame(right, fg_color="transparent")
        metric_frame.pack(fill="x", pady=(10, 5))
        self.metric_var = ctk.StringVar(value="camber_deg")
        metrics = [("Camber", "camber_deg"), ("Toe", "toe_deg"), 
                   ("Caster", "caster_deg"), ("KPI", "kpi_deg")]
        for name, key in metrics:
            ctk.CTkRadioButton(metric_frame, text=name, value=key, variable=self.metric_var, 
                               command=self._on_metric_change).pack(side="left", padx=10)
                               
        # 2. 2D Plot Canvas
        self.fig_2d = Figure(figsize=(8, 4), dpi=100, facecolor=COLORS["bg"])
        self.ax_2d = self.fig_2d.add_subplot(111)
        self.canvas_2d = FigureCanvasTkAgg(self.fig_2d, master=right)
        self.canvas_2d.get_tk_widget().pack(fill="both", expand=True, pady=(0, 5))
        
        # 3. Fixed-Height Stats Bar Container
        self.stats_container = ctk.CTkFrame(
            right, 
            fg_color=COLORS["panel"], 
            corner_radius=6, 
            height=36
        )
        self.stats_container.pack(fill="x", pady=(0, 5))
        self.stats_container.pack_propagate(False) 
        
        self.stats_label = ctk.CTkLabel(
            self.stats_container, 
            text="", 
            font=ctk.CTkFont(size=13, weight="bold"),
            text_color=COLORS["accent"]
        )
        self.stats_label.pack(expand=True, fill="both")
        
        # 4. 3D Viewer Canvas
        self.fig_3d = Figure(figsize=(8, 4), dpi=100, facecolor=COLORS["bg"])
        self.ax_3d = self.fig_3d.add_subplot(111, projection='3d')
        self.canvas_3d = FigureCanvasTkAgg(self.fig_3d, master=right)
        self.canvas_3d.get_tk_widget().pack(fill="both", expand=True)
        
        view_btns = ctk.CTkFrame(right, fg_color="transparent")
        view_btns.pack(fill="x", pady=(5, 10))
        for txt, elev, azim in [("Front", 0, 0), ("Side", 0, 90), ("Top", 90, 0)]:
            ctk.CTkButton(view_btns, text=txt, width=80, 
                          command=lambda e=elev, a=azim: self._set_3d_view(e, a)).pack(side="left", padx=5)

    def _on_slider_change(self, key, val):
        """Updates stored value, live label, and triggers solver."""
        val = float(val)
        self.vals[key] = val
        self.slider_labels[key].configure(text=f"{val:.2f}")
        self._schedule_update()

    def _load_preset(self, name):
        """Populates hardpoint entries from predefined dictionary."""
        data = PRESETS[name]
        for k, coords in data.items():
            if k in self.hp_entries:
                for i, v in enumerate(coords):
                    self.hp_entries[k][i].delete(0, "end")
                    self.hp_entries[k][i].insert(0, str(v))
        self._schedule_update()

    def _get_hardpoints_from_ui(self) -> Hardpoints:
        """Reads all entry widgets and returns a validated Hardpoints object."""
        data = {}
        for k, entries in self.hp_entries.items():
            try:
                data[k] = [float(e.get()) for e in entries]
            except ValueError:
                return None
        return Hardpoints.from_dict(data)

    def _schedule_update(self):
        """Debounced update to prevent UI freezing during rapid input."""
        if self.job: self.after_cancel(self.job)
        self.job = self.after(80, self._update_solver)

    def _update_solver(self):
        """Re-runs physics, calculates derived geometry, and updates all visuals."""
        self.job = None
        hp = self._get_hardpoints_from_ui()
        if hp is None: return
        
        try:
            self.solver = KinematicSolver(hp)
            self.current_states = self.solver.solve_travel(
                self.vals["camber"], self.vals["toe"], self.vals["travel"]
            )
            
            # Calculate derived geometry for every travel point
            for state in self.current_states:
                state.scrub_mm = calculate_scrub_radius(state)
            
            # Calculate roll center once per solve cycle
            self.rc_data = calculate_roll_center_height(self.current_states)
            
            # Update ALL UI elements
            self._update_plots()
            self._update_stats_bar()
            self._update_3d_viz()
            self._update_rc_plot()  # New: updates the Geometry tab
            
        except Exception as e:
            print(f"Solver Error: {e}")
    def _update_plots(self):
        """Refreshes the 2D graph with FIXED axis limits for intuitive feedback."""
        if not self.current_states: return
        
        metric_key = self.metric_var.get()
        x = [s.travel_mm for s in self.current_states]
        y = [getattr(s, metric_key) for s in self.current_states]
        
        self.ax_2d.clear()
        self.ax_2d.set_facecolor(COLORS["bg"])
        self.ax_2d.tick_params(colors=COLORS["text"])
        for spine in self.ax_2d.spines.values(): 
            spine.set_color(COLORS["grid"])
        
        # Reference lines that NEVER move
        self.ax_2d.axhline(0, color="#666666", linestyle="-", linewidth=1, alpha=0.8)
        self.ax_2d.axvline(0, color="#666666", linestyle="--", linewidth=1, alpha=0.8)
        
        # Plot data
        self.ax_2d.plot(x, y, color=COLORS["accent"], linewidth=2.5)
        self.ax_2d.grid(True, linestyle=":", alpha=0.3, color=COLORS["text"])
        
        # FIXED LIMITS - This is what makes it intuitive
        # Adjust these ranges based on typical suspension values
        if metric_key == "camber_deg":
            self.ax_2d.set_ylim(-8, 4)      # Camber typically -5° to +2°
        elif metric_key == "toe_deg":
            self.ax_2d.set_ylim(-3, 3)       # Toe typically -1.5° to +1.5°
        elif metric_key == "caster_deg":
            self.ax_2d.set_ylim(0, 15)       # Caster typically 2° to 10°
        elif metric_key == "kpi_deg":
            self.ax_2d.set_ylim(5, 20)       # KPI typically 8° to 15°
            
        # X-axis fixed to max travel range (±100mm covers all presets)
        self.ax_2d.set_xlim(-110, 110)
        
        title_map = {"camber_deg": "Camber", "toe_deg": "Toe", 
                     "caster_deg": "Caster", "kpi_deg": "KPI"}
        self.ax_2d.set_title(f"{title_map[metric_key]} vs Wheel Travel", 
                             color=COLORS["text"], fontsize=14, weight="bold")
        self.ax_2d.set_xlabel("Travel (mm)", color=COLORS["text"])
        self.ax_2d.set_ylabel("Angle (°)", color=COLORS["text"])
        
        self.canvas_2d.draw_idle()

    def _update_3d_viz(self):
        """Cinematic, edge-to-edge 3D visualization. No labels, maximum horizontal fill."""
        if not self.current_states or not self.solver: 
            return
        
        static_state = min(self.current_states, key=lambda s: abs(s.travel_mm))
        hp = self.solver.hp
        
        self.ax_3d.clear()
        
        # 1. NUCLEAR OPTION: Remove ALL axes, panes, ticks, and labels
        self.ax_3d.set_axis_off()
        self.ax_3d.set_facecolor(COLORS["bg"])
        
        # Draw Links
        links = [
            (hp.cu_f, static_state.uu_pos, "#666666"), 
            (hp.cu_r, static_state.uu_pos, "#666666"),
            (hp.cl_f, static_state.ul_pos, "#666666"), 
            (hp.cl_r, static_state.ul_pos, "#666666"),
            (hp.ti, static_state.to_pos, "#888888")
        ]
        for p1, p2, col in links:
            xs, ys, zs = zip(p1, p2)
            self.ax_3d.plot(xs, ys, zs, color=col, linewidth=3)
            
        # Draw Upright Triangle
        tri_pts = [static_state.uu_pos, static_state.ul_pos, static_state.to_pos, static_state.uu_pos]
        tx, ty, tz = zip(*tri_pts)
        self.ax_3d.plot(tx, ty, tz, color=COLORS["accent"], linewidth=3)

                # Draw Steering Axis (Extended beyond ball joints for clarity)
        uu = static_state.uu_pos
        ul = static_state.ul_pos
        axis_dir = (uu - ul) / np.linalg.norm(uu - ul)
        
        # Extend 50mm above UU and below UL
        top_pt = uu + axis_dir * 50
        bot_pt = ul - axis_dir * 50
        
        xs, ys, zs = zip(top_pt, bot_pt)
        self.ax_3d.plot(xs, ys, zs, color="#ffaa00", linewidth=2, linestyle="--")
        
        # Draw Wheel Plane
        axle = static_state.axle_vector
        wc = static_state.wc_pos
        size = 100 
        
        up = np.array([0, 0, 1])
        if abs(np.dot(axle, up)) > 0.9: up = np.array([0, 1, 0])
        v1 = np.cross(axle, up); v1 /= np.linalg.norm(v1)
        v2 = np.cross(axle, v1); v2 /= np.linalg.norm(v2)
        
        corners = [wc + size*v1 + size*v2, wc - size*v1 + size*v2, 
                   wc - size*v1 - size*v2, wc + size*v1 - size*v2, wc + size*v1 + size*v2]
        wx, wy, wz = zip(*corners)
        self.ax_3d.plot(wx, wy, wz, color=COLORS["warning"], linewidth=3)

        # === MAXIMUM HORIZONTAL FILL LOGIC ===
        all_pts = [hp.cu_f, hp.cu_r, hp.cl_f, hp.cl_r, hp.ti, 
                   static_state.uu_pos, static_state.ul_pos, static_state.to_pos, static_state.wc_pos]
        
        min_x, max_x = min(p[0] for p in all_pts), max(p[0] for p in all_pts)
        min_y, max_y = min(p[1] for p in all_pts), max(p[1] for p in all_pts)
        min_z, max_z = min(p[2] for p in all_pts), max(p[2] for p in all_pts)
        
        # Calculate actual ranges
        range_x = max_x - min_x
        range_y = max_y - min_y
        range_z = max_z - min_z
        
        # Add tiny 1% padding
        pad = 0.01
        self.ax_3d.set_xlim(min_x - range_x*pad, max_x + range_x*pad)
        self.ax_3d.set_ylim(min_y - range_y*pad, max_y + range_y*pad)
        self.ax_3d.set_zlim(min_z - range_z*pad, max_z + range_z*pad)
        
        # CRITICAL: Force aspect ratio to match DATA RANGES exactly.
        # Since your suspension is much wider (X) than it is tall (Z),
        # this stretches the X-axis to fill the entire horizontal widget space.
        self.ax_3d.set_box_aspect([range_x, range_y, range_z])
        
        # Optional: Draw a subtle ground line at Z=min_z for spatial context
        # without using any text labels
        self.ax_3d.plot([min_x-range_x*0.1, max_x+range_x*0.1], 
                        [min_y, min_y], 
                        [min_z-range_z*0.1, min_z-range_z*0.1], 
                        color="#333333", linewidth=1, linestyle="--")

        # Reset view to optimal wide-angle perspective
        self.ax_3d.view_init(elev=20, azim=-65)
        
        self.canvas_3d.draw_idle()

    def _set_3d_view(self, elev, azim):
        """Changes 3D camera angle and locks it until next solver update."""
        self.ax_3d.view_init(elev=elev, azim=azim)
        self.canvas_3d.draw_idle()

    def _on_metric_change(self):
        """Refreshes both 2D plot and stats bar when metric tab changes."""
        self._update_plots()
        self._update_stats_bar()

    def _update_stats_bar(self):
        if not self.current_states: return
        
        static = min(self.current_states, key=lambda s: abs(s.travel_mm))
        metric_key = self.metric_var.get()
        
        # Handle both angle and distance metrics
        if metric_key == "scrub_mm":
            static_val = getattr(static, metric_key, 0.0)
            unit = "mm"
            term_map = {"scrub_mm": "Scrub Variation"}
        else:
            static_val = getattr(static, metric_key)
            unit = "°"
            term_map = {
                "camber_deg": "Camber Gain", 
                "toe_deg": "Bump Steer",
                "caster_deg": "Caster Gain", 
                "kpi_deg": "KPI Drift"
            }
  
    def _build_geometry_tab(self):
        """Dedicated tab for Roll Center visualization."""
        tab = self.tab_geometry
        
        ctk.CTkLabel(
            tab, 
            text="Instantaneous Roll Center Height vs Wheel Travel",
            font=ctk.CTkFont(size=14, weight="bold")
        ).pack(pady=(20, 10))
        
        fig_rc = Figure(figsize=(8, 5), dpi=100, facecolor=COLORS["bg"])
        ax_rc = fig_rc.add_subplot(111)
        canvas_rc = FigureCanvasTkAgg(fig_rc, master=tab)
        canvas_rc.get_tk_widget().pack(fill="both", expand=True, padx=20, pady=20)
        
        # Store references safely
        self.fig_rc = fig_rc
        self.ax_rc = ax_rc
        self.canvas_rc = canvas_rc

    def _build_export_tab(self):
        """Dedicated tab for saving kinematic data and metadata."""
        tab = self.tab_export
        info_frame = ctk.CTkFrame(tab, fg_color=COLORS["panel"], corner_radius=8)
        info_frame.pack(fill="x", padx=40, pady=(30, 20))
        
        ctk.CTkLabel(
            info_frame, 
            text="📊 Export Current Suspension Analysis",
            font=ctk.CTkFont(size=16, weight="bold")
        ).pack(anchor="w", padx=20, pady=(15, 5))
        
        ctk.CTkLabel(
            info_frame,
            text="Exports all kinematic curves plus hardpoint coordinates "
                 "as a CSV file ready for MATLAB or Excel.",
            font=ctk.CTkFont(size=12),
            wraplength=500,
            justify="left"
        ).pack(anchor="w", padx=20, pady=(0, 15))
        
        self.export_path_var = ctk.StringVar(value="No file exported yet")
        path_display = ctk.CTkEntry(
            tab, 
            textvariable=self.export_path_var, 
            state="readonly",
            width=500,
            height=35,
            font=ctk.CTkFont(size=11)
        )
        path_display.pack(pady=(0, 15))
        
        ctk.CTkButton(
            tab,
            text="💾 Export to CSV",
            command=self._do_export,
            width=200,
            height=40,
            font=ctk.CTkFont(size=14, weight="bold"),
            fg_color=COLORS["accent"]
        ).pack()
        ctk.CTkButton(
            tab,
            text="📋 Export Metadata (JSON)",
            command=self._export_json_only,
            width=200,
            height=35,
            font=ctk.CTkFont(size=12),
            fg_color="#3a3a3a",
            hover_color="#4a4a4a"
        ).pack(pady=(10, 0))


    def _update_rc_plot(self):
        """Updates the Roll Center height curve in the Advanced Geometry tab."""
        if not hasattr(self, 'ax_rc') or not hasattr(self, 'rc_data'):
            return
        if not self.rc_data:
            return
        
        self.ax_rc.clear()
        self.ax_rc.set_facecolor(COLORS["bg"])
        self.ax_rc.tick_params(colors=COLORS["text"])
        for spine in self.ax_rc.spines.values(): 
            spine.set_color(COLORS["grid"])
        
        travels = [r[0] for r in self.rc_data]
        heights = [r[1] for r in self.rc_data]
        
        self.ax_rc.plot(travels, heights, color="#ffaa00", linewidth=2.5)
        self.ax_rc.axhline(0, color="#666666", linestyle="--", alpha=0.7)
        self.ax_rc.grid(True, linestyle=":", alpha=0.3, color=COLORS["text"])
        
        self.ax_rc.set_title("Roll Center Height", color=COLORS["text"], fontsize=14, weight="bold")
        self.ax_rc.set_xlabel("Travel (mm)", color=COLORS["text"])
        self.ax_rc.set_ylabel("Height (mm)", color=COLORS["text"])
        
        self.canvas_rc.draw_idle()

    def _do_export(self):
        """Opens file dialog and exports full CSV dataset."""
        if not self.current_states:
            self.export_path_var.set("⚠️ Run solver first — no data to export")
            return
        
        filepath = fd.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile="suspension_results.csv"
        )
        
        if not filepath:
            return
        
        try:
            hp_dict = {}
            for k, entries in self.hp_entries.items():
                hp_dict[k] = [float(e.get()) for e in entries]
            
            saved_path = export_to_csv(
                states=self.current_states,
                hardpoints=hp_dict,
                static_camber=self.vals["camber"],
                static_toe=self.vals["toe"],
                travel_mm=self.vals["travel"],
                filepath=filepath
            )
            
            self.export_path_var.set(f"✅ Saved: {saved_path}")
            
        except Exception as e:
            self.export_path_var.set(f"❌ Export failed: {str(e)}")

    def _export_json_only(self):
        """Exports only setup metadata as JSON."""
        filepath = fd.asksaveasfilename(
            defaultextension=".json",
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")],
            initialfile="suspension_setup.json"
        )
        
        if not filepath:
            return
        
        try:
            hp_dict = {}
            for k, entries in self.hp_entries.items():
                hp_dict[k] = [float(e.get()) for e in entries]
            
            saved_path = export_metadata_json(
                hardpoints=hp_dict,
                static_camber=self.vals["camber"],
                static_toe=self.vals["toe"],
                travel_mm=self.vals["travel"],
                filepath=filepath
            )
            
            self.export_path_var.set(f"✅ Saved: {saved_path}")
            
        except Exception as e:
            self.export_path_var.set(f"❌ Export failed: {str(e)}")

if __name__ == "__main__":
    app = SuspensionStudioApp()
    app.mainloop()