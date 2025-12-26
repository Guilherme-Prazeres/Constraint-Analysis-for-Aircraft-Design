import sys
import json
import inspect
import numpy as np
from PyQt6.QtWidgets import (QApplication, QWidget, QHBoxLayout,
                             QVBoxLayout, QTableWidget, QTableWidgetItem,
                             QPushButton, QGroupBox, QMessageBox, QFileDialog)
from PyQt6.QtCore import Qt
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from math import sqrt

# Import your classes
from DesignParameters import Aeronave, Config
from AuxiliaryFunctions import ConstraintPoly


class PlotCanvas(FigureCanvas):
    def __init__(self, parent=None):
        fig = Figure(figsize=(10, 8))
        self.ax = fig.add_subplot(111)
        super().__init__(fig)
        self.setParent(parent)

        self.airplane = None
        self.coordinate_table = None
        self.clicked_point_marker = None
        self.current_design_point = None # Stores (x, y) of the current point

        self.mpl_connect('button_press_event', self.on_click)

    def on_click(self, event):
        if event.inaxes and self.airplane:
            x_WS = event.xdata
            y_P = event.ydata
            self.current_design_point = (x_WS, y_P)
            self.update_output_table(x_WS, y_P)
            self.update_plot_marker(x_WS, y_P)

    def update_plot_marker(self, x_WS, y_P):
        """Draws or moves the yellow design point marker."""
        if self.clicked_point_marker:
            try:
                self.clicked_point_marker.remove()
            except (ValueError, NotImplementedError): # Catch the error here
                pass 

        self.clicked_point_marker, = self.ax.plot(
            x_WS, y_P, 'o', 
            color='black', markersize=8, 
            markeredgewidth=1.5, markerfacecolor='yellow', 
            label='Ponto de Projeto', zorder=10
        )
        self.draw()

    def update_output_table(self, x_WS, y_P):
        """Calculates and updates the output table based on given W/S and P values."""
        if not self.airplane or not self.coordinate_table:
            return

        # Fetch parameters
        max_gross_weight_kg = self.airplane.config.peso.maxGrossWeight_kg
        AR_design = self.airplane.config.geo.AR_
        time_to_service_ceiling_sec = self.airplane.TimeToServiceCeiling_sec
        peso_N = max_gross_weight_kg * 9.81
        rho_sl = self.airplane.SeaLevelDens_kgm3
        CL_app = self.airplane.config.aero.CLmaxApproach_

        # Calculate Geometric outputs
        # x_WS is in kg/m2
        S_wing_m2 = max_gross_weight_kg / x_WS if x_WS > 0 else 0
        b_m = np.sqrt(AR_design * S_wing_m2) if S_wing_m2 > 0 else 0
        P_hp = y_P * 1.341 if y_P > 0 else 0 # y_P is in kW
        
        try:
            # V_stall_landing = sqrt(2 * W / (rho * CL * S))
            # W/S_Pa = x_WS * 9.81
            ws_pa = x_WS * 9.81
            V_stall = sqrt((2 * ws_pa) / (rho_sl * CL_app)) if x_WS > 0 else 0
        except (ZeroDivisionError, ValueError):
            V_stall = 0

        self.coordinate_table.blockSignals(True)
        self.coordinate_table.setItem(0, 1, QTableWidgetItem(f"{x_WS:.2f}"))
        self.coordinate_table.setItem(1, 1, QTableWidgetItem(f"{y_P:.2f}"))
        self.coordinate_table.setItem(2, 1, QTableWidgetItem(f"{S_wing_m2:.2f}"))
        self.coordinate_table.setItem(3, 1, QTableWidgetItem(f"{b_m:.2f}"))
        self.coordinate_table.setItem(4, 1, QTableWidgetItem(f"{AR_design:.0f}"))
        self.coordinate_table.setItem(5, 1, QTableWidgetItem(f"{P_hp:.2f}"))
        self.coordinate_table.setItem(6, 1, QTableWidgetItem(f"{time_to_service_ceiling_sec:.0f}"))
        self.coordinate_table.setItem(7, 1, QTableWidgetItem(f"{V_stall:.2f}"))
        self.coordinate_table.blockSignals(False)

    def plot_constraints(self, airplane):
        """Receives an instance of Aeronave and plots its constraints."""
        self.airplane = airplane

        # --- Plot Settings ---
        Resolution = 200  # Number of points for curves
        Start_Pa = 1.0    # Avoid W/S = 0
        WSmax_kgm2 = 80   # X-Axis Limit
        Pmax_kW = 25      # Y-Axis Limit (Increased slightly)
        
        # Create W/S range in Pascals (N/m^2) for internal calculation
        # Max W/S in Pa approx 80 * 9.81 = ~785
        WS_Pa_Limit = WSmax_kgm2 * 9.81
        WS_Pa_List = np.linspace(Start_Pa, WS_Pa_Limit, Resolution)

        # --- Fetch Airplane Data ---
        # Using properties from Aeronave class
        maxGrossWeight_kg = airplane.config.peso.maxGrossWeight_kg
        PropEff = airplane.config.perf.PropEff_
        
        CDmin = airplane.config.aero.CDmin_
        k_factor = airplane.inducedDragFactor_k
        
        # Densities
        rho_sl = airplane.SeaLevelDens_kgm3
        rho_cruise = airplane.CruisingAltDens_kgm3
        rho_climb = airplane.ClimbAltDens_kgm3
        rho_to = airplane.TakeOffDens_kgm3
        
        # Performance Params
        V_cruise = airplane.config.perf.CruisingSpeed_mps
        q_cruise = airplane.q_Cruise_pa
        
        ROC = airplane.config.perf.RateOfClimb_mps
        V_climb = airplane.ClimbSpeed_mps
        q_climb = airplane.q_Climb_pa
        
        # Takeoff Specifics
        S_g = airplane.config.perf.GroundRunTakeOff_m
        CL_to = airplane.config.aero.CLTO_
        CD_to = airplane.config.aero.CDTO_
        mu_to = airplane.config.perf.muTO_
        
        # Turn
        n_turn = airplane.loadFactorTurn_n
        
        # --- Helper: Power Required Calculation ---
        def get_P_required_sl_rated(TW_required, V_true, rho_alt):
            """
            Calculates Sea Level Rated Power (kW) required for a specific flight condition.
            1. Calculates Drag/Thrust -> Power Available Required.
            2. Converts to Shaft Power (dividing by prop efficiency).
            3. Converts to Sea Level Rated Power (dividing by altitude power drop factor).
            """
            # Thrust Required (N) = T/W * W
            Thrust_N = TW_required * maxGrossWeight_kg * 9.81
            
            # Power Shaft Required at Altitude (W) = (Thrust * V) / eta_p
            # Avoid division by zero
            if PropEff <= 0: return 1e6 
            P_shaft_alt_W = (Thrust_N * V_true) / PropEff
            
            # Altitude Derating (Gagg-Farrar or density ratio)
            # Using the method from Aeronave class if available, else manual
            power_drop = airplane.get_engine_power_drop(
                airplane.config.perf.CruisingAlt_m if rho_alt == rho_cruise else 
                airplane.config.perf.ROCAlt_m if rho_alt == rho_climb else
                airplane.config.perf.TakeOffElevation_m
            )
            
            if power_drop <= 0.001: power_drop = 0.001 # Safety
            
            P_shaft_sl_W = P_shaft_alt_W / power_drop
            return P_shaft_sl_W / 1000.0 # Return kW

        # --- 1. Cruise Constraint ---
        def calc_cruise(ws_pa):
            # T/W = q*CDo/(W/S) + k*(W/S)/q
            tw = (q_cruise * CDmin / ws_pa) + (k_factor * ws_pa / q_cruise)
            return get_P_required_sl_rated(tw, V_cruise, rho_cruise)
            
        P_CR = [calc_cruise(ws) for ws in WS_Pa_List]
        WS_kgm2 = [ws / 9.81 for ws in WS_Pa_List] # Convert x-axis for plotting

        # --- 2. Climb Constraint ---
        def calc_climb(ws_pa):
            # T/W = ROC/V + q*CDo/(W/S) + k*(W/S)/q
            tw = (ROC / V_climb) + \
                 (q_climb * CDmin / ws_pa) + \
                 (k_factor * ws_pa / q_climb)
            return get_P_required_sl_rated(tw, V_climb, rho_climb)

        P_ROC = [calc_climb(ws) for ws in WS_Pa_List]

        # --- 3. Turn Constraint ---
        def calc_turn(ws_pa):
            # T/W = q*CDo/(W/S) + k*(n^2)*(W/S)/q
            tw = (q_cruise * CDmin / ws_pa) + \
                 (k_factor * (n_turn**2) * ws_pa / q_cruise)
            return get_P_required_sl_rated(tw, V_cruise, rho_cruise)

        P_CVT = [calc_turn(ws) for ws in WS_Pa_List]

        # --- 4. Takeoff Constraint (DYNAMIC V_LOF) ---
        # This was the major fix. We calculate V_LOF specific to each W/S.
        P_GR = []
        for ws_pa in WS_Pa_List:
            # 1. Calculate Stall Speed at this W/S
            # V_stall = sqrt(2 * (W/S) / (rho * CL_max))
            v_stall_to = np.sqrt(2 * ws_pa / (rho_to * CL_to))
            
            # 2. Lift Off Speed (Safety factor usually 1.1 to 1.2)
            v_lof = 1.1 * v_stall_to
            
            # 4. T/W for Ground Roll (Gudmundsson/Roskam approx)
            # Note: We use average energy, so q terms often calculated at V_lof/sqrt(2)
            # but standard form is:
            # T/W = (V_lof^2)/(2*g*S_g) + q*CD/(W/S) + mu*(1 - q*CL/(W/S))
            # Where q is typically at 0.7*V_lof or V_lof/sqrt(2).
            # Let's use V_lof/sqrt(2) for the aerodynamic resistance term to be precise.
            v_avg = v_lof / 1.414
            q_avg = 0.5 * rho_to * (v_avg**2)
            
            term_accel = (v_lof**2) / (2 * 9.81 * S_g)
            term_aero = (q_avg * CD_to / ws_pa)
            term_fric = mu_to * (1 - (q_avg * CL_to / ws_pa))
            
            tw_to = term_accel + term_aero + term_fric
            
            # 5. Power Required
            # Engine must deliver this Thrust at V_avg (approx) or V_lof?
            # Usually we size for the most demanding point, which is high speed (V_lof).
            P_GR.append(get_P_required_sl_rated(tw_to, v_lof, rho_to))

        # --- 5. Stall/Approach Limit (Vertical Line) ---
        # W/S_max = 0.5 * rho * V_app^2 * CL_max ? No, usually determined by Stall Speed req.
        # W/S <= 0.5 * rho * V_stall_req^2 * CL_max
        V_stall_req = airplane.StallSpeedLanding_mps
        WS_stall_Pa = 0.5 * rho_sl * (V_stall_req**2) * airplane.config.aero.CLmaxApproach_
        WS_stall_kgm2 = WS_stall_Pa / 9.81
        
        # Construct the polygon points for stall line
        WS_APP = [WS_stall_kgm2, WSmax_kgm2, WSmax_kgm2, WS_stall_kgm2, WS_stall_kgm2]
        P_APP_Poly = [0, 0, Pmax_kW, Pmax_kW, 0]


        # --- Plotting ---
        self.ax.clear()
        self.clicked_point_marker = None

        # Plot Lines
        line_turn, = self.ax.plot(WS_kgm2, P_CVT, linestyle='--', color='magenta')
        line_climb, = self.ax.plot(WS_kgm2, P_ROC, linestyle='--', color='blue')
        line_to, = self.ax.plot(WS_kgm2, P_GR, linestyle='-', color='green', linewidth=2)
        line_cruise, = self.ax.plot(WS_kgm2, P_CR, linestyle='--', color='red')
        line_app, = self.ax.plot(WS_APP, P_APP_Poly, linestyle='--', color='grey')

        # Fill Areas (Shading)
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_CVT, 'magenta', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_ROC, 'blue', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_GR, 'green', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_CR, 'red', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_APP, P_APP_Poly, 'grey', 0.3))

        # Re-plot the design point if it exists (Ghosting fix)
        if self.current_design_point:
             self.update_plot_marker(*self.current_design_point)

        # Formatting
        self.ax.set_xlim(0, WSmax_kgm2)
        self.ax.set_ylim(0, Pmax_kW)
        
        self.ax.set_xlabel('$W/S\\,[\\,kg/m^2]$')
        self.ax.set_ylabel('$P_{SL}\\,[\\,kW]$')
        self.ax.legend([line_turn, line_climb, line_to, line_cruise, line_app], 
                       ['Turn', 'Climb', 'T/O run', 'Cruise', 'App Stall'], loc='upper left')
        
        self.ax.grid(True, color="#000000", linestyle='-', linewidth=0.5, alpha=0.3)
        self.draw()

class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Aircraft Design Viewer - Axefly")
        self.resize(1600, 800)
        main_layout = QHBoxLayout(self)

        self.config = Config()
        self.airplane = Aeronave(self.config)

        # --- Left Layout (Controls) ---
        left_layout = QVBoxLayout()

        # Parameters Table
        param_group_box = QGroupBox("Design Parameters")
        param_table_layout = QVBoxLayout()
        self.table = QTableWidget()
        self.table.setColumnCount(2)
        self.table.setHorizontalHeaderLabels(["Parameter", "Value"])
        self.table.itemChanged.connect(self.update_airplane_param_from_table)
        self.table.setColumnWidth(0, 200)
        self.table.setColumnWidth(1, 100)
        param_table_layout.addWidget(self.table)
        param_group_box.setLayout(param_table_layout)
        left_layout.addWidget(param_group_box)

        self.attr_table_map = {}
        self.load_editable_attrs()

        self.update_btn = QPushButton("Update Plot")
        self.update_btn.setStyleSheet("background-color : #3498db; color: white; font-weight: bold; padding: 6px; border-radius: 4px;")
        self.update_btn.clicked.connect(self.update_plot)
        left_layout.addWidget(self.update_btn)

        # Clicked Point Table
        clicked_point_group_box = QGroupBox("Selected Design Point")
        clicked_point_table_layout = QVBoxLayout()
        self.clicked_point_table = QTableWidget()
        self.clicked_point_table.setRowCount(8)
        self.clicked_point_table.setColumnCount(2)
        self.clicked_point_table.setHorizontalHeaderLabels(["Output", "Value"])

        headers = ["W/S [kg/m²]", "P [kW]", "S_wing [m²]", "Wingspan [m]", "AR", "P [HP]", "Time to Service Ceiling [s]", "Stall Speed [m/s]"]
        for i, header in enumerate(headers):
            item = QTableWidgetItem(header)
            # Make W/S and P editable
            if i in [0, 1]:  # W/S is row 0, P is row 1
                item.setFlags(Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsEditable)
                item.setBackground(Qt.GlobalColor.lightGray)
            else:
                item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.clicked_point_table.setItem(i, 0, item)
            self.clicked_point_table.setItem(i, 1, QTableWidgetItem(""))

        self.clicked_point_table.setColumnWidth(0, 200)
        self.clicked_point_table.setColumnWidth(1, 100)
        self.clicked_point_table.itemChanged.connect(self.update_plot_from_output_table)
        
        clicked_point_table_layout.addWidget(self.clicked_point_table)
        clicked_point_group_box.setLayout(clicked_point_table_layout)
        left_layout.addWidget(clicked_point_group_box)

        self.save_btn = QPushButton("Save Data to JSON")
        self.save_btn.clicked.connect(self.save_data_to_json)
        left_layout.addWidget(self.save_btn)

        main_layout.addLayout(left_layout, 1) # Ratio 1

        # --- Right Layout (Plot) ---
        self.canvas = PlotCanvas(self)
        self.canvas.coordinate_table = self.clicked_point_table
        self.canvas.plot_constraints(self.airplane)
        main_layout.addWidget(self.canvas, 3) # Ratio 3 (Plot is bigger)

    def load_editable_attrs(self):
        """Loads editable attributes from the self.config object."""
        self.table.blockSignals(True)
        self.table.setRowCount(0)
        self.attr_table_map = {}
        row = 0

        def add_attrs(config_obj, prefix=""):
            nonlocal row
            for attr_name in config_obj.__dataclass_fields__:
                value = getattr(config_obj, attr_name)

                self.table.insertRow(row)
                key_item = QTableWidgetItem(f"{attr_name}")
                key_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
                self.table.setItem(row, 0, key_item)

                val_item = QTableWidgetItem(str(value))
                self.table.setItem(row, 1, val_item)

                self.attr_table_map[row] = (config_obj, attr_name)
                row += 1

        for config_name in self.config.__dataclass_fields__:
            config_instance = getattr(self.config, config_name)
            add_attrs(config_instance, prefix=f"{config_name}.")

        self.table.blockSignals(False)

    def update_airplane_param_from_table(self, item):
        """Updates the corresponding parameter in the self.config object."""
        if item.column() != 1:
            return

        row = item.row()
        if row in self.attr_table_map:
            config_obj, attr = self.attr_table_map[row]
            new_value_str = item.text()
            old_value = getattr(config_obj, attr)

            try:
                # Handle comma for Brazilians
                new_value_str = new_value_str.replace(',', '.')
                new_value = type(old_value)(new_value_str)
                setattr(config_obj, attr, new_value)
                print(f"Updated: {attr} = {new_value}")
            except (ValueError, TypeError) as e:
                print(f"Error updating '{attr}': {e}. Reverting.")
                item.setText(str(old_value))

    def update_plot_from_output_table(self, item):
        """Updates the plot and recalculates other outputs when W/S or P in the output table is changed."""
        if item.column() != 1:
            return

        row = item.row()
        if row not in [0, 1]:
            return

        self.clicked_point_table.blockSignals(True)

        try:
            ws_item = self.clicked_point_table.item(0, 1)
            p_item = self.clicked_point_table.item(1, 1)
            
            # Handle Brazilians commas here too
            ws_text = ws_item.text().replace(',', '.') if ws_item else "0"
            p_text = p_item.text().replace(',', '.') if p_item else "0"

            x_WS = float(ws_text) if ws_text else 0.0
            y_P = float(p_text) if p_text else 0.0

            self.canvas.update_plot_marker(x_WS, y_P)
            self.canvas.current_design_point = (x_WS, y_P)
            self.canvas.update_output_table(x_WS, y_P)

        except ValueError as e:
            # Be gentle with errors during typing
            print(f"Input parsing error: {e}")
        finally:
            self.clicked_point_table.blockSignals(False)


    def update_plot(self):
        """Recalculates and redraws the constraints on the canvas."""
        print("Updating plot with new parameters...")
        self.canvas.plot_constraints(self.airplane)


    def save_data_to_json(self):
        """Gathers all data and saves it to a user-specified JSON file."""
        print("Gathering data for JSON export...")

        input_params = {}
        for config_name in self.config.__dataclass_fields__:
            config_instance = getattr(self.config, config_name)
            input_params[config_name] = {
                attr: getattr(config_instance, attr)
                for attr in config_instance.__dataclass_fields__
            }

        calculated_props = {}
        for name, value in inspect.getmembers(self.airplane):
            if not name.startswith('_') and not inspect.ismethod(value) and name != 'config':
                if isinstance(value, (int, float, str, bool, list, dict)) or value is None:
                    calculated_props[name] = value
                else:
                    calculated_props[name] = str(value)

        selected_point_data = {}
        for i in range(self.clicked_point_table.rowCount()):
            key_item = self.clicked_point_table.item(i, 0)
            val_item = self.clicked_point_table.item(i, 1)
            if key_item and val_item:
                key = key_item.text()
                value = val_item.text()
                selected_point_data[key] = value

        all_data = {
            "input_parameters": input_params,
            "calculated_properties": calculated_props,
            "selected_design_point": selected_point_data
        }

        filePath, _ = QFileDialog.getSaveFileName(self, "Save Data File", "", "JSON Files (*.json);;All Files (*)")

        if filePath:
            try:
                with open(filePath, 'w') as f:
                    json.dump(all_data, f, indent=4)
                QMessageBox.information(self, "Success", f"Data successfully saved to:\n{filePath}")
            except Exception as e:
                QMessageBox.critical(self, "Error", f"Failed to save file.\nError: {e}")

if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())