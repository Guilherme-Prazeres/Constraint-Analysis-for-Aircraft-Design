import sys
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
from AuxiliaryFunctions import ConstraintPoly, compute_constraint_curves
from ReportFigure import save_report_figure, read_saved_data, apply_inputs, design_point


class PlotCanvas(FigureCanvas):
    def __init__(self, parent=None):
        fig = Figure(figsize=(10, 8))
        self.ax = fig.add_subplot(111)
        super().__init__(fig)
        self.setParent(parent)

        self.airplane = None
        self.coordinate_table = None
        self.clicked_point_marker = None
        self.current_design_point = None # Stores (W/S [kg/m²], P/W [kW/kg]) of the current point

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
        # y_P is the power loading P/W in kW/kg -> absolute sea-level power
        P_kW = y_P * max_gross_weight_kg if y_P > 0 else 0
        P_hp = P_kW * 1.341
        
        try:
            # V_stall_landing = sqrt(2 * W / (rho * CL * S))
            # W/S_Pa = x_WS * 9.81
            ws_pa = x_WS * 9.81
            V_stall = sqrt((2 * ws_pa) / (rho_sl * CL_app)) if x_WS > 0 else 0
        except (ZeroDivisionError, ValueError):
            V_stall = 0
        try:
            V_lof = self.airplane.LiftOffSpeed_mps(ws_pa) if x_WS > 0 else 0
        except (ZeroDivisionError, ValueError):
            V_lof = 0

        # Loiter at constant V and altitude: CL, L/D and required BSFC
        try:
            CL_loiter = self.airplane.LoiterCL(ws_pa) if x_WS > 0 else 0
            LD_loiter = self.airplane.LoiterLD(ws_pa) if x_WS > 0 else 0
            bsfc_req = self.airplane.RequiredBSFC_gkWh(ws_pa)
        except (ZeroDivisionError, ValueError):
            CL_loiter, LD_loiter, bsfc_req = 0, 0, 0

        self.coordinate_table.blockSignals(True)
        self.coordinate_table.setItem(0, 1, QTableWidgetItem(f"{x_WS:.2f}"))
        self.coordinate_table.setItem(1, 1, QTableWidgetItem(f"{y_P:.4f}"))
        self.coordinate_table.setItem(2, 1, QTableWidgetItem(f"{P_kW:.2f}"))
        self.coordinate_table.setItem(3, 1, QTableWidgetItem(f"{P_hp:.2f}"))
        self.coordinate_table.setItem(4, 1, QTableWidgetItem(f"{S_wing_m2:.2f}"))
        self.coordinate_table.setItem(5, 1, QTableWidgetItem(f"{b_m:.2f}"))
        self.coordinate_table.setItem(6, 1, QTableWidgetItem(f"{AR_design:.0f}"))
        self.coordinate_table.setItem(7, 1, QTableWidgetItem(f"{time_to_service_ceiling_sec:.0f}"))
        self.coordinate_table.setItem(8, 1, QTableWidgetItem(f"{V_stall:.2f}"))
        self.coordinate_table.setItem(9, 1, QTableWidgetItem(f"{V_lof:.2f}"))
        self.coordinate_table.setItem(10, 1, QTableWidgetItem(f"{CL_loiter:.3f}"))
        self.coordinate_table.setItem(11, 1, QTableWidgetItem(f"{LD_loiter:.2f}"))
        self.coordinate_table.setItem(12, 1, QTableWidgetItem(f"{bsfc_req:.0f}"))
        self.coordinate_table.blockSignals(False)

    def plot_constraints(self, airplane):
        """Receives an instance of Aeronave and plots its constraints."""
        self.airplane = airplane

        # --- Plot Settings ---
        WSmax_kgm2 = 80   # X-Axis Limit
        PWmax = 0.6       # Y-Axis Limit [kW/kg]

        # --- Constraint curves (shared with the report generator) ---
        curves = compute_constraint_curves(airplane, WSmax_kgm2)
        WS_kgm2 = curves["WS_kgm2"]
        # Power loading P/W [kW/kg] = P_SL [kW] / MTOW [kg]
        to_PW = lambda P_kW: [p / airplane.config.peso.maxGrossWeight_kg for p in P_kW]
        P_CR = to_PW(curves["cruise"])
        P_ROC = to_PW(curves["climb"])
        P_CVT = to_PW(curves["turn"])
        P_GR = to_PW(curves["takeoff"])
        P_END = to_PW(curves["endurance"])
        WS_stall_kgm2 = curves["WS_stall_kgm2"]
        WS_end_kgm2 = curves["WS_endurance_kgm2"]

        # Construct the polygon points for stall line
        WS_APP = [WS_stall_kgm2, WSmax_kgm2, WSmax_kgm2, WS_stall_kgm2, WS_stall_kgm2]
        P_APP_Poly = [0, 0, PWmax, PWmax, 0]

        # --- Plotting ---
        self.ax.clear()
        self.clicked_point_marker = None

        # Plot Lines
        line_turn, = self.ax.plot(WS_kgm2, P_CVT, linestyle='--', color='magenta')
        line_climb, = self.ax.plot(WS_kgm2, P_ROC, linestyle='--', color='blue')
        line_to, = self.ax.plot(WS_kgm2, P_GR, linestyle='-', color='green', linewidth=2)
        line_cruise, = self.ax.plot(WS_kgm2, P_CR, linestyle='--', color='red')
        line_app, = self.ax.plot(WS_APP, P_APP_Poly, linestyle='--', color='grey')
        line_end, = self.ax.plot(WS_kgm2, P_END, linestyle='-.', color='darkorange')
        # Reference line: W/S of maximum endurance at fixed V, h (not a limit)
        if WS_end_kgm2 < WSmax_kgm2:
            self.ax.axvline(WS_end_kgm2, linestyle=':', color='darkorange', linewidth=1.5)

        # Fill Areas (Shading)
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_CVT, 'magenta', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_ROC, 'blue', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_GR, 'green', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_CR, 'red', 0.1))
        self.ax.add_patch(ConstraintPoly(WS_APP, P_APP_Poly, 'grey', 0.3))
        self.ax.add_patch(ConstraintPoly(WS_kgm2, P_END, 'darkorange', 0.1))

        # Re-plot the design point if it exists (Ghosting fix)
        if self.current_design_point:
             self.update_plot_marker(*self.current_design_point)

        # Formatting
        self.ax.set_xlim(0, WSmax_kgm2)
        self.ax.set_ylim(0, PWmax)
        
        self.ax.set_xlabel('$W/S\\,[\\,kg/m^2]$')
        self.ax.set_ylabel('$P/W\\,[\\,kW/kg]$')
        end_label = (f'Loiter (W/S opt = {WS_end_kgm2:.0f})' if WS_end_kgm2 < WSmax_kgm2
                     else f'Loiter (W/S opt = {WS_end_kgm2:.0f}, off-chart)')
        self.ax.legend([line_turn, line_climb, line_to, line_cruise, line_app, line_end],
                       ['Turn', 'Climb', 'T/O run', 'Cruise', 'App Stall', end_label], loc='upper left')
        
        self.ax.grid(True, color="#000000", linestyle='-', linewidth=0.5, alpha=0.3)
        self.draw()

class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Constraint Diagram - Aircraft Design")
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
        headers = ["W/S [kg/m²]", "P/W [kW/kg]", "P [kW]", "P [HP]", "S_wing [m²]", "Wingspan [m]", "AR",
                   "Time to Service Ceiling [s]", "Stall Speed [m/s]", "Lift-off Speed [m/s]",
                   "Loiter CL", "Loiter L/D", "Required BSFC [g/kWh]"]
        self.clicked_point_table.setRowCount(len(headers))
        self.clicked_point_table.setColumnCount(2)
        self.clicked_point_table.setHorizontalHeaderLabels(["Output", "Value"])

        for i, header in enumerate(headers):
            item = QTableWidgetItem(header)
            # Make W/S and P/W editable
            if i in [0, 1]:  # W/S is row 0, P/W is row 1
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

        self.save_btn = QPushButton("Save Report (PNG)")
        self.save_btn.clicked.connect(self.save_report)
        left_layout.addWidget(self.save_btn)

        self.load_btn = QPushButton("Load Inputs (PNG)")
        self.load_btn.clicked.connect(self.load_inputs)
        left_layout.addWidget(self.load_btn)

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


    def save_report(self):
        """Saves the report figure (diagram + inputs/outputs tables) as a PNG."""
        if not self.canvas.current_design_point:
            QMessageBox.warning(self, "No design point",
                                "Click on the diagram (or type W/S and P/W) to select a design point first.")
            return

        # Design point exactly as shown in the output table
        point = {}
        for i in range(self.clicked_point_table.rowCount()):
            key_item = self.clicked_point_table.item(i, 0)
            val_item = self.clicked_point_table.item(i, 1)
            if key_item and val_item and val_item.text():
                try:
                    point[key_item.text()] = float(val_item.text().replace(',', '.'))
                except ValueError:
                    pass

        filePath, _ = QFileDialog.getSaveFileName(self, "Save Report Image", "", "PNG Images (*.png)")
        if filePath:
            if not filePath.lower().endswith(".png"):
                filePath += ".png"
            try:
                save_report_figure(self.airplane, point, filePath)
                QMessageBox.information(self, "Success", f"Report image saved to:\n{filePath}")
            except Exception as e:
                QMessageBox.critical(self, "Error", f"Failed to save image.\nError: {e}")

    def load_inputs(self):
        """Restores every input (and the design point) from a report PNG saved by the app."""
        filePath, _ = QFileDialog.getOpenFileName(
            self, "Load Inputs", "", "Report images (*.png)")
        if not filePath:
            return
        try:
            data = read_saved_data(filePath)
            ignored, missing = apply_inputs(self.config, data["input_parameters"])
            point = design_point(data)
        except Exception as e:
            QMessageBox.critical(self, "Error", f"Could not load inputs.\nError: {e}")
            return

        self.load_editable_attrs()
        self.update_plot()

        ws, pw = point.get("W/S [kg/m²]"), point.get("P/W [kW/kg]")
        if ws and pw:
            self.canvas.current_design_point = (ws, pw)
            self.canvas.update_plot_marker(ws, pw)
            self.canvas.update_output_table(ws, pw)

        msg = f"Inputs loaded from:\n{filePath}"
        if ignored:
            msg += "\n\nIgnored (no longer used by the app): " + ", ".join(ignored)
        if missing:
            msg += "\n\nNot in the file (kept current values): " + ", ".join(missing)
        QMessageBox.information(self, "Loaded", msg)

if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())