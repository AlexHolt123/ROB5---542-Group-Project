# =============================================================================
# ORIGIN: NEW
#   Same idea as our own TH_sensor_input/Signal_Plotting.py (rolling plots of
#   the sensors), but embedded in the Qt window with pyqtgraph so it can keep
#   up with 500 Hz data. Nothing from the old project (it had no sensors).
# =============================================================================
"""'Sensors' tab: rolling plots of force, target force, slip and command."""

import pyqtgraph as pg
from PyQt5.QtWidgets import QVBoxLayout, QWidget

from hand_driver.hand_layout import FINGER_NAMES

COLORS = ["#e53935", "#1e88e5", "#43a047", "#fb8c00", "#8e24aa"]


class SensorTab(QWidget):

    def __init__(self, history_seconds=10.0):
        super().__init__()
        self.history_seconds = history_seconds
        pg.setConfigOptions(antialias=True, background="w", foreground="k")
        layout = QVBoxLayout(self)
        plots = pg.GraphicsLayoutWidget()
        layout.addWidget(plots)

        self.force_plot = plots.addPlot(row=0, col=0, title="Force (solid) and target force (dashed)")
        self.force_plot.setLabel("left", "N")
        # ROB5: dashed line = loaded slip baseline set by grasp_control_node at
        # the start of a grasp. Slip is reported when the solid line rises
        # slip_on_threshold above the dashed line.
        self.slip_plot = plots.addPlot(
            row=1, col=0, title="Slip magnitude (solid) and grasp slip baseline (dashed)")
        self.command_plot = plots.addPlot(row=2, col=0, title="Actuator command (+1 = close)")
        self.command_plot.setYRange(-1.05, 1.05)
        self.command_plot.setLabel("bottom", "time", "s")
        for plot in (self.slip_plot, self.command_plot):
            plot.setXLink(self.force_plot)
        self.force_plot.addLegend(offset=(5, 5))

        self.curves = {"force": [], "target": [], "slip": [], "slip_baseline": [], "command": []}
        for i, name in enumerate(FINGER_NAMES):
            solid = pg.mkPen(COLORS[i], width=2)
            dashed = pg.mkPen(COLORS[i], width=1, style=pg.QtCore.Qt.DashLine)
            self.curves["force"].append(self.force_plot.plot(pen=solid, name=name))
            self.curves["target"].append(self.force_plot.plot(pen=dashed))
            self.curves["slip"].append(self.slip_plot.plot(pen=solid))
            # ROB5: slightly thicker than the target dash so it stays visible
            # on top of a noisy slip line.
            self.curves["slip_baseline"].append(self.slip_plot.plot(
                pen=pg.mkPen(COLORS[i], width=2, style=pg.QtCore.Qt.DashLine)))
            self.curves["command"].append(self.command_plot.plot(pen=solid))

    def refresh(self, snap):
        """Called by the main window timer with RosBridge.snapshot()."""
        if not self.isVisible():
            return  # Do not spend time drawing hidden plots.
        for key, curves in self.curves.items():
            history = snap["history"][key]
            if not history:
                continue
            times = [t for t, _ in history]
            for i, curve in enumerate(curves):
                curve.setData(times, [values[i] for _, values in history])
        now = snap["now"]
        self.force_plot.setXRange(max(0.0, now - self.history_seconds), now, padding=0)
