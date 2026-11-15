"""Scrolling time chart (pyqtgraph) for motor status and sub sensor IMU values.

Performance (all charts share the GUI thread with the polling timer):
- x axis is fixed at [-window, 0] (seconds before now): axis ticks are not regenerated on every redraw,
  only the curve data moves
- only charts visible on screen are redrawn
- data is kept in numpy arrays, only the points inside the window are drawn
- 1 px pen without antialias (thick / antialiased lines are slow in Qt)
- y axis is fixed (no auto range): it changes only by the user (mouse wheel / drag on the axis, right click menu),
  "reset_y" goes back to the default range; a fixed axis also avoids regenerating the y ticks on each redraw
"""
import time

import numpy as np
import pyqtgraph as pg

pg.setConfigOptions(background="w", foreground="k", antialias=False)

MAX_POINTS = 6000  # per series, ~10 min at 10 Hz

COLORS_MOTOR = ("#1565c0", "#ef6c00", "#2e7d32")  # position, velocity, torque
COLORS_XYZ = ("#c62828", "#2e7d32", "#1565c0")  # x, y, z
COLORS_EMG = ("#6a1b9a",)

_T0 = time.monotonic()


def plot_time() -> float:
    """Time stamp of a sample: seconds since the app started."""
    return time.monotonic() - _T0


class TimePlot(pg.PlotWidget):
    """Several series on one chart, x axis = seconds before now.

    Values are stored as received (raw); each series is multiplied by its scale at redraw,
    so the display unit can be changed without losing the history.
    """

    def __init__(self, title: str, names: tuple, colors: tuple, parent=None):
        super().__init__(parent)
        self.setTitle(title, size="9pt")
        self.setMinimumHeight(170)
        self.showGrid(x=True, y=True, alpha=0.3)
        # plain text label: a label with units is re-rendered (SI prefix) on every range change
        self.setLabel("bottom", "giây trước hiện tại")
        self.addLegend(offset=(5, 5), labelTextSize="8pt")
        self.setMouseEnabled(x=False, y=True)
        self.disableAutoRange()
        self._y_default = (-1.0, 1.0)

        # samples in time order: _t[:_len], _v[:_len]
        self._t = np.empty(MAX_POINTS)
        self._v = np.empty((MAX_POINTS, len(names)))
        self._len = 0
        self._scales = np.ones(len(names))
        self._window = None
        self._curves = [self.plot([], [], name=name, pen=pg.mkPen(color, width=1)) for name, color in zip(names, colors)]

    def set_scales(self, scales: tuple, y_label: str, y_range: tuple):
        """scales: display unit per raw value of each series, y_range: default fixed y range in display unit."""
        self._scales = np.asarray(scales, dtype=float)
        self.setLabel("left", y_label)
        self._y_default = y_range
        self.reset_y()

    def reset_y(self):
        """Back to the default fixed y range (also turns off auto range enabled from the menu / "A" button)."""
        self.disableAutoRange(axis="y")
        self.setYRange(*self._y_default, padding=0.02)

    def append(self, t: float, values: tuple):
        if self._len == MAX_POINTS:
            # drop the older half: one copy every MAX_POINTS / 2 samples
            keep = MAX_POINTS // 2
            self._t[:keep] = self._t[self._len - keep : self._len]
            self._v[:keep] = self._v[self._len - keep : self._len]
            self._len = keep
        self._t[self._len] = t
        self._v[self._len] = values
        self._len += 1

    def clear_data(self):
        self._len = 0
        for curve in self._curves:
            curve.setData([], [])

    def redraw(self, now: float, window: float):
        """Redraw only when shown on screen (not hidden tab, not scrolled out of view)."""
        if not self._on_screen():
            return
        if window != self._window:
            self._window = window
            self.setXRange(-window, 0, padding=0)
        t = self._t[: self._len]
        # one point before the window so the line starts at the left edge
        start = max(0, int(np.searchsorted(t, now - window)) - 1)
        x = t[start:] - now
        v = self._v[start : self._len] * self._scales
        for i, curve in enumerate(self._curves):
            curve.setData(x, v[:, i])

    def _on_screen(self) -> bool:
        """False when hidden (other tab) or scrolled out of view in the scroll area.

        visibleRegion() is only valid inside paintEvent, so the rect is clipped by each parent here.
        """
        if not self.isVisible():
            return False
        rect = self.rect()
        widget = self
        while widget.parentWidget() is not None:
            parent = widget.parentWidget()
            # geometry(), not pos(): MotorPanel has a "pos" attribute (position slider)
            rect = rect.translated(widget.geometry().topLeft()).intersected(parent.rect())
            if rect.isEmpty():
                return False
            widget = parent
        return True

    def set_frozen(self, frozen: bool):
        """Frozen: no redraw, mouse can pan / zoom the x axis."""
        self.setMouseEnabled(x=frozen, y=True)
        if not frozen:
            # back to the scrolling window after pan / zoom
            self._window = None
