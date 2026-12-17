"""
Telemetry Dashboard Widgets

Custom PyQt6 widgets for visualizing robot telemetry data.
"""

from .compass import CompassWidget
from .heading_graph import HeadingGraphWidget
from .ir_sensors import IRSensorWidget
from .log_analysis import LogAnalysisWidget
from .motor_output import MotorOutputWidget
from .orientation import OrientationWidget
from .pid_tuning import PIDTuningWidget
from .status_panel import StatusPanelWidget
from .thread_stats import ThreadStatsWidget
from .variance_display import VarianceDisplayWidget
from .yaw_rate import YawRateWidget

__all__ = [
    'CompassWidget',
    'HeadingGraphWidget',
    'IRSensorWidget',
    'MotorOutputWidget',
    'YawRateWidget',
    'OrientationWidget',
    'StatusPanelWidget',
    'ThreadStatsWidget',
    'LogAnalysisWidget',
    'VarianceDisplayWidget',
    'PIDTuningWidget',
]
