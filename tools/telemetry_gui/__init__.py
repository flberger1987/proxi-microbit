"""
Telemetry GUI Module for Kosmos Proxi Robot

Provides a PyQt6-based dashboard for visualizing robot telemetry data.
"""

from .ble_bridge import BLEReceiver
from .dashboard import TelemetryDashboard

__all__ = ['TelemetryDashboard', 'BLEReceiver']
