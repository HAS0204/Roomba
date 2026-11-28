# Filtro del monitor serial: envia cada tecla al instante (sin Enter).
# PlatformIO lo carga desde <proyecto>/monitor/filter_*.py
from platformio.device.monitor.filters.base import DeviceMonitorFilterBase


class Direct(DeviceMonitorFilterBase):
    NAME = "direct"

    def tx(self, text):
        return text
