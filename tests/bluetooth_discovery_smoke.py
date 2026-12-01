"""Exercise Bluetooth discovery and the desktop connection UI without a radio."""
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host" / "bluetooth_remote"))

from PyQt5 import QtCore, QtWidgets
from discovery import spp_channel, target_devices
import remote
from bluetooth_remote_smoke import until
from link import DemoLink


CAR = ("02:00:00:00:00:01", "Rescue-ESP32")
OTHER_CAR = ("02:00:00:00:00:02", "Rescue-ESP32")


class DiscoveryDataTest(unittest.TestCase):
    def test_filters_advertisements_by_device_name_and_adapter(self):
        adapter = "/org/bluez/hci0"
        objects = {}
        def device(identifier, name, **props):
            addr = f"02:00:00:00:00:{identifier:02X}"
            properties = {"Adapter": adapter, "Name": name, "Address": addr, **props}
            path = f"{properties['Adapter']}/dev_{addr.replace(':', '_')}"
            objects[path] = {"org.bluez.Device1": properties}
        device(1, "Rescue-ESP32", RSSI=-72)
        device(2, "Rescue-ESP32", Paired=True)
        device(3, "ESP32-Speaker", RSSI=-10, Alias="Rescue-ESP32")
        device(4, "Rescue-ESP32", RSSI=-10, Adapter="/org/bluez/hci1")
        device(5, "Rescue-ESP32")
        self.assertEqual(target_devices(objects, adapter), [CAR])
        objects.pop("/org/bluez/hci0/dev_02_00_00_00_00_01")
        self.assertEqual(target_devices(objects, adapter), [OTHER_CAR])

    def test_spp_service_and_channel(self):
        record = ('Service Name: ESP32SPP\nService RecHandle: 0x10001\n'
                  'Service Class ID List:\n  "Serial Port" (0x1101)\n'
                  'Protocol Descriptor List:\n  "L2CAP" (0x0100)\n'
                  '  "RFCOMM" (0x0003)\n    Channel: 12\n')
        self.assertEqual(spp_channel(record), 12)
        for bad in (record.replace("0x1101", "0x1105"), record.replace("12", "31"),
                    record.replace("0x0003", "0x0008"), "No records found"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                spp_channel(bad)


class FakeDiscovery(QtCore.QObject):
    progress = QtCore.pyqtSignal(str)
    devices_found = QtCore.pyqtSignal(list)
    endpoint = QtCore.pyqtSignal(str, int)
    failed = QtCore.pyqtSignal(str)

    def __init__(self, parent):
        super().__init__(parent)
        self.started = 0
        self.selected = []
        self.cancelled = False

    def start(self):
        self.started += 1

    def resolve(self, address):
        self.selected.append(address)

    def cancel(self):
        self.cancelled = True


class RemoteDiscoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        self.scans = []
        def new_scan(parent):
            scan = FakeDiscovery(parent)
            self.scans.append(scan)
            return scan
        self.addCleanup(patch.stopall)
        patch.object(remote, "Discovery", side_effect=new_scan).start()
        self.connect = patch.object(remote, "BluetoothLink", side_effect=lambda *_: DemoLink()).start()
        self.window = remote.Remote()
        self.window.show()
        self.addCleanup(self.window.close)
        until(lambda: bool(self.scans) and self.scans[-1].started > 0)
        self.scan = self.scans[-1]

    def test_single_device_connects_on_advertised_channel(self):
        self.scan.devices_found.emit([CAR])
        self.assertEqual(self.scan.selected, [CAR[0]])
        self.scan.endpoint.emit(CAR[0], 14)
        self.connect.assert_called_once_with(CAR[0], 14)
        self.assertFalse(self.window.directions[0].isEnabled())
        until(self.window.directions[0].isEnabled)
        self.assertTrue(self.window.handshake)
        self.assertFalse(self.window.driving)

    def test_multiple_targets_require_selection(self):
        self.scan.devices_found.emit([CAR, OTHER_CAR])
        self.assertEqual(self.scan.selected, [])
        self.connect.assert_not_called()
        self.window.candidates.setCurrentIndex(2)
        self.window.connect_button.click()
        self.assertEqual(self.scan.selected, [OTHER_CAR[0]])
        self.scan.endpoint.emit(OTHER_CAR[0], 6)
        self.connect.assert_called_once_with(OTHER_CAR[0], 6)

    def test_cancel_ignores_late_endpoint(self):
        self.scan.devices_found.emit([CAR])
        self.window.connect_button.click()
        self.assertTrue(self.scan.cancelled)
        self.scan.endpoint.emit(CAR[0], 3)
        self.connect.assert_not_called()
        self.assertIsNone(self.window.link)

    def test_empty_scan_retries_without_connecting(self):
        self.window.retry_scan.setInterval(20)
        self.scan.devices_found.emit([])
        self.connect.assert_not_called()
        until(lambda: sum(scan.started for scan in self.scans) > 1)
        self.connect.assert_not_called()
        self.scans[-1].devices_found.emit([CAR])
        self.assertEqual(self.scans[-1].selected, [CAR[0]])

    def test_switch_to_manual_cancels_pending_retry(self):
        self.scan.devices_found.emit([])
        self.assertTrue(self.window.retry_scan.isActive())
        self.window.mode.setCurrentIndex(self.window.mode.findData("manual"))
        self.assertFalse(self.window.retry_scan.isActive())
        self.assertTrue(self.scan.cancelled)
        self.window.address.setText(OTHER_CAR[0])
        self.window.channel.setValue(7)
        self.window.connect_button.click()
        self.connect.assert_called_once_with(OTHER_CAR[0], 7)

    def test_resolution_failure_shown_without_connection(self):
        self.scan.devices_found.emit([CAR])
        self.scan.failed.emit("SPP 服务不可用")
        self.assertIn("SPP", self.window.connection.text())
        self.connect.assert_not_called()
        self.assertFalse(self.window.directions[0].isEnabled())

    def test_incompatible_peer_never_enables_motion(self):
        peer = DemoLink()
        peer.read = lambda: b"unrelated SPP data"
        self.connect.side_effect = None
        self.connect.return_value = peer
        self.scan.devices_found.emit([CAR])
        self.scan.endpoint.emit(CAR[0], 4)
        self.assertFalse(self.window.directions[0].isEnabled())
        until(lambda: self.window.link is None, timeout=3)
        self.assertFalse(self.window.directions[0].isEnabled())


if __name__ == "__main__":
    unittest.main()
