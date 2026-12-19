"""Offline protocol checks. No serial device or third-party module required."""
import json
import unittest
from functools import reduce
from operator import xor
from pathlib import Path


def frame(payload):
    data = payload.encode("ascii")
    return b"$%s*%02X\n" % (data, reduce(xor, data, 0))


def decode(packet):
    if not packet.startswith(b"$") or not packet.endswith(b"\n"):
        raise ValueError("missing delimiter")
    payload = packet[1:-4].decode("ascii")
    if frame(payload) != packet:
        raise ValueError("checksum or framing error")
    return payload


class Protocol(unittest.TestCase):
    def test_vectors(self):
        self.assertEqual(frame("H"), b"$H*48\n")
        self.assertEqual(frame("C,F"), b"$C,F*29\n")
        self.assertEqual(frame("X"), b"$X*58\n")

    def test_corruption(self):
        for bad in [b"$C,B*29\n", b"$X*58", b"H*48\n", b"$H*00\n"]:
            with self.assertRaises(ValueError):
                decode(bad)

    def test_telemetry(self):
        data = '{"mode":"MANUAL","fd":32.0,"rd":-1,"estop":false}'
        self.assertEqual(json.loads(decode(frame(data)))["fd"], 32)

    def test_pin_contract(self):
        root = Path(__file__).resolve().parents[1] / "firmware"
        body = (root/"RoverBrain/RoverBrain.ino").read_text(encoding="utf8")
        cam = (root/"CamDashboard/CamDashboard.ino").read_text(encoding="utf8")
        for item in ("PIN_UART_RX = 16", "PIN_UART_TX = 17", "LINK_BAUD = 115200"):
            self.assertIn(item, body)
        self.assertIn("linkPort.begin(115200,SERIAL_8N1,13,14)", cam)


if __name__ == "__main__":
    unittest.main()
