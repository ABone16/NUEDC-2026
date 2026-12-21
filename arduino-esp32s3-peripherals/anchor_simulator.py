#!/usr/bin/env python3
"""电脑端 UWB 模拟基站。

通过串口向智能门锁发送心跳帧或 0x2001 定位帧，便于在没有真实基站时联调。

安装依赖:
  pip install pyserial PyQt5

示例:
  python anchor_simulator.py
  python anchor_simulator.py COM7 --report position
  python anchor_simulator.py COM7 --report heartbeat

所有帧均为 115200 8N1 原始十六进制字节。
修改下方常量即可改变默认模拟数据。
"""

import argparse
import sys
import struct
import time

import serial
from serial.tools import list_ports


HEADER = b"\xFF\xFF\xFF\xFF"

# Edit these values to change simulated base-station data.
ANCHOR_ID = 0x0000AAA2
TAG_BITS = "0101"
DISTANCE_CM = 25
AZIMUTH_DEG = 18
ELEVATION_DEG = -54
TAG_STATUS = 0x1234
BATCH_SN = 0x0008
RESERVE = b"\x00\x00\x00\x00"
CONFIG_MODE = 1
KALMAN_FLAG = 1
ANCHOR_TYPE = 0x04
VERSION = 0x0102
PROTOCOL_VERSION = 0x0102


class SimState:
    def __init__(self) -> None:
        self.anchor_id = ANCHOR_ID


def tag_bits_to_id(bits: str) -> int:
    cleaned = "".join(ch for ch in bits.strip() if ch in "01")
    if len(cleaned) != 4:
        raise ValueError("Tag bits must be exactly four 0/1 characters, for example 0101")
    return int(cleaned, 2)


def id_to_4bits(value: int) -> str:
    return format(value & 0x0F, "04b")


def xor_bytes(data: bytes) -> int:
    value = 0
    for item in data:
        value ^= item
    return value


def hex_text(data: bytes) -> str:
    return " ".join(f"{byte:02X}" for byte in data)


def build_frame(command: int, seq: int, anchor_id: int, payload: bytes = b"") -> bytes:
    length = 16 + len(payload)
    return HEADER + struct.pack(">HHHHI", length, seq, command, PROTOCOL_VERSION, anchor_id) + payload


def build_position(seq: int, anchor_id: int = ANCHOR_ID) -> bytes:
    payload = struct.pack(
        ">IIhhHH4s",
        tag_bits_to_id(TAG_BITS),
        DISTANCE_CM,
        AZIMUTH_DEG,
        ELEVATION_DEG,
        TAG_STATUS,
        BATCH_SN,
        RESERVE,
    )
    frame = HEADER + struct.pack(">HHHHI", 37, seq, 0x2001, PROTOCOL_VERSION, anchor_id) + payload
    return frame + bytes([xor_bytes(frame)])


def build_heartbeat(seq: int, anchor_id: int = ANCHOR_ID) -> bytes:
    return build_frame(0x2002, seq, anchor_id)


def parse_frames(buffer: bytearray) -> list[bytes]:
    frames = []
    while len(buffer) >= 6:
        if buffer[:4] != HEADER:
            del buffer[0]
            continue

        length = int.from_bytes(buffer[4:6], "big")
        if length < 16 or length > 256:
            del buffer[0]
            continue

        if len(buffer) < length:
            break

        frames.append(bytes(buffer[:length]))
        del buffer[:length]

    return frames


def response_for_request(frame: bytes, state: SimState | None = None) -> bytes | None:
    if state is None:
        state = SimState()

    seq = int.from_bytes(frame[6:8], "big")
    command = int.from_bytes(frame[8:10], "big")
    anchor_id = int.from_bytes(frame[12:16], "big")

    if command == 0x2080:
        return build_frame(0x2081, seq, state.anchor_id)
    if command == 0x2082:
        new_anchor_id = int.from_bytes(frame[16:20], "big") if len(frame) >= 20 else state.anchor_id
        print(f"Anchor ID changed {anchor_id:08X} -> {new_anchor_id:08X} bits={id_to_4bits(new_anchor_id)}")
        state.anchor_id = new_anchor_id
        return build_frame(0x2083, seq, new_anchor_id)
    if command == 0x2088:
        return build_frame(0x2089, seq, state.anchor_id, bytes([CONFIG_MODE]))
    if command == 0x208A:
        mode = frame[16] if len(frame) >= 17 else CONFIG_MODE
        return build_frame(0x208B, seq, state.anchor_id, bytes([mode]))
    if command == 0x2084:
        return build_frame(0x2085, seq, anchor_id, bytes([KALMAN_FLAG]))
    if command == 0x2086:
        flag = frame[16] if len(frame) >= 17 else KALMAN_FLAG
        return build_frame(0x2087, seq, anchor_id, bytes([flag]))
    if command == 0x208C:
        return build_frame(0x208D, seq, anchor_id, bytes([ANCHOR_TYPE]))
    if command == 0x208E:
        return build_frame(0x208F, seq, anchor_id, VERSION.to_bytes(2, "big"))

    return None


class AnchorSimulatorUi:
    def __init__(self) -> None:
        from PyQt5.QtCore import QTimer
        from PyQt5.QtWidgets import (
            QApplication,
            QComboBox,
            QDoubleSpinBox,
            QFormLayout,
            QGridLayout,
            QGroupBox,
            QHBoxLayout,
            QLabel,
            QLineEdit,
            QMainWindow,
            QMessageBox,
            QPushButton,
            QPlainTextEdit,
            QSpinBox,
            QWidget,
        )

        self.QApplication = QApplication
        self.QMessageBox = QMessageBox
        self.app = QApplication(sys.argv)
        self.window = QMainWindow()
        self.window.setWindowTitle("UWB Anchor Simulator")
        self.serial_port: serial.Serial | None = None
        self.rx_buffer = bytearray()
        self.report_seq = 1

        self.port_box = QComboBox()
        self.refresh_button = QPushButton("Refresh")
        self.open_button = QPushButton("Open")
        self.report_box = QComboBox()
        self.report_box.addItems(["none", "heartbeat", "position"])
        self.report_box.setCurrentText("heartbeat")
        self.interval_spin = QDoubleSpinBox()
        self.interval_spin.setRange(0.05, 60.0)
        self.interval_spin.setDecimals(2)
        self.interval_spin.setValue(2.0)
        self.interval_spin.setSuffix(" s")

        self.anchor_id = QLineEdit(f"{ANCHOR_ID:08X}")
        self.anchor_bits = QLineEdit(id_to_4bits(ANCHOR_ID))
        self.anchor_bits.setReadOnly(True)
        self.tag_id = QLineEdit(TAG_BITS)
        self.distance = QSpinBox()
        self.distance.setRange(0, 1_000_000)
        self.distance.setValue(DISTANCE_CM)
        self.azimuth = QSpinBox()
        self.azimuth.setRange(-180, 180)
        self.azimuth.setValue(AZIMUTH_DEG)
        self.elevation = QSpinBox()
        self.elevation.setRange(-90, 90)
        self.elevation.setValue(ELEVATION_DEG)
        self.config_mode = QComboBox()
        self.config_mode.addItems(["0", "1"])
        self.config_mode.setCurrentText(str(CONFIG_MODE))
        self.kalman_flag = QComboBox()
        self.kalman_flag.addItems(["0", "1"])
        self.kalman_flag.setCurrentText(str(KALMAN_FLAG))
        self.anchor_type = QComboBox()
        self.anchor_type.addItems(["1", "2", "4"])
        self.anchor_type.setCurrentText(str(ANCHOR_TYPE))
        self.version = QLineEdit(f"{VERSION:04X}")

        self.send_heartbeat_button = QPushButton("Send Heartbeat")
        self.send_position_button = QPushButton("Send Position")
        self.clear_button = QPushButton("Clear Log")
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)

        top_layout = QHBoxLayout()
        top_layout.addWidget(QLabel("Port"))
        top_layout.addWidget(self.port_box, 1)
        top_layout.addWidget(self.refresh_button)
        top_layout.addWidget(self.open_button)

        report_layout = QHBoxLayout()
        report_layout.addWidget(QLabel("Auto report"))
        report_layout.addWidget(self.report_box)
        report_layout.addWidget(QLabel("Interval"))
        report_layout.addWidget(self.interval_spin)
        report_layout.addWidget(self.send_heartbeat_button)
        report_layout.addWidget(self.send_position_button)
        report_layout.addWidget(self.clear_button)

        form = QFormLayout()
        form.addRow("Anchor ID HEX", self.anchor_id)
        form.addRow("Anchor ID Bits", self.anchor_bits)
        form.addRow("Tag ID Bits", self.tag_id)
        form.addRow("Distance cm", self.distance)
        form.addRow("Azimuth deg", self.azimuth)
        form.addRow("Elevation deg", self.elevation)
        form.addRow("Config Mode", self.config_mode)
        form.addRow("Kalman Flag", self.kalman_flag)
        form.addRow("Anchor Type", self.anchor_type)
        form.addRow("Version HEX", self.version)
        data_group = QGroupBox("Simulated Data")
        data_group.setLayout(form)

        layout = QGridLayout()
        layout.addLayout(top_layout, 0, 0)
        layout.addLayout(report_layout, 1, 0)
        layout.addWidget(data_group, 2, 0)
        layout.addWidget(self.log, 3, 0)

        root = QWidget()
        root.setLayout(layout)
        self.window.setCentralWidget(root)
        self.window.resize(900, 640)

        self.poll_timer = QTimer()
        self.poll_timer.setInterval(20)
        self.poll_timer.timeout.connect(self.poll_serial)
        self.report_timer = QTimer()
        self.report_timer.timeout.connect(self.send_auto_report)

        self.refresh_button.clicked.connect(self.refresh_ports)
        self.open_button.clicked.connect(self.toggle_port)
        self.anchor_id.textChanged.connect(self.update_anchor_bits)
        self.send_heartbeat_button.clicked.connect(self.send_heartbeat)
        self.send_position_button.clicked.connect(self.send_position)
        self.clear_button.clicked.connect(self.log.clear)
        self.report_box.currentTextChanged.connect(self.update_report_timer)
        self.interval_spin.valueChanged.connect(self.update_report_timer)

        self.refresh_ports()

    def run(self) -> int:
        self.window.show()
        return self.app.exec_()

    def refresh_ports(self) -> None:
        current = self.port_box.currentText()
        self.port_box.clear()
        ports = [port.device for port in list_ports.comports()]
        self.port_box.addItems(ports)
        if current in ports:
            self.port_box.setCurrentText(current)

    def append_log(self, text: str) -> None:
        self.log.appendPlainText(text)

    def parse_hex_field(self, field, default: int = 0) -> int:
        text = field.text().strip().replace("0x", "")
        return int(text, 16) if text else default

    def current_anchor_id(self) -> int:
        return self.parse_hex_field(self.anchor_id, ANCHOR_ID)

    def update_anchor_bits(self) -> None:
        try:
            self.anchor_bits.setText(id_to_4bits(self.current_anchor_id()))
        except ValueError:
            self.anchor_bits.setText("????")

    def current_tag_id(self) -> int:
        return tag_bits_to_id(self.tag_id.text())

    def current_version(self) -> int:
        return self.parse_hex_field(self.version, VERSION)

    def toggle_port(self) -> None:
        if self.serial_port and self.serial_port.is_open:
            self.report_timer.stop()
            self.poll_timer.stop()
            self.serial_port.close()
            self.serial_port = None
            self.open_button.setText("Open")
            self.append_log("Closed port")
            return

        port = self.port_box.currentText().strip()
        if not port:
            self.QMessageBox.warning(self.window, "No port", "Select a serial port first.")
            return

        try:
            self.serial_port = serial.Serial(port, 115200, timeout=0)
        except serial.SerialException as exc:
            self.QMessageBox.critical(self.window, "Open failed", str(exc))
            return

        self.open_button.setText("Close")
        self.append_log(f"Opened {port} at 115200 baud")
        self.poll_timer.start()
        self.update_report_timer()

    def update_report_timer(self) -> None:
        if not self.serial_port or not self.serial_port.is_open or self.report_box.currentText() == "none":
            self.report_timer.stop()
            return
        self.report_timer.start(int(self.interval_spin.value() * 1000))

    def write_frame(self, frame: bytes) -> None:
        if not self.serial_port or not self.serial_port.is_open:
            self.append_log("Port is not open")
            return
        self.serial_port.write(frame)
        self.append_log(f"TX {hex_text(frame)}")

    def make_frame(self, command: int, seq: int, anchor_id: int, payload: bytes = b"") -> bytes:
        length = 16 + len(payload)
        return HEADER + struct.pack(">HHHHI", length, seq, command, self.current_version(), anchor_id) + payload

    def make_position(self) -> bytes:
        payload = struct.pack(
            ">IIhhHH4s",
            self.current_tag_id(),
            self.distance.value(),
            self.azimuth.value(),
            self.elevation.value(),
            TAG_STATUS,
            BATCH_SN,
            RESERVE,
        )
        frame = HEADER + struct.pack(">HHHHI", 37, self.report_seq, 0x2001, self.current_version(), self.current_anchor_id()) + payload
        return frame + bytes([xor_bytes(frame)])

    def make_heartbeat(self) -> bytes:
        return self.make_frame(0x2002, self.report_seq, self.current_anchor_id())

    def advance_seq(self) -> None:
        self.report_seq = (self.report_seq + 1) & 0xFFFF

    def send_heartbeat(self) -> None:
        self.write_frame(self.make_heartbeat())
        self.advance_seq()

    def send_position(self) -> None:
        try:
            frame = self.make_position()
        except ValueError as exc:
            self.QMessageBox.warning(self.window, "Invalid Tag ID", str(exc))
            return
        self.write_frame(frame)
        self.advance_seq()

    def send_auto_report(self) -> None:
        if self.report_box.currentText() == "heartbeat":
            self.send_heartbeat()
        elif self.report_box.currentText() == "position":
            self.send_position()

    def response_for_request(self, frame: bytes) -> bytes | None:
        seq = int.from_bytes(frame[6:8], "big")
        command = int.from_bytes(frame[8:10], "big")
        anchor_id = int.from_bytes(frame[12:16], "big")

        if command == 0x2080:
            return self.make_frame(0x2081, seq, self.current_anchor_id())
        if command == 0x2082:
            old_anchor_id = anchor_id
            new_anchor_id = int.from_bytes(frame[16:20], "big") if len(frame) >= 20 else self.current_anchor_id()
            self.anchor_id.setText(f"{new_anchor_id:08X}")
            self.append_log(f"Anchor ID changed {old_anchor_id:08X} -> {new_anchor_id:08X} bits={id_to_4bits(new_anchor_id)}")
            return self.make_frame(0x2083, seq, new_anchor_id)
        if command == 0x2088:
            return self.make_frame(0x2089, seq, self.current_anchor_id(), bytes([int(self.config_mode.currentText())]))
        if command == 0x208A:
            mode = frame[16] if len(frame) >= 17 else int(self.config_mode.currentText())
            self.config_mode.setCurrentText(str(mode))
            return self.make_frame(0x208B, seq, self.current_anchor_id(), bytes([mode]))
        if command == 0x2084:
            return self.make_frame(0x2085, seq, anchor_id, bytes([int(self.kalman_flag.currentText())]))
        if command == 0x2086:
            flag = frame[16] if len(frame) >= 17 else int(self.kalman_flag.currentText())
            self.kalman_flag.setCurrentText(str(flag))
            return self.make_frame(0x2087, seq, anchor_id, bytes([flag]))
        if command == 0x208C:
            return self.make_frame(0x208D, seq, anchor_id, bytes([int(self.anchor_type.currentText())]))
        if command == 0x208E:
            return self.make_frame(0x208F, seq, anchor_id, self.current_version().to_bytes(2, "big"))
        return None

    def poll_serial(self) -> None:
        if not self.serial_port or not self.serial_port.is_open:
            return
        data = self.serial_port.read(256)
        if not data:
            return
        self.rx_buffer.extend(data)
        for frame in parse_frames(self.rx_buffer):
            self.append_log(f"RX {hex_text(frame)}")
            response = self.response_for_request(frame)
            if response is not None:
                self.write_frame(response)


def main() -> None:
    parser = argparse.ArgumentParser(description="Simulate UWB anchor serial protocol")
    parser.add_argument("port", nargs="?", help="Serial port, for example COM7 or /dev/ttyUSB0. Omit to open PyQt UI.")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--report", choices=("none", "heartbeat", "position"), default="heartbeat")
    parser.add_argument("--interval", type=float, default=2.0, help="active report interval in seconds")
    args = parser.parse_args()

    if not args.port:
        try:
            ui = AnchorSimulatorUi()
        except ImportError as exc:
            print(f"PyQt UI dependency missing: {exc}")
            print("Install with: pip install PyQt5 pyserial")
            raise SystemExit(1)
        raise SystemExit(ui.run())

    rx_buffer = bytearray()
    state = SimState()
    report_seq = 1
    next_report = time.monotonic() + args.interval

    with serial.Serial(args.port, args.baud, timeout=0.02) as ser:
        print(f"Opened {ser.port} at {args.baud} baud")

        while True:
            data = ser.read(256)
            if data:
                rx_buffer.extend(data)
                for frame in parse_frames(rx_buffer):
                    print(f"RX {hex_text(frame)}")
                    response = response_for_request(frame, state)
                    if response is not None:
                        ser.write(response)
                        print(f"TX {hex_text(response)}")

            now = time.monotonic()
            if args.report != "none" and now >= next_report:
                if args.report == "position":
                    frame = build_position(report_seq, state.anchor_id)
                else:
                    frame = build_heartbeat(report_seq, state.anchor_id)
                report_seq = (report_seq + 1) & 0xFFFF
                ser.write(frame)
                print(f"TX {hex_text(frame)}")
                next_report = now + args.interval


if __name__ == "__main__":
    main()
