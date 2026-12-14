"""Verify native LCD DMA, I2S1 input and RTC timer wake in ESP Emulator."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
import json
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import wave

from scripts.qemu_board_probe import _assemble


_MARKERS = ("BOARD_LCD_DMA", "BOARD_I2S_DMA", "BOARD_I2S_FEATURES", "BOARD_DONE", "BOARD_IO_START",
            "BOARD_LIGHT_TIMER", "BOARD_DEEP_TIMER", "BOARD_DEEP_START")


def _peripherals(api, valid_expander):
    class Board(api.Device):
        def __init__(self):
            super().__init__(None)
            self.registers = {0x10: 0x23 if valid_expander else 0xFF, 0x05: 0xEF, 0x13: 0xFF, 0x03: 0xA5}
            self.pointer = 0
            self.outputs = []
            self.transfers = []

        def claims(self):
            return [api.i2c_claim(0x58, 18, 19), api.spi_claim(12)]

        def i2c(self, transaction):
            if transaction.bus != 1:
                raise ValueError("expander used a different I2C controller")
            if transaction.write:
                self.pointer, *values = transaction.write
                for value in values:
                    if self.pointer != 0x03:
                        raise ValueError("LCD changed an unrelated expander register")
                    self.registers[self.pointer] = value
                    self.outputs.append(value)
                    self.pointer += 1
            response = bytes(self.registers[register] for register in
                             range(self.pointer, self.pointer + transaction.read_len))
            self.pointer += transaction.read_len
            return True, response

        def spi(self, transaction):
            self.transfers.append((bool(self.registers[0x03] & 0x10), transaction.get(3, b"")))

    return Board()


def _write_wav(path):
    frame = struct.Struct("<hh")
    # One full-scale impulse and sixteen quarter-scale samples have equal energy.
    period = b"".join(frame.pack(-32768 if i == 0 else 0, 8192 if i < 8 else -8192) for i in range(16))
    with wave.open(str(path), "wb") as audio:
        audio.setparams((2, 2, 160000, 0, "NONE", "not compressed"))
        audio.writeframes(period * 400)


def _run(emulator, api, directory, image, *, mode):
    timer_mode = mode == "timer_wake"
    valid_expander = mode != "wrong_expander_id"
    with socket.socket() as uart, socket.socket() as cosim:
        uart.bind(("127.0.0.1", 0))
        cosim.bind(("127.0.0.1", 0))
        uart_port, cosim_port = uart.getsockname()[1], cosim.getsockname()[1]
    stimulus = directory / "mic.wav"
    _write_wav(stimulus)
    command = [emulator, "--chip", "esp32", "--firmware", str(image), "--psram-size", "4M",
               "--net", "user,restrict=yes", "--uart-tcp", f"127.0.0.1:{uart_port}",
               "--cosim-tcp", f"127.0.0.1:{cosim_port}", "--i2s-instance", "1",
               "--i2s-wav-in", str(stimulus), "--timeout", "18s"]
    env = dict(os.environ, ESP_EMU_DISABLE_AUTOUPDATES="1", NO_COLOR="1")
    board = _peripherals(api, valid_expander)
    report = {}
    with (directory / "emulator.log").open("wb") as log, subprocess.Popen(
        command, cwd=directory, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
    ) as process:
        try:
            with api.connect(uart_port) as console:
                console.settimeout(14)
                session = api.Session(cosim_port, [board], name="OpenMBot C8 fixture")
                with ThreadPoolExecutor(1) as pool, session.sock:
                    reader = pool.submit(session.run)
                    try:
                        with console.makefile("rb") as uart_lines:
                            for raw in uart_lines:
                                name, _, fields = raw.decode(errors="replace").strip().partition(" ")
                                if name == "BOARD_IO_READY":
                                    console.sendall(b"T" if timer_mode else b"I")
                                elif name in _MARKERS:
                                    report[name] = {key: int(value) for key, value in (pair.split("=") for pair in fields.split())}
                                    if name == "BOARD_DONE":
                                        break
                    finally:
                        with suppress(OSError):
                            session.sock.shutdown(socket.SHUT_RDWR)
                    errors = reader.result(timeout=2)
                    if errors:
                        raise RuntimeError(f"virtual peripherals failed: {errors}")
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)
    report["spi_sizes"] = [len(payload) for _, payload in board.transfers]
    report["expander_outputs"] = board.outputs
    if report.get("BOARD_DONE") != {"failures": int(not valid_expander)}:
        raise RuntimeError(f"board did not complete as expected: {report}")
    if timer_mode:
        if (report.get("BOARD_LIGHT_TIMER") != {"rc": 0, "timer_wake": 1}
                or report.get("BOARD_DEEP_TIMER") != {"timer_wake": 1, "deep_reset": 1, "retained": 1, "ulp_disarmed": 1}
                or board.transfers or board.outputs):
            raise RuntimeError(f"RTC timer wake did not preserve the disarmed state: {report}")
        return report
    mic = report["BOARD_I2S_DMA"]
    if (mic["rc"], mic["rate"], mic["frames"], mic["mismatches"]) != (0, 160000, 256, 0):
        raise RuntimeError(f"I2S capture did not match the synthetic stereo input: {mic}")
    features = report.get("BOARD_I2S_FEATURES")
    energy = 16 * 32768**2
    if features != {"left_peak": 32768, "right_peak": 8192, "left_sum_squares": energy,
                    "right_sum_squares": energy, "left_full_scale": 16, "right_full_scale": 0}:
        raise RuntimeError(f"unexpected I2S features for equal-energy impulse and sustained input: {features}")
    if valid_expander:
        pixels = bytes((i * 29 + 7) & 255 for i in range(33 * 33 * 2))
        expected = [(False, b"\x2a"), (True, b"\x00\x0c\x00\x2c"),
                    (False, b"\x2b"), (True, b"\x00\x05\x00\x25"), (False, b"\x2c"),
                    (True, pixels[:2048]), (True, pixels[2048:-2]), (True, pixels[-2:])]
        if (report["BOARD_LCD_DMA"]["rc"] or board.transfers != expected
                or board.outputs != [0xB5, 0xA5, 0xB5, 0xA5, 0xB5]):
            raise RuntimeError(f"unexpected SPI traffic or expander state: {report}")
    elif report["BOARD_LCD_DMA"]["rc"] != 0x103 or board.transfers or board.outputs:
        raise RuntimeError(f"LCD wrote to an unrecognized expander: {report}")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--emulator", required=True)
    parser.add_argument("--cosim-tools", required=True, type=Path, help="tools directory from ESP Emulator v1.5.0")
    parser.add_argument("--build", required=True, type=Path, help="ESP-IDF build with OPENMBOT_SIM_BOARD_IO=ON")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        emulator = shutil.which(args.emulator)
        if emulator is None or not (args.cosim_tools / "cosim_tcp/__init__.py").is_file():
            raise ValueError("ESP Emulator and its co-simulation tools are required")
        sys.path.insert(0, str(args.cosim_tools.resolve()))
        import cosim_tcp as api

        with TemporaryDirectory(prefix="mbot-board-io-") as name:
            directory = Path(name)
            image = directory / "board.bin"
            image.write_bytes(_assemble(args.build))
            for mode in ("virtual_expander", "wrong_expander_id", "timer_wake"):
                run = directory / mode
                run.mkdir()
                report[mode] = _run(str(Path(emulator).resolve()), api, run, image, mode=mode)
        report["passed"] = True
    except (ImportError, OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
