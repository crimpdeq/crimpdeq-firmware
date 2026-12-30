#!/usr/bin/env python3
"""End-to-end test of the firmware in QEMU, with a simulated BLE controller, phone, load cell and battery.

    EMULATOR=1 MOCK=1 scripts/build.sh && tests/emulator/client.py [-v] [SCENARIO...]

QEMU is https://github.com/espressif/qemu (set QEMU to its qemu-system-riscv32), and espflash must be
installed. The scenarios run at the same time, each with its own flash in build/.
"""

import os
import queue
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ELF = ROOT / "build/crimpdeq.elf"
QEMU = os.environ.get("QEMU", "qemu-system-riscv32")
VERBOSE = "-v" in sys.argv
HANDLE = 1
DATA, CCCD, CONTROL = 9, 10, 12


def build_flash(name):
    """Creates the 4 MiB flash of a device."""
    flash = ROOT / f"build/flash-{name}.bin"
    flash.unlink(missing_ok=True)
    subprocess.run(
        ["espflash", "save-image", "--chip", "esp32c3", "--flash-size", "4mb", "--merge",
         "--partition-table", str(ROOT.parent / "partitions.csv"), str(ELF), str(flash)],
        check=True, capture_output=True)
    return flash


class Device:
    """The firmware in QEMU. Answers its HCI commands as a controller, and connects as a phone."""

    def __init__(self, flash):
        self.flash = flash
        self.log = []
        self.start()

    def start(self):
        self.qemu = subprocess.Popen(
            [QEMU, "-machine", "esp32c3", "-drive", f"file={self.flash},if=mtd,format=raw",
             # The time follows the executed instructions, 8 ns each, and skips over idle times. It does not
             # depend on the host, and runs faster than real time.
             "-icount", "shift=3,sleep=off", "-display", "none", "-monitor", "none", "-serial", "stdio"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.commands = {}
        self.order = []
        self.att = queue.Queue()
        self.notifications = queue.Queue()
        self.advertising = threading.Event()
        self.disconnected = threading.Event()
        threading.Thread(target=self.read, daemon=True).start()

    def close(self):
        self.qemu.kill()
        self.qemu.wait()

    def restart(self):
        self.close()
        self.start()

    def send(self, *packets):
        if VERBOSE:
            for packet in packets:
                print("  >", packet.hex())
        self.qemu.stdin.write(b"".join(packet.hex().encode() + b"\n" for packet in packets))
        self.qemu.stdin.flush()

    def event(self, code, data):
        self.send(bytes([4, code, len(data)]) + data)

    def read(self):
        for line in self.qemu.stdout:
            line = line.strip()
            if not line.startswith(b"<"):
                self.log.append(line.decode(errors="replace"))
                if b"fatal" in line or VERBOSE:
                    print("  |", self.log[-1])
                continue
            if VERBOSE:
                print("  <", line[1:].decode())
            packet = bytes.fromhex(line[1:].decode())
            if packet[0] == 1:
                self.command(*struct.unpack("<HB", packet[1:4]), packet[4:])
            elif packet[0] == 2:
                self.event(0x13, struct.pack("<BHH", 1, HANDLE, 1))
                length, channel = struct.unpack("<HH", packet[5:9])
                pdu = packet[9:]
                assert length == len(pdu), "L2CAP length"
                if channel == 4 and pdu[0] == 0x1B:
                    assert struct.unpack("<H", pdu[1:3])[0] == DATA
                    self.notifications.put((time.monotonic(), pdu[3:]))
                elif channel == 4:
                    self.att.put(pdu)

    def command(self, opcode, length, data):
        assert length == len(data), "command length"
        self.commands[opcode] = data
        self.order.append(opcode)
        if opcode in (0x0406, 0x2013, 0x2032):
            self.event(0x0F, struct.pack("<BBH", 0, 1, opcode))
            if opcode == 0x0406:
                self.event(0x05, struct.pack("<BHB", 0, HANDLE, 0x16))
                self.disconnected.set()
            return
        extra = {0x2002: struct.pack("<HB", 251, 12), 0x2022: struct.pack("<H", HANDLE)}.get(opcode, b"")
        self.event(0x0E, struct.pack("<BHB", 1, opcode, 0) + extra)
        if opcode == 0x200A and data[0] == 1:
            self.advertising.set()

    # --- Phone ---

    def connect(self):
        assert self.advertising.wait(10), "not advertising"
        self.advertising.clear()
        self.disconnected.clear()
        self.event(0x3E, struct.pack("<BBHBB6sHHHB", 1, 0, HANDLE, 1, 0, b"\1\2\3\4\5\6", 24, 0, 400, 0))
        assert self.request(struct.pack("<BH", 2, 247)) == struct.pack("<BH", 3, 247), "MTU"
        assert self.request(struct.pack("<BHH", 0x12, CCCD, 1)) == b"\x13", "subscribe"

    def attribute(self, *pdus):
        """Sends ATT PDUs right after each other, so the firmware gets them together."""
        packets = [struct.pack("<BHHHH", 2, 0x2000 | HANDLE, len(p) + 4, len(p), 4) + p for p in pdus]
        self.send(*packets)

    def request(self, pdu):
        self.attribute(pdu)
        return self.att.get(timeout=5)

    def control(self, *data):
        assert self.request(struct.pack("<BH", 0x12, CONTROL) + bytes(data)) == b"\x13", "write"

    def receive(self, timeout=5.0):
        """The next notification, as its code and data."""
        _, value = self.notifications.get(timeout=timeout)
        assert value[1] == len(value) - 2, "length byte"
        return value[0], value[2:]

    def ask(self, *data):
        self.control(*data)
        return self.receive()

    def drain(self):
        """Notifications until none comes for a while."""
        found = []
        try:
            while True:
                found.append(self.receive(0.3))
        except queue.Empty:
            return found

    def measure(self, seconds):
        """Samples of a measurement that lasts `seconds` of the emulated time, as (kg, µs)."""
        samples = []

        def add(code, data):
            assert code == 1 and len(data) % 8 == 0
            samples.extend(struct.iter_unpack("<fI", data))

        self.control(0x65)
        while not samples or samples[-1][1] < seconds * 1e6:
            add(*self.receive())
        self.control(0x66)
        for packet in self.drain():
            add(*packet)
        return samples

    def calibration(self):
        """The factor and the points."""
        code, data = self.ask(0x72)
        assert code == 5
        factor = struct.unpack("<f", data)[0]
        self.control(0x76)
        points = []
        while True:
            code, data = self.receive()
            if code == 7:
                return factor, points
            assert code == 6
            points.append(struct.unpack("<ff", data))


def check(name, ok, detail=""):
    print(f"{'ok  ' if ok else 'FAIL'} {name} {detail}")
    check.failed |= not ok


check.failed = False


def expected_load(t):
    """The first pull of the simulated load cell, `t` seconds after it woke up."""
    def smooth(x):
        return x * x * (3 - 2 * x)
    if t < 2:
        return 0
    if t < 3.5:
        return 18 * smooth((t - 2) / 1.5)
    if t < 7.5:
        return 18 - 1.8 * (t - 3.5) / 4
    return 16.2 * (1 - smooth(t - 7.5))


def check_measurement(d, sps, seconds):
    s = d.measure(seconds)
    times = [t for _, t in s]
    gaps = [b - a for a, b in zip(times, times[1:])]
    rate = (len(s) - 1) / (times[-1] - times[0]) * 1e6
    error = max(abs(kg - expected_load(t / 1e6)) for kg, t in s if t < 8.5e6)
    check(f"{sps} SPS", abs(rate / sps - 1) < 0.001 and max(gaps) - min(gaps) < 200 and error < 0.01,
          f"{len(s)} samples, {rate:.1f}/s, gaps {min(gaps)}-{max(gaps)} us, load error {error:.3f} kg")


def protocol(d):
    d.connect()
    check("setup commands", d.order[:2] == [0x0C03, 0x0C01], " ".join(f"{c:04x}" for c in d.order))
    check("advertised name", b"Progressor_7125" in d.commands[0x2008])
    check("address", d.commands[0x2005] == b"r_712\xf5", d.commands[0x2005].hex())
    check("version", d.ask(0x6B) == (0, b"2.0.4"))
    check("identifier", d.ask(0x70) == (0, b"\xaa" * 6))
    _, (soc, charging) = d.ask(0x77)
    code, voltage = d.ask(0x6F)
    voltage = struct.unpack("<I", voltage)[0]
    check("battery", code == 0 and 80 < soc < 100 and not charging and abs(voltage - 3600 - 6 * soc) <= 6,
          f"{soc} % {voltage} mV")
    d.control(0x6E)
    check("shutdown closes the link", d.disconnected.wait(5))
    d.connect()
    check("reconnect", d.ask(0x6B) == (0, b"2.0.4"))


def measurement(d):
    d.connect()
    d.control(0x64)
    check_measurement(d, 175, 9)
    check("idle connection interval", d.commands[0x2013][2:8] == struct.pack("<HHH", 24, 40, 4))


def fast_measurement(d):
    d.connect()
    check("set rate", d.ask(0x75, *struct.pack("<H", 1000)) == (7, struct.pack("<H", 1000)))
    check_measurement(d, 1000, 9)


def settings(d):
    d.connect()
    check("sample rate", d.ask(0x76) == (7, struct.pack("<H", 175)))
    factor, points = d.calibration()
    check("default calibration", abs(factor - 0.109) < 1e-6 and not points, f"{factor}")
    check("set rate", d.ask(0x75, *struct.pack("<H", 330)) == (7, struct.pack("<H", 330)))
    for kg in (0.0, 10.0, 20.0):
        d.control(0x69, *struct.pack("<f", kg))
        d.drain()
    factor, points = d.calibration()
    check("calibration", abs(factor - 0.109) < 1e-5 and [round(p[1]) for p in points] == [0, 10, 20],
          f"{factor} {points}")
    time.sleep(0.5)

    d.restart()
    d.connect()
    check("stored sample rate", d.ask(0x76) == (7, struct.pack("<H", 330)))
    check("stored calibration", d.calibration() == (factor, points))
    check("reset calibration", d.ask(0x74)[0] == 5 and d.calibration()[1] == [])


def back_to_back(d):
    """Packets that arrive before the firmware has answered the one before."""
    d.connect()
    # Writes without a response.
    get_rate, remove_first = (struct.pack("<BH", 0x52, CONTROL) + bytes(c) for c in ([0x76], [0x78, 0]))
    answered = 0
    for _ in range(5):
        d.attribute(struct.pack("<BH", 0x0A, 5), get_rate)
        try:
            answered += d.att.get(timeout=1) == b"\x0b\0\0"
        except queue.Empty:
            pass
        d.drain()
    check("read before a command", answered == 5, f"{answered} of 5 answered")

    for kg in (0.0, 10.0, 20.0):
        d.control(0x69, *struct.pack("<f", kg))
        d.drain()
    d.attribute(remove_first, remove_first)
    codes = [code for code, _ in d.drain()]
    check("two removals", codes == [5, 6, 6, 9, 5, 6, 9], f"answers {codes}")
    # More replies than the response queue holds, then another command.
    for i in range(18):
        d.control(0x69, *struct.pack("<f", i + 1.0))
        d.drain()
    d.attribute(struct.pack("<BHB", 0x52, CONTROL, 0x79), remove_first)
    codes = [code for code, _ in d.drain()]
    check("details, then a removal", codes[25:] == [5] + 18 * [6] + [9] and len(set(codes[:25])) == 1,
          f"answers {codes}")


def run(scenario):
    d = Device(build_flash(scenario.__name__))
    try:
        scenario(d)
    except Exception as e:
        check(scenario.__name__, False, f"stopped: {e!r}")
    finally:
        d.close()
    check(f"{scenario.__name__}: no crash", not any("fatal" in line for line in d.log))


def main():
    names = [a for a in sys.argv[1:] if a != "-v"]
    scenarios = [s for s in (protocol, measurement, fast_measurement, settings, back_to_back) if not names or s.__name__ in names]
    threads = [threading.Thread(target=run, args=[s]) for s in scenarios]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    sys.exit(check.failed)


main()
