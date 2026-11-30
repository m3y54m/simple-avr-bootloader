"""Hardware-free bootloader tests: the real firmware images run in simavr (see avr_sim_harness.c).

The simulated UART is connected to the real host-side code (`avr_sup.uploader`), so these tests
cover the whole update path: user app -> watchdog reset -> bootloader -> SUP protocol -> flash
writes -> new app.

Prerequisites (all provided by `mise run test-sim`):
  - the firmware images in build/            (`mise run build`)
  - the harness in build-sim/                (`mise run build-sim`)
Without them the tests are skipped, unless AVR_SIM_REQUIRED=1 (used in CI), which makes it an error.
"""

import json
import os
import queue
import subprocess
import threading
from dataclasses import dataclass
from pathlib import Path
from unittest import mock

import pytest

from avr_sup import uploader

ROOT = Path(__file__).resolve().parents[2]
EXE = ".exe" if os.name == "nt" else ""
HARNESS = Path(os.environ.get("AVR_SIM_HARNESS", ROOT / "build-sim" / f"avr_sim_harness{EXE}"))
BUILD = Path(os.environ.get("AVR_FIRMWARE_DIR", ROOT / "build"))

BOOT_START = 0x7800
MAX_APP_SIZE = BOOT_START  # MAX_USER_APP_SIZE in the bootloader
PAGE = 128


@dataclass
class Firmware:
    bootloader_hex: Path
    app_hex: Path
    bootloader: bytes
    app: bytes
    blinky: bytes


@pytest.fixture(scope="session")
def firmware():
    needed = {
        "harness (mise run build-sim)": HARNESS,
        "bootloader.hex (mise run build)": BUILD / "firmware" / "bootloader.hex",
        "bootloader.bin": BUILD / "firmware" / "bootloader.bin",
        "app.hex": BUILD / "firmware" / "app.hex",
        "app.bin": BUILD / "firmware" / "app.bin",
        "blinky.bin": BUILD / "tutorials" / "01-blinky" / "blinky.bin",
    }
    missing = [name for name, path in needed.items() if not path.exists()]
    if missing:
        message = f"simulation prerequisites missing: {', '.join(missing)}"
        if os.environ.get("AVR_SIM_REQUIRED") == "1":
            pytest.fail(message)
        pytest.skip(message)
    fw = BUILD / "firmware"
    return Firmware(
        bootloader_hex=fw / "bootloader.hex",
        app_hex=fw / "app.hex",
        bootloader=(fw / "bootloader.bin").read_bytes(),
        app=(fw / "app.bin").read_bytes(),
        blinky=(BUILD / "tutorials" / "01-blinky" / "blinky.bin").read_bytes(),
    )


class PipeSerial:
    """Minimal pyserial-like object over the harness's stdin/stdout, as used by avr_sup.uploader."""

    def __init__(self, sim):
        self._sim = sim

    def write(self, data):
        self._sim.proc.stdin.write(data)

    def flush(self):
        self._sim.proc.stdin.flush()

    def read(self, size=1):
        try:
            return bytes([self._sim.rx.get(timeout=0.01)])
        except queue.Empty:
            return b""

    def close(self):
        pass  # the simulation outlives a single upload; Simulation.finish() ends it


@dataclass
class Result:
    report: dict
    flash: bytes
    log: str

    @property
    def phases(self):
        return self.report["phases"]

    @property
    def regions(self):
        return [p["region"] for p in self.phases]

    @property
    def crashed(self):
        return self.report["crashed"]


class Simulation:
    def __init__(self, tmp_path, fw, idle_ms, corrupt_rx_byte):
        self.fw = fw
        self.report_path = tmp_path / "report.json"
        self.dump_path = tmp_path / "flash.bin"
        self.log_path = tmp_path / "harness.log"
        args = [
            str(HARNESS),
            "--report", str(self.report_path),
            "--flash-dump", str(self.dump_path),
            "--idle-ms", str(idle_ms),
        ]  # fmt: skip
        if corrupt_rx_byte is not None:
            args += ["--corrupt-rx-byte", str(corrupt_rx_byte)]
        args += [str(fw.bootloader_hex), str(fw.app_hex)]
        self._log = open(self.log_path, "wb")
        self.proc = subprocess.Popen(
            args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self._log
        )
        self.rx = queue.Queue()
        self.serial = PipeSerial(self)
        threading.Thread(target=self._pump_uart, daemon=True).start()

    def _pump_uart(self):
        while chunk := self.proc.stdout.read1(4096):
            for byte in chunk:
                self.rx.put(byte)

    def upload(self, image: bytes) -> bool:
        """Upload an image with the real uploader code; returns its success flag."""
        with mock.patch.object(uploader, "open_serial", lambda *args, **kwargs: self.serial):
            return uploader.upload_firmware("simulated", 57600, image)

    def finish(self) -> Result:
        try:
            self.proc.stdin.close()  # EOF tells the harness to run its idle time and exit
        except OSError:
            pass
        try:
            self.proc.wait(timeout=120)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            pytest.fail("simulation did not finish")
        self._log.close()
        assert self.proc.returncode == 0, self.log_path.read_text(errors="replace")
        return Result(
            report=json.loads(self.report_path.read_text()),
            flash=self.dump_path.read_bytes(),
            log=self.log_path.read_text(errors="replace"),
        )

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()


@pytest.fixture
def start_sim(tmp_path, firmware):
    sims = []

    def start(idle_ms=1500, corrupt_rx_byte=None):
        sim = Simulation(tmp_path, firmware, idle_ms, corrupt_rx_byte)
        sims.append(sim)
        return sim

    yield start
    for sim in sims:
        sim.kill()


def page_end(size):
    return -(-size // PAGE) * PAGE


def assert_bootloader_intact(result, fw):
    start = BOOT_START
    assert result.flash[start : start + len(fw.bootloader)] == fw.bootloader


def assert_installed(result, image):
    """The image is at 0x0000 and the rest of its last page is erased (0xFF)."""
    assert result.flash[: len(image)] == image
    assert set(result.flash[len(image) : page_end(len(image))]) <= {0xFF}


def test_boots_into_application_without_update_request(start_sim, firmware):
    result = start_sim(idle_ms=3000).finish()

    assert result.regions == ["bootloader", "application"]
    assert result.phases[1]["led_toggles"] >= 3  # the sample app blinks its LED
    assert result.flash[: len(firmware.app)] == firmware.app
    assert_bootloader_intact(result, firmware)
    assert not result.crashed


def test_update_replaces_application(start_sim, firmware):
    sim = start_sim(idle_ms=1500)
    assert sim.upload(firmware.blinky)
    result = sim.finish()

    # app -> (CMD_FW_UPDATE, watchdog reset) -> bootloader -> new app
    assert result.regions == ["bootloader", "application", "bootloader", "application"]
    assert_installed(result, firmware.blinky)
    # pages the new image does not cover still hold the old application
    assert result.flash[256 : len(firmware.app)] == firmware.app[256:]
    assert_bootloader_intact(result, firmware)
    # the new firmware runs: blinky toggles the LED every 100 ms, the old app did not
    assert 95 <= result.phases[3]["led_half_period_ms"] <= 105
    assert result.phases[1]["led_half_period_ms"] > 300
    assert not result.crashed


@pytest.mark.parametrize("size", [1, 2, 127, 128, 129, 255, 256, 1000])
def test_image_sizes_around_page_boundaries(start_sim, firmware, size):
    image = bytes(
        (i * 37 + 11) % 251 for i in range(size)
    )  # no 0xFF bytes: padding stays distinguishable
    sim = start_sim(idle_ms=100)
    assert sim.upload(image)
    result = sim.finish()

    assert_installed(result, image)
    assert_bootloader_intact(result, firmware)


def test_updated_application_can_be_updated_again(start_sim, firmware):
    sim = start_sim(idle_ms=1000)
    assert sim.upload(firmware.app)  # reinstall the update-capable application
    assert sim.upload(firmware.blinky)
    result = sim.finish()

    assert result.regions == ["bootloader", "application"] * 3
    assert_installed(result, firmware.blinky)
    assert_bootloader_intact(result, firmware)


def test_largest_image_is_accepted(start_sim, firmware):
    image = bytes((i * 13 + 5) % 251 for i in range(MAX_APP_SIZE))
    sim = start_sim(idle_ms=100)
    assert sim.upload(image)
    result = sim.finish()

    assert result.flash[:MAX_APP_SIZE] == image
    assert_bootloader_intact(result, firmware)  # the update must never touch the boot section


def test_oversized_image_is_rejected(start_sim, firmware):
    sim = start_sim(idle_ms=500)
    assert not sim.upload(bytes(MAX_APP_SIZE + 1))
    result = sim.finish()

    # the bootloader NACKs the size, enters its error state and never starts an application
    assert result.regions == ["bootloader", "application", "bootloader"]
    assert result.flash[: len(firmware.app)] == firmware.app  # flash untouched
    assert_bootloader_intact(result, firmware)


def test_corrupted_frame_is_rejected_and_retried(start_sim, firmware):
    # Host byte 30 lies in the payload of the first data frame (bytes 0-4 CMD, 5-11 size, 12+ data).
    sim = start_sim(idle_ms=1000, corrupt_rx_byte=30)
    assert sim.upload(firmware.blinky)  # the uploader times out and resends the frame
    result = sim.finish()

    assert "corrupted host byte #30" in result.log
    assert_installed(result, firmware.blinky)
    assert result.regions[-1] == "application"
