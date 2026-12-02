"""Compile and upload the firmware to the rig's Arduino Nano (ATmega328P, new bootloader).

    python tools/upload.py [--port COM6] [--cli path/to/arduino-cli] [--old-bootloader]

Close the dashboard first: only one program can hold the COM port. Uploading resets the
board; the motor stays energised while it reboots (ENA floats = enabled).
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

from serial.tools import list_ports

FQBN = "arduino:avr:nano:cpu=atmega328"
FQBN_OLD = "arduino:avr:nano:cpu=atmega328old"
SKETCH = Path(__file__).resolve().parent.parent / "dyneema_rig"
# USB-serial bridges found on Nanos and clones: CH340, FTDI FT232, Arduino (16U2).
BRIDGE_VIDS = {0x1A86, 0x0403, 0x2341}


def find_cli(explicit: str | None) -> str:
    if explicit:
        return explicit
    on_path = shutil.which("arduino-cli")
    if on_path:
        return on_path
    ide = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs/arduino-ide/resources/app/lib/backend/resources/arduino-cli.exe"
    if ide.exists():
        return str(ide)
    sys.exit("arduino-cli not found: install it, or pass --cli")


def find_port(explicit: str | None) -> str:
    if explicit:
        return explicit
    ports = [p.device for p in list_ports.comports() if p.vid in BRIDGE_VIDS]
    if len(ports) == 1:
        return ports[0]
    if not ports:
        sys.exit("no Nano found: check the USB cable, or pass --port")
    sys.exit(f"several candidate ports {ports}: pass --port")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="board COM port (default: auto-detect)")
    ap.add_argument("--cli", help="path to arduino-cli (default: PATH or Arduino IDE 2 install)")
    ap.add_argument("--old-bootloader", action="store_true",
                    help="upload at 57600 baud for a Nano with the pre-2018 bootloader (not recommended: "
                         "its watchdog handling makes the firmware's watchdog reset loop forever)")
    args = ap.parse_args()
    cli = find_cli(args.cli)
    fqbn = FQBN_OLD if args.old_bootloader else FQBN

    print("compiling…", flush=True)
    r = subprocess.run([cli, "compile", "--fqbn", fqbn, str(SKETCH)], capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(r.stdout + r.stderr)
    print("\n".join(l for l in r.stdout.splitlines() if l.startswith(("Sketch uses", "Global variables"))))

    port = find_port(args.port)
    print(f"uploading to {port}…", flush=True)
    r = subprocess.run([cli, "upload", "--fqbn", fqbn, "-p", port, str(SKETCH)], capture_output=True, text=True)
    if r.returncode != 0:
        out = r.stdout + r.stderr
        hint = ""
        if "not in sync" in out or "resp=0x" in out:
            hint = ("\nThe board did not answer the bootloader. Close the dashboard / serial monitor, "
                    "or try --old-bootloader if this Nano has never been reflashed.")
        sys.exit(out + hint)
    print("upload complete")


if __name__ == "__main__":
    main()
