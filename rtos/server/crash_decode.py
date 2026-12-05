# turns the robot's "last crash backtrace: 0x400d1234 ... elf abcdef123" line into function names and file:line,
# the same thing pio's monitor does over usb. needs the firmware.elf from the build that's on the robot:
# if the hash doesn't match (rebuilt since flashing), the lines would point at the wrong code, so it says so instead

import glob
import hashlib
import os
import re
import subprocess

RTOS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ELF_PATH = os.path.join(RTOS_DIR, ".pio", "build", "esp32doit-devkit-v1", "firmware.elf")
PREFIX = "last crash backtrace:"


def find_addr2line():
    pattern = os.path.join(os.path.expanduser("~"), ".platformio", "packages", "toolchain-xtensa-esp*",
                           "bin", "xtensa-esp32-elf-addr2line*")
    found = sorted(glob.glob(pattern))
    return found[0] if found else None


def decode(line, elf_path=ELF_PATH, addr2line=None):
    """returns a list of lines to show, or [] if this isnt a backtrace line"""
    if not line.startswith(PREFIX):
        return []

    addrs = re.findall(r"0x[0-9a-fA-F]{8}", line)
    m = re.search(r"elf ([0-9a-fA-F]+)\s*$", line)
    robot_hash = m.group(1).lower() if m else None

    if not os.path.exists(elf_path):
        return [f"  (cant decode: no {elf_path}, build the firmware first)"]
    with open(elf_path, "rb") as f:
        our_hash = hashlib.sha256(f.read()).hexdigest()
    if robot_hash and not our_hash.startswith(robot_hash):
        return [f"  (cant decode: the robot runs build {robot_hash} but firmware.elf here is {our_hash[:len(robot_hash)]}. "
                "rebuilt since flashing? reflash, or check out the code that was flashed)"]

    addr2line = addr2line or find_addr2line()
    if addr2line is None:
        return ["  (cant decode: xtensa addr2line not found in ~/.platformio/packages)"]

    # the top 2 bits of an xtensa return address hold the call size, not part of the address
    fixed = []
    for a in addrs:
        v = int(a, 16)
        if v >= 0x80000000:
            v = (v & 0x3FFFFFFF) | 0x40000000
        fixed.append(f"0x{v:08x}")

    try:
        out = subprocess.run([addr2line, "-pfiaC", "-e", elf_path, *fixed],
                             capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired) as e:
        return [f"  (cant decode: {e})"]

    lines = []
    for raw in out.splitlines():
        raw = raw.strip()
        if not raw:
            continue
        # make paths short: everything from rtos/ on, or the esp-idf component path
        raw = raw.replace("\\", "/")
        raw = re.sub(r"\S*/rtos/", "", raw)
        raw = re.sub(r"\S*/framework-espidf/", "esp-idf/", raw)
        lines.append("  " + raw)
    return lines
