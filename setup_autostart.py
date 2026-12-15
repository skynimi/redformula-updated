#!/usr/bin/env python3
"""Enable RedFormula at the next Raspberry Pi boot without starting it now."""
import os
from pathlib import Path
import subprocess
import tempfile


PROJECT = Path(__file__).resolve().parent
UNIT = Path("/etc/systemd/system/f1car.service")


def render_service(project):
    directory = str(project)
    if directory != directory.strip() or any(c in directory for c in "\r\n\\"):
        raise SystemExit("Use a project path without newlines, backslashes or trailing spaces.")
    template = (project / UNIT.name).read_text(encoding="utf-8")
    # WorkingDirectory takes the entire line. Escape literal systemd specifiers.
    lines = template.splitlines()
    index = next(i for i, line in enumerate(lines) if line.startswith("WorkingDirectory="))
    lines[index] = "WorkingDirectory=" + directory.replace("%", "%%")
    return "\n".join(lines) + "\n"


def main():
    if not Path("/run/systemd/system").is_dir():
        raise SystemExit("Run this on the Raspberry Pi running systemd.")
    if os.geteuid() != 0:
        raise SystemExit("Run sudo /usr/bin/python3 setup_autostart.py")
    for name in ("main.py", "emergency_stop.py", "config.py", "controller.py",
                 "control.py", "actuators.py", "pwm.py", "alignment.py", "imu.py", UNIT.name):
        if not (PROJECT / name).is_file():
            raise SystemExit(f"Missing {PROJECT / name}. Use the complete project folder.")
    check = subprocess.run(["/usr/bin/python3", "-I", "-c", "import smbus, evdev"])
    if check.returncode:
        raise SystemExit("Install dependencies with sudo apt install python3-smbus python3-evdev")

    service = render_service(PROJECT)
    if UNIT.is_symlink():
        raise SystemExit(f"{UNIT} is a symlink. Check the existing service before replacing it.")
    if not UNIT.exists() or UNIT.read_text(encoding="utf-8") != service:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8") as tmp:
            tmp.write(service)
            tmp.flush()
            subprocess.run(["install", "-m", "0644", "--backup=numbered", tmp.name, str(UNIT)],
                           check=True)
    subprocess.run(["systemctl", "daemon-reload"], check=True)
    subprocess.run(["systemctl", "enable", UNIT.name], check=True)
    print(f"Enabled {PROJECT / 'main.py'} for the next boot. No drive process was started.")


if __name__ == "__main__":
    main()
