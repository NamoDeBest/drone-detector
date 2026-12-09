"""Read camera settings from the project's private .env (literal KEY=value lines)."""
import os
from pathlib import Path

ENV_FILE = Path(__file__).resolve().with_name(".env")


def camera_setting(key):
    if os.environ.get(key):
        return os.environ[key]
    if ENV_FILE.exists():
        for line in ENV_FILE.read_text().splitlines():
            name, sep, value = line.partition("=")
            if sep and name == key and value:
                return value
    raise SystemExit(f"Set {key} in {ENV_FILE} before starting the camera.")


if __name__ == "__main__":
    print(camera_setting("CAM_IP"))
