#!/usr/bin/env python3
"""Build the ESP32 sketch and upload it through its authenticated OTA page."""

from __future__ import annotations

import argparse
import base64
import getpass
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request
import uuid
import zipfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FIRMWARE_DIR = ROOT / "Firmware"
CREDENTIALS_FILE = FIRMWARE_DIR / "Credentials.h"
BUILD_DIR = FIRMWARE_DIR / "build"
CACHE_DIR = ROOT / "tools" / ".cache"
CLI_VERSION = "1.6.0"
ESP32_CORE_VERSION = "3.3.5"
ESP32_PACKAGE_INDEX = "https://espressif.github.io/arduino-esp32/package_esp32_index.json"
FQBN = "esp32:esp32:esp32"
LIBRARIES = ("LiquidCrystal_I2C@2.0.0", "PubSubClient@2.8")
OTA_PASSWORD_PLACEHOLDER = "SOSTITUIRE_CON_PASSWORD_LUNGA"


def run(command: list[str], env: dict[str, str]) -> None:
    print("\n> " + subprocess.list2cmdline(command), flush=True)
    subprocess.run(command, cwd=ROOT, env=env, check=True)


def arduino_cli_path() -> Path:
    cli_dir = CACHE_DIR / "arduino-cli"
    cli_exe = cli_dir / "arduino-cli.exe"
    if cli_exe.exists():
        return cli_exe

    cli_dir.mkdir(parents=True, exist_ok=True)
    archive_path = cli_dir / "arduino-cli.zip"
    archive_url = (
        "https://downloads.arduino.cc/arduino-cli/"
        f"arduino-cli_{CLI_VERSION}_Windows_64bit.zip"
    )
    print(f"Scarico Arduino CLI {CLI_VERSION} dal sito ufficiale Arduino...", flush=True)
    urllib.request.urlretrieve(archive_url, archive_path)
    with zipfile.ZipFile(archive_path) as archive:
        member = next(
            (name for name in archive.namelist() if name.lower().endswith("arduino-cli.exe")),
            None,
        )
        if member is None:
            raise RuntimeError("L'archivio Arduino CLI non contiene arduino-cli.exe.")
        cli_exe.write_bytes(archive.read(member))
    archive_path.unlink(missing_ok=True)
    return cli_exe


def arduino_environment() -> tuple[Path, dict[str, str]]:
    cli = arduino_cli_path()
    directories = {
        "ARDUINO_DIRECTORIES_DATA": CACHE_DIR / "arduino-data",
        "ARDUINO_DIRECTORIES_DOWNLOADS": CACHE_DIR / "arduino-downloads",
        "ARDUINO_DIRECTORIES_USER": CACHE_DIR / "arduino-user",
    }
    env = os.environ.copy()
    for variable, directory in directories.items():
        directory.mkdir(parents=True, exist_ok=True)
        env[variable] = str(directory)
    return cli, env


def build_firmware() -> Path:
    if not CREDENTIALS_FILE.is_file():
        raise RuntimeError(
            "Manca Firmware/Credentials.h. Copialo localmente da una copia sicura; "
            "il file non viene incluso negli script né versionato."
        )

    cli, env = arduino_environment()
    run(
        [str(cli), "core", "update-index", "--additional-urls", ESP32_PACKAGE_INDEX],
        env,
    )
    run([str(cli), "lib", "update-index"], env)
    run([str(cli), "core", "install", f"esp32:esp32@{ESP32_CORE_VERSION}"], env)
    for library in LIBRARIES:
        run([str(cli), "lib", "install", library], env)

    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    (BUILD_DIR / ".".join(FQBN.split(":")[:3])).mkdir(parents=True, exist_ok=True)
    run(
        [
            str(cli),
            "compile",
            "--fqbn",
            FQBN,
            "--output-dir",
            str(BUILD_DIR),
            str(FIRMWARE_DIR),
        ],
        env,
    )
    image = BUILD_DIR / "Firmware.ino.bin"
    if not image.is_file():
        raise RuntimeError(f"Build terminata ma immagine non trovata: {image}")
    print(f"Firmware creato: {image} ({image.stat().st_size} byte)")
    return image


def upload_firmware(
    image: Path,
    host: str,
    port: int,
    username: str,
    password: str,
) -> None:
    boundary = "----AwningOTA" + uuid.uuid4().hex
    payload = image.read_bytes()
    filename = image.name
    body = (
        f"--{boundary}\r\n"
        f'Content-Disposition: form-data; name="firmware"; filename="{filename}"\r\n'
        "Content-Type: application/octet-stream\r\n\r\n"
    ).encode("ascii") + payload + f"\r\n--{boundary}--\r\n".encode("ascii")
    credentials = base64.b64encode(f"{username}:{password}".encode("utf-8")).decode("ascii")
    request = urllib.request.Request(
        f"http://{host}:{port}/update",
        data=body,
        method="POST",
        headers={
            "Authorization": f"Basic {credentials}",
            "Content-Type": f"multipart/form-data; boundary={boundary}",
            "Content-Length": str(len(body)),
            "Connection": "close",
        },
    )

    try:
        with urllib.request.urlopen(request, timeout=180) as response:
            message = response.read().decode("utf-8", errors="replace")
            print(f"Risposta ESP32 ({response.status}): {message}")
    except urllib.error.HTTPError as error:
        message = error.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"Upload rifiutato dall'ESP32 ({error.code}): {message}") from error
    except urllib.error.URLError as error:
        raise RuntimeError(f"ESP32 non raggiungibile: {error.reason}") from error


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Compila e carica il firmware ESP32 via OTA web."
    )
    parser.add_argument("ip", nargs="?", help="IP dell'ESP32 (chiesto se omesso)")
    parser.add_argument("--port", type=int, default=80, help="porta OTA web, default 80")
    parser.add_argument("--username", default="admin", help="utente OTA, default admin")
    parser.add_argument("--image", type=Path, help="file .bin già compilato da caricare")
    parser.add_argument(
        "--build-only", action="store_true", help="compila ma non carica sull'ESP32"
    )
    args = parser.parse_args()

    if args.image and args.build_only:
        parser.error("--image e --build-only non possono essere usati insieme")
    if args.image and args.image.suffix.lower() != ".bin":
        parser.error("--image deve indicare un file .bin")

    host = None
    password = None
    if not args.build_only and not args.image:
        ota_source = (FIRMWARE_DIR / "OTAWeb.ino").read_text(encoding="utf-8")
        password_match = re.search(
            r'^\s*static const char\*\s*OTA_WEB_PASSWORD\s*=\s*"([^"]*)";',
            ota_source,
            re.MULTILINE,
        )
        if not password_match or password_match.group(1) == OTA_PASSWORD_PLACEHOLDER:
            parser.error("Sostituisci OTA_WEB_PASSWORD in Firmware/OTAWeb.ino prima del deploy")
        host = args.ip or input("IP dell'ESP32: ").strip()
        if not host:
            parser.error("IP dell'ESP32 obbligatorio")
        password = getpass.getpass("Password OTA: ")
        if not password:
            parser.error("Password OTA obbligatoria")

    try:
        image = args.image.resolve() if args.image else build_firmware()
        if not image.is_file():
            raise RuntimeError(f"File firmware non trovato: {image}")
        if not args.build_only:
            if not args.image and (host is None or password is None):
                raise RuntimeError("Dati di accesso OTA mancanti.")
            if args.image:
                host = args.ip or input("IP dell'ESP32: ").strip()
                if not host:
                    parser.error("IP dell'ESP32 obbligatorio")
                password = getpass.getpass("Password OTA: ")
                if not password:
                    parser.error("Password OTA obbligatoria")
            upload_firmware(image, host, args.port, args.username, password)
    except (OSError, RuntimeError, subprocess.CalledProcessError, zipfile.BadZipFile) as error:
        print(f"ERRORE: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())