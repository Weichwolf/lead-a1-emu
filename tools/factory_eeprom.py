#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Prepare a Lead A1 VM EEPROM from the pinned Nord factory archive."""

import argparse
from binascii import crc_hqx
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path, PurePosixPath
from struct import pack, unpack_from
from tempfile import NamedTemporaryFile
from zipfile import BadZipFile, ZipFile

from references import ROOT, identity, read_bounded


SIZE = 256 * 1024
FACTORY_ARCHIVE = "doc/local/references/factory-restore.nlab"
LAYOUTS = {
    ".nlap": (0x100, 420, 401, 4),
    ".nlas": (0x14A20, 116, 97, 8),
}
MEMBERS = {".nlap": 150, ".nlas": 350, ".nlat": 1}


def record(payload):
    return payload + pack("<H", crc_hqx(payload, 0xFFFF))


def place_sound(image, path, bank, slot, payload):
    base, stride, payload_size, banks = LAYOUTS[path.suffix]
    if bank >= banks or slot >= 50 or len(payload) != payload_size:
        raise ValueError(f"Invalid factory sound geometry: {path}")
    start = base + stride * (bank * 50 + slot)
    name = path.stem.encode("ascii", "replace")[:16].ljust(16, b" ")
    image[start:start + stride] = record(name + b"\0" + payload)


def build_image(archive_bytes):
    image = bytearray(b"\xff" * SIZE)
    image[0:6] = record(pack("<I", 0))  # VM-assigned serial value.
    image[6:12] = record(bytes((0, 0, 0, 3)))  # Format accepted by OS 1.36.
    image[12:18] = record(pack("<I", 1))  # Memory Protect enabled.
    occupied = set()
    counts = dict.fromkeys(MEMBERS, 0)
    with ZipFile(BytesIO(archive_bytes)) as archive:
        for member in archive.infolist():
            path = PurePosixPath(member.filename)
            kind = path.suffix
            data = archive.read(member)
            if (kind not in MEMBERS or len(data) < 26 or data[:4] != b"CBIN"
                    or data[8:12] != kind[1:].encode() or record(data[:-2]) != data):
                raise ValueError(f"Invalid factory record: {path}")
            bank, slot = unpack_from("<HH", data, 12)
            key = (kind, bank, slot)
            if key in occupied:
                raise ValueError(f"Duplicate factory slot: {path}")
            occupied.add(key)
            counts[kind] += 1
            payload = data[24:-2]
            if kind == ".nlat":
                if (bank, slot, len(payload)) != (0, 0, 58):
                    raise ValueError(f"Invalid factory settings record: {path}")
                image[0x40:0x7A] = payload
            else:
                place_sound(image, path, bank, slot, payload)
    if counts != MEMBERS:
        raise ValueError("Incomplete factory archive")
    return image


def save_new_image(data, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(data)
            stream.close()
            path.hardlink_to(temporary)
        finally:
            temporary.unlink()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    options = parser.parse_args()
    manifest = json.loads((ROOT / "reference/nord-support.json").read_text())
    spec = next(item for item in manifest["files"] if item["local"] == FACTORY_ARCHIVE)
    path = options.output.resolve()
    if not any(path.is_relative_to(ROOT / directory) for directory in ("doc/local", "local")):
        parser.error("Save the EEPROM image under doc/local or local")
    try:
        data = read_bounded(options.archive, spec["bytes"])
        identity(data, spec, "Factory archive")
        image = build_image(data)
        save_new_image(image, path)
    except (BadZipFile, OSError, ValueError) as error:
        parser.exit(1, f"EEPROM preparation failed: {error}\n")
    print(f"{path}: {len(image)} bytes, SHA-256 {sha256(image).hexdigest()}")


if __name__ == "__main__":
    main()
