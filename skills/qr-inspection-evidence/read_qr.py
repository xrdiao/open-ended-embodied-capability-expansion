"""Decode QR payloads and bind them to the original image bytes."""
import argparse
import hashlib
import io
import json
from importlib.metadata import version
from pathlib import Path

from PIL import Image
import zxingcpp


def read_frame(path: Path) -> dict:
    original = path.read_bytes()
    with Image.open(io.BytesIO(original)) as image:
        grayscale = image.convert("L")
    detections = []
    for barcode in zxingcpp.read_barcodes(
        grayscale,
        formats=zxingcpp.BarcodeFormat.QRCode,
        text_mode=zxingcpp.TextMode.Plain,
    ):
        position = barcode.position
        corners = [
            position.top_left, position.top_right,
            position.bottom_right, position.bottom_left,
        ]
        detections.append({
            "text": barcode.text,
            "payload_hex": barcode.bytes.hex(),
            "corners_xy": [[point.x, point.y] for point in corners],
        })
    return {
        "image": str(path),
        "sha256": hashlib.sha256(original).hexdigest(),
        "size_wh": list(grayscale.size),
        "detections": detections,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("images", type=Path, nargs="+")
    args = parser.parse_args()
    report = {
        "decoder": {"name": "zxing-cpp", "version": version("zxing-cpp")},
        "frames": [read_frame(path) for path in args.images],
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
