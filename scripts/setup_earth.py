"""Install the pinned Cesium UE plugin into this project; no accounts or flights."""
import hashlib
import json
from pathlib import Path
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    lock = json.loads((ROOT / "configs/sim/earth/cesium.lock.json").read_text())
    destination = ROOT / lock["destination"]
    descriptor = destination / "CesiumForUnreal/CesiumForUnreal.uplugin"
    if descriptor.exists():
        version = json.loads(descriptor.read_text())["VersionName"]
        if version != lock["version"]:
            raise RuntimeError(f"Existing Cesium {version}; refusing to overwrite it with {lock['version']}")
        print(f"Cesium {version} already installed")
        return
    archive = ROOT / "assets/generated/ue/dependencies" / lock["url"].rsplit("/", 1)[1]
    archive.parent.mkdir(parents=True, exist_ok=True)
    if not archive.exists() or archive.stat().st_size != lock["archive_bytes"]:
        print("Downloading the pinned Cesium plugin (~1.26 GB)", flush=True)
        urllib.request.urlretrieve(lock["url"], archive)
    digest = hashlib.sha256()
    with archive.open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024), b""):
            digest.update(block)
    if digest.hexdigest() != lock["sha256"]:
        raise RuntimeError("Cesium archive checksum mismatch; not installing")
    destination.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(archive) as package:
        for entry in package.infolist():
            target = (destination / entry.filename).resolve()
            if not target.is_relative_to(destination.resolve()):
                raise ValueError("Archive contains a path outside the plugin folder")
        package.extractall(destination)
    print("Cesium installed; build the globe with scripts\\ue_earth.bat")


if __name__ == "__main__":
    main()
