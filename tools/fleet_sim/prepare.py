"""Build-time only. Fetch the pinned Office scenario and its offline Fuel assets."""
import hashlib
import io
import shutil
import tarfile
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from zipfile import ZipFile

REV = "8635fa8023051be0fe1734a45524928d84e847df"
ARCHIVE = "006695a808347f04604b6b44e8ee2beb416b445ec43c9e9403a363d98787328e"


def fetch(url, digest):
    with urllib.request.urlopen(url, timeout=60) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"unexpected asset digest: {url}")
    return io.BytesIO(data)


def model(line):
    name, version, digest = line.split()
    url = f"https://fuel.gazebosim.org/1.0/OpenRobotics/models/{name}/{version}/{name}.zip"
    with ZipFile(fetch(url, digest)) as archive:
        archive.extractall(Path("/opt/office/models") / name)


def main():
    src = Path("/tmp/office/src")
    url = f"https://codeload.github.com/open-rmf/rmf_demos/tar.gz/{REV}"
    with tarfile.open(fileobj=fetch(url, ARCHIVE), mode="r:gz") as archive:
        archive.extractall("/tmp/office", filter="data")
    root = src.parent / f"rmf_demos-{REV}"
    src.mkdir()
    for package in ("rmf_demos", "rmf_demos_gz", "rmf_demos_maps"):
        shutil.move(root / package, src)
    for path in (src / "rmf_demos_maps/maps").iterdir():
        if path.is_dir() and path.name != "office":
            shutil.rmtree(path)
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(model, Path("models.lock").read_text().splitlines()))


if __name__ == "__main__":
    main()
