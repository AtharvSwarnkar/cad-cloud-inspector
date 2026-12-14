"""Download Stanford Bunny reference mesh and original scans for local use."""
import hashlib
from pathlib import Path
import tarfile
import requests

ROOT = Path(__file__).resolve().parent / "data" / "stanford_bunny"
URL = "https://graphics.stanford.edu/pub/3Dscanrep/bunny.tar.gz"
SHA256 = "a5720bd96d158df403d153381b8411a727a1d73cff2f33dc9b212d6f75455b84"


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    archive = ROOT / "bunny.tar.gz"
    if not archive.exists():
        partial = archive.with_suffix(".gz.partial")
        with requests.get(URL, stream=True, timeout=60) as response:
            response.raise_for_status()
            with partial.open("wb") as output:
                for block in response.iter_content(1024 * 1024):
                    output.write(block)
        if hashlib.file_digest(partial.open("rb"), "sha256").hexdigest() != SHA256:
            raise ValueError("Dataset checksum mismatch")
        partial.replace(archive)
    if hashlib.file_digest(archive.open("rb"), "sha256").hexdigest() != SHA256:
        raise ValueError("Existing dataset checksum mismatch")
    with tarfile.open(archive) as dataset:
        for entry in dataset.getmembers():
            if not (ROOT / entry.name).resolve().is_relative_to(ROOT.resolve()) or entry.issym() or entry.islnk():
                raise ValueError("Unsafe archive member")
        dataset.extractall(ROOT, filter="data")
    (ROOT / "DATASET_INFO.txt").write_text(
        "Stanford Bunny, Stanford 3D Scanning Repository\n"
        "Source and usage terms: https://graphics.stanford.edu/data/3Dscanrep/\n"
        "Reference: bunny/reconstruction/bun_zipper.ply\n"
        "Original partial scans: bunny/data/*.ply\n"
        "Original coordinates are in metres; choose m input units.\n"
        "bun.conf contains original scan poses. The raw scans and reference need alignment.\n"
        "This is a scanned-object mesh reference, not a native engineering CAD design.\n"
        "These data are downloaded locally and excluded from the Git repository.\n")
    print(ROOT)


if __name__ == "__main__":
    main()
