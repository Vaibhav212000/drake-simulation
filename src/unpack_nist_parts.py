"""Step 8: take a board and two pins out of NIST's CAD archive and put them in cad/nist.

  curl -o results/nist.zip https://www.nist.gov/system/files/documents/2020/08/24/STEP_Files.zip      (10 MB)
  ./run.sh python src/unpack_nist_parts.py

I found no licence for these files, so they are not part of this repository.
"""
import hashlib, zipfile
from pathlib import Path

FILES = {"IROS2020_Practice_Base.STEP": "e1ab4eec105dd8db576cbcc68a34461869e3f7e80e5d7c7ec49c26f1cf31ba97",
         "RGOCG16-50_16mm.STEP": "600748d6338810df35fc3a5b7ec8f86053020e563b196fcaef11caf4221b2991",
         "RGOCG8-50_8mm.STEP": "eeb8c3ce0df678955544751cc35245a247fa224cfd9a2deb0d9b348195cf0ac6"}

out = Path("/work/cad/nist"); out.mkdir(parents=True, exist_ok=True)
with zipfile.ZipFile("/work/results/nist.zip") as archive:
    for name, expected in FILES.items():
        data = archive.read(f"STEP_Files/{name}")
        if hashlib.sha256(data).hexdigest() != expected: raise SystemExit(f"{name} is not the file this project was tested with")
        (out / name).write_bytes(data); print("ok", name)
