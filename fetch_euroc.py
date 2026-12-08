"""Fetch one EuRoC sequence from ETH's archive using verified HTTP ranges.

Avoid downloading the 12 GB parent archive. Python's ZipFile validates the
selected member's CRC while streaming it to the SSD. The downloaded sequence
is still a ZIP; extraction is a separate step after verification.
"""

import io
import json
import shutil
import urllib.request
import zipfile
from pathlib import Path


def main():
    ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl/datasets")
    META = json.loads((ROOT / "eth-machinehall-metadata.json").read_text())
    URL = META["_links"]["content"]["href"]

    class RemoteArchive(io.RawIOBase):
        def __init__(self):
            self.pos = 0
            self.size = META["sizeBytes"]

        def seekable(self):
            return True

        def readable(self):
            return True

        def tell(self):
            return self.pos

        def seek(self, offset, whence=0):
            self.pos = (
                offset if whence == 0 else self.pos + offset if whence == 1 else self.size + offset
            )
            if self.pos < 0:
                raise ValueError("negative seek")
            return self.pos

        def read(self, n=-1):
            if n < 0:
                n = self.size - self.pos
            n = min(n, self.size - self.pos)
            if n <= 0:
                return b""
            req = urllib.request.Request(
                URL, headers={"Range": f"bytes={self.pos}-{self.pos + n - 1}"}
            )
            with urllib.request.urlopen(req, timeout=90) as r:
                if r.status != 206:
                    raise RuntimeError("server did not honor range")
                expected = f"bytes {self.pos}-{self.pos + n - 1}/{self.size}"
                if r.headers.get("Content-Range") != expected:
                    raise RuntimeError("incorrect range")
                data = r.read()
            if len(data) != n:
                raise RuntimeError("short range response")
            self.pos += n
            return data

    with zipfile.ZipFile(RemoteArchive()) as archive:
        matches = [i for i in archive.infolist() if i.filename.endswith("/MH_01_easy.zip")]
        if len(matches) != 1:
            raise RuntimeError([i.filename for i in archive.infolist()])
        info = matches[0]
        print(info.filename, info.file_size, flush=True)
        dest = ROOT / "MH_01_easy.zip"
        partial = dest.with_suffix(".zip.part")
        with archive.open(info) as source, partial.open("wb") as target:
            shutil.copyfileobj(source, target, 16 * 1024 * 1024)
        partial.rename(dest)
        print("CRC verified:", dest, flush=True)


if __name__ == "__main__":
    main()
