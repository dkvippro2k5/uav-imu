"""Download 8 NeuroBEM flight segments (clean signals) into data/clean/ via HTTP Range (not the whole 657 MB zip).

    python -m src.data_generator.download_clean          # download missing files
    python -m src.data_generator.download_clean --list   # print the list only
Data: Bauersfeld et al., NeuroBEM (RSS 2021), https://rpg.ifi.uzh.ch/NeuroBEM.html
"""
import argparse
import io
import sys
import time
import urllib.error
import urllib.request
import zipfile

from .paths import CLEAN

URL = "https://download.ifi.uzh.ch/rpg/NeuroBEM/processed_data.zip"
OUT = CLEAN

TUNE = [
    "2021-02-03-13-53-04_seg_2",  # circle
    "2021-02-03-16-10-37_seg_3",  # linear oscillation
    "2021-02-05-14-24-35_seg_2",  # vertical oscillation
    "2021-02-18-17-28-35_seg_2",  # CPC 2.75 TWR
]
EVAL = [  # all listed in the authors' testset.txt
    "2021-02-18-16-53-35_seg_2",  # linear oscillation
    "2021-02-18-17-03-20_seg_2",  # lemniscate
    "2021-02-18-17-19-08_seg_2",  # CPC 1.65 TWR
    "2021-02-23-22-54-17_seg_1",  # ellipse
]


class HttpRangeFile(io.RawIOBase):
    """Read-only, seekable file read over HTTP Range."""

    def __init__(self, url):
        self.url, self.pos = url, 0
        req = urllib.request.Request(url, method="HEAD")
        with urllib.request.urlopen(req, timeout=60) as r:
            self.size = int(r.headers["Content-Length"])

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, off, whence=0):
        self.pos = off if whence == 0 else (self.pos if whence == 1 else self.size) + off
        return self.pos

    def readinto(self, buf):
        if self.pos >= self.size:
            return 0
        end = min(self.pos + len(buf), self.size) - 1
        req = urllib.request.Request(self.url, headers={"Range": f"bytes={self.pos}-{end}"})
        for attempt in range(4):
            try:
                with urllib.request.urlopen(req, timeout=60) as r:
                    if r.status != 206:
                        raise RuntimeError(f"server does not support Range (HTTP {r.status})")
                    data = r.read()
                break
            except (urllib.error.URLError, TimeoutError, ConnectionError):
                if attempt == 3:
                    raise
                time.sleep(2 ** attempt)
        buf[: len(data)] = data
        self.pos += len(data)
        return len(data)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()
    if args.list:
        for group, names in (("tune", TUNE), ("eval", EVAL)):
            print(*(f"{group}  {n}" for n in names), sep="\n")
        return
    OUT.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(io.BufferedReader(HttpRangeFile(URL), 1 << 20)) as z:
        for name in TUNE + EVAL:
            info = z.getinfo(f"processed_data/merged_{name}.csv")
            dst = OUT / f"{name}.csv"
            if dst.exists() and dst.stat().st_size == info.file_size:
                print("exists", dst.name)
                continue
            tmp = dst.with_suffix(".part")
            with z.open(info) as src, open(tmp, "wb") as f:  # zipfile checks the CRC when fully read
                while chunk := src.read(1 << 20):
                    f.write(chunk)
            tmp.replace(dst)
            print("downloaded", dst.name, f"{info.file_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
