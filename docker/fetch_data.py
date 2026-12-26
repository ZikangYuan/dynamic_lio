#!/usr/bin/env python3
"""Fetch public sequences of the paper, complete, and their ground truth.

usage: python3 docker/fetch_data.py <data> [utbm_1 utbm_2 utbm_3 kitti]     (standard library, can be resumed)
Without names it fetches the three UTBM sequences.

* utbm_1, utbm_2, utbm_3 (3.1, 1.6 and 1.1 GB) are the bags without images of the UTBM robocar dataset
  (2018-07-19, 2019-01-31, 2019-04-18), complete for LiDAR and IMU. The ground truth comes from the
  Google Drive folder in the README of SR-LIO, by the same authors (TUM format).
* kitti (2.0 GB) has the 845 scans of the five SemanticKITTI windows of the paper (Table I), read with range
  requests from the public 84.8 GB zip, their labels, and the SuMa poses of SemanticKITTI.
KITTI and SemanticKITTI are licensed for non-commercial use.
"""
import concurrent.futures
import http.client
import io
import pathlib
import struct
import sys
import time
import urllib.request
import zipfile
import zlib

DRIVE = "https://drive.usercontent.google.com/download?export=download&confirm=t&id="
UTBM = "https://drive.utbm.fr/s/{}/download"
KITTI = "https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_"
LABELS = "https://www.semantic-kitti.org/assets/data_odometry_labels.zip"
FILES = {  # sequence: (file, url, size in bytes; None for the small ground truth files)
    "utbm_1": [
        ("utbm_1_gt.txt", DRIVE + "1NFM_tWWbtzxykLrAN9lmSubtfktdk4Ou", None),
        ("utbm_1.bag", UTBM.format("ErZSCrMiJEsdGGL"), 3101227009)],
    "utbm_2": [
        ("utbm_2_gt.txt", DRIVE + "17WMw8diqpBS5L2F6UiwjFfRqlugTkFUm", None),
        ("utbm_2.bag", UTBM.format("mG5stpoQ5ge79sc"), 1629358144)],
    "utbm_3": [
        ("utbm_3_gt.txt", DRIVE + "1yY6i70BtDUXafjPIWEc9l9_jyhD-VQD2", None),
        ("utbm_3.bag", UTBM.format("DcZkC9XLJEMcFWg"), 1135281324)],
}
WINDOWS = {  # first and last frame; the windows of ERASOR, with the durations of Table I
    "00": (4390, 4530), "01": (150, 250), "02": (860, 950), "05": (2350, 2670), "07": (630, 820)}
BLOCK = 32_000_000  # bytes per request
THREADS = 4         # the servers give 0.2 to 2 MB/s per connection
TRIES = 30


def fetch_block(url, first, last, size):
    """Return bytes first..last of the url, with retries."""
    for attempt in range(TRIES):
        try:
            request = urllib.request.Request(url, headers={"Range": f"bytes={first}-{last}"})
            with urllib.request.urlopen(request, timeout=120) as answer:  # nosec B310 (fixed https URLs)
                found = answer.headers.get("Content-Range", "")
                if answer.status == 206 and found != f"bytes {first}-{last}/{size}":
                    raise SystemExit(f"[fetch] the remote file has changed: {found}")
                data = answer.read() if answer.status == 206 else b""
            if len(data) == last - first + 1:
                return data
            print(f"[fetch] short answer (HTTP {answer.status})", flush=True)
        except (OSError, http.client.HTTPException) as err:
            print(f"[fetch] {err}", flush=True)
        time.sleep(min(60, 5 * (attempt + 1)))
    raise SystemExit("[fetch] the server kept failing; run the script again to resume")


def fetch(url, path, size):
    """Download a file of known size in blocks; a list of finished blocks allows to resume."""
    part = path.with_name(path.name + ".part")
    listed = path.with_name(path.name + ".blocks")
    part.touch()
    done = {int(line) for line in listed.read_text().split()} if listed.exists() else set()
    starts = [first for first in range(0, size, BLOCK) if first not in done]
    with open(part, "r+b") as out, open(listed, "a", encoding="ascii") as log, \
            concurrent.futures.ThreadPoolExecutor(THREADS) as pool:
        jobs = {pool.submit(fetch_block, url, first, min(first + BLOCK, size) - 1, size): first
                for first in starts}
        for count, job in enumerate(concurrent.futures.as_completed(jobs), len(done) + 1):
            first = jobs.pop(job)
            out.seek(first)
            out.write(job.result())
            out.flush()
            log.write(f"{first}\n")
            log.flush()
            if count % 5 == 0:
                print(f"[fetch] {path.name}: {min(1, count * BLOCK / size):.0%}", flush=True)
    if part.stat().st_size != size:
        raise SystemExit(f"[fetch] {part} has a wrong size; delete it and start again")
    part.rename(path)
    listed.unlink()


def fetch_truth(url, path):
    """Download a small text file of the authors and check that it is a trajectory."""
    with urllib.request.urlopen(url, timeout=120) as answer:  # nosec B310
        text = answer.read()
    if len(text.split(b"\n", 1)[0].split()) != 8:
        raise SystemExit(f"[fetch] unexpected content for {path.name}")
    path.write_bytes(text)


class RemoteFile(io.RawIOBase):
    """Read-only view of a remote file, only to read the directory of a zip."""

    def __init__(self, url):
        super().__init__()
        self.url, self.pos = url, 0
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD"), timeout=120) as answer:  # nosec B310
            self.size = int(answer.headers["Content-Length"])

    def seekable(self):
        """Tell zipfile that it can seek."""
        return True

    def readable(self):
        """Tell zipfile that it can read."""
        return True

    def tell(self):
        """Return the position."""
        return self.pos

    def seek(self, offset, whence=io.SEEK_SET):
        """Move the position."""
        self.pos = offset + {0: 0, 1: self.pos, 2: self.size}[whence]
        return self.pos

    def readinto(self, buffer):
        """Fill the buffer with one request."""
        last = min(self.pos + len(buffer), self.size) - 1
        if last < self.pos:
            return 0
        data = fetch_block(self.url, self.pos, last, self.size)
        buffer[:len(data)] = data
        self.pos += len(data)
        return len(data)


def fetch_member(url, size, info, path):
    """Download one member of a remote zip, unless it is already there."""
    if path.exists() and path.stat().st_size == info.file_size:
        return
    # Local header: 30 bytes, name, extra field (its size can differ from the directory, so read some more).
    last = min(info.header_offset + 30 + len(info.filename) + 1024 + info.compress_size, size) - 1
    raw = fetch_block(url, info.header_offset, last, size)
    start = 30 + sum(struct.unpack_from("<HH", raw, 26))
    data = raw[start:start + info.compress_size]
    if info.compress_type == zipfile.ZIP_DEFLATED:
        data = zlib.decompress(data, -15)
    if zlib.crc32(data) != info.CRC:
        raise SystemExit(f"[fetch] wrong checksum: {info.filename}")
    path.parent.mkdir(parents=True, exist_ok=True)
    part = path.with_name(path.name + ".part")
    part.write_bytes(data)
    part.rename(path)


def fetch_kitti(data):
    """Download scans, labels, poses and calibration of the five windows."""
    jobs = []
    for url, kind in ((KITTI + "calib.zip", "calib.txt"), (LABELS, "poses.txt"),
                      (LABELS, "labels/{:06d}.label"), (KITTI + "velodyne.zip", "velodyne/{:06d}.bin")):
        remote = RemoteFile(url)
        members = zipfile.ZipFile(io.BufferedReader(remote, 4_000_000))
        for seq, (first, last) in WINDOWS.items():
            for name in dict.fromkeys(kind.format(frame) for frame in range(first, last + 1)):
                info = members.getinfo(f"dataset/sequences/{seq}/{name}")
                jobs.append((url, remote.size, info, data / "sequences" / seq / name))
    with concurrent.futures.ThreadPoolExecutor(2 * THREADS) as pool:
        for count, _ in enumerate(pool.map(lambda job: fetch_member(*job), jobs), 1):
            if count % 100 == 0:
                print(f"[fetch] kitti: {count} of {len(jobs)} files", flush=True)


def main():
    """Download the files that are not there yet."""
    names = [*FILES, "kitti"]
    if len(sys.argv) < 2 or not set(sys.argv[2:]) <= set(names):
        raise SystemExit(__doc__)
    data = pathlib.Path(sys.argv[1])
    data.mkdir(parents=True, exist_ok=True)
    for name in sys.argv[2:] or FILES:
        if name == "kitti":
            fetch_kitti(data)
        for file, url, size in FILES.get(name, []):
            if (data / file).exists():
                continue
            if size is None:
                fetch_truth(url, data / file)
            else:
                fetch(url, data / file, size)
        print(f"[fetch] {name}: complete", flush=True)


if __name__ == "__main__":
    main()
