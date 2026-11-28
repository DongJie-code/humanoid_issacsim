#!/usr/bin/env python3
"""Copy demo_0 from an official large HDF5 dataset using HTTP byte ranges."""
import argparse
import io
from pathlib import Path
import h5py
import requests


class RangeFile(io.RawIOBase):
    def __init__(self, url, size):
        self.url = url
        self.size = size
        self.pos = 0
        self.blocks = {}
        self.session = requests.Session()
        self.downloaded = 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = (
            offset if whence == 0 else self.pos + offset if whence == 1 else self.size + offset
        )
        return self.pos

    def read(self, n=-1):
        if n < 0:
            n = self.size - self.pos
        end = min(self.size, self.pos + n)
        result = []
        bs = 1024 * 1024
        while self.pos < end:
            block = self.pos // bs
            if block not in self.blocks:
                start = block * bs
                stop = min(self.size, start + bs) - 1
                # Unique query avoids a CDN cached response for another byte range.
                r = self.session.get(
                    self.url + f"?download=true&rangeblock={block}",
                    headers={"Range": f"bytes={start}-{stop}"},
                    timeout=60,
                )
                r.raise_for_status()
                if r.status_code != 206 or len(r.content) != stop - start + 1:
                    raise RuntimeError(
                        (r.status_code, r.headers.get("Content-Range"), len(r.content))
                    )
                self.blocks[block] = r.content
                self.downloaded += len(r.content)
                print("RANGE", block, "MB", self.downloaded // bs, flush=True)
            offset = self.pos - block * bs
            count = min(end - self.pos, bs - offset)
            result.append(self.blocks[block][offset : offset + count])
            self.pos += count
        return b"".join(result)

    def readinto(self, b):
        v = self.read(len(b))
        b[: len(v)] = v
        return len(v)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "filename", choices=["exhaust_pipe_sorting_task.hdf5", "nut_pouring_task.hdf5"]
    )
    parser.add_argument("source_size_bytes", type=int, help="Exact current size of the source HDF5")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    repo = "https://huggingface.co/datasets/nvidia/PhysicalAI-GR00T-Tuned-Tasks/resolve/main/"
    out = args.output
    if out.exists():
        raise FileExistsError(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    remote = RangeFile(repo + args.filename, args.source_size_bytes)
    try:
        with h5py.File(remote, "r") as src, h5py.File(out, "w") as dst:
            group = src["data/demo_0"]
            for k, v in src.attrs.items():
                dst.attrs[k] = v
            data = dst.create_group("data")
            for k, v in src["data"].attrs.items():
                data.attrs[k] = v
            data.attrs["total"] = int(group.attrs["num_samples"])
            target = data.create_group("demo_0")
            for k, v in group.attrs.items():
                target.attrs[k] = v

            def copy(name, obj):
                if isinstance(obj, h5py.Group):
                    result = target.require_group(name)
                else:
                    print("COPY", name, flush=True)
                    result = target.create_dataset(name, data=obj[()])
                for k, v in obj.attrs.items():
                    result.attrs[k] = v

            group.visititems(copy)
            dst.attrs["source_url"] = repo + args.filename
            dst.attrs["selected_demo"] = "demo_0"
        print("DONE", out, out.stat().st_size, "bytes_downloaded", remote.downloaded, flush=True)
    finally:
        remote.session.close()


if __name__ == "__main__":
    main()
