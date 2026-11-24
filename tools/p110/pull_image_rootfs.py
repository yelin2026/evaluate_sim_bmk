"""Download a Docker Hub image and unpack it into a plain rootfs directory (no docker/containerd store).

    python3 pull_image_rootfs.py yonhdee/genie_sim geniesim4 /mnt/data/yelin/geniesim4

Used on P110, where docker is not installed and containerd's store sits on the small system disk.
The rootfs is then started with `ctr run --rootfs <dir>/rootfs --gpus N ...` (see run_p110.sh).
Layers are cached in <dir>/blobs (resumable); whiteouts (.wh.*, .wh..wh..opq) are applied.
"""
import hashlib
import json
import os
import shutil
import sys
import tarfile
import urllib.request

REPO, TAG, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
BLOBS, ROOT = os.path.join(OUT, "blobs"), os.path.join(OUT, "rootfs")
os.makedirs(BLOBS, exist_ok=True)
os.makedirs(ROOT, exist_ok=True)


def token():
    u = f"https://auth.docker.io/token?service=registry.docker.io&scope=repository:{REPO}:pull"
    return json.load(urllib.request.urlopen(u, timeout=30))["token"]


def get(path, accept=None, stream=False):
    req = urllib.request.Request(f"https://registry-1.docker.io/v2/{REPO}/{path}",
                                 headers={"Authorization": f"Bearer {token()}", **({"Accept": accept} if accept else {})})
    return urllib.request.urlopen(req, timeout=120)


manifest = json.load(get(f"manifests/{TAG}", "application/vnd.docker.distribution.manifest.v2+json"))
json.dump(manifest, open(os.path.join(OUT, "manifest.json"), "w"), indent=1)
config = json.load(get(f"blobs/{manifest['config']['digest']}"))
json.dump(config, open(os.path.join(OUT, "config.json"), "w"), indent=1)
layers = manifest["layers"]
total = sum(l["size"] for l in layers)
print(f"{len(layers)} layers, {total / 1e9:.2f} GB", flush=True)

done = 0
for i, l in enumerate(layers):
    dg = l["digest"]
    fn = os.path.join(BLOBS, dg.replace(":", "_"))
    if not (os.path.exists(fn) and os.path.getsize(fn) == l["size"]):
        h = hashlib.sha256()
        with get(f"blobs/{dg}") as r, open(fn + ".part", "wb") as f:
            while True:
                b = r.read(8 << 20)
                if not b:
                    break
                f.write(b)
                h.update(b)
        assert "sha256:" + h.hexdigest() == dg, f"digest mismatch {dg}"
        os.replace(fn + ".part", fn)
    done += l["size"]
    print(f"[{i + 1}/{len(layers)}] downloaded {done / 1e9:.2f}/{total / 1e9:.2f} GB", flush=True)

marker = os.path.join(OUT, "unpacked_layers.txt")
unpacked = open(marker).read().split() if os.path.exists(marker) else []
for i, l in enumerate(layers):
    dg = l["digest"]
    if dg in unpacked:
        continue
    with tarfile.open(os.path.join(BLOBS, dg.replace(":", "_")), "r:*") as tf:
        members = []
        for m in tf:
            d, base = os.path.split(m.name)
            if base == ".wh..wh..opq":  # opaque dir: drop what lower layers put there
                tgt = os.path.join(ROOT, d)
                if os.path.isdir(tgt):
                    for c in os.listdir(tgt):
                        p = os.path.join(tgt, c)
                        shutil.rmtree(p) if os.path.isdir(p) and not os.path.islink(p) else os.remove(p)
                continue
            if base.startswith(".wh."):
                p = os.path.join(ROOT, d, base[4:])
                if os.path.islink(p) or os.path.isfile(p):
                    os.remove(p)
                elif os.path.isdir(p):
                    shutil.rmtree(p)
                continue
            p = os.path.join(ROOT, m.name)
            if os.path.lexists(p) and not (m.isdir() and os.path.isdir(p) and not os.path.islink(p)):
                if os.path.isdir(p) and not os.path.islink(p):
                    shutil.rmtree(p)
                else:
                    os.remove(p)
            members.append(m)
        tf.extractall(ROOT, members=members, numeric_owner=True)
    with open(marker, "a") as f:
        f.write(dg + "\n")
    print(f"[{i + 1}/{len(layers)}] unpacked", flush=True)
print("ROOTFS READY", ROOT, flush=True)
