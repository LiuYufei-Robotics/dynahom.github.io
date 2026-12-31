"""Build the static bundles used by opaque-origin review sites, with no external dependencies."""

import base64
import gzip
import hashlib
import json
from pathlib import Path

DEMO = Path(__file__).resolve().parents[1] / "demo"
SOURCE = DEMO / "mj"
DEST = DEMO / "packed"

# The two tabletop scenes share their objects, the three G1 scenes their robot.
GROUPS = {
    "runtime": ["*.js", "vendor/*.js", "vendor/*.mjs", "vendor/*.wasm"],
    "g1": ["robot.bin.gz", "control.json"],
    "dex": ["actor.onnx"],
    "table": ["desktop.json", "dex3-objects.bin.gz"],
    "single": ["scene.xml"],
    "dual": ["dual.xml", "dual.json", "dual.onnx"],
    "desktop": ["desktop.xml"],
    "franka": ["franka.xml", "franka.json", "franka.bin.gz", "franka.onnx"],
}
# Leave room for base64 and the JS wrapper under 1 MB per script.
PART = 720_000


def embedded_html():
    # srcdoc resolves references from the homepage directory, one level above demo/.
    html = (DEMO / "index.html").read_text(encoding="utf8")
    return (html.replace('href="style.css', 'href="demo/style.css')
            .replace('src="app.js', 'src="demo/app.js')
            .replace('href="../index.html"', 'href="index.html"'))


def build():
    manifest = {"html": embedded_html(), "groups": {}}
    for group, patterns in GROUPS.items():
        data = bytearray()
        files = {}
        for pattern in patterns:
            paths = sorted(SOURCE.glob(pattern))
            if not paths:
                raise FileNotFoundError(pattern)
            for path in paths:
                binary = path.read_bytes()
                files[path.relative_to(SOURCE).as_posix()] = len(binary)
                data.extend(binary)
        compressed = gzip.compress(data, compresslevel=6, mtime=0)
        parts = []
        for offset in range(0, len(compressed), PART):
            part = compressed[offset : offset + PART]
            name = group + "-" + hashlib.sha256(part).hexdigest()[:16] + ".js"
            parts.append(name)
            encoded = base64.b64encode(part).decode("ascii")
            yield name, 'document.currentScript.data="' + encoded + '";\n'
        manifest["groups"][group] = {"files": files, "parts": parts}
    yield "manifest.js", "document.currentScript.data=" + json.dumps(manifest, separators=(",", ":")) + ";\n"


if __name__ == "__main__":
    DEST.mkdir(exist_ok=True)
    written = set()
    for name, text in build():
        (DEST / name).write_text(text, encoding="ascii")
        written.add(name)
    # Only remove obsolete, generated chunks from this output directory.
    for group in GROUPS:
        for path in DEST.glob(group + "-" + "[0-9a-f]" * 16 + ".js"):
            if path.name not in written:
                path.unlink()
    print(f"Wrote {len(written)} scripts to {DEST}")
