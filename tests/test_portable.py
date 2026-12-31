"""Check the exact bytes used when the anonymous mirror disallows module requests."""

import base64
import gzip
import hashlib
import json
import unittest

from tools.pack_demo import DEST, GROUPS, SOURCE, embedded_html


def read_script(name):
    source = (DEST / name).read_text(encoding="ascii")
    return json.loads(source.removeprefix("document.currentScript.data=").removesuffix(";\n"))


class PortableDemoTest(unittest.TestCase):
    def test_frame_uses_current_markup(self):
        html = read_script("manifest.js")["html"]
        self.assertEqual(html, embedded_html())
        self.assertIn('href="demo/style.css', html)
        self.assertIn('src="demo/app.js', html)
        self.assertIn('<html lang="en">', html)

    def test_packed_files_match_originals(self):
        groups = read_script("manifest.js")["groups"]
        self.assertEqual(set(groups), set(GROUPS))
        used = {"manifest.js"}
        for group, patterns in GROUPS.items():
            with self.subTest(group=group):
                entry = groups[group]
                binary = bytearray()
                for name in entry["parts"]:
                    chunk = base64.b64decode(read_script(name), validate=True)
                    digest = hashlib.sha256(chunk).hexdigest()[:16]
                    self.assertEqual(name, f"{group}-{digest}.js")
                    self.assertLess((DEST / name).stat().st_size, 1_000_000)
                    used.add(name)
                    binary.extend(chunk)
                data = memoryview(gzip.decompress(binary))
                expected = {p.relative_to(SOURCE).as_posix()
                            for pattern in patterns for p in SOURCE.glob(pattern)}
                self.assertEqual(set(entry["files"]), expected)
                for name, length in entry["files"].items():
                    self.assertTrue(data[:length] == (SOURCE / name).read_bytes(), name)
                    data = data[length:]
                self.assertEqual(len(data), 0)
        self.assertEqual(used, {p.name for p in DEST.glob("*.js")})
