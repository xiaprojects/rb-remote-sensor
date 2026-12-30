#!/usr/bin/env python3
#
# This file is part of RB.
#
# Copyright (C) 2026 XIAPROJECTS SRL
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU Affero General Public License as published
# by the Free Software Foundation, version 3.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU Affero General Public License for more details.
#
# You should have received a copy of the GNU Affero General Public License
# along with this program. If not, see <https://www.gnu.org/licenses/>.
"""BuildMachine.sh: which versions are a release, and the RB-Cloud package. In a copy, with a false idf.py.
Covers: RBP-010-54"""
import os
import pathlib
import re
import shutil
import subprocess
import tarfile
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent.parent
IMAGE = "RB-11-C3-SIM-BENCH"
# "build" leaves an sdkconfig, "merge-bin" the version it was given as the image
FALSE_IDF = """#!/usr/bin/env bash
while [ $# -gt 0 ]; do case $1 in
  -B) b=$2; shift ;; -DRS_VERSION=*) v=${1#*=} ;; -o) echo "image $v" > "$2" ;;
  build) mkdir -p "$b"; printf '%s\\n' CONFIG_ESP_CONSOLE_NONE=y CONFIG_ESP_CONSOLE_SECONDARY_NONE=y \\
    CONFIG_LOG_MAXIMUM_LEVEL=0 CONFIG_BOOTLOADER_LOG_LEVEL=0 > "$b/sdkconfig" ;;
esac; shift; done
"""


class Release(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = pathlib.Path(tmp.name)
        shutil.copy(ROOT / "BuildMachine.sh", self.dir)
        (self.dir / "sdkconfig.defaults").touch()
        (self.dir / "main").mkdir()
        shutil.copy(ROOT / f"main/BuildMachine-Template-{IMAGE}.h", self.dir / "main")
        idf = self.dir / "bin" / "idf.py"
        idf.parent.mkdir()
        idf.write_text(FALSE_IDF)
        idf.chmod(0o755)

    def run_it(self, **env):
        keep = {k: v for k, v in os.environ.items() if k not in ("RS_VERSION", "LIST_ONLY")}
        return subprocess.run(["bash", "./BuildMachine.sh"], cwd=self.dir, capture_output=True, text=True,
                              env={**keep, "PATH": f"{self.dir}/bin:{os.environ['PATH']}",
                                   "GIT_CEILING_DIRECTORIES": str(self.dir.parent), **env})

    def git(self, *args):
        subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@example.com", *args], cwd=self.dir, check=True,
                       capture_output=True)

    def packages(self):
        return sorted(self.dir.glob("build/*/*.tgz"))

    def test_versions(self):
        for version in ("1.7.4", "1.9.9", "0.0.1", "0.0.2"):
            self.assertEqual(self.run_it(RS_VERSION=version, LIST_ONLY="1").returncode, 0, version)
        for version in ("1.10.0", "1.7", "v1.7.4", "1.7.4-3-gabc1234", "1.7.4-dirty", "1.7.4\n", "2026-12-30"):
            r = self.run_it(RS_VERSION=version)
            self.assertNotEqual(r.returncode, 0, version)
            self.assertIn("is not N.N.N", r.stderr)
        self.assertFalse((self.dir / "build").exists())

    def test_package(self):
        for version, number in (("0.0.1", 1), ("0.0.2", 2), ("0.1.0", 10), ("1.7.5", 175)):
            shutil.rmtree(self.dir / "build", ignore_errors=True)
            r = self.run_it(RS_VERSION=version)
            self.assertEqual(r.returncode, 0, r.stderr)
            [package] = self.packages()
            self.assertRegex(package.name, rf"^{IMAGE}-{number}-\d{{8}}\.tgz$")
            # the pattern of rb-cloud-php api/list_ota.php
            self.assertEqual(re.fullmatch(r"([A-Za-z0-9_.-]+)-(\d+)-(\d{8})\.tgz", package.name)[1], IMAGE)
            with tarfile.open(package) as t:
                [image] = t.getmembers()
                self.assertEqual(image.name, f"{IMAGE}-{version}.bin")
                self.assertEqual(t.extractfile(image).read().decode(), f"image {version}\n")

    def test_only_a_tag_is_a_release(self):
        (self.dir / ".gitignore").write_text("build/\n")
        self.git("init", "-q")
        self.git("add", ".")
        self.git("commit", "-qm", "x")
        self.assertEqual(self.run_it().returncode, 0)
        self.assertEqual(self.packages(), [])  # a commit: an image, and no package
        self.git("tag", "1.2.3")
        self.assertEqual(self.run_it().returncode, 0)
        self.assertEqual([p.parent.name for p in self.packages()], ["RB-11-1.2.3"])
        (self.dir / "sdkconfig.defaults").write_text("# changed\n")
        r = self.run_it()
        self.assertEqual(r.returncode, 0)
        self.assertIn("1.2.3-dirty.bin", r.stdout)
        self.assertEqual(len(self.packages()), 1)
        self.git("commit", "-qam", "y")
        self.git("tag", "1.10.0")
        self.assertNotEqual(self.run_it().returncode, 0)


if __name__ == "__main__":
    unittest.main()
