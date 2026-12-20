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
"""Check docs/certification/requirements.md against the code and the host tests. Exit 1 on any error."""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
CERT = ROOT / "docs" / "certification"


def main():
    errors = []
    text = (CERT / "requirements.md").read_text(encoding="utf-8")
    hazards = (CERT / "README.md").read_text(encoding="utf-8")
    run = set()
    for path in (ROOT / "test" / "host").glob("test_*.c"):
        run |= set(re.findall(r"^\s*RUN_TEST\((\w+)\)", path.read_text(encoding="utf-8"), re.M))

    blocks = {}
    for part in re.split(r"^(?=### )", text, flags=re.M)[1:]:
        part = re.split(r"^## ", part, flags=re.M)[0]
        head = re.match(r"### (RB11-(?:SYS|HLR)-[A-Z]{3}-\d{3}) — \S", part)
        if not head:
            errors.append("bad heading: " + part.splitlines()[0])
        elif head[1] in blocks:
            errors.append(f"{head[1]}: used twice")
        else:
            blocks[head[1]] = part

    parents, tested = set(), 0
    for name, part in blocks.items():
        def bad(why):
            errors.append(f"{name}: {why}")

        sentence = re.search(r"\n\n\*\*(.+?)\*\*\n\n", part, re.S)
        if not sentence or len(re.findall(r"\bshall\b", sentence[1])) != 1:
            bad("needs one bold sentence with exactly one 'shall'")
        field = dict(re.findall(r"^- \*\*(\w+):\*\* (.+)$", part, re.M))
        if not field.get("Source"):
            bad("no Source")
        if "-SYS-" in name[:9]:
            continue
        parents.add(field.get("Parent"))
        if not field.get("Parent", "").startswith("RB11-SYS-") or field["Parent"] not in blocks:
            bad(f"parent {field.get('Parent')} does not exist")
        for source in re.findall(r"`([^`]+)`", field.get("Source", "")):
            if not (ROOT / source).is_file():
                bad(f"source {source} does not exist")
        if field.get("Derived") not in ("yes", "no"):
            bad("Derived must be yes or no")
        if field.get("Derived") == "yes" and not re.search(rf"^\| {name} \|", hazards, re.M):
            bad("derived, but not in the table of README.md")
        tests = re.findall(r"`(\w+)`", field.get("Tests", ""))
        for test in tests:
            if test not in run:
                bad(f"test {test} does not exist or is not run")
        if field.get("Verification") == "test":
            tested += 1
            if not tests:
                bad("verified by test, without a test")
        elif field.get("Verification") not in ("analysis", "review", "inspection"):
            bad("bad Verification")
    for name in blocks:
        if name.startswith("RB11-SYS-") and name not in parents:
            errors.append(f"{name}: nothing implements it")

    for error in errors:
        print("error:", error)
    high = sum(n.startswith("RB11-HLR-") for n in blocks)
    print(f"{len(blocks) - high} system and {high} high-level requirements, {tested} verified by test, {len(errors)} errors")
    return 1 if errors or not high else 0


if __name__ == "__main__":
    sys.exit(main())
