"""Fails when the tests that compare Rust with Kotlin were left out: check_tests.py <folder of the JUnit XML files>"""
import pathlib
import sys
import xml.etree.ElementTree as ET

bad = False
for name in ("NativeVisionTest", "NativeBrainTest", "NativeSplitTest", "NativeMemoryTest", "NativeGateTest", "NativeDecideTest"):
    files = list(pathlib.Path(sys.argv[1]).glob(f"TEST-*.{name}.xml"))
    ran = skipped = 0
    for f in files:
        suite = ET.parse(f).getroot()
        ran += int(suite.get("tests"))
        skipped += int(suite.get("skipped"))
    wrong = ran == 0 or skipped > 0
    bad = bad or wrong
    print(f"{'error: ' if wrong else ''}{name}: {ran} tests, {skipped} skipped")
sys.exit(1 if bad else 0)
