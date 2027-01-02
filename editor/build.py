"""Build a portable editor with embedded C++ WebAssembly, no external assets."""
import base64
import os
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory() as tmp:
    wasm = Path(tmp) / "geometry.wasm"
    subprocess.run([os.getenv("CXX", "clang++"), "--target=wasm32", "-std=c++20",
                    "-O3", "-nostdlib", "-Wall", "-Wextra", "-Werror",
                    "-Wl,--no-entry,--export=measure,--export=render,--export=__heap_base,--strip-all",
                    str(here / "geometry.cpp"), "-o", str(wasm)], check=True)
    html = (here / "ui.html").read_text(encoding="utf-8")
    (here / "aircraft.html").write_text(
        html.replace("@WASM@", base64.b64encode(wasm.read_bytes()).decode("ascii")),
        encoding="utf-8")
