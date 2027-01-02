#!/usr/bin/env python3
"""
test_gui_offline.py - the SILS GUI page needs nothing from the internet
test_gui_offline.py - SILS GUI の画面がインターネットから何も読まないことの試験
"""

from __future__ import annotations

import re
import sys
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

GUI_DIR = Path(__file__).resolve().parents[1] / "gui"
sys.path.insert(0, str(GUI_DIR))
import server  # noqa: E402


@pytest.fixture
def base():
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{httpd.server_port}"
    httpd.shutdown()
    httpd.server_close()


def _get(url):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(url, timeout=5) as r:
        return r.read()


def test_page_has_no_external_address():
    for name in ("index.html", "app.js", "style.css"):
        text = (GUI_DIR / "static" / name).read_text(encoding="utf-8")
        assert not re.findall(r"(?:https?:)?//[\w.-]+\.(?:net|com|org|io)\b", text), name


def test_every_script_is_served(base):
    html = _get(base + "/").decode()
    app = _get(base + "/app.js").decode()
    addons = re.findall(r"from 'three/addons/([^']+)'", app)
    paths = re.findall(r'"(/vendor/[^"]+\.js)"', html) + [f"/vendor/three/addons/{a}" for a in addons]
    assert len(paths) == 4   # Plotly, three, OrbitControls, STLLoader
    for p in paths:
        assert len(_get(base + p)) > 1000, p


def test_nothing_outside_the_vendor_folder(base):
    for p in ("/vendor/three/../../../../../README.md", "/vendor/three/README.md", "/vendor/three/../x.js"):
        with pytest.raises(urllib.error.HTTPError) as e:
            _get(base + p)
        assert e.value.code == 400
