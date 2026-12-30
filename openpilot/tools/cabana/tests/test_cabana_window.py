"""Opt-in Linux GUI regressions on an isolated Xvfb server; never use the user's display/settings."""
import ctypes as C
import ctypes.util
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

import pytest

from openpilot.cereal import messaging

CABANA = Path(__file__).resolve().parents[1] / "cabana"
pytestmark = pytest.mark.skipif(os.environ.get("CABANA_GUI_TESTS") != "1", reason="set CABANA_GUI_TESTS=1 for isolated GUI tests")


def eventually(predicate, timeout=12):
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    result = predicate()
    if result:
      return result
    time.sleep(0.05)
  raise AssertionError("GUI condition did not complete before the deadline")


class XDisplay:
  def __init__(self, name):
    self.x = C.CDLL(ctypes.util.find_library("X11"))
    self.xt = C.CDLL(ctypes.util.find_library("Xtst"))
    self.x.XOpenDisplay.argtypes = [C.c_char_p]
    self.x.XOpenDisplay.restype = C.c_void_p
    self.d = self.x.XOpenDisplay(name.encode())
    if not self.d:
      raise ConnectionError("test X display is not ready")
    self.x.XDefaultRootWindow.argtypes = [C.c_void_p]
    self.x.XDefaultRootWindow.restype = C.c_ulong
    self.root = self.x.XDefaultRootWindow(self.d)
    self.x.XQueryTree.argtypes = [C.c_void_p, C.c_ulong, C.POINTER(C.c_ulong), C.POINTER(C.c_ulong),
                                 C.POINTER(C.POINTER(C.c_ulong)), C.POINTER(C.c_uint)]
    self.x.XFetchName.argtypes = [C.c_void_p, C.c_ulong, C.POINTER(C.c_void_p)]
    self.x.XFree.argtypes = [C.c_void_p]
    self.x.XGetGeometry.argtypes = [C.c_void_p, C.c_ulong, C.POINTER(C.c_ulong), C.POINTER(C.c_int), C.POINTER(C.c_int),
                                   C.POINTER(C.c_uint), C.POINTER(C.c_uint), C.POINTER(C.c_uint), C.POINTER(C.c_uint)]
    self.x.XSync.argtypes = [C.c_void_p, C.c_int]
    self.x.XSetInputFocus.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_ulong]
    self.x.XKeysymToKeycode.argtypes = [C.c_void_p, C.c_ulong]
    self.xt.XTestFakeMotionEvent.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_ulong]
    self.xt.XTestFakeButtonEvent.argtypes = [C.c_void_p, C.c_uint, C.c_int, C.c_ulong]
    self.xt.XTestFakeKeyEvent.argtypes = [C.c_void_p, C.c_uint, C.c_int, C.c_ulong]
    self.x.XCloseDisplay.argtypes = [C.c_void_p]

  def windows(self):
    root, parent, count = C.c_ulong(), C.c_ulong(), C.c_uint()
    children = C.POINTER(C.c_ulong)()
    assert self.x.XQueryTree(self.d, self.root, C.byref(root), C.byref(parent), C.byref(children), C.byref(count))
    result = {}
    for i in range(count.value):
      name = C.c_void_p()
      if self.x.XFetchName(self.d, children[i], C.byref(name)) and name.value:
        result[int(children[i])] = C.string_at(name).decode(errors="replace")
        self.x.XFree(name)
    if children:
      self.x.XFree(children)
    return result

  def geometry(self, window):
    root, x, y, width, height, border, depth = C.c_ulong(), C.c_int(), C.c_int(), C.c_uint(), C.c_uint(), C.c_uint(), C.c_uint()
    assert self.x.XGetGeometry(self.d, window, C.byref(root), C.byref(x), C.byref(y), C.byref(width), C.byref(height),
                               C.byref(border), C.byref(depth))
    return x.value, y.value, width.value, height.value

  def motion(self, x, y):
    self.xt.XTestFakeMotionEvent(self.d, 0, x, y, 0)
    self.x.XSync(self.d, False)

  def button(self, down):
    self.xt.XTestFakeButtonEvent(self.d, 1, down, 0)
    self.x.XSync(self.d, False)

  def click(self, x, y):
    self.motion(x, y)
    time.sleep(0.08)
    self.button(True)
    time.sleep(0.08)
    self.button(False)
    time.sleep(0.2)

  def key(self, keysym):
    code = self.x.XKeysymToKeycode(self.d, keysym)
    self.xt.XTestFakeKeyEvent(self.d, code, True, 0)
    self.xt.XTestFakeKeyEvent(self.d, code, False, 0)
    self.x.XSync(self.d, False)
    time.sleep(0.2)

  def pixels(self, window, left, top, width, height):
    class XImage(C.Structure):
      _fields_ = [("width", C.c_int), ("height", C.c_int), ("xoffset", C.c_int), ("format", C.c_int),
                  ("data", C.c_void_p), ("byte_order", C.c_int), ("bitmap_unit", C.c_int),
                  ("bitmap_bit_order", C.c_int), ("bitmap_pad", C.c_int), ("depth", C.c_int),
                  ("bytes_per_line", C.c_int), ("bits_per_pixel", C.c_int)]

    self.x.XGetImage.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_int, C.c_uint, C.c_uint, C.c_ulong, C.c_int]
    self.x.XGetImage.restype = C.POINTER(XImage)
    self.x.XDestroyImage.argtypes = [C.POINTER(XImage)]
    image = self.x.XGetImage(self.d, window, left, top, width, height, C.c_ulong(-1).value, 2)
    assert image
    try:
      return C.string_at(image.contents.data, image.contents.bytes_per_line * image.contents.height)
    finally:
      self.x.XDestroyImage(image)

  def drag_title(self, window):
    x, y, width, height = self.geometry(window)
    self.motion(x + 120, y + 15)
    time.sleep(0.15)
    self.button(True)
    time.sleep(0.15)
    for i in range(1, 9):
      self.motion(x + 120 + 10 * i, y + 15 + 5 * i)
      time.sleep(0.08)
    self.button(False)
    eventually(lambda: self.geometry(window)[:2] == (x + 80, y + 40))
    assert self.geometry(window)[2:] == (width, height)

  def fullscreen_key(self, window):
    self.x.XSetInputFocus(self.d, window, 2, 0)
    ctrl = self.x.XKeysymToKeycode(self.d, 0xffe3)
    f11 = self.x.XKeysymToKeycode(self.d, 0xffc8)
    for key, down in ((ctrl, True), (f11, True), (f11, False), (ctrl, False)):
      self.xt.XTestFakeKeyEvent(self.d, key, down, 0)
      self.x.XSync(self.d, False)
      time.sleep(0.08)


@pytest.fixture
def gui(tmp_path):
  if not shutil.which("Xvfb") or not ctypes.util.find_library("X11") or not ctypes.util.find_library("Xtst"):
    pytest.skip("Xvfb/X11/XTest libraries required")
  with (tmp_path / "xvfb.log").open("w") as log:
    # WSLg mounts /tmp/.X11-unix read-only. Use only an abstract UNIX socket on
    # a private high display number; do not change mount permissions or listen on TCP.
    name = ":" + str(20000 + time.monotonic_ns() % 20000)
    server = subprocess.Popen(["Xvfb", name, "-screen", "0", "1920x1200x24", "-nolisten", "tcp",
                               "-nolisten", "unix", "-listen", "local"], stdout=log, stderr=log)
    display = None
    children = []
    try:
      def connect():
        assert server.poll() is None, "test Xvfb exited before becoming ready"
        try:
          return XDisplay(name)
        except ConnectionError:
          return None

      display = eventually(connect)

      def launch(args=(), cwd=None, system_path=False):
        config = tmp_path / ("config" + str(len(children)))
        config.mkdir()
        # Use only the test display and test settings; no HOME override.
        env = dict(os.environ, DISPLAY=name, XDG_SESSION_TYPE="x11", XDG_RUNTIME_DIR=str(config),
                   XDG_CONFIG_HOME=str(config), XDG_CACHE_HOME=str(config / "cache"))
        env.pop("WAYLAND_DISPLAY", None)
        if system_path:
          env.pop("VIRTUAL_ENV", None)
          env["PATH"] = "/usr/bin:/bin"
          env["PYTHONPATH"] = "."
        log_path = tmp_path / ("cabana" + str(len(children)) + ".log")
        with log_path.open("w") as child_log:
          process = subprocess.Popen([str(CABANA), *args], cwd=cwd, env=env, stdout=child_log, stderr=child_log)
        children.append(process)
        window = eventually(lambda: next((w for w, title in display.windows().items() if title.endswith("Cabana")), None))
        time.sleep(0.3)
        assert process.poll() is None, log_path.read_text()[-4000:]
        return process, window, config

      yield display, launch
    finally:
      for process in children:
        if process.poll() is None:
          process.send_signal(signal.SIGINT)
          try:
            process.wait(timeout=5)
          except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
      if display:
        display.x.XCloseDisplay(display.d)
      server.terminate()
      server.wait(timeout=5)


def make_route(tmp_path, with_can):
  directory = tmp_path / "00000001--aaaaaaaaaa--0"
  directory.mkdir()
  events = []
  for service in ("selfdriveState", "carParams"):
    msg = messaging.new_message(service)
    msg.logMonoTime = 1_000_000_000 + len(events) * 10_000_000
    if service == "carParams":
      msg.carParams.carFingerprint = "MOCK"
    events.append(msg.to_bytes())
  if with_can:
    for i in range(30):
      msg = messaging.new_message("can", 1)
      msg.logMonoTime = 1_100_000_000 + i * 100_000_000
      msg.can[0] = {"address": 0x31, "dat": bytes([i % 64]) * 31, "src": 6}
      events.append(msg.to_bytes())
  (directory / "rlog").write_bytes(b"".join(events))
  return ["00000001--aaaaaaaaaa", "--data_dir", str(tmp_path), "--no-vipc"]


def test_title_drag_with_stream_selection_modal(gui):
  display, launch = gui
  process, window, _ = launch()
  display.drag_title(window)
  assert process.poll() is None


def test_title_drag_and_fullscreen_with_loading_modal(gui, tmp_path):
  display, launch = gui
  process, window, _ = launch(make_route(tmp_path, with_can=False))
  eventually(lambda: any(title == "Loading" for title in display.windows().values()))
  display.drag_title(window)
  original_size = display.geometry(window)[2:]
  display.fullscreen_key(window)
  eventually(lambda: display.geometry(window)[2:] == (1920, 1200))
  display.fullscreen_key(window)
  eventually(lambda: display.geometry(window)[2:] == original_size)
  assert process.poll() is None


def test_can_route_finishes_initial_loading(gui, tmp_path):
  display, launch = gui
  process, window, config = launch(make_route(tmp_path, with_can=True))
  # Cross the original four-second popup delay before checking for a stale wait modal.
  time.sleep(5)
  assert not any(title == "Loading" for title in display.windows().values())
  display.drag_title(window)
  process.send_signal(signal.SIGINT)
  assert process.wait(timeout=5) == 0
  assert json.loads((config / "cabana.json").read_text())["ui_state"]


def test_compressed_route_outside_repo_without_venv(gui, tmp_path):
  import zstandard

  display, launch = gui
  args = make_route(tmp_path, with_can=True)
  raw = tmp_path / "00000001--aaaaaaaaaa--0" / "rlog"
  raw.with_suffix(".zst").write_bytes(zstandard.ZstdCompressor().compress(raw.read_bytes()))
  raw.unlink()
  process, window, _ = launch(args, cwd=tmp_path, system_path=True)
  time.sleep(5)
  assert not any(title == "Loading" for title in display.windows().values())
  display.drag_title(window)
  process.send_signal(signal.SIGINT)
  assert process.wait(timeout=5) == 0
  text = (tmp_path / "cabana0.log").read_text()
  assert "ModuleNotFoundError" not in text
  assert "Error while finding module" not in text


def test_cycle_filter_reaches_binary_grid(gui, tmp_path):
  display, launch = gui
  args = make_route(tmp_path, with_can=False)
  raw = tmp_path / "00000001--aaaaaaaaaa--0" / "rlog"
  with raw.open("ab") as output:
    for i in range(3000):
      msg = messaging.new_message("can", 1)
      msg.logMonoTime = 1_100_000_000 + i * 20_000_000
      # The selected branch is constant; other branches change every frame.
      msg.can[0] = {"address": 49, "src": 6,
                    "dat": bytes([0, i % 8, 0xa5 if i % 8 == 2 else (255 if i % 2 else 0)])}
      output.write(msg.to_bytes())
  dbc = tmp_path / "cycle.dbc"
  dbc.write_text('''BO_ 49 HUD: 3 XXX
 SG_ CYCLE_MOD8 M : 8|3@1+ (1,0) [0|7] "" XXX
 SG_ AEB_C2 m2 : 16|8@1+ (1,0) [0|255] "" XXX
''')
  process, window, _ = launch([*args, "--dbc", str(dbc)])
  time.sleep(5)
  assert not any(title == "Loading" for title in display.windows().values())
  x, y, width, height = display.geometry(window)
  assert (width, height) == (1600, 900), "test coordinates require the isolated default layout"
  display.click(x + 60, y + 187)     # HUD in the message list
  display.click(x + 578, y + 137)    # Logs
  display.click(x + 762, y + 170)    # comparison dropdown
  display.click(x + 746, y + 222)    # =
  display.click(x + 822, y + 170)    # value
  display.key(ord("2"))
  display.click(x + 508, y + 136)    # Messages
  time.sleep(0.3)
  before = display.pixels(window, 532, 184, 589, 105)
  for _ in range(4):
    time.sleep(0.25)                # unrelated cycles keep arriving
    assert display.pixels(window, 532, 184, 589, 105) == before
  display.click(x + 1005, y + 105)   # Heatmap menu
  display.click(x + 1005, y + 154)   # Live
  time.sleep(0.3)
  live = display.pixels(window, 532, 184, 589, 105)
  for _ in range(4):
    time.sleep(0.25)
    assert display.pixels(window, 532, 184, 589, 105) == live
  display.click(x + 502, y + 165)    # Clear filter
  # The grid returns to its original vertical position and changes again.
  unfiltered = [display.pixels(window, 532, 160, 589, 105)]
  for _ in range(8):
    time.sleep(0.07)
    unfiltered.append(display.pixels(window, 532, 160, 589, 105))
  assert any(image != unfiltered[0] for image in unfiltered[1:])
  assert process.poll() is None
