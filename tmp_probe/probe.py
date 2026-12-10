import os, sys, time
os.environ["JUPYTER_PLATFORM_DIRS"] = "1"
print("python", sys.version)
print("QT_QPA_PLATFORM", os.environ.get("QT_QPA_PLATFORM"))
from pymmcore_gui import _app
from pymmcore_gui._qt.QtCore import QTimer, QCoreApplication
from pymmcore_gui._qt.QtWidgets import QApplication
app = _app.MMQApplication.instance() or _app.MMQApplication(sys.argv)
print("platform", app.platformName(), "dpr", app.primaryScreen().devicePixelRatio() if app.primaryScreen() else None)
try:
    import ndv
    from ndv.views._app import canvas_backend
    print("ndv canvas (before pygfx import)", canvas_backend())
    import pygfx
    print("ndv canvas (after pygfx import)", canvas_backend())
except Exception as e:
    print("ndv probe failed", repr(e))
try:
    import wgpu
    for a in wgpu.gpu.enumerate_adapters_sync():
        print("adapter", a.summary)
except Exception as e:
    print("wgpu probe failed", repr(e))
# timer latency
for _ in range(3):
    t0 = time.monotonic(); fired = []
    QTimer.singleShot(10, lambda: fired.append(time.monotonic()))
    end = t0 + 1.0
    while not fired and time.monotonic() < end:
        app.processEvents(); time.sleep(0.005)
    print("singleShot(10ms) via processEvents+sleep fired after", (fired[0]-t0) if fired else None)
from pymmcore_gui._qt.QtCore import QEventLoop
t0 = time.monotonic(); fired = []
QTimer.singleShot(10, lambda: fired.append(time.monotonic()))
loop = QEventLoop(); QTimer.singleShot(200, loop.quit); loop.exec()
print("singleShot(10ms) via QEventLoop fired after", (fired[0]-t0) if fired else None)
