"""Display Settings' SteamVR recenter switch (SCREEN_RECENTER_FOLLOW, on unless 0), and how much of the view a
reset fills (SCREEN_RESET_FILL, 30-95, 60 unless set): read from
frametop.conf, written there, and sent to ft-screens live, and its switch on Layout & profiles. HOME is
a temp folder and the ask to ft-screens is recorded, not sent. Needs PySide6 (the image's python3).

  python3 display-settings/tests/test_recenter_follow.py
"""
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ["HOME"] = tempfile.mkdtemp(prefix="ft-display-recenter-")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "settings"))
import ft_display_settings as fds  # noqa: E402
import ft_settings  # noqa: E402  (Frametop Settings, the window the display pages are in)
from PySide6.QtCore import QObject  # noqa: E402
from PySide6.QtGui import QGuiApplication  # noqa: E402
from PySide6.QtQml import QQmlApplicationEngine  # noqa: E402


class RecenterFollow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QGuiApplication.instance() or QGuiApplication([])

    def setUp(self):
        Path(fds.CONF_PATH).parent.mkdir(parents=True, exist_ok=True)
        Path(fds.CONF_PATH).write_text("# mine\n")
        self.b = fds.Backend()
        self.b._running = True
        self.asked = []
        self.b._ask_screens = lambda text, then=None: self.asked.append(text)
        backend = patch.object(fds.ft_layout, "backend", return_value="screens")
        backend.start()
        self.addCleanup(backend.stop)

    def test_on_by_default(self):
        self.assertTrue(self.b.recenterFollow)

    def test_written_and_sent(self):
        for on, value in ((False, "0"), (True, "1")):
            with self.subTest(on=on):
                self.b.setRecenterFollow(on)
                self.assertIn(f"SCREEN_RECENTER_FOLLOW={value}", Path(fds.CONF_PATH).read_text())
                self.assertEqual(self.b.recenterFollow, on)
                self.assertEqual(self.asked[-1], f"handsetting SCREEN_RECENTER_FOLLOW {value}")
        self.assertIn("# mine", Path(fds.CONF_PATH).read_text())

    def test_reset_fill(self):
        self.assertEqual(self.b.resetFill, 60)
        for given, kept in ((75, 75), (72.4, 72), (20, 30), (99, 95)):
            with self.subTest(given=given):
                self.b.setResetFill(given)
                self.assertEqual(self.b.resetFill, kept)
                self.assertEqual(self.asked[-1], f"handsetting SCREEN_RESET_FILL {kept:g}")
        Path(fds.CONF_PATH).write_text("SCREEN_RESET_FILL=nonsense\n")
        self.assertEqual(self.b.resetFill, 60)

    def test_saved_without_ft_screens(self):
        self.b._running = False
        self.b.setRecenterFollow(False)
        self.assertEqual(self.asked, [])
        self.assertFalse(self.b.recenterFollow)

    def test_the_switch_follows_the_setting(self):
        engine = QQmlApplicationEngine()
        errors = []
        engine.warnings.connect(lambda ws: errors.extend(w.toString() for w in ws))
        ft_settings.load(engine, ft_settings.Settings(start="layout", backends={"display": self.b}))
        if not engine.rootObjects():
            self.skipTest("Frametop Settings didn't load here (no Kirigami?)")
        window = engine.rootObjects()[0]

        def settle():
            for _ in range(10):
                QGuiApplication.processEvents()
        settle()
        self.assertEqual([e for e in errors if "DisplayPages.qml:" in e and "not placed in the graphics scene" not in e], [])
        switch = window.findChild(QObject, "recenterFollowSwitch")
        self.assertIsNotNone(switch)
        self.assertIsNotNone(window.findChild(QObject, "resetFillSlider"))
        for on in (False, True):
            with self.subTest(on=on):
                self.b.setRecenterFollow(on)
                settle()
                self.assertEqual(switch.property("checked"), on)
        for root in engine.rootObjects():
            root.close()


if __name__ == "__main__":
    unittest.main()
