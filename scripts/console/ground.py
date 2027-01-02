"""Host the launched Qt window on X11, with a standalone fallback."""
import os
import subprocess
import time
from pathlib import Path

import gi
gi.require_version("Wnck", "3.0")
gi.require_version("GdkX11", "3.0")
from gi.repository import GdkX11, Gdk, GLib, Gtk, Wnck

from terminals import button


class Ground(Gtk.Box):
    def __init__(self):
        super().__init__(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        self.process = None
        self.plug = None
        self.deadline = 0
        bar = Gtk.Box(spacing=8)
        bar.add(Gtk.Label(label="QGroundControl", name="heading"))
        self.status = Gtk.Label(label="Ready", name="muted")
        bar.pack_start(self.status, True, True, 0)
        self.launch = button("Open QGC", self.start)
        bar.add(self.launch)
        self.pack_start(bar, False, False, 0)
        self.stage = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, name="stage")
        self.pack_start(self.stage, True, True, 0)
        self.hint = Gtk.Label(label="Open QGroundControl to view the flight map.", wrap=True)
        self.stage.pack_start(self.hint, True, True, 0)
        GLib.timeout_add(500, self.poll)

    def windows(self):
        screen = Wnck.Screen.get_default()
        if not screen:
            return []
        screen.force_update()
        return [w for w in screen.get_windows()
                if w.get_window_type() == Wnck.WindowType.NORMAL
                and w.get_geometry()[2] >= 640]

    def start(self, automatic=False):
        if self.plug:
            self.detach()
            return
        existing = [w for w in self.windows()
                    if "qgroundcontrol" in (w.get_class_group_name() or "").lower()]
        if existing:
            if automatic:
                self.status.set_text("Already open")
                self.hint.set_text("Select Attach QGC to bring the existing window here.")
                self.launch.set_label("Attach QGC")
            else:
                self.embed(max(existing, key=lambda w: w.get_geometry()[2]).get_xid())
            return
        if self.process and self.process.poll() is None:
            self.deadline = time.monotonic() + 10
            return
        path = Path(os.getenv("QGC_APPIMAGE", "~/Downloads/QGroundControl-x86_64.AppImage")).expanduser()
        self.spawn(path, extract=False)

    def spawn(self, path, extract):
        env = dict(os.environ, QT_QPA_PLATFORM="xcb")
        self.retry_path = path if path.suffix == ".AppImage" and not extract else None
        if extract:
            env["APPIMAGE_EXTRACT_AND_RUN"] = "1"
        try:
            self.process = subprocess.Popen([str(path)], start_new_session=True, env=env)
        except OSError as exc:
            self.hint.set_text(f"{exc}\nSet QGC_APPIMAGE to your executable.")
            return
        self.launch.set_sensitive(False)
        self.status.set_text("Starting…")
        self.hint.set_text("Waiting for the flight map…")
        self.deadline = time.monotonic() + 45

    def poll(self):
        if self.plug and self.plug.is_destroyed():
            self.removed()
        if self.process is None:
            return True
        code = self.process.poll()
        if code is not None:
            self.process = None
            # Some desktops expose /dev/fuse but deny the AppImage mount.
            if code == 127 and self.retry_path and not self.plug:
                self.launch.set_sensitive(True)
                self.spawn(self.retry_path, extract=True)
                return True
            self.removed()
            self.launch.set_sensitive(True)
            self.status.set_text(f"Exited  ·  {code}")
            self.hint.set_text("Open QGroundControl to view the flight map.")
        elif not self.plug and self.deadline:
            if time.monotonic() > self.deadline:
                self.deadline = 0
                self.launch.set_label("Attach QGC")
                self.launch.set_sensitive(True)
                self.status.set_text("External window")
                self.hint.set_text("Embedding unavailable. Use the separate QGroundControl window.")
            elif self.get_mapped():
                for window in self.windows():
                    try:
                        if window.get_pid() and os.getpgid(window.get_pid()) == self.process.pid:
                            self.embed(window.get_xid())
                            break
                    except (ProcessLookupError, PermissionError):
                        continue
        return True

    def embed(self, xid):
        self.deadline = 0
        self.launch.set_sensitive(True)
        self.launch.set_label("Detach")
        self.host = Gtk.DrawingArea(can_focus=True)
        self.stage.pack_start(self.host, True, True, 0)
        self.hint.hide()
        self.host.show()
        self.host.realize()
        self.host.get_window().ensure_native()
        self.plug = GdkX11.X11Window.foreign_new_for_display(Gdk.Display.get_default(), xid)
        if not self.plug:
            self.removed()
            return
        # Give the window manager time to release the Qt top-level frame.
        self.plug.hide()
        Gdk.flush()
        GLib.timeout_add(300, self.mount, self.plug)

    def mount(self, plug):
        if not self.plug or self.plug != plug or plug.is_destroyed():
            return False
        self.plug.reparent(self.host.get_window(), 0, 0)
        self.resize(self.host, self.host.get_allocation())
        self.plug.show()
        self.host.connect("size-allocate", self.resize)
        self.host.connect("focus-in-event", self.focus)
        self.status.set_text("Embedded")

    def focus(self, *_):
        if self.plug:
            self.plug.focus(Gtk.get_current_event_time())
        return False

    def resize(self, host, allocation):
        if self.plug:
            self.plug.move_resize(0, 0, allocation.width, allocation.height)

    def removed(self):
        self.plug = None
        if getattr(self, "host", None):
            self.host.destroy()
            self.host = None
        self.launch.set_label("Open QGC")
        self.status.set_text("Ready")
        self.hint.set_text("Open QGroundControl to view the flight map.")
        self.hint.show()

    def detach(self):
        if self.plug:
            self.plug.hide()
            self.plug.reparent(Gdk.get_default_root_window(), 0, 0)
            self.plug.show()
            Gdk.flush()
            self.removed()
