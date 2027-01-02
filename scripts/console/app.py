"""PX4 camera workspace desktop console."""
import sys
from pathlib import Path

import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
from gi.repository import Gdk, GLib, Gtk

from ground import Ground
from telemetry import Telemetry
from terminals import Terminals, button, confirm

PRESET = ("Baylands", "RGB camera", "Detection + tracking")


class Console(Gtk.Window):
    def __init__(self):
        super().__init__(title="PX4 Camera  ·  X500")
        self.set_default_size(1320, 820)
        self.connect("delete-event", self.quit)
        self.connect("destroy", lambda *_: Gtk.main_quit())
        css = Gtk.CssProvider()
        css.load_from_path(str(Path(__file__).with_name("style.css")))
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), css, 800)
        body = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        self.add(body)
        header = Gtk.Box(spacing=8, margin=10)
        body.pack_start(header, False, False, 0)
        header.add(Gtk.Label(label="  PX4   /   X500", name="brand"))
        header.add(Gtk.Label(label="   px4_camera_ws", name="muted"))
        self.stack = Gtk.Stack()
        self.terms = Terminals()
        self.ground = Ground()
        self.data = Telemetry()
        self.actions = {}
        self.stack.add_titled(self.dashboard(), "flight", "Flight deck")
        self.stack.add_titled(self.terms, "shell", "Terminals")
        self.stack.connect("notify::visible-child", self.page)
        header.set_center_widget(Gtk.StackSwitcher(stack=self.stack))
        self.link = Gtk.Label(name="muted")
        header.pack_end(self.link, False, False, 8)
        body.pack_start(self.stack, True, True, 0)
        GLib.timeout_add(350, self.update)
        GLib.timeout_add_seconds(2, self.discover)
        self.update()

    def dashboard(self):
        layout = Gtk.Paned(orientation=Gtk.Orientation.HORIZONTAL, wide_handle=True, margin=10)
        left = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12)
        layout.pack1(left, True, False)
        left.pack_start(self.ground, True, True, 0)
        stats = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10, name="panel")
        left.pack_start(stats, False, False, 0)
        row = Gtk.Box(spacing=8)
        row.pack_start(Gtk.Label(label="Live telemetry", name="heading", xalign=0), True, True, 0)
        for name in ("Gazebo topics", "ROS topics", "Camera rate"):
            row.add(button(name, lambda n=name: self.debug(n)))
        stats.add(row)
        self.values = []
        grid = Gtk.Grid(column_homogeneous=True, row_spacing=10)
        stats.add(grid)
        for i, name in enumerate(("GPS altitude", "Ground speed", "Latitude", "Longitude",
                                  *(f"M{n} command · rad/s" for n in range(1, 5)))):
            value = Gtk.Label(name="reading", xalign=0)
            self.values.append(value)
            grid.attach(Gtk.Label(label=name, name="muted", xalign=0), i%4, i//4*2, 1, 1)
            grid.attach(value, i%4, i//4*2+1, 1, 1)

        side = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10, name="panel")
        layout.pack2(side, False, False)
        side.set_size_request(286, -1)
        side.add(Gtk.Label(label="Simulation", name="heading", xalign=0))
        side.add(Gtk.Label(label="Baylands   /   X500 mono camera", name="muted", xalign=0))
        preset = button("▶   Start vision stack", self.preset)
        preset.set_name("primary")
        side.add(preset)
        side.add(Gtk.Label(label="Starts Baylands, RGB and tracking\nin separate terminals.", xalign=0, name="muted"))
        side.add(Gtk.Separator())
        for name in (*PRESET, "Stereo depth", "Registration", "Localization"):
            row = Gtk.Box(spacing=6)
            row.pack_start(Gtk.Label(label=name, xalign=0), True, True, 0)
            action = button("Start", lambda n=name: self.toggle(n))
            row.add(action)
            side.add(row)
            self.actions[name] = action
        self.note = Gtk.Label(wrap=True, xalign=0, name="muted", max_width_chars=30)
        side.pack_start(self.note, True, True, 0)
        side.add(button("Open 2 × 2 terminals", self.grid))
        side.add(button("›_   Apply via terminal", self.shell))
        return layout

    def page(self, *_):
        if self.stack.get_visible_child() == self.terms and not self.terms.panes:
            self.terms.split()

    def shell(self):
        self.stack.set_visible_child(self.terms)

    def grid(self):
        while len(self.terms.panes) < 4:
            self.terms.split()
        self.shell()

    def debug(self, name):
        self.terms.split(task=name)
        self.shell()

    def active(self, name):
        return next((p for p in self.terms.panes if p.task == name), None)

    def toggle(self, name):
        pane = self.active(name)
        if pane:
            pane.interrupt()
        else:
            self.terms.split(task=name)
        self.update()

    def preset(self):
        for name in PRESET:
            if not self.active(name):
                self.toggle(name)
        self.shell()

    def discover(self):
        self.data.discover()
        return True

    def update(self):
        nav, motors = self.data.readings()
        for widget, value in zip(self.values, nav + motors):
            widget.set_text(value)
        self.link.set_text("●   Gazebo GPS live" if nav[0] != "—" else "○   Waiting for GPS")
        for name, action in self.actions.items():
            action.set_label("Stop" if self.active(name) else "Start")
        count = sum(bool(p.task) for p in self.terms.panes)
        self.note.set_text(f"{count} managed tasks running\nView logs in Terminals.")
        return True

    def quit(self, *_):
        if self.terms.panes and not confirm(self, "Close all console terminals and interrupt their tasks?"):
            return True
        for pane in self.terms.panes:
            pane.closed = True
            pane.interrupt()
        self.ground.detach()
        self.data.close()
        return False


if __name__ == "__main__":
    window = Console()
    window.show_all()
    window.maximize()
    if "--no-qgc" not in sys.argv:
        window.ground.start(automatic=True)
    Gtk.main()
