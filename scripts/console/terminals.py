"""VTE sessions and a tree of resizable GTK split panes."""
import os
import shlex
from pathlib import Path

import gi
gi.require_version("Vte", "2.91")
gi.require_version("Gtk", "3.0")
from gi.repository import Gdk, GLib, Gtk, Pango, Vte

ROOT = str(Path(__file__).resolve().parents[2])
TASKS = {
    "Baylands": "./scripts/sim.sh",
    "RGB camera": "bash scripts/console/wait_camera.sh",
    "Detection + tracking": "./scripts/detect.sh --track",
    "Stereo depth": "./scripts/depth.sh",
    "Registration": "./scripts/register_depth.sh",
    "Localization": "./scripts/localization.sh",
    "DDS agent": "./scripts/pose.sh agent",
    "Drone pose": "./scripts/pose.sh",
    "World coordinates": "./scripts/world.sh",
    "Geographic": "./scripts/geographic.sh",
    "Filter": "./scripts/filter.sh",
    "RViz": "./scripts/rviz.sh",
    "Gazebo topics": "gz topic -l",
    "ROS topics": "ros2 topic list",
    "Camera rate": "ros2 topic hz /camera/image_raw",
    "Build": "./scripts/build.sh",
    "Tests": "./scripts/test.sh",
}
for script in sorted(Path(ROOT, "scripts").glob("*.sh")):
    if script.stem not in {"console", "env", "camera_env"}:
        command = "./scripts/" + script.name
        if command not in TASKS.values():
            TASKS[script.name] = shlex.quote(command)


def button(label, action, tip=None):
    widget = Gtk.Button(label=label)
    widget.connect("clicked", lambda _: action())
    if tip:
        widget.set_tooltip_text(tip)
    return widget


class Pane(Gtk.Box):
    def __init__(self, owner, task=None):
        super().__init__(orientation=Gtk.Orientation.VERTICAL)
        self.owner = owner
        self.task = task
        self.pid = None
        self.closed = False
        bar = Gtk.Box(spacing=4, margin=5)
        self.pack_start(bar, False, False, 0)
        title = f"{ROOT}  ·  {task}" if task else ROOT
        self.title = Gtk.Label(label=title, xalign=0, ellipsize=Pango.EllipsizeMode.START)
        self.title.set_tooltip_text(ROOT)
        bar.pack_start(self.title, True, True, 3)
        self.menu = Gtk.ComboBoxText()
        self.menu.append_text("Files to run")
        for name in TASKS:
            self.menu.append_text(name)
        self.menu.set_active(0)
        self.menu.connect("changed", self.select)
        bar.add(self.menu)
        for label, action, tip in [
            ("◫", lambda: owner.split(self, Gtk.Orientation.HORIZONTAL), "Split left / right"),
            ("⬒", lambda: owner.split(self, Gtk.Orientation.VERTICAL), "Split top / bottom"),
            ("×", lambda: owner.remove_pane(self), "Close terminal"),
        ]:
            bar.add(button(label, action, tip))

        self.term = Vte.Terminal()
        self.term.set_size(36, 8)
        self.term.set_font(Pango.FontDescription("Monospace 11"))
        self.term.set_color_background(Gdk.RGBA(0, 0, 0, 1))
        self.term.set_scrollback_lines(10000)
        self.term.connect("child-exited", self.exited)
        self.term.connect("key-press-event", self.key)
        self.pack_start(self.term, True, True, 0)
        foot = Gtk.Box(spacing=4, margin=4)
        self.pack_start(foot, False, False, 0)
        self.entry = Gtk.Entry(placeholder_text="Command   ·   Enter to run")
        self.entry.connect("activate", self.run)
        foot.pack_start(self.entry, True, True, 0)
        foot.add(button("Ctrl+C", self.interrupt))
        self.run_button = button("Run", self.run)
        foot.add(self.run_button)

    def select(self, menu):
        command = TASKS.get(menu.get_active_text(), "")
        self.entry.set_text(command)
        self.entry.grab_focus()

    def key(self, term, event):
        mask = Gdk.ModifierType.CONTROL_MASK | Gdk.ModifierType.SHIFT_MASK
        if event.state & mask == mask:
            if event.keyval == Gdk.KEY_C:
                term.copy_clipboard_format(Vte.Format.TEXT)
                return True
            if event.keyval == Gdk.KEY_V:
                term.paste_clipboard()
                return True
        return False

    def spawn(self):
        self.pid = None
        self.run_button.set_sensitive(False)
        self.entry.set_sensitive(False)
        self.menu.set_sensitive(False)
        argv = ["/bin/bash", "--norc", "-i"]
        if self.task:
            command = TASKS[self.task]
            self.term.feed(("$ " + command + "\r\n").encode())
            argv = ["/bin/bash", "-c", "exec " + command]
        self.term.spawn_async(Vte.PtyFlags.DEFAULT, ROOT, argv, None,
                              GLib.SpawnFlags.DEFAULT, None, None, -1, None, self.started, None)

    def started(self, term, pid, error, data):
        if error:
            self.title.set_text(str(error))
            self.task = None
        else:
            self.pid = pid
            if not self.task:
                self.run_button.set_sensitive(True)
                self.entry.set_sensitive(True)
                self.menu.set_sensitive(True)

    def interrupt(self):
        if self.pid:
            self.term.feed_child(b"\x03")

    def run(self, *_):
        command = self.entry.get_text().strip()
        if not self.pid or not command:
            return
        if self.task or os.tcgetpgrp(self.term.get_pty().get_fd()) != self.pid:
            self.entry.set_placeholder_text("Terminal busy")
            self.entry.set_tooltip_text("Stop the current task first")
            self.entry.error_bell()
            return
        self.entry.set_tooltip_text(None)
        self.entry.set_placeholder_text("Command   ·   Enter to run")
        self.term.feed_child(b"\x01\x0bcd " + shlex.quote(ROOT).encode()
                             + b" && " + command.encode() + b"\r")
        self.menu.set_active(0)
        self.entry.set_text("")
        self.term.grab_focus()

    def exited(self, term, status):
        self.pid = None
        if self.closed:
            return
        if self.task:
            code = os.waitstatus_to_exitcode(status)
            self.title.set_text(f"{ROOT}  ·  {self.task}  ·  exit {code}")
            self.task = None
            self.spawn()
        else:
            self.owner.remove_pane(self)


class Terminals(Gtk.Box):
    def __init__(self):
        super().__init__()
        self.panes = []
        self.connect("destroy", self.shutdown)

    def shutdown(self, *_):
        for pane in self.panes:
            pane.closed = True

    def split(self, target=None, direction=None, task=None):
        pane = Pane(self, task)
        if self.panes:
            target = target or min(self.panes, key=self.depth)
            if direction is None:
                direction = (Gtk.Orientation.HORIZONTAL if self.depth(target) % 2 == 0
                             else Gtk.Orientation.VERTICAL)
            parent = target.get_parent()
            first = isinstance(parent, Gtk.Paned) and parent.get_child1() == target
            split = Gtk.Paned(orientation=direction, wide_handle=True)
            def center(widget, allocation):
                size = allocation.width if direction == Gtk.Orientation.HORIZONTAL else allocation.height
                if size > 1:
                    widget.disconnect(handler)
                    widget.set_position(size // 2)

            handler = split.connect("size-allocate", center)
            parent.remove(target)
            self.attach(parent, split, first)
            split.pack1(target, True, True)
            split.pack2(pane, True, True)
        else:
            self.pack_start(pane, True, True, 0)
        self.panes.append(pane)
        self.show_all()
        pane.spawn()
        pane.term.grab_focus()
        return pane

    def depth(self, pane):
        depth = 0
        while pane.get_parent() != self:
            pane = pane.get_parent()
            depth += 1
        return depth

    @staticmethod
    def attach(parent, widget, first):
        if isinstance(parent, Gtk.Paned):
            (parent.pack1 if first else parent.pack2)(widget, True, True)
        else:
            parent.pack_start(widget, True, True, 0)

    def remove_pane(self, pane):
        if pane.pid and not confirm(self, "Close this terminal and its running processes?"):
            return
        pane.closed = True
        self.panes.remove(pane)
        parent = pane.get_parent()
        pane.destroy()
        if isinstance(parent, Gtk.Paned):
            other = parent.get_child1() or parent.get_child2()
            grand = parent.get_parent()
            first = isinstance(grand, Gtk.Paned) and grand.get_child1() == parent
            parent.remove(other)
            parent.destroy()
            self.attach(grand, other, first)
        else:
            self.split()


def confirm(widget, message):
    dialog = Gtk.MessageDialog(transient_for=widget.get_toplevel(), modal=True,
                               buttons=Gtk.ButtonsType.OK_CANCEL, text=message)
    result = dialog.run()
    dialog.destroy()
    return result == Gtk.ResponseType.OK
