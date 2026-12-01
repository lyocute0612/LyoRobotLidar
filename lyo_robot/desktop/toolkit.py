"""Load the required GTK and GDK versions before importing their bindings."""

import gi

gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
from gi.repository import Gdk, GdkPixbuf, GLib, Gtk

__all__ = ["Gdk", "GdkPixbuf", "GLib", "Gtk"]
