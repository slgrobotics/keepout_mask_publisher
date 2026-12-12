#!/usr/bin/env python3
"""Assign geographic coordinates to pixels in a keepout YAML's background image.

With Tkinter, Pillow, and PyYAML installed, run from the package directory:

    python3 scripts/image_viewer.py

The default YAML is Dragger's test patrol config. Pass a YAML path to open a
different image. Click a pixel, enter its latitude and longitude in decimal
degrees, then add the anchor. The image fits the window on startup. Scroll
to zoom and middle-drag to pan. Copy the
generated reference_points block from the right panel and paste it under
background_map in the YAML. The viewer does not write the source YAML.
"""

import argparse
from dataclasses import dataclass
import logging
from math import floor
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

from PIL import Image, ImageTk
import yaml


LOGGER = logging.getLogger(__name__)
DEFAULT_YAML = (
    Path.home() / 'robot_ws/src/articubot_one/robots/dragger/config/keepout_test_patrol_world.yaml'
)


@dataclass(frozen=True)
class Anchor:
    x: int
    y: int
    latitude: float
    longitude: float

    @classmethod
    def at_pixel(cls, x, y, latitude, longitude):
        lat, lon = float(latitude), float(longitude)
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError('Latitude must be within ±90° and longitude within ±180°.')
        return cls(x, y, lat, lon)

    def yaml_line(self):
        return (f'    - {{x: {self.x}, y: {self.y}, latitude: {self.latitude:.12f}, '
                f'longitude: {self.longitude:.12f}}}')


def read_background(yaml_path):
    config = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    background = config['background_map']
    path = Path(background['map_image']).expanduser()
    if not path.is_absolute():
        path = yaml_path.parent / path
    with Image.open(path) as source:
        image = source.convert('RGBA')
    anchors = []
    for point in background.get('reference_points', []):
        x, y = point['x'], point['y']
        if type(x) is not int or type(y) is not int or not (0 <= x < image.width and 0 <= y < image.height):
            raise ValueError(f'Reference pixel ({x}, {y}) is outside the image or is not a whole pixel.')
        anchors.append(Anchor.at_pixel(x, y, point['latitude'], point['longitude']))
    LOGGER.info('yaml_file=%s image=%s width_px=%s height_px=%s', yaml_path, path, image.width, image.height)
    LOGGER.info('reference_points=%s', anchors)
    return image, anchors


class ImageViewer:
    def __init__(self, root, yaml_path):
        self.root = root
        self.image, self.anchors = read_background(yaml_path)
        self.center = self.image.width / 2, self.image.height / 2
        self.scale = 1.0
        self.fit_enabled = True
        self.photo = None
        self.last_view = None
        self.draw_job = None
        self.pending_pixel = None
        self.selected = None

        root.title(f'Image Reference Points — {yaml_path.name}')
        root.geometry('1120x720')
        root.minsize(720, 500)
        toolbar = ttk.Frame(root, padding=(10, 6))
        toolbar.pack(fill='x')
        ttk.Button(toolbar, text='Fit Image', command=self.fit).pack(side='left')
        ttk.Label(toolbar, text='Click a pixel to assign an anchor  ·  Scroll to zoom  ·  Middle-drag to pan'
                  ).pack(side='left', padx=12)

        panes = ttk.Panedwindow(root, orient='horizontal')
        panes.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(panes, background='#24262b', highlightthickness=0)
        sidebar = ttk.Frame(panes, padding=10, width=355)
        panes.add(self.canvas, weight=3)
        panes.add(sidebar, weight=1)

        self.pixel_label = ttk.Label(sidebar, text='Click the image to select a pixel')
        self.pixel_label.pack(anchor='w', pady=(0, 7))
        fields = ttk.Frame(sidebar)
        fields.pack(fill='x')
        self.latitude = tk.StringVar()
        self.longitude = tk.StringVar()
        for row, (name, value) in enumerate((('Latitude', self.latitude), ('Longitude', self.longitude))):
            ttk.Label(fields, text=name).grid(row=row, column=0, sticky='w', padx=(0, 8), pady=2)
            entry = ttk.Entry(fields, textvariable=value)
            entry.grid(row=row, column=1, sticky='ew', pady=2)
            entry.bind('<Return>', lambda _: self.apply_anchor())
            if row == 0:
                self.latitude_entry = entry
        fields.columnconfigure(1, weight=1)
        buttons = ttk.Frame(sidebar)
        buttons.pack(fill='x', pady=(5, 8))
        self.apply_button = ttk.Button(buttons, text='Add anchor', command=self.apply_anchor, state='disabled')
        self.apply_button.pack(side='left')
        self.remove_button = ttk.Button(buttons, text='Remove', command=self.remove_anchor, state='disabled')
        self.remove_button.pack(side='left', padx=6)

        anchor_frame = ttk.Frame(sidebar)
        anchor_frame.pack(fill='x')
        self.anchor_list = tk.Listbox(anchor_frame, height=6, width=36, exportselection=False)
        anchor_scroll = ttk.Scrollbar(anchor_frame, command=self.anchor_list.yview)
        self.anchor_list.configure(yscrollcommand=anchor_scroll.set)
        self.anchor_list.pack(side='left', fill='x', expand=True)
        anchor_scroll.pack(side='right', fill='y')
        self.anchor_list.bind('<<ListboxSelect>>', self.select_from_list)

        snippet_header = ttk.Frame(sidebar)
        snippet_header.pack(fill='x', pady=(12, 4))
        ttk.Label(snippet_header, text='YAML reference points').pack(side='left')
        ttk.Button(snippet_header, text='Copy YAML', command=self.copy).pack(side='right')
        snippet_frame = ttk.Frame(sidebar)
        snippet_frame.pack(fill='both', expand=True)
        self.snippet = tk.Text(snippet_frame, wrap='none', width=36, height=8)
        vertical = ttk.Scrollbar(snippet_frame, command=self.snippet.yview)
        horizontal = ttk.Scrollbar(snippet_frame, orient='horizontal', command=self.snippet.xview)
        self.snippet.configure(yscrollcommand=vertical.set, xscrollcommand=horizontal.set)
        self.snippet.grid(row=0, column=0, sticky='nsew')
        vertical.grid(row=0, column=1, sticky='ns')
        horizontal.grid(row=1, column=0, sticky='ew')
        snippet_frame.columnconfigure(0, weight=1)
        snippet_frame.rowconfigure(0, weight=1)

        self.status = ttk.Label(root, text=self.pixel_status(None), padding=(10, 5))
        self.status.pack(fill='x')
        self.canvas.bind('<Configure>', self.on_canvas_resize)
        self.canvas.bind('<Motion>', self.hover)
        self.canvas.bind('<Leave>', lambda _: self.status.configure(text=self.pixel_status(None)))
        self.canvas.bind('<Button-1>', self.pick_pixel)
        self.canvas.bind('<Button-2>', self.begin_pan)
        self.canvas.bind('<B2-Motion>', self.pan)
        for event in ('<MouseWheel>', '<Button-4>', '<Button-5>'):
            self.canvas.bind(event, self.zoom)
        self.refresh_anchors()

    def yaml_block(self):
        if not self.anchors:
            return '  reference_points: []\n'
        return '  reference_points:\n' + '\n'.join(anchor.yaml_line() for anchor in self.anchors) + '\n'

    def refresh_anchors(self):
        self.anchor_list.delete(0, 'end')
        for index, anchor in enumerate(self.anchors, start=1):
            self.anchor_list.insert('end', f'{index:>3}  ({anchor.x}, {anchor.y})  '
                                           f'{anchor.latitude:.6f}, {anchor.longitude:.6f}')
        self.snippet.configure(state='normal')
        self.snippet.delete('1.0', 'end')
        self.snippet.insert('1.0', self.yaml_block())
        self.snippet.configure(state='disabled')
        self.set_pending(self.pending_pixel, self.selected)
        self.schedule()

    def set_pending(self, pixel, index=None):
        self.pending_pixel, self.selected = pixel, index
        self.anchor_list.selection_clear(0, 'end')
        if index is not None:
            self.anchor_list.selection_set(index)
            self.anchor_list.see(index)
            anchor = self.anchors[index]
            self.latitude.set(f'{anchor.latitude:.12f}')
            self.longitude.set(f'{anchor.longitude:.12f}')
        else:
            self.latitude.set('')
            self.longitude.set('')
        self.pixel_label.configure(text=(f'Image pixel  X {pixel[0]}   Y {pixel[1]}' if pixel
                                         else 'Click the image to select a pixel'))
        self.apply_button.configure(text='Update anchor' if index is not None else 'Add anchor',
                                    state='normal' if pixel is not None else 'disabled')
        self.remove_button.configure(state='normal' if index is not None else 'disabled')
        self.schedule()

    def select_from_list(self, _event):
        selection = self.anchor_list.curselection()
        if selection:
            index = selection[0]
            anchor = self.anchors[index]
            self.set_pending((anchor.x, anchor.y), index)

    def pick_pixel(self, event):
        pixel = self.pixel_at(event.x, event.y)
        if pixel is None:
            return
        index = next((i for i, a in enumerate(self.anchors) if (a.x, a.y) == pixel), None)
        self.set_pending(pixel, index)
        self.latitude_entry.focus_set()

    def apply_anchor(self):
        if self.pending_pixel is None:
            return
        try:
            anchor = Anchor.at_pixel(*self.pending_pixel, self.latitude.get(), self.longitude.get())
        except ValueError:
            messagebox.showerror('Invalid coordinates', 'Enter decimal latitude (±90°) and longitude (±180°).',
                                 parent=self.root)
            return
        if self.selected is None:
            self.selected = len(self.anchors)
            self.anchors.append(anchor)
        else:
            self.anchors[self.selected] = anchor
        self.refresh_anchors()

    def remove_anchor(self):
        if self.selected is not None:
            del self.anchors[self.selected]
            self.pending_pixel = self.selected = None
            self.refresh_anchors()

    def copy(self):
        self.root.clipboard_clear()
        self.root.clipboard_append(self.yaml_block())
        self.status.configure(text=f'Copied {len(self.anchors)} reference point(s) to the clipboard')

    def on_canvas_resize(self, _event):
        if self.fit_enabled:
            self.fit()
        else:
            self.schedule()

    def fit(self):
        self.fit_enabled = True
        self.center = self.image.width / 2, self.image.height / 2
        self.scale = min(max(1, self.canvas.winfo_width() - 24) / self.image.width,
                         max(1, self.canvas.winfo_height() - 24) / self.image.height)
        self.schedule()

    def image_at(self, x, y):
        return (self.center[0] + (x - self.canvas.winfo_width() / 2) / self.scale,
                self.center[1] + (y - self.canvas.winfo_height() / 2) / self.scale)

    def pixel_at(self, x, y):
        px, py = map(floor, self.image_at(x, y))
        return (px, py) if 0 <= px < self.image.width and 0 <= py < self.image.height else None

    def pixel_status(self, pixel):
        size = f'{self.image.width} × {self.image.height} px'
        return f'Pixel X {pixel[0]}   Y {pixel[1]}    ·    {size}' if pixel else size

    def hover(self, event):
        self.status.configure(text=self.pixel_status(self.pixel_at(event.x, event.y)))

    def begin_pan(self, event):
        self.pan_start = event.x, event.y

    def pan(self, event):
        self.fit_enabled = False
        x, y = self.pan_start
        self.center = (self.center[0] - (event.x - x) / self.scale,
                       self.center[1] - (event.y - y) / self.scale)
        self.pan_start = event.x, event.y
        self.schedule()

    def zoom(self, event):
        self.fit_enabled = False
        before = self.image_at(event.x, event.y)
        factor = 1.25 if event.num == 4 or event.delta > 0 else 0.8
        self.scale = min(64, max(0.00001, self.scale * factor))
        after = self.image_at(event.x, event.y)
        self.center = tuple(c + a - b for c, a, b in zip(self.center, before, after))
        self.schedule()

    def schedule(self):
        if self.draw_job is None:
            self.draw_job = self.root.after(15, self.draw)

    def draw(self):
        self.draw_job = None
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        if width < 2 or height < 2:
            return
        left, top = self.image_at(0, 0)
        view = width, height, left, top, self.scale
        if self.last_view != view:
            step = 1 / self.scale
            rendered = self.image.transform(
                (width, height), Image.Transform.AFFINE, (step, 0, left, 0, step, top),
                resample=Image.Resampling.BILINEAR)
            self.photo = ImageTk.PhotoImage(rendered, master=self.root)
            self.last_view = view
        self.canvas.delete('all')
        self.canvas.create_image(0, 0, image=self.photo, anchor='nw')
        for index, anchor in enumerate(self.anchors):
            color = '#ffff00' if index == self.selected else '#ff00ff'
            self.draw_cross(anchor.x, anchor.y, left, top, color, str(index + 1))
        if self.pending_pixel is not None and self.selected is None:
            self.draw_cross(*self.pending_pixel, left, top, '#ffff00', '')

    def draw_cross(self, px, py, left, top, color, label):
        x = (px + 0.5 - left) * self.scale
        y = (py + 0.5 - top) * self.scale
        self.canvas.create_line(x - 7, y, x + 7, y, fill=color, width=2)
        self.canvas.create_line(x, y - 7, x, y + 7, fill=color, width=2)
        if label:
            self.canvas.create_text(x + 9, y - 8, text=label, fill=color, anchor='sw',
                                    font=('TkDefaultFont', 9, 'bold'))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('yaml_file', nargs='?', type=Path, default=DEFAULT_YAML,
                        help='YAML with background_map (default: Dragger test patrol config)')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    LOGGER.info('yaml_file=%s', args.yaml_file)
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        parser.exit(1, f'Could not open a Tk window: {exc}\n')
    try:
        ImageViewer(root, args.yaml_file.expanduser())
    except (OSError, yaml.YAMLError, ValueError, TypeError, KeyError, AttributeError) as exc:
        root.destroy()
        parser.exit(1, f'Could not open background image: {exc}\n')
    root.mainloop()


if __name__ == '__main__':
    main()
