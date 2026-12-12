#!/usr/bin/env python3
"""View and edit a keepout-mask YAML file in a desktop window without ROS.

From the package directory, with Tkinter, NumPy, and PyYAML installed, run:

    python3 scripts/keepout_mask_viewer.py /absolute/path/to/keepout.yaml

With no path, the viewer reopens the most recent YAML or shows a file chooser. The window shows the zone shapes, their
names and descriptions, and the highest opacity at each point. GPS coordinates
are shown in local east/north meters around the YAML origin or first boundary
point. Drag to pan, scroll to zoom, and use Fit to see all zones. Use the
Grid menu to choose 1 m or 10 m cells. The thick lines mark coordinate zero.
The rulers show distances in meters. The cursor also shows latitude and
longitude when the map has a geographic reference. A compass appears when
the YAML gives a world heading. Select editing tools in the second toolbar.
Remove Corner deletes a polygon vertex. Delete Zone removes a keep-out zone.
Undo or Ctrl+Z reverses edits made since opening or saving the file.
Save and Save As use ruamel.yaml to retain the original YAML comments.
Pillow displays a georeferenced image when the YAML specifies background_map.
Magenta crosses mark the image reference pixels.
On close, the viewer saves the window size, grid spacing, last opened YAML,
and its map view in ~/.ros/keepout_mask_viewer.json.
"""

import argparse
from dataclasses import dataclass, replace
import json
import logging
from math import atan2, ceil, cos, degrees, dist, floor, hypot, isfinite, log10, radians, sin, sqrt
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
import yaml

from keepout_yaml_document import ZoneDocument


LOGGER = logging.getLogger(__name__)
PALETTE = np.rint(np.linspace((247, 249, 249), (175, 41, 59), 101)).astype(np.uint8)


def enu_projector(latitude, longitude):
    """Convert between WGS84 coordinates and the local east/north tangent plane."""
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
        raise ValueError('Invalid geographic origin')
    a = 6378137.0
    e2 = 6.69437999014e-3
    axes = np.array([a, a, a * sqrt(1 - e2)])
    lat0, lon0 = map(radians, (latitude, longitude))
    east = np.array([-sin(lon0), cos(lon0), 0])
    north = np.array([-sin(lat0) * cos(lon0), -sin(lat0) * sin(lon0), cos(lat0)])
    up = np.array([cos(lat0) * cos(lon0), cos(lat0) * sin(lon0), sin(lat0)])

    def ecef(lat, lon):
        normal = a / sqrt(1 - e2 * sin(lat) ** 2)
        return normal * np.array([
            cos(lat) * cos(lon), cos(lat) * sin(lon), (1 - e2) * sin(lat),
        ])

    origin = ecef(lat0, lon0)

    def project(lat, lon):
        offset = ecef(radians(lat), radians(lon)) - origin
        return float(east @ offset), float(north @ offset)

    def unproject(x, y):
        # Intersect the local up line with the near side of the WGS84 ellipsoid.
        point = origin + x * east + y * north
        normalized = point / axes
        direction = up / axes
        linear = normalized @ direction
        constant = normalized @ normalized - 1
        discriminant = linear ** 2 - (direction @ direction) * constant
        if discriminant < 0:
            return None
        height = -constant / (linear + sqrt(discriminant))
        ex, ey, ez = point + height * up
        return degrees(atan2(ez, (1 - e2) * hypot(ex, ey))), degrees(atan2(ey, ex))

    return project, unproject


@dataclass(frozen=True)
class Zone:
    name: str
    description: str
    shape: str
    opacity: int
    points: tuple
    radius: float

    def contains(self, x, y):
        if self.shape == 'circle':
            cx, cy = self.points[0]
            return (x - cx) ** 2 + (y - cy) ** 2 <= self.radius ** 2

        inside = np.zeros((y.size, x.size), dtype=bool)
        for (x0, y0), (x1, y1) in zip(self.points, self.points[1:] + self.points[:1]):
            if y0 != y1:
                crosses = (y0 > y) != (y1 > y)
                inside ^= crosses & (x < x0 + (y - y0) * (x1 - x0) / (y1 - y0))
        return inside


def zone_points(zone):
    if zone['shape'] == 'circle':
        return [zone['center']]
    if zone['shape'] == 'polygon':
        return zone['vertices']
    raise ValueError(f"Unknown zone shape {zone['shape']!r}")


def geographic_reference(config, mode):
    origin = config.get('world_origin') or {}
    heading = float(origin['heading_deg']) if 'heading_deg' in origin else None
    if heading is not None and not isfinite(heading):
        raise ValueError('Invalid geographic origin heading')
    if mode == 'gps' and not {'latitude', 'longitude'} <= origin.keys():
        origin = zone_points(config['keep_in_zone'])[0]
    gps_origin = None
    to_enu = to_gps = None
    if {'latitude', 'longitude'} <= origin.keys():
        gps_origin = float(origin['latitude']), float(origin['longitude'])
        to_enu, to_gps = enu_projector(*gps_origin)

    return gps_origin, heading, to_enu, to_gps


def load_zones(path, config=None):
    if config is None:
        config = yaml.safe_load(path.read_text(encoding='utf-8'))
    mode = config.get('keepout_mask_publisher', {}).get('coordinate_mode', 'xy')
    keep_in = config['keep_in_zone']
    raw_zones = [keep_in, *config.get('keep_out_zones', [])]
    gps_origin, heading, to_enu, to_gps = geographic_reference(config, mode)

    if mode == 'gps':
        project = to_enu
        keys = 'latitude', 'longitude'
    elif mode == 'xy':
        project = lambda x, y: (x, y)
        keys = 'x', 'y'
        if to_gps is not None:
            yaw = radians(heading or 0.0)
            from_enu = to_gps

            def to_gps(x, y):
                east = x * cos(yaw) - y * sin(yaw)
                north = x * sin(yaw) + y * cos(yaw)
                return from_enu(east, north)
    else:
        raise ValueError('coordinate_mode must be gps or xy')

    zones = []
    for zone in raw_zones:
        name = zone['name']
        opacity = zone['opacity']
        if type(opacity) is not int or not 0 <= opacity <= 100:
            raise ValueError(f'{name} needs an integer opacity from 0 through 100')
        points = []
        for point in zone_points(zone):
            a, b = (float(point[key]) for key in keys)
            if not isfinite(a) or not isfinite(b) or (mode == 'gps' and (abs(a) > 90 or abs(b) > 180)):
                raise ValueError(f'{name} has invalid {mode.upper()} coordinates')
            points.append(project(a, b))
        radius = float(zone['radius_m']) if zone['shape'] == 'circle' else 0.0
        if zone['shape'] == 'circle' and (not isfinite(radius) or radius <= 0):
            raise ValueError(f'{name} needs a positive radius_m')
        if zone['shape'] == 'polygon' and len(set(points)) < 3:
            raise ValueError(f'{name} needs at least three distinct vertices')
        zones.append(Zone(name, zone['description'], zone['shape'], opacity, tuple(points), radius))
    LOGGER.info('file=%s world=%s coordinate_mode=%s gps_origin=%s heading_deg=%s',
                path, config.get('world'), mode, gps_origin, heading)
    for zone in zones:
        LOGGER.info('%s', zone)
    return mode, zones, to_gps, heading


class BackgroundMap:
    def __init__(self, image, anchors, heading, image_module):
        self.image = image
        self.image_module = image_module
        (x0, y0, east0, north0), (x1, y1, east1, north1) = anchors
        # Image coordinates and the projected coordinates both use a downwards Y
        # here. Complex multiplication applies one scale and a rotation.
        image_delta = complex(x1 - x0, y1 - y0)
        geographic_delta = complex(east1 - east0, north0 - north1)
        if not image_delta or abs(geographic_delta) < 1e-6:
            raise ValueError('Background reference points must be distinct in pixels and geography')
        enu_to_pixel = image_delta / geographic_delta
        self.pixel_offset = complex(x0 + 0.5, y0 + 0.5) - enu_to_pixel * complex(east0, -north0)
        self.world_to_pixel = enu_to_pixel * complex(cos(heading), -sin(heading))
        self.anchor_pixels = (complex(x0 + 0.5, y0 + 0.5), complex(x1 + 0.5, y1 + 0.5))
        self.cached_view = None
        self.cached_pixels = None

    def render(self, width, height, left, top, scale):
        viewport = width, height, left, top, scale
        if viewport != self.cached_view:
            step = self.world_to_pixel / scale
            origin = self.pixel_offset + self.world_to_pixel * complex(left, -top)
            # Pillow samples from the output canvas into the source image.
            affine = (step.real, -step.imag, origin.real,
                      step.imag, step.real, origin.imag)
            image = self.image.transform(
                (width, height), self.image_module.Transform.AFFINE, affine,
                resample=self.image_module.Resampling.BILINEAR)
            self.cached_pixels = np.asarray(image)
            self.cached_view = viewport
        return self.cached_pixels

    def blend(self, opacity, viewport):
        image = self.render(*viewport)
        visible = image[:, :, 3:4] / 255.0
        shade = opacity[:, :, None] * 0.006
        tinted = image[:, :, :3] * (1 - shade) + PALETTE[100] * shade
        return np.rint(tinted * visible + PALETTE[opacity] * (1 - visible)).astype(np.uint8)


def load_background(path, config, mode):
    raw = config.get('background_map')
    if raw is None:
        return None
    try:
        from PIL import Image
    except ImportError as exc:
        raise ValueError('Background images require Pillow (Ubuntu package python3-pil).') from exc

    image_path = Path(raw['map_image']).expanduser()
    if not image_path.is_absolute():
        image_path = path.parent / image_path
    _, heading, to_enu, _ = geographic_reference(config, mode)
    if to_enu is None:
        raise ValueError('A geographic world_origin is required for a background in XY mode.')
    references = raw['reference_points']
    if len(references) != 2:
        raise ValueError('Provide exactly two background reference points.')

    with Image.open(image_path) as source:
        image = source.convert('RGBA')
    anchors = []
    for ref in references:
        x, y, lat, lon = (float(ref[key]) for key in ('x', 'y', 'latitude', 'longitude'))
        if not (0 <= x < image.width and 0 <= y < image.height):
            raise ValueError('Background reference pixel is outside the image.')
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError('Invalid background reference latitude or longitude.')
        anchors.append((x, y, *to_enu(lat, lon)))
    LOGGER.info('background_map=%s size=%sx%s reference_points=%s',
                image_path, image.width, image.height, references)
    yaw = radians(heading or 0.0) if mode == 'xy' else 0.0
    return BackgroundMap(image, anchors, yaw, Image)


def simple_polygon(points):
    """Reject collapsed edges, zero area, and intersections between non-adjacent edges."""
    if len(set(points)) != len(points):
        return False
    edges = list(zip(points, points[1:] + points[:1]))
    if abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in edges)) <= 1e-8:
        return False

    def orientation(a, b, c):
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        return 0 if abs(cross) <= 1e-9 else (1 if cross > 0 else -1)

    def on_segment(a, b, c):
        return all(min(start, end) - 1e-9 <= point <= max(start, end) + 1e-9
                   for start, end, point in zip(a, b, c))

    for first, (a, b) in enumerate(edges):
        for second in range(first + 2, len(edges)):
            if first == 0 and second == len(edges) - 1:
                continue
            c, d = edges[second]
            ab_c, ab_d = orientation(a, b, c), orientation(a, b, d)
            cd_a, cd_b = orientation(c, d, a), orientation(c, d, b)
            if ab_c * ab_d < 0 and cd_a * cd_b < 0:
                return False
            if (ab_c == 0 and on_segment(a, b, c) or ab_d == 0 and on_segment(a, b, d)
                    or cd_a == 0 and on_segment(c, d, a) or cd_b == 0 and on_segment(c, d, b)):
                return False
    return True


def opacity_grid(zones, x, y):
    keep_in, *keep_out = zones
    values = np.where(keep_in.contains(x, y), 0, keep_in.opacity).astype(np.uint8)
    for zone in keep_out:
        np.maximum(values, zone.opacity, out=values, where=zone.contains(x, y))
    return values


class Viewer:
    def __init__(self, root):
        self.root = root
        root.title('Keepout Mask Viewer')
        self.state_file = Path.home() / '.ros' / 'keepout_mask_viewer.json'
        state = self.restore_state()
        saved_path = state.get('yaml_file')
        self.last_file = Path(saved_path) if isinstance(saved_path, str) and saved_path else None
        self.saved_view_path = self.last_file
        self.saved_view = state.get('map_view')
        root.geometry(self.restore_size(state.get('window_size')))
        root.minsize(650, 400)
        root.protocol('WM_DELETE_WINDOW', self.close)
        toolbar = ttk.Frame(root, padding=(10, 7))
        toolbar.pack(fill='x')
        ttk.Button(toolbar, text='Open YAML…', command=self.open_file).pack(side='left')
        ttk.Button(toolbar, text='Save', command=self.save_file).pack(side='left', padx=(8, 2))
        ttk.Button(toolbar, text='Save As…', command=lambda: self.save_file(save_as=True)).pack(side='left')
        root.bind('<Control-s>', lambda _: self.save_file())
        ttk.Button(toolbar, text='Fit', command=self.fit).pack(side='left', padx=8)
        ttk.Label(toolbar, text='Grid').pack(side='left', padx=(4, 5))
        self.grid_spacing = ttk.Combobox(toolbar, values=('1 m', '10 m'), state='readonly', width=5)
        spacing = state.get('grid_spacing')
        self.grid_spacing.set(spacing if spacing in ('1 m', '10 m') else '10 m')
        self.grid_spacing.pack(side='left')
        self.grid_spacing.bind('<<ComboboxSelected>>', lambda _: self.schedule())
        self.filename = ttk.Label(toolbar)
        self.filename.pack(side='left', padx=8)

        tools = ttk.Frame(root, padding=(10, 0, 10, 6))
        tools.pack(fill='x')
        self.tool = tk.StringVar(value='Pan')
        for label in ('Pan', 'Edit', 'Split Edge', 'Remove Corner', 'Add Square', 'Add Circle'):
            ttk.Radiobutton(tools, text=label, value=label, variable=self.tool).pack(side='left', padx=(0, 8))
        self.undo_button = ttk.Button(tools, text='Undo', command=self.undo, state='disabled')
        self.undo_button.pack(side='left', padx=(0, 8))
        root.bind('<Control-z>', lambda _: self.undo())

        panes = ttk.Panedwindow(root, orient='horizontal')
        panes.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(panes, background='#f7f9f9', highlightthickness=0)
        sidebar = ttk.Frame(panes, padding=10, width=260)
        panes.add(self.canvas, weight=3)
        panes.add(sidebar, weight=1)
        ttk.Label(sidebar, text='Zones', font=('TkDefaultFont', 12, 'bold')).pack(anchor='w')
        list_frame = ttk.Frame(sidebar)
        list_frame.pack(fill='x', pady=5)
        self.zone_list = tk.Listbox(list_frame, height=8, exportselection=False)
        scrollbar = ttk.Scrollbar(list_frame, command=self.zone_list.yview)
        self.zone_list.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right', fill='y')
        self.zone_list.pack(side='left', fill='x', expand=True)
        self.zone_list.bind('<<ListboxSelect>>', self.select_from_list)
        self.delete_button = ttk.Button(sidebar, text='Delete Zone', command=self.delete_zone,
                                        state='disabled')
        self.delete_button.pack(anchor='w', pady=(0, 4))
        opacity_row = ttk.Frame(sidebar)
        opacity_row.pack(fill='x', pady=(3, 8))
        ttk.Label(opacity_row, text='Opacity').pack(side='left')
        self.opacity = tk.StringVar()
        spin = ttk.Spinbox(opacity_row, from_=0, to=100, width=4, textvariable=self.opacity)
        spin.pack(side='left', padx=6)
        spin.bind('<Return>', lambda _: self.apply_opacity())
        ttk.Button(opacity_row, text='Apply', command=self.apply_opacity).pack(side='left')
        self.details = tk.Text(sidebar, width=32, height=6, wrap='word', relief='flat',
                               padx=5, pady=8, state='disabled')
        self.details.pack(fill='both', expand=True)
        self.status = ttk.Label(root, text='Open a keepout YAML file', padding=(10, 5))
        self.status.pack(fill='x')

        self.canvas.bind('<Configure>', lambda _: self.schedule())
        self.canvas.bind('<ButtonPress-1>', self.begin_action)
        self.canvas.bind('<B1-Motion>', self.drag_action)
        self.canvas.bind('<ButtonRelease-1>', self.finish_action)
        self.canvas.bind('<ButtonPress-2>', self.begin_pan)
        self.canvas.bind('<B2-Motion>', self.pan)
        self.canvas.bind('<Motion>', self.cursor)
        self.canvas.bind('<MouseWheel>', self.zoom)
        self.canvas.bind('<Button-4>', self.zoom)
        self.canvas.bind('<Button-5>', self.zoom)
        self.zones = []
        self.document = None
        self.selected = None
        self.drag = None
        self.preview = None
        self.dirty = False
        self.undo_stack = []
        self.center = (0.0, 0.0)
        self.scale = 1.0
        self.job = None
        self.image = None
        self.background = None

    def restore_state(self):
        try:
            state = json.loads(self.state_file.read_text(encoding='utf-8'))
            if not isinstance(state, dict):
                raise ValueError('Viewer settings must be a JSON object')
            return state
        except FileNotFoundError:
            size_file = self.state_file.with_name('keepout_mask_viewer_size')
            try:
                return {'window_size': size_file.read_text(encoding='ascii').strip()}
            except FileNotFoundError:
                pass
            except (OSError, ValueError) as exc:
                LOGGER.warning('Could not restore previous window size: %s', exc)
        except (OSError, ValueError) as exc:
            LOGGER.warning('Could not restore viewer settings: %s', exc)
        return {}

    @staticmethod
    def restore_size(size):
        if isinstance(size, str):
            try:
                width, height = map(int, size.split('x'))
                if width >= 650 and height >= 400:
                    return f'{width}x{height}'
            except ValueError:
                LOGGER.warning('Invalid saved window size: %s', size)
        return '1050x690'

    def close(self):
        if not self.confirm_discard():
            return
        if self.job is not None:
            self.root.after_cancel(self.job)
        state = {
            'window_size': f'{self.root.winfo_width()}x{self.root.winfo_height()}',
            'grid_spacing': self.grid_spacing.get(),
            'yaml_file': str(self.last_file) if self.last_file is not None else None,
        }
        if self.zones and self.last_file is not None:
            state['map_view'] = {
                'coordinate_mode': self.mode,
                'center': list(self.center),
                'pixels_per_meter': self.scale,
            }
        try:
            self.state_file.parent.mkdir(parents=True, exist_ok=True)
            self.state_file.write_text(json.dumps(state, indent=2) + '\n', encoding='utf-8')
        except OSError as exc:
            LOGGER.warning('Could not save viewer settings: %s', exc)
        self.root.destroy()

    def reopen_last_file(self):
        if self.last_file is not None:
            try:
                self.load(self.last_file)
                return
            except (OSError, yaml.YAMLError, ValueError, TypeError, KeyError, AttributeError) as exc:
                LOGGER.warning('Could not reopen %s: %s', self.last_file, exc)
                self.last_file = None
        self.open_file()

    def open_file(self):
        filename = filedialog.askopenfilename(
            parent=self.root, filetypes=[('YAML files', '*.yaml *.yml'), ('All files', '*')])
        if filename and self.confirm_discard():
            try:
                self.load(Path(filename))
            except (OSError, yaml.YAMLError, ValueError, TypeError, KeyError, AttributeError) as exc:
                LOGGER.error('%s', exc)
                messagebox.showerror('Could not open keepout YAML', str(exc), parent=self.root)

    def load(self, path):
        path = path.absolute()
        document = ZoneDocument(path)
        config = yaml.safe_load(document.text)
        mode, zones, to_gps, heading = load_zones(path, config)
        background_error = None
        try:
            background = load_background(path, config, mode)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
            LOGGER.warning('Could not load background for %s: %s', path, exc)
            background = None
            background_error = str(exc)
        reuse_view = bool(self.zones) and path == self.last_file and mode == self.mode
        self.mode, self.zones, self.to_gps, self.heading = mode, zones, to_gps, heading
        self.background = background
        self.has_world_origin = {'latitude', 'longitude'} <= (config.get('world_origin') or {}).keys()
        self.last_file = path
        self.document = document
        self.original_zones = tuple(zones)
        self.zone_sources = list(range(len(zones)))
        self.point_sources = [list(range(len(zone.points))) for zone in zones]
        self.selected = None
        self.drag = self.preview = None
        self.clear_undo()
        self.set_dirty(False)
        self.filename.configure(text=f'{path.name}  ·  {self.mode.upper()}')
        self.update_zone_list()
        self.status.configure(text='Drag to pan  ·  Scroll to zoom  ·  Darker red means higher opacity')
        if background_error:
            self.status.configure(text=f'Background unavailable: {background_error}')
        self.root.update_idletasks()
        if reuse_view or self.restore_map_view(path):
            self.schedule()
        else:
            self.fit()

    def restore_map_view(self, path):
        view = self.saved_view
        if path != self.saved_view_path or not isinstance(view, dict):
            return False
        if view.get('coordinate_mode') != self.mode:
            return False
        try:
            x, y = map(float, view['center'])
            scale = float(view['pixels_per_meter'])
        except (KeyError, TypeError, ValueError, OverflowError):
            return False
        if not all(isfinite(value) for value in (x, y, scale)) or scale <= 0:
            return False
        self.center = x, y
        self.scale = scale
        return True

    def fit(self):
        if not self.zones:
            return
        xmin = min(min(x for x, _ in z.points) - z.radius for z in self.zones)
        xmax = max(max(x for x, _ in z.points) + z.radius for z in self.zones)
        ymin = min(min(y for _, y in z.points) - z.radius for z in self.zones)
        ymax = max(max(y for _, y in z.points) + z.radius for z in self.zones)
        self.center = ((xmin + xmax) / 2, (ymin + ymax) / 2)
        self.scale = min(max(self.canvas.winfo_width() - 90, 1) / max(xmax - xmin, 1),
                         max(self.canvas.winfo_height() - 90, 1) / max(ymax - ymin, 1))
        self.schedule()

    def schedule(self):
        if self.job is None:
            self.job = self.root.after(15, self.draw)

    def world_at(self, x, y):
        cx, cy = self.center
        return (cx + (x - self.canvas.winfo_width() / 2) / self.scale,
                cy - (y - self.canvas.winfo_height() / 2) / self.scale)

    def draw(self):
        self.job = None
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        if not self.zones or min(width, height) < 2:
            return
        cx, cy = self.center
        x = cx + (np.arange(width) + 0.5 - width / 2) / self.scale
        y = cy - (np.arange(height)[:, None] + 0.5 - height / 2) / self.scale
        opacity = opacity_grid(self.zones, x, y)
        if self.background is None:
            rgb = PALETTE[opacity]
        else:
            left, top = self.world_at(0, 0)
            rgb = self.background.blend(opacity, (width, height, left, top, self.scale))
        ppm = f'P6\n{width} {height}\n255\n'.encode() + rgb.tobytes()
        self.image = tk.PhotoImage(data=ppm, format='PPM')
        self.canvas.delete('all')
        self.canvas.create_image(0, 0, image=self.image, anchor='nw')
        self.draw_grid(width, height)
        for zone in self.zones:
            points = [(width / 2 + (px - cx) * self.scale, height / 2 - (py - cy) * self.scale)
                      for px, py in zone.points]
            if zone.shape == 'circle':
                px, py = points[0]
                r = zone.radius * self.scale
                self.canvas.create_oval(px-r, py-r, px+r, py+r, outline='#422a34', width=2)
            else:
                self.canvas.create_polygon(points, outline='#422a34', width=2, fill='')
            px = sum(p[0] for p in points) / len(points)
            py = sum(p[1] for p in points) / len(points)
            if zone is self.zones[0]:
                px, py = min(p[0] for p in points), max(p[1] for p in points)
            self.canvas.create_text(px, py, text=zone.name, anchor='s', fill='#24151b',
                                    font=('TkDefaultFont', 9, 'bold'))
        self.draw_handles()
        self.draw_compass(width, height)
        self.draw_background_anchors()
        self.canvas.tag_raise('ruler')

    def draw_background_anchors(self):
        if self.background is None:
            return
        background = self.background
        screen_direction = abs(background.world_to_pixel) / background.world_to_pixel
        for pixel in background.anchor_pixels:
            world = (pixel - background.pixel_offset) / background.world_to_pixel
            x, y = self.canvas_at((world.real, -world.imag))
            for axis in (screen_direction, screen_direction * 1j):
                dx, dy = 9 * axis.real, 9 * axis.imag
                self.canvas.create_line(x - dx, y - dy, x + dx, y + dy,
                                        fill='#ff00ff', width=3, capstyle='round',
                                        tags='background_anchor')

    def draw_compass(self, width, height):
        if self.heading is None or width < 180 or height < 170:
            return
        cx, cy = width - 62, height - 91
        tag = 'compass'
        ink = '#322832'
        self.canvas.create_rectangle(cx - 50, cy - 48, cx + 50, cy + 53,
                                     fill='#f7f9f9', outline='#897780', tags=tag)
        self.canvas.create_oval(cx - 31, cy - 31, cx + 31, cy + 31,
                                outline='#897780', tags=tag)

        # In an XY view, rotate true bearings into the configured world frame.
        # In a GPS view, the projected east/north axes already give true bearings.
        rotation = -self.heading if self.mode == 'xy' else 0.0

        def position(bearing, radius):
            angle = radians(bearing)
            return cx + cos(angle) * radius, cy - sin(angle) * radius

        for letter, bearing in [('E', 0), ('N', 90), ('W', 180), ('S', 270)]:
            self.canvas.create_text(*position(bearing + rotation, 39), text=letter,
                                    fill=ink, font=('TkDefaultFont', 8, 'bold'), tags=tag)
        self.canvas.create_line(cx, cy, *position(90 + rotation, 27), arrow='last',
                                width=3, fill='#235568', tags=(tag, 'compass_north'))
        self.canvas.create_line(cx, cy, *position(self.heading + rotation, 19), arrow='last',
                                width=2, fill='#9a4029', tags=(tag, 'compass_heading'))
        self.canvas.create_text(cx, cy + 46, text=f'World +X  {self.heading:g}°',
                                fill='#9a4029', font=('TkDefaultFont', 8), tags=tag)

    def draw_grid(self, width, height):
        meters = int(self.grid_spacing.get().split()[0])
        spacing = meters * self.scale
        left, top = self.world_at(0, 0)
        right, bottom = self.world_at(width, height)
        grid_style = {'fill': '#897780', 'width': 1, 'tags': 'meter_grid'}
        if spacing >= 4:
            for line in range(ceil(left / meters), floor(right / meters) + 1):
                x = (line * meters - left) * self.scale
                self.canvas.create_line(x, 0, x, height, **grid_style)
            for line in range(ceil(bottom / meters), floor(top / meters) + 1):
                y = (top - line * meters) * self.scale
                self.canvas.create_line(0, y, width, y, **grid_style)

        axis_style = {'fill': '#322832', 'width': 3, 'tags': 'world_axis'}
        if left <= 0 <= right:
            x = -left * self.scale
            self.canvas.create_line(x, 0, x, height, **axis_style)
        if bottom <= 0 <= top:
            y = top * self.scale
            self.canvas.create_line(0, y, width, y, **axis_style)
        self.draw_rulers(width, height, meters, left, top)

    def draw_rulers(self, width, height, meters, left, top):
        ruler_width = 55
        ruler_y = height - 26
        self.canvas.create_rectangle(0, 0, ruler_width, height, fill='#f7f9f9', width=0, tags='ruler')
        self.canvas.create_rectangle(ruler_width, ruler_y, width, height,
                                     fill='#f7f9f9', width=0, tags='ruler')
        ink = '#322832'
        self.canvas.create_line(ruler_width, 0, ruler_width, ruler_y, fill=ink, tags='ruler')
        self.canvas.create_line(ruler_width, ruler_y, width, ruler_y, fill=ink, tags='ruler')
        label_factor = max(1, 50 / (meters * self.scale))
        decade = 10 ** floor(log10(label_factor))
        label_step = meters * next(decade * k for k in (1, 2, 5, 10) if decade * k >= label_factor)
        tick_step = meters if meters * self.scale >= 4 else label_step
        min_x, min_y = self.world_at(ruler_width, ruler_y)
        max_x, _ = self.world_at(width, 0)
        text_style = {'fill': ink, 'font': ('TkDefaultFont', 8), 'tags': 'ruler'}
        for index in range(ceil(min_x / tick_step), floor(max_x / tick_step) + 1):
            value = index * tick_step
            x = (value - left) * self.scale
            major = value % label_step == 0
            self.canvas.create_line(x, ruler_y, x, ruler_y + (7 if major else 4), fill=ink, tags='ruler')
            if major and ruler_width + 22 <= x <= width - 22:
                self.canvas.create_text(x, ruler_y + 9, text=str(value), anchor='n', **text_style)

        for index in range(ceil(min_y / tick_step), floor(top / tick_step) + 1):
            value = index * tick_step
            y = (top - value) * self.scale
            major = value % label_step == 0
            self.canvas.create_line(ruler_width - (7 if major else 4), y,
                                    ruler_width, y, fill=ink, tags='ruler')
            if major and 9 <= y <= ruler_y - 9:
                self.canvas.create_text(ruler_width - 10, y, text=str(value), anchor='e', **text_style)

        axes = 'E / N' if self.mode == 'gps' else 'X / Y'
        self.canvas.create_text(ruler_width / 2, ruler_y + 12, text=f'{axes} (m)', **text_style)

    def update_zone_list(self):
        self.zone_list.delete(0, 'end')
        for index, zone in enumerate(self.zones):
            self.zone_list.insert('end', f"{'In' if index == 0 else 'Out'}   {zone.name}")
        self.select_zone(self.selected)

    def select_zone(self, index):
        self.selected = index
        self.delete_button.configure(state='normal' if index is not None and index > 0 else 'disabled')
        self.zone_list.selection_clear(0, 'end')
        self.details.configure(state='normal')
        self.details.delete('1.0', 'end')
        if index is not None:
            zone = self.zones[index]
            self.zone_list.selection_set(index)
            self.zone_list.see(index)
            self.details.insert('end', zone.description)
            self.opacity.set(str(zone.opacity))
        else:
            self.opacity.set('')
        self.details.configure(state='disabled')
        self.schedule()

    def select_from_list(self, _event):
        selection = self.zone_list.curselection()
        if selection:
            self.select_zone(selection[0])

    def set_dirty(self, dirty):
        self.dirty = dirty
        self.root.title(f"{'• ' if dirty else ''}Keepout Mask Viewer")

    def remember_edit(self, before_drag=None):
        zones = self.zones.copy()
        if before_drag is not None:
            zones[self.selected] = before_drag
        sources = [indices.copy() for indices in self.point_sources]
        self.undo_stack.append((zones, self.zone_sources.copy(), sources, self.selected))
        self.undo_button.configure(state='normal')

    def clear_undo(self):
        self.undo_stack.clear()
        self.undo_button.configure(state='disabled')

    def undo(self):
        if self.undo_stack and self.drag is None:
            self.zones, self.zone_sources, self.point_sources, self.selected = self.undo_stack.pop()
            self.update_zone_list()
            self.set_dirty(tuple(self.zones) != self.original_zones)
            if not self.undo_stack:
                self.undo_button.configure(state='disabled')
        return 'break'

    def apply_opacity(self):
        if self.selected is None:
            return
        try:
            value = int(self.opacity.get())
            if not 0 <= value <= 100:
                raise ValueError
        except ValueError:
            messagebox.showerror('Invalid opacity', 'Enter an integer from 0 to 100.', parent=self.root)
            return
        zone = self.zones[self.selected]
        if zone.opacity != value:
            self.remember_edit()
            self.zones[self.selected] = replace(zone, opacity=value)
            self.set_dirty(True)
            self.schedule()

    def confirm_discard(self):
        if not self.dirty:
            return True
        answer = messagebox.askyesnocancel(
            'Unsaved edits', 'Save changes before leaving this YAML?', parent=self.root)
        if answer is None:
            return False
        return self.save_file() if answer else True

    def save_file(self, save_as=False):
        if self.document is None:
            return False
        target = self.document.path
        if save_as:
            filename = filedialog.asksaveasfilename(
                parent=self.root, initialdir=target.parent, initialfile=target.name,
                defaultextension='.yaml', filetypes=[('YAML files', '*.yaml *.yml')])
            if not filename:
                return False
            target = Path(filename)

        try:
            active = ('latitude', 'longitude') if self.mode == 'gps' else ('x', 'y')
            document = self.document.save(
                target, self.original_zones, self.zones, self.zone_sources, self.point_sources,
                self.encode_point, active)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            LOGGER.error('Could not save %s: %s', target, exc)
            messagebox.showerror('Could not save keepout YAML', str(exc), parent=self.root)
            return False

        self.document = document
        self.last_file = document.path
        self.original_zones = tuple(self.zones)
        self.zone_sources = list(range(len(self.zones)))
        self.point_sources = [list(range(len(zone.points))) for zone in self.zones]
        self.clear_undo()
        self.set_dirty(False)
        self.filename.configure(text=f'{self.last_file.name}  ·  {self.mode.upper()}')
        self.status.configure(text=f'Saved {self.last_file}')
        return True

    def encode_point(self, point, dual):
        x, y = point
        coordinates = {}
        if self.mode == 'gps' or (dual and self.to_gps is not None):
            gps = self.to_gps(x, y)
            if gps is None:
                raise ValueError('The edited point is outside the local GPS projection.')
            coordinates.update(latitude=round(gps[0], 12), longitude=round(gps[1], 12))
        if self.mode == 'gps' and dual and self.has_world_origin:
            yaw = radians(self.heading or 0.0)
            x, y = x * cos(yaw) + y * sin(yaw), -x * sin(yaw) + y * cos(yaw)
            coordinates.update(x=round(x, 6), y=round(y, 6))
        if self.mode == 'xy':
            coordinates.update(x=round(x, 6), y=round(y, 6))
        return coordinates

    def canvas_at(self, point):
        x, y = point
        cx, cy = self.center
        return (self.canvas.winfo_width() / 2 + (x - cx) * self.scale,
                self.canvas.winfo_height() / 2 - (y - cy) * self.scale)

    def picked_zone(self, point):
        x, y = point
        order = list(reversed(range(len(self.zones))))
        if self.selected is not None:
            order.remove(self.selected)
            order.insert(0, self.selected)
        x_values, y_values = np.array([x]), np.array([[y]])
        for index in order:
            if self.zones[index].contains(x_values, y_values).item():
                return index
        return None

    def begin_action(self, event):
        self.drag = None
        if not self.zones or self.tool.get() == 'Pan':
            self.begin_pan(event)
            return
        pointer = self.world_at(event.x, event.y)
        tool = self.tool.get()
        if tool in ('Add Square', 'Add Circle'):
            self.drag = ('new', pointer, tool)
            return
        if tool == 'Split Edge':
            self.split_edge(pointer)
            return
        if tool == 'Remove Corner':
            self.remove_corner(pointer)
            return

        if self.selected is not None:
            zone = self.zones[self.selected]
            if zone.shape == 'circle':
                x, y = zone.points[0]
                if dist(pointer, (x + zone.radius, y)) * self.scale <= 10:
                    self.drag = ('radius', pointer, zone)
                    return
            else:
                for index, point in enumerate(zone.points):
                    if dist(pointer, point) * self.scale <= 10:
                        self.drag = ('vertex', pointer, zone, index)
                        return

        picked = self.picked_zone(pointer)
        if picked is not None:
            self.select_zone(picked)
            self.drag = ('move', pointer, self.zones[picked])

    def drag_action(self, event):
        if self.tool.get() == 'Pan' or not self.zones:
            self.pan(event)
            return
        if self.drag is None:
            return
        action, start, original, *vertex = self.drag
        pointer = self.world_at(event.x, event.y)
        dx, dy = pointer[0] - start[0], pointer[1] - start[1]
        if action == 'new':
            self.preview = self.new_zone(original, start, hypot(dx, dy))
        elif action == 'move':
            self.zones[self.selected] = replace(
                original, points=tuple((x + dx, y + dy) for x, y in original.points))
        elif action == 'vertex':
            index = vertex[0]
            x, y = original.points[index]
            points = list(original.points)
            points[index] = (x + dx, y + dy)
            self.zones[self.selected] = replace(original, points=tuple(points))
        else:
            radius = max(0.05, original.radius + dist(original.points[0], pointer)
                         - dist(original.points[0], start))
            self.zones[self.selected] = replace(original, radius=radius)
        self.schedule()

    def finish_action(self, event):
        if self.drag is None:
            return
        self.drag_action(event)
        action, start, original, *_ = self.drag
        self.drag = None
        if action == 'new':
            zone, self.preview = self.preview, None
            if dist(start, self.world_at(event.x, event.y)) * self.scale >= 5 and zone is not None:
                self.remember_edit()
                self.zones.append(zone)
                self.zone_sources.append(None)
                self.point_sources.append([None] * len(zone.points))
                self.selected = len(self.zones) - 1
                self.update_zone_list()
                self.set_dirty(True)
        else:
            zone = self.zones[self.selected]
            if action == 'vertex' and not simple_polygon(zone.points):
                self.zones[self.selected] = original
                self.status.configure(text='Vertex move canceled because it would cross or collapse an edge')
            elif zone != original:
                self.remember_edit(before_drag=original)
                self.set_dirty(True)
        self.schedule()

    def split_edge(self, pointer):
        if self.selected is None or self.zones[self.selected].shape != 'polygon':
            self.status.configure(text='Select a polygon in the Zones list, then click near an edge')
            return
        zone = self.zones[self.selected]
        candidates = []
        for index, (start, end) in enumerate(zip(zone.points, zone.points[1:] + zone.points[:1])):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length_sq = dx * dx + dy * dy
            if length_sq:
                ratio = ((pointer[0] - start[0]) * dx + (pointer[1] - start[1]) * dy) / length_sq
                if 0 < ratio < 1:
                    point = (start[0] + ratio * dx, start[1] + ratio * dy)
                    if min(dist(point, start), dist(point, end)) * self.scale >= 4:
                        candidates.append((dist(pointer, point), index + 1, point))
        if not candidates or min(candidates)[0] * self.scale > 12:
            self.status.configure(text='Click closer to the middle of a polygon edge')
            return
        _, index, point = min(candidates)
        self.remember_edit()
        self.zones[self.selected] = replace(zone, points=zone.points[:index] + (point,) + zone.points[index:])
        self.point_sources[self.selected].insert(index, None)
        self.set_dirty(True)
        self.schedule()

    def delete_zone(self):
        if self.selected is None or self.selected == 0 or self.drag is not None:
            return
        self.remember_edit()
        index = self.selected
        del self.zones[index]
        del self.zone_sources[index]
        del self.point_sources[index]
        self.selected = min(index, len(self.zones) - 1)
        self.update_zone_list()
        self.set_dirty(True)

    def remove_corner(self, pointer):
        if self.selected is None or self.zones[self.selected].shape != 'polygon':
            self.status.configure(text='Select a polygon in the Zones list, then click a corner')
            return
        zone = self.zones[self.selected]
        index = min(range(len(zone.points)), key=lambda i: dist(zone.points[i], pointer))
        if dist(zone.points[index], pointer) * self.scale > 10:
            self.status.configure(text='Click closer to a polygon corner')
            return
        if len(zone.points) <= 3:
            self.status.configure(text='A polygon needs at least three corners')
            return
        points = zone.points[:index] + zone.points[index + 1:]
        if not simple_polygon(points):
            self.status.configure(text='That corner cannot be removed without crossing or collapsing an edge')
            return
        self.remember_edit()
        self.zones[self.selected] = replace(zone, points=points)
        del self.point_sources[self.selected][index]
        self.set_dirty(True)
        self.schedule()

    def new_zone(self, tool, center, radius):
        square = tool == 'Add Square'
        shape = 'polygon' if square else 'circle'
        label = 'Square' if square else 'Circle'
        names = {zone.name for zone in self.zones}
        index = 1
        while f'{label} {index}' in names:
            index += 1
        radius = max(0.05, radius)
        x, y = center
        points = (
            ((x - radius, y - radius), (x + radius, y - radius),
             (x + radius, y + radius), (x - radius, y + radius))
            if square else (center,)
        )
        return Zone(f'{label} {index}', f'Keep-out {label.lower()}.', shape, 100,
                    points, 0.0 if square else radius)

    def draw_handles(self):
        if self.selected is not None:
            zone = self.zones[self.selected]
            points = zone.points
            if zone.shape == 'circle':
                x, y = points[0]
                points = ((x + zone.radius, y),)
                self.canvas.create_line(*self.canvas_at((x, y)), *self.canvas_at(points[0]),
                                        fill='#235568', width=2)
            for point in points:
                x, y = self.canvas_at(point)
                self.canvas.create_rectangle(x - 4, y - 4, x + 4, y + 4,
                                             fill='white', outline='#235568', width=2)
        if self.preview is None:
            return
        zone = self.preview
        if zone.shape == 'circle':
            x, y = self.canvas_at(zone.points[0])
            radius = zone.radius * self.scale
            self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius,
                                    outline='#235568', width=2, dash=(4, 3))
        else:
            self.canvas.create_polygon([self.canvas_at(p) for p in zone.points],
                                       outline='#235568', fill='', width=2, dash=(4, 3))

    def begin_pan(self, event):
        self.pointer = event.x, event.y

    def pan(self, event):
        x, y = self.pointer
        cx, cy = self.center
        self.center = (cx - (event.x - x) / self.scale, cy + (event.y - y) / self.scale)
        self.pointer = event.x, event.y
        self.schedule()

    def zoom(self, event):
        if not self.zones:
            return
        before_x, before_y = self.world_at(event.x, event.y)
        inward = event.num == 4 or event.delta > 0
        self.scale = min(10000, max(0.00001, self.scale * (1.25 if inward else 0.8)))
        after_x, after_y = self.world_at(event.x, event.y)
        cx, cy = self.center
        self.center = cx + before_x - after_x, cy + before_y - after_y
        self.schedule()

    def cursor(self, event):
        if not self.zones:
            return
        x, y = self.world_at(event.x, event.y)
        coords = self.to_gps(x, y) if self.to_gps is not None else None
        geographic = ('Lat/Lon unavailable' if coords is None
                      else f'Lat {coords[0]:.7f}°   Lon {coords[1]:.7f}°')
        cost = opacity_grid(self.zones, np.array([x]), np.array([[y]])).item()
        self.status.configure(
            text=f'X {x:.2f} m   Y {y:.2f} m   ·   {geographic}   ·   Opacity {cost}/100')



def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('yaml_file', nargs='?', type=Path, help='keepout YAML file to open')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    LOGGER.info('yaml_file=%s', args.yaml_file)
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        parser.exit(1, f'Could not open a Tk window: {exc}\n')
    viewer = Viewer(root)
    if args.yaml_file:
        try:
            viewer.load(args.yaml_file.expanduser())
        except (OSError, yaml.YAMLError, ValueError, TypeError, KeyError, AttributeError) as exc:
            root.destroy()
            parser.exit(1, f'Could not read keepout YAML: {exc}\n')
    else:
        root.after_idle(viewer.reopen_last_file)
    root.mainloop()


if __name__ == '__main__':
    main()
