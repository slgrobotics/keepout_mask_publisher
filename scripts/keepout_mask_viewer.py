#!/usr/bin/env python3
"""View a keepout-mask YAML file in a desktop window without ROS.

From the package directory, with Tkinter, NumPy, and PyYAML installed, run:

    python3 scripts/keepout_mask_viewer.py /absolute/path/to/keepout.yaml

With no path, the viewer reopens the most recent YAML or shows a file chooser. The window shows the zone shapes, their
names and descriptions, and the highest opacity at each point. GPS coordinates
are shown in local east/north meters around the YAML origin or first boundary
point. Drag to pan, scroll to zoom, and use Fit to see all zones. Use the
Grid menu to choose 1 m or 10 m cells. The thick lines mark coordinate zero.
The rulers show distances in meters. The cursor also shows latitude and
longitude when the map has a geographic reference. A compass appears when
the YAML gives a world heading.
On close, the viewer saves the window size, grid spacing, last opened YAML,
and its map view in ~/.ros/keepout_mask_viewer.json.
"""

import argparse
from dataclasses import dataclass
import json
import logging
from math import atan2, ceil, cos, degrees, floor, hypot, isfinite, log10, radians, sin, sqrt
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
import yaml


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


def load_zones(path):
    with path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    mode = config.get('keepout_mask_publisher', {}).get('coordinate_mode', 'xy')
    keep_in = config['keep_in_zone']
    raw_zones = [keep_in, *config.get('keep_out_zones', [])]
    origin = config.get('world_origin') or {}
    heading = float(origin['heading_deg']) if 'heading_deg' in origin else None
    if heading is not None and not isfinite(heading):
        raise ValueError('Invalid geographic origin heading')
    if mode == 'gps' and not {'latitude', 'longitude'} <= origin.keys():
        origin = zone_points(keep_in)[0]
    gps_origin = None
    to_gps = None
    if {'latitude', 'longitude'} <= origin.keys():
        gps_origin = float(origin['latitude']), float(origin['longitude'])
        to_enu, to_gps = enu_projector(*gps_origin)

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
        ttk.Button(toolbar, text='Fit', command=self.fit).pack(side='left', padx=8)
        ttk.Label(toolbar, text='Grid').pack(side='left', padx=(4, 5))
        self.grid_spacing = ttk.Combobox(toolbar, values=('1 m', '10 m'), state='readonly', width=5)
        spacing = state.get('grid_spacing')
        self.grid_spacing.set(spacing if spacing in ('1 m', '10 m') else '10 m')
        self.grid_spacing.pack(side='left')
        self.grid_spacing.bind('<<ComboboxSelected>>', lambda _: self.schedule())
        self.filename = ttk.Label(toolbar)
        self.filename.pack(side='left', padx=8)

        panes = ttk.Panedwindow(root, orient='horizontal')
        panes.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(panes, background='#f7f9f9', highlightthickness=0)
        sidebar = ttk.Frame(panes, padding=10, width=260)
        panes.add(self.canvas, weight=3)
        panes.add(sidebar, weight=1)
        ttk.Label(sidebar, text='Zones', font=('TkDefaultFont', 12, 'bold')).pack(anchor='w')
        self.details = tk.Text(sidebar, width=32, wrap='word', relief='flat', padx=5, pady=8)
        scrollbar = ttk.Scrollbar(sidebar, command=self.details.yview)
        self.details.configure(yscrollcommand=scrollbar.set, state='disabled')
        scrollbar.pack(side='right', fill='y')
        self.details.pack(fill='both', expand=True)
        self.status = ttk.Label(root, text='Open a keepout YAML file', padding=(10, 5))
        self.status.pack(fill='x')

        self.canvas.bind('<Configure>', lambda _: self.schedule())
        self.canvas.bind('<ButtonPress-1>', self.begin_pan)
        self.canvas.bind('<B1-Motion>', self.pan)
        self.canvas.bind('<Motion>', self.cursor)
        self.canvas.bind('<MouseWheel>', self.zoom)
        self.canvas.bind('<Button-4>', self.zoom)
        self.canvas.bind('<Button-5>', self.zoom)
        self.zones = []
        self.center = (0.0, 0.0)
        self.scale = 1.0
        self.job = None
        self.image = None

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
        if filename:
            try:
                self.load(Path(filename))
            except (OSError, yaml.YAMLError, ValueError, TypeError, KeyError, AttributeError) as exc:
                LOGGER.error('%s', exc)
                messagebox.showerror('Could not open keepout YAML', str(exc), parent=self.root)

    def load(self, path):
        path = path.absolute()
        mode, zones, to_gps, heading = load_zones(path)
        reuse_view = bool(self.zones) and path == self.last_file and mode == self.mode
        self.mode, self.zones, self.to_gps, self.heading = mode, zones, to_gps, heading
        self.last_file = path
        self.filename.configure(text=f'{path.name}  ·  {self.mode.upper()}')
        self.details.configure(state='normal')
        self.details.delete('1.0', 'end')
        for i, zone in enumerate(self.zones):
            kind = 'Keep in' if i == 0 else 'Keep out'
            side = 'outside' if i == 0 else 'inside'
            self.details.insert('end', f'{zone.name}\n', ('name',))
            self.details.insert('end', f'{kind} · {zone.shape} · {zone.opacity}/100 {side}\n')
            self.details.insert('end', f'{zone.description}\n\n')
        self.details.tag_configure('name', font=('TkDefaultFont', 10, 'bold'))
        self.details.configure(state='disabled')
        self.status.configure(text='Drag to pan  ·  Scroll to zoom  ·  Darker red means higher opacity')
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
        rgb = PALETTE[opacity_grid(self.zones, x, y)]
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
        self.draw_compass(width, height)
        self.canvas.tag_raise('ruler')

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
