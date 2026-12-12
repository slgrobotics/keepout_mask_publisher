"""Save edited zone geometry while retaining the YAML document's comments."""

from os.path import relpath
from pathlib import Path
from shutil import copymode
from tempfile import NamedTemporaryFile


class ZoneDocument:
    def __init__(self, path, text=None):
        self.path = path
        self.text = path.read_text(encoding='utf-8') if text is None else text

    def save(self, path, original, zones, zone_sources, point_sources, encode_point, active_keys):
        try:
            from ruamel.yaml import YAML
            from ruamel.yaml.comments import CommentedMap
            from ruamel.yaml.error import YAMLError
        except ImportError as exc:
            raise ValueError('Saving with comments requires ruamel.yaml (Ubuntu package python3-ruamel.yaml).') from exc

        path = path.resolve()
        if path == self.path.resolve() and path.read_text(encoding='utf-8') != self.text:
            raise ValueError('The YAML changed on disk. Use Save As to keep both versions.')

        yaml = YAML()
        yaml.preserve_quotes = True
        yaml.indent(mapping=2, sequence=4, offset=2)
        try:
            config = yaml.load(self.text)
        except YAMLError as exc:
            raise ValueError(f'Could not round-trip the original YAML: {exc}') from exc
        background = config.get('background_map')
        if background and path.parent != self.path.parent.resolve():
            image = Path(background['map_image']).expanduser()
            if not image.is_absolute():
                background['map_image'] = relpath(self.path.parent / image, path.parent)
        keep_out = config.setdefault('keep_out_zones', [])
        raw_zones = [config['keep_in_zone'], *keep_out]
        dual_keys = {'x', 'y', 'latitude', 'longitude'}
        use_dual = any(
            dual_keys <= point.keys()
            for raw in raw_zones
            for point in ([raw['center']] if raw['shape'] == 'circle' else raw['vertices'])
        )

        def update_point(mapping, point, dual):
            coordinates = encode_point(point, dual)
            # Clear stale alternate coordinates if their frame cannot be recovered.
            if dual:
                for key in dual_keys.difference(active_keys, coordinates):
                    mapping.pop(key, None)
            mapping.update(coordinates)

        def new_point(point, dual, flow=False):
            result = CommentedMap(encode_point(point, dual))
            if flow:
                result.fa.set_flow_style()
            return result

        retained_zones = set(zone_sources)
        for source_index in range(len(raw_zones) - 1, 0, -1):
            if source_index not in retained_zones:
                del keep_out[source_index - 1]

        for zone, source_index, vertices_sources in zip(zones, zone_sources, point_sources, strict=True):
            if source_index is None:
                raw = CommentedMap(name=zone.name, description=zone.description,
                                   shape=zone.shape, opacity=zone.opacity)
                if zone.shape == 'circle':
                    raw['center'] = new_point(zone.points[0], use_dual, flow=True)
                    raw['radius_m'] = round(zone.radius, 6)
                else:
                    raw['vertices'] = [new_point(point, use_dual, flow=True) for point in zone.points]
                keep_out.append(raw)
                continue

            before = original[source_index]
            raw = raw_zones[source_index]
            if zone.opacity != before.opacity:
                raw['opacity'] = zone.opacity
            if zone.shape == 'circle':
                if zone.radius != before.radius:
                    raw['radius_m'] = round(zone.radius, 6)
                if zone.points != before.points:
                    center = raw['center']
                    update_point(center, zone.points[0], dual_keys <= center.keys())
                continue

            vertices = raw['vertices']
            dual = any(dual_keys <= vertex.keys() for vertex in vertices)
            flow = bool(getattr(vertices[0], 'fa', None) and vertices[0].fa.flow_style())
            retained_vertices = set(vertices_sources)
            for source in range(len(vertices) - 1, -1, -1):
                if source not in retained_vertices:
                    del vertices[source]
            for slot, (source, point) in enumerate(zip(vertices_sources, zone.points, strict=True)):
                if source is None:
                    vertices.insert(slot, new_point(point, dual, flow))
                elif before.points[source] != point:
                    vertex = vertices[slot]
                    update_point(vertex, point, dual_keys <= vertex.keys())

        temporary = None
        try:
            with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                    prefix=f'.{path.name}.', delete=False) as stream:
                temporary = Path(stream.name)
                try:
                    yaml.dump(config, stream)
                except YAMLError as exc:
                    raise ValueError(f'Could not write the edited YAML: {exc}') from exc
            if path.exists():
                copymode(path, temporary)
            text = temporary.read_text(encoding='utf-8')
            temporary.replace(path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        return ZoneDocument(path, text)
