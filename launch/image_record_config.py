# Copyright 2026 usb_cam Authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Per-camera recording parameters for the cpp_video_stream component.

The recording configuration lives in ``/map/config/usb_cam/image_record.yaml``.
When it is missing, the package default (``config/image_record.yaml``) is
copied there so every robot has an editable, persistent copy:

    /**:
        ros__parameters:
          recorders:
            - name: rgb_camera_front
              record_topic: rgb_camera_front/compressed
              stream_name: camera1
              stream_enable_topic: camera1/stream_enable
              video_dir: /data/camera1/videos_cpp
              video_width: 640        # optional
              video_height: 480       # optional
              is_compressed_image: true   # optional, inferred from the topic
              disk_usage_threshold: 85.0  # optional; else env DISK_USAGE_THRESHOLD / 85.0

If ``/map`` is missing or read-only the package default is used with a warning,
so a camera problem cannot take the camera group down.

``camera.launch.py`` loads this file when ``USB_CAM_CONTAINER_COMPONENTS``
contains ``stream`` and turns each entry into the flat parameters that
``cpp_video_stream::ImageStreamNode`` expects (``stream_topic``,
``stream_name``, ...).  Whether the recorder is fused into the camera container
depends on ``record_topic``:

* topic equals the camera's own ``image_raw`` / ``compressed`` topic and the
  camera publishes it (``pub_raw`` / ``pub_compressed`` + ``mjpeg2rgb``) ->
  recorder component inside the camera container;
* topic equals a camera topic the configuration disables, or any other topic
  under the camera's own prefix -> configuration error (fail fast);
* topic belongs to another prefix (produced elsewhere) -> the recorder runs as
  an independent process next to the camera.

The container timezone is not part of this file: the launch passes the external
``TZ`` through and defaults it to ``Asia/Shanghai`` when unset.  Likewise
``VIDEO_SAVE_DAYS`` defaults to ``5.0`` when the deployment does not set it;
``PRODUCT_ID`` / ``RTMP_SERVER_ADDRESS`` / ``RTMP_VIDEO_SECRET`` are read by
``cpp_video_stream`` from the process environment.

``DISK_USAGE_THRESHOLD`` is used when a recorder entry has no
``disk_usage_threshold``; the final fallback is 85.0.

The camera name in ``CAMERAS`` must match an entry ``name`` exactly (strict
matching).  Missing required fields, unknown cameras and duplicate names raise
``RuntimeError`` so the launch fails fast instead of silently recording the
wrong stream.
"""

import os
from pathlib import Path
import shutil
import tempfile

import yaml

DEPLOYED_CONFIG = Path('/map/config/usb_cam/image_record.yaml')

# Keys that must be present for every recorder.  The stream identity cannot be
# inferred safely: the on-robot archive layout (cameraN) does not have to match
# the camera name.
REQUIRED_FIELDS = ('name', 'record_topic', 'stream_name', 'stream_enable_topic', 'video_dir')

# Final fallback of the recording disk guard (percent of used disk space).
DEFAULT_DISK_USAGE_THRESHOLD = 85.0

# Record-related environment defaults applied by the launch when the deployment
# does not provide the variable.
RECORD_ENVIRONMENT_DEFAULTS = {
    'TZ': 'Asia/Shanghai',
    'VIDEO_SAVE_DAYS': '5.0',
}

# Recorder modes returned by classify_record_topic().
MODE_FUSED = 'fused'
MODE_INDEPENDENT = 'independent'


def package_config_path():
    """Path of the package default image_record.yaml."""
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('usb_cam')) / 'config' / 'image_record.yaml'


def _seed_deployed_config(package_default):
    """Copy the package default to /map/config/usb_cam; return it or None."""
    temporary = None
    try:
        DEPLOYED_CONFIG.parent.mkdir(parents=True, exist_ok=True)
        handle, temporary = tempfile.mkstemp(
            prefix='.image_record.', suffix='.yaml', dir=str(DEPLOYED_CONFIG.parent))
        os.close(handle)
        shutil.copy2(package_default, temporary)
        os.replace(temporary, DEPLOYED_CONFIG)
        temporary = None
        print(f'[usb_cam] seeded {DEPLOYED_CONFIG} from {package_default}')
        return DEPLOYED_CONFIG
    except OSError as error:
        print(
            f'[usb_cam] WARNING: cannot seed {DEPLOYED_CONFIG} ({error}); '
            f'using package default {package_default}')
        return None
    finally:
        if temporary is not None and os.path.exists(temporary):
            os.unlink(temporary)


def config_path():
    """Return the image_record.yaml path, seeding /map on first start."""
    if DEPLOYED_CONFIG.is_file():
        return DEPLOYED_CONFIG
    default = package_config_path()
    if default.is_file():
        seeded = _seed_deployed_config(default)
        if seeded is not None:
            return seeded
    return default


def _recorder_parameters_section(document):
    """Return the ``ros__parameters`` mapping of a launch parameter file."""
    if not isinstance(document, dict):
        raise RuntimeError('image_record.yaml must contain a mapping at the top level')
    for key in ('/**', '**'):
        section = document.get(key)
        if isinstance(section, dict):
            parameters = section.get('ros__parameters', section)
            if isinstance(parameters, dict):
                return parameters
    for section in document.values():
        if isinstance(section, dict) and isinstance(section.get('ros__parameters'), dict):
            return section['ros__parameters']
    if isinstance(document.get('ros__parameters'), dict):
        return document['ros__parameters']
    raise RuntimeError('image_record.yaml has no ros__parameters section')


def _as_bool(value, field, path):
    if isinstance(value, bool):
        return value
    if isinstance(value, str) and value.strip().lower() in (
            'true', 'false', '1', '0', 'yes', 'no'):
        return value.strip().lower() in ('true', '1', 'yes')
    raise RuntimeError(
        f'image_record.yaml ({path}): {field} must be a boolean, got {value!r}')


def _as_int(value, field, path):
    try:
        return int(value)
    except (TypeError, ValueError) as error:
        raise RuntimeError(
            f'image_record.yaml ({path}): {field} must be an integer, got {value!r}') from error


def _as_float(value, field, path):
    try:
        return float(value)
    except (TypeError, ValueError) as error:
        raise RuntimeError(
            f'image_record.yaml ({path}): {field} must be a number, got {value!r}') from error


def _read_parameters(path):
    """Read the ros__parameters of a parameter file, raising on problems."""
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            document = yaml.safe_load(handle)
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f'cannot read parameter file {path}: {error}') from error
    return _recorder_parameters_section(document)


def load_image_record_config(path=None):
    """Load and validate image_record.yaml.

    Returns ``{'path': Path, 'recorders': {name: entry}}``.
    """
    config_file = Path(path) if path is not None else config_path()
    if not config_file.is_file():
        raise RuntimeError(
            f'recording configuration not found: {config_file} '
            f'(check {DEPLOYED_CONFIG} or install the usb_cam config directory)')
    parameters = _read_parameters(config_file)
    recorders = parameters.get('recorders')
    if recorders is None:
        raise RuntimeError(f'image_record.yaml ({config_file}): missing "recorders" list')
    if not isinstance(recorders, list):
        raise RuntimeError(f'image_record.yaml ({config_file}): "recorders" must be a list')

    by_name = {}
    for index, entry in enumerate(recorders):
        if not isinstance(entry, dict):
            raise RuntimeError(
                f'image_record.yaml ({config_file}): recorders[{index}] must be a mapping')
        missing = [field for field in REQUIRED_FIELDS if not entry.get(field)]
        if missing:
            label = entry.get('name', f'recorders[{index}]')
            raise RuntimeError(
                f'image_record.yaml ({config_file}): recorder {label!r} is missing required '
                f'field(s): {", ".join(missing)}')
        name = str(entry['name']).strip()
        if name in by_name:
            raise RuntimeError(
                f'image_record.yaml ({config_file}): duplicate recorder name {name!r}')
        by_name[name] = entry

    return {'path': config_file, 'recorders': by_name}


def _camera_geometry(camera_param_path):
    """Best-effort (width, height) of a camera parameter file."""
    if camera_param_path is None:
        return None, None
    try:
        parameters = _read_parameters(camera_param_path)
    except RuntimeError:
        return None, None
    width = parameters.get('image_width')
    height = parameters.get('image_height')
    try:
        return int(width), int(height)
    except (TypeError, ValueError):
        return None, None


def _camera_publication_flags(camera_param_path, overrides=None):
    """Publication flags of one camera parameter file.

    ``overrides`` carries launch-level parameter overrides (for example the
    back-camera launch forces ``pub_compressed: false``), applied on top of the
    parameter file so the topic check sees the effective configuration.
    """
    parameters = _read_parameters(camera_param_path) if camera_param_path else {}
    if overrides:
        parameters = dict(parameters)
        parameters.update({
            key: value for key, value in overrides.items()
            if key in ('pub_raw', 'pub_compressed', 'pixel_format') and value is not None
        })

    def flag(field, default):
        if field not in parameters:
            return default
        value = parameters[field]
        if isinstance(value, bool):
            return value
        if isinstance(value, str) and value.strip().lower() in (
                'true', 'false', '1', '0', 'yes', 'no'):
            return value.strip().lower() in ('true', '1', 'yes')
        raise RuntimeError(
            f'camera parameter file {camera_param_path}: {field} must be a boolean, '
            f'got {value!r}')

    pixel_format = str(parameters.get('pixel_format', 'mjpeg2rgb')).strip()
    return {
        'pub_raw': flag('pub_raw', True),
        'pub_compressed': flag('pub_compressed', True),
        # usb_cam creates the compressed publisher only for the mjpeg2rgb format.
        'compressed_capable': pixel_format == 'mjpeg2rgb',
        'pixel_format': pixel_format,
        'path': camera_param_path,
    }


def extract_publication_overrides(parameter_overrides):
    """Collect publication flags from launch parameter override dicts.

    Later dictionaries win; only the keys relevant to the recorder topic check
    are returned.  Returns ``{}`` when nothing is overridden.
    """
    keys = ('pub_raw', 'pub_compressed', 'pixel_format')
    collected = {}
    for overrides in parameter_overrides or ():
        if not isinstance(overrides, dict):
            continue
        for key in keys:
            if key in overrides and overrides[key] is not None:
                collected[key] = overrides[key]
    return collected


def default_record_environment(environ=None):
    """Return the record environment defaults missing from ``environ``."""
    source = os.environ if environ is None else environ
    defaults = {}
    for name, value in RECORD_ENVIRONMENT_DEFAULTS.items():
        if not str(source.get(name, '')).strip():
            defaults[name] = value
    return defaults


def camera_suffix(camera_name):
    """Short camera suffix used in ROS node names (rgb_camera_front -> front)."""
    name = str(camera_name)
    prefix = 'rgb_camera_'
    return name[len(prefix):] if name.startswith(prefix) else name


def camera_node_name(camera_name):
    """ROS node name of the usb_cam node inside the fused container."""
    return f'fused_rgb_cam_{camera_suffix(camera_name)}'


def container_name(camera_name):
    """ROS node name of the fused component container."""
    return f'fused_usbcam_{camera_suffix(camera_name)}'


def recorder_node_name(camera_name):
    """ROS node name of the cpp_video_stream recorder."""
    return f'fused_img_stream_{camera_suffix(camera_name)}'


def _normalize_topic(topic):
    """Return a root-relative topic name (leading slash, no trailing slash)."""
    text = str(topic).strip()
    if not text:
        return ''
    text = '/' + text.lstrip('/')
    return text.rstrip('/') or '/'


def _camera_topic_names(camera_name, namespace):
    prefix = '/' + '/'.join(part.strip('/') for part in (namespace, camera_name) if part)
    return prefix + '/image_raw', prefix + '/compressed'


def classify_record_topic(record_topic, camera_name, namespace='', camera_param_path=None,
                          publication_overrides=None):
    """Decide how the recorder for one camera has to run.

    Returns ``MODE_FUSED`` when ``record_topic`` is a topic the camera itself
    publishes, ``MODE_INDEPENDENT`` when it is produced under another prefix.

    ``publication_overrides`` are launch-level parameter overrides for the
    camera node (e.g. ``{'pub_compressed': False}`` in the back-camera launch);
    they take precedence over the camera parameter file.

    Raises ``RuntimeError`` when the topic belongs to the camera's own prefix
    but the camera does not publish it (e.g. ``record_topic`` is the compressed
    topic while ``pub_compressed`` is disabled in the camera parameter file).
    """
    topic = _normalize_topic(record_topic)
    raw_topic, compressed_topic = _camera_topic_names(camera_name, namespace)
    flags = _camera_publication_flags(camera_param_path, publication_overrides)
    param_path = flags['path']

    if topic == raw_topic:
        if not flags['pub_raw']:
            raise RuntimeError(
                f'record_topic {topic!r} is the raw image topic of camera {camera_name!r}, '
                f'but {param_path} sets pub_raw=false. Enable pub_raw or change '
                f'record_topic.')
        return MODE_FUSED

    if topic == compressed_topic:
        if not flags['pub_compressed']:
            raise RuntimeError(
                f'record_topic {topic!r} is the compressed image topic of camera '
                f'{camera_name!r}, but {param_path} sets pub_compressed=false. '
                f'Enable pub_compressed or change record_topic.')
        if not flags['compressed_capable']:
            raise RuntimeError(
                f'record_topic {topic!r} is the compressed image topic of camera '
                f'{camera_name!r}, but {param_path} uses pixel_format='
                f'{flags["pixel_format"]!r}; usb_cam only publishes compressed images for '
                f'mjpeg2rgb. Enable mjpeg2rgb or change record_topic.')
        return MODE_FUSED

    if topic.startswith('/' + '/'.join(
            part.strip('/') for part in (namespace, camera_name) if part) + '/'):
        published = []
        if flags['pub_raw']:
            published.append(raw_topic)
        if flags['pub_compressed'] and flags['compressed_capable']:
            published.append(compressed_topic)
        raise RuntimeError(
            f'record_topic {topic!r} belongs to camera {camera_name!r} but the camera '
            f'does not publish it. Published image topics: '
            f'{", ".join(published) if published else "<none>"} '
            f'(pub_raw={flags["pub_raw"]}, pub_compressed={flags["pub_compressed"]}, '
            f'pixel_format={flags["pixel_format"]}). Fix record_topic or the camera '
            f'parameter file.')

    return MODE_INDEPENDENT


def recorder_parameters(camera_name, config, camera_param_path=None):
    """Return the flat ImageStreamNode parameters for one camera.

    Raises ``RuntimeError`` when the camera has no matching recorder entry: the
    camera name and the recorder name must match exactly.
    """
    entry = config['recorders'].get(camera_name)
    if entry is None:
        known = ', '.join(sorted(config['recorders'])) or '<none>'
        raise RuntimeError(
            f'image_record.yaml ({config["path"]}): no recorder entry named {camera_name!r} '
            f'(known recorders: {known}). Add a matching "name" entry or remove "stream" '
            f'from USB_CAM_CONTAINER_COMPONENTS.')

    path = config['path']
    missing = [field for field in REQUIRED_FIELDS if not entry.get(field)]
    if missing:
        raise RuntimeError(
            f'image_record.yaml ({path}): recorder {camera_name!r} is missing required '
            f'field(s): {", ".join(missing)}')
    topic = _normalize_topic(entry['record_topic'])
    if not topic:
        raise RuntimeError(
            f'image_record.yaml ({path}): recorder {camera_name!r} has an empty record_topic')

    if 'is_compressed_image' in entry:
        compressed = _as_bool(entry['is_compressed_image'], 'is_compressed_image', path)
    else:
        # cpp_video_stream has no way to sniff the topic: a /compressed suffix is
        # the only reliable hint, explicit is_compressed_image overrides it.
        compressed = topic.endswith('/compressed')

    camera_width, camera_height = _camera_geometry(camera_param_path)
    width = _as_int(entry.get('video_width', camera_width or 640), 'video_width', path)
    height = _as_int(entry.get('video_height', camera_height or 480), 'video_height', path)
    if entry.get('disk_usage_threshold') is not None:
        threshold = _as_float(entry['disk_usage_threshold'], 'disk_usage_threshold', path)
    else:
        env_value = os.environ.get('DISK_USAGE_THRESHOLD', '').strip()
        if not env_value:
            threshold = DEFAULT_DISK_USAGE_THRESHOLD
        else:
            try:
                threshold = float(env_value)
            except ValueError as error:
                raise RuntimeError(
                    f'DISK_USAGE_THRESHOLD={env_value!r} is not a number') from error
            if threshold != threshold or threshold in (float('inf'), float('-inf')):
                raise RuntimeError(f'DISK_USAGE_THRESHOLD={env_value!r} is not finite')

    # Timezone is not configured here: the launch passes the external TZ
    # through (defaulting to Asia/Shanghai) and VideoRecorder reads it from the
    # process environment.
    return {
        'stream_topic': topic,
        'is_compressed_image': compressed,
        'stream_name': str(entry['stream_name']),
        'stream_enable_topic': _normalize_topic(entry['stream_enable_topic']),
        'video_dir': str(entry['video_dir']),
        'video_width': width,
        'video_height': height,
        'disk_usage_threshold': threshold,
    }


def recorder_component(camera_name, parameters):
    """Build the fused cpp_video_stream composable node for one camera."""
    # Imported lazily so this module stays importable without launch_ros
    # (e.g. when only the parameter mapping is needed).
    from launch_ros.descriptions import ComposableNode

    return ComposableNode(
        package='cpp_video_stream',
        plugin='ImageStreamNode',
        name=recorder_node_name(camera_name),
        parameters=[dict(parameters)],
    )


def recorder_node(camera_name, parameters):
    """Build the standalone cpp_video_stream process for one camera.

    Used when ``record_topic`` is produced outside the camera (different topic
    prefix): the recorder must not share the camera container.
    """
    from launch_ros.actions import Node

    return Node(
        package='cpp_video_stream',
        executable='image_stream_node',
        name=recorder_node_name(camera_name),
        parameters=[dict(parameters)],
        output='screen',
        respawn=True,
        # Same policy as the legacy video_stream launch.
        respawn_delay=60,
    )


def ensure_recorder_package():
    """Fail fast when the recorder package is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory

        get_package_share_directory('cpp_video_stream')
    except Exception as error:  # noqa: B902 - PackageNotFoundError and import problems
        raise RuntimeError(
            'USB_CAM_CONTAINER_COMPONENTS requests "stream" but the cpp_video_stream '
            f'package is not available: {error}. Install the package or drop "stream" '
            'from USB_CAM_CONTAINER_COMPONENTS.') from error
