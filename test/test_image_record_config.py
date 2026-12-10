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

"""Unit tests for the image_record.yaml -> ImageStreamNode parameter mapping."""

import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'launch'))

import image_record_config as irc  # noqa: E402


def entry(name='front', **extra):
    base = {
        'name': name,
        'record_topic': f'rgb_camera_{name}/compressed',
        'stream_name': name,
        'stream_enable_topic': f'{name}/stream_enable',
        'video_dir': f'/video_data/{name}/videos_cpp',
    }
    base.update(extra)
    return base


def make_config(recorders):
    return {
        'path': Path('/tmp/image_record.yaml'),
        'recorders': {item['name']: item for item in recorders},
    }


def write_yaml(path, recorders):
    path.write_text(yaml.safe_dump({
        '/**': {'ros__parameters': {'recorders': recorders}}
    }), encoding='utf-8')
    return path


def test_mapping_defaults():
    parameters = irc.recorder_parameters('front', make_config([entry()]))
    assert parameters == {
        'stream_topic': '/rgb_camera_front/compressed',
        'is_compressed_image': True,
        'stream_name': 'front',
        'stream_enable_topic': '/front/stream_enable',
        'video_dir': '/video_data/front/videos_cpp',
        'video_width': 640,
        'video_height': 480,
        'disk_usage_threshold': 99.5,
    }


def test_explicit_overrides():
    parameters = irc.recorder_parameters('left', make_config([
        entry('left', record_topic='other/topic', is_compressed_image=False,
              video_width=424, video_height=240, disk_usage_threshold=80.0),
    ]))
    assert parameters['stream_topic'] == '/other/topic'
    assert parameters['is_compressed_image'] is False
    assert parameters['video_width'] == 424
    assert parameters['video_height'] == 240
    assert parameters['disk_usage_threshold'] == 80.0


def test_compressed_inferred_from_topic():
    parameters = irc.recorder_parameters('right', make_config([
        entry('right', record_topic='rgb_camera_right/image_raw'),
    ]))
    assert parameters['is_compressed_image'] is False


def test_camera_geometry_used_as_fallback(tmp_path):
    camera_file = tmp_path / 'front.yaml'
    camera_file.write_text(yaml.safe_dump({
        '/**': {'ros__parameters': {'image_width': 1280, 'image_height': 1024}}
    }), encoding='utf-8')
    parameters = irc.recorder_parameters(
        'front', make_config([entry()]), camera_param_path=camera_file)
    assert (parameters['video_width'], parameters['video_height']) == (1280, 1024)


def test_strict_name_matching():
    with pytest.raises(RuntimeError, match='no recorder entry named'):
        irc.recorder_parameters('back', make_config([entry('front')]))


def test_missing_required_field_rejected(tmp_path):
    recorder = entry('front')
    del recorder['video_dir']
    path = write_yaml(tmp_path / 'image_record.yaml', [recorder])
    with pytest.raises(RuntimeError, match='missing required field'):
        irc.load_image_record_config(path)


def test_duplicate_names_rejected(tmp_path):
    path = write_yaml(tmp_path / 'image_record.yaml', [entry('front'), entry('front')])
    with pytest.raises(RuntimeError, match='duplicate recorder name'):
        irc.load_image_record_config(path)


def test_bad_boolean_rejected():
    config = make_config([entry('front', is_compressed_image='maybe')])
    with pytest.raises(RuntimeError, match='must be a boolean'):
        irc.recorder_parameters('front', config)


def test_config_path_env_override(tmp_path, monkeypatch):
    override = tmp_path / 'custom.yaml'
    monkeypatch.setenv(irc.CONFIG_ENV, str(override))
    assert irc.config_path() == override


def camera_file(tmp_path, **parameters):
    path = tmp_path / 'camera.yaml'
    path.write_text(yaml.safe_dump({
        '/**': {'ros__parameters': parameters}
    }), encoding='utf-8')
    return path


def test_classify_fused_raw(tmp_path):
    camera = camera_file(tmp_path, pub_raw=True, pub_compressed=False)
    mode = irc.classify_record_topic(
        'rgb_camera_front/image_raw', 'rgb_camera_front', '', camera)
    assert mode == irc.MODE_FUSED


def test_classify_fused_compressed(tmp_path):
    camera = camera_file(tmp_path, pub_raw=False, pub_compressed=True,
                         pixel_format='mjpeg2rgb')
    mode = irc.classify_record_topic(
        '/rgb_camera_front/compressed', 'rgb_camera_front', '', camera)
    assert mode == irc.MODE_FUSED


def test_classify_compressed_with_pub_compressed_disabled(tmp_path):
    camera = camera_file(tmp_path, pub_raw=True, pub_compressed=False)
    with pytest.raises(RuntimeError, match='pub_compressed=false'):
        irc.classify_record_topic(
            'rgb_camera_front/compressed', 'rgb_camera_front', '', camera)


def test_classify_raw_with_pub_raw_disabled(tmp_path):
    camera = camera_file(tmp_path, pub_raw=False, pub_compressed=True)
    with pytest.raises(RuntimeError, match='pub_raw=false'):
        irc.classify_record_topic(
            'rgb_camera_front/image_raw', 'rgb_camera_front', '', camera)


def test_classify_compressed_requires_mjpeg2rgb(tmp_path):
    camera = camera_file(tmp_path, pub_compressed=True, pixel_format='yuyv2rgb')
    with pytest.raises(RuntimeError, match='pixel_format'):
        irc.classify_record_topic(
            'rgb_camera_front/compressed', 'rgb_camera_front', '', camera)


def test_classify_same_prefix_unknown_topic_is_error(tmp_path):
    camera = camera_file(tmp_path, pub_raw=True, pub_compressed=True)
    with pytest.raises(RuntimeError, match='does not publish it'):
        irc.classify_record_topic(
            'rgb_camera_front/other', 'rgb_camera_front', '', camera)


def test_classify_different_prefix_is_independent(tmp_path):
    camera = camera_file(tmp_path, pub_raw=True, pub_compressed=True)
    mode = irc.classify_record_topic(
        'aurora_left/rgb/image_raw', 'rgb_camera_left', '', camera)
    assert mode == irc.MODE_INDEPENDENT


def test_classify_respects_namespace(tmp_path):
    camera = camera_file(tmp_path, pub_compressed=True, pixel_format='mjpeg2rgb')
    assert irc.classify_record_topic(
        'ns/rgb_camera_front/compressed', 'rgb_camera_front', 'ns',
        camera) == irc.MODE_FUSED
    assert irc.classify_record_topic(
        'rgb_camera_front/compressed', 'rgb_camera_front', 'ns',
        camera) == irc.MODE_INDEPENDENT


def test_seed_deployed_config(tmp_path, monkeypatch):
    default = tmp_path / 'default.yaml'
    default.write_text('recorders: []\n', encoding='utf-8')
    deployed = tmp_path / 'map' / 'usb_cam' / 'image_record.yaml'
    monkeypatch.setattr(irc, 'DEPLOYED_CONFIG', deployed)
    monkeypatch.setattr(irc, 'package_config_path', lambda: default)
    monkeypatch.delenv(irc.CONFIG_ENV, raising=False)
    assert irc.config_path() == deployed
    assert deployed.read_text(encoding='utf-8') == default.read_text(encoding='utf-8')


def test_seed_falls_back_to_package_default(tmp_path, monkeypatch):
    default = tmp_path / 'default.yaml'
    default.write_text('recorders: []\n', encoding='utf-8')
    blocker = tmp_path / 'blocker'
    blocker.write_text('x', encoding='utf-8')
    deployed = blocker / 'image_record.yaml'  # parent is a file: mkdir fails
    monkeypatch.setattr(irc, 'DEPLOYED_CONFIG', deployed)
    monkeypatch.setattr(irc, 'package_config_path', lambda: default)
    monkeypatch.delenv(irc.CONFIG_ENV, raising=False)
    assert irc.config_path() == default
    assert not deployed.exists()


def test_shipped_config_matches_deployment():
    # Structural check only: stream identities are deployment data that may be
    # tuned in image_record.yaml without touching the launch code.
    path = Path(__file__).resolve().parents[1] / 'config' / 'image_record.yaml'
    config = irc.load_image_record_config(path)
    assert set(config['recorders']) == {
        'rgb_camera_front', 'rgb_camera_left', 'rgb_camera_right'}
    for name, recorder in config['recorders'].items():
        assert recorder['record_topic'].strip(), name
        assert recorder['stream_name'].strip(), name
        assert recorder['stream_enable_topic'].strip(), name
        assert recorder['video_dir'].strip(), name


def test_load_valid_file(tmp_path):
    path = write_yaml(tmp_path / 'image_record.yaml', [entry('front'), entry('left')])
    config = irc.load_image_record_config(path)
    assert set(config['recorders']) == {'front', 'left'}
