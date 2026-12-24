# Copyright 2018 Lucas Walter
# All rights reserved.
#
# Software License Agreement (BSD License 2.0)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Lucas Walter nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Back-camera launch layer on top of the shared fused-container builder.

``rgb_camera_back_640x480.launch.py`` and
``rgb_camera_back_1280x1024.launch.py`` only pass the default parameter file;
all container, component-loading and recording logic lives in
``fused_camera_container.py``.
"""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

_LAUNCH_DIR = str(Path(__file__).resolve().parent)
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

from apriltag_config import apriltag_component  # noqa: E402
from container_components import selected_components  # noqa: E402
from fused_camera_container import (  # noqa: E402
    CameraSpec,
    announce_cameras,
    camera_container_actions,
    independent_recorder_actions,
    parameter_overrides_from_launch_args,
    record_environment_actions,
    resolve_recording_plan,
)

CAMERA_NAME = 'rgb_camera_back'

# The back camera records the raw stream; forcing pub_compressed off keeps the
# node configuration and the recorder topic check in sync.
CAMERA_PARAMETER_OVERRIDES = {'pub_compressed': False}

# Explicit remappings: do not rely on CameraConfig's auto-remappings, which can
# be missing in older installed copies or different pydantic versions.
BACK_REMAPPINGS = [
    ('image_raw', 'rgb_camera_back/image_raw'),
    ('image_raw/compressed', 'rgb_camera_back/compressed'),
    ('image_raw/compressedDepth', 'rgb_camera_back/compressedDepth'),
    ('image_raw/theora', 'rgb_camera_back/image_raw/theora'),
    ('camera_info', 'rgb_camera_back/camera_info'),
]


def _resolve_back_container(context, params_file_default):
    params_file = LaunchConfiguration('usb_cam_params_file').perform(context).strip()
    if not params_file:
        params_file = params_file_default
    if not Path(params_file).is_file():
        raise FileNotFoundError(f'camera parameter file not found: {params_file}')

    components = selected_components()

    launch_overrides = parameter_overrides_from_launch_args(context)
    parameter_overrides = (dict(CAMERA_PARAMETER_OVERRIDES),)
    if launch_overrides:
        parameter_overrides += (launch_overrides,)
    camera = CameraSpec(
        name=CAMERA_NAME,
        param_file=params_file,
        namespace='',
        remappings=tuple(BACK_REMAPPINGS),
        parameter_overrides=parameter_overrides,
    )
    announce_cameras([camera], components)

    recorder_params, recorder_modes = resolve_recording_plan([camera], components)

    actions = []
    if 'stream' in components:
        actions.extend(record_environment_actions())
    actions.extend(camera_container_actions(
        camera, components, recorder_params, recorder_modes,
        extra_nodes=((lambda: [apriltag_component()])
                     if 'apriltag' in components else None)))
    actions.extend(independent_recorder_actions(
        [camera], components, recorder_params, recorder_modes))
    return actions


def generate_back_camera_launch(params_file_default):
    """Build the shared back-camera launch description.

    All launch arguments default to empty: an empty ``params_file`` falls back
    to the wrapper's resolution-specific parameter file, and empty geometry /
    framerate values come from that parameter file.
    """
    def _container(context):
        return _resolve_back_container(context, params_file_default)

    return LaunchDescription([
        DeclareLaunchArgument('usb_cam_params_file', default_value=''),
        DeclareLaunchArgument('usb_cam_image_width', default_value=''),
        DeclareLaunchArgument('usb_cam_image_height', default_value=''),
        DeclareLaunchArgument('usb_cam_framerate', default_value=''),
        OpaqueFunction(function=_container),
    ])
