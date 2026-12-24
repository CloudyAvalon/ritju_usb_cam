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

"""Multi-camera launch: one composable container per camera.

Each camera from the ``CAMERAS`` environment variable gets its own
``component_container_mt`` hosting

* ``usb_cam::UsbCamNode`` (mandatory), and
* ``cpp_video_stream::ImageStreamNode`` (optional, selected by
  ``USB_CAM_CONTAINER_COMPONENTS``, parameters from ``image_record.yaml``).

The container, component loading and recording logic is shared with the
back-camera launches through ``fused_camera_container.py``.

Optional launch arguments (all default empty = no override; non-empty values
apply to every camera): ``usb_cam_params_file`` (single-camera debugging),
``usb_cam_image_width``, ``usb_cam_image_height``, ``usb_cam_framerate``.
The ``usb_cam_`` prefix avoids collisions with the global launch
configurations of other launches (e.g. ``params_file``) in a bringup file.
"""

import json
import os
from pathlib import Path  # noqa: E402
import sys

# Hack to get relative import of .camera_config file working
dir_path = os.path.dirname(os.path.realpath(__file__))
sys.path.append(dir_path)

from camera_config import CameraConfig, USB_CAM_DIR  # noqa: E402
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

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, OpaqueFunction  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402

# Cameras hosted by this launch: AprilTag only exists in the back-camera stack.
ALLOWED_COMPONENTS = ('camera', 'stream')


def parse_cameras():
    # 从环境变量获取CAMERAS值
    cameras_str = os.getenv('CAMERAS')

    if not cameras_str:
        print("错误：CAMERAS环境变量未设置")
        return None

    # 去除可能的单引号包裹
    if cameras_str and cameras_str.startswith("'") and cameras_str.endswith("'"):
        cameras_str = cameras_str[1:-1]

    # 解析JSON字符串
    try:
        # 解析JSON
        cameras_data = json.loads(cameras_str)

        # 验证数据结构
        if not isinstance(cameras_data, list):
            print("错误：CAMERAS不是一个列表")
            return None

        for camera in cameras_data:
            if not all(key in camera for key in ['name', 'config_file']):
                print(f"错误：相机配置缺少必要字段 - {camera}")
                return None

        return cameras_data
    except json.JSONDecodeError as e:
        print(f"JSON解析错误: {e}")
        return None


CAMERAS = []
# print(f"USB_CAM_DIR: {USB_CAM_DIR}")

camera_infos = parse_cameras()

if camera_infos != None:
    for i in range(len(camera_infos)):
        print(f'name: {camera_infos[i]["name"]}')
        print(f'config_file: {camera_infos[i]["config_file"]}')

    for i in range(len(camera_infos)):
    # for i in range(0,2):
        CAMERAS.append(
            CameraConfig(
                name=camera_infos[i]["name"],
                param_path=Path('/map/config/usb_cam', camera_infos[i]["config_file"])
            )
        )

# CAMERAS.append(
#     CameraConfig(
#         name='camera1',
#         param_path=Path(USB_CAM_DIR, 'config', 'params_front.yaml')
#     )
#     # Add more Camera's here and they will automatically be launched below
# )


def _launch_setup(context):
    components = selected_components(allowed=ALLOWED_COMPONENTS)
    launch_overrides = parameter_overrides_from_launch_args(context)
    params_file_arg = LaunchConfiguration('usb_cam_params_file').perform(context).strip()
    if params_file_arg and not Path(params_file_arg).is_file():
        raise FileNotFoundError(f'camera parameter file not found: {params_file_arg}')

    cameras = []
    for camera in CAMERAS:
        cameras.append(CameraSpec(
            name=camera.name,
            param_file=params_file_arg or str(camera.param_path),
            namespace=camera.namespace or '',
            remappings=tuple(camera.remappings or ()),
            parameter_overrides=(launch_overrides,) if launch_overrides else (),
        ))
    announce_cameras(cameras, components)

    recorder_params, recorder_modes = resolve_recording_plan(cameras, components)

    actions = []
    if 'stream' in components:
        actions.extend(record_environment_actions())
    for camera in cameras:
        actions.extend(camera_container_actions(
            camera, components, recorder_params, recorder_modes))
    actions.extend(independent_recorder_actions(
        cameras, components, recorder_params, recorder_modes))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('usb_cam_params_file', default_value=''),
        DeclareLaunchArgument('usb_cam_image_width', default_value=''),
        DeclareLaunchArgument('usb_cam_image_height', default_value=''),
        DeclareLaunchArgument('usb_cam_framerate', default_value=''),
        OpaqueFunction(function=_launch_setup),
    ])
