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

The container is started with an empty description list and the components are
loaded from an ``OnProcessStart`` handler that builds fresh ``ComposableNode``
objects.  ``launch_ros`` stores remappings in a generator, so reusing the same
descriptions after a respawn would silently drop the topic remappings (the back
camera launches use the same pattern).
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
from image_record_config import (  # noqa: E402
    MODE_FUSED,
    MODE_INDEPENDENT,
    classify_record_topic,
    ensure_recorder_package,
    load_image_record_config,
    recorder_component,
    recorder_node,
    recorder_parameters,
)

from launch import LaunchDescription  # noqa: E402
from launch.actions import OpaqueFunction, RegisterEventHandler  # noqa: E402
from launch.event_handlers import OnProcessStart  # noqa: E402
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes  # noqa: E402
from launch_ros.descriptions import ComposableNode  # noqa: E402

# Cameras hosted by this launch: AprilTag only exists in the back-camera stack.
ALLOWED_COMPONENTS = ('camera', 'stream')
# Respawn policy shared with the back-camera container.
RESPAWN_DELAY_S = 10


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


def _camera_container(camera, components, recorder_params, recorder_modes):
    """Build the container action and its deferred component loading."""
    namespace = camera.namespace or ''
    container = ComposableNodeContainer(
        # Distinct name per camera: several containers may run side by side.
        name=f'usb_cam_with_image_stream_container_{camera.name}',
        namespace=namespace,
        package='rclcpp_components',
        executable='component_container_mt',
        # Loaded by the OnProcessStart handler below, so a respawned container
        # gets its components loaded again (the built-in one-shot load does not
        # re-run after respawn).
        composable_node_descriptions=[],
        output='screen',
        respawn=True,
        respawn_delay=RESPAWN_DELAY_S,
    )

    def make_nodes():
        # Fresh objects for every container start: launch_ros keeps remappings
        # in a generator that is consumed by the first load.
        nodes = [
            ComposableNode(
                package='usb_cam', plugin='usb_cam::UsbCamNode',
                name=camera.name,
                namespace=namespace,
                parameters=[str(camera.param_path)],
                remappings=camera.remappings or [],
            )
        ]
        if ('stream' in components and
                recorder_modes.get(camera.name) == MODE_FUSED):
            nodes.append(recorder_component(camera.name, recorder_params[camera.name]))
        return nodes

    def load_nodes(context):
        return [LoadComposableNodes(
            composable_node_descriptions=make_nodes(),
            target_container=container,
        )]

    return [
        container,
        RegisterEventHandler(OnProcessStart(
            target_action=container,
            on_start=[OpaqueFunction(function=load_nodes)],
        )),
    ]


def generate_launch_description():
    components = selected_components(allowed=ALLOWED_COMPONENTS)
    print(f'[usb_cam] multi-camera container components: {"+".join(components)}')

    # Resolve (and validate) the recording parameters once, at launch start, so
    # typos/missing entries fail here instead of leaving a silent recorder-less
    # camera.  The parameters are reused by every container start.
    recorder_params = {}
    recorder_modes = {}
    if 'stream' in components:
        ensure_recorder_package()
        record_config = load_image_record_config()
        print(f'[usb_cam] recording configuration: {record_config["path"]}')
        for camera in CAMERAS:
            parameters = recorder_parameters(
                camera.name, record_config, camera.param_path)
            # Fuse the recorder only when it records a topic this camera
            # publishes; a topic under the camera prefix must be published
            # (config error otherwise), any other prefix runs independently.
            mode = classify_record_topic(
                parameters['stream_topic'], camera.name,
                camera.namespace or '', camera.param_path)
            recorder_params[camera.name] = parameters
            recorder_modes[camera.name] = mode
            print(
                f'[usb_cam] {camera.name}: mode={mode} '
                f'record_topic={parameters["stream_topic"]} '
                f'compressed={parameters["is_compressed_image"]} '
                f'stream={parameters["stream_name"]} '
                f'topic={parameters["stream_enable_topic"]} '
                f'dir={parameters["video_dir"]}')

    actions = []
    for camera in CAMERAS:
        actions.extend(_camera_container(
            camera, components, recorder_params, recorder_modes))
    # Recorders that record a topic produced elsewhere must not share the
    # camera container: start one standalone process per such camera.
    for camera in CAMERAS:
        if (recorder_modes.get(camera.name) == MODE_INDEPENDENT):
            print(f'[usb_cam] {camera.name}: recorder starts independently')
            actions.append(recorder_node(camera.name, recorder_params[camera.name]))
    return LaunchDescription(actions)
