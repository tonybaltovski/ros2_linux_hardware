# Copyright 2026 Tony Baltovski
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

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro


PACKAGE_DIR = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize(
    ('filename', 'real_plugin', 'mock_parameter', 'component'),
    [
        ('bmi160_demo.urdf.xacro', 'Bmi160SensorHardware', 'mock_sensor_commands', 'sensor'),
        ('raspi_gpio.urdf.xacro', 'GpioSystem', 'mock_gpio_commands', 'gpio'),
    ],
)
def test_demo_mock_preserves_state_interfaces(filename, real_plugin, mock_parameter, component):
    path = str(PACKAGE_DIR / 'urdf' / filename)
    real = ET.fromstring(xacro.process_file(path, mappings={'mock_hardware': 'false'}).toxml())
    mock = ET.fromstring(xacro.process_file(path, mappings={'mock_hardware': 'true'}).toxml())
    real_control = real.find('ros2_control')
    mock_control = mock.find('ros2_control')
    assert real_control.findtext('hardware/plugin') == f'linux_i2c_ros2_control/{real_plugin}'
    assert mock_control.attrib['type'] == 'system'
    assert mock_control.findtext('hardware/plugin') == 'mock_components/GenericSystem'
    assert mock_control.find(f'hardware/param[@name="{mock_parameter}"]').text == 'true'

    def states(control):
        return {
            f'{item.attrib["name"]}/{interface.attrib["name"]}'
            for item in control.findall(component)
            for interface in item.findall('state_interface')
        }

    assert states(real_control) == states(mock_control)
