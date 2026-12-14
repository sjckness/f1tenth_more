# Copyright 2017 Open Source Robotics Foundation, Inc.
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

import os

from ament_flake8.main import main_with_errors
import pytest


PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    """flake8 with this package's own config, not the distro template's.

    ament_flake8 defaults --config to its own ini inside the ROS install, so a
    package setup.cfg is ignored unless it is passed explicitly. The two
    conventions that differ from the template -- double quotes, and E501 off
    inside the inline SYSTEM_PROMPT -- are documented in setup.cfg with the
    reason. Everything else is the template's own ignore list, carried over.
    """
    rc, errors = main_with_errors(
        argv=['--config', os.path.join(PACKAGE_DIR, 'setup.cfg'), PACKAGE_DIR])
    assert rc == 0, \
        'Found %d code style errors / warnings:\n' % len(errors) + \
        '\n'.join(errors)
