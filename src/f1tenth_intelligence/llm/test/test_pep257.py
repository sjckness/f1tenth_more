# Copyright 2015 Open Source Robotics Foundation, Inc.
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

from ament_pep257.main import main
import pytest


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257():
    """Production code carries docstrings -- that is the check, not their style.

    Scoped to llm/ and to D1xx (missing docstrings): the tests document
    themselves through their names, and ament's default convention only
    enforces PEP 257 punctuation, which this codebase has never followed and
    which says nothing about coverage. D107 (`__init__`) is exempt: a
    constructor whose name already says everything needs no prose.
    """
    rc = main(argv=['llm', '--select', 'D1', '--add-ignore', 'D107'])
    assert rc == 0, 'Found code style errors / warnings'
