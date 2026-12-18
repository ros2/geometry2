# Copyright 2026 Open Source Robotics Foundation, Inc.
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

import pytest
from tf2_tools.view_frames import output_names


@pytest.mark.parametrize('output, expected', [
    (None, ('frames_2026-01-02_03.04.05.gv', 'frames_2026-01-02_03.04.05.pdf')),
    ('tree', ('tree.gv', 'tree.pdf')),
    ('tree.pdf', ('tree.gv', 'tree.pdf')),
    ('tree.gv', ('tree.gv', 'tree.pdf')),
    ('out/tree.pdf', ('out/tree.gv', 'out/tree.pdf')),
    ('tree.v2', ('tree.v2.gv', 'tree.v2.pdf')),
    ('.pdf', ('.pdf.gv', '.pdf.pdf')),
])
def test_output_names(output, expected):
    assert output_names(output, '2026-01-02_03.04.05') == expected
