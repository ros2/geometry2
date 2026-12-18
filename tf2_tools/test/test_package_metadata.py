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

import ast
from pathlib import Path
import xml.etree.ElementTree as ET

PACKAGE_DIR = Path(__file__).resolve().parents[1]


def _setup_kwargs():
    tree = ast.parse((PACKAGE_DIR / 'setup.py').read_text())
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'setup':
            return {k.arg: k.value for k in node.keywords}
    raise AssertionError('setup() not found in setup.py')


def test_setup_py_license_matches_package_xml():
    package = ET.parse(PACKAGE_DIR / 'package.xml').getroot()
    license_in_xml = package.find('license').text.strip()

    license_in_setup = ast.literal_eval(_setup_kwargs()['license'])

    assert license_in_setup == license_in_xml
