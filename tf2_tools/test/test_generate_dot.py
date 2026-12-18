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

from tf2_tools.view_frames import find_loop, generate_dot, render_pdf


def _frame(parent):
    return {
        'parent': parent,
        'broadcaster': 'default_authority',
        'rate': 10000.0,
        'buffer_length': 0.0,
        'most_recent_transform': 0.0,
        'oldest_transform': 0.0,
    }


def test_tree_has_no_loop_and_no_broadcaster_label():
    data = {'base_link': _frame('world'), 'laser': _frame('base_link')}

    dot = generate_dot(data, (10, 0))

    assert find_loop(data) == []
    assert '"world" -> "base_link"' in dot
    assert '"base_link" -> "laser"' in dot
    assert 'Broadcaster' not in dot
    assert '}->"world";' in dot


def test_loop_is_drawn_and_found():
    data = {'a': _frame('b'), 'b': _frame('a')}

    dot = generate_dot(data, (10, 0))

    assert '"b" -> "a"' in dot
    assert '"a" -> "b"' in dot
    assert find_loop(data) == ['a', 'b', 'a']


def test_loop_next_to_a_tree_is_found():
    data = {'base_link': _frame('world'), 'a': _frame('b'), 'b': _frame('c'), 'c': _frame('a')}

    assert find_loop(data) == ['a', 'b', 'c', 'a']


def test_render_pdf_without_dot(tmp_path, monkeypatch):
    frames_gv = tmp_path / 'tree.gv'
    frames_gv.write_text(generate_dot({}, (0, 0)))
    monkeypatch.setenv('PATH', str(tmp_path))

    error = render_pdf(str(frames_gv), str(tmp_path / 'tree.pdf'))

    assert "Graphviz 'dot' was not found" in error
    assert not (tmp_path / 'tree.pdf').exists()


def test_render_pdf_reports_a_dot_failure(tmp_path):
    frames_gv = tmp_path / 'tree.gv'
    frames_gv.write_text('this is not graphviz')

    error = render_pdf(str(frames_gv), str(tmp_path / 'tree.pdf'))

    assert 'failed with exit code' in error


def test_render_pdf(tmp_path):
    frames_gv = tmp_path / 'tree.gv'
    frames_gv.write_text(generate_dot({'base_link': _frame('world')}, (0, 0)))

    assert render_pdf(str(frames_gv), str(tmp_path / 'tree.pdf')) is None
    assert (tmp_path / 'tree.pdf').stat().st_size > 0
