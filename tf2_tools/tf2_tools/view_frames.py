# Copyright (c) 2008 Willow Garage Inc. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Willow Garage, Inc. nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# author: Wim Meeussen

import argparse
import subprocess
import sys
import time

import rclpy
from tf2_msgs.srv import FrameGraph
import tf2_ros
from tf2_ros.transform_listener import DEFAULT_STATIC_TF_TOPIC, DEFAULT_TF_TOPIC

import yaml


def main():
    rclpy.init(args=sys.argv)

    args_without_ros = rclpy.utilities.remove_ros_args(sys.argv)
    parser = argparse.ArgumentParser(
        description='Create a diagram of the TF frames being broadcast over ROS')
    parser.add_argument(
        '--wait-time', '-t', type=float, default=5.0,
        help='Listen to the /tf topic for this many seconds before rendering the frame tree')
    parser.add_argument('-o', '--output', help='Output filename')
    parser.add_argument('--tf_topic', help='Topic for dynamic transforms',
                        default=DEFAULT_TF_TOPIC)
    parser.add_argument('--tf_static_topic', help='Topic for static transforms',
                        default=DEFAULT_STATIC_TF_TOPIC)

    parsed_args = parser.parse_args(args=args_without_ros[1:])

    node = rclpy.create_node('view_frames')

    buf = tf2_ros.Buffer(node=node)
    listener = tf2_ros.TransformListener(buf, node, spin_thread=False,
                                         tf_topic=parsed_args.tf_topic,
                                         tf_static_topic=parsed_args.tf_static_topic)
    listener  # To quiet a flake8 warning

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    # listen to tf for 5 seconds
    node.get_logger().info(f'Listening to tf data for {parsed_args.wait_time} seconds...')
    start_time = time.time()
    while (time.time() - start_time) < parsed_args.wait_time:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.get_logger().info('Generating graph...')

    cli = node.create_client(FrameGraph, 'tf2_frames')
    req = FrameGraph.Request()
    while not cli.wait_for_service(timeout_sec=1.0):
        node.get_logger().info('service not available, waiting again...')

    future = cli.call_async(req)
    rclpy.spin_until_future_complete(node, future)

    ret = 1
    try:
        result = future.result()
        ret = 0
    except Exception as e:
        node.get_logger().error('Service call failed %r' % (e,))
    else:
        node.get_logger().info('Result:' + str(result))
        data = yaml.safe_load(result.frame_yaml)

        if parsed_args.output is not None:
            frames_gv = '{:s}.gv'.format(parsed_args.output)
            frames_pdf = '{:s}.pdf'.format(parsed_args.output)
        else:
            datetime = time.strftime('%Y-%m-%d_%H.%M.%S')
            frames_gv = 'frames_{:s}.gv'.format(datetime)
            frames_pdf = 'frames_{:s}.pdf'.format(datetime)

        loop = find_loop(data)
        if loop:
            node.get_logger().warning(
                'The TF tree has a loop: ' + ' -> '.join(loop) + '. The graph shows it.')

        dot = generate_dot(data, node.get_clock().now().seconds_nanoseconds())
        node.get_logger().info(f'Exporting graph in {frames_pdf} file...')
        with open(frames_gv, 'w') as f:
            f.write(dot)

        error = render_pdf(frames_gv, frames_pdf)
        if error:
            node.get_logger().error(error)
            ret = 1
    finally:
        cli.destroy()
        node.destroy_node()
        rclpy.shutdown()

    return ret


def render_pdf(frames_gv, frames_pdf):
    """Run Graphviz on ``frames_gv`` to write ``frames_pdf``; return an error message or None."""
    cmd = ['dot', '-Tpdf', frames_gv, '-o', frames_pdf]
    try:
        dot_ret = subprocess.run(cmd).returncode
    except FileNotFoundError:
        return (f"Graphviz 'dot' was not found, so {frames_pdf} was not created. "
                f'Install graphviz, or render {frames_gv} yourself.')
    if dot_ret != 0:
        return f"'{' '.join(cmd)}' failed with exit code {dot_ret}."
    return None


def find_roots(data):
    """Return the frames that are parents but have no parent themselves, sorted."""
    return sorted({fields['parent'] for fields in data.values()} - set(data))


def find_loop(data):
    """Return the frames of a loop in the parent links, child first, or an empty list."""
    for start in sorted(data):
        path = []
        frame = start
        while frame in data and frame not in path:
            path.append(frame)
            frame = data[frame]['parent']
        if frame in path:
            return path[path.index(frame):] + [frame]
    return []


def generate_dot(data, recorded_time):
    if len(data) == 0:
        return 'digraph G { "No tf data received" }'

    dot = 'digraph G {\n'
    for el in data:
        data_map = data[el]
        dot += '"' + data_map['parent'] + '" -> "' + str(el)+'"'
        dot += '[label=" '
        dot += 'Average rate: ' + str(data_map['rate']) + '\\n'
        dot += 'Buffer length: ' + str(data_map['buffer_length']) + '\\n'
        dot += 'Most recent transform: ' + str(data_map['most_recent_transform']) + '\\n'
        dot += 'Oldest transform: ' + str(data_map['oldest_transform']) + '\\n'
        dot += '"];\n'
    # The legend box is placed above a root of the tree. If every frame has a parent
    # (a loop), there is no root, so it goes above the first frame instead.
    roots = find_roots(data)
    top = roots[0] if roots else sorted(data)[0]
    dot += 'edge [style=invis];\n'
    dot += ' subgraph cluster_legend { style=bold; color=black; label ="view_frames Result";\n'
    dot += '"Recorded at time: ' + str(recorded_time[0] + recorded_time[1] / 1e9) + \
        '"[ shape=plaintext ] ;\n'
    dot += '}->"' + top + '";\n}'
    return dot


if __name__ == '__main__':
    sys.exit(main())
