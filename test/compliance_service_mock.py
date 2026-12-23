"""Manual integration test with the isolated local_ws FR3 mock (see README)."""
import os
from pathlib import Path
import runpy
import signal
import subprocess
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
from compliant_controllers_msgs.msg import CartesianCommand
from compliant_controllers_msgs.srv import GetControllerState, SetComplianceFrame
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def check(node):
    prefix = 'cartesian_impedance_controller/'
    reader = node.create_client(GetControllerState, prefix + 'get_controller_state')
    setter = node.create_client(SetComplianceFrame, prefix + 'set_compliance_frame')
    pub = node.create_publisher(CartesianCommand, 'cartesian_command', 1)
    static = StaticTransformBroadcaster(node)
    dynamic = TransformBroadcaster(node)
    hand = 'fr3_hand_tcp'
    virtual = '__compliance__'
    assert reader.wait_for_service(timeout_sec=25) and setter.wait_for_service(timeout_sec=5)

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done()
        return future.result()

    def expect(frame, z, stiffness):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            state = call(reader, GetControllerState.Request())
            if (state.available and state.lifecycle_state_label == 'active'
                    and state.compliance_frame == frame and state.stiffness[0] == stiffness
                    and abs(state.control_to_compliance.translation.z - z) < 1e-7):
                assert state.compliance_frame_enabled
                return state
        raise AssertionError((state.compliance_frame, state.control_to_compliance, state.stiffness[0]))

    initial = expect(hand, .1364, 200.)
    package = 'compliant_controllers_tools'
    script = Path(get_package_prefix(package)) / 'lib' / package / 'tcp_pivot.py'
    pivot = runpy.run_path(str(script))
    deadline = time.monotonic() + 5
    while not all(p.get_subscription_count() for p in (pub, static.pub_tf, dynamic.pub_tf)):
        assert time.monotonic() < deadline
        rclpy.spin_once(node, timeout_sec=.05)

    tf = TransformStamped()
    tf.header.frame_id = hand
    tf.header.stamp = node.get_clock().now().to_msg()
    tf.child_frame_id = 'test_adapter'
    tf.transform.translation.z = .01
    tf.transform.rotation.w = 1.
    static.sendTransform(tf)
    tf.child_frame_id = 'moving_adapter'
    dynamic.sendTransform(tf)

    req = SetComplianceFrame.Request(frame_id=hand)
    req.offset.translation.z = .035
    req.offset.rotation.w = 1.
    assert call(setter, req).success
    changed = expect(virtual, .1714, 200.)
    assert changed.cartesian_command.pose == initial.cartesian_command.pose
    # Existing demo can command the controller-local alias without publishing TF.
    pivot['run'](node, SimpleNamespace(frame=virtual, stiffness=1000., send=True, reset=False))
    changed = expect(virtual, .1714, 1000.)
    assert changed.stiffness[-1] == 0.
    for key in 'xyz':
        np.testing.assert_allclose(getattr(changed.cartesian_command.pose.position, key),
                                   getattr(initial.pose.position, key), atol=1e-9)
    # Commanding the hand must not change the compliance point.
    msg = pivot['command_for'](initial, 300., 10., hand)
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)
    expect(virtual, .1714, 300.)
    for invalid in ('', 'unresolved', 'fr3_link0', 'moving_adapter'):
        req.frame_id = invalid
        assert not call(setter, req).success
    req.frame_id = hand
    req.offset.rotation.w = 0.
    assert not call(setter, req).success
    req.offset.rotation.w = 1.
    req.offset.translation.z = float('nan')
    assert not call(setter, req).success
    expect(virtual, .1714, 300.)

    req.frame_id = 'test_adapter'
    req.offset.translation.z = .01
    req.offset.translation.x = .01
    assert call(setter, req).success
    state = expect(virtual, .1564, 300.)
    p = state.control_to_compliance.translation
    np.testing.assert_allclose([p.x, p.y], [.01 / np.sqrt(2), -.01 / np.sqrt(2)], atol=1e-6)
    assert call(setter, SetComplianceFrame.Request(reset=True)).success
    expect(hand, .1364, 300.)
    print('PASS virtual offset, pivot command, persistence, rejection, rotated parent and reset')


def main():
    if (not __debug__ or os.getenv('ROS_DOMAIN_ID') != '191'
            or os.getenv('ROS_LOCALHOST_ONLY') != '1'):
        raise SystemExit('Requires localhost domain 191 with assertions enabled')
    rclpy.init()
    node = rclpy.create_node('test_compliance_service', namespace='/fr3')
    probe = node.create_client(GetControllerState, 'cartesian_impedance_controller/get_controller_state')
    if probe.wait_for_service(timeout_sec=1):
        raise RuntimeError('Test domain already occupied')
    launch = subprocess.Popen([
        'ros2', 'launch', 'compliant_controllers_fr3', 'local.launch.xml',
        'assembly:=kwr75b,hand,d405', 'hardware:=mock', 'start_controller:=true',
    ], start_new_session=True)
    try:
        check(node)
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
