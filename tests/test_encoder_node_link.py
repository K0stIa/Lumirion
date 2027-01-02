"""What encoder_node puts on the wire to keep the head safe: heartbeats while it
runs, a stop when it shuts down, and a stop that was requested while the serial
link was down. Needs ROS 2 (rclpy) and pyserial; skipped elsewhere."""

import os
import pty
import signal
import time
import tty

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('serial')

from std_msgs.msg import String  # noqa: E402

from encoder_bridge.encoder_node import EncoderNode  # noqa: E402


class Wire:
    """The Teensy end of a pseudo-terminal, reachable through a stable symlink."""

    def __init__(self, link):
        self.link = str(link)
        self.master = None
        self.plug()

    def plug(self):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        os.set_blocking(self.master, False)
        if os.path.lexists(self.link):
            os.unlink(self.link)
        os.symlink(os.ttyname(slave), self.link)
        self._slave = slave

    def unplug(self):
        os.close(self.master)
        os.close(self._slave)
        os.unlink(self.link)
        self.master = None

    def read(self):
        try:
            return os.read(self.master, 65536)
        except (BlockingIOError, OSError):
            return b''


@pytest.fixture
def wire(tmp_path):
    w = Wire(tmp_path / 'ttyTeensy')
    yield w
    if w.master is not None:
        w.unplug()


@pytest.fixture
def node(wire):
    handlers = {s: signal.getsignal(s) for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP,
                                                 signal.SIGABRT)}
    rclpy.init(args=['--ros-args', '-p', f'serial_port:={wire.link}', '-p', 'reconnect_delay:=0.3',
                     '-p', 'data_timeout:=1.0'])
    n = EncoderNode()
    yield n
    if not n._shutdown:
        n.destroy_node()
    rclpy.shutdown()
    for s, h in handlers.items():
        signal.signal(s, h)


def collect(node, wire, seconds, until=None):
    """Spins the node and returns what reached the Teensy end within `seconds`."""
    got = b''
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        if wire.master is not None:
            got += wire.read()
        if until is not None and until in got:
            break
    return got


def lines(data):
    return data.decode(errors='replace').split('\n')


def test_heartbeats_flow_while_the_node_runs(node, wire):
    got = collect(node, wire, 3.0)
    assert lines(got).count('w') >= 4


def test_heartbeats_stop_when_the_executor_hangs(node, wire):
    assert lines(collect(node, wire, 2.0)).count('w') >= 2
    time.sleep(2.5)  # nothing spins the node: its callbacks are dead
    wire.read()
    time.sleep(2.0)
    assert lines(wire.read()).count('w') == 0
    assert lines(collect(node, wire, 2.0)).count('w') >= 2  # and they resume with it


def test_shutdown_sends_stop(node, wire):
    assert b'w\n' in collect(node, wire, 2.0, until=b'w\n')
    node.destroy_node()
    time.sleep(0.2)
    assert 'x' in lines(wire.read())


def test_stop_requested_while_disconnected_is_sent_on_reconnect(node, wire):
    assert b'w\n' in collect(node, wire, 2.0, until=b'w\n')
    wire.unplug()
    deadline = time.monotonic() + 6.0
    while node.serial_connected and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert not node.serial_connected
    pub = node.create_publisher(String, '/motor_cmd', 10)
    pub.publish(String(data='x'))
    collect(node, wire, 0.5)
    wire.plug()
    got = collect(node, wire, 6.0, until=b'x\n')
    assert 'x' in lines(got)
