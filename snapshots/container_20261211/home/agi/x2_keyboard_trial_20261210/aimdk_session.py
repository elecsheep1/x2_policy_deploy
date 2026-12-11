# Adapted from LocoMuJoCo Real, commit dc9c4d0419d2202c254b4323257759027326197b.
# Copyright (c) 2026 Al-Hafez. MIT license, see LICENSE.upstream.
# Changes: Ready accepts subsequent Business. Service node must be separate from data node.
from __future__ import annotations
import os,time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,HistoryPolicy
LATEST_QOS=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE,history=HistoryPolicy.KEEP_LAST)

class Latest:
    """The newest message on a topic, taken when asked.

    Deliberately not a callback. With one, every message is deserialized in Python on an
    executor thread, which at the robot's rates takes the GIL from the control loop for no
    benefit: the policy reads 50 states a second. Here nothing runs until :meth:`poll`.
    """

    def __init__(self, node: Node, msg_type, topic: str):
        self.msg = None
        self.received_at = 0.0
        self.count = 0
        self._type = msg_type
        self._sub = node.create_subscription(msg_type, topic, lambda _: None, LATEST_QOS)

    def poll(self) -> bool:
        """Take a new sample if there is one. ``msg`` keeps the last one if not."""
        handle = self._sub.handle
        with handle:
            taken = handle.take_message(self._type, False)
        if taken is None:
            return False
        self.msg = taken[0]
        self.received_at = time.perf_counter()
        self.count += 1
        return True

    @property
    def age(self) -> float:
        return time.perf_counter() - self.received_at

class SystemMode:
    """The robot's system state machine, which decides who commands the joints.

    In ``Business`` AgiBot's motion control publishes on the joint command topics; in
    ``Develop_MC`` it is stopped. A migration is asynchronous: the call only says the request
    was accepted, then the state reads ``IN_MOVE`` for tens of seconds (36 s on our robot).

    Needs the SDK's full ``aimdk_msgs``. The RL deploy extras' subset lacks these services,
    so they are imported here, where only the robot path reaches them.
    """

    def __init__(self, node: Node):
        from aimdk_msgs.srv import GetSystemState, MigrateSystemState
        self._node = node
        self._get = node.create_client(GetSystemState, "/aimdk_5Fmsgs/srv/GetSystemState")
        self._migrate = node.create_client(MigrateSystemState,
                                           "/aimdk_5Fmsgs/srv/MigrateSystemState")

    def _call(self, client, request, timeout: float, attempts: int):
        """A reply is lost if the call goes out before discovery has matched the reply
        channel, so a query may be retried. A migration may not."""
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"{client.srv_name} is not available")
        for _ in range(attempts):
            request.header.header.stamp = self._node.get_clock().now().to_msg()
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
            if future.done():
                return future.result()
            client.remove_pending_request(future)
        raise RuntimeError(f"{client.srv_name} did not reply")

    def get(self) -> tuple[str, int]:
        """The current mode and its status (``SystemStatus``; 1 is ready, 2 is migrating)."""
        r = self._call(self._get, self._get.srv_type.Request(), timeout=5.0, attempts=3)
        return r.cur_state, r.curr_status.value

    def enter(self, target: str, timeout: float = 120.0) -> None:
        """Migrate to ``target`` and wait until it is ready."""
        from aimdk_msgs.msg import CommonState, SystemStatus
        state, status = self.get()
        print(f"[aimdk] system state {state!r}, status {status}")
        if state in (("Ready", "Business") if target == "Ready" else (target,)) and status == SystemStatus.IN_READY:
            return
        request = self._migrate.srv_type.Request()
        request.state = target
        try:
            r = self._call(self._migrate, request, timeout=10.0, attempts=1)
        except RuntimeError as e:
            print(f"[aimdk] {e}; watching the system state instead")
        else:
            if r.header.status.value != CommonState.SUCCESS:
                raise RuntimeError(f"MigrateSystemState({target}) refused: {r.header.message!r}")
            print(f"[aimdk] migrating to {target}, which takes tens of seconds")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            time.sleep(1.0)
            state, status = self.get()
            print(f"[aimdk]   {state!r}, status {status}")
            if state in (("Ready", "Business") if target == "Ready" else (target,)) and status == SystemStatus.IN_READY:
                return
        raise RuntimeError(f"{target} not reached within {timeout:.0f} s")
