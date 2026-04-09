#!/usr/bin/env python3

import time

import rclpy
import rclpy.logging
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from aimdk_msgs.srv import GetMcAction, SetMcAction


class McActionProxy(Node):
    def __init__(self):
        super().__init__("mc_action_proxy")

        self.declare_parameter("target_get_service", "/aimdk_5Fmsgs/srv/GetMcAction")
        self.declare_parameter("target_set_service", "/aimdk_5Fmsgs/srv/SetMcAction")
        self.declare_parameter("expose_get_service", "/aimdk_5Fmsgs/srv/GetMcAction_host")
        self.declare_parameter("expose_set_service", "/aimdk_5Fmsgs/srv/SetMcAction_host")
        self.declare_parameter("call_timeout_sec", 3.0)

        self._timeout = float(self.get_parameter("call_timeout_sec").value)
        self._cb_group = ReentrantCallbackGroup()

        self._target_get = str(self.get_parameter("target_get_service").value)
        self._target_set = str(self.get_parameter("target_set_service").value)
        self._expose_get = str(self.get_parameter("expose_get_service").value)
        self._expose_set = str(self.get_parameter("expose_set_service").value)

        self._get_client = self.create_client(
            GetMcAction,
            self._target_get,
            callback_group=self._cb_group,
        )
        self._set_client = self.create_client(
            SetMcAction,
            self._target_set,
            callback_group=self._cb_group,
        )

        self._get_srv = self.create_service(
            GetMcAction,
            self._expose_get,
            self._handle_get,
            callback_group=self._cb_group,
        )
        self._set_srv = self.create_service(
            SetMcAction,
            self._expose_set,
            self._handle_set,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"Get proxy: {self._expose_get} -> {self._target_get}; "
            f"Set proxy: {self._expose_set} -> {self._target_set}"
        )

    def _wait_result(self, future, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.done()

    def _handle_get(self, request, response):
        if not self._get_client.wait_for_service(timeout_sec=0.2):
            self.get_logger().error(f"Target service unavailable: {self._target_get}")
            return response

        future = self._get_client.call_async(request)
        if not self._wait_result(future, self._timeout):
            self.get_logger().error("GetMcAction proxy timeout")
            return response

        result = future.result()
        if result is None:
            self.get_logger().error("GetMcAction proxy failed: empty result")
            return response

        response.header = result.header
        response.info = result.info
        return response

    def _handle_set(self, request, response):
        if not self._set_client.wait_for_service(timeout_sec=0.2):
            self.get_logger().error(f"Target service unavailable: {self._target_set}")
            return response

        future = self._set_client.call_async(request)
        if not self._wait_result(future, self._timeout):
            self.get_logger().error("SetMcAction proxy timeout")
            return response

        result = future.result()
        if result is None:
            self.get_logger().error("SetMcAction proxy failed: empty result")
            return response

        response.response = result.response
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = McActionProxy()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        rclpy.logging.get_logger("mc_action_proxy").error(str(exc))
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()