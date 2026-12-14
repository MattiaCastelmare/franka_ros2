"""ROS helpers shared by the nodes: joint state, URDF, controller switch."""

import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import (
    ExternalShutdownException,
    MultiThreadedExecutor,
    SingleThreadedExecutor,
)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from franka_thales_experiments.utils import quiet_shutdown
from franka_thales_experiments.utils.urdf_chain import KinematicChain, matrix_to_quaternion

# robot_state_publisher publishes /robot_description once, with durability transient local
ROBOT_DESCRIPTION_QOS = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def run_node(node_factory, args=None, multithreaded=False):
    """The nodes' common main(): spin and a clean exit on Ctrl-C.

    On Ctrl-C rclpy closes the context while a timer may still publish: the errors that
    come after the context is closed are not faults and are ignored.
    """
    rclpy.init(args=args)
    quiet_shutdown.install()
    node = None
    try:
        node = node_factory()
        executor = MultiThreadedExecutor() if multithreaded else SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # 13/11 (start-up self-test): at the Ctrl-C a subscription take can fail ("Unable to convert call argument to Python object")
        # a moment BEFORE rclpy marks the context as shut down: give the shutdown 0.5 s, then it is a real fault only if rclpy still runs
        if quiet_shutdown.still_running():
            raise
    finally:
        if node is not None and hasattr(node, 'stop_workers'):  # GPU worker threads: stopped before the interpreter closes
            try:
                node.stop_workers()
            except (Exception, KeyboardInterrupt):  # noqa: BLE001
                pass
        # 13/11 (self-test: the voice nodes' traceback at the stop): a second Ctrl-C / SIGINT while closing is the same stop, not a fault
        if node is not None:
            try:
                node.destroy_node()
            except (Exception, KeyboardInterrupt):  # noqa: BLE001 - while closing, the context may already be invalid
                pass
        try:
            rclpy.try_shutdown()
        except (Exception, KeyboardInterrupt):  # noqa: BLE001
            pass


class JointStateCache:
    """The last joint state, reordered by joint_names (joint_states has no guaranteed
    order)."""

    def __init__(self, joint_names):
        self.joint_names = list(joint_names)
        self.position = None
        self.velocity = None
        self.stamp = None

    def update(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if not all(name in index for name in self.joint_names):
            return False
        order = [index[name] for name in self.joint_names]
        self.position = np.array([msg.position[i] for i in order])
        if len(msg.velocity) == len(msg.name):
            self.velocity = np.array([msg.velocity[i] for i in order])
        else:
            self.velocity = np.zeros(len(order))
        self.stamp = msg.header.stamp
        return True

    @property
    def ready(self):
        return self.position is not None


def subscribe_robot_description(node, base_link, tip_link, callback, topic="/robot_description"):
    """Calls callback(chain) as soon as the URDF arrives on topic (the FR3 driver: /NS_1/robot_description)."""

    def on_description(msg):
        try:
            chain = KinematicChain.from_urdf(msg.data, base_link, tip_link)
        except Exception as e:  # noqa: BLE001 - l'URDF arriva da fuori, si segnala e si aspetta
            node.get_logger().error(f"URDF not valid for {base_link} -> {tip_link}: {e}")
            return
        callback(chain)

    return node.create_subscription(
        String, topic, on_description, ROBOT_DESCRIPTION_QOS
    )


class ControllerSwitcher:
    """Activates a ros2_control controller and deactivates those using the same interfaces.

    joint_trajectory_controller and joint_velocity_controller both command the joint
    positions, so only one can be active at a time. If controller_manager does not answer
    (e.g. with the tests' kinematic simulator) the switch is skipped with a warning.
    """

    def __init__(self, node, controller_manager="/controller_manager", timeout=2.0):
        self._node = node
        self._timeout = timeout
        try:
            from controller_manager_msgs.srv import ListControllers, SwitchController
        except ImportError:
            self._switch = self._list = None
            return
        self._SwitchController = SwitchController
        self._ListControllers = ListControllers
        self._switch = node.create_client(
            SwitchController, f"{controller_manager}/switch_controller"
        )
        self._list = node.create_client(ListControllers, f"{controller_manager}/list_controllers")

    def _call(self, client, request):
        """A synchronous call with a timeout. The node must spin in a MultiThreadedExecutor
        (or the caller be in another thread), else the answer is never processed."""
        if not client.wait_for_service(timeout_sec=self._timeout):
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self._timeout):
            client.remove_pending_request(future)
            return None
        return future.result()

    def active_controllers(self):
        if self._list is None:
            return None
        response = self._call(self._list, self._ListControllers.Request())
        if response is None:
            return None
        return {c.name for c in response.controller if c.state == "active"}

    def activate(self, controller, conflicting):
        """Activates controller, deactivating those in conflicting that are active."""
        active = self.active_controllers()
        if active is None:
            self._node.get_logger().warn(
                "controller_manager does not answer: controller switch skipped"
            )
            return True
        if controller in active:
            return True
        request = self._SwitchController.Request()
        request.activate_controllers = [controller]
        request.deactivate_controllers = [c for c in conflicting if c in active]
        request.strictness = self._SwitchController.Request.STRICT
        response = self._call(self._switch, request)
        if response is None or not response.ok:
            self._node.get_logger().error(f"Impossibile attivare {controller}")
            return False
        self._node.get_logger().info(
            f"Attivato {controller}"
            + (f", disattivato {', '.join(request.deactivate_controllers)}"
               if request.deactivate_controllers else "")
        )
        return True
