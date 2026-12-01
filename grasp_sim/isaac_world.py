"""Isaac Sim world of the grasp simulation: the scene of scene.py and the topics of mujoco_world.py, so the pipeline and
grasp_sim.py run unchanged. For the lab PC (RTX 5090): Isaac Sim 5.1 needs >= 16 GB VRAM, 32 GB RAM and driver
>= 580.65, more than the laptop has. Written for the 5.1 API and never run here: the first run is in the lab.

Run on the lab PC, two terminals:
  1. franka_ros2 container (the pipeline, grasp_sim.py, the URDF for the importer in .hand_tmp/grasp_sim/fr3.urdf):
       ros2 launch /ros2_ws/src/grasp_sim/grasp_sim.launch.py sim:=isaac
  2. host, Isaac Sim 5.1 container (Ubuntu 22.04: its internal ROS 2 Humble, rclpy for Python 3.11):
       xhost +local:
       docker run --rm -it --gpus all --network host -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e DISPLAY \
         -v /tmp/.X11-unix:/tmp/.X11-unix -v ~/Desktop/franka_ros2:/ros2_ws/src \
         -e ROS_DISTRO=humble -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=87 -e ROS_LOCALHOST_ONLY=1 \
         -e FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/src/fastdds_no_shm.xml \
         -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib \
         --entrypoint /isaac-sim/python.sh nvcr.io/nvidia/isaac-sim:5.1.0 /ros2_ws/src/grasp_sim/isaac_world.py
     (UDP between the two containers, as the no_shm profile of the franka_ros2 container; without DISPLAY headless)

Differences from MuJoCo:
  robot    URDF of franka_description (xacro of the launch) through the URDF importer; the links do not feel gravity
           (the Franka firmware compensates it) and the joint drives track q_des, qdot_des integrated from qddot_nom
           (as rt_torque_controller), stiffness / damping of franka_sim's fr3.xml actuators, torque limits 87 / 12 Nm
  gripper  finger drives at 0 / 0.04 m with 40 N maximum force
  user     kinematic hands and held objects moved at every physics step; hand-object contacts filtered out;
           /grasp_sim/park as in MuJoCo
  contacts not logged (MuJoCo only)
"""

import array
import os
import threading
import time

from isaacsim import SimulationApp

app = SimulationApp({'headless': not os.environ.get('DISPLAY')})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension('isaacsim.ros2.bridge')  # rclpy and the standard messages
enable_extension('isaacsim.asset.importer.urdf')
app.update()

import numpy as np  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
try:  # Isaac Sim 5.x importer; 6.x: URDFImporter, URDF -> USD file referenced in the stage
    from isaacsim.asset.importer.urdf import _urdf  # noqa: E402
except ImportError:
    _urdf = None
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.sensors.camera import Camera  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, JointState  # noqa: E402
from std_msgs.msg import Bool, Empty, Float64MultiArray, Header, String  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

import scene  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, '..', '.hand_tmp', 'grasp_sim', 'fr3.urdf')
DT, CAMERA_DT = 0.002, 1.0 / 30.0
JOINT_STATE_EVERY = 2
COMMAND_TIMEOUT_S, BRAKE_S, E_MAX, P_MAX = 0.1, 0.2, 1.0, 0.15
KP = [4500.0, 4500.0, 3500.0, 3500.0, 2000.0, 2000.0, 2000.0]  # franka_sim fr3.xml position actuators
KD = [450.0, 450.0, 350.0, 350.0, 200.0, 200.0, 200.0]
TORQUE_LIMIT = [87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0]
PARK = np.array([3.0, 0.0, scene.FLOOR_Z + 0.1])


def add_shape(stage, path, kind, size, pos, quat, rgba, collide=True):
    """One part of an object or hand (scene.py sizes: sphere r, cylinder / capsule r + half length on z, box halves)."""
    if kind == 'sphere':
        geom = UsdGeom.Sphere.Define(stage, path)
        geom.CreateRadiusAttr(size[0])
    elif kind in ('cylinder', 'capsule'):
        geom = (UsdGeom.Cylinder if kind == 'cylinder' else UsdGeom.Capsule).Define(stage, path)
        geom.CreateRadiusAttr(size[0])
        geom.CreateHeightAttr(2.0 * size[1])
        geom.CreateAxisAttr('Z')
    else:
        geom = UsdGeom.Cube.Define(stage, path)
        geom.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(geom)
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    xf.AddOrientOp().Set(Gf.Quatf(*map(float, quat)))
    if kind == 'box':
        xf.AddScaleOp().Set(Gf.Vec3f(*(2.0 * float(h) for h in size)))
    geom.CreateDisplayColorAttr([Gf.Vec3f(*rgba[:3])])
    if collide:
        UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
    return geom


def capsule_between(stage, path, a, b, r, rgba):
    a, b = np.asarray(a, float), np.asarray(b, float)
    z = (b - a) / max(np.linalg.norm(b - a), 1e-9)
    x = np.cross([0.0, 1.0, 0.0] if abs(z[1]) < 0.9 else [1.0, 0.0, 0.0], z)
    x /= np.linalg.norm(x)
    R = np.column_stack([x, np.cross(z, x), z])
    add_shape(stage, path, 'capsule', (r, np.linalg.norm(b - a) / 2.0), (a + b) / 2.0, scene.matrix_quat(R), rgba)


def build(stage):
    """Table, floor, lights, objects, hands, robot (URDF); returns (robot prim path, object paths, hand paths)."""
    UsdLux.DomeLight.Define(stage, '/World/dome').CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, '/World/sun')
    sun.CreateIntensityAttr(1500.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-30.0, 20.0, 0.0))
    add_shape(stage, '/World/table', 'box', scene.TABLE['half'], scene.TABLE['pos'], (1, 0, 0, 0), (0.9, 0.9, 0.88))

    objects = {}
    for i, (name, o) in enumerate(scene.OBJECTS.items()):
        path = f'/World/objects/{name}'
        prim = UsdGeom.Xform.Define(stage, path).GetPrim()
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(*(PARK + [0.0, 0.3 * i, 0.0])))
        UsdGeom.Xformable(prim).AddOrientOp().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(o['mass'])
        for j, (kind, size, pos, quat, rgba) in enumerate(o['parts']):
            add_shape(stage, f'{path}/p{j}', kind, size, pos, quat, rgba)
        objects[name] = path

    hands = {}
    for i, posture in enumerate(scene.POSTURES):
        path = f'/World/hands/{posture}'
        prim = UsdGeom.Xform.Define(stage, path).GetPrim()
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(*(PARK + [0.0, -0.5 - 0.5 * i, -1.0])))
        UsdGeom.Xformable(prim).AddOrientOp().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        body = UsdPhysics.RigidBodyAPI.Apply(prim)
        body.CreateKinematicEnabledAttr(True)
        add_shape(stage, f'{path}/palm', 'box', scene.PALM_BOX['half'], scene.PALM_BOX['pos'], (1, 0, 0, 0), scene.SKIN)
        for j, (a, b, r) in enumerate(scene.hand_capsules(posture)):
            capsule_between(stage, f'{path}/c{j}', a, b, r, scene.SKIN)
        UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets(list(objects.values()))
        hands[posture] = path

    if _urdf is not None:
        config = _urdf.ImportConfig()
        config.fix_base, config.merge_fixed_joints, config.make_default_prim = True, False, False
        config.self_collision, config.convex_decomp, config.distance_scale, config.density = False, False, 1.0, 0.0
        _, model = omni.kit.commands.execute('URDFParseFile', urdf_path=URDF, import_config=config)
        _, robot = omni.kit.commands.execute('URDFImportRobot', urdf_robot=model, import_config=config)
    else:
        config = URDFImporterConfig(urdf_path=URDF, usd_path=os.path.join(os.path.dirname(URDF), 'fr3_usd'),
                                    fix_base=True, merge_fixed_joints=False, allow_self_collision=False)
        usd = URDFImporter(config).import_urdf()
        prim = stage.DefinePrim('/World/fr3', 'Xform')
        prim.GetReferences().AddReference(usd)
        prim.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')  # rigid bodies, joints, root
        robot = next((str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith('/World/fr3')
                      and p.HasAPI(UsdPhysics.ArticulationRootAPI)), '/World/fr3')
    for prim in stage.Traverse():  # gravity compensated by the Franka firmware
        if str(prim.GetPath()).startswith(robot) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
    return robot, objects, hands


def find(stage, root, name):
    return next(str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith(root) and p.GetName() == name)


class RosWorld(Node):
    """ROS side: the same topics as mujoco_world.World."""

    def __init__(self):
        super().__init__('grasp_sim_world')
        self.lock = threading.Lock()
        self.qddot, self.qddot_t, self.hand, self.held, self.close = None, None, None, '', False
        self.create_subscription(Float64MultiArray, '/NS_1/qddot_nom', self.on_qddot, 10)
        self.create_subscription(PoseStamped, '/grasp_sim/hand_target', self.on_hand, 10)
        self.create_subscription(String, '/grasp_sim/held', lambda m: setattr(self, 'held', m.data), 10)
        self.create_subscription(Bool, '/grasp_sim/gripper', lambda m: setattr(self, 'close', m.data), 10)
        self.create_subscription(Empty, '/grasp_sim/park', lambda m: setattr(self, 'park_request', True), 10)
        self.park_request = False
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.js_pubs = [self.create_publisher(JointState, t, 10) for t in ('/NS_1/joint_states',
                                                                          '/NS_1/franka/joint_states')]
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.cam_pubs = {name: {k: self.create_publisher(typ, c['ns'] + topic, 5) for k, typ, topic in (
            ('rgb', Image, '/color/image_raw'), ('depth', Image, '/aligned_depth_to_color/image_raw'),
            ('info', CameraInfo, '/color/camera_info'), ('dinfo', CameraInfo, '/aligned_depth_to_color/camera_info'))}
            for name, c in scene.CAMERAS.items()}
        self.mask_pub = self.create_publisher(Image, '/d405/d405/object_mask', 5)
        self.t = 0.0

    def on_qddot(self, msg):
        if len(msg.data) >= 7:
            with self.lock:
                self.qddot, self.qddot_t = np.array(msg.data[:7]), self.t

    def on_hand(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        with self.lock:
            self.hand = (np.array([p.x, p.y, p.z]), scene.quat_matrix((q.w, q.x, q.y, q.z)))

    def stamp(self):
        return rclpy.time.Time(seconds=int(self.t), nanoseconds=int(round((self.t - int(self.t)) * 1e9))).to_msg()

    def image(self, name, encoding, array_, frame):
        h, w = array_.shape[:2]
        return Image(header=Header(stamp=self.stamp(), frame_id=frame), height=h, width=w, encoding=encoding,
                     step=array_.strides[0], data=array.array('B', np.ascontiguousarray(array_).tobytes()))


def main():
    rclpy.init()
    ros = RosWorld()
    executor = SingleThreadedExecutor()
    executor.add_node(ros)
    threading.Thread(target=executor.spin, daemon=True).start()

    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=CAMERA_DT)
    world.scene.add_default_ground_plane(z_position=scene.FLOOR_Z)
    stage = omni.usd.get_context().get_stage()
    robot_path, object_paths, hand_paths = build(stage)
    robot = world.scene.add(SingleArticulation(prim_path=robot_path, name='fr3'))
    objects = {n: world.scene.add(SingleRigidPrim(prim_path=p, name=n)) for n, p in object_paths.items()}
    hands = {n: world.scene.add(SingleRigidPrim(prim_path=p, name='hand_' + n)) for n, p in hand_paths.items()}

    link8 = find(stage, robot_path, 'fr3_link8')
    cameras = {}
    for name, c in scene.CAMERAS.items():
        w, h, K = scene.camera_info(name)
        R, t = c['pose']
        path = (link8 if c['parent'] == 'fr3_link8' else '/World') + '/cam_' + name
        cam = Camera(prim_path=path, resolution=(w, h), frequency=30)
        cameras[name] = (cam, R, t)
    world.reset()

    dof = {n: i for i, n in enumerate(robot.dof_names)}
    arm, fingers = [dof[n] for n in scene.JOINTS], [dof[n] for n in scene.FINGERS]
    ctrl = robot.get_articulation_controller()
    kps, kds, efforts = np.zeros(len(dof)), np.zeros(len(dof)), np.zeros(len(dof))
    kps[arm], kds[arm], efforts[arm] = KP, KD, TORQUE_LIMIT
    kps[fingers], kds[fingers], efforts[fingers] = 2000.0, 40.0, scene.GRASP_FORCE_N
    ctrl.set_gains(kps=kps, kds=kds)
    ctrl.set_max_efforts(efforts)
    q0 = np.zeros(len(dof))
    q0[arm], q0[fingers] = scene.Q_HOME, scene.FINGER_OPEN_M
    robot.set_joint_positions(q0)
    q_des, qd_des = np.array(scene.Q_HOME), np.zeros(7)

    for name, (cam, R, t) in cameras.items():
        cam.initialize()
        w, h, K = scene.camera_info(name)
        cam.set_horizontal_aperture(20.955)
        cam.set_vertical_aperture(20.955 * h / w)
        cam.set_focal_length(K[0, 0] * 20.955 / w)
        cam.set_clipping_range(0.05, 20.0)
        if name == 'main':
            cam.set_world_pose(position=t, orientation=scene.matrix_quat(R), camera_axes='ros')
        else:
            cam.set_local_pose(translation=t, orientation=scene.matrix_quat(R), camera_axes='ros')
        cam.add_distance_to_image_plane_to_frame()
        if name == 'd405':
            cam.add_instance_id_segmentation_to_frame()
    grip = {n: scene.object_in_hand(n) for n in scene.OBJECTS}
    parked = {n: hands[n].get_world_pose()[0] for n in hands}
    object_parked = {n: objects[n].get_world_pose()[0] for n in objects}
    noise = {name: scene.DepthNoise(name, np.random.default_rng(0)) for name in scene.CAMERAS}
    state = {'step': 0, 'last_object': None, 'attached': ''}

    def control(step_size):
        nonlocal q_des, qd_des
        ros.t = world.current_time
        with ros.lock:
            qddot, qddot_t, hand, held, close = ros.qddot, ros.qddot_t, ros.hand, ros.held, ros.close
        q, qd = robot.get_joint_positions()[arm], robot.get_joint_velocities()[arm]
        fresh = qddot is not None and ros.t - qddot_t <= COMMAND_TIMEOUT_S
        a = np.zeros(7) if qddot is None else qddot if fresh else -qd / BRAKE_S
        if qddot is None:
            q_des, qd_des = np.array(scene.Q_HOME), np.zeros(7)
        else:
            qd_des = np.clip(qd_des + a * step_size, qd - E_MAX, qd + E_MAX)
            q_des = np.clip(q_des + qd_des * step_size, q - P_MAX, q + P_MAX)
        positions, velocities = np.zeros(len(dof)), np.zeros(len(dof))
        positions[arm], velocities[arm] = q_des, qd_des
        positions[fingers] = 0.0 if close else scene.FINGER_OPEN_M
        robot.apply_action(ArticulationAction(joint_positions=positions, joint_velocities=velocities))

        posture = scene.OBJECTS[held]['posture'] if held else (
            scene.OBJECTS[state['last_object']]['posture'] if state['last_object'] else 'cup')
        for p, prim in hands.items():
            if p == posture and hand is not None:
                prim.set_world_pose(position=hand[0], orientation=scene.matrix_quat(hand[1]))
            else:
                prim.set_world_pose(position=parked[p])
        attached = held if hand is not None else ''
        if ros.park_request:  # the person picks up what fell
            ros.park_request = False
            for n, obj in objects.items():
                if n != attached:
                    obj.set_world_pose(position=object_parked[n], orientation=np.array([1.0, 0.0, 0.0, 0.0]))
                    obj.set_linear_velocity(np.zeros(3))
                    obj.set_angular_velocity(np.zeros(3))
        if attached != state['attached']:  # take: kinematic in the hand; let go: dynamic, at rest
            for n, obj in objects.items():
                UsdPhysics.RigidBodyAPI(obj.prim).GetKinematicEnabledAttr().Set(n == attached)
            if state['attached']:
                objects[state['attached']].set_linear_velocity(np.zeros(3))
                objects[state['attached']].set_angular_velocity(np.zeros(3))
            state['attached'] = attached
        if attached:
            state['last_object'] = attached
            p, R = grip[attached]
            objects[attached].set_world_pose(position=hand[0] + hand[1] @ p,
                                             orientation=scene.matrix_quat(hand[1] @ R))

        state['step'] += 1
        ros.clock_pub.publish(Clock(clock=ros.stamp()))
        if state['step'] % JOINT_STATE_EVERY == 0:
            js = JointState(name=[*scene.JOINTS, *scene.FINGERS])
            js.header.stamp = ros.stamp()
            allq, allqd = robot.get_joint_positions(), robot.get_joint_velocities()
            js.position = [float(allq[i]) for i in arm + fingers]
            js.velocity = [float(allqd[i]) for i in arm + fingers]
            for pub in ros.js_pubs:
                pub.publish(js)

    world.add_physics_callback('grasp_sim_control', control)
    ros.get_logger().info('Isaac Sim world ready (FR3, D455, D405, ' + ', '.join(scene.OBJECTS) + ')')

    wall0 = time.perf_counter()
    while app.is_running() and rclpy.ok():
        world.step(render=True)
        stamp = ros.stamp()
        for name, (cam, _, _) in cameras.items():
            c, (w, h, K) = scene.CAMERAS[name], scene.camera_info(name)
            frame = cam.get_current_frame()
            rgba = cam.get_rgba()
            depth = frame.get('distance_to_image_plane')
            if rgba is None or depth is None or rgba.size == 0:
                continue
            pubs = ros.cam_pubs[name]
            pubs['rgb'].publish(ros.image(name, 'rgb8', rgba[:, :, :3].astype(np.uint8), c['frame']))
            mm = np.clip(np.round(noise[name](np.nan_to_num(depth, posinf=0.0)) * 1000.0), 0, 65535).astype(np.uint16)
            pubs['depth'].publish(ros.image(name, '16UC1', mm, c['frame']))
            info = CameraInfo(header=Header(stamp=stamp, frame_id=c['frame']), height=h, width=w,
                              distortion_model='plumb_bob', d=[0.0] * 5, k=list(map(float, K.ravel())),
                              r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                              p=[K[0, 0], 0.0, K[0, 2], 0.0, 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0])
            pubs['info'].publish(info)
            pubs['dinfo'].publish(info)
            if name == 'd405':
                seg = frame.get('instance_id_segmentation') or {}
                ids, labels = seg.get('data'), seg.get('info', {}).get('idToLabels', {})
                obj = state['attached'] or state['last_object']
                mask = np.zeros((h, w), np.uint8)
                if ids is not None and obj:
                    keep = [int(i) for i, path in labels.items() if str(path).startswith(object_paths[obj])]
                    mask[np.isin(ids, keep)] = 255
                ros.mask_pub.publish(ros.image(name, 'mono8', mask, c['frame']))

        out = TFMessage()
        frames = [('grasp_sim_hand', ros.hand)] if ros.hand is not None else []
        if state['last_object']:
            p, q = objects[state['last_object']].get_world_pose()
            frames.append(('grasp_sim_object', (np.asarray(p), scene.quat_matrix(q))))
        for child, (p, R) in frames:
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'base', child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, p)
            q = scene.matrix_quat(R)
            tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = \
                map(float, q)
            out.transforms.append(tf)
        if out.transforms:
            ros.tf_pub.publish(out)
        ahead = world.current_time - (time.perf_counter() - wall0)
        if ahead > 0.001:
            time.sleep(ahead)

    ros.destroy_node()
    rclpy.shutdown()
    app.close()


if __name__ == '__main__':
    main()
