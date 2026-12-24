"""24/12/2026 GRASP_SIM_TAU_LINK: the arm's effort as the FR3's joint sensors read it (after the gearbox, no friction)."""
import mujoco
import numpy as np

import mujoco_world as W

XML = """<mujoco><option timestep="0.001"/><worldbody><body name="a" pos="0 0 1"><joint name="j" axis="0 1 0" damping="0.21" armature="0.195" frictionloss="1.137"/>
<geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.03" mass="3"/><site name="tip" pos="0.5 0 0"/></body></worldbody></mujoco>"""


def hold(motor_offset, force):
    """The link held near level by a stiff motor, with an error of motor_offset [Nm] hidden by the friction and a force [N] at its tip."""
    m = mujoco.MjModel.from_xml_string(XML)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for _ in range(3000):
        mujoco.mj_forward(m, d)
        J = np.zeros((3, 1))
        mujoco.mj_jacSite(m, d, J, None, 0)
        ext = J.T @ np.array([0.0, 0.0, force])
        d.qfrc_applied[:] = d.qfrc_bias - ext + motor_offset - 0.0 * d.qvel   # the motor holds the load, wrong by motor_offset
        d.xfrc_applied[1, :3] = [0.0, 0.0, force]
        d.xfrc_applied[1, 3:] = np.cross(d.site_xpos[0] - d.xipos[1], [0.0, 0.0, force])
        mujoco.mj_step(m, d)
    return d.qfrc_bias.copy(), ext, d.qfrc_applied.copy(), W.link_torque(m, d, np.array([0]))


def test_friction_is_not_in_the_joint_sensor():
    bias, ext, motor, link = hold(0.8, 0.0)
    assert abs(motor[0] - bias[0]) > 0.7            # the motor is 0.8 Nm off, held by the friction ...
    assert abs(link[0] - bias[0]) < 0.02            # ... the joint sensor reads the gravity only


def test_a_pull_is_read_whole():
    bias, ext, motor, link = hold(0.8, 6.0)
    assert abs((link[0] - bias[0]) + ext[0]) < 0.02 and abs(ext[0]) > 2.5
