"""design/params.json から MuJoCo のモデル（箱の胴体と円柱の車輪）を作る。

出力: sim/out/robot.xml・robot_backlash.xml（ギアの遊びを入れたもの）
座標: x = 右、y = 前、z = 上。胴体の原点は車軸の中心。車輪の関節は軸 -x なので、正の回転で前へ進む。
使い方: python sim/make_model.py
"""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "sim" / "out"

ARMATURE = 3e-7        # モータの回転子の慣性を車輪の軸で見た値 [kg·m²]（目安、資料なし）
ROTOR_MASS = 1e-4      # 遊びのモデルで、モータの回る部分に置く計算用の小さな質量 [kg]
# params.json に無い値の目安。前後の動きにはほとんど効かない
ROLL_INERTIA = 1.7e-4         # 胴体が左右に倒れる向きの慣性 [kg·m²]
WHEEL_SIDE_INERTIA = 9.3e-7   # 車輪 1 個の、車軸に直交する向きの慣性 [kg·m²]
TIRE_HALF_WIDTH = 0.00175     # タイヤの幅の半分 [m]
HULL_CENTRE, HULL_HALF = (0, -0.004, 0.0317), (0.0375, 0.016, 0.0449)   # 胴体の箱（床に当たる形）[m]


def backlash_xml(xml):
    """車輪の軸とは別に、胴体の中で回るモータ側の関節 rotor_r・rotor_l を足し、モータの力・逆起電力・
    静止摩擦・回転子の慣性をそちらへ移す。モータ側と車輪のあいだは core.py が、遊びを超えたときだけ
    ばねでつなぐ。固いばねを解くため周期を 0.1 ms にする。"""
    xml = xml.replace('timestep="0.001"', 'timestep="0.0001"')
    for tag in ("wheel_r", "wheel_l"):
        m = re.search(rf'<body name="{tag}" pos="([^"]+)">\s*<joint name="{tag}" type="hinge" axis="-1 0 0" '
                      r'armature="([^"]+)" frictionloss="([^"]+)"/>', xml)
        assert m, tag
        rotor = tag.replace("wheel", "rotor")
        new = (f'<body name="{rotor}" pos="{m[1]}"><joint name="{rotor}" type="hinge" axis="-1 0 0" armature="{m[2]}" '
               f'frictionloss="{m[3]}"/><inertial pos="0 0 0" mass="{ROTOR_MASS}" diaginertia="1e-9 1e-9 1e-9"/></body>\n'
               f'      <body name="{tag}" pos="{m[1]}">\n        <joint name="{tag}" type="hinge" axis="-1 0 0"/>')
        xml = xml[:m.start()] + new + xml[m.end():]
        xml = xml.replace(f'joint="{tag}" ctrlrange', f'joint="{rotor}" ctrlrange')
    return xml


def robot_xml(P):
    r, ts = P["wheel_radius"], P["stall_torque_per_motor"]
    damping = ts / (P["wheel_vmax"] / r)      # 逆起電力: トルクが速さとともに減る傾き
    wheel_inertia = P["wheel_inertia"] / 2 - ARMATURE   # params.json は 2 個分で、回転子の分を含む
    vec = lambda v: " ".join(f"{x:.6g}" for x in v)
    wheels = motors = ""
    for tag, side in (("r", 1), ("l", -1)):
        wheels += f'''
      <body name="wheel_{tag}" pos="{side * P["wheel_track"] / 2:.5f} 0 0">
        <joint name="wheel_{tag}" type="hinge" axis="-1 0 0" armature="{ARMATURE}" frictionloss="{P["motor_friction"]:.6g}"/>
        <inertial pos="0 0 0" mass="{P["wheel_mass"] / 2:.6g}" diaginertia="{vec((wheel_inertia, WHEEL_SIDE_INERTIA, WHEEL_SIDE_INERTIA))}"/>
        <geom type="cylinder" size="{r:.5f} {TIRE_HALF_WIDTH}" euler="0 90 0" rgba="0.2 0.2 0.2 1" friction="1.0 0.005 0.0001"/>
      </body>'''
        motors += f'''
    <general name="motor_{tag}" joint="wheel_{tag}" ctrlrange="-1 1" ctrllimited="true" gainprm="{ts:.6g}" biastype="affine" biasprm="0 0 {-damping:.6g}"/>'''
    return f'''<mujoco model="two_wheel_balancer">
  <compiler angle="degree" inertiafromgeom="false"/>
  <option timestep="0.001" integrator="implicitfast"/>
  <worldbody>
    <light pos="0.3 -0.5 1.2" dir="-0.3 0.5 -1"/>
    <geom name="floor" type="plane" size="5 5 0.1" rgba="0.9 0.9 0.88 1" friction="1.0 0.005 0.0001"/>
    <body name="body" pos="0 0 {r:.5f}">
      <freejoint name="root"/>
      <inertial pos="{vec((0, P["body_com_y"], P["body_com_height"]))}" mass="{P["body_mass"]:.6g}" diaginertia="{vec((P["body_inertia_pitch"], ROLL_INERTIA, P["body_inertia_yaw"]))}"/>
      <geom name="hull" type="box" pos="{vec(HULL_CENTRE)}" size="{vec(HULL_HALF)}" rgba="0.8 0.8 0.8 1" friction="0.5 0.005 0.0001"/>
      <site name="imu" pos="{vec(P["imu_pos"])}" xyaxes="1 0 0 0 0 1" size="0.002"/>{wheels}
    </body>
  </worldbody>
  <actuator>{motors}
  </actuator>
  <sensor>
    <accelerometer name="acc" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>
'''


def main():
    P = json.loads((ROOT / "design" / "params.json").read_text(encoding="utf-8"))
    OUT.mkdir(exist_ok=True)
    xml = robot_xml(P)
    (OUT / "robot.xml").write_text(xml, encoding="utf-8")
    (OUT / "robot_backlash.xml").write_text(backlash_xml(xml), encoding="utf-8")
    print("書いた: sim/out/robot.xml・robot_backlash.xml")


if __name__ == "__main__":
    main()
