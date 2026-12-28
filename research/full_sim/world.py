"""A Gazebo Classic planar vehicle test, with rectangles from the exact map grid."""
import sys
from pathlib import Path
from xml.sax.saxutils import escape


def model(name, shape, pose, mode):
    fixed = "<static>true</static>" if mode == "static" else ""
    kin = "<kinematic>true</kinematic>" if mode == "kinematic" else ""
    return f"""<model name="{name}">{fixed}<pose>{pose} 0 0 0</pose><link name="body">{kin}
    <gravity>false</gravity><self_collide>false</self_collide>
    <inertial><mass>15</mass><inertia><ixx>1.3</ixx><iyy>1.6</iyy><izz>2.05</izz></inertia></inertial>
    <collision name="shape"><geometry>{shape}</geometry></collision>
    <visual name="shape"><geometry>{shape}</geometry></visual></link></model>"""


def generate(w, seed):
    s = """<sdf version="1.6"><world name="ia"><gravity>0 0 0</gravity>
    <physics type="ode"><max_step_size>0.005</max_step_size>
    <real_time_update_rate>200</real_time_update_rate><real_time_factor>1</real_time_factor></physics>"""
    for k, row in enumerate((w / f"{seed}.txt").read_text().splitlines()):
        x, y, X, Y = map(float, row.split())
        s += model(
            "wall" + str(k),
            f"<box><size>{X-x} {Y-y} 1</size></box>",
            f"{(x+X)/2} {(y+Y)/2} .3",
            "static",
        )
    s += model("tracker", "<box><size>1 .8 .4</size></box>", "0 0 .3", "dynamic")
    s += model(
        "target",
        "<cylinder><radius>.25</radius><length>.76</length></cylinder>",
        "2.5 0 .3",
        "kinematic",
    )
    s += f'<plugin name="replay" filename="{escape(str(w/"libreplay.so"))}"/></world></sdf>'
    (w / f"{seed}.world").write_text(s)


if __name__ == "__main__":
    for seed in (2027, 2664):
        generate(Path(sys.argv[1]), seed)
