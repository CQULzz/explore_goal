"""Synthetic Gazebo assets. Only standard-library geometry, no ROS or Gazebo."""
from math import radians, tan
from pathlib import Path
from xml.sax.saxutils import escape

BENDS = {
    "open": "缓坡连通，揭露后检查能否继续到 Q",
    "drop": "1.4 m 断坎，检查揭露后是否拒绝进入",
    "screen": "二次土脊持续遮挡，检查无新证据时是否抑制重复补扫",
}
SLOPES = (15, 20, 25, 30)
# 32 m square, ENU, 0.2 m sampling. Origin (0,0), heading east.
SIDE = 161


def height(scene, x, y):
    """Only the region behind the inside bank (y > 7) changes."""
    if scene not in BENDS:
        raise ValueError(scene)
    if not ((-5 <= x <= 11 and -3 <= y <= 3) or (6 <= x <= 11 and 3 < y <= 14)):
        return 3.0
    if y <= 7:
        return 0.0
    if scene == "drop":
        return -1.4
    if scene == "screen" and y < 9:
        return 1.8
    return 0.12 * (y - 7)


def mesh(scene):
    # Counter-clockwise winding seen from above. Use one indexed surface for
    # both visual and collision, without a second plane spanning the drop.
    vertices = []
    faces = []
    for j in range(SIDE):
        y = (j - SIDE // 2) / 5
        for i in range(SIDE):
            x = (i - SIDE // 2) / 5
            vertices.append(f"{x} {y} {height(scene, x, y):.4f}")
            if i + 1 < SIDE and j + 1 < SIDE:
                a = j * SIDE + i
                b = a + SIDE
                faces.append(f"{a} {a+1} {b+1} {a} {b+1} {b}")
    return f"""<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><created>2026-12-13T00:00:00Z</created><modified>2026-12-13T00:00:00Z</modified>
<unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_geometries><geometry id="ground"><mesh>
<source id="pos"><float_array id="coords" count="{3*len(vertices)}">{' '.join(vertices)}</float_array>
<technique_common><accessor source="#coords" count="{len(vertices)}" stride="3">
<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
</accessor></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#pos"/></vertices>
<triangles count="{2*len(faces)}"><input semantic="VERTEX" source="#v" offset="0"/>
<p>{' '.join(faces)}</p></triangles></mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="scene"><node id="surface"><instance_geometry url="#ground"/>
</node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""


def world(geometry, pose="0 0 0 0 0 0"):
    return f"""<?xml version="1.0"?>
<sdf version="1.8"><world name="default">
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <light name="sun" type="directional"><direction>0.4 0.2 -1</direction></light>
  <model name="terrain"><static>true</static><pose>{pose}</pose><link name="surface">
    <collision name="ground"><geometry>{geometry}</geometry></collision>
    <visual name="ground"><geometry>{geometry}</geometry></visual>
  </link></model>
</world></sdf>
"""


def write_terrains(folder: Path):
    folder.mkdir(parents=True, exist_ok=False)
    for scene in BENDS:
        dae = folder / f"{scene}.dae"
        dae.write_text(mesh(scene), encoding="utf-8")
        uri = escape(dae.resolve().as_uri())
        (folder / f"{scene}.world").write_text(
            world(f"<mesh><uri>{uri}</uri></mesh>"), encoding="utf-8")
    for angle in SLOPES:
        # Across 12 horizontal metres, z = x tan(angle), centred at z=0.
        # The pitch rotates +X upward. The slab centre is below its top.
        scale = (1 + tan(radians(angle))**2)**0.5
        pose = f"0 0 {-0.1 * scale} 0 {-radians(angle)} 0"
        (folder / f"slope_{angle}.world").write_text(
            world(f"<box><size>{12 * scale} 8 0.2</size></box>", pose), encoding="utf-8")
