from xml.dom.minidom import parseString

from sdformat_tools.sdf2urdf import sdf_to_urdf


MESH_WITHOUT_MATERIAL = """
<sdf version="1.7">
  <model name="material_probe">
    <link name="chassis">
      <visual name="chassis_visual">
        <geometry>
          <mesh>
            <uri>file:///tmp/chassis_base.dae</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
"""


def test_mesh_visual_without_sdf_material_gets_urdf_color():
    urdf = sdf_to_urdf(parseString(MESH_WITHOUT_MATERIAL))
    visual = urdf.getElementsByTagName("visual")[0]
    colors = visual.getElementsByTagName("color")

    assert len(colors) == 1
    assert len(colors[0].getAttribute("rgba").split()) == 4


def test_explicit_sdf_material_is_preserved():
    sdf = MESH_WITHOUT_MATERIAL.replace(
        "</geometry>",
        "</geometry>\n        <material><diffuse>0.1 0.2 0.3 1</diffuse></material>",
    )
    urdf = sdf_to_urdf(parseString(sdf))
    color = urdf.getElementsByTagName("color")[0]

    assert color.getAttribute("rgba") == "0.1 0.2 0.3 1"
