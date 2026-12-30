"""Robot-free assembly tests."""
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from cooking.sim2real.workcell_rig import assemble


class RegistrationTest(unittest.TestCase):
    def setUp(self):
        self.root = ET.fromstring("""
        <mujoco><worldbody>
          <body name="Base_R" pos=".2 0 0" quat=".7071067812 0 0 .7071067812"/>
          <body name="Base_L" pos="0 0 0" quat="1 0 0 0"><body name="TCP_Link_L">
            <body name="left_palm_link" pos="0 0 .026" quat="1 0 0 0">
              <body name="tool_visual" pos=".01 .02 .03"/>
            </body>
          </body></body>
        </worldbody></mujoco>""")
        tcp=self.root.find(".//body[@name='TCP_Link_L']")
        for i in range(5):
            ET.SubElement(tcp, "geom", name=f"adapter_visual_{i}", contype="0", conaffinity="0")
        self.cal={"T_Base_R_Base_L_mm":np.eye(4),"T_TCP_Link_L_left_palm_link_mm":np.eye(4)}
        self.cal["T_Base_R_Base_L_mm"][:3,3]=[30,0,-50]
        self.cal["T_TCP_Link_L_left_palm_link_mm"][:3,3]=[-5,0,54]

    def test_frame_order_and_copy(self):
        before=ET.tostring(self.root)
        result=assemble(self.root,self.cal)
        self.assertEqual(before,ET.tostring(self.root))
        def xyz(n):
            return np.fromstring(result.find(f".//body[@name='{n}']").get("pos"),sep=" ")
        np.testing.assert_allclose(xyz("Base_L"),[.2,.03,-.05])
        np.testing.assert_allclose(xyz("left_palm_link"),[-.005,0,.054])
        np.testing.assert_allclose(xyz("tool_visual"),[.01,.02,.03])
        for g in result.iter("geom"):
            self.assertEqual((g.get("contype"),g.get("conaffinity"),g.get("density")),("0","0","0"))

    def test_reflection_rejected(self):
        self.cal["T_Base_R_Base_L_mm"][0,0]=-1
        with self.assertRaises(ValueError):
            assemble(self.root,self.cal)

    def test_base_only(self):
        result=assemble(self.root,self.cal,mount=False)
        path=".//body[@name='TCP_Link_L']"
        self.assertEqual(ET.tostring(self.root.find(path)), ET.tostring(result.find(path)))
