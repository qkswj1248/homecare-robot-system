import math
from pathlib import Path
import xml.etree.ElementTree as ET

from tb3_home.tray import blocked_indices, mount


def test_shadow():
    for start, step in [(0, 6.28/359), (-math.pi, math.pi/180), (math.pi, -math.pi/180)]:
        idx = blocked_indices(360, start, step)
        assert 16 <= len(idx) <= 20
        angles = [math.degrees(math.remainder(start+i*step, 2*math.pi)) for i in idx]
        for center in [-131.24, -48.76, 48.76, 131.24]:
            assert 4 <= sum(abs(a-center) < 2.37 for a in angles) <= 5
        assert min(map(abs, angles)) > 40


def test_mount():
    xml = """<sdf><model><link name="base_link">
      <visual><geometry><mesh><uri>base</uri></mesh></geometry></visual>
      <inertial><mass>1.373</mass><pose/><inertia><ixx>.04</ixx><iyy>.04</iyy><izz>.07</izz></inertia></inertial>
      </link><link><sensor type="ray"><ray><range><min/><max/></range></ray>
      <plugin><ros><remapping/></ros></plugin></sensor></link></model></sdf>"""
    root = ET.fromstring(mount(xml, Path(__file__).resolve().parents[1]/'models/tray'))
    assert len(root.findall('.//collision')) == 5
    assert len(root.findall('.//visual')) == 3
    assert root.findtext('.//remapping') == '~/out:=scan_raw'
    assert float(root.findtext('.//range/min')) == .16
    assert float(root.findtext('.//range/max')) == 8
    assert math.isclose(float(root.findtext('.//mass')), 1.553)

