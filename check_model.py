"""Check the robot description and every playback sample with Python 3."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET
import zipfile

root = Path(__file__).resolve().parent
robot = ET.parse(root / "arm.urdf")
joints = [j for j in robot.findall("joint") if j.get("type") != "fixed"]
names = [j.get("name") for j in joints]
assert names == [f"joint{i}" for i in range(1,7)] + ["left_slide","right_slide"]
assert [j.get("type") for j in joints] == ["revolute"] * 6 + ["prismatic"] * 2
assert ", ".join(names) in (root / "controllers.yaml").read_text()
meshes = {Path(m.get("filename")).name for m in robot.iter("mesh")}
with zipfile.ZipFile(root / "meshes.zip") as z:
    assert meshes == set(z.namelist()) and z.testzip() is None
    for mesh in meshes:
        data = z.read(mesh)
        triangles = int.from_bytes(data[80:84], "little")
        assert triangles > 0 and len(data) == 84 + triangles * 50, mesh

rows = json.loads((root / "arc-track.json").read_text())
assert len(rows) == 1781
for i, row in enumerate(rows):
    assert len(row) == 9 and math.isclose(row[0], i / 50)
    for joint, value in zip(joints, row[1:]):
        limit = joint.find("limit")
        assert float(limit.get("lower")) <= value <= float(limit.get("upper")), (i, joint.get("name"))
assert all(abs(a-b) < 1e-8 for a,b in zip(rows[0][1:], rows[-1][1:]))
print(f"{len(joints)} moving joints, {len(meshes)} meshes, {len(rows)} samples within position limits")
