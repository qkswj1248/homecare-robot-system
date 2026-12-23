"""Bake the four print-layout posts and inverted hopper into sensor-centered meshes (mm)."""
from pathlib import Path
import numpy as np

root = Path(__file__).resolve().parents[2]
src = root / '3d-modeling/tray/lds02/print'
out = root / 'ros2_ws/src/tb3_home/models/tray'
out.mkdir(exist_ok=True)
dtype = np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])


def read(name):
    return np.fromfile(src / name, dtype=dtype, offset=84)


def save(name, parts, z):
    data = np.concatenate(parts)
    assert np.allclose([data['v'][:, :, 2].min(), data['v'][:, :, 2].max()], z)
    (out / name).write_bytes(b'Waffle Pi tray mm'.ljust(80, b' ') +
                             len(data).to_bytes(4, 'little') + data.tobytes())


posts = read('01_posts_65mm_x4.stl')
for axis, offset in enumerate((64, 73)):
    p = posts['v'][:, :, axis]
    p += np.sign(p) * (offset - 12)
plate = read('02_plate_M3.stl')
plate['v'][:, :, 2] += 65
save('support.stl', [posts, plate], [0, 69])
hopper = read('03_funnel_rim_down.stl')
hopper['v'] *= [1, -1, -1]
hopper['normal'] *= [1, -1, -1]
hopper['v'][:, :, 2] += 150.8
save('funnel.stl', [hopper], [67.8, 150.8])

