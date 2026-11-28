"""Checks the committed worlds and maps: person paths are walkable, maps are current."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from scipy import ndimage

PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PKG / 'scripts'))
import export_ground_truth as gt  # noqa: E402
import make_worlds  # noqa: E402

WORLDS = sorted(make_worlds.LAYOUTS)


@pytest.mark.parametrize('name', WORLDS)
def test_files_are_current(name):
    world = PKG / 'worlds' / f'{name}.world'
    assert world.read_text() == make_worlds.world(name, make_worlds.LAYOUTS[name])
    grid, _ = gt.ground_truth(world)
    pgm = (PKG / 'maps' / f'{name}.pgm').read_bytes()
    assert pgm.endswith(np.flipud(grid).tobytes())


@pytest.mark.parametrize('name', WORLDS)
def test_person_path_is_clear(name):
    world = PKG / 'worlds' / f'{name}.world'
    solid, origin = gt.rasterise(world)
    clearance = ndimage.distance_transform_edt(~solid) * gt.RES
    plugin = ET.parse(world).getroot().find('world/actor/plugin')
    goals = [tuple(map(float, w.text.split()[:2])) for w in plugin.iter('waypoint')]
    path = [make_worlds.PERSON_START] + goals
    if plugin.findtext('trajectory/cyclic') == 'true':
        path.append(goals[0])
    for a, b in zip(path, path[1:]):
        for t in np.linspace(0, 1, 200):
            x, y = np.array(a) * (1 - t) + np.array(b) * t
            assert clearance[gt.to_cell(x, y, origin)] >= 0.55, f'{a}->{b} at {x:.2f},{y:.2f}'


def test_labels():
    grid, origin = gt.ground_truth(PKG / 'worlds' / 'corridor.world')
    assert grid[gt.to_cell(0, 0, origin)] == gt.FREE
    assert grid[gt.to_cell(6, 1.22, origin)] == gt.OCCUPIED   # block surface
    assert grid[gt.to_cell(6, 4, origin)] == gt.UNKNOWN       # inside the block
    assert grid[gt.to_cell(-1.8, 0, origin)] == gt.UNKNOWN    # outside the building


@pytest.mark.parametrize('name', WORLDS)
def test_free_area_does_not_depend_on_padding(name, monkeypatch):
    world = PKG / 'worlds' / f'{name}.world'
    areas = set()
    for margin in (0.5, 0.85, 3.3):
        monkeypatch.setattr(gt, 'MARGIN', margin)
        areas.add(int((gt.ground_truth(world)[0] == gt.FREE).sum()))
    assert len(areas) == 1
