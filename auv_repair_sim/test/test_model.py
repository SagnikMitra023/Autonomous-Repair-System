"""The generated model must keep the mass and volume given in vehicle.yaml."""
import math
import pathlib
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml

PKG = pathlib.Path(__file__).resolve().parent.parent


def volume(g):
    f = lambda t: float(g.find(t).text)
    if g.tag == 'sphere':
        return 4 / 3 * math.pi * f('radius')**3
    if g.tag == 'cylinder':
        return math.pi * f('radius')**2 * f('length')
    return math.prod(float(a) for a in g.find('size').text.split())


def test_mass_and_volume():
    v = yaml.safe_load((PKG / 'config/vehicle.yaml').read_text())
    sdf = ET.fromstring(xacro.process_file(str(PKG / 'worlds/pool.sdf.xacro'), mappings={'pkg': str(PKG)}).toxml())
    links = sdf.find(".//model[@name='auv']").findall('link')
    assert sum(float(l.find('inertial/mass').text) for l in links) == pytest.approx(v['mass'])
    assert sum(volume(c.find('geometry')[0]) for l in links for c in l.findall('collision')) == pytest.approx(v['hull_volume'])
