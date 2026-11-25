"""Source-tree paths so the tests run under plain unittest (swarm_safety / swarm_bringup are imported from source)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
SRC = os.path.dirname(PKG)
REPO = os.path.dirname(SRC)
for p in (PKG, os.path.join(SRC, 'swarm_safety'), os.path.join(SRC, 'swarm_bringup')):
    if p not in sys.path:
        sys.path.insert(0, p)
PLAN = os.path.join(PKG, 'config', 'p0_patrol.yaml')
BOUNDARY = os.path.join(SRC, 'swarm_world', 'config', 'boundary.yaml')
MANIFEST = os.path.join(REPO, 'config', 'vehicles.yaml')
