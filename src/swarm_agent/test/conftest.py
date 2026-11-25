import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), os.path.join(HERE, '..', '..', 'swarm_safety'), os.path.join(HERE, '..', '..', 'swarm_bringup')]
