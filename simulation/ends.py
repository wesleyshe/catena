"""One plasma engine at run time: its throttle, its thrust, and its nozzle glowing while it fires. Session.engines maps
"ee1" (the bottom engine) and "ee12" (the top one) to these; Session.engine(name, throttle) sets one."""
import numpy as np

from make_ends import NOZZLE_RGBA
from sequence import actuator


class Engine:
    def __init__(self, model, data, name):
        self.m, self.d, self.name = model, data, name
        self.act = actuator(model, f"{name}_n0")
        self.site = model.site(f"{name}_nozzle").id
        self.colours = [np.array([float(x) for x in c.split()]) for c in NOZZLE_RGBA]

    def throttle(self, x):
        """0 (off) to 1 (full thrust); the nozzle glows while it's above 0."""
        x = min(1.0, max(0.0, float(x)))
        self.d.ctrl[self.act] = x
        self.m.site_rgba[self.site] = self.colours[x > 0]

    def off(self):
        self.throttle(0.0)

    def thrust(self):
        """Its push now (N)."""
        return float(abs(self.d.actuator_force[self.act]))
