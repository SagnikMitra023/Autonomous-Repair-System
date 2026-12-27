"""submarine_full.ino as a class: same nine options, but without blocking delays."""

NEUTRAL = 90.0
FRONT, REAR, LEFT, RIGHT, ALL = (0, 1), (2, 3), (0, 2), (1, 3), (0, 1, 2, 3)


def option_plan(option, angle=NEUTRAL):
    """Returns (seconds, pump tanks, valve tanks, propeller, (servo1, servo2, servo3))."""
    d = abs(angle - NEUTRAL)
    n = NEUTRAL
    plans = {
        1: (5.0, (), ALL, False, (n, n, n)),                          # down
        2: (50.0, ALL, (), False, (n, n, n)),                         # up
        3: (5.0, FRONT, REAR, False, (n + d, n + d, n)),              # pitch up
        4: (5.0, REAR, FRONT, False, (n - d, n - d, n)),              # pitch down
        5: (5.0, (), (), True, (n, n, n + d)),                        # yaw left
        6: (5.0, (), (), True, (n, n, n - d)),                        # yaw right
        7: (5.0, RIGHT, (), False, (n, n, n)),                        # roll anticlockwise, seen from behind
        8: (5.0, LEFT, (), False, (n, n, n)),                         # roll clockwise
        9: (5.0, (), (), True, (n, n, n)),                            # forward
    }
    return plans.get(option)


class Firmware:
    def __init__(self, tank_max, valve_rate, pump_rate):
        self.tank_max, self.valve_rate, self.pump_rate = tank_max, valve_rate, pump_rate
        self.air = [tank_max] * 4
        self.stop()

    def stop(self):
        self.valves, self.pumps = [False] * 4, [False] * 4
        self.propeller = False
        self.servos = [NEUTRAL] * 3
        self.remaining = None

    def command(self, option, angle=NEUTRAL):
        self.stop()
        plan = option_plan(option, angle)
        if plan is None:
            return False
        self.remaining, pumps, valves, self.propeller, servos = plan
        self.pumps = [i in pumps for i in range(4)]
        self.valves = [i in valves for i in range(4)]
        self.servos = list(servos)
        return True

    def step(self, dt):
        """Advances the tanks. Returns True when an option has just finished."""
        for i in range(4):
            flow = self.pumps[i] * self.pump_rate - self.valves[i] * self.valve_rate
            self.air[i] = min(self.tank_max, max(0.0, self.air[i] + flow * dt))
        if self.remaining is not None:
            self.remaining -= dt
            if self.remaining <= 0:
                self.stop()
                return True
        return False
