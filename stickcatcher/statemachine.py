'''
states:
WAIT: wait at the home pose
STEP_REACH: reach toward the selected interception point
GRAB: temporarily hold the caught stick
RESET: return home unless another stick can be caught

The simulator determines whether the stick was caught or missed.
'''

import numpy as np


WAIT = 'WAIT'
STEP_REACH = 'STEP_REACH'
GRAB = 'GRAB'
RESET = 'RESET'


class StateMachine:

    def __init__(self, tol=0.03, tlate=0.2,
                 tgrab=1.0, treset=1.5):

        self.tol = tol
        self.tlate = tlate
        self.tgrab = tgrab
        self.treset = treset

        self.state = WAIT
        self.tenter = 0.0

        self.thit = None
        self.phit = None

        self.caught = False
        self.newstick = False
        self.result = None

    # Time since entering the current state
    def elapsed(self, t):
        return t - self.tenter

    # Fraction of reaching trajectory completed
    def reachFrac(self, t):
        T = max(self.thit - self.tenter, 1e-6)
        return np.clip(self.elapsed(t) / T, 0.0, 1.0)

    def checknewstick(self):
        new = self.newstick
        self.newstick = False
        return new

    def goto(self, t, state):
        self.state = state
        self.tenter = t

    # Receive the actual result from the simulator
    def setresult(self, result):
        self.result = result

    # Begin reaching toward a new stick
    def startreach(self, t, pc, tau):
        self.phit = np.asarray(pc).copy()
        self.thit = t + tau

        self.caught = False
        self.newstick = False
        self.result = None

        self.goto(t, STEP_REACH)

    # Update the controller state
    def update(self, t, tip_p, stick_p, pc, tau):

        # Process the simulator's actual catch result
        if self.result is not None:

            result = self.result
            self.result = None

            if self.state == STEP_REACH:

                if result == 'CAUGHT':
                    self.caught = True
                    self.goto(t, GRAB)

                elif result == 'MISSED':
                    self.caught = False
                    self.goto(t, RESET)

                return self.state

        # Check whether a feasible interception exists
        feasible = (
            stick_p is not None
            and pc is not None
            and tau is not None
            and tau > 0.0
        )

        # Allow catching from WAIT or RESET
        if self.state in [WAIT, RESET]:

            if feasible:
                self.startreach(t, pc, tau)

            elif self.state == RESET:
                if self.elapsed(t) >= self.treset:
                    self.newstick = True
                    self.goto(t, WAIT)

        elif self.state == STEP_REACH:

            # Wait for the simulator's catch/miss result
            if stick_p is None:
                self.caught = False
                self.goto(t, RESET)

        elif self.state == GRAB:

            if self.elapsed(t) >= self.tgrab:
                self.goto(t, RESET)

        return self.state