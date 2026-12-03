'''catch.py
   Whole-body trajectory node for catching a dropped stick
    - Coupled arms on IK, torso joints, feet locked to ground, pelvis can move
    - q = [ 6 virtual base ; 29 real joints ] = 35 DOF
    - 18 task rows (6 left foot + 6 right foot + 3 right hand +  3 coupled left hand), which leaves 17 DOF of redundancy  

   Node:        /trajectory
   Publish:     /joint_states           sensor_msgs/JointState
                /hand                   geometry_msgs/PoseStamped
                /stick/grab             std_msgs/Bool
                (world -> pelvis TF)    tf2_ros broadcast
   Subscribe:   /stick/pose             geometry_msgs/PoseStamped
                /stick/twist            geometry_msgs/TwistStamped
                /stick/result           std_msgs/String
'''

import rclpy
import numpy as np
import tf2_ros
from math               import pi, sin, cos, acos, atan2, sqrt, exp, fmod
from asyncio            import Future
from rclpy.node         import Node
from geometry_msgs.msg  import PoseStamped, TwistStamped
from geometry_msgs.msg  import TransformStamped
from sensor_msgs.msg    import JointState
from std_msgs.msg       import Header, Bool, String

from utils.TransformHelpers        import *
from utils.TrajectoryUtils         import goto, goto5, spline
from stickcatcher.KinematicChain     import KinematicChain
from stickcatcher.statemachine       import StateMachine, WAIT, STEP_REACH, GRAB, RESET
from stickcatcher.stickpredict       import feasible_intercepts, predict_rotation


ZCATCH = 1.05   # catch height
TREACH = 0.45   # time to reach catch point (s)
SPAWNZ = 2.20   # spawn z (matches sticksim.py)

# sole offset below foot frame from atlas urdf contact spheres
FOOTSOLE = 0.07645

# right hand home near midline; 0.25 m gap holds stick between both hands
HOMERH  = np.array([0.30, -0.06, 1.20])
HANDGAP = 0.25

# ~0.75 m arm + ~0.30 m torso/leg squat & lean
ARMREACH  = 0.75
BODYREACH = 0.30
REACH     = ARMREACH + BODYREACH

# atlas urdf joint limits
LIMITS = {
    'back_bkz':   ( -0.663,   0.663),
    'back_bky':   ( -0.219,   0.539),
    'back_bkx':   ( -0.524,   0.524),
    'r_arm_shz':  ( -0.785,   1.571),
    'r_arm_shx':  ( -1.571,   1.571),
    'r_arm_ely':  (  0.000,   3.142),
    'r_arm_elx':  ( -2.356,   0.000),
    'r_arm_wry':  ( -3.011,   3.011),
    'r_arm_wrx':  ( -1.763,   1.763),
    'r_arm_wry2': ( -2.967,   2.967),
    'l_arm_shz':  ( -1.571,   0.785),
    'l_arm_shx':  ( -1.571,   1.571),
    'l_arm_ely':  (  0.000,   3.142),
    'l_arm_elx':  (  0.000,   2.356),
    'l_arm_wry':  ( -3.011,   3.011),
    'l_arm_wrx':  ( -1.763,   1.763),
    'l_arm_wry2': ( -2.967,   2.967),
    'l_leg_hpz':  ( -0.174,   0.787),
    'l_leg_hpx':  ( -0.524,   0.524),
    'l_leg_hpy':  ( -1.612,   0.658),
    'l_leg_kny':  (  0.000,   2.356),
    'l_leg_aky':  ( -1.000,   0.700),
    'l_leg_akx':  ( -0.800,   0.800),
    'r_leg_hpz':  ( -0.787,   0.174),
    'r_leg_hpx':  ( -0.524,   0.524),
    'r_leg_hpy':  ( -1.612,   0.658),
    'r_leg_kny':  (  0.000,   2.356),
    'r_leg_aky':  ( -1.000,   0.700),
    'r_leg_akx':  ( -0.800,   0.800),
}
MARGIN = 0.10   # stop buffer (rad)
WLIM   = 500.0  # limit weight inside margin

# Trajectory Generator Node  +   update()
class TrajectoryNode(Node):
    def __init__(self, name, future):
        super().__init__(name)
        self.future = future

        # torso: twist first (bkz), then the two bends (bky, bkx).  
        self.torsojoints = ['back_bkz', 'back_bky', 'back_bkx']

        self.rarmjoints = ['r_arm_shz', 'r_arm_shx', 'r_arm_ely',
                           'r_arm_elx', 'r_arm_wry', 'r_arm_wrx',
                           'r_arm_wry2']
        self.larmjoints = ['l_arm_shz', 'l_arm_shx', 'l_arm_ely',
                           'l_arm_elx', 'l_arm_wry', 'l_arm_wrx',
                           'l_arm_wry2']

        # legs bend only  
        self.llegjoints = ['l_leg_hpz', 'l_leg_hpx', 'l_leg_hpy',
                           'l_leg_kny', 'l_leg_aky', 'l_leg_akx']
        self.rlegjoints = ['r_leg_hpz', 'r_leg_hpx', 'r_leg_hpy',
                           'r_leg_kny', 'r_leg_aky', 'r_leg_akx']

        # one global joint vector (published order)
        self.jointnames = (self.torsojoints +
                           self.rarmjoints + self.larmjoints +
                           self.llegjoints + self.rlegjoints)
        self.jointindex = {n: i for (i, n) in enumerate(self.jointnames)}

        self.NB = 6                             # virtual base DOFs
        self.NJ = len(self.jointnames)          # 29 real joints
        self.N  = self.NB + self.NJ             # 35 total

        # neck frozen
        self.fixedjoints = {'neck_ry': 0.0}
 
        self.qlo  = np.array([LIMITS[n][0] for n in self.jointnames])
        self.qhi  = np.array([LIMITS[n][1] for n in self.jointnames])
        self.qmrg = np.minimum(MARGIN, 0.10 * (self.qhi - self.qlo))

        # 4 kin chains
        # pelvis is the urdf root link
        self.rhand = KinematicChain(self, 'pelvis', 'r_hand', self.torsojoints + self.rarmjoints)
        self.lhand = KinematicChain(self, 'pelvis', 'l_hand', self.torsojoints + self.larmjoints)
        self.lfoot = KinematicChain(self, 'pelvis', 'l_foot', self.llegjoints)
        self.rfoot = KinematicChain(self, 'pelvis', 'r_foot', self.rlegjoints)
        self.crhand = self.columns(self.torsojoints + self.rarmjoints)
        self.clhand = self.columns(self.torsojoints + self.larmjoints)
        self.clfoot = self.columns(self.llegjoints)
        self.crfoot = self.columns(self.rlegjoints)

        # Gains
        self.lamfeet = 50.0
        self.lam     = 20.0
        self.lams    =  5.0
        self.lamb    = 30.0
        self.lamlim  = 10.0
        self.gamma   =  0.05
        self.lamcouple = 50.0
        self.lamrot = 20.0
        self.lamtask = np.concatenate((self.lamfeet * np.ones(12), self.lam * np.ones(3), self.lamcouple * np.ones(3), self.lamrot * np.ones(3)))
        self.rowweight = np.concatenate((10.0 * np.ones(12), np.ones(3), 10.0 * np.ones(3), np.ones(3)))
        
        # Starting
        qj = np.zeros(self.NJ)
        self.setjoints(qj, self.torsojoints, [0.0, 0.0, 0.0])
        self.setjoints(qj, self.rarmjoints,
                       np.radians([ 40.0,  20.0, 100.0, -90.0, 0.0, 0.0, 0.0]))
        self.setjoints(qj, self.larmjoints,
                       np.radians([-40.0, -20.0, 100.0,  90.0, 0.0, 0.0, 0.0]))
        self.setjoints(qj, self.llegjoints, [0.0, 0.0, -0.2, 0.4, -0.2, 0.0])
        self.setjoints(qj, self.rlegjoints, [0.0, 0.0, -0.2, 0.4, -0.2, 0.0])
        
        (pf, _, _, _) = self.lfoot.fkin(qj[self.clfoot])
        qb = np.array([0.0, 0.0, FOOTSOLE - pf[2], 0.0, 0.0, 0.0])

        self.q   = np.concatenate((qb, qj))
        self.qb0 = qb.copy()
        self.qj0 = qj.copy()

        # Constraints
        (self.plf0, self.Rlf0, _, _) = self.worldfkin(self.lfoot, self.clfoot, self.q)
        (self.prf0, self.Rrf0, _, _) = self.worldfkin(self.rfoot, self.crfoot, self.q)
        self.get_logger().info(
            "Feet are locked at at z = %.4f m (pelvis starts at %.4f m)"
            % (self.plf0[2], qb[2]))
        self.dLR = np.array([0.0, HANDGAP, 0.0])
        self.catchhand = 'right'

        # ---------------- settle into the home stance -------------------
        # Rather than guessing arm angles, run the same IK we use in the
        # loop until the coupled pair sits at HOMERH / HOMERH + dLR.
        self.homepose()

        # nominal
        self.q0  = self.q.copy()
        self.qb0 = self.q[0:self.NB].copy()
        self.qj0 = self.q[self.NB:].copy()

        (self.prh0, self.Rrh0, _, _) = self.handfkin('right')
        (self.plh0, self.Rlh0, _, _) = self.handfkin('left')
        self.phome = self.prh0.copy()
        self.Rd = self.Rrh0.copy()
        self.RA = self.Rrh0.copy()
        self.rvec = np.zeros(3)

        # Move the (right) hand from pA to pB, world frame now
        self.pA     = self.phome.copy()
        self.pB     = self.phome.copy()
        self.tstart = 0.0

        # Latest stick position & orientation (world frame), and the previous height
        self.pstick = None
        self.zlast  = 0.0
        self.vstick = np.zeros(3)
        self.Rstick = np.eye(3)
        self.wstick = None

        # State machine 
        self.sm   = StateMachine()
        self.Tseg = TREACH

        # Node logistics
        self.pubjoint = self.create_publisher(JointState, '/joint_states', 10)
        self.pubhand  = self.create_publisher(PoseStamped, '/hand', 10)
        self.pubgrab  = self.create_publisher(Bool, '/stick/grab', 10)

        # Broadcast the world -> pelvis transform.
        self.broadcaster = tf2_ros.TransformBroadcaster(self)

        self.create_subscription(PoseStamped, '/stick/pose', self.recvstick, 10)
        self.create_subscription(TwistStamped, '/stick/twist', self.recvtwist, 10)
        self.create_subscription(String, '/stick/result', self.recvresult, 10)
        self.get_logger().info("Waiting for a /joint_states subscriber...")
        while(not self.count_subscribers('/joint_states')):
            pass

        # 100 hz
        self.dt    = 0.01                       # 100Hz.
        self.t     = -self.dt                   # Seconds since start
        self.now   = self.get_clock().now()
        self.timer = self.create_timer(self.dt, self.update)
        self.get_logger().info("Running with dt of %f seconds (%fHz)" %
                               (self.dt, 1/self.dt))

    # Shutdown
    def shutdown(self):
        self.timer.destroy()
        self.destroy_node()


    # helper
    # global column numbers for a list of joint names
    def columns(self, names):
        return np.array([self.jointindex[n] for n in names], dtype=int)

    # drop values into the global joint vector by name
    def setjoints(self, qj, names, values):
        for (n, v) in zip(names, values):
            qj[self.jointindex[n]] = v

    # pelvis pose from the 6 virtual base DOFs.   slide x/y/z, then yaw, pitch, roll.
    def baseRp(self, qb):
        Rwp = (Rotn(np.array([0.0, 0.0, 1.0]), qb[3]) @
               Rotn(np.array([0.0, 1.0, 0.0]), qb[4]) @
               Rotn(np.array([1.0, 0.0, 0.0]), qb[5]))
        return (Rwp, np.array([qb[0], qb[1], qb[2]]))

    
    def baseaxes(self, qb):
        ez = np.array([0.0, 0.0, 1.0])
        ey = np.array([0.0, 1.0, 0.0])
        ex = np.array([1.0, 0.0, 0.0])
        Rz = Rotn(ez, qb[3])
        Ry = Rotn(ey, qb[4])

        A = np.zeros((3, 3))
        A[:, 0] = ez
        A[:, 1] = Rz @ ey
        A[:, 2] = Rz @ Ry @ ex
        return A

    # Forward kinematics through the virtual base: take a chain that is
    # rooted at the pelvis, push the tip out to the world frame, and build
    # the full 3xN Jacobians including the 6 base columns.
    #
    #   p_wt    = p_wp + R_wp p_pt
    #   v_wt    = pdot_wp + w_wp x (R_wp p_pt) + R_wp Jv qdot
    #   w_wt    =           w_wp               + R_wp Jw qdot
    def worldfkin(self, chain, cols, q):
        (Rwp, pwp) = self.baseRp(q[0:self.NB])

        (p, R, Jv, Jw) = chain.fkin(q[self.NB:][cols])

        r  = Rwp @ p                # pelvis -> tip, rotated into the world
        pw = pwp + r
        Rw = Rwp @ R

        Jvw = np.zeros((3, self.N))
        Jww = np.zeros((3, self.N))
        Jvw[:, 0:3] = np.eye(3) 
        A = self.baseaxes(q[0:self.NB])
        for k in range(3):
            Jvw[:, 3+k] = np.cross(A[:, k], r)
            Jww[:, 3+k] = A[:, k]

        Jvw[:, self.NB + cols] = Rwp @ Jv
        Jww[:, self.NB + cols] = Rwp @ Jw

        return (pw, Rw, Jvw, Jww)

    # Joint weights for the inverse
    def weights(self):
        w = np.ones(self.N)
        slack = np.minimum(self.q[self.NB:] - self.qlo,
                           self.qhi - self.q[self.NB:])
        tight = np.clip(1.0 - np.maximum(slack, 0.0) / self.qmrg, 0.0, 1.0)
        w[self.NB:] = 1.0 + WLIM * tight**2
        return w

    def limitpush(self):
        q    = self.q[self.NB:]
        push = np.zeros(self.NJ)
        push = np.where(q < self.qlo + self.qmrg,
                        self.lamlim * (self.qlo + self.qmrg - q), push)
        push = np.where(q > self.qhi - self.qmrg,
                        self.lamlim * (self.qhi - self.qmrg - q), push)
        return push

    # Get the selected catching hand in the world frame
    def handfkin(self, hand=None):
        if hand is None:
            hand = self.catchhand
        if hand == 'right':
            return self.worldfkin(self.rhand, self.crhand, self.q)
        else:
            return self.worldfkin(self.lhand, self.clhand, self.q)

    # Desired hand orientation perpendicular to the stick
    def catchorientation(self, Rhand, Rstick):
        # Stick long axis
        u = Rstick[:, 2]

        # Current wrist direction
        a = Rhand[:, 0]

        # Project wrist onto plane perpendicular to stick
        ad = a - np.dot(a, u) * u

        # Handle the case where wrist and stick are parallel
        if np.linalg.norm(ad) < 1e-6:
            ad = np.array([0.0, 1.0, 0.0])
        ad = ad / np.linalg.norm(ad)

        # Minimum rotation from current to desired wrist
        axis = np.cross(a, ad)
        s = np.linalg.norm(axis)
        c = np.clip(np.dot(a, ad), -1.0, 1.0)
        if s < 1e-6:
            return Rhand.copy()
        axis = axis / s
        angle = atan2(s, c)

        return Rotn(axis, angle) @ Rhand
    
    #rotation vector: axis * angle, world frame so it takes R1 to R2
    def rotvec(self, R1, R2):
        R = R2 @ R1.T
        v = 0.5 * np.array([R[2,1] - R[1,2], R[0,2] - R[2,0], R[1,0] - R[0,1]])
        s = np.linalg.norm(v)
        if s < 1e-9:
            return np.zeros(3)
        return v / s * atan2(s, 0.5 * (np.trace(R) - 1.0))

    #weighted damped inverse
    def wdls(self, J, xdot, qdots):
        Jr = self.rowweight[:, None] * J
        xr = self.rowweight * xdot
        winv = 1.0 / self.weights()
        A = (Jr * winv) @ Jr.T + self.gamma**2 * np.eye(Jr.shape[0])
        return qdots + winv * (Jr.T @ np.linalg.solve(A, xr - Jr @ qdots))
    
    # Choose the hand requiring the least joint motion
    def choosehand(self):
        if self.pstick is None or self.wstick is None:
            return None, None, None
        besthand = None
        bestpc = None
        besttau = None
        bestcost = np.inf

        #computing these things as they do not depend on the candidate
        (_, _, Jv_lf, Jw_lf) = self.worldfkin(self.lfoot, self.clfoot, self.q)
        (_, _, Jv_rf, Jw_rf) = self.worldfkin(self.rfoot, self.crfoot, self.q)
        hands = {h: self.handfkin(h) for h in ['right', 'left']}
        Jcoup = hands['left'][2] - hands['right'][2]
        zero3 = np.zeros(3)

        for hand in ['right', 'left']:
            # Current position of candidate catching hand
            (phand, Rhand, Jv, Jw) = hands[hand]
            J = np.vstack((Jv_lf, Jw_lf, Jv_rf, Jw_rf, Jv, Jcoup, Jw))
            home = self.phome if hand == 'right' else self.phome + self.dLR

            # Find a feasible interception
            for pc, tau in feasible_intercepts(self.pstick, self.vstick, phand):
                if np.linalg.norm(pc - home) > REACH:
                    continue

                # Predict stick orientation at interception
                Rc = predict_rotation(self.Rstick, self.wstick, tau)

                # Desired wrist orientation for this candidate
                Rd = self.catchorientation(Rhand, Rc)

                # peak task velocities of quintic (1.875 * distance / T)
                v = 1.875 * (pc - phand) / tau
                w = 1.875 * self.rotvec(Rhand, Rd) / tau
                xdot = np.concatenate((np.zeros(12), v, zero3, w))

                # Compare required joint velocity magnitudes
                cost = np.linalg.norm(self.wdls(J, xdot, np.zeros(self.N)))
                if cost < bestcost:
                    bestcost = cost
                    besthand = hand
                    bestpc = pc
                    besttau = tau

        return besthand, bestpc, besttau

    # IKin
    # qdot = qdots + Winv J' (J Winv J' + gamma^2 I)^-1 (xdot - J qdots)
    # Whole-body weighted damped inverse kinematics
    def ikstep(self, pdr, vdr, pdl, vdl, hand=None, Rd=None, wd=np.zeros(3)):
        if hand is None:
            hand = self.catchhand

        # Forward kinematics for both hands and feet
        (prh, Rrh, Jv_rh, Jw_rh) = self.worldfkin(self.rhand, self.crhand, self.q)
        (plh, Rlh, Jv_lh, Jw_lh) = self.worldfkin(self.lhand, self.clhand, self.q)
        (plf, Rlf, Jv_lf, Jw_lf) = self.worldfkin(self.lfoot, self.clfoot, self.q)
        (prf, Rrf, Jv_rf, Jw_rf) = self.worldfkin(self.rfoot, self.crfoot, self.q)

        # Select the primary catching hand
        if hand == 'right':
            ehand = ep(pdr, prh)
            Jhand = Jv_rh
            vhand = vdr
            phand = prh
            Rhand = Rrh
            Jrot = Jw_rh
        else:
            ehand = ep(pdl, plh)
            Jhand = Jv_lh
            vhand = vdl
            phand = plh
            Rhand = Rlh
            Jrot = Jw_lh

        # Orientation task
        if Rd is None:
            erot = np.zeros(3)
            Jrot = np.zeros((3, self.N))
        else:
            erot = eR(Rd, Rhand)

        # Direct relative-position constraint between the hands
        ecoup = (pdl - pdr) - (plh - prh)
        Jcoup = Jv_lh - Jv_rh
        vcoup = vdl - vdr

        # Task errors
        e = np.concatenate((ep(self.plf0, plf), eR(self.Rlf0, Rlf),
                            ep(self.prf0, prf), eR(self.Rrf0, Rrf),
                            ehand, ecoup, erot))

        # Combined Jacobian
        J = np.vstack((Jv_lf, Jw_lf,
                       Jv_rf, Jw_rf,
                       Jhand, Jcoup, Jrot))

        # Desired task velocity
        xdot = np.concatenate((np.zeros(12), vhand, vcoup, wd)) + self.lamtask * e

        # Secondary task: prefer nominal body posture
        qdots = np.zeros(self.N)
        qdots[0:self.NB] = (self.lamb * (self.qb0 - self.q[0:self.NB]))
        qdots[self.NB:] = (self.lams * (self.qj0 - self.q[self.NB:]) + self.limitpush())

        # Weighted damped inverse kinematics
        qdot = self.wdls(J, xdot, qdots)

        return qdot, e, phand

    # Settle the body into the home stance before we start publishing
    def homepose(self, dt=0.01, iters=2000, tol=1e-4):
        pdr = HOMERH
        pdl = HOMERH + self.dLR
        for i in range(iters):
            (qdot, e, _) = self.ikstep(pdr, np.zeros(3), pdl, np.zeros(3))
            self.q = self.q + dt * qdot
            if np.linalg.norm(qdot) < tol:
                break

        self.q = np.clip(self.q,
                         np.concatenate((-np.inf*np.ones(self.NB), self.qlo)),
                         np.concatenate(( np.inf*np.ones(self.NB), self.qhi)))

        ehand = np.linalg.norm(e[12:18])
        self.get_logger().info(
            "Home stance settled in %d steps, hand error %.4f m" % (i+1, ehand))
        if ehand > 0.01:
            self.get_logger().warn(
                "Home stance is %.3f m off - check HOMERH / HANDGAP" % ehand)


    #----------------------------subscriber------------------------------

    # Receive stick position and orientation
    def recvstick(self, msg):
        T = T_from_Pose(msg.pose)
        self.pstick = p_from_T(T)
        self.Rstick = R_from_T(T)
        self.zlast = self.pstick[2]

    # Receive linear and angular velocity
    def recvtwist(self, msg):
        v = msg.twist.linear
        self.vstick = np.array([v.x, v.y, v.z])
        self.wstick = msg.twist.angular.y

    # Receive the actual catch result from the simulator
    def recvresult(self, msg):
        if msg.data in ['CAUGHT', 'MISSED']:
            self.sm.setresult(msg.data)
            self.pstick = None
            self.zlast = 0.0
            self.vstick = np.zeros(3)
            self.wstick = None
            self.get_logger().info(msg.data)

    # clip the catch point back to something the body can actually get to
    def catchpoint(self, pstick):
        pd = np.asarray(pstick).reshape(3).copy()

        d = pd - self.phome
        if np.linalg.norm(d) > REACH:
            pd = self.phome + d * REACH / np.linalg.norm(d)
        return pd

    # Start a new trajectory from the current catching hand
    def newsegment(self, pB, T, RB):
        (p, R, _, _) = self.handfkin()
        self.RA = R.copy()
        self.rvec = self.rotvec(R, RB)
        self.pA = p.copy()
        self.pB = np.asarray(pB).copy()
        self.Tseg = max(T, 0.05)
        self.tstart = self.t

    #-------------------------------Update-------------------------------

    def update(self):
        # increment time and get the current time
        self.t = self.t + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        # Current position of the selected catching hand
        (phand, _, _, _) = self.handfkin()

        # Look for a new interception while waiting or resetting
        if self.sm.state in [WAIT, RESET]:
            hand, pc, tau = self.choosehand()
        else:
            hand, pc, tau = None, None, None

        # Update the controller state machine
        prev = self.sm.state
        state = self.sm.update(self.t, phand, self.pstick, pc, tau)

        # Start a new trajectory when changing states
        if state != prev:
            if state == STEP_REACH:
                # Lock in the selected catching hand
                self.catchhand = hand
                # Predict stick orientation at interception
                tau = self.sm.thit - self.t
                Rc = predict_rotation(self.Rstick, self.wstick, tau)
                # Current orientation of selected catching hand
                (_, Rhand, _, _) = self.handfkin()
                self.newsegment(self.sm.phit, tau, self.catchorientation(Rhand, Rc))
                # Desired catching orientation
                self.get_logger().info("New drop - %s hand reaching to " "(%.2f, %.2f, %.2f)" % (self.catchhand, self.pB[0], self.pB[1], self.pB[2]))
            elif state == GRAB:
                # hold the actual current catching position & orientation
                (p, R, _, _) = self.handfkin()
                self.newsegment(p.copy(), self.sm.tgrab, R)
            elif state == RESET:
                # Return both hands to their nominal home positions
                self.catchhand = 'right'
                self.newsegment(self.phome.copy(), self.sm.treset, self.Rrh0)
            elif state == WAIT:
                # Continue holding the home position
                self.catchhand = 'right'
                self.newsegment(self.phome.copy(), 1.0, self.Rrh0)

        # Desired reaching trajectory
        tseg = self.t - self.tstart
        if tseg < self.Tseg:
            (pd, vd) = goto5(tseg, self.Tseg, self.pA, self.pB)
            (s, sdot) = goto5(tseg, self.Tseg, 0.0, 1.0)
        else:
            (pd, vd) = (self.pB, vzero())
            (s, sdot) = (1.0, 0.0)

        #desired wrist orientation and angular velocity
        angle = np.linalg.norm(self.rvec)
        if angle > 1e-9:
            axis = self.rvec / angle 
        else:
            axis = np.array([0.0, 0.0, 1.0])
        self.Rd = Rotn(axis, angle * s) @ self.RA
        wd = self.rvec * sdot

        # Desired coupled hand positions and velocities
        if self.catchhand == 'right':
            pdr = pd
            pdl = pd + self.dLR
        else:
            pdl = pd
            pdr = pd - self.dLR
        vdr = vd
        vdl = vd

        # Whole-body inverse kinematics
        (qdot, e, _) = self.ikstep(pdr, vdr, pdl, vdl, hand=self.catchhand, Rd=self.Rd, wd=wd)

        # Integrate joint velocities
        self.q = self.q + self.dt * qdot

        # Enforce joint limits
        qj = self.q[self.NB:]
        if np.any(qj < self.qlo) or np.any(qj > self.qhi):
            bad = [n for (i, n) in enumerate(self.jointnames) if qj[i] < self.qlo[i] or qj[i] > self.qhi[i]]
            self.q[self.NB:] = np.clip(qj, self.qlo, self.qhi)
            self.get_logger().warn("Clamped at a joint stop: %s" % ', '.join(bad))

        # Tracking errors
        efeet = np.linalg.norm(e[0:12])
        ehand = np.linalg.norm(e[12:15])
        ecoup = np.linalg.norm(e[15:18])
        if ehand > 0.5:
            self.get_logger().warn("Catching hand error %.3f m" % ehand)
        if ecoup > 0.03:
            self.get_logger().warn("Hand coupling error %.3f m" % ecoup)
        if efeet > 0.02:
            self.get_logger().warn("Feet slipped %.4f" % efeet)
        erot = np.linalg.norm(e[18:21])
        if erot > 0.3:
            self.get_logger().warn("Wrist orientation error %.3f" % erot)

        # Publish joint states
        header = Header(stamp=self.now.to_msg(), frame_id='world')
        names = (self.jointnames + list(self.fixedjoints.keys()))
        pos = (self.q[self.NB:].tolist() + list(self.fixedjoints.values()))
        vel = (qdot[self.NB:].tolist() + [0.0] * len(self.fixedjoints))
        self.pubjoint.publish(JointState(header=header, name=names, position=pos, velocity=vel))

        # Broadcast world -> pelvis transformation
        (Rwp, pwp) = self.baseRp(self.q[0:self.NB])
        trans = Transform_from_Rp(Rwp, pwp)
        self.broadcaster.sendTransform(TransformStamped(header=header, child_frame_id='pelvis', transform=trans))

        # Publish the SELECTED catching hand
        (pwh, Rwh, _, _) = self.handfkin()
        self.pubhand.publish(PoseStamped(header=header, pose=Pose_from_Rp(Rwh, pwh)))

        # Grab near the interception and hold after catching
        grab = ((state == STEP_REACH and tseg >= self.Tseg - 0.15) or state == GRAB)
        self.pubgrab.publish(Bool(data=bool(grab)))


#  Main Code
def main(args=None):
    rclpy.init(args=args)
    future = Future()
    trajectory = TrajectoryNode('trajectory', future)

    rclpy.spin_until_future_complete(trajectory, future)

    # error
    if future.done():
        trajectory.get_logger().info("Stopping: " + future.result())
    else:
        trajectory.get_logger().info("Stopping: Interrupted")
    trajectory.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
