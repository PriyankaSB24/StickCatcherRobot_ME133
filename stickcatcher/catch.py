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
from std_msgs.msg       import Header, Bool, String, Float64MultiArray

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
HOMEGAP = np.array([0.0, 0.25, 0.0])

# when we catch, the hands go ON the stick, split along the stick axis
# stick is 0.25 long so +-0.07 from the middle is still on it
GRIPGAP = 0.14

# reach.  arm ~0.75 m, but we dont want to lunge, so past NOSTEP we step
ARMREACH  = 0.75
NOSTEP   = 0.40    # horizontal dist (hand home -> catch pt) we can do w/o moving feet
MAXSTEP  = 0.70    # max stance move from home (m) = step length of each foot
VFOOT    = 4.00    # max swing foot speed (peak of the quintic), m/s
STEPH    = 0.08    # foot lift height (m)
STEP     = True    # turn off to compare (stress test)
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
MARGIN = 0.25   # start pushing away from a joint stop this close (rad)
WLIM   = 50.0   # joints inside the margin get this much more "expensive" (scaled inverse)

# (was 0.10 / 500: the weight went 1 -> 0.01 inside ONE tick for a fast shoulder, the joint
#  bounced +-4 rad/s every tick = visible jitter.  wider margin + softer weight fixed it)
WBASE  = np.array([0.3, 0.3, 0.3, 0.05, 0.05, 0.05])  # W^2 for virtual base: pelvis shouldnt
# tilt to reach, let the torso/arms do it

SQUAT  = 0.6    # pelvis drops this fraction of how low the hands go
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

        # 4 kin chains, all start at the pelvis (urdf root link)

        self.rhand = KinematicChain(self, 'pelvis', 'r_hand', self.torsojoints + self.rarmjoints)
        self.lhand = KinematicChain(self, 'pelvis', 'l_hand', self.torsojoints + self.larmjoints)
        self.lfoot = KinematicChain(self, 'pelvis', 'l_foot', self.llegjoints)
        self.rfoot = KinematicChain(self, 'pelvis', 'r_foot', self.rlegjoints)
        self.crhand = self.columns(self.torsojoints + self.rarmjoints)
        self.clhand = self.columns(self.torsojoints + self.larmjoints)
        self.clfoot = self.columns(self.llegjoints)
        self.crfoot = self.columns(self.rlegjoints)

        # Gains
        self.lamfeet = 50.0     # feet error (they are the contacts, so stiff)
        self.lam     = 20.0     # hand mid + gap + wrists
        self.lams    = 5.0      # posture: joints back to nominal
        self.lamb    = 10.0     # posture: pelvis back over the feet
        self.lamlim  = 10.0     # push off joint stops
        self.gamfeet = 0.01     # damping feet inverse (knees go straight when pelvis rises)
        self.gamma   =  0.05    # damping hand inverse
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


        # foot home poses.  desired foot = home + that foot's offset oL(t) / oR(t)
        (self.plf0, self.Rlf0, _, _) = self.worldfkin(self.lfoot, self.clfoot, self.q)
        (self.prf0, self.Rrf0, _, _) = self.worldfkin(self.rfoot, self.crfoot, self.q)
        self.get_logger().info(
            "Feet are locked at at z = %.4f m (pelvis starts at %.4f m)"
            % (self.plf0[2], qb[2]))

        # foot offsets from home (x, y, lift) + velocities.  o = stance center offset
        self.oL, self.oR = np.zeros(3), np.zeros(3)
        self.vL, self.vR = np.zeros(3), np.zeros(3)
        self.o  = np.zeros(3) 

        # settle into the home stance
        # Rather than guessing arm angles, run the same IK we use in the
        # loop until the coupled pair sits at HOMERH / HOMERH + dLR.
        self.homepose()

        # nominal
        self.qb0 = self.q[0:self.NB].copy()
        self.qj0 = self.q[self.NB:].copy()

        (self.prh0, self.Rrh0, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
        (self.plh0, self.Rlh0, _, _) = self.worldfkin(self.lhand, self.clhand, self.q)
        self.pm0 = 0.5 * (self.prh0 + self.plh0)           # home hand midpoint
        self.prh, self.plh = self.prh0.copy(), self.plh0.copy()   # latest hand positions (refreshed every tick)
        self.sigs = (1.0, 1.0)              # singular values for the debug plots (refreshed 1 in 5 ticks)
        self.nticks = 0
        self.d0  = self.plh0 - self.prh0               # home hand gap

        # segment start (A) / end (B) for everything we spline
        self.oLA, self.oRA, self.oB = np.zeros(3), np.zeros(3), np.zeros(3)
        self.lead = 'left'
        self.pmA, self.pmB = self.pm0.copy(), self.pm0.copy()
        self.dA,  self.dB  = self.d0.copy(),  self.d0.copy()
        self.RrA, self.RrB = self.Rrh0.copy(), self.Rrh0.copy()
        self.RlA, self.RlB = self.Rlh0.copy(), self.Rlh0.copy()
        self.tstart = 0.0
        self.Tseg   = 1.0

        # Latest stick position & orientation (world frame), and the previous height
        self.pstick = None
        self.vstick = np.zeros(3)
        self.Rstick = np.eye(3)
        self.wstick = None

        # State machine 
        self.sm   = StateMachine()
        self.plan = None     # (pc, tau, oB, u) picked by choosecatch

        # Node logistics
        self.pubjoint = self.create_publisher(JointState, '/joint_states', 10)
        self.pubhand  = self.create_publisher(PoseStamped, '/hand', 10)
        self.pubrh    = self.create_publisher(PoseStamped, '/hand/right', 10)
        self.publh    = self.create_publisher(PoseStamped, '/hand/left', 10)
        self.pubgrab  = self.create_publisher(Bool, '/stick/grab', 10)
        self.pubdebug = self.create_publisher(Float64MultiArray, '/catch/debug', 10)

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
        self.lastclk = None
        self.dtlist = []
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
        Rwp = Rotz(qb[3]) @ Roty(qb[4]) @ Rotx(qb[5])
        return (Rwp, np.array([qb[0], qb[1], qb[2]]))

    
    def baseaxes(self, qb):
        A = np.zeros((3, 3))
        A[:, 0] = nz()
        A[:, 1] = Rotz(qb[3]) @ ny()
        A[:, 2] = Rotz(qb[3]) @ Roty(qb[4]) @ nx()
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

    # push joints back when they get within the margin of a stop (secondary task)
    def limitpush(self):
        q    = self.q[self.NB:]
        push = np.zeros(self.NJ)
        push = np.where(q < self.qlo + self.qmrg,
                        self.lamlim * (self.qlo + self.qmrg - q), push)
        push = np.where(q > self.qhi - self.qmrg,
                        self.lamlim * (self.qhi - self.qmrg - q), push)
        return push

    # damped inverse  J^T (J J^T + gamma^2 I)^-1
    def dinv(self, J, gam):
        return J.T @ np.linalg.inv(J @ J.T + gam**2 * np.eye(J.shape[0]))
    

    # joint weights W^2: 1 normally, drops toward 1/(1+WLIM) as a joint gets near its stop
    # so the inverse would rather use other joints
    def weights(self):
        w2 = np.ones(self.N)
        w2[0:self.NB] = WBASE
        slack = np.minimum(self.q[self.NB:] - self.qlo, self.qhi - self.q[self.NB:])
        tight = np.clip(1.0 - np.maximum(slack, 0.0) / self.qmrg, 0.0, 1.0)
        w2[self.NB:] = 1.0 / (1.0 + WLIM * tight**2)
        return w2

    # Desired wrist orientation perpendicular to the stick axis u
    # (min rotation that takes the wrist x axis into the plane perp to u)
    def catchorientation(self, Rhand, u):
        a = Rhand[:, 0]
        ad = a - np.dot(a, u) * u
        # wrist parallel to stick -> pick the spin axis (y), always perp to u
        if np.linalg.norm(ad) < 1e-6:
            ad = ny()
        ad = ad / np.linalg.norm(ad)

        axis = cross(a, ad)
        s = np.linalg.norm(axis)
        c = np.clip(np.dot(a, ad), -1.0, 1.0)
        if s < 1e-6:
            return Rhand.copy()
        return Rotn(axis / s, np.arctan2(s, c)) @ Rhand

    # where should the feet go so pc is within NOSTEP of the hand home
    def stanceoffset(self, pc):
        if not STEP:
            return np.zeros(3)
        d = pc - self.pm0
        d[2] = 0.0
        dist = np.linalg.norm(d)
        if dist <= NOSTEP:
            return np.zeros(3)
        o = d * (1.0 - NOSTEP / dist)         # only step the extra bit
        if np.linalg.norm(o) > MAXSTEP:
            o = o * MAXSTEP / np.linalg.norm(o)
        return o

    # one foot's step: wait until T0, swing from oA to oB during T0..T1, lift in z
    #   xy:  quintic s(t),  z: h*4s(1-s)  (0 at both ends, h in the middle)
    def footstep(self, t, T0, T1, oA, oB):
        if t <= T0 or np.linalg.norm(oB - oA) < 0.02:
            return (oA.copy() if t <= T0 else oB.copy(), vzero())
        if t >= T1:
            return (oB.copy(), vzero())
        (s, sdot) = goto5(t - T0, T1 - T0, 0.0, 1.0)
        p = pinter(oA, oB, s)
        v = vinter(oA, oB, sdot)
        p[2] = STEPH * 4.0 * s * (1.0 - s)
        v[2] = STEPH * 4.0 * (1.0 - 2.0 * s) * sdot
        return (p, v)

    # Pick the catch height (and stance) that needs the least joint velocity
    def choosecatch(self):
        if self.pstick is None or self.wstick is None:
            return None
        best = None
        bestcost = np.inf

        # stuff that doesnt depend on the candidate
        (prh, Rrh, Jv_r, Jw_r) = self.worldfkin(self.rhand, self.crhand, self.q)
        (plh, Rlh, Jv_l, Jw_l) = self.worldfkin(self.lhand, self.clhand, self.q)
        (_, _, Jv_lf, Jw_lf) = self.worldfkin(self.lfoot, self.clfoot, self.q)
        (_, _, Jv_rf, Jw_rf) = self.worldfkin(self.rfoot, self.crfoot, self.q)
        J = np.vstack((Jv_lf, Jw_lf, Jv_rf, Jw_rf,
                       0.5 * (Jv_r + Jv_l), Jv_l - Jv_r, Jw_r, Jw_l))
        Jinv = self.dinv(J, self.gamma)
        pm = 0.5 * (prh + plh)
        dnow = plh - prh

        for pc, tau in feasible_intercepts(self.pstick, self.vstick, pm, vmax=4.0):
            oB = self.stanceoffset(pc)
            # still too far from the (moved) body?
            if np.linalg.norm(pc - (self.pm0 + oB)) > ARMREACH:
                continue
            # each foot gets half the time for its step, has to get there in time
            dstep = max(np.linalg.norm(oB - self.oL), np.linalg.norm(oB - self.oR))
            vfoot = 1.875 * dstep / (tau / 2)
            if vfoot > VFOOT:
                continue

            # stick axis at the catch, flip sign so hands dont swap
            Rc = predict_rotation(self.Rstick, self.wstick, tau)
            u  = Rc[:, 2]
            if np.dot(u, dnow) < 0:
                u = -u
            RrB = self.catchorientation(Rrh, u)
            RlB = self.catchorientation(Rlh, u)

            # peak task velocities of the quintics (1.875 * distance / T)
            vo = 1.875 * (oB - self.o) / tau    # (average foot speed, close enough for the cost)
            vm = 1.875 * (pc - pm) / tau
            vd = 1.875 * (GRIPGAP * u - dnow) / tau
            (ax, an) = axisangle_from_R(Rrh.T @ RrB)
            wr = 1.875 * (Rrh @ ax) * an / tau
            (ax, an) = axisangle_from_R(Rlh.T @ RlB)
            wl = 1.875 * (Rlh @ ax) * an / tau
            xdot = np.concatenate((vo, np.zeros(3), vo, np.zeros(3), vm, vd, wr, wl))

            # how hard is it?  size of the joint velocity we'd need
            cost = np.linalg.norm(Jinv @ xdot)
            if cost < bestcost:
                bestcost = cost
                best = (pc, tau, oB, u, RrB, RlB)

        return best

    # IKin
    # task 1 (feet):   qdot1 = J1# xr1
    # task 2 (hands):  qdot2 = (J2 N1)# (xr2 - J2 qdot1)          N1 = I - J1# J1
    # task 3 (posture) in the null space of both:  N12 qdots      N12 = N1 (I - (J2 N1)# (J2 N1))
    def ikstep(self, pfl, pfr, vfl, vfr, pmd, vmd, dd, vdd, Rrd, wrd, Rld, wld, qbnom):

        # Forward kinematics for both hands and feet
        (prh, Rrh, Jv_r, Jw_r) = self.worldfkin(self.rhand, self.crhand, self.q)
        (plh, Rlh, Jv_l, Jw_l) = self.worldfkin(self.lhand, self.clhand, self.q)
        (plf, Rlf, Jv_lf, Jw_lf) = self.worldfkin(self.lfoot, self.clfoot, self.q)
        (prf, Rrf, Jv_rf, Jw_rf) = self.worldfkin(self.rfoot, self.crfoot, self.q)
        self.plf, self.prf = plf, prf      # for the debug topic

        # ---- task 1: feet (stance foot locked, swing foot follows its step, both stay flat) ----
        J1 = np.vstack((Jv_lf, Jw_lf, Jv_rf, Jw_rf))
        e1 = np.concatenate((ep(pfl, plf), eR(self.Rlf0, Rlf),
                             ep(pfr, prf), eR(self.Rrf0, Rrf)))
        xr1 = np.concatenate((vfl, vzero(), vfr, vzero())) + self.lamfeet * e1

        # ---- task 2: hands ----
        #   midpoint  pm = (pr + pl)/2   ->  Jm = (Jv_r + Jv_l)/2
        #   gap       d  = pl - pr       ->  Jd = Jv_l - Jv_r
        J2 = np.vstack((0.5 * (Jv_r + Jv_l), Jv_l - Jv_r, Jw_r, Jw_l))
        e2 = np.concatenate((ep(pmd, 0.5 * (prh + plh)), ep(dd, plh - prh),
                             eR(Rrd, Rrh), eR(Rld, Rlh)))
        xr2 = np.concatenate((vmd, vdd, wrd, wld)) + self.lam * e2

        # ---- task 3: posture ----
        qdots = np.zeros(self.N)
        qdots[0:self.NB] = self.lamb * (qbnom - self.q[0:self.NB])
        qdots[self.NB:]  = self.lams * (self.qj0 - self.q[self.NB:]) + self.limitpush()

        # ---- scaled joint velocities (HW6):  qdot = W qbardot,  Jbar = J W ----
        # W small for the virtual base + joints near a stop -> those move less
        # (did W^2 J^T(..)^-1 on task 2 only first, but then qdot2 is NOT in the
        #  null space of the feet anymore -> feet slid 3cm.  scaling everything fixes it)
        W   = np.sqrt(self.weights())
        J1s = J1 * W
        J2s = J2 * W

        # ---- prioritized solve (in scaled coords) ----
        I = np.eye(self.N)
        J1inv = self.dinv(J1s, self.gamfeet)
        qdot1 = J1inv @ xr1
        N1 = I - J1inv @ J1s

        J2b = J2s @ N1
        J2binv = self.dinv(J2b, self.gamma)
        qdot2 = J2binv @ (xr2 - J2s @ qdot1)

        # null space of both (nested).  had  I - J#J with J = [J1;J2] first but the
        # damping (gamma=0.05) leaks posture into the feet
        N12 = N1 @ (I - J2binv @ J2b)

        qdot = W * (qdot1 + qdot2 + N12 @ (qdots / W))

        e = np.concatenate((e1, e2))
        return qdot, e, np.vstack((J1, J2))

    # Settle the body into the home stance before we start publishing
    def homepose(self, dt=0.01, iters=2000, tol=0.03):
        pmd = HOMERH + 0.5 * HOMEGAP
        arms = self.NB + np.concatenate((self.columns(self.rarmjoints), self.columns(self.larmjoints)))
        for i in range(iters):
            # dont pull the arms back to the guessed angles, let them go wherever
            # reaches HOMERH (otherwise the posture task drags the pelvis backwards)
            self.qj0[arms - self.NB] = self.q[arms]
            (qdot, e, _) = self.ikstep_home(pmd)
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
                "Home stance is %.3f m off - check HOMERH / HOMEGAP" % ehand)

    # home: no wrist task yet (we dont know what orientation we want), so just
    # hold the wrists where they are -> desired R = current R
    def ikstep_home(self, pmd):
        (_, Rrh, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
        (_, Rlh, _, _) = self.worldfkin(self.lhand, self.clhand, self.q)
        return self.ikstep(self.plf0, self.prf0, vzero(), vzero(),
                           pmd, vzero(), HOMEGAP, vzero(),
                           Rrh, vzero(), Rlh, vzero(), self.qb0)


    #----------------------------subscriber------------------------------

    # Receive stick position and orientation
    def recvstick(self, msg):
        T = T_from_Pose(msg.pose)
        self.pstick = p_from_T(T)
        self.Rstick = R_from_T(T)

    # Receive linear and angular velocity
    def recvtwist(self, msg):
        v = msg.twist.linear
        self.vstick = np.array([v.x, v.y, v.z])
        self.wstick = msg.twist.angular.y

    # Receive the actual catch result from the simulator
    def recvresult(self, msg):
        if msg.data in ['CAUGHT', 'MISSED']:
            self.sm.setresult(msg.data)
            # how late were the ticks during this drop (should be ~10 ms)?
            if len(self.dtlist) > 0:
                d = 1000.0 * np.array(self.dtlist[-80:])
                self.get_logger().info("tick dt over the last 0.8s: mean %.1f ms, max %.0f ms" % (d.mean(), d.max()))
            self.pstick = None
            self.vstick = np.zeros(3)
            self.wstick = None
            self.get_logger().info(msg.data)


    # Start a new segment from wherever we are now to (oB, pmB, dB, RrB, RlB)
    def newsegment(self, T, oB, pmB, dB, RrB, RlB):
        (prh, Rrh, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
        (plh, Rlh, _, _) = self.worldfkin(self.lhand, self.clhand, self.q)
        self.oLA, self.oRA = self.oL.copy(), self.oR.copy()
        self.oB = np.asarray(oB).copy()
        self.oB[2] = 0.0
        # lead foot = the one on the side we're stepping toward (left if going +y)
        d = self.oB - 0.5 * (self.oLA + self.oRA)
        self.lead = 'left' if d[1] >= 0.0 else 'right'
        self.pmA, self.pmB = 0.5 * (prh + plh), np.asarray(pmB).copy()
        self.dA,  self.dB  = plh - prh, np.asarray(dB).copy()
        self.RrA, self.RrB = Rrh.copy(), RrB.copy()
        self.RlA, self.RlB = Rlh.copy(), RlB.copy()
        self.Tseg = max(T, 0.05)
        self.tstart = self.t

    # one IK step of the whole body at time tt, step size dt
    def track(self, tt, dt):
        # Desired trajectory: everything rides the same quintic in time
        tseg = tt - self.tstart
        if tseg < self.Tseg:
            (s, sdot) = goto5(tseg, self.Tseg, 0.0, 1.0)
        else:
            (s, sdot) = (1.0, 0.0)

     # straight lines for positions (pinter/vinter), axis-angle for wrists (Rinter/winter)
        # 2 steps: lead foot in the 1st half of the segment, trail foot in the 2nd half
        Th = 0.5 * self.Tseg
        if self.lead == 'left':
            (self.oL, self.vL) = self.footstep(tseg, 0.0, Th, self.oLA, self.oB)
            (self.oR, self.vR) = self.footstep(tseg, Th, self.Tseg, self.oRA, self.oB)
        else:
            (self.oR, self.vR) = self.footstep(tseg, 0.0, Th, self.oRA, self.oB)
            (self.oL, self.vL) = self.footstep(tseg, Th, self.Tseg, self.oLA, self.oB)
        self.o = 0.5 * (self.oL + self.oR)
        self.o[2] = 0.0
        pmd = pinter(self.pmA, self.pmB, s)
        vmd = vinter(self.pmA, self.pmB, sdot)
        dd  = pinter(self.dA, self.dB, s)
        vdd = vinter(self.dA, self.dB, sdot)
        Rrd = Rinter(self.RrA, self.RrB, s)
        wrd = winter(self.RrA, self.RrB, sdot)
        Rld = Rinter(self.RlA, self.RlB, s)
        wld = winter(self.RlA, self.RlB, sdot)

        # feet follow their steps, pelvis follows the middle of the feet
        pfl = self.plf0 + self.oL
        pfr = self.prf0 + self.oR
        qbnom = self.qb0 + np.concatenate((self.o, np.zeros(3)))
        # squat when the hands go low (dont just bend the back)
        qbnom[2] += SQUAT * min(pmd[2] - self.pm0[2], 0.0)

        # Whole-body inverse kinematics
        (qdot, e, J) = self.ikstep(pfl, pfr, self.vL, self.vR, pmd, vmd, dd, vdd,
                                   Rrd, wrd, Rld, wld, qbnom)

        # Integrate joint velocities
        self.q = self.q + dt * qdot

        return (qdot, e, J, tseg)

    #-------------------------------Update-------------------------------

    def update(self):
        # increment time and get the current time
        # use the real time since the last tick (if the laptop is slow the
        # ticks come late and a fixed dt makes us fall behind the stick)
        clk = self.get_clock().now()
        if self.lastclk is None:
            self.dt = 0.01

        else:
            # a freeze longer than 0.1 s is just lost (catching up on a 2 s freeze
            # throws the IK around), so cap it
            self.dt = min(max((clk - self.lastclk).nanoseconds * 1e-9, 0.005), 0.1)
        self.lastclk = clk
        self.dtreal = self.dt
        self.dtlist = self.dtlist[-99:] + [self.dt]
        self.t = self.t + self.dtreal
        self.now = self.now + rclpy.time.Duration(seconds=self.dtreal)

        # hands from the end of the last tick (same q, so no need to redo the fkin)
        prh, plh = self.prh, self.plh
        pm = 0.5 * (prh + plh)

        # Look for a catch while waiting or resetting
        if self.sm.state in [WAIT, RESET]:
            self.plan = self.choosecatch()
        pc, tau = (self.plan[0], self.plan[1]) if self.plan is not None else (None, None)

        # Update the controller state machine
        prev = self.sm.state
        state = self.sm.update(self.t, pm, self.pstick, pc, tau)

        # Start a new trajectory when changing states
        if state != prev:
            if state == STEP_REACH:
                (pc, tau, oB, u, RrB, RlB) = self.plan
                self.newsegment(self.sm.thit - self.t, oB, pc, GRIPGAP * u, RrB, RlB)
                self.get_logger().info(
                    "New drop - reach to (%.2f, %.2f, %.2f), step feet (%.2f, %.2f), %.2fs" % (pc[0], pc[1], pc[2], oB[0], oB[1], tau))
            elif state == GRAB:
                # hold the actual current catching position & orientation
                (_, Rrh, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
                (_, Rlh, _, _) = self.worldfkin(self.lhand, self.clhand, self.q)
                self.newsegment(self.sm.tgrab, self.o, pm, plh - prh, Rrh, Rlh)
            elif state == RESET:
                # step back home (2 steps again), hands back home
                self.newsegment(self.sm.treset, np.zeros(3), self.pm0, self.d0,
                                self.Rrh0, self.Rlh0)
            elif state == WAIT:
                self.newsegment(1.0, np.zeros(3), self.pm0, self.d0,
                                self.Rrh0, self.Rlh0)

        # if a tick came late take several small IK steps so the robot catches up
        # with the trajectory (time runs at the real rate, steps stay small)
        nsub = int(np.ceil(self.dtreal / 0.02))
        for k in range(nsub):
            tt = self.t - self.dtreal + (k + 1) * self.dtreal / nsub
            (qdot, e, J, tseg) = self.track(tt, self.dtreal / nsub)

        # Enforce joint limits
        qj = self.q[self.NB:]
        if np.any(qj < self.qlo) or np.any(qj > self.qhi):
            bad = [n for (i, n) in enumerate(self.jointnames) if qj[i] < self.qlo[i] or qj[i] > self.qhi[i]]
            self.q[self.NB:] = np.clip(qj, self.qlo, self.qhi)
            self.get_logger().warn("Clamped at a joint stop: %s" % ', '.join(bad))

        # Tracking errors
        self.e = e
        self.Jlast = J
        efeet = np.linalg.norm(e[0:12])
        emid  = np.linalg.norm(e[12:15])
        egap  = np.linalg.norm(e[15:18])
        if emid > 0.05:
            self.get_logger().warn("Catching hand error %.3f m" % emid)
        if egap > 0.03:
            self.get_logger().warn("Hand coupling error %.3f m" % egap)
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

        # publish both hands and midpoint
        (prh, Rrh, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
        (plh, Rlh, _, _) = self.worldfkin(self.lhand, self.clhand, self.q)
        self.prh, self.plh = prh, plh
        self.pubrh.publish(PoseStamped(header=header, pose=Pose_from_Rp(Rrh, prh)))
        self.publh.publish(PoseStamped(header=header, pose=Pose_from_Rp(Rlh, plh)))
        self.pubhand.publish(PoseStamped(header=header, pose=Pose_from_Rp(Rrh, 0.5 * (prh + plh))))

        # debug numbers for the plots (ros2 bag record, then plotcatch)
        # svd is slow, 20 Hz is plenty for a plot
        self.nticks += 1
        if self.nticks % 5 == 0:
            self.sigs = (np.linalg.svd(J[0:12], compute_uv=False)[-1],
                         np.linalg.svd(J, compute_uv=False)[-1])
        plf, prf = self.plf, self.prf
        feet = 0.5 * (plf + prf) - 0.5 * (self.plf0 + self.prf0)
        dbg = [efeet, emid, egap, erot, self.sigs[0], self.sigs[1], self.o[0], self.o[1], feet[0], feet[1],
               plf[2] - self.plf0[2], prf[2] - self.prf0[2]]
        self.pubdebug.publish(Float64MultiArray(data=[float(x) for x in dbg]))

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
