'''catch.py
<<<<<<< HEAD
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
=======
   Trajectory generation node 
   Catch stick that is dropped within reach of its right arm, pelvis to right arm 
   Node:        /trajectory
   Publish:     /joint_states           sensor_msgs/JointState
                /hand                   geometry_msgs/PoseStamped
                (world -> pelvis TF)    tf2_ros broadcast
   Subscribe:   /stick/pose             geometry_msgs/PoseStamped
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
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
<<<<<<< HEAD
from stickcatcher.statemachine       import StateMachine, WAIT, STEP_REACH, GRAB, RESET
from stickcatcher.stickpredict       import feasible_intercept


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

        self.lamtask = np.concatenate((self.lamfeet * np.ones(12),
                                       self.lam     * np.ones(6)))
        self.rowweight = np.concatenate((10.0 * np.ones(12), np.ones(6)))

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

        # ---------------- settle into the home stance -------------------
        # Rather than guessing arm angles, run the same IK we use in the
        # loop until the coupled pair sits at HOMERH / HOMERH + dLR.
        self.homepose()

        # nominal
        self.q0  = self.q.copy()
        self.qb0 = self.q[0:self.NB].copy()
        self.qj0 = self.q[self.NB:].copy()

        (self.prh0, _, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
        (self.plh0, _, _, _) = self.worldfkin(self.lhand, self.clhand, self.q)
        self.phome = self.prh0.copy()

        # Move the (right) hand from pA to pB, world frame now
        self.pA     = self.phome.copy()
        self.pB     = self.phome.copy()
=======


PELVISZ = 0.95  #pelvis z so feet touch ground
ZCATCH = 1.05   # catch height
TREACH = 0.45   # time to reach catch point (s)
REACH = 0.75    #  max arm reach (m)
SPAWNZ = 2.20   # spawn z (matches stick.py)


# Trajectory Generator Node  +   update()
class TrajectoryNode(Node): 
    def __init__(self, name, future): 
        super().__init__(name)
        self.future = future

        # Check with atlas urdf  
        self.armjoints = ['r_arm_shz', 'r_arm_shx', 'r_arm_ely',
                          'r_arm_elx', 'r_arm_wry', 'r_arm_wrx',
                          'r_arm_wry2']

        #  Check with atlas urdf  
        self.fixedjoints = {
            'back_bkz':  0.0, 'back_bky':  0.0, 'back_bkx':  0.0,
            'neck_ry':   0.0,
            'l_arm_shz': 0.0, 'l_arm_shx': -1.2, 'l_arm_ely': 1.6,
            'l_arm_elx': 1.2, 'l_arm_wry':  0.0, 'l_arm_wrx': 0.0,
            'l_arm_wry2': 0.0,
            'l_leg_hpz': 0.0, 'l_leg_hpx': 0.0, 'l_leg_hpy': -0.2,
            'l_leg_kny': 0.4, 'l_leg_aky': -0.2, 'l_leg_akx': 0.0,
            'r_leg_hpz': 0.0, 'r_leg_hpx': 0.0, 'r_leg_hpy': -0.2,
            'r_leg_kny': 0.4, 'r_leg_aky': -0.2, 'r_leg_akx': 0.0,
        }

        # Arm kin chain
        self.chain = KinematicChain(self, 'utorso', 'r_hand', self.armjoints)

        # The fixed world -> pelvis transform 
        self.Rwp = Reye()
        self.pwp = pxyz(0.0, 0.0, PELVISZ)

        # pelvis to upper torso transformation
        # all three back joint angles are zero
        self.ppt = pxyz(-0.0125, 0.0, 0.212)

        # world to upper torso transformation
        self.Rwt = self.Rwp
        self.pwt = self.pwp + self.Rwp @ self.ppt

        self.q0 = np.radians(np.array([0.0, 60.0, 90.0, -90.0,
                                       0.0, 0.0, 0.0]))
        self.qc = self.q0
        (self.phome, _, _, _) = self.chain.fkin(self.q0)

        # Move the hand from pA to pB 
        self.pA     = self.phome
        self.pB     = self.phome
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
        self.tstart = 0.0

        # Latest stick position (world frame), and the previous height
        self.pstick = None
        self.zlast  = 0.0
<<<<<<< HEAD
        self.vstick = np.zeros(3)

        # State machine 
        self.sm   = StateMachine()
        self.Tseg = TREACH
=======

        self.lam  = 20.0
        self.lams = 10.0
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0

        # Node logistics
        self.pubjoint = self.create_publisher(JointState, '/joint_states', 10)
        self.pubhand  = self.create_publisher(PoseStamped, '/hand', 10)
<<<<<<< HEAD
        self.pubgrab  = self.create_publisher(Bool, '/stick/grab', 10)
=======
        self.pubgrab = self.create_publisher(Bool, '/stick/grab', 10)
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0

        # Broadcast the world -> pelvis transform.
        self.broadcaster = tf2_ros.TransformBroadcaster(self)

        self.create_subscription(PoseStamped, '/stick/pose', self.recvstick, 10)
<<<<<<< HEAD
        self.create_subscription(TwistStamped, '/stick/twist', self.recvtwist, 10)
=======
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
        self.create_subscription(String, '/stick/result', self.recvresult, 10)
        self.get_logger().info("Waiting for a /joint_states subscriber...")
        while(not self.count_subscribers('/joint_states')):
            pass

<<<<<<< HEAD
        # 100 hz
        self.dt    = 0.01                       # 100Hz.
        self.t     = -self.dt                   # Seconds since start
        self.now   = self.get_clock().now()
=======
        # 100 hz 
        self.dt    = 0.01                       # 100Hz.
        self.t     = -self.dt                   # Seconds since start
        self.now   = self.get_clock().now()      
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
        self.timer = self.create_timer(self.dt, self.update)
        self.get_logger().info("Running with dt of %f seconds (%fHz)" %
                               (self.dt, 1/self.dt))

    # Shutdown
<<<<<<< HEAD
    def shutdown(self):
=======
    def shutdown(self): 
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
        self.timer.destroy()
        self.destroy_node()


<<<<<<< HEAD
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

    # IKin
    # qdot = qdots + Winv J' (J Winv J' + gamma^2 I)^-1 (xdot - J qdots)
    def ikstep(self, pdr, vdr, pdl, vdl):
        (prh, Rrh, Jv_rh, Jw_rh) = self.worldfkin(self.rhand, self.crhand, self.q)
        (plh, Rlh, Jv_lh, Jw_lh) = self.worldfkin(self.lhand, self.clhand, self.q)
        (plf, Rlf, Jv_lf, Jw_lf) = self.worldfkin(self.lfoot, self.clfoot, self.q)
        (prf, Rrf, Jv_rf, Jw_rf) = self.worldfkin(self.rfoot, self.crfoot, self.q)

        # task error
        e = np.concatenate((ep(self.plf0, plf), eR(self.Rlf0, Rlf),
                            ep(self.prf0, prf), eR(self.Rrf0, Rrf),
                            ep(pdr, prh),
                            ep(pdl, plh)))

        J = np.vstack((Jv_lf, Jw_lf,
                       Jv_rf, Jw_rf,
                       Jv_rh,
                       Jv_lh))

        xdot = np.concatenate((np.zeros(12), vdr, vdl)) + self.lamtask * e

        # secondary task in the nullspace
        qdots = np.zeros(self.N)
        qdots[0:self.NB] = self.lamb * (self.qb0 - self.q[0:self.NB])
        qdots[self.NB:]  = (self.lams * (self.qj0 - self.q[self.NB:]) +
                            self.limitpush())

        # Weight the rows (feet before hands) and the columns (joints near
        # a stop get heavy), then take a singularity robust inverse
        Jr    = self.rowweight[:, None] * J
        xdotr = self.rowweight * xdot

        winv = 1.0 / self.weights()
        Jinv = (winv[:, None] * Jr.T) @ np.linalg.inv(
            (Jr * winv) @ Jr.T + self.gamma**2 * np.eye(Jr.shape[0]))

        qdot = qdots + Jinv @ (xdotr - Jr @ qdots)
        return (qdot, e, prh)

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


    # subscriber
    # get stick
    def recvstick(self, msg):
        self.pstick = p_from_T(T_from_Pose(msg.pose))
        self.zlast  = self.pstick[2]

    # get stick velocity, needed to predict where it can be caught
    def recvtwist(self, msg):
        v = msg.twist.linear
        self.vstick = np.array([v.x, v.y, v.z])

    # clear the stick after a successful or missed catch
    def recvresult(self, msg):
        if msg.data in ['CAUGHT', 'MISSED']:
            self.pstick = None
            self.zlast  = 0.0
            self.vstick = np.zeros(3)
            self.get_logger().info("%s - Returning home." % msg.data)

    # clip the catch point back to something the body can actually get to
    def catchpoint(self, pstick):
        pd = np.asarray(pstick).reshape(3).copy()

=======
    # get stick
    def recvstick(self, msg):
        self.pstick = p_from_T(T_from_Pose(msg.pose))

        # restart again for new stick drop
        if (self.pstick[2] > SPAWNZ - 0.05) and (self.zlast < SPAWNZ - 0.05):
            (p, _, _, _) = self.chain.fkin(self.qc)
            self.pA     = p
            self.pB     = self.catchpoint(self.pstick)
            self.tstart = self.t
            self.get_logger().info(
                "New drop - reaching to pelvis-frame (%.2f, %.2f, %.2f)" %
                tuple(self.pB))

        self.zlast = self.pstick[2]

    # return the hand home after a successful or missed catch
    def recvresult(self, msg):
        if msg.data in ['CAUGHT', 'MISSED']:
            (p, _, _, _) = self.chain.fkin(self.qc)
            self.pA = p
            self.pB = self.phome.copy()
            self.tstart = self.t
            self.pstick = None
            self.zlast = 0.0
            self.get_logger().info("%s - Returning home." % msg.data)

    # world stick pos -> pelvis for reaching 
    def catchpoint(self, pstick):
        # Desired catching point in the world frame
        pw = pxyz(pstick[0], pstick[1], ZCATCH)

        # convert to the upper torso frame
        pd = self.Rwt.T @ (pw - self.pwt)

        # approximate reach limit.
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
        d = pd - self.phome
        if np.linalg.norm(d) > REACH:
            pd = self.phome + d * REACH / np.linalg.norm(d)
        return pd

<<<<<<< HEAD
    # start a fresh spline segment 
    def newsegment(self, pB, T):
        (p, _, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
        self.pA     = p
        self.pB     = pB
        self.Tseg   = max(T, 0.05)
        self.tstart = self.t


    # Update
    def update(self):
        self.t   = self.t   + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        # Where the catching hand is now, in the world frame
        (prh, _, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)

        # Ask for a catch point the hand actually has time to reach
        if self.pstick is not None:
            (pc, tau) = feasible_intercept(self.pstick, self.vstick, prh)
        else:
            (pc, tau) = (None, None)

        # Step the state machine, and on any transition start a new segment
        prev  = self.sm.state
        state = self.sm.update(self.t, prh, self.pstick, pc, tau)
        if state != prev:
            if state == STEP_REACH:
                self.newsegment(self.catchpoint(self.sm.phit),
                                self.sm.thit - self.t)
                self.get_logger().info(
                    "New drop - reaching to world (%.2f, %.2f, %.2f)" %
                    tuple(self.pB))
            elif state == GRAB:
                self.newsegment(self.pB, self.sm.tgrab)
            elif state == RESET:
                self.newsegment(self.phome.copy(), self.sm.treset)
            elif state == WAIT:
                self.newsegment(self.phome.copy(), 1.0)

        # Get trajectory
        tseg = self.t - self.tstart
        if tseg < self.Tseg:
            (pd, vd) = goto5(tseg, self.Tseg, self.pA, self.pB)
        else:
            (pd, vd) = (self.pB, vzero())

        pdl = pd + self.dLR
        vdl = vd

        # inverse kinematics, then integrate
        (qdot, e, _) = self.ikstep(pd, vd, pdl, vdl)
        self.q = self.q + self.dt * qdot

        qj = self.q[self.NB:]
        if np.any(qj < self.qlo) or np.any(qj > self.qhi):
            bad = [n for (i, n) in enumerate(self.jointnames)
                   if qj[i] < self.qlo[i] or qj[i] > self.qhi[i]]
            self.q[self.NB:] = np.clip(qj, self.qlo, self.qhi)
            self.get_logger().warn("Clamped at a joint stop: %s" % ', '.join(bad))

        # Report if we are not converging
        efeet = np.linalg.norm(e[0:12])
        ehand = np.linalg.norm(e[12:15])
        ecoup = np.linalg.norm(e[15:18])
        if ehand > 0.5:
            self.get_logger().warn("Right hand error %.3f m" % ehand)
        if ecoup > 0.5:
            self.get_logger().warn("Coupled left hand error %.3f m" % ecoup)
        if efeet > 0.02:
            self.get_logger().warn("Feet slipped %.4f" % efeet)

        # publish data
        header = Header(stamp=self.now.to_msg(), frame_id='world')
        names = self.jointnames           + list(self.fixedjoints.keys())
        pos   = self.q[self.NB:].tolist() + list(self.fixedjoints.values())
        vel   = qdot[self.NB:].tolist()   + [0.0] * len(self.fixedjoints)
=======

    # Update 
    def update(self): 
        self.t   = self.t   + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        # Get trajectory
        # (1) The desired hand position/velocity (pelvis frame). 
        # Spline from pA to pB, then be ocnst at pB
        tseg = self.t - self.tstart
        if tseg < TREACH:
            (pd, vd) = goto5(tseg, TREACH, self.pA, self.pB)
        else:
            (pd, vd) = (self.pB, vzero())

        # forward kin
        (p, R, Jv, Jw) = self.chain.fkin(self.qc)

        # inverse kin, pull hand back 
        e     = ep(pd, p)
        xdot  = vd + self.lam * e

        qdots = self.lams * (self.q0 - self.qc)
        qdot  = qdots + np.linalg.pinv(Jv) @ (xdot - Jv @ qdots)

        # integrate
        self.qc = self.qc + self.dt * qdot

        # Report if we are not converging  
        if np.linalg.norm(e) > 0.5:
            self.get_logger().warn("Tip error %.3f m" % np.linalg.norm(e))

        # publish data
        header = Header(stamp=self.now.to_msg(), frame_id='world')
        names = self.armjoints      + list(self.fixedjoints.keys())
        pos   = self.qc.tolist()    + list(self.fixedjoints.values())
        vel   = qdot.tolist()       + [0.0] * len(self.fixedjoints)
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0

        self.pubjoint.publish(JointState(
            header=header, name=names, position=pos, velocity=vel))

<<<<<<< HEAD
        # world -> pelvis transform, now driven by the virtual base DOFs
        (Rwp, pwp) = self.baseRp(self.q[0:self.NB])
        trans = Transform_from_Rp(Rwp, pwp)
        self.broadcaster.sendTransform(TransformStamped(
            header=header, child_frame_id='pelvis', transform=trans))

        # The right hand pose, in the WORLD frame
        (pwh, Rwh, _, _) = self.worldfkin(self.rhand, self.crhand, self.q)
        self.pubhand.publish(PoseStamped(
            header=header, pose=Pose_from_Rp(Rwh, pwh)))

        # Grab near the end of the reaching trajectory
        grab = (state == STEP_REACH) and (tseg >= self.Tseg - 0.15)
=======
        # world -> pelvis transform 
        trans = Transform_from_Rp(self.Rwp, self.pwp)
        self.broadcaster.sendTransform(TransformStamped(
            header=header, child_frame_id='pelvis', transform=trans))

        # The hand pose, in the WORLD frame
        (p, R, _, _) = self.chain.fkin(self.qc)
        pwh = self.pwt + self.Rwt @ p
        Rwh = self.Rwt @ R
        self.pubhand.publish(PoseStamped(
            header=header, pose=Pose_from_Rp(Rwh, pwh)))
        
        # attempt to grab near the end of the reaching trajectory
        grab = self.pstick is not None and tseg >= TREACH - 0.10
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
        self.pubgrab.publish(Bool(data=bool(grab)))

#  Main Code
def main(args=None):
    rclpy.init(args=args)
    future = Future()
    trajectory = TrajectoryNode('trajectory', future)

<<<<<<< HEAD
=======
    # Keeps running
>>>>>>> c3f4c24292cba0e0cc8ba3238f84edd4c36bb3e0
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
