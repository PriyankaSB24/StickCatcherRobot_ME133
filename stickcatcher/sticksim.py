
'''sticksim.py

   Simulate a game with randomly falling sticks
   Sticks are arranged in a semicircle in front of Atlas [assuming Atlas is facing +x]
   All sticks must fall before the game resets

   Node:        /sticksim

   Publish:     /stick/pose       geometry_msgs/PoseStamped
                /stick/twist      geometry_msgs/TwistStamped
                /stick/result     std_msgs/String
                /stick/score      std_msgs/Int32
                /stick/markers    visualization_msgs/MarkerArray

   Subscribe:   /hand             geometry_msgs/PoseStamped
                /stick/grab       std_msgs/Bool

   Launch:     Terminal 1:        [stick sim] ros2 run stickcatcher sticksim
               Terminal 2:        [RVIZ] ros2 run rviz2 rviz2 -d ~/robotws/src/stickcatcher/rviz/stickcatcher.rviz
               Terminal 3:        [ATLAS] ros2 run robot_state_publisher robot_state_publisher ~/robotws/src/atlas_description/urdf/atlas_v5.urdf
               Terminal 4:        [Controller] ros2 run stickcatcher catch
               
'''

import rclpy
import numpy as np
import random

from rclpy.node          import Node
from geometry_msgs.msg  import PoseStamped, TwistStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg       import Bool, String, Int32

from stickcatcher.stickpredict import predict, roty, predict_rotation
from utils.TransformHelpers import (R_from_T, T_from_Pose, Pose_from_Rp)

#----------simulation parameters------------------------
DT = 0.01 # simulation time step in seconds
SPAWNZ = 3.20 # height at which sticks are suspended above Atlas

#-------------Stick dimensions & arrangement------------
NSTICKS = 7
LENGTH = 0.25 
RADIUS = 0.018 # radius of individual sticks
ARCRADIUS = 1.05 # radius of the semicircle in front of Atlas
SPINVAR = 0.0 # random spin, +- this fraction of SPIN (stress test)
TILTVAR = 0.0 # random initial tilt +- (rad)
TILT = np.radians(0.0) # initial stick tilt
SPIN = 6.7 # (constant, therefore arbitrary) angular velocity about world y (rad/s)
ANGTOL = np.radians(5.0) # allowed wrist alignment error cuz like you dont gotta match perfectly (true true)

#------------Game timing------------------------------------
WAITMIN = 1.5 # minimum time to wait before releasing the next stick
WAITMAX = 4.0
HOLDTIME = 1.0 # time to hold a caught stick before releasing it
RESETTIME = 5.0 # time to display the final score before starting a new round

# Maximum distance between hand and stick for a catch.
HANDOPEN = 0.16


class StickSim(Node):

    def __init__(self):

        super().__init__('sticksim')

        #params for stress testing different sticks 
        self.radius = float(self.declare_parameter('radius', RADIUS).value)
        self.arcradius = float(self.declare_parameter('arcradius', ARCRADIUS).value)
        self.spinvar = float(self.declare_parameter('spinvar', SPINVAR).value)
        self.tiltvar = float(self.declare_parameter('tiltvar', TILTVAR).value)
        self.spawnz = float(self.declare_parameter('spawnz', SPAWNZ).value)
        self.catchtol = HANDOPEN / 2 - self.radius
        self.get_logger().info("stick radius %.3f, arc radius %.2f, catch tol %.3f"
                               % (self.radius, self.arcradius, self.catchtol))

        # arrange sticks in a semicircle from -y to +y
        # passing through +x (in front of Atlas)
        angles = np.radians(np.linspace(-90, 90, NSTICKS))
        self.positions = np.array([[self.arcradius * np.cos(a), self.arcradius * np.sin(a), self.spawnz] for a in angles])

        # sticks that have not yet been released
        self.remaining = list(range(NSTICKS))

        # positions of missed sticks on the ground
        self.missed = {}

        # currently active stick
        self.active = None
        self.p = np.zeros(3)
        self.v = np.zeros(3)

        # Stick orientation and angular velocity
        self.R0 = roty(TILT)
        self.R = self.R0.copy()
        self.wy = 0.0

        # Hand orientation
        self.Rhand = np.eye(3)
        self.Roffset = np.eye(3)

        # latest hand position & grabbing command [grab is True when the stick is grabbed... DUH]
        self.phand = None
        self.handtime = None
        self.grab = False
        self.offset = np.zeros(3)

        self.plhand = None
        self.Rlhand = np.eye(3)
        self.lhandtime = None
        self.closest = np.inf  # closest (worse hand) dist this drop, for stress test

        # game state & timing
        self.state = 'WAIT'
        self.t = 0.0
        self.tstart = 0.0
        self.tdrop = None # time at which the next stick will be released

        # score for the current round
        self.score = 0
        self.attempts = 0
        self.round = 1 # current round number [1 means first round]

        # publishers
        self.pubpose = self.create_publisher(PoseStamped, '/stick/pose', 10)
        self.pubtwist = self.create_publisher(TwistStamped, '/stick/twist', 10)
        self.pubresult = self.create_publisher(String, '/stick/result', 10)
        self.pubscore = self.create_publisher(Int32, '/stick/score', 10)
        self.pubmarkers = self.create_publisher(MarkerArray, '/stick/markers', 10)

        # subscribers
        self.create_subscription(PoseStamped, '/hand/right', self.recWhand, 10)
        self.create_subscription(PoseStamped, '/hand/left', self.recLhand, 10)
        self.create_subscription(Bool, '/stick/grab', self.recgrab, 10)

        # run the simulation at 100 Hz [DT = 0.01 seconds]
        self.start = self.get_clock().now()
        self.timer = self.create_timer(DT, self.update)
        self.get_logger().info("Stick game started.")

    #--------------------ROS callbacks---------------------------------

    # receive the hand position & orientation in the world frame
    def recWhand(self, msg):
        p = msg.pose.position
        self.phand = np.array([p.x, p.y, p.z])
        self.Rhand = R_from_T(T_from_Pose(msg.pose))
        self.handtime = self.get_clock().now()

    def recLhand(self, msg):
        p = msg.pose.position
        self.plhand = np.array([p.x, p.y, p.z])
        self.Rlhand = R_from_T(T_from_Pose(msg.pose))
        self.lhandtime = self.get_clock().now()

    # receive the robot's grab command
    def recgrab(self, msg):
        self.grab = msg.data

    # schedule the next release after a random waiting time
    def wait(self):
        self.state = 'WAIT'
        self.tdrop = self.t + random.uniform( WAITMIN, WAITMAX)

    #--------------------Game logic/helper functions---------------------

    # randomly release one of the remaining sticks
    def release(self):
        self.active = random.choice(self.remaining)
        self.remaining.remove(self.active)

        self.p = self.positions[self.active].copy()
        self.v = np.zeros(3)
        self.R0 = roty(TILT + random.uniform(-self.tiltvar, self.tiltvar))
        self.R = self.R0.copy()
        self.wy = SPIN * (1.0 + random.uniform(-self.spinvar, self.spinvar))
        self.tstart = self.t
        self.closest = np.inf
        self.state = 'FALL'

        self.grab = False
        self.attempts += 1
        self.get_logger().info("Stick %d/%d released." % (self.attempts, NSTICKS))

        # Send the first measurement immediately after release.
        self.publishstick()

    # distance from one hand to the stick centerline + is the wrist perp to the stick
    def handcheck(self, phand, Rhand):
        # Long axis of the stick in the world frame
        u = self.R[:, 2]

        # Closest point on the tilted stick's centerline
        s = np.dot(phand - self.p, u)
        s = np.clip(s, -LENGTH / 2, LENGTH / 2)
        closest = self.p + s * u
        distance = np.linalg.norm(phand - closest)

        # Wrist must be approximately perpendicular to stick
        wrist = Rhand[:, 0]
        aligned = abs(np.dot(wrist, u)) <= np.sin(ANGTOL)
        return distance, aligned
    
    # Check whether the hand can catch the rotating stick
    def caught(self):
        if self.phand is None or self.plhand is None:
            return False

        # Ignore old hand measurements
        now = self.get_clock().now()
        if (now - self.handtime).nanoseconds * 1e-9 > 0.10:
            return False
        if (now - self.lhandtime).nanoseconds * 1e-9 > 0.10:
            return False

        (dr, okr) = self.handcheck(self.phand, self.Rhand)
        (dl, okl) = self.handcheck(self.plhand, self.Rlhand)
        if not self.grab:
            return False
        # closest (worse hand) dist while grabbing, for the stress test plot
        if okr and okl:
            self.closest = min(self.closest, max(dr, dl))
        if self.catchtol <= 0.0:
            return False
        return dr <= self.catchtol and dl <= self.catchtol and okr and okl

    # finish/result of the current attempt & update the score
    def finish(self, success):
        self.tstart = self.t # reset the timer for the next state
        self.v = np.zeros(3)
        self.wy = 0.0

        if success:
            self.state = 'CAUGHT'
            self.score += 1
            
            # Stick long axis and wrist direction in world frame
            u = self.R[:, 2]
            wrist = self.Rhand[:, 0]
            
            # Angle between the wrist and the stick
            relative_angle = np.degrees(np.arccos(np.clip(np.dot(wrist, u), -1.0, 1.0)))

            # Deviation from perfect perpendicularity
            angle_error = abs(90.0 - relative_angle)
            self.get_logger().info("\n"
                                   "Relative angle: %.2f deg\n"
                                   "Orientation error: %.2f deg"
                                   % (relative_angle, angle_error))
            
            # keep the caught stick attached to the hand
            self.offset = self.Rhand.T @ (self.p - self.phand)
            self.Roffset = self.Rhand.T @ self.R
            result = 'CAUGHT'
        else:
            self.state = 'MISSED'
            # store the stick's position on the ground
            self.missed[self.active] = (self.p.copy(), self.R.copy())
            result = 'MISSED'

        # publish the result & score & log it
        self.pubresult.publish(String(data=result))
        self.pubscore.publish(Int32(data=self.score))
        self.get_logger().info("%s - Score: %d/%d" % (result, self.score, self.attempts))

    # finish/result of a round after all sticks have fallen
    def finishround(self):
        self.state = 'ROUND_RESET'
        self.tstart = self.t
        self.get_logger().info("Round %d complete! Final score: %d/%d" %(self.round, self.score, NSTICKS))

    # reset/initialize all sticks [as hanging again] & start a new round
    def resetround(self):
        self.remaining = list(range(NSTICKS))
        self.missed = {}
        self.active = None
        self.p = np.zeros(3) # reset the position of the active stick to the origin
        self.v = np.zeros(3) # reset the velocity of the active stick to zero
        self.grab = False
        self.score = 0
        self.attempts = 0
        self.round += 1

        self.pubscore.publish(Int32(data=0))
        self.get_logger().info("Starting round %d." % self.round)
        self.wait()

    #--------------------Publish stick pos & vel---------------------------------

    # publish the active falling stick's position & velocity
    def publishstick(self):
        stamp = self.get_clock().now().to_msg()

        pose = PoseStamped()
        # set the header of the pose
        pose.header.stamp = stamp
        pose.header.frame_id = 'world'
        # set the position & orientation of the stick
        pose.pose = Pose_from_Rp(self.R, self.p)
        self.pubpose.publish(pose)

        twist = TwistStamped()
        # set the header of the twist [twist = velocity of the stick]
        twist.header = pose.header
        # set the linear velocity of the stick
        twist.twist.linear.x = float(self.v[0])
        twist.twist.linear.y = float(self.v[1])
        twist.twist.linear.z = float(self.v[2])
        twist.twist.angular.y = float(self.wy)
        self.pubtwist.publish(twist)

    #--------------------Marker visualization in RViz-----------------------------

    # create a cylinder marker representing a stick
    def cylinder(self, index, p, color, R=None):
        marker = Marker()

        # set the misc. things needed to add the marker
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'sticks'
        marker.id = index
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD

        # set the position & orientation of the cylinder
        if R is None:
            R = self.R0
        marker.pose = Pose_from_Rp(R, p)

        # set the scale & color of the cylinder
        marker.scale.x = 2.0 * self.radius
        marker.scale.y = 2.0 * self.radius
        marker.scale.z = LENGTH

        # set the color of the cylinder
        marker.color.r = float(color[0])
        marker.color.g = float(color[1])
        marker.color.b = float(color[2])
        marker.color.a = 1.0

        return marker

    # remove a stick marker after it has been caught
    def deletemarker(self, index):
        marker = Marker()

        # set the misc. things needed to delete the marker
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'sticks'
        marker.id = index
        marker.action = Marker.DELETE

        return marker

    # display the current score above the game
    def scoremarker(self):
        marker = Marker()

        # set the misc. things needed to display/add the score marker
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'score'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        # set the position & orientation of the score marker
        marker.pose.position.x = 0.55
        marker.pose.position.y = 0.0
        marker.pose.position.z = self.spawnz + 0.35
        marker.pose.orientation.w = 1.0

        # set the scale & color of the score marker
        marker.scale.z = 0.10
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        # set the text of the score marker based on the current state of the game
        if self.state == 'ROUND_RESET':
            # if the round is complete, display the final score
            marker.text = ("Round %d Complete!\nFinal Score: %d/%d" % (self.round, self.score, NSTICKS))
        else:
            # otherwise, display the current score and remaining sticks
            marker.text = ("Round %d\nScore: %d/%d\nRemaining: %d" % (self.round, self.score, NSTICKS, len(self.remaining)))

        return marker

    # display all remaining, falling, and missed sticks
    def publishmarkers(self):
        markers = MarkerArray()

        for i in range(NSTICKS):
            if i == self.active:
                # the currently falling or caught stick
                p = self.p
                if self.state == 'CAUGHT':
                    color = (0.1, 0.9, 0.1)
                elif self.state == 'MISSED':
                    color = (0.5, 0.5, 0.5)
                else: # stick is falling/not yet caught
                    color = (0.9, 0.1, 0.1)
                markers.markers.append(self.cylinder(i, p, color, self.R))
                
            elif i in self.remaining:
                # sticks that are still suspended above Atlas
                markers.markers.append(self.cylinder(i, self.positions[i], (0.9, 0.1, 0.1)))

            elif i in self.missed:
                # sticks that have been missed and are on the ground
                p, R = self.missed[i]
                markers.markers.append(self.cylinder(i, p, (0.5, 0.5, 0.5), R))
            else:
                # previously caught sticks are removed
                markers.markers.append(self.deletemarker(i))

        markers.markers.append(self.scoremarker())
        self.pubmarkers.publish(markers)

    #--------------------Main simulation loop---------------------------------

    def update(self):
        self.t = (self.get_clock().now() - self.start).nanoseconds * 1e-9

        #---------------------wait for the next random release---------------------
        if self.state == 'WAIT':
            # start the game only after Atlas is online
            if self.phand is not None:
                if self.tdrop is None:
                    self.wait()
                elif self.t >= self.tdrop:
                    self.release()

        #------------------calculate the stick's falling motion-------------------
        elif self.state == 'FALL':
            tau = self.t - self.tstart
            self.p, self.v = predict(self.positions[self.active], np.zeros(3), tau)
            self.R = predict_rotation(self.R0, self.wy, tau)
            
            # Vertical extent of the tilted cylinder
            uz = abs(self.R[2, 2])
            height = (LENGTH / 2 * uz + self.radius * np.sqrt(max(0.0, 1.0 - uz**2)))
            # check whether the stick has hit the ground
            if self.p[2] <= height:
                self.p[2] = height
                self.finish(False)
            # check whether Atlas has caught the stick
            elif self.caught():
                self.finish(True)
            else: # stick is still falling, publish its position & velocity
                self.publishstick()

        #----------------stick is caught/missed --> follow the hand-----------------
        elif self.state in ['CAUGHT', 'MISSED']:
            # a caught stick follows the hand temporarily
            if self.state == 'CAUGHT':
                if self.phand is not None:
                    self.p = self.phand + self.Rhand @ self.offset
                    self.R = self.Rhand @ self.Roffset
            if self.t - self.tstart >= HOLDTIME: # wait for HOLDTIME seconds before releasing the stick
                self.active = None
                self.grab = False
                # continue if there are still suspended sticks
                if len(self.remaining) > 0:
                    self.wait()
                # otherwise --> the round is complete
                else:
                    self.finishround()

        #-------------------reset the round after RESETTIME seconds-------------------
        elif self.state == 'ROUND_RESET':
            if self.t - self.tstart >= RESETTIME:
                self.resetround()

        #-------------------------update the visualization in RViz--------------------
        self.publishmarkers()

# Main code.
def main(args=None):
    rclpy.init(args=args)
    node = StickSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()