#!/usr/bin/env python

import sys
import time
from math import sqrt, pow, pi, atan2

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import ParameterDescriptor

from scripted_bot_driver.move_parent import MoveParent
from scripted_bot_driver.steering import bang_bang_steer, HeadingEstimator, proportional_steer
from scripted_bot_interfaces.msg import WaypointsDebug

err_circle_default = 1.0    # meters, distance within which we consider goal achieved
downramp = 0.75       # downramp is distance at which speed is reduced to slow

# steering defaults (see steering.py)
steering_mode_default = 'proportional'   # 'proportional' or 'bang_bang' (original behavior)
heading_source_default = 'odom_fused'    # 'odom_fused' (odom yaw + learned map offset) or 'map'
heading_kp_default = 0.6                 # 1/s, turn rate per rad of bearing error
heading_kd_default = 0.0                 # s, yaw-rate damping
offset_tau_default = 3.0                 # s, time constant of map-odom heading offset filter

class TargetXY():
    def __init__(self, target_x, target_y):
        self.target_x = target_x
        self.target_y = target_y
    def get_xy(self):
        return self.target_x, self.target_y

class DriveWaypoints(MoveParent):
    def __init__(self):
        super().__init__('drive_waypoints')

        self.declare_parameter('err_circle_param', err_circle_default,
                               ParameterDescriptor(description='distance within which we consider goal achieved'))
        self.err_circle = self.get_parameter('err_circle_param').value
        self.get_logger().info('DriveWaypoints err_circle: {}'.format(self.err_circle))
        self.get_logger().info('speed_default: {}, rot_speed_default: {}'.format(self.speed, self.rot_speed))

        self.declare_parameter('steering_mode', steering_mode_default,
                               ParameterDescriptor(description="'proportional' or 'bang_bang'"))
        self.declare_parameter('heading_source', heading_source_default,
                               ParameterDescriptor(description="'odom_fused' or 'map'"))
        self.declare_parameter('heading_kp', heading_kp_default,
                               ParameterDescriptor(description='proportional steering gain, 1/s'))
        self.declare_parameter('heading_kd', heading_kd_default,
                               ParameterDescriptor(description='yaw-rate damping gain, s'))
        self.declare_parameter('offset_tau', offset_tau_default,
                               ParameterDescriptor(
                                   description='map-odom heading offset filter time constant, s'))
        # the estimator persists across goals so the learned offset survives turns in place
        self.estimator = HeadingEstimator()
        self.read_steering_params()

        self.debug_msg = WaypointsDebug()
        self.debug_pub = self.create_publisher(WaypointsDebug, 'waypoints_debug', 10)

        self.create_action_server('drive_waypoints')

    def read_steering_params(self):
        self.steering_mode = self.get_parameter('steering_mode').value
        if self.steering_mode not in ('proportional', 'bang_bang'):
            self.get_logger().warn("unknown steering_mode '{}', using proportional".format(
                self.steering_mode))
            self.steering_mode = 'proportional'
        self.heading_source = self.get_parameter('heading_source').value
        if self.heading_source not in ('odom_fused', 'map'):
            self.get_logger().warn("unknown heading_source '{}', using odom_fused".format(
                self.heading_source))
            self.heading_source = 'odom_fused'
        self.heading_kp = float(self.get_parameter('heading_kp').value)
        self.heading_kd = float(self.get_parameter('heading_kd').value)
        self.estimator.offset_tau = float(self.get_parameter('offset_tau').value)
        self.get_logger().info('steering_mode: {} heading_source: {} kp: {} kd: {} offset_tau: {}'.format(
            self.steering_mode, self.heading_source, self.heading_kp, self.heading_kd,
            self.estimator.offset_tau))

    def parse_argv(self, argv):
        self.get_logger().info('parsing move_spec {}'.format(argv))
        self.distance = 0.0
        self.bearing = 0.0
        self.stopping = False
        self.run_once = True
        num_points = 0
        self.target_list = []
        self.set_defaults()
        self.read_steering_params()

        if (len(argv) < 2):
            self.get_logger().fatal('Incorrect number of args given to DriveWaypoints: {}'.format(len(argv)))
            return -1

        while (len(argv) >= (num_points + 2)):
            try:
                target_x = float(argv[num_points])  # pick off first args from supplied list
                target_y = float(argv[num_points+1])
                t = TargetXY(target_x, target_y)
                self.target_list.append(t)
                num_points += 2
            except ValueError:
                break

        self.get_logger().info('DriveWaypoints parsed {} points'.format(num_points))
        self.current_target = 0     # position in the list of targets
        return num_points           # return number of args consumed

    def print(self):
        target_string = ''
        for t in self.target_list:
            x, y = t.get_xy()
            target_string += '[{}, {}], '.format(x, y)
        self.get_logger().info('Navigate to: {}'.format(target_string))

    # run is called at the rate until it returns true
    def run(self):
        if not self.is_map_started() or not self.is_odom_started():
            self.get_logger().fatal('ERROR: robot odom or map topic has not started - exiting')
            return True

        if self.current_target == len(self.target_list):
            self.send_move_cmd(0.0, 0.0)  # stop
            self.get_logger().info('DriveWaypoints.run() done with target list')
            return True         # done

        target_x, target_y = self.target_list[self.current_target].get_xy()

        if self.run_once:
            at_target, self.distance, self.bearing = self.target_vector(target_x, target_y, self.distance)

            # self.print()
            self.get_logger().info('Start driving to: [{}, {}] distance: {:.02f} bearing: {:.02f}, at_target: {}'.format(
                target_x, target_y, self.distance, self.bearing, at_target))
            self.initial_distance = self.distance
            self.stopping = False
            self.run_once = False

        if self.stopping:
            self.send_move_cmd(self.slew_vel(0.0), self.slew_rot(0.0))
            if abs(self.odom.twist.twist.linear.x) < 0.01 and abs(self.odom.twist.twist.angular.z) < 0.01:
                return True
            else:
                self.send_move_cmd(self.slew_vel(0.0), self.slew_rot(0.0))
                return False        # wait for robot to stop

        if self.navigate_target(target_x, target_y):
            # at current_target, set current_target to next in list
            self.current_target += 1
            if self.current_target == len(self.target_list):
                self.send_move_cmd(self.slew_vel(0.0), self.slew_rot(0.0))  # traveled required distance, slam on the brakes
                self.stopping = True
                self.get_logger().info('DriveWaypoints done with target list')
                return False
            target_x, target_y = self.target_list[self.current_target].get_xy()
            self.distance = 0
            self.run_once = True

            # rotate to the heading that points at the next target
            at_target, self.distance, self.bearing = self.target_vector(target_x, target_y, self.distance)
            bearing_deg = '{:.02f}'.format(self.bearing * (180 / pi))
            return False

        return False

    def navigate_target(self, target_x, target_y):
        speed = 0.0
        angular = 0.0

        at_target, self.distance, self.bearing = self.target_vector(target_x, target_y, self.distance)
        if at_target:
            self.get_logger().info('navigate_target found it is at target, stopping')
            self.send_move_cmd(self.slew_vel(0.0), self.slew_rot(0.0))
            return True

        # turn toward target if needed. Don't turn if within the error circle
        if self.distance < self.err_circle:
            angular = 0.0
        elif self.steering_mode == 'bang_bang':
            angular = bang_bang_steer(self.bearing, self.rot_speed, self.low_rot_speed)
        else:
            angular = proportional_steer(self.bearing, self.odom.twist.twist.angular.z,
                                         self.heading_kp, self.heading_kd, self.rot_speed)

        # set linear speed, slow down on approach
        if self.distance < downramp:
            speed = self.speed * (self.distance / downramp)
            if speed < self.low_speed:
                speed = self.low_speed
            if speed > self.speed:
                speed = self.speed
        else:
            speed = self.speed

        self.get_logger().debug('navigate_target() set speed to linear: {:.02f} angular: {:.02f}'.format(
            speed, angular))
        self.send_move_cmd(self.slew_vel(speed), self.slew_rot(angular))
        return False

    def target_vector(self, target_x, target_y, distance):
        self.get_logger().debug('Entered target_vector({}, {}, {})'.format(
            target_x, target_y, distance))
        last_distance = distance
        x_dist = target_x - self.map.pose.position.x
        y_dist = target_y - self.map.pose.position.y
        distance = sqrt(pow(x_dist, 2) + pow(y_dist, 2))

        # compute heading from /map
        euler_angles = self.euler_from_quaternion(self.map.pose.orientation)
        heading = self.normalize(euler_angles[2])

        # get heading from /odom
        euler_angles = self.euler_from_quaternion(self.odom.pose.pose.orientation)
        compass_heading = self.normalize(euler_angles[2])
        heading2compass_offset = heading - compass_heading

        # learn the map-odom offset and pick the heading used for steering
        now = self.get_clock().now().nanoseconds * 1e-9
        self.estimator.update(heading, compass_heading, self.odom.twist.twist.linear.x,
                              self.odom.twist.twist.angular.z, now)
        fused_heading = self.estimator.heading(compass_heading, heading)
        steer_heading = fused_heading if self.heading_source == 'odom_fused' else heading

        # from dpa page: target_angle = (90 - (atan2(yd,xd)*(180/PI))) - (heading*(180/PI));
        bearing = atan2(y_dist, x_dist) - steer_heading
        bearing_normalized = self.normalize(bearing)
        at_target = self.target_acquired(distance, last_distance)

        # publish debug data
        self.get_logger().debug(
            'target_vector: distance: {:.02f} heading: {:.02f} bearing: {:.02f} normalized bearing: {:.02f}'.format(
            distance, heading, bearing, bearing_normalized))
        self.debug_msg.target_x = target_x
        self.debug_msg.target_y = target_y
        self.debug_msg.at_target = at_target
        self.debug_msg.stopping = self.stopping
        self.debug_msg.x_distance = x_dist
        self.debug_msg.y_distance = y_dist
        self.debug_msg.distance = distance
        self.debug_msg.bearing = bearing
        self.debug_msg.bearing_normalized = bearing_normalized
        self.debug_msg.heading = heading
        self.debug_msg.compass_heading = compass_heading
        self.debug_msg.heading2compass_offset = heading2compass_offset
        self.debug_msg.robot_x = self.map.pose.position.x
        self.debug_msg.robot_y = self.map.pose.position.y
        self.debug_msg.fused_heading = fused_heading
        self.debug_msg.heading_offset = self.estimator.offset
        self.debug_msg.offset_valid = self.estimator.valid
        self.debug_msg.commanded_angular = self.commandedAngular   # last command sent
        self.debug_pub.publish(self.debug_msg)


        return at_target, distance, bearing_normalized

    def target_acquired(self, distance, last_distance):
        self.get_logger().debug('Entered target_acquired({}, {}'.format(distance, last_distance))
        if (distance < self.err_circle and distance > last_distance): 
            return True
        else:
            return False

    def get_feedback(self):
        target_x, target_y = self.target_list[self.current_target].get_xy()
        text_feedback = 'Driving to {} {}, progress %: '.format(
            target_x, target_y)
        progress_feedback = ((self.initial_distance - self.distance) / self.initial_distance) * 100
        return text_feedback, progress_feedback

    def finish_cb(self):
        results = [self.distance]
        return results

def main():
    rclpy.init()
    nh = DriveWaypoints()

    try:
        # Use a MultiThreadedExecutor to enable processing goals concurrently
        executor = MultiThreadedExecutor()
        rclpy.spin(nh, executor=executor)
    except KeyboardInterrupt:
        print("Shutting down after KeyboardInterrupt")

if __name__ == '__main__':
    main()
