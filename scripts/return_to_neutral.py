#!/usr/bin/env python3
'''
    Force the robot return to neutral pose. DON'T USE THIS ON REAL ROBOT!!! 
    
    This file is based on panda_simulator script "move_robot.py".
    (see https://github.com/justagist/panda_simulator.git)
    
    Licensed under the Apache-2.0 license. See LICENSE file for details.
    Modifications may have been made.

    USAGE: 
        rosrun arm-safety return_to_neutral.py
'''

import threading
import rospy
from sensor_msgs.msg import JointState
from franka_core_msgs.msg import JointCommand, RobotState
import numpy as np
from copy import deepcopy

q_data, v_data = [], []
names = ['panda_joint1','panda_joint2','panda_joint3','panda_joint4',
         'panda_joint5','panda_joint6','panda_joint7']

# [ICRA 2025] Evaluation
neutral_pose = np.array([0, -45, 0, -135, 0, 90, 45]) * (np.pi/180)

# [ICRA 2025] Static obstacles (a cabinet)
# neutral_pose = np.array([90, -40, 0, -140, 0, 100, 45]) * (np.pi/180)

# [ICRA 2025] Dynamic obstacles (a moving ball)
# neutral_pose = np.array([0, 10, 0, -110, 0, 120, 45]) * (np.pi/180)

# [ICRA 2025] Unkown contacts (human push)
# neutral_pose = np.array([-30, 30, 0, -100, 0, 130, -80]) * (np.pi/180)

# Multiple obstacles (3 balls)
# neutral_pose = np.array([-25, 30, 0, -60, 0, 90, -75]) * (np.pi/180)


# Joint state
def callback(msg):
    global q_data , v_data
    temp_q_data, temp_v_data = [], []
    for n in names:
        idx = msg.name.index(n)
        temp_q_data.append(msg.position[idx])
        temp_v_data.append(msg.velocity[idx])

    q_data = deepcopy(temp_q_data)
    v_data = deepcopy(temp_v_data)


# Send position command & Check joint position
def control_thread(rate):
    '''
        Actual control loop. 
    '''
    # Create JointCommand message to publish commands
    pubmsg = JointCommand()
    pubmsg.names = names
    pubmsg.mode = pubmsg.POSITION_MODE

    while not rospy.is_shutdown():

        pubmsg.position = neutral_pose

        pub_joint.publish(pubmsg)

        # print('Joint pos = \n', q_data)

        # Exit if at neutral pose
        if all(abs(neutral_pose[i]-q_data[i]) < 0.01 for i in range(len(q_data))):
            rospy.loginfo('Arrived at neutral pose. Press Ctrl + C to exit.')
            break

        rate.sleep()


def _on_shutdown():
    '''
        Clean shutdown controller thread when rosnode dies.
    '''
    global ctrl_thread, sub_joint, pub_joint
    if ctrl_thread.is_alive():
        ctrl_thread.join()

    sub_joint.unregister()
    pub_joint.unregister()


if __name__ == '__main__':
    
    # Initialize ROS node
    rospy.init_node('test_node')

    # Check controller status
    rospy.wait_for_service('/controller_manager/list_controllers')
    rospy.loginfo('Starting node...')

    # Publish robot command
    pub_joint = rospy.Publisher('/panda_simulator/motion_controller/arm/joint_commands', 
                                JointCommand, queue_size = 1, tcp_nodelay = True)

    # Subscribe to robot joint state
    sub_joint = rospy.Subscriber('/panda_simulator/custom_franka_state_controller/joint_states', 
                                 JointState, callback)

    rospy.loginfo('Not recieved current joint state msg')
    while not rospy.is_shutdown() and len(q_data) != 7:
        continue

    rospy.loginfo('Sending robot to neutral pose...\n')

    publish_rate = 1000

    # Start controller thread
    rospy.on_shutdown(_on_shutdown)
    rate = rospy.Rate(publish_rate)
    ctrl_thread = threading.Thread(target=control_thread, args = [rate])
    ctrl_thread.start()

    rospy.spin()    
