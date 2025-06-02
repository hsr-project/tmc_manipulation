Overview
++++++++

提供機能
--------

- ロボットを現在の姿勢から、任意の姿勢に遷移させる。


ROS Interface
++++++++++++++

Nodes
-----

- **safe_pose_changer** 姿勢遷移のノード

Subscribed Topics
^^^^^^^^^^^^^^^^^

- **~/joint_reference** (:ros:msg:`sensor_msgs::msg::JointState`) 目標姿勢

- **joint_states** (:ros:msg:`sensor_msgs::msg::JointState`) 現在の姿勢

Action Client
^^^^^^^^^^^^^^^^

- **<controller_name>/follow_joint_trajectory** (:ros:msg:`control_msgs::action::FollowJointTrajectory`) <controller_name>のコントローラに対する関節軌道

How to use
++++++++++

safe_pose_changerは現状topicのみ、インターフェイスを提供する。

実行は以下：

    ros2 run tmc_safe_pose_changer safe_pose_changer --ros-args --params-file ~/ros2_ws/tmc_safe_pose_changer/config/hsrc_joint_limits.yaml 


トピック版
----------

呼び出しは例えば以下のように行う。


    ros2 topic pub -1 /safe_pose_changer/joint_reference sensor_msgs/msg/JointState "
    name: 
      ['arm_lift_joint', 'arm_flex_joint', 'arm_roll_joint', 'wrist_flex_joint', 'wrist_roll_joint']
    position: 
      [0.2, -0.4, 0, -1.57, 0.0]"

    ros2 topic pub -1 /safe_pose_changer/joint_reference sensor_msgs/msg/JointState "
    name: 
      ['arm_lift_joint', 'head_pan_joint']
    position: 
      [0.2, -0.3]"

Internal
++++++++
