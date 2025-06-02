=====================
Overview
=====================

提供機能
---------
* collision_environment_node
  * 干渉チェックや軌道計画で必要とされる3次元の環境情報を管理する
  * 管理している3次元の環境情報を提供する
  * 管理している3次元の環境情報を可視化する
* attached_object_publisher
  * 把持物情報を管理する
  * 把持の前後で3次元の環境情報を更新する
  * 管理している把持物情報を提供する
  * 管理している把持物情報を可視化する


=============================
collision_environment_node
=============================

ROS Interface
++++++++++++++

Subscribed Topics
^^^^^^^^^^^^^^^^^
- **~/collision_object** (:ros:msg:`moveit_msgs/msg/CollisionObject`) 干渉検出が行われる物体

Published Topics
^^^^^^^^^^^^^^^^
- **~/environment** (:ros:msg:`moveit_msgs/msg/PlanningSceneWorld`) 3次元環境情報
- **~/transformed_environment** (:ros:msg:`moveit_msgs/msg/PlanningSceneWorld`) パラメータorigin_frame_id基準の３次元環境情報
- **~/marker_array** (:ros:msg:`visualization_msgs/msg/MarkerArray`) 干渉検出が行われる物体の可視化

Parameter
^^^^^^^^^
- **publish_rate** (double: 10.0) ~/environment, ~/transformed_environment, ~/marker_arrayの発行周期[Hz]

Dynamic Parameter
^^^^^^^^^
- **origin_frame_id** (string: "") ~/transformed_environmentの基準フレーム，空文字列の場合，~/transformed_environmentは発行されない

How to use
++++++++++

ノードの起動
-----------------------------------
以下のコマンドを実行します．

.. code-block:: bash

   $ ros2 run tmc_collision_environment collision_environment_node

障害物情報の追加/削除
-----------------------------------
**collision_environment_server/collision_object**トピックを発行してください．

静的な物体の追加に便利なpython関数群がtmc_collision_environment.collision_object_factoryとtmc_collision_environment.collision_object_registerに準備されています．
使用例は，examples/add_static_collision_object.pyを参照ください．

環境情報の取得
-----------------------------------
**collision_environment_server/environment**トピックを購読してください．

パラメータ **origin_frame_id**に値を入れると， **origin_frame_id**基準の環境情報が **collision_environment_server/transformed_environment**で発行されます．
座標変換に時間がかかる場合，環境情報の発行周期が遅くなりますので，注意してください．

.. code-block:: bash

   $ ros2 param set /collision_environment_server origin_frame_id odom


=============================
attached_object_publisher
=============================

ROS Interface
++++++++++++++

Subscribed Topics
^^^^^^^^^^^^^^^^^
- **collision_environment_server/environment** (:ros:msg:`moveit_msgs/msg/PlanningSceneWorld`) 3次元環境情報
- **~/attaching_object_info** (:ros:msg:`moveit_msgs/msg/AttachedCollisionObject`) 追加/削除したい把持物情報
- **~/attaching_object_name** (:ros:msg:`std_msgs/msg/String`) 3次元環境にある把持対象の物体名
- **~/releasing_object_name** (:ros:msg:`std_msgs/msg/String`) 把持解除対象の物体名

Published Topics
^^^^^^^^^^^^^^^^
- **collision_environment_server/collision_object** (:ros:msg:`moveit_msgs/msg/CollisionObject`) 干渉検出が行われる物体
- **~/attached_object** (:ros:msg:`moveit_msgs/msg/RobotState`) 把持物情報
- **~/marker_array** (:ros:msg:`visualization_msgs/msg/MarkerArray`) 把持物の可視化

Parameter
^^^^^^^^^
- **publish_rate** (double: 10.0) ~/attached_object, ~/marker_arrayの発行周期[Hz]
- **grasping_frame_id** (string) 把持を行うフレーム
- **releasing_frame_id** (string: odom) 解除時に物体を配置するフレーム

How to use
++++++++++

ノードの起動
-----------------------------------
把持を行うエンドエフェクタ毎にノードを起動してください．エンドエフェクタのフレーム名をパラメータで指定します．

.. code-block:: bash

   $ ros2 run tmc_collision_environment attached_object_publisher --ros-args -p grasping_frame_id:=hand_palm_link

把持物の追加/更新
-----------------------------------
3次元環境に含まれる物体の場合， **attached_object_publisher/attaching_object_name**トピックで物体名を発行してください．
現在のTFに基づいて，把持物情報を設定し，3次元環境から物体を削除します．

新しい物体を追加する場合， **attached_object_publisher/attaching_object_info**トピックで把持物の情報を発行してください．
object.operationがADDの場合，把持物が追加/更新されます．

把持の解除
-----------------------------------
**attached_object_publisher/releasing_object_name**トピックで解除対象の物体名を発行してください．

すべての把持物を解除したい場合， **attached_object_publisher/attaching_object_info**へ
object.operationをREMOVE, object.idを空のトピックを発行してください．

解除時には，解除時の物体位置/姿勢， **releasing_frame_id**基準の物体を3次元環境へ追加します．


環境情報の取得
-----------------------------------
**attached_object_publisher/attached_object**トピックを購読してください．
