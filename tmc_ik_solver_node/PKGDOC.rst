=====================
Overview
=====================

提供機能
---------
* 非衝突のIK解を返すサービスを提供する
* 任意のIKをプラグインで実装する


=============================
ik_solver_node
=============================

ROS Interface
++++++++++++++

Service Server
^^^^^^^^^^^^^^
- **~/solve_ik_with_collision** (:ros:srv:`tmc_manipulation_msgs/srv/SolveIkWithCollision`) 非衝突のIK解を返すサービス

Parameter
^^^^^^^^^
- **robot_description** (string) ロボットモデル
- **robot_collision_pair** (string) ロボットの衝突チェック設定
- **ik_plugin_type** (string) IKの実装のプラグイン名

以下のパラメータは， **ik_plugin_type** がIkSolverPluginRobustToBasePositionErrorから派生したIKプラグインのみで使用される．

- **map_convolution_type** (string) 台車位置制御誤差に対するロバスト性の評価手法の指定
  - tmc_ik_solver_node::ManhattanDistanceMapConvolution マンハッタン距離に応じた重みで評価する
  - tmc_ik_solver_node::EuclideanDistanceMapConvolution ユークリッド距離に応じた重みで評価する
- **convolution.ik_base_resolution** (double: 0.05) 台車位置候補グリッドマップのグリッドサイズ[m]  
- **convolution.ik_result_joint_distance_threshold** (double: 1.0) IK解同士が遷移可能とみなすIK解間の距離のしきい値
- **convolution.grid_distance_threhsold** (double or int: 1.0) 重み計算をする距離のしきい値

How to use
++++++++++

hsrb_ik_solver_nodeのexampleを参照してください．
