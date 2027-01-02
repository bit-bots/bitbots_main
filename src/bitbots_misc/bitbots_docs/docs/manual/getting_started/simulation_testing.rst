Testing in Simulation
=====================

Test Motion
-----------

.. code-block:: bash

    ros2 launch bitbots_mujoco_sim simulator.launch
    ros2 launch bitbots_bringup motion_standalone.launch sim:=true

To get a map frame without running the localization, the simulator can publish it in-process from the ground truth pose of the robot.
When paired with the real motion stack, fake localization reads ``motion_odometry`` from the odometry node started by the motion launch file:

.. code-block:: bash

    ros2 launch bitbots_mujoco_sim simulator.launch fake_localization:=true
    ros2 launch bitbots_bringup motion_standalone.launch sim:=true

To control walking of the robot, teleop needs to be startet as well:

.. code-block:: bash

    ros2 run bitbots_teleop teleop_keyboard.py


Test Imu in RViz
----------------

.. code-block:: bash

    ros2 launch bitbots_ros_control rviz_interactive_imu.launch

Test the complete software stack in simulation
----------------------------------------------

- Start simulator_teamplayer *without* game controller (robot will walk in and do its thing):

    .. code-block:: bash

        ros2 launch bitbots_bringup simulator_teamplayer.launch game_controller:=false

- Start simulator_teamplayer *with* game controller (you can control the current game state).
  The automatic referee has to be disabled for this, because it publishes its own game state:

    .. code-block:: bash

        ros2 launch bitbots_bringup simulator_teamplayer.launch autoref:=false
        ros2 run game_controller_hsl sim_gamestate.py

- Start simulator_teamplayer with a *fake localization* (the map frame is computed from the ground truth pose of the simulator instead of running the particle filter):

    .. code-block:: bash

        ros2 launch bitbots_bringup simulator_teamplayer.launch localization:=fake

  The fake localization assumes the robot starts on its own half and orients the map frame accordingly.
  The same arguments can be passed to ``mujoco_simulation.launch.py``, where the fakers run in-process inside the simulator and bridge their outputs into each robot's domain via the Zenoh domain bridge.

- Start the simulation with *segmentation-rendered 2D vision* (runs MuJoCo's built-in segmentation renderer inside ``sim_interface`` to publish pixel-exact occluded 2D ball, robot, and field-line detections without RGB camera transfer or neural-network vision, while keeping IPM and particle-filter localization active):

    .. code-block:: bash

        ros2 launch bitbots_bringup mujoco_simulation.launch.py vision:=segmentation

  Use ``segmentation_scale`` to trade off segmentation render resolution against speed; output bounding boxes and line masks are always scaled to match ``CameraInfo``.

- Start simulator_teamplayer with *fake 3D perception* (skips camera rendering, ``bitbots_vision``, and ``bitbots_ipm`` and publishes 3D ball and robot detections directly from simulator ground truth):

    .. code-block:: bash

        ros2 launch bitbots_bringup simulator_teamplayer.launch vision:=fake_3d localization:=fake

  Because ``vision:=fake_3d`` does not publish field line detections, combine it with ``localization:=fake`` unless testing without line-based localization.
  Pass ``vision:=none`` to disable camera rendering and vision completely.

- Start the simulation with *fake kinematic motion* (replaces the full motion stack, URDF TF publishers, and high-rate articulated physics with an in-process motion faker and a kinematic simulator backend):

    .. code-block:: bash

        # MuJoCo kinematic mode (keeps MuJoCo ball/goal physics and mjviser; auto-picks capsule or visual piplus)
        ros2 launch bitbots_bringup mujoco_simulation.launch.py num_robots:=2:2 motion:=fake vision:=fake_3d localization:=fake

        # Kinematic 3D perception & localization regression (visual piplus without RL motion instability)
        ros2 launch bitbots_bringup mujoco_simulation.launch.py num_robots:=1:1 motion:=fake vision:=real localization:=particle

        # Pure-Python 2D kinematic simulator (no MuJoCo or GPU required; supports uncapped real_time_factor:=0)
        ros2 launch bitbots_bringup mujoco_simulation.launch.py simulator:=2d num_robots:=4:4
