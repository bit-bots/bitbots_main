=================
Joystick Controls
=================

``joy_node`` in ``bitbots_teleop`` maps gamepad inputs from ``joy_linux_node`` to walking commands, RL kicks, head modes / direct head control, animation playback, and the HCM sit signal.

Launching
=========

On the robot, start the required motion and perception stack (without behavior, localization, game controller, path planning, teamcom, audio, or whistle detection):

.. code-block:: bash

    ros2 launch bitbots_bringup joystick_standalone.launch

On the machine connected to the gamepad, start the joystick driver and ``joy_node`` with:

.. code-block:: bash

    ros2 launch bitbots_teleop robot_teleop.launch

You can select the controller profile via the ``type`` launch argument (for example ``type:=xbox`` or ``type:=noname``).
See ``bitbots_teleop/launch/robot_teleop.launch`` for the default profile and ``joy_linux_node`` settings (such as deadzone and autorepeat), and ``bitbots_teleop/config/controller.yaml`` for all button/axis indices, gains, and kick parameters.

Control Overview
================

The mapping below uses Xbox-style button labels (exact button and axis indices are configured per controller profile in ``bitbots_teleop/config/controller.yaml``).

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Input
     - Action
   * - **Left Joystick**
     - Walk forward/backward and sideways (``cmd_vel`` linear ``x`` / ``y``).
   * - **LT / RT** (shoulder triggers)
     - Turn left / turn right (``cmd_vel`` angular ``z``; single-axis turning if ``duo_turn`` is disabled).
   * - **B**
     - **Full stop**: stops walking after the current step, cancels any active ``rl_kick`` goal, and suppresses new kicks/animations while held.
   * - **Right Joystick**
     - Aims the **RL kick** direction relative to the robot (forward/backward = ``+x``/``-x``, left/right = ``+y``/``-y``) and sets kick strength from deflection magnitude. In **direct control** head mode, controls head yaw and pitch (``head_motor_goals``) instead.
   * - **RB**
     - Triggers the **RL kick** (``rl_kick`` action) in the direction and strength set by the right joystick.
   * - **Right Stick Click + D-Pad Left / Right**
     - Cycles backward / forward through the four **head control modes** (see below).
   * - **A + D-Pad Down**
     - Plays the ``sit`` animation (``animation`` action).
   * - **A + D-Pad Up**
     - Plays the ``walkready`` animation (``animation`` action).
   * - **A + D-Pad Left**
     - Plays the ``cheering`` animation (``animation`` action).
   * - **LB + RB + Y**
     - Sends the **HCM sit signal** (calls the ``sit`` service), cancels any active ``rl_kick`` goal, and suppresses kicks/animations.
   * - **Select + Start**
     - Reserved modifier combination for ``scripts/joystick_service.py`` (start/stop combos); suppresses walking, head control, kicks, animations, and HCM sit commands while held.

Walking
=======

- **Left Joystick** controls forward/backward (``linear.x``) and lateral (``linear.y``) velocity.
- **LT / RT** control rotational velocity (``angular.z``).
- Pressing **B** publishes a full-stop command so the robot finishes its current step and stops moving. While held, it also cancels any active RL kick and prevents new kicks or animations from starting.
- Deadzone filtering is handled by ``joy_linux_node`` rather than ``joy_node``.

RL Kick
=======

- Deflect the **Right Joystick** in the desired kick direction relative to the robot and press **RB** to send a goal to the ``rl_kick`` action server.
- Kick strength is scaled linearly with the joystick deflection magnitude between the configured ``min_strength`` and ``max_strength`` bounds in ``bitbots_teleop/config/controller.yaml`` (clamped at full deflection).
- A kick is only sent on a fresh button press (rising edge) and is ignored when:

  - the right joystick is centered (exact zero input),
  - another RL kick is already in flight,
  - the head is in **direct control** mode,
  - **B** (full stop) or **LB + RB + Y** (HCM sit) is pressed, or
  - the ``rl_kick`` action server is not available.

Head Modes and Direct Control
=============================

Hold **Right Stick Click** and press **D-Pad Left** or **D-Pad Right** to cycle (with wrap-around) through four modes:

1. **don't move** *(default on startup)*: Publishes ``HeadMode.DONT_MOVE`` without sending manual ``head_motor_goals``. The right joystick controls RL kick aiming.
2. **search pattern**: Publishes ``HeadMode.SEARCH_FIELD_FEATURES``. RL kick remains enabled.
3. **track ball**: Publishes ``HeadMode.TRACK_BALL``. RL kick remains enabled.
4. **direct control**: Publishes ``HeadMode.DONT_MOVE``, routes the **Right Joystick** to ``head_motor_goals`` (yaw and pitch), and **disables RL kick** while active.

Animations
==========

Hold **A** and press a D-Pad direction to play a keyframe animation via the ``animation`` action server (with ``hcm = False``):

- **A + D-Pad Down**: ``sit``
- **A + D-Pad Up**: ``walkready``
- **A + D-Pad Left**: ``cheering``

Each direction triggers once per press and is ignored while another animation is already running, while full stop or the HCM sit combo is active, or if the ``animation`` action server is unavailable.

HCM Sit Signal
==============

Pressing **LB + RB + Y** together calls the HCM ``sit`` (``std_srvs/srv/Empty``) service once per press, cancels any active ``rl_kick`` goal, and suppresses triggering a kick or animation on that press.

Controller Hardware Notes & Troubleshooting
===========================================

.. warning::

    **Robot turns constantly (Controller Mode / M button)**

    The gamepads can be switched between two operating modes by pressing and holding down the **Mode (M)** button for 3 seconds, which is confirmed by a rumble.
    If the controller is in the wrong mode, the robot will turn constantly. Hold down the **Mode (M)** button for 3 seconds (until it rumbles) to switch to the other mode.

.. note::

    **Left joystick does not control movement (Shift button)**

    The **Shift** button on the controller swaps the functionality of the **Left Joystick** and the **D-Pad**.
    If the left joystick no longer controls walking movement, press the **Shift** button to switch it back.
