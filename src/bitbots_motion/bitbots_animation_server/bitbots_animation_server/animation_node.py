#!/usr/bin/env python3
import json
import sys
import traceback
from dataclasses import dataclass

import numpy as np
from bitbots_core.msgs.bitbots_msgs import AddAnimation, JointCommand, PlayAnimation
from bitbots_core.msgs.bitbots_msgs import Animation as AnimationMsg
from bitbots_core.msgs.sensor_msgs import Imu, JointState
from bitbots_core.msgs.std_msgs import Header
from bitbots_core.msgs.std_srvs import SetBool
from bitbots_utils.transforms import quat2fused
from simpleeval import simple_eval

from bitbots_animation_server.animation import Animation, parse
from bitbots_animation_server.resource_manager import ResourceManager
from bitbots_animation_server.spline_animator import SplineAnimator
from bitbots_core import GoalHandle, Node, param

# A hashable definition for the id of the goals
UUID = int


@dataclass
class AnimationParams:
    robot_type: str = param("piplus", "Robot type, selects the <robot_type>_animations package", read_only=True)


class AnimationNode(Node):
    """This node provides an action server for playing animations."""

    def __init__(self):
        """Starts a simple action server and waits for requests."""
        # Callbacks are single threaded like the former events executor; goals run on their own threads
        super().__init__("animation_server", mode="single")
        self.log.debug("Starting Animation Server")

        self.current_joint_states: JointState | None = None
        self.imu_data: Imu | None = None
        self.current_animation = None
        self.animation_cache: dict[str, Animation] = {}
        self.running_goals: set[UUID] = set()
        self.goals_to_abort: set[UUID] = set()

        # Get robot type and create resource manager
        self.config = self.params(AnimationParams).value
        self.resource_manager = ResourceManager(self.config.robot_type)

        # Load all animations into memory
        all_animations = self.resource_manager.find_all_animations_by_name(self)
        for animation_name, animation_file in all_animations.items():
            try:
                with open(animation_file) as fp:
                    self.animation_cache[animation_name] = parse(json.load(fp))
            except OSError:
                self.log.error(f"Animation '{animation_name}' could not be loaded")
            except ValueError:
                self.log.error(
                    f"Animation '{animation_name}' had a ValueError. "
                    "Probably there is a syntax error in the animation file. "
                    "See traceback"
                )
                traceback.print_exc()

        # Subscribers
        self.subscribe("joint_states", JointState, self.update_current_pose, 1)
        self.subscribe("imu/data", Imu, self.imu_callback, 1)

        # Service clients
        self.hcm_animation_mode = self.client("play_animation_mode", SetBool)

        # Publisher for sending joint states to the HCM
        self.hcm_publisher = self.publisher("animation", AnimationMsg, 1)

        # Action server for playing animations
        self._action_server = self.action_server(
            "animation", PlayAnimation, self.execute_cb, goal_callback=self.goal_cb
        )

        # Service to temporarily add an animation to the cache
        self.add_animation_service = self.service(
            "add_temporary_animation", AddAnimation, lambda req: self.add_animation(req, AddAnimation.Response())
        )

    def goal_cb(self, request: PlayAnimation.Goal) -> bool:
        """This checks whether the goal is acceptable."""

        # Check if we know the animation
        if request.animation not in self.animation_cache:
            self.log.error(f"Animation '{request.animation}' not found")
            return False

        # Check if another animation is currently running
        if len(self.running_goals):
            if request.hcm:
                self.log.warn("Another animation is currently running, but it is from the HCM. Aborting the old one...")
                # Cancel the running goals
                self.goals_to_abort = self.goals_to_abort | self.running_goals
            else:
                self.log.error("Another animation is currently running. Rejecting...")
                return False

        # Check if bounds are valid
        if request.bounds:
            # Get the length of the animation
            animation_length = len(self.animation_cache[request.animation].keyframes)
            # Check if the bounds are valid
            if request.start < 0 or request.start >= animation_length:
                self.log.error(f"Start index {request.start} out of bounds for animation '{request.animation}'")
                return False
            if request.end < 0 or request.end > animation_length:
                self.log.error(f"End index {request.end} out of bounds for animation '{request.animation}'")
                return False
            if request.start >= request.end:
                self.log.error(f"Start index {request.start} must be smaller than end index {request.end}")
                return False

        # Everything is fine we are good to go
        return True

    async def execute_cb(self, goal: GoalHandle) -> PlayAnimation.Result:
        """This is called, when the action should be executed."""

        # Convert goal id uuid to hashable tuple (custom UUID type)
        goal_id: UUID = goal.id

        # Store the that the animation is running / the goal is active
        self.running_goals.add(goal_id)

        # Define a function to finish the action and return the resource
        def finish(successful: bool) -> PlayAnimation.Result:
            """This is called when the action is finished."""
            # Remove references to the goal
            self.running_goals.remove(goal_id)
            self.goals_to_abort.discard(goal_id)  # We use discard here, because the goal might not be in the set
            # Set the goal as succeeded or aborted
            if successful:
                goal.succeed()
            else:
                goal.abort()
            # Create the appropriate result object
            return PlayAnimation.Result(successful=successful)

        # Set type for request
        request: PlayAnimation.Goal = goal.request

        self.current_animation = request.animation

        # publish info to the console for the user
        self.log.info(f"Request to play animation {self.current_animation}")

        # If the request is not from the HCM we might need to wait for the HCM to be controllable
        if not request.hcm:
            # Wait for HCM to be up and running
            if not self.hcm_animation_mode.wait_for_service(timeout=5.0):
                self.log.error("HCM not available. Aborting animation...")
                return finish(successful=False)

            # Send request to make the HCM to go into animation play mode
            num_tries = 0
            while self.ok() and (not (await self.hcm_animation_mode.call_async(SetBool.Request(data=True))).success):  # type: ignore[union-attr]
                if num_tries >= 10:
                    self.log.error("Failed to request HCM to go into animation play mode")
                    return finish(successful=False)
                num_tries += 1
                await self.clock.asleep(0.1)

        # Make sure we have our current joint states
        while self.ok() and self.current_joint_states is None:
            await self.clock.asleep(0.1)

        # Create splines
        animator = SplineAnimator(
            self.animation_cache[self.current_animation], self.current_joint_states, self.log, self.clock
        )

        # Flag that determines that we have send something once
        once = False

        # Loop to play the animation
        while self.ok() and animator and goal_id not in self.goals_to_abort:
            try:
                last_time = self.now()

                # if we're here we want to play the next keyframe, cause there is no other goal
                # compute next pose
                t = self.now().nanoseconds / 1e9 - animator.get_start_time()  # time since start of animation
                # Start later if we have set bounds and only play the part of the animation
                if request.bounds and request.start > 0:
                    t += animator.get_keyframe_times()[request.start]

                # Get the robot pose at the current time from the spline interpolator
                pose = animator.get_positions_rad(t)

                # Apply stabilizations
                for joint, stabilization_function in animator.get_stabilization_functions(t).items():
                    # Check if we have the necessary data
                    if self.imu_data is None:
                        self.log.warn("IMU data is not available. Skipping stabilization.")
                        continue
                    # Convert quaternion to fused angles for better usability
                    imu_fused_angles = quat2fused(
                        [
                            self.imu_data.orientation.w,
                            self.imu_data.orientation.x,
                            self.imu_data.orientation.y,
                            self.imu_data.orientation.z,
                        ],
                        order="wxyz",
                    )

                    # Evaluate the stabilization function
                    try:
                        pose[joint] = simple_eval(
                            stabilization_function,
                            names={
                                "position": pose[joint],
                                "time": t,
                                "pi": np.pi,
                                "imu": {
                                    "angular_velocity": {
                                        "x": self.imu_data.angular_velocity.x,
                                        "y": self.imu_data.angular_velocity.y,
                                        "z": self.imu_data.angular_velocity.z,
                                    },
                                    "linear_acceleration": {
                                        "x": self.imu_data.linear_acceleration.x,
                                        "y": self.imu_data.linear_acceleration.y,
                                        "z": self.imu_data.linear_acceleration.z,
                                    },
                                    "fused_angles": {
                                        "roll": imu_fused_angles[0],
                                        "pitch": imu_fused_angles[1],
                                        "yaw": imu_fused_angles[2],
                                        "hemi": imu_fused_angles[3],
                                    },
                                },
                            },
                            functions={
                                "abs": abs,
                                "sin": np.sin,
                                "cos": np.cos,
                                "tan": np.tan,
                                "atan": np.arctan,
                            },
                        )
                    except simple_eval.InvalidExpression as e:
                        self.log.error(
                            f"Stabilization function for joint {joint} is invalid. Skipping stabilization. Reason: {e}"
                        )
                        continue

                # Finish if spline ends or we reaches the explicitly defined premature end
                if pose is None or (request.bounds and once and t > animator.get_keyframe_times()[request.end - 1]):
                    # Animation is finished, tell it to the hcm (except if it is from the hcm)
                    if not request.hcm:
                        hcm_result: SetBool.Response = await self.hcm_animation_mode.call_async(
                            SetBool.Request(data=False)
                        )
                        if not hcm_result.success:
                            self.log.error(f"Failed to finish animation on HCM. Reason: {hcm_result.message}")

                    # We give a positive result
                    goal.publish_feedback(PlayAnimation.Feedback(percent_done=100))
                    return finish(successful=True)

                self.send_animation(from_hcm=request.hcm, pose=pose, torque=animator.get_torque(t))

                perc_done = int(
                    ((self.now().nanoseconds / 1e9 - animator.get_start_time()) / animator.get_duration()) * 100
                )
                perc_done = max(0, min(perc_done, 100))

                goal.publish_feedback(PlayAnimation.Feedback(percent_done=perc_done))

                once = True

                execution_duration = (self.now() - last_time).nanoseconds / 1e9

                await self.clock.asleep(execution_duration + 0.02)  # Wait for the next iteration

            except (ExternalShutdownException, KeyboardInterrupt):
                sys.exit(0)
        return finish(successful=False)

    def update_current_pose(self, msg: JointState) -> None:
        """Gets the current motor positions and updates the representing pose accordingly."""
        self.current_joint_states = msg

    def imu_callback(self, msg: Imu) -> None:
        """Callback for the IMU data."""
        self.imu_data = msg

    def send_animation(self, from_hcm: bool, pose: dict[str, float], torque: dict[str, float] | None = None) -> None:
        """Sends an animation to the hcm"""
        self.hcm_publisher.publish(
            AnimationMsg(
                from_hcm=from_hcm,
                joint_command=JointCommand(
                    header=Header(
                        stamp=self.now().to_msg(),
                    ),
                    joint_names=pose.keys(),
                    positions=pose.values(),
                    velocities=[-1.0] * len(pose),
                    accelerations=[-1.0] * len(pose),
                    max_torques=[np.clip((torque[joint]), 0.0, 1.0) for joint in pose.keys()]  # type: ignore[index]
                    if torque and False
                    else [-1.0] * len(pose),  # fmt: skip
                ),
            )
        )

    def add_animation(self, request: AddAnimation.Request, response: AddAnimation.Response) -> AddAnimation.Response:
        """
        Adds an animation to the cache (non persistent).
        This is useful if e.g. the recording GUI wants to play an uncommitted animation.
        """
        try:
            # Parse the animation
            new_animation = parse(json.loads(request.json))
            # Get the name of the animation and add it to the cache
            self.animation_cache[new_animation.name] = new_animation
        except ValueError:
            self.log.error(
                "Animation provided by service call had a ValueError. "
                "Probably there is a syntax error in the animation file. "
                "See traceback"
            )
            traceback.print_exc()
        return response


def main():
    node = AnimationNode()
    node.spin()


if __name__ == "__main__":
    main()
