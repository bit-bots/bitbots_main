from bitbots_blackboard.capsules.animation_capsule import AnimationCapsule
from bitbots_blackboard.capsules.costmap_capsule import CostmapCapsule
from bitbots_blackboard.capsules.game_status_capsule import GameStatusCapsule
from bitbots_blackboard.capsules.kick_capsule import KickCapsule
from bitbots_blackboard.capsules.misc_capsule import MiscCapsule
from bitbots_blackboard.capsules.pathfinding_capsule import PathfindingCapsule
from bitbots_blackboard.capsules.positioning_capsule import PositioningCapsule
from bitbots_blackboard.capsules.team_data_capsule import TeamDataCapsule
from bitbots_blackboard.capsules.world_model_capsule import WorldModelCapsule
from bitbots_core import Node, TfBuffer


class BodyBlackboard:
    def __init__(self, node: Node, tf_buffer: TfBuffer):
        # References
        self.node = node
        self.tf_buffer = tf_buffer

        # Config
        self.config = self.node.get_param("")
        self.base_footprint_frame: str = self.node.get_param("base_footprint_frame")
        self.map_frame: str = self.node.get_param("map_frame")
        self.odom_frame: str = self.node.get_param("odom_frame")
        self.in_sim: bool = self.node.clock.is_sim_time

        # Capsules
        self.misc = MiscCapsule(self.node, self)
        self.gamestate = GameStatusCapsule(self.node, self)
        self.animation = AnimationCapsule(self.node, self)
        self.kick = KickCapsule(self.node, self)
        self.world_model = WorldModelCapsule(self.node, self)
        self.costmap = CostmapCapsule(self.node, self)
        self.pathfinding = PathfindingCapsule(self.node, self)
        self.team_data = TeamDataCapsule(self.node, self)
        self.positioning = PositioningCapsule(self.node, self)

        self.capsules = [
            self.misc,
            self.gamestate,
            self.animation,
            self.kick,
            self.world_model,
            self.costmap,
            self.pathfinding,
            self.team_data,
            self.positioning,
        ]

    def clear_cache(self):
        """Clear the cache of all capsules."""
        for capsule in self.capsules:
            capsule.clear_cache()
