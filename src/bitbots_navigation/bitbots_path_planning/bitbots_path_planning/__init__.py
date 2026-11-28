# Setting up runtime type checking for this package
from beartype.claw import beartype_this_package

from bitbots_core import Node

beartype_this_package()

from bitbots_path_planning.parameters import Params  # noqa: E402


class NodeWithConfig(Node):
    def __init__(self, name: str) -> None:
        # The original ran all callbacks on one events executor
        super().__init__(name, mode="single")
        self.param_listener = self.params(Params)
        self.config: Params = self.param_listener.value
