# GameController Python bindings

This package builds the upstream GameController Python extension and installs it into the workspace Python environment. It makes the `game_controller` module available to simulation packages such as `bitbots_mujoco_sim` without modifying the imported GameController source.

Import the bindings with `from game_controller import ...`. Competition parameters and team configuration files are installed under `share/game_controller_vendor/config`; for example, `config/small_advanced/params.yaml` can be read with `ament_index_python`'s package-share lookup and passed to `CompetitionParams`.

The extension is built from `src/lib/GameController/game_controller_py/Cargo.toml` during the normal colcon build. Rust crate tests are left to the upstream project; this package checks that the installed Python binding can be imported and used to create a controller.
