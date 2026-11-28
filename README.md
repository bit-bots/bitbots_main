# Bit-Bots Software Stack

[![Build & Test](https://github.com/bit-bots/bitbots_main/actions/workflows/ci.yml/badge.svg)](https://github.com/bit-bots/bitbots_main/actions/workflows/ci.yml)
[![Code style checks](https://github.com/bit-bots/bitbots_main/actions/workflows/pre-commit.yml/badge.svg)](https://github.com/bit-bots/bitbots_main/actions/workflows/pre-commit.yml)

This git repository contains all RoboCup-related code and documentation from the Hamburg Bit-Bots team.
The code is written in Rust and Python on top of [`bitbots_core`](src/bitbots_core/README.md), our own runtime
(zenoh, protobuf messages, Python bindings), which replaced ROS 2. The packages that are not ported yet are
available at the tag `ros2-migration-basis`, see [docs/migration.md](docs/migration.md).

<p align="center">
  <img width="30%" src="logo.png" alt="Bit-Bots Logo" />
</p>

## Installation

The workspace is managed using the [pixi](https://pixi.sh) package manager. This allows us to have reproducible builds and easy user space dependency management similar to tools like `uv` or `cargo`. This also means that no superuser privileges are required to install or run the code.

Run the following command inside this repository to build the workspace.
All dependencies will be installed automatically.
Make sure you have [pixi](https://pixi.sh) installed.
A few optional proprietary dependencies will be needed for full functionality, see the documentation for details.

``` shell
pixi run build
```

## Using the workspace

To activate the workspace run the following command in the terminal you want to use:

``` shell
pixi shell
```

alternatively, you can run individual commands inside the workspace without activating the shell:

``` shell
pixi run <command>
```

To build the workspace, run the following command in the terminal:

``` shell
pixi run build
```

To see some predefined tasks / commands, run

``` shell
pixi task list
```

To try the simulation with the motion stack, start it together with the 3D visualization and drive the robot with
the keyboard (in a second terminal):

``` shell
pixi run router &
pixi run sim viz:=true
pixi run python src/bitbots_misc/bitbots_teleop/scripts/teleop_keyboard.py
```

The web based introspection (data flow, topics, parameters, services, logs and the embedded visualization) runs
with `pixi run web` on http://localhost:8090.

## Deploy to robots

To deploy the software to a robot, run

``` shell
pixi run deploy
```

For more information on the deployment tooling, see [this documentation](scripts/README.md).

## Run auto formatting

To format all code in the repository, run

``` shell
pixi run format
```

## More documentation

Our documentation is hosted on [docs.bit-bots.de](https://docs.bit-bots.de/).
