import threading

from bitbots_utils.perf_timer import configure_output

from bitbots_mujoco_sim.simulation import Simulation


def main():
    configure_output("/tmp/mujoco_perf", "MuJoCo")
    simulation = Simulation()
    # Callbacks run in a background thread, the simulation loop in the main thread
    thread = threading.Thread(target=simulation.spin, daemon=True)
    thread.start()
    simulation.run()
    simulation.shutdown()


if __name__ == "__main__":
    main()
