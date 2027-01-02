import threading

import mujoco
import viser
from bitbots_mujoco_sim.web_viewer import SimulationViewer


def test_step_from_gui_thread_runs_on_viewer_loop_thread():
    model = mujoco.MjModel.from_xml_string("<mujoco><worldbody><geom type='sphere' size='0.1'/></worldbody></mujoco>")
    step_threads: list[threading.Thread] = []
    server = viser.ViserServer(host="127.0.0.1", port=0, verbose=False)
    try:
        viewer = SimulationViewer(
            model,
            mujoco.MjData(model),
            step_fn=lambda _model, _data: step_threads.append(threading.current_thread()),
            render_fn=lambda _scene: None,
            server=server,
        )
        viewer._setup_gui()
        viewer._paused = True

        # mjviser calls the step function from a worker thread when "Step" is clicked.
        clicks = [threading.Thread(target=viewer._step_fn, args=(model, viewer.data)) for _ in range(2)]
        for click in clicks:
            click.start()
        for click in clicks:
            click.join()
        assert step_threads == []

        viewer._tick()
        assert step_threads == [threading.current_thread()] * 2
        viewer._tick()
        assert len(step_threads) == 2
    finally:
        server.stop()
