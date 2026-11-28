import timeit

import soccer_vision_3d_msgs.msg as old

from bitbots_core.msgs import soccer_vision_3d_msgs as new

for name, mod in (("ROS (rclpy)", old), ("bitbots_core", new)):
    r = mod.Robot()
    r.bb.center.position.x = 1.0
    arr = mod.RobotArray()
    [arr.robots.append(mod.Robot()) for _ in range(10)]
    n = 200_000
    # The lambdas run within this iteration, so the late binding of the loop variables is intended
    t_read = timeit.timeit(lambda: r.bb.center.position.x, number=n) / n * 1e9  # noqa: B023
    t_write = timeit.timeit(lambda: setattr(r.bb.center.position, "x", 2.0), number=n) / n * 1e9  # noqa: B023
    t_ctor = timeit.timeit(lambda: mod.Robot(), number=20_000) / 20_000 * 1e9  # noqa: B023
    t_iter = timeit.timeit(lambda: [x for x in arr.robots], number=20_000) / 20_000 * 1e9  # noqa: B023
    print(
        f"{name:14s} read 4-level field {t_read:6.0f} ns | write {t_write:6.0f} ns | construct Robot {t_ctor:7.0f} ns | iterate 10 robots {t_iter:7.0f} ns"
    )
