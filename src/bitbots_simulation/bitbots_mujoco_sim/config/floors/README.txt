Floor surface profiles for ball-pitch contact in MuJoCo.

Each `<name>.yaml` file in this directory defines a floor preset selected via
`field.floor` in `bitbots_parameter_blackboard` or the `floor.name` ROS
parameter on `sim_interface`.

Rolling friction parameters are calibrated against empirical ball-rolling
measurements in the `measure_ball_floor` repository using the hollow KidSize
ball model defined in `xml/kid_field.xml`.

Each preset configures the `pitch_ball` contact pair in MuJoCo:
  - sliding_friction: tangential sliding friction coefficient (dimensionless)
  - torsional_friction: spin friction coefficient around the contact normal (m)
  - rolling_friction: rolling friction coefficient around tangent axes (m)
  - solref: contact solver reference [stiffness/timeconst, damping/dampratio]
  - solimp: contact solver impedance [dmin, dmax, width, midpoint, power]
