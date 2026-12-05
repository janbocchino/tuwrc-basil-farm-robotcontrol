# Manipulation

This workstream owns the final centimeters near the plant.

`tuwrc_stem_grasp` implements the `/grasp_stem` action and the recorded-target
client. It coordinates plan, open, pre-grasp, approach, close, and optional
retreat, with explicit execution modes and cancellation. Controller success
is reported as `closure_commanded`, not proof that a stem is held.

Add ROS packages for teleoperation, demonstration recording, learned
policies, final approach behavior, and cutting execution here.

Manipulation consumes the shared target information and takes over from Robot
Control & Motion Planning at the pre-cut pose.
