# Repository guidance

Follow the [Lucid Conduct naming conventions](../robot_runtime/docs/naming-conventions.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/naming-conventions.md)) when introducing or reviewing names.

Use the [code structure and control flow guide](../robot_runtime/docs/code-structure-and-control-flow.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/code-structure-and-control-flow.md)) when organizing implementation code.
Use the [interface ownership and behavioral contracts guide](../robot_runtime/docs/interface-ownership-and-behavioral-contracts.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/interface-ownership-and-behavioral-contracts.md)) when defining or changing a public interface.
Follow the [tests and verification guide](../robot_runtime/docs/tests-and-verification.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/tests-and-verification.md)) when choosing checks, maintaining tests, or retaining verification evidence.
Follow the [ROS 2 node repository guide](../robot_runtime/docs/ros-node-repositories.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/ros-node-repositories.md)) when adding or changing a ROS node, launch file, or ROS parameter file.

Firmware owns actuator authority, board and PWM behavior, and the RCPv1 wire contract. Read README.md, docs/design.md and docs/rcpv1.md for the active contracts. Keep the codec and literal fixtures synchronized with rc_car_interface when making a coordinated protocol change.

Follow the shared [repository setup and release guide](../robot_runtime/docs/repository-setup-and-releases.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/repository-setup-and-releases.md)) for branching, integration and releases.

Run the [native suite](README.md#tests) and [build both Waveshare targets](README.md#build) for changes to shared firmware, wire behavior or build settings. Distinguish build and simulation evidence from physical acceptance. Hardware tests require an identified vehicle, board, profile, harness and procedure.
