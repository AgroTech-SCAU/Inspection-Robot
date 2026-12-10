#include <cstddef>
#include <memory>

#include <serial_arm/core/joints_ctrller.hpp>

namespace {
constexpr std::size_t axes = 6;
using serial_arm::JointCtrller;
using serial_arm::JointCtrllerErr;
using serial_arm::JointImpedanceMode;
using serial_arm::JointVector;

JointVector vector_from(const double* values)
{
    return {values, values + axes};
}
}  // namespace

extern "C" JointCtrller* inspection_arm_create(
    const double* position, const double* rigid_kp, const double* rigid_kd,
    const double* compliant_kp, const double* compliant_kd)
{
    try {
        auto controller = std::make_unique<JointCtrller>();
        serial_arm::JointCtrllerCfg config;
        config.joints_count = axes;
        config.rigid_gains = {vector_from(rigid_kp), vector_from(rigid_kd)};
        config.compliant_gains = {vector_from(compliant_kp), vector_from(compliant_kd)};
        const JointVector zero(axes, 0.);
        if (!controller->configure(config) ||
            !controller->initialize({vector_from(position), zero, zero})) {
            return nullptr;
        }
        return controller.release();
    } catch (...) {
        return nullptr;
    }
}

extern "C" void inspection_arm_destroy(JointCtrller* controller)
{
    delete controller;
}

extern "C" int inspection_arm_step(
    JointCtrller* controller, bool compliant, double dt, const double* reference,
    const double* position, const double* velocity, const double* effort,
    const double* bias, double* torque)
{
    try {
        const auto mode = compliant ? JointImpedanceMode::COMPLIANT : JointImpedanceMode::RIGID;
        serial_arm::JointCtrllerInput input{
            {vector_from(position), vector_from(velocity), vector_from(effort)},
            vector_from(bias), dt};
        if (controller->get_impedance_mode() != mode) {
            const auto result = controller->set_impedance_mode(mode, input.state);
            if (!result) {
                return static_cast<int>(result.error());
            }
        }
        const auto result = controller->set_cmd(serial_arm::JointPosCmd{vector_from(reference)});
        if (!result) {
            return static_cast<int>(result.error());
        }
        const auto output = controller->update(input);
        if (!output) {
            return static_cast<int>(output.error());
        }
        // Emulate the MIT actuator using the joint-side command produced by Core
        const auto& command = output->cmd;
        for (std::size_t axis = 0; axis < axes; ++axis) {
            torque[axis] = command.tor[axis] + command.kp[axis] * (command.pos[axis] - position[axis])
                + command.kd[axis] * (command.vel[axis] - velocity[axis]);
        }
        return static_cast<int>(JointCtrllerErr::OK);
    } catch (...) {
        return -1;
    }
}
