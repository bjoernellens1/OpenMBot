#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace openmbot
{
namespace
{
// Command cadence and timeout match firmware/core/drivers/shield_motor.h.
constexpr double kCommandPeriod = 0.020;
constexpr double kCommandExpiry = 0.150;
constexpr double kControlPeriod = 0.005;
constexpr double kTelemetryPeriod = 0.010;
constexpr double kToRadiansPerSecond = 0.10471975511965977;
constexpr double kSpeedLimit = 250 * kToRadiansPerSecond;
constexpr double kFreeSpeed = 265 * kToRadiansPerSecond;
constexpr double kUnset = std::numeric_limits<double>::quiet_NaN();
constexpr double kNever = -std::numeric_limits<double>::infinity();

struct Wheel
{
  gz::sim::Joint joint{gz::sim::kNullEntity};
  gz::transport::Node::Publisher publisher;
  std::atomic<double> incoming{kUnset};
  std::atomic<double> incomingDuty{kUnset};
  bool pendingDutyMode = false;
  bool dutyMode = false;
  double pending = 0;
  double target = 0;
  double receivedAt = kNever;
  double appliedAt = kNever;
  double integral = 0;
  double speed = 0;
  double torque = 0;
  double appliedTorque = 0;
  std::vector<double> force{0.0};

  void Reset()
  {
    incoming.store(kUnset);
    incomingDuty.store(kUnset);
    pendingDutyMode = dutyMode = false;
    pending = target = integral = speed = torque = appliedTorque = 0;
    receivedAt = appliedAt = kNever;
  }

  void AcceptCommand(double now)
  {
    const double receivedSpeed = incoming.exchange(kUnset, std::memory_order_relaxed);
    const double receivedDuty = incomingDuty.exchange(kUnset, std::memory_order_relaxed);
    if (std::isfinite(receivedDuty))
    {
      pending = receivedDuty;
      pendingDutyMode = true;
      receivedAt = now;
    }
    else if (std::isfinite(receivedSpeed))
    {
      pending = receivedSpeed;
      pendingDutyMode = false;
      receivedAt = now;
    }
    if (now - receivedAt >= kCommandExpiry - 1e-9)
    {
      target = 0;
    }
    else if ((pending != target || pendingDutyMode != dutyMode)
             && (pending == 0 || now - appliedAt >= kCommandPeriod - 1e-9))
    {
      target = pending;
      dutyMode = pendingDutyMode;
      if (dutyMode)
        integral = 0;
      appliedAt = now;
    }
  }

  void Update(double measured, double dt, double kp, double ki, double kd, double driveLimit, double brakeLimit)
  {
    const double previousSpeed = speed;
    speed += -std::expm1(-dt / 0.012) * (measured - speed);
    double desired;
    if (target == 0)
    {
      integral = 0;
      torque = 0;
      return;
    }
    else if (dutyMode)
    {
      // Direct DC-motor raw-duty torque (no velocity PID / zero integral windup).
      integral = 0;
      const double raw = target * driveLimit - (driveLimit / kFreeSpeed) * speed;
      const double limit = raw * speed < 0 ? brakeLimit : driveLimit;
      desired = std::clamp(raw, -limit, limit);
    }
    else
    {
      const double error = target - speed;
      const double candidate = integral + ki * error * dt;
      const double raw = kp * error + candidate - kd * (speed - previousSpeed) / dt;
      // Back EMF reduces available drive torque as the wheel gets faster.
      const double directionSpeed = std::copysign(1.0, raw) * speed;
      const double limit = directionSpeed < 0 ?
          brakeLimit : driveLimit * std::max(0.0, 1.0 - directionSpeed / kFreeSpeed);
      desired = std::clamp(raw, -limit, limit);
      if (raw == desired || (raw - desired) * error < 0)
        integral = candidate;
    }
    torque += -std::expm1(-dt / 0.014) * (desired - torque);
  }
};
}  // namespace

class WheelDrive final : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate,
                         public gz::sim::ISystemReset
{
  public: void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
      gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
  {
    const gz::sim::Model model(entity);
    kp = sdf->Get<double>("kp");
    ki = sdf->Get<double>("ki");
    kd = sdf->Get<double>("kd");
    driveLimit = sdf->Get<double>("drive_torque");
    brakeLimit = sdf->Get<double>("brake_torque");
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd)
        || !std::isfinite(driveLimit) || !std::isfinite(brakeLimit)
        || kp <= 0 || ki < 0 || kd < 0 || driveLimit <= 0 || brakeLimit <= 0)
    {
      gzerr << "OpenMBot wheel drive has invalid gains or torque limits\n";
      return;
    }
    const std::array<std::string, 2> names{"left", "right"};
    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
      auto &wheel = wheels[i];
      wheel.joint = gz::sim::Joint(model.JointByName(ecm, names[i] + "_wheel_joint"));
      if (!wheel.joint.Valid(ecm))
      {
        gzerr << "OpenMBot wheel drive could not find " << names[i] << "_wheel_joint\n";
        return;
      }
      wheel.joint.EnableVelocityCheck(ecm, true);
      const std::string prefix = "/openmbot/" + names[i];
      wheel.publisher = node.Advertise<gz::msgs::Double_V>(prefix + "/motor");
      if (!node.Subscribe<gz::msgs::Double>(prefix + "/cmd_rad_s",
          [motor = &wheel](const gz::msgs::Double &msg)
          {
            if (std::isfinite(msg.data()))
              motor->incoming.store(std::clamp(msg.data(), -kSpeedLimit, kSpeedLimit),
                                   std::memory_order_relaxed);
          }))
      {
        gzerr << "OpenMBot wheel drive could not subscribe to " << prefix << "/cmd_rad_s\n";
        return;
      }
      if (!node.Subscribe<gz::msgs::Double>(prefix + "/cmd_duty",
          [motor = &wheel](const gz::msgs::Double &msg)
          {
            if (std::isfinite(msg.data()))
              motor->incomingDuty.store(std::clamp(msg.data(), -1.0, 1.0),
                                        std::memory_order_relaxed);
          }))
      {
        gzerr << "OpenMBot wheel drive could not subscribe to " << prefix << "/cmd_duty\n";
        return;
      }
    }
    configured = true;
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
  {
    if (!configured || info.paused)
      return;
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (!std::isfinite(lastControl))
      lastControl = now - kControlPeriod;
    const double dt = now - lastControl;
    if (dt >= kControlPeriod - 1e-9)
    {
      lastControl = now;
      for (auto &wheel : wheels)
      {
        wheel.AcceptCommand(now);
        const auto speed = wheel.joint.Velocity(ecm);
        if (speed && !speed->empty())
          wheel.Update((*speed)[0], dt, kp, ki, kd, driveLimit, brakeLimit);
      }
    }
    for (auto &wheel : wheels)
    {
      wheel.appliedTorque = wheel.torque;
      if (wheel.target == 0)
      {
        // A shorted DC motor is dissipative at every physics step. Applying the
        // PID's delayed speed estimate here can back-drive an unloaded wheel.
        const auto speed = wheel.joint.Velocity(ecm);
        wheel.appliedTorque = speed && !speed->empty() ?
            std::clamp(-0.008 * (*speed)[0], -brakeLimit, brakeLimit) : 0.0;
      }
      wheel.force[0] = wheel.appliedTorque;
      wheel.joint.SetForce(ecm, wheel.force);
    }

    if (now - lastReport >= kTelemetryPeriod - 1e-9)
    {
      lastReport = now;
      for (auto &wheel : wheels)
      {
        if (!wheel.publisher.HasConnections())
          continue;
        gz::msgs::Double_V state;
        for (double value : {now, wheel.target, wheel.speed, wheel.appliedTorque})
          state.add_data(value);
        wheel.publisher.Publish(state);
      }
    }
  }

  public: void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    lastControl = lastReport = kNever;
    for (auto &wheel : wheels)
      wheel.Reset();
  }

  private: std::array<Wheel, 2> wheels;
  private: gz::transport::Node node;
  private: double kp = 0;
  private: double ki = 0;
  private: double kd = 0;
  private: double driveLimit = 0;
  private: double brakeLimit = 0;
  private: double lastControl = kNever;
  private: double lastReport = kNever;
  private: bool configured = false;
};
}  // namespace openmbot

GZ_ADD_PLUGIN(openmbot::WheelDrive, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
