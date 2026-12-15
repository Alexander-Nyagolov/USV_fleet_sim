/*
 * PowerLimitedThruster - Gazebo Harmonic (gz-sim 8) system for an outboard.
 *
 * Thrust along the propeller link's +x axis (it steers with the outboard):
 *
 *   ahead:   T = u * min(T_bollard_ahead, eta * P_max / max(Va, v_min))
 *   astern:  T = u * T_bollard_astern                       (u < 0)
 *   Va = (1 - wake_fraction) * (link velocity along the thrust axis)
 *
 * u in [-1, 1] arrives on <topic> (gz.msgs.Double), e.g. from the
 * ArduPilotPlugin as a COMMAND control (PWM 1100..1900 -> -1..1).
 * The command is held until the next message (as gz-sim's Thruster does).
 * Optional <timeout> (s, default 0 = off) zeroes it if no message arrives for
 * that long. Leave it off with ArduPilot: the ArduPilotPlugin publishes only
 * when a servo packet arrives, which can be seconds apart after start-up.
 *
 * Optional <ventilation_depth> (m, default 0 = off): thrust is scaled by the
 * propeller's immersion d (depth of the link origin below the water surface),
 *   k = clamp(d / ventilation_depth, 0, 1)
 * so a propeller lifted out on a wave crest ventilates and stops pushing,
 * instead of driving a light hull bow-up into a backflip. The surface is the
 * gz-waves wavefield when present (entity "wavefield"), else the plane z = 0.
 *
 * Why not gz-sim's Thruster: in angular-velocity mode (gz-sim 8.10) it
 * converts commands to thrust with a stale thrust coefficient that starts
 * at 1, which produces runaway forces (see README).
 */
#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#ifdef NOUS_HAVE_GZ_WAVES
#include <Eigen/Core>
#include <gz/waves/Wavefield.hh>
#include <gz/waves/components/Wavefield.hh>
#endif

namespace nous_usv
{
class PowerLimitedThruster
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    gz::sim::Model model(_entity);
    const auto linkName = _sdf->Get<std::string>("link_name", "propeller").first;
    this->link = gz::sim::Link(model.LinkByName(_ecm, linkName));
    if (!this->link.Valid(_ecm))
    {
      gzerr << "PowerLimitedThruster: no link [" << linkName << "]\n";
      return;
    }
    this->link.EnableVelocityChecks(_ecm, true);

    this->powerW = _sdf->Get<double>("max_power", 58800.0).first;
    this->eta = _sdf->Get<double>("propulsive_efficiency", 0.5).first;
    this->bollardAhead = _sdf->Get<double>("bollard_thrust_ahead", 5500.0).first;
    this->bollardAstern = _sdf->Get<double>("bollard_thrust_astern", 2200.0).first;
    this->wake = _sdf->Get<double>("wake_fraction", 0.05).first;
    this->vMin = _sdf->Get<double>("min_speed", 0.5).first;
    this->timeout = _sdf->Get<double>("timeout", 0.0).first;
    this->ventDepth = _sdf->Get<double>("ventilation_depth", 0.0).first;

    const auto topic = _sdf->Get<std::string>(
      "topic", "/model/" + model.Name(_ecm) + "/thrust_cmd").first;
    this->node.Subscribe(topic, &PowerLimitedThruster::OnCmd, this);
    gzmsg << "PowerLimitedThruster on [" << linkName << "], cmd [" << topic
          << "]: P " << this->powerW << " W, eta " << this->eta
          << ", bollard " << this->bollardAhead << " / -" << this->bollardAstern
          << " N" << (this->ventDepth > 0 ? ", ventilates above " +
             std::to_string(this->ventDepth) + " m immersion" : std::string())
          << "\n";
    this->ready = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;

    const double now = std::chrono::duration<double>(_info.simTime).count();
    double u;
    {
      std::lock_guard<std::mutex> lock(this->mtx);
      if (this->newCmd)
      {
        this->cmdTime = now;
        this->newCmd = false;
      }
      u = (this->timeout > 0.0 && now - this->cmdTime > this->timeout) ? 0.0 : this->cmd;
    }

    const auto pose = this->link.WorldPose(_ecm);
    const auto vel = this->link.WorldLinearVelocity(_ecm);
    if (!pose || !vel)
      return;
    const gz::math::Vector3d axis = pose->Rot().RotateVector({1, 0, 0});

    double thrust = 0.0;
    if (u > 0.0)
    {
      const double va = (1.0 - this->wake) * vel->Dot(axis);
      const double powerLimited = this->eta * this->powerW / std::max(va, this->vMin);
      thrust = u * std::min(this->bollardAhead, powerLimited);
    }
    else if (u < 0.0)
    {
      thrust = u * this->bollardAstern;
    }
    if (this->ventDepth > 0.0 && thrust != 0.0)
      thrust *= std::clamp(this->Immersion(_ecm, pose->Pos()) / this->ventDepth, 0.0, 1.0);
    this->link.AddWorldWrench(_ecm, axis * thrust, gz::math::Vector3d::Zero);
  }

private:
  /// Depth of `_p` below the water surface (negative when above it).
  double Immersion(gz::sim::EntityComponentManager &_ecm, const gz::math::Vector3d &_p)
  {
#ifdef NOUS_HAVE_GZ_WAVES
    if (this->wavefield.expired())
    {
      const auto e = _ecm.EntityByComponents(gz::sim::components::Name("wavefield"));
      if (e != gz::sim::kNullEntity)
        if (auto c = _ecm.Component<gz::waves::components::Wavefield>(e))
          this->wavefield = c->Data();
    }
    if (auto wf = this->wavefield.lock())
    {
      double depth = 0.0;
      if (wf->Height(Eigen::Vector3d(_p.X(), _p.Y(), _p.Z()), depth))
        return depth;
    }
#else
    (void)_ecm;
#endif
    return -_p.Z();
  }

  void OnCmd(const gz::msgs::Double &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mtx);
    const double v = _msg.data();
    this->cmd = std::isfinite(v) ? std::clamp(v, -1.0, 1.0) : 0.0;
    this->newCmd = true;
  }

  gz::sim::Link link;
  gz::transport::Node node;
  std::mutex mtx;
  double cmd = 0.0;
  bool newCmd = false;
  double cmdTime = -1e9;
  bool ready = false;
  double powerW, eta, bollardAhead, bollardAstern, wake, vMin, timeout, ventDepth;
#ifdef NOUS_HAVE_GZ_WAVES
  gz::waves::WavefieldConstWeakPtr wavefield;
#endif
};
}  // namespace nous_usv

GZ_ADD_PLUGIN(nous_usv::PowerLimitedThruster, gz::sim::System,
              nous_usv::PowerLimitedThruster::ISystemConfigure,
              nous_usv::PowerLimitedThruster::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(nous_usv::PowerLimitedThruster, "nous_usv::PowerLimitedThruster")
