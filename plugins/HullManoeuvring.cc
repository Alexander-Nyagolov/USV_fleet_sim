/*
 * HullManoeuvring - sway/yaw hydrodynamic damping for a planing hull, used
 * together with gz-waves (which provides buoyancy, wave forces, surge drag
 * and heave/roll/pitch damping from the hull mesh but little lateral grip).
 *
 * Body-frame velocities at the link origin (u surge, v sway, r yaw rate):
 *   Y = yV v + yVabsV |v| v + yUV u v            (sway force)
 *   N = nR r + nRabsR |r| r + nUR u r            (yaw moment)
 *   K = kV v + kVabsV |v| v                      (roll moment, see below)
 *     + kP p + kPabsP |p| p                      (roll damping, p roll rate)
 * yUV / nUR scale with forward speed like the lift of keel and chines.
 * K moves the effective point of action of Y: Gazebo applies this wrench at
 * the link origin (waterline); kV = -h * yV puts it h metres higher.
 * kP / kPabsP add the viscous roll damping of chines and keel that gz-waves'
 * pressure panels miss (a light hull otherwise rolls past 40 deg in a seaway).
 * Same sign convention as gz-sim's Hydrodynamics (SNAME), which cannot be
 * loaded together with gz-waves (both register gz::sim::systems::Hydrodynamics).
 */
#include <cmath>
#include <memory>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

namespace nous_usv
{
class HullManoeuvring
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
    const auto linkName = _sdf->Get<std::string>("link_name", "base_link").first;
    this->link = gz::sim::Link(model.LinkByName(_ecm, linkName));
    if (!this->link.Valid(_ecm))
    {
      gzerr << "HullManoeuvring: no link [" << linkName << "]\n";
      return;
    }
    this->link.EnableVelocityChecks(_ecm, true);
    auto get = [&](const char *k) { return _sdf->Get<double>(k, 0.0).first; };
    yV = get("yV"); yVabsV = get("yVabsV"); yUV = get("yUV");
    nR = get("nR"); nRabsR = get("nRabsR"); nUR = get("nUR");
    kV = get("kV"); kVabsV = get("kVabsV");
    kP = get("kP"); kPabsP = get("kPabsP");
    gzmsg << "HullManoeuvring on [" << linkName << "]\n";
    this->ready = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;
    const auto pose = this->link.WorldPose(_ecm);
    const auto vw = this->link.WorldLinearVelocity(_ecm);
    const auto ww = this->link.WorldAngularVelocity(_ecm);
    if (!pose || !vw || !ww)
      return;
    const auto vb = pose->Rot().RotateVectorReverse(*vw);
    const auto wb = pose->Rot().RotateVectorReverse(*ww);
    const double u = vb.X(), v = vb.Y(), p = wb.X(), r = wb.Z();
    const double Y = yV * v + yVabsV * std::abs(v) * v + yUV * std::abs(u) * v;
    const double N = nR * r + nRabsR * std::abs(r) * r + nUR * std::abs(u) * r;
    const double K = kV * v + kVabsV * std::abs(v) * v
                   + kP * p + kPabsP * std::abs(p) * p;
    this->link.AddWorldWrench(_ecm,
      pose->Rot().RotateVector({0, Y, 0}),
      pose->Rot().RotateVector({K, 0, N}));
  }

private:
  gz::sim::Link link;
  bool ready = false;
  double yV, yVabsV, yUV, nR, nRabsR, nUR, kV, kVabsV, kP, kPabsP;
};
}  // namespace nous_usv

GZ_ADD_PLUGIN(nous_usv::HullManoeuvring, gz::sim::System,
              nous_usv::HullManoeuvring::ISystemConfigure,
              nous_usv::HullManoeuvring::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(nous_usv::HullManoeuvring, "nous_usv::HullManoeuvring")
