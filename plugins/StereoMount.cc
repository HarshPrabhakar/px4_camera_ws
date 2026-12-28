// Runtime-only Gazebo sensor mount. Never create a vehicle or modify physics.
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/System.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/Sensor.hh>
#include <sdf/Visual.hh>
#include "rig.hh"

namespace sim = gz::sim;
class StereoMount final : public sim::System, public sim::ISystemConfigure
{
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 sim::EntityComponentManager &ecm, sim::EventManager &events) override
  {
    sim::Model model(entity);
    if (!model.Valid(ecm) || model.Name(ecm) != "x500_mono_cam_0") return;
    const auto parent = model.LinkByName(ecm, "camera_link");
    if (!parent) return;
    sim::Link mount(parent);
    sdf::Root root;
    if (!root.LoadSdfString(kRig).empty() || !root.Model()) return;
    const auto rig = root.Model()->LinkByName("d435_link");
    if (!rig || rig->SensorCount() != 3) return;
    sim::SdfEntityCreator creator(ecm, events);
    for (uint64_t i = 0; i < rig->SensorCount(); ++i) {
      const auto sensor = rig->SensorByIndex(i);
      if (mount.SensorByName(ecm, sensor->Name())) continue;
      const auto child = creator.CreateEntities(sensor);
      if (child) creator.SetParent(child, parent);
    }
    for (uint64_t i = 0; i < rig->VisualCount(); ++i) {
      const auto visual = rig->VisualByIndex(i);
      if (mount.VisualByName(ecm, visual->Name())) continue;
      const auto child = creator.CreateEntities(visual);
      if (child) creator.SetParent(child, parent);
    }
  }
};
GZ_ADD_PLUGIN(StereoMount, sim::System, sim::ISystemConfigure)
