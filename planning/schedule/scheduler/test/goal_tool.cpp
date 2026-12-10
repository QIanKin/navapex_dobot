#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <OgreCamera.h>
#include <OgrePlane.h>
#include <OgreRay.h>
#include <OgreSceneNode.h>
#include <OgreViewport.h>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/interaction/view_picker_iface.hpp"
#include "rviz_common/render_panel.hpp"
#include "rviz_common/viewport_mouse_event.hpp"
#include "rviz_default_plugins/tools/pose/pose_tool.hpp"
#include "rviz_rendering/objects/arrow.hpp"
#include "rviz_rendering/render_window.hpp"

namespace schedule_test
{
using PoseStamped = geometry_msgs::msg::PoseStamped;
constexpr char kGoalTopic[] = "/schedule/test/click_goal";

class CloudGoalTool : public rviz_default_plugins::tools::PoseTool
{
public:
  CloudGoalTool() {shortcut_key_ = 'g';}

  void onInitialize() override
  {
    PoseTool::onInitialize();
    setName("3D Goal");
    const auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
    publisher_ = node->create_publisher<PoseStamped>(kGoalTopic, 10);
    clock_ = node->get_clock();
  }

  void activate() override
  {
    PoseTool::activate();
    angle_ = 0.0;
    setStatus("Click the point cloud and drag to set the heading.");
  }

  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override
  {
    if (event.leftDown()) {
      Ogre::Vector3 point;
      if (!context_->getViewPicker()->get3DPoint(event.panel, event.x, event.y, point) ||
        !std::isfinite(point.z))
      {
        setStatus("No 3D point here. Click a visible point in the cloud.");
        return 0;
      }
      arrow_position_ = point;
      arrow_->setPosition(point + Ogre::Vector3(0, 0, 0.10f));
      angle_ = 0;
      state_ = Orientation;
      update_angle(point);
      return Render;
    }
    if (state_ == Orientation && (event.left() || event.leftUp())) {
      update_angle(project(event));
      if (event.leftUp()) {
        onPoseSet(arrow_position_.x, arrow_position_.y, angle_);
        return Finished | Render;
      }
      return Render;
    }
    return 0;
  }

protected:
  void onPoseSet(double x, double y, double theta) override
  {
    PoseStamped goal;
    goal.header.frame_id = context_->getFixedFrame().toStdString();
    goal.header.stamp = clock_->now();
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.position.z = arrow_position_.z;
    goal.pose.orientation.z = std::sin(theta / 2);
    goal.pose.orientation.w = std::cos(theta / 2);
    publisher_->publish(goal);
  }

private:
  std::optional<Ogre::Vector3> project(const rviz_common::ViewportMouseEvent & event) const
  {
    auto viewport = rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(
      event.panel->getRenderWindow());
    const auto ray = viewport->getCamera()->getCameraToViewportRay(
      static_cast<float>(event.x) / viewport->getActualWidth(),
      static_cast<float>(event.y) / viewport->getActualHeight());
    const auto hit = ray.intersects(Ogre::Plane(Ogre::Vector3::UNIT_Z,
      arrow_position_));
    if (!hit.first) {return std::nullopt;}
    return ray.getPoint(hit.second);
  }

  void update_angle(const std::optional<Ogre::Vector3> & point)
  {
    if (point) {
      const auto delta = *point - arrow_position_;
      if (std::hypot(delta.x, delta.y) > 0.01) {angle_ = std::atan2(delta.y, delta.x);}
    }
    const Ogre::Quaternion pitch(Ogre::Radian(-Ogre::Math::HALF_PI), Ogre::Vector3::UNIT_Y);
    arrow_->setOrientation(
      Ogre::Quaternion(Ogre::Radian(angle_), Ogre::Vector3::UNIT_Z) * pitch);
    arrow_->getSceneNode()->setVisible(true);
  }

  rclcpp::Publisher<PoseStamped>::SharedPtr publisher_;
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace schedule_test

PLUGINLIB_EXPORT_CLASS(schedule_test::CloudGoalTool, rviz_common::Tool)
