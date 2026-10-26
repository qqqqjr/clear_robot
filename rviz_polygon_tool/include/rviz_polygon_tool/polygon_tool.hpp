#ifndef RVIZ_POLYGON_TOOL__POLYGON_TOOL_HPP_
#define RVIZ_POLYGON_TOOL__POLYGON_TOOL_HPP_

#include <vector>
#include <memory>

#include <OgreVector3.h>
#include <OgreColourValue.h>
#include <OgreManualObject.h>
#include <OgreSceneNode.h>
#include <OgreSceneManager.h>

#include <QCursor>
#include <QObject>

#include "rclcpp/rclcpp.hpp"

#include "cover_path_interfaces/srv/compute_cover_path.hpp"
#include "cover_path_interfaces/msg/cover_path_hole.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "std_msgs/msg/empty.hpp"

#include "rviz_common/tool.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/viewport_mouse_event.hpp"
#include "rviz_common/render_panel.hpp"
#include "rviz_common/properties/string_property.hpp"
#include "rviz_common/properties/bool_property.hpp"
#include "rviz_common/properties/enum_property.hpp"
#include "rviz_common/properties/int_property.hpp"

namespace rviz_polygon_tool
{

enum DrawMode {
  MODE_POLYGON = 0,
  MODE_RECTANGLE = 1,
  MODE_CIRCLE = 2,
  MODE_ORTHO = 3,
};

class PolygonTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  PolygonTool();
  ~PolygonTool() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;
  int processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * panel) override;

public Q_SLOTS:
  void updateTopic();

private:
  struct Ring {
    std::vector<Ogre::Vector3> points;
    Ogre::ManualObject * lines_obj{nullptr};
    Ogre::ColourValue color;
  };

  bool getPointOnPlane(rviz_common::ViewportMouseEvent & event, Ogre::Vector3 & pos);
  void addPoint(const Ogre::Vector3 & pos);
  void finishRing();
  void finishOrthoRing();
  void callCoverageService();
  void undoPoint();
  void clearAll();

  // Shape helpers
  void handleRectangleClick(const Ogre::Vector3 & pos);
  void handleCircleClick(const Ogre::Vector3 & pos);
  void handleOrthoClick(const Ogre::Vector3 & pos);
  Ogre::Vector3 snapOrtho(const Ogre::Vector3 & mouse_pos) const;
  void finishShapePoints(const std::vector<Ogre::Vector3> & pts);
  std::vector<Ogre::Vector3> makeCirclePoints(
    const Ogre::Vector3 & center, float radius, int segments);

  void updateCurrentLines();
  void updatePreviewLine(const Ogre::Vector3 & mouse_pos);
  void updateRectPreview(const Ogre::Vector3 & mouse_pos);
  void updateCirclePreview(const Ogre::Vector3 & mouse_pos);
  void updateOrthoPreview(const Ogre::Vector3 & mouse_pos);
  void hidePreviewLine();
  Ogre::ManualObject * createVertexMarker(const Ogre::Vector3 & pos, float radius,
    const Ogre::ColourValue & color);

  void onClearEvent(const std_msgs::msg::Empty::SharedPtr msg);

  rclcpp::Node::SharedPtr raw_node_;
  rclcpp::Client<cover_path_interfaces::srv::ComputeCoverPath>::SharedPtr cover_path_client_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr block_marker_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr clear_sub_;
  rclcpp::Clock::SharedPtr clock_;

  rviz_common::properties::StringProperty * topic_property_;
  rviz_common::properties::BoolProperty * auto_compute_property_;
  rviz_common::properties::BoolProperty * clear_all_property_;
  rviz_common::properties::EnumProperty * draw_mode_property_;
  rviz_common::properties::EnumProperty * ring_type_property_;
  rviz_common::properties::IntProperty * circle_segments_property_;

  std::vector<Ring> finished_rings_;
  Ring current_ring_;

  // Shape-specific state
  Ogre::Vector3 rect_first_corner_;
  bool rect_has_first_{false};
  Ogre::Vector3 circle_center_;
  bool circle_has_center_{false};
  Ogre::Vector3 ortho_first_vertex_;
  float ortho_base_angle_{0.0f};
  bool ortho_has_base_{false};

  Ogre::SceneNode * viz_node_;
  Ogre::ManualObject * current_lines_;
  Ogre::ManualObject * preview_line_;
  std::vector<Ogre::SceneNode *> vertex_marker_nodes_;

  QCursor std_cursor_;
  QCursor hit_cursor_;

  static const Ogre::ColourValue COLOR_OUTER;
  static const Ogre::ColourValue COLOR_HOLE;
  static const Ogre::ColourValue COLOR_PREVIEW;
  static const Ogre::ColourValue COLOR_VERTEX;
};

}  // namespace rviz_polygon_tool

#endif  // RVIZ_POLYGON_TOOL__POLYGON_TOOL_HPP_
