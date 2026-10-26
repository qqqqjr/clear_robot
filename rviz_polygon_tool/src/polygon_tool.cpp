#include "rviz_polygon_tool/polygon_tool.hpp"

#include <cmath>

#include <OgrePlane.h>
#include <OgreRay.h>
#include <OgreCamera.h>
#include <OgreViewport.h>
#include <OgreMaterialManager.h>
#include <OgreTechnique.h>

#include <QKeyEvent>

#include "rviz_common/properties/string_property.hpp"
#include "rviz_common/properties/bool_property.hpp"
#include "rviz_common/properties/enum_property.hpp"
#include "rviz_common/properties/int_property.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_rendering/render_window.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace rviz_polygon_tool
{

const Ogre::ColourValue PolygonTool::COLOR_OUTER(1.0f, 1.0f, 1.0f, 1.0f);
const Ogre::ColourValue PolygonTool::COLOR_HOLE(1.0f, 0.2f, 0.2f, 1.0f);
const Ogre::ColourValue PolygonTool::COLOR_PREVIEW(0.6f, 0.6f, 0.6f, 0.6f);
const Ogre::ColourValue PolygonTool::COLOR_VERTEX(0.2f, 1.0f, 0.2f, 1.0f);

PolygonTool::PolygonTool()
: viz_node_(nullptr),
  current_lines_(nullptr),
  preview_line_(nullptr)
{
  shortcut_key_ = 'p';
  access_all_keys_ = true;

  topic_property_ = new rviz_common::properties::StringProperty(
    "Output Topic", "/cover_path",
    "Topic to publish the generated coverage path (nav_msgs/Path).",
    getPropertyContainer(), SLOT(updateTopic()), this);

  auto_compute_property_ = new rviz_common::properties::BoolProperty(
    "Auto Compute", true,
    "Automatically call /compute_cover_path after each ring is finished.",
    getPropertyContainer());

  ring_type_property_ = new rviz_common::properties::EnumProperty(
    "Ring Type", "Outer Boundary",
    "Current ring type: Outer Boundary (white) or Inner Hole (red).",
    getPropertyContainer());
  ring_type_property_->addOption("Outer Boundary", 0);
  ring_type_property_->addOption("Inner Hole", 1);

  clear_all_property_ = new rviz_common::properties::BoolProperty(
    "Clear All", false,
    "Toggle ON to clear all drawn rings and start over.",
    getPropertyContainer());
  QObject::connect(clear_all_property_,
    &rviz_common::properties::BoolProperty::changed,
    [this]() {
      if (clear_all_property_->getBool()) {
        clearAll();
        clear_all_property_->setBool(false);
      }
    });

  draw_mode_property_ = new rviz_common::properties::EnumProperty(
    "Draw Mode", "Polygon",
    "Shape drawing mode: Polygon (free-form), Rectangle (2 clicks), Circle (center+radius), Orthogonal (90° snap).",
    getPropertyContainer());
  draw_mode_property_->addOption("Polygon", MODE_POLYGON);
  draw_mode_property_->addOption("Rectangle", MODE_RECTANGLE);
  draw_mode_property_->addOption("Circle", MODE_CIRCLE);
  draw_mode_property_->addOption("Orthogonal", MODE_ORTHO);

  circle_segments_property_ = new rviz_common::properties::IntProperty(
    "Circle Segments", 32,
    "Number of line segments used to approximate a circle.",
    getPropertyContainer());
  circle_segments_property_->setMin(8);
  circle_segments_property_->setMax(128);
}

PolygonTool::~PolygonTool()
{
  if (viz_node_ && scene_manager_) {
    scene_manager_->destroySceneNode(viz_node_);
  }
}

void PolygonTool::onInitialize()
{
  auto node_abstraction = context_->getRosNodeAbstraction().lock();
  raw_node_ = node_abstraction->get_raw_node();
  clock_ = raw_node_->get_clock();

  // Service client for our planner
  cover_path_client_ =
    raw_node_->create_client<cover_path_interfaces::srv::ComputeCoverPath>(
      "/compute_cover_path");

  // Publisher for the resulting path (nav2-compatible)
  path_pub_ = raw_node_->create_publisher<nav_msgs::msg::Path>(
    topic_property_->getStdString(), rclcpp::SystemDefaultsQoS());

  // Publisher for block boundary markers
  block_marker_pub_ = raw_node_->create_publisher<visualization_msgs::msg::Marker>(
    "/cover_block_marker", rclcpp::SystemDefaultsQoS());

  clear_sub_ = raw_node_->create_subscription<std_msgs::msg::Empty>(
    "/polygon_clear_event", 10,
    std::bind(&PolygonTool::onClearEvent, this, std::placeholders::_1));

  viz_node_ = scene_manager_->getRootSceneNode()->createChildSceneNode();

  current_lines_ = scene_manager_->createManualObject();
  current_lines_->setDynamic(true);
  viz_node_->attachObject(current_lines_);

  preview_line_ = scene_manager_->createManualObject();
  preview_line_->setDynamic(true);
  viz_node_->attachObject(preview_line_);

  std_cursor_ = QCursor(Qt::CrossCursor);
  hit_cursor_ = std_cursor_;
  setCursor(std_cursor_);

  setName("Coverage Polygon");
  setDescription(
    "Draw polygon/rectangle/circle boundaries for coverage planning. "
    "First ring=outer boundary, subsequent rings=holes. "
    "Left-click=add, Right-click=finish ring, Ctrl+Z=undo, ESC=clear");
}

void PolygonTool::activate()
{
  viz_node_->setVisible(true);
}

void PolygonTool::deactivate()
{
  hidePreviewLine();
}

void PolygonTool::updateTopic()
{
  path_pub_ = raw_node_->create_publisher<nav_msgs::msg::Path>(
    topic_property_->getStdString(), rclcpp::SystemDefaultsQoS());
}

void PolygonTool::onClearEvent(const std_msgs::msg::Empty::SharedPtr)
{
  clearAll();
  RCLCPP_INFO(raw_node_->get_logger(), "Received clear event — visualization cleared");
}

bool PolygonTool::getPointOnPlane(
  rviz_common::ViewportMouseEvent & event, Ogre::Vector3 & pos)
{
  auto * render_window = event.panel->getRenderWindow();
  auto * viewport = rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(render_window);
  if (!viewport) {
    return false;
  }
  auto * camera = viewport->getCamera();
  if (!camera) {
    return false;
  }

  int width = viewport->getActualWidth();
  int height = viewport->getActualHeight();

  Ogre::Ray ray = camera->getCameraToViewportRay(
    static_cast<float>(event.x) / static_cast<float>(width),
    static_cast<float>(event.y) / static_cast<float>(height));

  Ogre::Plane ground(Ogre::Vector3::UNIT_Z, 0.0f);

  auto result = ray.intersects(ground);
  if (result.first) {
    pos = ray.getPoint(result.second);
    return true;
  }
  return false;
}

// ── Mouse Event ─────────────────────────────────────────

int PolygonTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  Ogre::Vector3 pos;
  bool on_plane = getPointOnPlane(event, pos);

  if (!on_plane) {
    return Render;
  }

  int mode = draw_mode_property_->getOptionInt();

  if (event.leftDown()) {
    switch (mode) {
      case MODE_POLYGON:
        addPoint(pos);
        break;
      case MODE_RECTANGLE:
        handleRectangleClick(pos);
        break;
      case MODE_CIRCLE:
        handleCircleClick(pos);
        break;
      case MODE_ORTHO:
        handleOrthoClick(pos);
        break;
    }
    return Render;
  }

  if (event.rightDown()) {
    if (mode == MODE_POLYGON && current_ring_.points.size() >= 3) {
      finishRing();
    }
    if (mode == MODE_ORTHO && current_ring_.points.size() >= 2) {
      finishOrthoRing();
    }
    return Render;
  }

  // Preview on mouse move
  switch (mode) {
    case MODE_POLYGON:
      updatePreviewLine(pos);
      break;
    case MODE_RECTANGLE:
      if (rect_has_first_) {
        updateRectPreview(pos);
      }
      break;
    case MODE_CIRCLE:
      if (circle_has_center_) {
        updateCirclePreview(pos);
      }
      break;
    case MODE_ORTHO:
      if (ortho_has_base_ && !current_ring_.points.empty()) {
        updateOrthoPreview(pos);
      } else if (!current_ring_.points.empty()) {
        updatePreviewLine(pos);
      }
      break;
  }

  return Render;
}

// ── Key Event ───────────────────────────────────────────

int PolygonTool::processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel *)
{
  if (event->type() != QEvent::KeyPress) {
    return Render;
  }

  if (event->key() == Qt::Key_Z && (event->modifiers() & Qt::ControlModifier)) {
    undoPoint();
    return Render;
  }

  if (event->key() == Qt::Key_Escape) {
    clearAll();
    return Render;
  }

  if (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) {
    int mode = draw_mode_property_->getOptionInt();
    if (mode == MODE_ORTHO && current_ring_.points.size() >= 2) {
      finishOrthoRing();
    } else if (current_ring_.points.size() >= 3) {
      finishRing();
    }
    return Render;
  }

  return Render;
}

// ── Core logic ──────────────────────────────────────────

void PolygonTool::addPoint(const Ogre::Vector3 & pos)
{
  current_ring_.points.push_back(pos);
  current_ring_.color = (ring_type_property_->getOptionInt() == 0)
    ? COLOR_OUTER : COLOR_HOLE;

  auto * marker_node = viz_node_->createChildSceneNode();
  auto * sphere = createVertexMarker(pos, 0.05f, COLOR_VERTEX);
  marker_node->attachObject(sphere);
  vertex_marker_nodes_.push_back(marker_node);

  updateCurrentLines();

  size_t ring_idx = finished_rings_.size();
  size_t pt_idx = current_ring_.points.size();
  setStatus(QString("Ring %1 — Vertex %2 (%3, %4)")
    .arg(ring_idx)
    .arg(pt_idx)
    .arg(pos.x, 0, 'f', 2)
    .arg(pos.y, 0, 'f', 2));
}

void PolygonTool::finishRing()
{
  Ring ring;
  ring.points = current_ring_.points;
  ring.color = current_ring_.color;

  ring.lines_obj = scene_manager_->createManualObject();
  ring.lines_obj->setDynamic(true);
  viz_node_->attachObject(ring.lines_obj);

  size_t n = ring.points.size();
  ring.lines_obj->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_STRIP);
  for (size_t i = 0; i <= n; ++i) {
    const auto & p = ring.points[i % n];
    ring.lines_obj->position(p.x, p.y, p.z + 0.01f);
    ring.lines_obj->colour(ring.color);
  }
  ring.lines_obj->end();

  finished_rings_.push_back(ring);

  current_ring_.points.clear();
  current_lines_->clear();
  hidePreviewLine();

  for (auto * node : vertex_marker_nodes_) {
    scene_manager_->destroySceneNode(node);
  }
  vertex_marker_nodes_.clear();

  setStatus(QString("Ring %1 finished (%2 vertices)%3")
    .arg(finished_rings_.size() - 1)
    .arg(n)
    .arg(finished_rings_.size() == 1 ? " — draw holes or Shift+Enter to compute" : ""));

  // Auto-compute: directly call our planner with all rings
  if (auto_compute_property_->getBool()) {
    callCoverageService();
  }

  context_->queueRender();
}

void PolygonTool::callCoverageService()
{
  if (!cover_path_client_->service_is_ready()) {
    RCLCPP_WARN(raw_node_->get_logger(),
      "/compute_cover_path service not available");
    return;
  }

  if (finished_rings_.empty()) {
    return;
  }

  auto req = std::make_shared<cover_path_interfaces::srv::ComputeCoverPath::Request>();

  // First ring = outer polygon
  const auto & outer_ring = finished_rings_[0];
  for (const auto & p : outer_ring.points) {
    geometry_msgs::msg::Point32 pt;
    pt.x = static_cast<float>(p.x);
    pt.y = static_cast<float>(p.y);
    pt.z = 0.0f;
    req->polygon.push_back(pt);
  }

  // Subsequent rings = holes
  for (size_t i = 1; i < finished_rings_.size(); ++i) {
    cover_path_interfaces::msg::CoverPathHole hole;
    const auto & hole_ring = finished_rings_[i];
    for (const auto & p : hole_ring.points) {
      geometry_msgs::msg::Point32 pt;
      pt.x = static_cast<float>(p.x);
      pt.y = static_cast<float>(p.y);
      pt.z = 0.0f;
      hole.points.push_back(pt);
    }
    req->holes.push_back(hole);
  }

  RCLCPP_INFO(raw_node_->get_logger(),
    "Calling /compute_cover_path: %zu outer vertices, %zu holes",
    outer_ring.points.size(), req->holes.size());

  cover_path_client_->async_send_request(req,
    [this](rclcpp::Client<cover_path_interfaces::srv::ComputeCoverPath>::SharedFuture future) {
      auto resp = future.get();
      if (!resp || resp->path.waypoints.empty()) {
        RCLCPP_WARN(raw_node_->get_logger(), "Coverage path empty");
        return;
      }

      // Convert CoverPath → nav_msgs::Path
      auto now = clock_->now();
      auto path_msg = std::make_unique<nav_msgs::msg::Path>();
      path_msg->header.stamp = now;
      path_msg->header.frame_id = resp->path.header.frame_id;

      for (const auto & wp : resp->path.waypoints) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path_msg->header;
        pose.pose.position.x = wp.x;
        pose.pose.position.y = wp.y;
        pose.pose.position.z = 0.0;
        const float half_yaw = wp.yaw * 0.5f;
        pose.pose.orientation.z = std::sin(half_yaw);
        pose.pose.orientation.w = std::cos(half_yaw);
        path_msg->poses.push_back(pose);
      }

      RCLCPP_INFO(raw_node_->get_logger(),
        "Coverage path: %zu waypoints published to topic",
        path_msg->poses.size());

      path_pub_->publish(std::move(path_msg));
    });
}

void PolygonTool::undoPoint()
{
  rect_has_first_ = false;
  circle_has_center_ = false;
  ortho_has_base_ = false;

  if (current_ring_.points.empty()) {
    return;
  }
  current_ring_.points.pop_back();

  // Restore ortho base angle if we still have 2+ points
  if (current_ring_.points.size() >= 2) {
    const auto & p0 = current_ring_.points[0];
    const auto & p1 = current_ring_.points[1];
    ortho_first_vertex_ = p0;
    ortho_base_angle_ = std::atan2(p1.y - p0.y, p1.x - p0.x);
    ortho_has_base_ = true;
  }

  if (!vertex_marker_nodes_.empty()) {
    scene_manager_->destroySceneNode(vertex_marker_nodes_.back());
    vertex_marker_nodes_.pop_back();
  }

  updateCurrentLines();
  hidePreviewLine();

  setStatus(QString("Undo — %1 vertices remaining").arg(current_ring_.points.size()));
  context_->queueRender();
}

void PolygonTool::clearAll()
{
  rect_has_first_ = false;
  circle_has_center_ = false;
  ortho_has_base_ = false;

  current_ring_.points.clear();
  current_lines_->clear();
  hidePreviewLine();

  for (auto * node : vertex_marker_nodes_) {
    scene_manager_->destroySceneNode(node);
  }
  vertex_marker_nodes_.clear();

  for (auto & ring : finished_rings_) {
    if (ring.lines_obj) {
      scene_manager_->destroyManualObject(ring.lines_obj);
    }
  }
  finished_rings_.clear();

  setStatus("Cleared all polygons");
  context_->queueRender();
}

// ── Rectangle ───────────────────────────────────────────

void PolygonTool::handleRectangleClick(const Ogre::Vector3 & pos)
{
  if (!rect_has_first_) {
    rect_first_corner_ = pos;
    rect_has_first_ = true;

    auto * marker_node = viz_node_->createChildSceneNode();
    auto * sphere = createVertexMarker(pos, 0.05f, COLOR_VERTEX);
    marker_node->attachObject(sphere);
    vertex_marker_nodes_.push_back(marker_node);

    setStatus(QString("Rectangle: corner 1 set (%1, %2). Click corner 2.")
      .arg(pos.x, 0, 'f', 2)
      .arg(pos.y, 0, 'f', 2));
  } else {
    Ogre::Vector3 c1 = rect_first_corner_;
    Ogre::Vector3 c2 = pos;
    std::vector<Ogre::Vector3> pts = {
      Ogre::Vector3(c1.x, c1.y, 0.0f),
      Ogre::Vector3(c2.x, c1.y, 0.0f),
      Ogre::Vector3(c2.x, c2.y, 0.0f),
      Ogre::Vector3(c1.x, c2.y, 0.0f),
    };
    rect_has_first_ = false;

    for (auto * node : vertex_marker_nodes_) {
      scene_manager_->destroySceneNode(node);
    }
    vertex_marker_nodes_.clear();
    hidePreviewLine();

    finishShapePoints(pts);
  }
}

// ── Circle ──────────────────────────────────────────────

void PolygonTool::handleCircleClick(const Ogre::Vector3 & pos)
{
  if (!circle_has_center_) {
    circle_center_ = pos;
    circle_has_center_ = true;

    auto * marker_node = viz_node_->createChildSceneNode();
    auto * sphere = createVertexMarker(pos, 0.05f, COLOR_VERTEX);
    marker_node->attachObject(sphere);
    vertex_marker_nodes_.push_back(marker_node);

    setStatus(QString("Circle: center set (%1, %2). Click to set radius.")
      .arg(pos.x, 0, 'f', 2)
      .arg(pos.y, 0, 'f', 2));
  } else {
    float dx = pos.x - circle_center_.x;
    float dy = pos.y - circle_center_.y;
    float radius = std::sqrt(dx * dx + dy * dy);
    int segments = circle_segments_property_->getInt();

    auto pts = makeCirclePoints(circle_center_, radius, segments);
    circle_has_center_ = false;

    for (auto * node : vertex_marker_nodes_) {
      scene_manager_->destroySceneNode(node);
    }
    vertex_marker_nodes_.clear();
    hidePreviewLine();

    finishShapePoints(pts);
  }
}

std::vector<Ogre::Vector3> PolygonTool::makeCirclePoints(
  const Ogre::Vector3 & center, float radius, int segments)
{
  std::vector<Ogre::Vector3> pts;
  pts.reserve(segments);
  for (int i = 0; i < segments; ++i) {
    float angle = 2.0f * Ogre::Math::PI * static_cast<float>(i) / static_cast<float>(segments);
    float x = center.x + radius * std::cos(angle);
    float y = center.y + radius * std::sin(angle);
    pts.emplace_back(x, y, 0.0f);
  }
  return pts;
}

// ── Orthogonal Polygon (90° snap) ──────────────────────

Ogre::Vector3 PolygonTool::snapOrtho(const Ogre::Vector3 & mouse_pos) const
{
  const auto & last = current_ring_.points.back();
  float dx = mouse_pos.x - last.x;
  float dy = mouse_pos.y - last.y;
  float dist = std::sqrt(dx * dx + dy * dy);
  if (dist < 0.01f) {
    return mouse_pos;
  }

  float raw_angle = std::atan2(dy, dx);
  float base = ortho_base_angle_;
  float half_pi = Ogre::Math::PI / 2.0f;

  // Snap to nearest of {base, base+90°, base+180°, base+270°}
  float best_angle = raw_angle;
  float best_diff = 1e9f;
  for (int k = 0; k < 4; ++k) {
    float cand = base + k * half_pi;
    float diff = raw_angle - cand;
    while (diff > Ogre::Math::PI)  diff -= 2.0f * Ogre::Math::PI;
    while (diff < -Ogre::Math::PI) diff += 2.0f * Ogre::Math::PI;
    if (std::abs(diff) < std::abs(best_diff)) {
      best_diff = diff;
      best_angle = cand;
    }
  }

  return Ogre::Vector3(
    last.x + dist * std::cos(best_angle),
    last.y + dist * std::sin(best_angle),
    0.0f);
}

void PolygonTool::handleOrthoClick(const Ogre::Vector3 & pos)
{
  if (!ortho_has_base_) {
    // First click
    if (current_ring_.points.empty()) {
      ortho_first_vertex_ = pos;
    }
    addPoint(pos);

    // Second click → lock base angle
    if (current_ring_.points.size() == 2) {
      const auto & p0 = current_ring_.points[0];
      const auto & p1 = current_ring_.points[1];
      float raw = std::atan2(p1.y - p0.y, p1.x - p0.x);
      // 直接用实际方向做 base，不四舍五入。4 个吸附方向随第一条边旋转
      ortho_base_angle_ = raw;
      // 把 p1 投影到精确的 base 方向，消除手抖偏移
      float dx = p1.x - p0.x;
      float dy = p1.y - p0.y;
      float proj = dx * std::cos(raw) + dy * std::sin(raw);
      current_ring_.points[1].x = p0.x + proj * std::cos(raw);
      current_ring_.points[1].y = p0.y + proj * std::sin(raw);
      ortho_has_base_ = true;
      setStatus(QString("Ortho: base locked at %1°. Right-click to close.")
        .arg(ortho_base_angle_ * 180.0f / Ogre::Math::PI, 0, 'f', 1));
    }
  } else {
    // Subsequent clicks → snap to orthogonal direction
    Ogre::Vector3 snapped = snapOrtho(pos);
    addPoint(snapped);
  }
}

void PolygonTool::updateOrthoPreview(const Ogre::Vector3 & mouse_pos)
{
  preview_line_->clear();
  if (current_ring_.points.empty()) {
    return;
  }

  const auto & last = current_ring_.points.back();
  Ogre::Vector3 snapped = snapOrtho(mouse_pos);
  float z = 0.01f;

  preview_line_->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_STRIP);
  preview_line_->position(last.x, last.y, z);
  preview_line_->colour(COLOR_PREVIEW);
  preview_line_->position(snapped.x, snapped.y, z);
  preview_line_->colour(COLOR_PREVIEW);

  // Also show dashed back to first point if ≥2 vertices
  if (current_ring_.points.size() >= 2) {
    const auto & first = current_ring_.points.front();
    preview_line_->position(snapped.x, snapped.y, z);
    preview_line_->colour(Ogre::ColourValue(0.4f, 0.4f, 0.4f, 0.4f));
    preview_line_->position(first.x, first.y, z);
    preview_line_->colour(Ogre::ColourValue(0.4f, 0.4f, 0.4f, 0.4f));
  }

  preview_line_->end();
  context_->queueRender();
}

void PolygonTool::finishOrthoRing()
{
  // Insert L-shaped corner to close orthogonally instead of a diagonal.
  // The polygon is built in base-aligned local coords (u along base, v perpendicular),
  // so the corner must be computed in that local frame, then transformed back.
  if (current_ring_.points.size() >= 2) {
    const auto & p0 = current_ring_.points.front();
    const auto & last = current_ring_.points.back();
    const auto & prev = current_ring_.points[current_ring_.points.size() - 2];
    const float base = ortho_base_angle_;
    const float cb = std::cos(base);
    const float sb = std::sin(base);

    // last's local coordinates (u along base, v perpendicular)
    float last_du = last.x - p0.x;
    float last_dv = last.y - p0.y;
    float last_u =  last_du * cb + last_dv * sb;
    float last_v = -last_du * sb + last_dv * cb;

    // prev's local coordinates
    float prev_du = prev.x - p0.x;
    float prev_dv = prev.y - p0.y;
    float prev_u =  prev_du * cb + prev_dv * sb;
    float prev_v = -prev_du * sb + prev_dv * cb;

    // Last edge direction in local frame
    float last_du_d = last_u - prev_u;
    float last_dv_d = last_v - prev_v;
    bool last_along_u = std::abs(last_du_d) >= std::abs(last_dv_d);

    // Corner in local frame
    float corner_u, corner_v;
    if (last_along_u) {
      corner_u = last_u;
      corner_v = 0.0f;
    } else {
      corner_u = 0.0f;
      corner_v = last_v;
    }

    // Transform corner back to world coords
    Ogre::Vector3 corner(
      p0.x + corner_u * cb - corner_v * sb,
      p0.y + corner_u * sb + corner_v * cb,
      0.0f);

    float cf = std::hypot(corner.x - p0.x, corner.y - p0.y);
    float cl = std::hypot(corner.x - last.x, corner.y - last.y);
    if (cf > 0.01f && cl > 0.01f) {
      addPoint(corner);
    }
  }
  finishRing();
}

void PolygonTool::finishShapePoints(const std::vector<Ogre::Vector3> & pts)
{
  current_ring_.color = (ring_type_property_->getOptionInt() == 0)
    ? COLOR_OUTER : COLOR_HOLE;
  current_ring_.points = pts;
  updateCurrentLines();

  if (current_ring_.points.size() >= 3) {
    finishRing();
  }
}

// ── Visualization ───────────────────────────────────────

void PolygonTool::updateCurrentLines()
{
  current_lines_->clear();
  if (current_ring_.points.size() < 2) {
    return;
  }

  current_lines_->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_STRIP);
  for (const auto & p : current_ring_.points) {
    current_lines_->position(p.x, p.y, p.z + 0.01f);
    current_lines_->colour(current_ring_.color);
  }
  current_lines_->end();
  context_->queueRender();
}

void PolygonTool::updatePreviewLine(const Ogre::Vector3 & mouse_pos)
{
  if (current_ring_.points.empty()) {
    hidePreviewLine();
    return;
  }

  preview_line_->clear();
  preview_line_->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_STRIP);

  const auto & last = current_ring_.points.back();
  preview_line_->position(last.x, last.y, last.z + 0.01f);
  preview_line_->colour(COLOR_PREVIEW);
  preview_line_->position(mouse_pos.x, mouse_pos.y, mouse_pos.z + 0.01f);
  preview_line_->colour(COLOR_PREVIEW);

  if (current_ring_.points.size() >= 2) {
    const auto & first = current_ring_.points.front();
    preview_line_->position(mouse_pos.x, mouse_pos.y, mouse_pos.z + 0.01f);
    preview_line_->colour(Ogre::ColourValue(0.4f, 0.4f, 0.4f, 0.4f));
    preview_line_->position(first.x, first.y, first.z + 0.01f);
    preview_line_->colour(Ogre::ColourValue(0.4f, 0.4f, 0.4f, 0.4f));
  }

  preview_line_->end();
  context_->queueRender();
}

void PolygonTool::updateRectPreview(const Ogre::Vector3 & mouse_pos)
{
  preview_line_->clear();
  Ogre::ColourValue col = (ring_type_property_->getOptionInt() == 0)
    ? COLOR_OUTER : COLOR_HOLE;
  float z = 0.01f;

  Ogre::Vector3 c1 = rect_first_corner_;
  preview_line_->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_STRIP);
  preview_line_->position(c1.x, c1.y, z);
  preview_line_->colour(col);
  preview_line_->position(mouse_pos.x, c1.y, z);
  preview_line_->colour(col);
  preview_line_->position(mouse_pos.x, mouse_pos.y, z);
  preview_line_->colour(col);
  preview_line_->position(c1.x, mouse_pos.y, z);
  preview_line_->colour(col);
  preview_line_->position(c1.x, c1.y, z);
  preview_line_->colour(col);
  preview_line_->end();

  context_->queueRender();
}

void PolygonTool::updateCirclePreview(const Ogre::Vector3 & mouse_pos)
{
  preview_line_->clear();
  Ogre::ColourValue col = (ring_type_property_->getOptionInt() == 0)
    ? COLOR_OUTER : COLOR_HOLE;
  float z = 0.01f;

  float dx = mouse_pos.x - circle_center_.x;
  float dy = mouse_pos.y - circle_center_.y;
  float radius = std::sqrt(dx * dx + dy * dy);
  int segments = circle_segments_property_->getInt();

  preview_line_->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_STRIP);
  for (int i = 0; i <= segments; ++i) {
    float angle = 2.0f * Ogre::Math::PI * static_cast<float>(i % segments)
      / static_cast<float>(segments);
    float x = circle_center_.x + radius * std::cos(angle);
    float y = circle_center_.y + radius * std::sin(angle);
    preview_line_->position(x, y, z);
    preview_line_->colour(col);
  }
  preview_line_->end();

  context_->queueRender();
}

void PolygonTool::hidePreviewLine()
{
  preview_line_->clear();
}

Ogre::ManualObject * PolygonTool::createVertexMarker(
  const Ogre::Vector3 & pos, float radius, const Ogre::ColourValue & color)
{
  auto * obj = scene_manager_->createManualObject();
  obj->setDynamic(false);

  const int segments = 12;
  obj->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_STRIP);
  for (int i = 0; i <= segments; ++i) {
    float angle = 2.0f * Ogre::Math::PI * static_cast<float>(i) / static_cast<float>(segments);
    float x = pos.x + radius * std::cos(angle);
    float y = pos.y + radius * std::sin(angle);
    obj->position(x, y, pos.z + 0.02f);
    obj->colour(color);
  }
  obj->end();

  return obj;
}

}  // namespace rviz_polygon_tool

PLUGINLIB_EXPORT_CLASS(rviz_polygon_tool::PolygonTool, rviz_common::Tool)
