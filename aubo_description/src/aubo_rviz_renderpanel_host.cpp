#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <sstream>
#include <vector>

#include <QApplication>
#include <QMainWindow>
#include <QSizePolicy>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/panel_dock_widget.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/window_manager_interface.hpp>
#include <rviz_rendering/render_window.hpp>

class AuboRenderPanelHost final
  : public QMainWindow,
    public rviz_common::WindowManagerInterface
{
public:
  AuboRenderPanelHost()
  {
    setWindowFlags(Qt::Window | Qt::FramelessWindowHint);
    setWindowTitle("AUBO RViz RenderPanel Host");
    const char * width_value = std::getenv("AUBO_RVIZ_WIDTH");
    const char * height_value = std::getenv("AUBO_RVIZ_HEIGHT");
    const int initial_width =
      width_value != nullptr ? std::max(1, std::atoi(width_value)) : 1200;
    const int initial_height =
      height_value != nullptr ? std::max(1, std::atoi(height_value)) : 800;
    resize(initial_width, initial_height);
    setMinimumSize(1, 1);

    auto * central = new QWidget(this);
    central->setAttribute(Qt::WA_StyledBackground, true);
    central->setStyleSheet(
      "QWidget { background-color:#050A10; border:0px; padding:0px; }");
    central->setMinimumSize(1, 1);
    auto * layout = new QVBoxLayout(central);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    render_panel_ = new rviz_common::RenderPanel(central);
    render_panel_->setAttribute(Qt::WA_StyledBackground, true);
    render_panel_->setStyleSheet(
      "QWidget { background-color:#050A10; border:0px; padding:0px; }");
    render_panel_->setMinimumSize(1, 1);
    render_panel_->setSizePolicy(
      QSizePolicy::Expanding, QSizePolicy::Expanding);
    layout->addWidget(render_panel_);
    setCentralWidget(central);
  }

  void initializeRviz()
  {
    if (manager_ != nullptr) {
      return;
    }

    QApplication::processEvents();
    render_panel_->getRenderWindow()->initialize();

    ros_node_ =
      std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>(
      "aubo_rviz_renderpanel");
    const auto node = ros_node_->get_raw_node();

    manager_ = new rviz_common::VisualizationManager(
      render_panel_, ros_node_, this, node->get_clock());
    render_panel_->initialize(manager_);
    manager_->initialize();
    manager_->setFixedFrame("world");

    auto * grid = manager_->createDisplay(
      "rviz_default_plugins/Grid", "Grid", true);
    if (grid == nullptr) {
      throw std::runtime_error("Could not create RViz Grid display.");
    }

    auto * world_axes = manager_->createDisplay(
      "rviz_default_plugins/Axes", "World Coordinate Axes", true);
    if (world_axes == nullptr) {
      throw std::runtime_error("Could not create RViz world Axes display.");
    }
    if (auto * reference_frame = world_axes->subProp("Reference Frame")) {
      reference_frame->setValue("world");
    }
    if (auto * length = world_axes->subProp("Length")) {
      length->setValue(0.5);
    }
    if (auto * radius = world_axes->subProp("Radius")) {
      radius->setValue(0.02);
    }

    const char * robots_value = std::getenv("AUBO_RVIZ_ROBOTS");
    if (robots_value != nullptr && robots_value[0] != '\0') {
      std::stringstream robot_stream(robots_value);
      std::string robot_id;
      while (std::getline(robot_stream, robot_id, ',')) {
        if (robot_id.empty()) {
          continue;
        }
        const std::string prefix = "robot" + robot_id + "_";
        auto * robot = manager_->createDisplay(
          "rviz_default_plugins/RobotModel",
          QString::fromStdString("AUBO Robot " + robot_id),
          true);
        if (robot == nullptr) {
          throw std::runtime_error("Could not create an AUBO RobotModel display.");
        }
        if (auto * source = robot->subProp("Description Source")) {
          source->setValue("Topic");
        }
        if (auto * topic = robot->subProp("Description Topic")) {
          topic->setValue(QString::fromStdString("/robot" + robot_id + "/robot_description"));
        }
        if (auto * tf_prefix = robot->subProp("TF Prefix")) {
          tf_prefix->setValue(QString::fromStdString(prefix));
        }
      }
    } else {
      auto * robot = manager_->createDisplay(
        "rviz_default_plugins/RobotModel", "AUBO Robot Model", true);
      if (robot == nullptr) {
        throw std::runtime_error("Could not create AUBO RobotModel display.");
      }
      if (auto * source = robot->subProp("Description Source")) {
        source->setValue("Topic");
      }
      if (auto * topic = robot->subProp("Description Topic")) {
        topic->setValue("/robot_description");
      }
    }


    const char * marker_topics_value = std::getenv("AUBO_RVIZ_MARKER_TOPICS");
    if (marker_topics_value != nullptr && marker_topics_value[0] != '\0') {
      std::stringstream marker_stream(marker_topics_value);
      std::stringstream robot_id_stream(
        std::getenv("AUBO_RVIZ_ROBOT_IDS") != nullptr ?
        std::getenv("AUBO_RVIZ_ROBOT_IDS") : "");
      std::string marker_topic;
      std::string robot_id;
      while (std::getline(marker_stream, marker_topic, ',')) {
        if (marker_topic.empty()) {
          continue;
        }
        if (!std::getline(robot_id_stream, robot_id, ',')) {
          robot_id = std::to_string(1);
        }
        auto * markers = manager_->createDisplay(
          "rviz_default_plugins/MarkerArray",
          QString::fromStdString("Robot " + robot_id + " Product and Trajectory"),
          true);
        if (markers == nullptr) {
          throw std::runtime_error("Could not create an RViz MarkerArray display.");
        }
        // Use the RViz display API so the topic-change callback creates
        // the MarkerArray subscription for this topic.
        markers->setTopic(
          QString::fromStdString(marker_topic),
          "visualization_msgs/msg/MarkerArray");
        markers->setEnabled(false);
        markers->setEnabled(true);
      }
    }

    // Load MoveIt's native Motion Planning display into this RenderPanel.
    auto * motion_planning = manager_->createDisplay(
      "moveit_rviz_plugin/MotionPlanning", "MoveIt Motion Planning", true);
    if (motion_planning == nullptr) {
      throw std::runtime_error(
        "Could not create the MoveIt MotionPlanning display. "
        "Check that moveit_ros_visualization is installed.");
    }

    auto * move_camera =
      manager_->getToolManager()->addTool("rviz_default_plugins/MoveCamera");
    manager_->getToolManager()->setDefaultTool(move_camera);
    manager_->getToolManager()->setCurrentTool(move_camera);

    if (auto * view = manager_->getViewManager()->getCurrent()) {
      if (auto * distance = view->subProp("Distance")) {
        distance->setValue(1.8);
      }
      const char * target_frame_value = std::getenv("AUBO_RVIZ_TARGET_FRAME");
      if (auto * target_frame = view->subProp("Target Frame")) {
        target_frame->setValue(
          target_frame_value != nullptr && target_frame_value[0] != '\0' ?
          target_frame_value : "base_link");
      }
      const char * camera_distance_value =
        std::getenv("AUBO_RVIZ_CAMERA_DISTANCE");
      if (camera_distance_value != nullptr) {
        if (auto * distance = view->subProp("Distance")) {
          distance->setValue(std::max(0.1, std::atof(camera_distance_value)));
        }
      }
    }

    manager_->startUpdate();
    RCLCPP_INFO(
      node->get_logger(),
      "AUBO RViz RenderPanel initialized. Fixed frame: %s",
      manager_->getFixedFrame().toStdString().c_str());
  }

  ~AuboRenderPanelHost() override
  {
    if (manager_ != nullptr) {
      manager_->stopUpdate();
      delete manager_;
      manager_ = nullptr;
    }
    render_panel_ = nullptr;
  }

  QWidget * getParentWindow() override
  {
    return this;
  }

  rviz_common::PanelDockWidget * addPane(
    const QString & name, QWidget * pane, Qt::DockWidgetArea area, bool) override
  {
    if (pane == nullptr) {
      return nullptr;
    }

    auto * dock = new rviz_common::PanelDockWidget(name);
    dock->setObjectName(name);
    dock->setContentWidget(pane);
    addDockWidget(area, dock);

    // Keep the MoveIt controls inside the existing HMI window.
    dock->setFloating(false);
    dock->show();
    return dock;
  }

  void setStatus(const QString &) override
  {
  }

private:
  rviz_common::RenderPanel * render_panel_{nullptr};
  rviz_common::VisualizationManager * manager_{nullptr};
  std::shared_ptr<rviz_common::ros_integration::RosNodeAbstraction> ros_node_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);

  try {
    AuboRenderPanelHost window;
    window.show();
    QApplication::processEvents();

    const char * window_id_file =
      std::getenv("AUBO_RVIZ_WINDOW_ID_FILE");
    if (window_id_file != nullptr && window_id_file[0] != '\0') {
      std::ofstream output(window_id_file, std::ios::trunc);
      if (!output.is_open()) {
        throw std::runtime_error(
          std::string("Could not write RViz window ID file: ") + window_id_file);
      }
      output << static_cast<unsigned long>(window.winId()) << std::endl;
    }

    window.initializeRviz();
    const int result = app.exec();
    rclcpp::shutdown();
    return result;
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      rclcpp::get_logger("aubo_rviz_renderpanel"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
}
