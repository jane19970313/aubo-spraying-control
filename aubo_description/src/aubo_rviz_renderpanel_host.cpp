#include <cstdlib>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include <QApplication>
#include <QColor>
#include <QMainWindow>
#include <QPalette>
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
    resize(1200, 800);
    setMinimumSize(1, 1);

    // Remove the default Qt light palette and every widget frame around RViz.
    setStyleSheet(
      "QMainWindow, QWidget {"
      " background-color: #050A10;"
      " border: 0px;"
      " padding: 0px;"
      " margin: 0px;"
      "}"
    );
    QPalette dark_palette = palette();
    dark_palette.setColor(QPalette::Window, QColor("#050A10"));
    dark_palette.setColor(QPalette::Base, QColor("#050A10"));
    setPalette(dark_palette);
    setAutoFillBackground(false);

    auto * central = new QWidget(this);
    central->setContentsMargins(0, 0, 0, 0);
    central->setAutoFillBackground(false);
    auto * layout = new QVBoxLayout(central);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    render_panel_ = new rviz_common::RenderPanel(central);
    render_panel_->setStyleSheet(
      "QWidget { background-color: #050A10; border: 0px; padding: 0px; margin: 0px; }"
    );
    render_panel_->setAutoFillBackground(false);
    render_panel_->setContentsMargins(0, 0, 0, 0);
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

    auto * robot = manager_->createDisplay(
      "rviz_default_plugins/RobotModel", "AUBO Robot Model", true);
    if (robot == nullptr) {
      throw std::runtime_error("Could not create AUBO RobotModel display.");
    }

    auto * description_source = robot->subProp("Description Source");
    if (description_source != nullptr) {
      description_source->setValue("Topic");
    }
    auto * description_topic = robot->subProp("Description Topic");
    if (description_topic != nullptr) {
      description_topic->setValue("/robot_description");
    }

    auto * move_camera =
      manager_->getToolManager()->addTool("rviz_default_plugins/MoveCamera");
    manager_->getToolManager()->setDefaultTool(move_camera);
    manager_->getToolManager()->setCurrentTool(move_camera);

    if (auto * view = manager_->getViewManager()->getCurrent()) {
      if (auto * distance = view->subProp("Distance")) {
        distance->setValue(1.8);
      }
      if (auto * target_frame = view->subProp("Target Frame")) {
        target_frame->setValue("base_link");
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
    const QString &, QWidget *, Qt::DockWidgetArea, bool) override
  {
    return nullptr;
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
