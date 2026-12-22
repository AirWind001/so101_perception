// Read-only RViz frontend. The hardware and MoveGroup separately disable execution.
#include <QApplication>
#include <rclcpp/utilities.hpp>
#include <vector>
#include <QAbstractButton>
#include <QMainWindow>
#include <QStatusBar>
#include <QTimer>
#include <QMetaObject>
#include <cstdio>
#include <rviz_common/visualizer_app.hpp>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>

namespace {
class PlanningOnly : public QObject {
  bool eventFilter(QObject* obj, QEvent* event) override {
    if (event->type()==QEvent::Show) {
      if (auto* button=qobject_cast<QAbstractButton*>(obj)) {
        QString label=button->text();
        label.remove('&');
        if (label.contains("Execute", Qt::CaseInsensitive) || label.trimmed()=="Stop") {
          button->hide();
          std::fprintf(stderr,"Planning only: hidden control %s\n",qPrintable(label.trimmed()));
        }
      }
    }
    return false;
  }
};
}

int main(int argc,char** argv) {
  // Qt parses only the viewer flags. The ROS client still receives the
  // complete launch arguments, including joint-state remapping.
  auto args=rclcpp::remove_ros_arguments(argc,argv);
  std::vector<char*> qt;
  for (auto& arg : args) qt.push_back(arg.data());
  int count=static_cast<int>(qt.size());
  qt.push_back(nullptr);
  QApplication app(count,qt.data());
  PlanningOnly filter;
  app.installEventFilter(&filter);
  rviz_common::VisualizerApp viewer(
    std::make_unique<rviz_common::ros_integration::RosClientAbstraction>());
  viewer.setApp(&app);
  if (!viewer.init(argc,argv)) return 1;
  // The ROS signal handler also wakes pending service waits during startup.
  // Queue exit on the GUI thread and avoid a modal save dialog on SIGINT.
  rclcpp::on_shutdown([] {
    if (auto* gui=QCoreApplication::instance())
      QMetaObject::invokeMethod(gui, [] { QCoreApplication::exit(0); }, Qt::QueuedConnection);
  });
  QTimer timer;
  QObject::connect(&timer,&QTimer::timeout,[]() {
    for (auto* widget : QApplication::topLevelWidgets()) {
      auto* frame=qobject_cast<QMainWindow*>(widget);
      if (!frame || !frame->isVisible()) continue;
      const QString title="SO-101   |   READ ONLY   |   Plan and preview only[*]";
      if (frame->windowTitle()!=title) frame->setWindowTitle(title);
      frame->statusBar()->showMessage("READ ONLY    Live joint feedback    /    Execution disabled");
    }
  });
  timer.start(250);
  return app.exec();
}
