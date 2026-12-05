#ifndef YLR1D_HMI__PANELS__ALGORITHM_PANEL_HPP_
#define YLR1D_HMI__PANELS__ALGORITHM_PANEL_HPP_

// 算法层 HMI 面板：单窗口 + 5 个标签页，每个控制器（steering/wheels/torso/
// left_arm/right_arm）一个标签页，监视各自 /ctrl/<组>/* 5 接口是否正常并展示
// 消息内容（AlgorithmGroupTab 模板实例化，组类别消息按三族传入）。
#include <rclcpp/rclcpp.hpp>

#include <QTabWidget>
#include <QWidget>

#include <memory>

namespace ylr1d_hmi {

/// 算法层 HMI 面板：单窗口 + 5 个控制器标签页（AlgorithmGroupTab 模板实例化）。
class AlgorithmPanel : public QWidget {
  Q_OBJECT
public:
  explicit AlgorithmPanel(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private:
  rclcpp::Node::SharedPtr node_;
  QTabWidget * tabs_{nullptr};
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__ALGORITHM_PANEL_HPP_
