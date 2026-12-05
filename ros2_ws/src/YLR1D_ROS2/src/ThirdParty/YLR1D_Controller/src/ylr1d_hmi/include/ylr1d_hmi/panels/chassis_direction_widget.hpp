#ifndef YLR1D_HMI__PANELS__CHASSIS_DIRECTION_WIDGET_HPP_
#define YLR1D_HMI__PANELS__CHASSIS_DIRECTION_WIDGET_HPP_

// 底盘运动方向可视化（独立抽取，2026-08-16）：平移直线箭头 / 旋转圆弧箭头 / 停车方块。
// 原内嵌于 translate_panel.hpp，现独立供 translate 面板与规划 plan 面板共用
// （plan 面板把 nav2 /cmd_vel 映射成 mode/direction/speed 后复用本 widget 展示运动）。

#include <QWidget>
#include <QColor>
#include <QPointF>

class QPaintEvent;
class QPainter;

namespace ylr1d_hmi {

class ChassisDirectionWidget : public QWidget {
public:
  explicit ChassisDirectionWidget(QWidget * parent = nullptr);
  void setParams(int mode, double direction, double speed);  // mode 0/1/2 同 ChassisMove

protected:
  void paintEvent(QPaintEvent *) override;

private:
  static void drawLineArrow(QPainter & p, const QPointF & from, const QPointF & to,
                            const QColor & color);
  static void drawArcArrow(QPainter & p, const QPointF & center, double radius,
                           int start16, int sweep16, const QColor & color);

  int mode_{2};
  double direction_{0.0};
  double speed_{0.0};
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__CHASSIS_DIRECTION_WIDGET_HPP_