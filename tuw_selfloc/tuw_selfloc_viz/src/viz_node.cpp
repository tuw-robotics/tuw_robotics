#include "tuw_selfloc_viz/viz_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include <FL/Fl.H>
#include <FL/Fl_Window.H>
#include <mgl2/fltk.h>
#include <mgl2/mgl.h>

#include <rclcpp_components/register_node_macro.hpp>

using namespace tuw_selfloc_viz;

namespace
{
/// connects the MathGL window to VizNode::draw_scene()
class Drawer : public mglDraw
{
public:
  explicit Drawer(VizNode * node) : node_(node) {}
  int Draw(mglGraph * gr) override
  {
    node_->draw_scene(gr);
    return 0;
  }

private:
  VizNode * node_;
};
}  // namespace

VizNode::VizNode(const rclcpp::NodeOptions & options)
: Node("viz", options)
{
  sub_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "pose", 10, std::bind(&VizNode::callback_pose, this, std::placeholders::_1));
  thread_draw_ = std::thread(&VizNode::draw, this);
}

VizNode::~VizNode()
{
  running_ = false;
  if (thread_draw_.joinable()) {
    thread_draw_.join();
  }
}

void VizNode::callback_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(mutex_draw_);
    pose_ = msg;
  }
  updated_ = true;
}

void VizNode::draw()
{
  if (std::getenv("DISPLAY") == nullptr && std::getenv("WAYLAND_DISPLAY") == nullptr) {
    RCLCPP_WARN(get_logger(), "no DISPLAY, plot window disabled");
    return;
  }

  Drawer drawer(this);
  mglFLTK window(&drawer, "tuw_selfloc_viz");
  window.SetSize(600, 600);  // square drawing area
  window.WndSize(670, 720);  // drawing area plus the MathGL tool bars
  auto * fl_window = static_cast<Fl_Window *>(window.Window());

  while (running_) {
    if (updated_.exchange(false)) {
      window.Update();
    }
    Fl::wait(0.05);
    if (fl_window == nullptr || !fl_window->shown()) {
      RCLCPP_INFO(get_logger(), "plot window closed");
      break;
    }
  }
  if (fl_window != nullptr) {
    fl_window->hide();
  }
  Fl::wait(0.0);
}

void VizNode::draw_scene(mglGraph * gr)
{
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose;
  {
    std::lock_guard<std::mutex> lock(mutex_draw_);
    pose = pose_;
  }

  gr->Clf();
  gr->SetFontSize(3);
  gr->SetArrowSize(0.4);
  gr->SetRanges(kAreaMin, kAreaMax, kAreaMin, kAreaMax);
  gr->SetTicks('x', kGridStep, 0);
  gr->SetTicks('y', kGridStep, 0);
  gr->Aspect(1, 1);  // equal scale in x and y
  gr->Grid("xy", "h=");
  gr->Box();
  gr->Axis("xy");
  gr->Label('x', "x [m]", 0);
  gr->Label('y', "y [m]", 0);

  if (!pose) {
    gr->Puts(mglPoint(0, 0), "waiting for pose", ":C", 4);
    return;
  }

  const auto & p = pose->pose.pose;
  const double x = p.position.x;
  const double y = p.position.y;
  const auto & q = p.orientation;
  const double theta = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  // uncertainty of x, y as ellipse (eigen decomposition of the 2x2 covariance)
  const auto & c = pose->pose.covariance;  // row-major 6x6: x, y, z, roll, pitch, yaw
  const double sxx = c[0], sxy = c[1], syy = c[7];
  const double mean = 0.5 * (sxx + syy);
  const double diff = std::sqrt(0.25 * (sxx - syy) * (sxx - syy) + sxy * sxy);
  const double a = kEllipseSigma * std::sqrt(std::max(0.0, mean + diff));
  const double b = kEllipseSigma * std::sqrt(std::max(0.0, mean - diff));
  const double phi = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  const int n = 72;
  mglData ex(n + 1), ey(n + 1);
  for (int i = 0; i <= n; i++) {
    const double t = 2.0 * M_PI * i / n;
    const double u = a * std::cos(t), v = b * std::sin(t);
    ex.a[i] = x + std::cos(phi) * u - std::sin(phi) * v;
    ey.a[i] = y + std::sin(phi) * u + std::cos(phi) * v;
  }
  gr->Plot(ex, ey, "b1");

  // pose as arrow
  gr->Line(mglPoint(x, y), mglPoint(x + kArrowLength * std::cos(theta), y + kArrowLength * std::sin(theta)), "r2A");
}

RCLCPP_COMPONENTS_REGISTER_NODE(tuw_selfloc_viz::VizNode)
