#include "tuw_selfloc/ekf2d_plot.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

#include <FL/Fl.H>
#include <FL/Fl_Window.H>
#include <mgl2/fltk.h>
#include <mgl2/mgl.h>

#include <Eigen/Eigenvalues>

using namespace tuw_selfloc;

namespace
{
/// connects the MathGL window to EKF2DPlot::draw_scene()
class Drawer : public mglDraw
{
public:
  explicit Drawer(EKF2DPlot * plot) : plot_(plot) {}
  int Draw(mglGraph * gr) override
  {
    plot_->draw_scene(gr);
    return 0;
  }

private:
  EKF2DPlot * plot_;
};
}  // namespace

EKF2DPlot::EKF2DPlot()
: EKF2D()
{
}

void EKF2DPlot::draw()
{
  if (std::getenv("DISPLAY") == nullptr) {
    std::cerr << "EKF2DPlot: no DISPLAY, plot window disabled" << std::endl;
    return;
  }

  Drawer drawer(this);
  mglFLTK window(&drawer, "tuw_selfloc EKF2D");
  window.SetSize(600, 600);  // square drawing area
  window.WndSize(670, 720);  // drawing area plus the MathGL tool bars
  auto * fl_window = static_cast<Fl_Window *>(window.Window());

  while (running_) {
    if (updated_.exchange(false)) {
      window.Update();
    }
    Fl::wait(0.05);
    if (fl_window == nullptr || !fl_window->shown()) {
      break;  // window closed by the user
    }
  }
  if (fl_window != nullptr) {
    fl_window->hide();
  }
  Fl::wait(0.0);
}

void EKF2DPlot::set_known_markers(const std::vector<KnownMarker> & markers)
{
  {
    std::lock_guard<std::mutex> lock(mutex_draw_);
    known_markers_draw_ = markers;
  }
  updated_ = true;
}

EKF2D::Result EKF2DPlot::correct(const Measurement & z, const Landmark & landmark, const MeasurementNoise & noise, double * mahalanobis2)
{
  // place the measurement in the map with the pose before the correction
  MeasurementPlot m;
  m.robot = mu();
  const double direction = m.robot[2] + z.bearing;
  m.marker[0] = m.robot[0] + z.range * std::cos(direction);
  m.marker[1] = m.robot[1] + z.range * std::sin(direction);
  m.marker[2] = normalize_angle(m.robot[2] + z.orientation);

  const Result result = EKF2D::correct(z, landmark, noise, mahalanobis2);
  m.applied = (result == Result::applied);
  measurements_pending_.push_back(m);
  return result;
}

void EKF2DPlot::update()
{
  EKF2D::update();
  {
    std::lock_guard<std::mutex> lock(mutex_draw_);
    mu_draw_ = mu();
    sigma_draw_ = sigma();
    measurements_draw_.swap(measurements_pending_);
  }
  measurements_pending_.clear();
  updated_ = true;
}

void EKF2DPlot::stop()
{
  running_ = false;
}

void EKF2DPlot::draw_scene(mglGraph * gr)
{
  Vec3 mu;
  Mat3 sigma;
  std::vector<KnownMarker> known_markers;
  std::vector<MeasurementPlot> measurements;
  {
    std::lock_guard<std::mutex> lock(mutex_draw_);
    mu = mu_draw_;
    sigma = sigma_draw_;
    known_markers = known_markers_draw_;
    measurements = measurements_draw_;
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

  // known markers: square, face direction and id
  for (const auto & k : known_markers) {
    const double kx = k.pose[0];
    const double ky = k.pose[1];
    gr->Line(
      mglPoint(kx, ky), mglPoint(kx + kMarkerFaceLength * std::cos(k.pose[2]), ky + kMarkerFaceLength * std::sin(k.pose[2])), "k1");
    gr->Mark(mglPoint(kx, ky), "ks");
    gr->Puts(mglPoint(kx - 0.12 * std::cos(k.pose[2]), ky - 0.12 * std::sin(k.pose[2])), std::to_string(k.id).c_str(), ":C", 3);
  }

  // measurements: line from the robot to the measured marker position and the measured face direction
  for (const auto & m : measurements) {
    const char * line_style = m.applied ? "g1;" : "r1;";
    const char * face_style = m.applied ? "g2" : "r2";
    const char * mark_style = m.applied ? "g+" : "r+";
    gr->Line(mglPoint(m.robot[0], m.robot[1]), mglPoint(m.marker[0], m.marker[1]), line_style);
    gr->Line(
      mglPoint(m.marker[0], m.marker[1]),
      mglPoint(m.marker[0] + kMarkerFaceLength * std::cos(m.marker[2]), m.marker[1] + kMarkerFaceLength * std::sin(m.marker[2])),
      face_style);
    gr->Mark(mglPoint(m.marker[0], m.marker[1]), mark_style);
  }

  // uncertainty of x, y as ellipse
  const double x = mu[0];
  const double y = mu[1];
  const double theta = mu[2];
  {
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(sigma.topLeftCorner<2, 2>());
    const Eigen::Vector2d axes = kEllipseSigma * eig.eigenvalues().cwiseMax(0.0).cwiseSqrt();
    const Eigen::Matrix2d & r = eig.eigenvectors();
    const int n = 72;
    mglData ex(n + 1), ey(n + 1);
    for (int i = 0; i <= n; i++) {
      const double t = 2.0 * M_PI * i / n;
      const Eigen::Vector2d p = r * Eigen::Vector2d(axes[0] * std::cos(t), axes[1] * std::sin(t));
      ex.a[i] = x + p[0];
      ey.a[i] = y + p[1];
    }
    gr->Plot(ex, ey, "b1");
  }

  // robot pose as arrow
  gr->Line(
    mglPoint(x, y), mglPoint(x + kArrowLength * std::cos(theta), y + kArrowLength * std::sin(theta)), "r2A");
}
