#ifndef TUW_SELFLOC__EKF2D_PLOT_HPP_
#define TUW_SELFLOC__EKF2D_PLOT_HPP_

#include <atomic>
#include <mutex>
#include <vector>

#include "tuw_selfloc/ekf2d.hpp"

class mglGraph;

namespace tuw_selfloc
{
/**
 * EKF2D with plotting functionality.
 * Behaves exactly like EKF2D. draw() opens a MathGL (FLTK) window that shows in a square area
 * of -2 m to 2 m in x and y:
 *   - the robot pose as an arrow and its x, y uncertainty as 2 sigma ellipse
 *   - the known markers (set_known_markers()) with their face direction and id
 *   - the measurements of the last filter step, placed in the map with the pose before the correction
 *     (green: applied, red: rejected)
 *
 * Threads:
 *   draw()   runs in its own thread, all window (FLTK) calls stay in this thread
 *   update() is called by the filter user after each filter step, it copies the state for drawing
 *   stop()   can be called from any thread, draw() closes the window and returns
 */
class EKF2DPlot : public EKF2D
{
public:
  /// known marker for drawing
  struct KnownMarker
  {
    int id = -1;
    Vec3 pose = Vec3::Zero();  ///< x, y, yaw (direction the marker face is looking to)
  };

  EKF2DPlot();

  /// sets the known markers to draw
  void set_known_markers(const std::vector<KnownMarker> & markers);

  /// records the measurement for drawing and calls EKF2D::correct()
  Result correct(const Measurement & z, const Landmark & landmark, const MeasurementNoise & noise, double * mahalanobis2 = nullptr) override;

  /// opens the plot window and redraws it after every update() until stop() is called or the window is closed
  void draw() override;

  /// copies the current state and the measurements since the last update() for drawing
  void update() override;

  /// stops draw(), can be called from any thread
  void stop();

  /// draws the scene, used by the window
  void draw_scene(mglGraph * gr);

private:
  static constexpr double kAreaMin = -2.0;    ///< [m] plotted area in x and y
  static constexpr double kAreaMax = 2.0;     ///< [m]
  static constexpr double kGridStep = 0.5;    ///< [m] distance between grid lines
  static constexpr double kArrowLength = 0.3; ///< [m] length of the pose arrow
  static constexpr double kMarkerFaceLength = 0.15;  ///< [m] length of the marker face direction line
  static constexpr double kEllipseSigma = 2.0;       ///< size of the uncertainty ellipse in standard deviations

  /// measurement placed in the map
  struct MeasurementPlot
  {
    Vec3 robot = Vec3::Zero();   ///< robot pose used to place the measurement (before the correction)
    Vec3 marker = Vec3::Zero();  ///< measured marker x, y and face direction in the map
    bool applied = false;        ///< used by the filter or rejected
  };

  // filled by correct(), moved to measurements_draw_ by update(), both run in the thread of the filter user
  std::vector<MeasurementPlot> measurements_pending_;

  std::mutex mutex_draw_;           ///< guards the *_draw_ members
  Vec3 mu_draw_ = Vec3::Zero();     ///< copy of the state for drawing
  Mat3 sigma_draw_ = Mat3::Zero();
  std::vector<KnownMarker> known_markers_draw_;
  std::vector<MeasurementPlot> measurements_draw_;
  std::atomic<bool> running_{true}; ///< false: draw() returns
  std::atomic<bool> updated_{true}; ///< true: the window needs a redraw
};

}  // namespace tuw_selfloc
#endif  // TUW_SELFLOC__EKF2D_PLOT_HPP_
