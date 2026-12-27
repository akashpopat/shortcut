#pragma once

#include "routing/route_weight.hpp"
#include "routing/vehicle_mask.hpp"

#include "routing_common/num_mwm_id.hpp"
#include "routing_common/vehicle_model.hpp"

#include "traffic/speed_groups.hpp"

#include "geometry/latlon.hpp"
#include "geometry/point_with_altitude.hpp"

#include <algorithm>
#include <memory>
#include <optional>

#include "3party/ankerl/unordered_dense.h"

class DataSource;

namespace routing
{
class RoadGeometry;
class Segment;
class TrafficStash;

class EdgeEstimator
{
public:
  /**
   * @brief The purpose for which cost calculations are to be used.
   *
   * A number of cost estimation functions take `Purpose` as an argument and may return different
   * values depending on the value of that argument.
   */
  enum class Purpose
  {
    /** @brief Indicates that cost calculations are for the purpose of choosing the best route. */
    Weight,
    /**
     * @brief Indicates that cost calculations are for the purpose of calculating the estimated time
     * of arrival.
     */
    ETA
  };

  /// \brief Calculation strategy. Normal — full road model (speed, traffic, penalties, climb).
  /// DistanceBiased — roads whose Normal weight speed is at or above the per-vehicle
  /// |distanceBiasCapSpeedKMpH| are ranked purely by distance (weight = distance / cap), while
  /// slower roads keep their Normal weight, so the search yields the shortest chain of reasonable
  /// roads without gaining from segments the model considers unreasonably slow (tracks, footways,
  /// steps, bad surfaces — see issue #12953). Weights never drop below distance / cap and thus
  /// below distance / GetMaxWeightSpeedMpS(), so CalcHeuristic() stays admissible and may even
  /// divide by the cap where no faster-priced edges exist (see |tightAllowed| there).
  /// Non-segment penalties applied at the graph layer (u-turn, ferry, etc. in
  /// IndexGraph::CalculateEdgeWeight) still take effect. Used to compute a reasonable,
  /// distance-biased alternative alongside the normal route.
  enum class Strategy
  {
    Normal,
    DistanceBiased
  };

  /**
   * @brief Indicates the mode in which the router is operating.
   *
   * The mode controls some aspects of router behavior, such as asking for additional maps or how
   * checkpoints are matched to nearby segments.
   */
  enum Mode
  {
    /**
     * Router mode for navigation, i.e. user-initiated route guidance.
     */
    Navigation,
    /**
     * Router mode for location decoding.
     */
    Decoding
  };

  /**
   * @brief Constructs a new `EdgeEstimator`.
   *
   * @param vehicleType The vehicle type.
   * @param maxWeightSpeedKMpH The maximum speed for the vehicle on a road.
   * @param distanceBiasCapSpeedKMpH Roads at or above this weight speed tie by distance under
   * Strategy::DistanceBiased, see ApplyStrategy().
   * @param offroadSpeedKMpH The maximum speed for the vehicle on an off-road link.
   * @param dataSourcePtr
   * @param numMwmIds
   */
  EdgeEstimator(VehicleType vehicleType, double maxWeightSpeedKMpH, double distanceBiasCapSpeedKMpH,
                SpeedKMpH const & offroadSpeedKMpH, DataSource * dataSourcePtr = nullptr,
                std::shared_ptr<NumMwmIds> numMwmIds = nullptr);
  virtual ~EdgeEstimator() = default;

  /// |tightHeuristicAllowed| == false keeps CalcHeuristic() on the loose max-speed bound even under
  /// DistanceBiased. Needed when guides are attached: guides edges are priced at max speed
  /// (see GuidesGraph::CalcSegmentWeight), i.e. cheaper per meter than the cap.
  void SetStrategy(Strategy strategy, bool tightHeuristicAllowed = true)
  {
    m_strategy = strategy;
    m_tightHeuristicAllowed = tightHeuristicAllowed;
  }
  Strategy GetStrategy() const { return m_strategy; }

  /**
   * @brief Calculates the heuristic for two points.
   *
   * The heuristic is used by the A* routing algorithm when choosing the next point to examine. It
   * must be less than, or equal to, the lowest possible cost of traveling from one point to the
   * other. Zero is an admissible heuristic, but effectively downgrades the A* algorithm to behave
   * exactly like the Dijkstra algorithm, of which A* is an improved version. A good heuristic is as
   * close as possible to the actual cost, without violating the aforementioned requirement.
   *
   * @param from The start point for the part of the route for which the heuristic is to be calculated.
   * Under Strategy::DistanceBiased every estimator weight is >= distance / cap, so when the caller
   * guarantees the search sees no edges priced by other models (leap edges and precomputed cross-mwm
   * weights in WorldGraphMode::LeapsOnly, guides edges — see SetStrategy), `tightAllowed` == true
   * divides by the cap instead, keeping the heuristic admissible while much tighter.
   *
   * @param from The start point for the part of the route for which the heuristic is to be calculated.
   * @param to The destination point for the part of the route for which the heuristic is to be calculated.
   * @param tightAllowed Whether the tight DistanceBiased bound may be used (see above).
   * @return The heuristic, expressed as travel time in seconds.
   */
  double CalcHeuristic(ms::LatLon const & from, ms::LatLon const & to, bool tightAllowed = false) const;

  /**
   * @brief Estimates travel time between two points along a leap (fake) edge using real features.
   *
   * Estimates time in seconds it takes to go from point `from` to point `to` along a leap (fake)
   * edge `from`-`to` using real features.
   *
   * Note 1. The result of the method should be used if it is necessary to add a leap (fake) edge
   * (`from`, `to`) in road graph.
   *
   * Note 2. In WorldGraphMode::LeapsOnly, `CalcHeuristic(from, to)` must be less than or equal to
   * this result. The loose max-speed heuristic used in that mode provides this bound.
   *
   * Note 3. It is assumed here that `CalcLeapWeight(p1, p2) == CalcLeapWeight(p2, p1)`.
   *
   * @param from The start point.
   * @param to The destination point.
   * @param mwmId
   * @return Travel time in seconds.
   */
  double CalcLeapWeight(ms::LatLon const & from, ms::LatLon const & to, NumMwmId mwmId = kFakeNumMwmId);

  /**
   * @brief Returns the maximum speed this `EdgeEstimator` instance assumes for any road.
   * @return The speed in m/s.
   */
  double GetMaxWeightSpeedMpS() const;

  /**
   * @brief Estimates travel time between two points along a direct fake edge.
   *
   * Estimates time in seconds it takes to go from point `from` to point `to` along direct fake edge.
   *
   * @param from The start point.
   * @param to The destination point.
   * @param purpose The purpose for which the result is to be used.
   * @return Travel time in seconds.
   */
  virtual double CalcOffroad(ms::LatLon const & from, ms::LatLon const & to, Purpose purpose) const;

  /**
   * @brief Returns the travel time along a segment.
   *
   * @param segment The segment.
   * @param road The road geometry (speed, restrictions, points) for the road which the segment is a part of.
   * @param purpose The purpose for which the result is to be used.
   * @param weightToSegment The time needed to reach `segment`, can be used if travel time along the segment
   * depends on when it is reached.
   * @return Travel time in seconds.
   */
  virtual double CalcSegmentWeight(Segment const & segment, RoadGeometry const & road, Purpose purpose,
                                   std::optional<double> const & weightToSegment = std::nullopt) const = 0;

  /**
   * @brief Returns the penalty for making a U turn.
   *
   * The penalty is a fixed amount of time, determined by the implementation.
   *
   * U turns are determined and the penalty is applied in `IndexGraph::GetPenalties()`,
   * in (`index_graph.cpp`). Actual U turn detection is deferred to `IsUTurn()` in the same file.
   *
   * @param purpose The purpose for which the result is to be used.
   * @return The penalty in seconds.
   */
  virtual double GetUTurnPenalty(Purpose purpose) const = 0;
  
  virtual double GetTurnPenalty(Purpose purpose, double angle, RoadGeometry const & from_road,
                                RoadGeometry const & to_road, bool is_left_hand_traffic = false) const = 0;

  /**
   * @brief Returns the penalty for using a ferry or rail transit link.
   *
   * The penalty is a fixed amount of time, determined by the implementation. It applies once per
   * link, hence it needs to cover the sum of the time for boarding and unboarding.
   *
   * @param purpose The purpose for which the result is to be used.
   * @return The penalty in seconds.
   */
  virtual double GetFerryLandingPenalty(Purpose purpose) const = 0;

  /**
   * @brief Calculates penalties for moving from `u` to `v`.
   *
   * The default implementation returns zero penalty. Descendants can override this method to return
   * a penalty of their choice between any two segments.
   *
   * This penalty applies on top of all other penalties.
   *
   * @param purpose The purpose for which the weight is being calculated (choosing the best route
   * or calculating ETA)
   * @param u
   * @param v
   * @param weight Segment weight of `v`
   */
  virtual double GetTransitionPenalty(EdgeEstimator::Purpose purpose, Segment const & u, Segment const & v,
                                      double weight) const { return 0.0; }

  /**
   * @brief Returns the mode in which the router is operating.
   *
   * The default implementation always returns `Mode::Navigation`; subclasses may override this
   * method and return different values.
   *
   * The return value is used to control certain router behavior, such as which penalties to apply.
   */
  virtual Mode GetMode() const { return Mode::Navigation; }

  /**
   * @brief Whether access restrictions are ignored.
   *
   * A return value of false indicates that access restrictions should be observed, which is the
   * default behavior for a routing use case. If true, it indicates that routing should ignore
   * access restrictions. This is needed to resolve traffic message locations; it could also be
   * used e.g. for emergency vehicle use cases.
   *
   * This implementation always returns false.
   */
  virtual bool IsAccessIgnored() const { return false; }

  /**
   * @brief Creates an `EdgeEstimator` based on maximum speeds.
   *
   * @param vehicleType The vehicle type.
   * @param maxWeighSpeedKMpH The maximum speed for the vehicle on a road.
   * @param offroadSpeedKMpH The maximum speed for the vehicle on an off-road link.
   * @param trafficStash The traffic stash (used only for some vehicle types).
   * @param dataSourcePtr
   * @param numMwmIds
   * @return The `EdgeEstimator` instance.
   */
  static std::shared_ptr<EdgeEstimator> Create(VehicleType vehicleType, double maxWeighSpeedKMpH,
                                               SpeedKMpH const & offroadSpeedKMpH,
                                               std::shared_ptr<TrafficStash> trafficStash, DataSource * dataSourcePtr,
                                               std::shared_ptr<NumMwmIds> numMwmIds);

  /**
   * @brief Creates an `EdgeEstimator` based on a vehicle model.
   *
   * This is a convenience wrapper around `Create(VehicleType, double, SpeedKMpH const &,
   * std::shared_ptr<TrafficStash>, DataSource *, std::shared_ptr<NumMwmIds>)`, which takes a
   * `VehicleModel` and derives the maximum speeds for the vehicle from that.
   *
   * @param vehicleType The vehicle type.
   * @param vehicleModel
   * @param trafficStash The traffic stash (used only for some vehicle types).
   * @param dataSourcePtr
   * @param numMwmIds
   * @return The `EdgeEstimator` instance.
   */
  static std::shared_ptr<EdgeEstimator> Create(VehicleType vehicleType, VehicleModelInterface const & vehicleModel,
                                               std::shared_ptr<TrafficStash> trafficStash, DataSource * dataSourcePtr,
                                               std::shared_ptr<NumMwmIds> numMwmIds);

protected:
  VehicleType const m_vehicleType;
  double m_defaultPenalty = 0.0;
  ankerl::unordered_dense::map<int, double> m_turnPenaltyMap;

  /// Applies Strategy::DistanceBiased to a Normal |weight|: roads not slower than the cap tie by
  /// pure distance, slower ones keep their full cost. No-op for Purpose::ETA and Strategy::Normal.
  double ApplyStrategy(Purpose purpose, double weight, double distanceM) const
  {
    if (purpose == Purpose::Weight && m_strategy == Strategy::DistanceBiased)
      return std::max(weight, distanceM * m_distanceBiasSecPerM);
    return weight;
  }

private:
  double const m_maxWeightSpeedMpS;
  double const m_distanceBiasSecPerM;
  SpeedKMpH const m_offroadSpeedKMpH;
  Strategy m_strategy = Strategy::Normal;
  bool m_tightHeuristicAllowed = true;

  // DataSource * m_dataSourcePtr;
  // std::shared_ptr<NumMwmIds> m_numMwmIds;
  // ankerl::unordered_dense::map<NumMwmId, double> m_leapWeightSpeedMpS;

  /**
   * @brief Computes the default speed for leap (fake) segments.
   *
   * The result is used by `GetLeapWeightSpeed()`.
   *
   * @return Speed in m/s.
   */
  double ComputeDefaultLeapWeightSpeed() const;

  /**
   * @brief Returns the default speed for leap (fake) segments for a given MWM.
   * @param mwmId
   * @return Speed in m/s.
   */
  double GetLeapWeightSpeed(NumMwmId mwmId);
  // double LoadLeapWeightSpeed(NumMwmId mwmId);
};

/**
 * @brief Calculates the climb penalty for pedestrians.
 *
 * The climb penalty is a factor which can be multiplied with the cost of an edge which goes uphill
 * or downhill. The factor for no penalty is 1, i.e. the cost of the edge is not changed.
 *
 * The climb penalty may depend on the mode of transportation, the ascent or descent, as well as the
 * altitude (allowing for different penalties at greater altitudes).
 *
 * @param purpose The purpose for which the result is to be used.
 * @param tangent The tangent of the ascent or descent (10% would be 0.1 for ascent, -0.1 for descent).
 * @param altitudeM The altitude in meters.
 * @return The climb penalty, as a factor.
 */
double GetPedestrianClimbPenalty(EdgeEstimator::Purpose purpose, double tangent, geometry::Altitude altitudeM);

/**
 * @brief Calculates the climb penalty for cyclists.
 *
 * The climb penalty is a factor which can be multiplied with the cost of an edge which goes uphill
 * or downhill. The factor for no penalty is 1, i.e. the cost of the edge is not changed.
 *
 * The climb penalty may depend on the mode of transportation, the ascent or descent, as well as the
 * altitude (allowing for different penalties at greater altitudes).
 *
 * @param purpose The purpose for which the result is to be used.
 * @param tangent The tangent of the ascent or descent (10% would be 0.1 for ascent, -0.1 for descent).
 * @param altitudeM The altitude in meters.
 * @return The climb penalty, as a factor.
 */
double GetBicycleClimbPenalty(EdgeEstimator::Purpose purpose, double tangent, geometry::Altitude altitudeM);

/**
 * @brief Returns the factor by which traffic multiplies the travel time of a car on a segment.
 *
 * For a congested segment (`G0` to `G4`) the factor is the inverse of the upper speed bound of the
 * speed group, e.g. 1/0.58 for `G3`. `TempBlock` (a closure) gets a very high factor, so a route
 * avoids it if it can; for `Purpose::ETA` a closure counts as `G0` instead, so the shown ETA stays plausible
 * while rerouting or when the closure can't be avoided. `G5` and `Unknown` give 1.
 *
 * For `Purpose::Weight`, congested segments get an extra penalty of 1.8 (inherited, untuned), which
 * makes the router prefer routes around jams. That penalty is not applied for `Purpose::ETA`, so the
 * displayed travel time is not inflated by it.
 *
 * @param speedGroup The traffic speed group of the segment.
 * @param purpose The purpose for which the result is to be used.
 */
double GetTrafficFactor(traffic::SpeedGroup speedGroup, EdgeEstimator::Purpose purpose);

}  // namespace routing
