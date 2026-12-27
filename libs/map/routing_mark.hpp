#pragma once

#include "map/bookmark_manager.hpp"
#include "map/user_mark.hpp"

#include "drape_frontend/render_state_extension.hpp"
#include "drape_frontend/shape_view_params.hpp"

#include "drape/drape_global.hpp"
#include "drape/pointers.hpp"

#include "indexer/feature_decl.hpp"

#include "geometry/point2d.hpp"

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

enum class RouteMarkType : uint8_t
{
  // Do not change the order!
  Start = 0,
  Intermediate = 1,
  Finish = 2
};

struct RouteMarkData
{
  std::string m_title;
  std::string m_subTitle;
  RouteMarkType m_pointType = RouteMarkType::Start;
  size_t m_intermediateIndex = 0;
  bool m_isVisible = true;
  bool m_isMyPosition = false;
  bool m_isPassed = false;
  bool m_replaceWithMyPositionAfterRestart = false;
  m2::PointD m_position;
};

class RouteMarkPoint : public UserMark
{
public:
  RouteMarkPoint(m2::PointD const & ptOrg);
  virtual ~RouteMarkPoint() {}

  bool IsVisible() const override { return m_markData.m_isVisible; }
  void SetIsVisible(bool isVisible);

  dp::Anchor GetAnchor() const override;
  df::DepthLayer GetDepthLayer() const override;

  drape_ptr<SymbolNameZoomInfo> GetSymbolNames() const override;
  bool IsAvailableForSearch() const override { return !IsPassed(); }

  RouteMarkType GetRoutePointType() const { return m_markData.m_pointType; }
  void SetRoutePointType(RouteMarkType type);

  void SetIntermediateIndex(size_t index);
  size_t GetIntermediateIndex() const { return m_markData.m_intermediateIndex; }

  void SetRoutePointFullType(RouteMarkType type, size_t intermediateIndex);
  bool IsEqualFullType(RouteMarkType type, size_t intermediateIndex) const;

  void SetIsMyPosition(bool isMyPosition);
  bool IsMyPosition() const { return m_markData.m_isMyPosition; }

  void SetPassed(bool isPassed);
  bool IsPassed() const { return m_markData.m_isPassed; }

  uint16_t GetPriority() const override;
  uint32_t GetIndex() const override;

  RouteMarkData const & GetMarkData() const { return m_markData; }
  void SetMarkData(RouteMarkData && data);

  drape_ptr<TitlesInfo> GetTitleDecl() const override;

  drape_ptr<ColoredSymbolZoomInfo> GetColoredSymbols() const override;

  bool HasTitlePriority() const override { return true; }
  df::SpecialDisplacement GetDisplacement() const override { return df::SpecialDisplacement::SpecialModeUserMark; }

  void SetFollowingMode(bool enabled);

private:
  RouteMarkData m_markData;
  dp::TitleDecl m_titleDecl;
  bool m_followingMode = false;
};

class RoutePointsLayout
{
public:
  static size_t const kMaxIntermediatePointsCount;

  RoutePointsLayout(BookmarkManager & manager);

  void AddRoutePoint(RouteMarkData && data);
  RouteMarkPoint const * GetRoutePoint(RouteMarkType type, size_t intermediateIndex = 0) const;
  RouteMarkPoint * GetRoutePointForEdit(RouteMarkType type, size_t intermediateIndex = 0);
  RouteMarkPoint const * GetMyPositionPoint() const;
  std::vector<RouteMarkPoint *> GetRoutePoints();
  size_t GetRoutePointsCount() const;
  bool RemoveRoutePoint(RouteMarkType type, size_t intermediateIndex = 0);
  void RemoveRoutePoints();
  void RemoveIntermediateRoutePoints();
  bool MoveRoutePoint(RouteMarkType currentType, size_t currentIntermediateIndex, RouteMarkType destType,
                      size_t destIntermediateIndex);
  void PassRoutePoint(RouteMarkType type, size_t intermediateIndex = 0);
  void SetFollowingMode(bool enabled);
  void RemovePassedPoints();

  // While navigating, the route points ahead of the user match the checkpoints ahead of the user one to
  // one, from the end. Passed points before them may already be removed (see RemovePassedPoints()), so
  // a point is addressed by the number of route points after it.

  /// \returns the route point with |pointsAfter| route points after it, or nullptr.
  RouteMarkPoint * GetRoutePointFromEnd(size_t pointsAfter);
  /// \returns the number of route points after the point of |type| and |intermediateIndex|.
  std::optional<size_t> GetPointsAfter(RouteMarkType type, size_t intermediateIndex);
  /// \brief Adds |data| as an intermediate point with |pointsAfter| route points after it.
  /// The order of the other points doesn't change.
  /// \returns false if there is no such place for an intermediate point or no room for another point.
  bool InsertIntermediatePoint(RouteMarkData && data, size_t pointsAfter);
  /// \returns the type and intermediate index of the points before the last |pointsAhead| points that
  /// are not passed yet, except the start.
  std::vector<std::pair<RouteMarkType, size_t>> GetPointsToPass(size_t pointsAhead);

private:
  using TRoutePointCallback = std::function<void(RouteMarkPoint * mark)>;
  void ForEachIntermediatePoint(TRoutePointCallback const & fn);

  BookmarkManager & m_manager;
  BookmarkManager::EditSession m_editSession;
};

class TransitMark : public UserMark
{
public:
  explicit TransitMark(m2::PointD const & ptOrg);

  df::DepthLayer GetDepthLayer() const override { return df::DepthLayer::RoutingBottomMarkLayer; }

  bool SymbolIsPOI() const override { return true; }
  bool HasTitlePriority() const override { return true; }
  df::SpecialDisplacement GetDisplacement() const override { return df::SpecialDisplacement::SpecialModeUserMark; }

  void SetAnchor(dp::Anchor anchor);
  dp::Anchor GetAnchor() const override;

  void SetFeatureId(FeatureID const & featureId);
  FeatureID GetFeatureID() const override { return m_featureId; }

  void SetIndex(uint32_t index);
  uint32_t GetIndex() const override { return m_index; }

  void SetPriority(Priority priority);
  uint16_t GetPriority() const override { return static_cast<uint16_t>(m_priority); }

  void SetMinZoom(int minZoom);
  int GetMinZoom() const override { return m_minZoom; }

  void SetMinTitleZoom(int minTitleZoom);
  int GetMinTitleZoom() const override { return m_minTitleZoom; }

  void SetColoredSymbols(ColoredSymbolZoomInfo const & symbolParams);
  drape_ptr<ColoredSymbolZoomInfo> GetColoredSymbols() const override;

  void SetSymbolNames(SymbolNameZoomInfo const & symbolNames);
  drape_ptr<SymbolNameZoomInfo> GetSymbolNames() const override;

  void SetSymbolSizes(SymbolSizes const & symbolSizes);
  drape_ptr<SymbolSizes> GetSymbolSizes() const override;

  void SetSymbolOffsets(SymbolOffsets const & symbolSizes);
  drape_ptr<SymbolOffsets> GetSymbolOffsets() const override;

  void AddTitle(dp::TitleDecl const & titleDecl);
  drape_ptr<TitlesInfo> GetTitleDecl() const override;

  static void GetDefaultTransitTitle(dp::TitleDecl & titleDecl);

private:
  int m_minZoom = 1;
  int m_minTitleZoom = 1;
  uint32_t m_index = 0;
  Priority m_priority = Priority::Default;
  FeatureID m_featureId;
  TitlesInfo m_titles;
  SymbolNameZoomInfo m_symbolNames;
  ColoredSymbolZoomInfo m_coloredSymbols;
  SymbolSizes m_symbolSizes;
  SymbolOffsets m_symbolOffsets;
  dp::Anchor m_anchor = dp::Center;
};

class SpeedCameraMark : public UserMark
{
public:
  explicit SpeedCameraMark(m2::PointD const & ptOrg);

  void SetTitle(std::string const & title);
  std::string const & GetTitle() const;

  void SetIndex(uint32_t index);
  uint32_t GetIndex() const override { return m_index; }

  df::DepthLayer GetDepthLayer() const override { return df::DepthLayer::RoutingMarkLayer; }
  bool SymbolIsPOI() const override { return true; }
  bool HasTitlePriority() const override { return true; }
  uint16_t GetPriority() const override { return static_cast<uint16_t>(Priority::SpeedCamera); }
  df::SpecialDisplacement GetDisplacement() const override { return df::SpecialDisplacement::SpecialModeUserMark; }

  drape_ptr<SymbolNameZoomInfo> GetSymbolNames() const override;
  drape_ptr<TitlesInfo> GetTitleDecl() const override;
  drape_ptr<ColoredSymbolZoomInfo> GetColoredSymbols() const override;

  int GetMinZoom() const override;
  int GetMinTitleZoom() const override;
  dp::Anchor GetAnchor() const override;

private:
  uint32_t m_index = 0;
  SymbolNameZoomInfo m_symbolNames;
  ColoredSymbolZoomInfo m_textBg;
  dp::TitleDecl m_titleDecl;
};

class TrafficLightMark : public UserMark
{
public:
  explicit TrafficLightMark(m2::PointD const & ptOrg);

  bool SymbolIsPOI() const override { return true; }
  df::DepthLayer GetDepthLayer() const override { return df::DepthLayer::RoutingMarkLayer; }
  uint16_t GetPriority() const override { return static_cast<uint16_t>(Priority::TrafficLight); }
  df::SpecialDisplacement GetDisplacement() const override { return df::SpecialDisplacement::SpecialModeUserMark; }
  
  void SetFeatureId(FeatureID const & featureId);
  FeatureID GetFeatureID() const override { return m_featureId; }
  
  drape_ptr<SymbolNameZoomInfo> GetSymbolNames() const override;

  int GetMinZoom() const override;
  dp::Anchor GetAnchor() const override;

private:
  SymbolNameZoomInfo m_symbolNames;
  FeatureID m_featureId;
};

enum class RoadWarningMarkType : uint8_t
{
  // Do not change the order, it uses in platforms.
  Toll = 0,
  Ferry = 1,
  Dirty = 2,
  Count = 3
};

class RoadWarningMark : public UserMark
{
public:
  explicit RoadWarningMark(m2::PointD const & ptOrg);

  bool SymbolIsPOI() const override { return true; }
  dp::Anchor GetAnchor() const override { return dp::Anchor::Bottom; }
  df::DepthLayer GetDepthLayer() const override { return df::DepthLayer::RoutingBottomMarkLayer; }
  uint16_t GetPriority() const override;
  df::SpecialDisplacement GetDisplacement() const override { return df::SpecialDisplacement::SpecialModeUserMark; }

  void SetIndex(uint32_t index);
  uint32_t GetIndex() const override { return m_index; }

  void SetRoadWarningType(RoadWarningMarkType type);
  RoadWarningMarkType GetRoadWarningType() const { return m_type; }

  void SetFeatureId(FeatureID const & featureId);
  FeatureID GetFeatureID() const override { return m_featureId; }

  void SetDistance(std::string const & distance);
  std::string GetDistance() const { return m_distance; }

  drape_ptr<SymbolNameZoomInfo> GetSymbolNames() const override;

  static std::string GetLocalizedRoadWarningType(RoadWarningMarkType type);

private:
  RoadWarningMarkType m_type = RoadWarningMarkType::Count;
  FeatureID m_featureId;
  uint32_t m_index = 0;
  std::string m_distance;
};

std::string DebugPrint(RoadWarningMarkType type);

/// \brief ETA balloon attached to a route variant (active or alternative). Tappable so the user can
/// swap the active route by tapping its balloon. The pivot (m_ptOrg) sits on the route polyline.
class RouteAltMark : public UserMark
{
public:
  explicit RouteAltMark(m2::PointD const & ptOrg);

  void SetEta(std::string const & etaText);
  std::string const & GetEta() const { return m_titleDecl.m_primaryText; }

  /// Marks the balloon as belonging to the currently-active route variant — uses opaque colors
  /// instead of the dimmed alternative palette.
  void SetIsActive(bool isActive);
  bool IsActive() const { return m_isActive; }

  /// Index into RoutesResult::m_routes that this balloon represents.
  void SetRouteIdx(size_t idx);
  size_t GetRouteIdx() const { return m_routeIdx; }

  /// Shifts the balloon body off the pivot in pixel space and grows a tail pointing back to it.
  /// Pivot (m_ptOrg) is untouched so taps still hit the visible balloon. Pass {0, 0} to disable.
  void SetPixelOffset(m2::PointF const & offsetPx);

  // UserMark overrides.
  df::DepthLayer GetDepthLayer() const override { return df::DepthLayer::RoutingMarkLayer; }
  bool SymbolIsPOI() const override { return true; }
  bool HasTitlePriority() const override { return true; }
  uint16_t GetPriority() const override { return static_cast<uint16_t>(Priority::TransitTransfer); }
  df::SpecialDisplacement GetDisplacement() const override { return df::SpecialDisplacement::SpecialModeUserMark; }
  bool IsSymbolSelectable() const override { return true; }
  dp::Anchor GetAnchor() const override { return dp::Center; }
  int GetMinZoom() const override;
  int GetMinTitleZoom() const override;

  drape_ptr<TitlesInfo> GetTitleDecl() const override;
  drape_ptr<ColoredSymbolZoomInfo> GetColoredSymbols() const override;
  drape_ptr<SymbolNameZoomInfo> GetSymbolNames() const override { return nullptr; }
  drape_ptr<SymbolOffsets> GetSymbolOffsets() const override;

private:
  void RefreshBackground();

  dp::TitleDecl m_titleDecl;
  df::UserPointMark::ColoredSymbolZoomInfo m_textBg;
  bool m_isActive = false;
  size_t m_routeIdx = 0;
  m2::PointF m_pixelOffsetPx{0, 0};
};
