#include "testing/testing.hpp"

#include "routing/routing_integration_tests/routing_test_tools.hpp"

#include "routing/route.hpp"
#include "routing/routing_callbacks.hpp"

#include "platform/location.hpp"
#include "platform/settings.hpp"

#include "i18n/localisation.hpp"

#include <optional>
#include <string>

using namespace routing;
using namespace routing::turns;

namespace
{
// Street names in routing follow the map language, which by default depends on the system locale.
// Force the local ("default") names so the expected names below don't depend on the test machine.
class ScopedLocalMapLanguage
{
public:
  ScopedLocalMapLanguage()
  {
    std::string code;
    if (settings::Get(localisation::kMapLanguageSetting, code))
      m_savedCode = code;
    settings::Set(localisation::kMapLanguageSetting, std::string("default"));
  }

  ~ScopedLocalMapLanguage()
  {
    if (m_savedCode)
      settings::Set(localisation::kMapLanguageSetting, *m_savedCode);
    else
      settings::Delete(localisation::kMapLanguageSetting);
  }

private:
  std::optional<std::string> m_savedCode;
};
}  // namespace

void MoveRoute(Route & route, ms::LatLon const & coords)
{
  location::GpsInfo info;
  info.m_horizontalAccuracy = 0.01;
  info.m_verticalAccuracy = 0.01;
  info.m_longitude = coords.m_lon;
  info.m_latitude = coords.m_lat;
  route.MoveIterator(info);
}

UNIT_TEST(RussiaTulskayaToPaveletskayaStreetNamesTest)
{
  ScopedLocalMapLanguage const localMapLanguage;
  TRouteResult const routeResult = integration::CalculateRoute(integration::GetVehicleComponents(VehicleType::Car),
                                                               mercator::FromLatLon(55.70839, 37.62145), {0., 0.},
                                                               mercator::FromLatLon(55.73198, 37.63945));

  Route & route = *routeResult.first;
  RouterResultCode const result = routeResult.second;
  TEST_EQUAL(result, RouterResultCode::NoError, ());

  /// @todo https://github.com/organicmaps/organicmaps/issues/1668
  integration::TestCurrentStreetName(route, "Большая Тульская улица");
  integration::TestNextStreetName(route, "Подольское шоссе");

  MoveRoute(route, ms::LatLon(55.71398, 37.62443));

  integration::TestCurrentStreetName(route, "Подольское шоссе");
  integration::TestNextStreetName(route, "Валовая улица");

  MoveRoute(route, ms::LatLon(55.72059, 37.62766));

  integration::TestCurrentStreetName(route, "Павловская улица");
  integration::TestNextStreetName(route, "Валовая улица");

  MoveRoute(route, ms::LatLon(55.72469, 37.62624));

  integration::TestCurrentStreetName(route, "Большая Серпуховская улица");
  integration::TestNextStreetName(route, "Валовая улица");

  MoveRoute(route, ms::LatLon(55.73034, 37.63099));

  // No more extra last turn, so TestNextStreetName returns "".
  integration::TestCurrentStreetName(route, "Валовая улица");
  // integration::TestNextStreetName(route, "улица Зацепский Вал");

  MoveRoute(route, ms::LatLon(55.730912, 37.636191));

  integration::TestCurrentStreetName(route, "улица Зацепский Вал");
  integration::TestNextStreetName(route, "");

  integration::TestRouteLength(route, 3390.);
}
