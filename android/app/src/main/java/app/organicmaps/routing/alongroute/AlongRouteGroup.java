package app.organicmaps.routing.alongroute;

import androidx.annotation.NonNull;
import androidx.annotation.StringRes;
import app.organicmaps.R;
import app.organicmaps.sdk.search.AlongRouteSearch.Category;

/**
 * A button of the in-drive search: one category, or two shown as tabs of the results sheet. Fuel and charging are
 * both offered (no vehicle setting yet); the tab chosen last is remembered.
 */
public enum AlongRouteGroup
{
  FUEL(R.string.along_route_fuel_and_charging, new Category[] {Category.FUEL, Category.EV_CHARGING},
       new int[] {R.string.category_fuel, app.organicmaps.sdk.R.string.type_amenity_charging_station}),
  REST(R.string.along_route_rest_and_toilets, new Category[] {Category.REST_AREA, Category.TOILETS},
       new int[] {app.organicmaps.sdk.R.string.type_highway_rest_area, R.string.category_toilet}),
  FOOD(R.string.along_route_food, new Category[] {Category.FOOD}, new int[] {R.string.category_eat}),
  PARKING(R.string.along_route_parking, new Category[] {Category.PARKING}, new int[] {R.string.category_parking});

  @StringRes
  public final int description;
  @NonNull
  private final Category[] mCategories;
  @NonNull
  private final int[] mLabels;

  AlongRouteGroup(@StringRes int description, @NonNull Category[] categories, @NonNull int[] labels)
  {
    this.description = description;
    mCategories = categories;
    mLabels = labels;
  }

  public int getTabCount()
  {
    return mCategories.length;
  }

  @NonNull
  public Category getCategory(int tab)
  {
    return mCategories[tab];
  }

  @StringRes
  public int getLabel(int tab)
  {
    return mLabels[tab];
  }
}
