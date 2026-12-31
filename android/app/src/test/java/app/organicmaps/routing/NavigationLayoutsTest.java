package app.organicmaps.routing;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;

// Shortcut (#362): NavigationController finds the faster route banner in the top navigation layout. A variant of the
// layout without it (e.g. for landscape) left it out once.
public final class NavigationLayoutsTest
{
  @Test
  public void everyTopNavigationLayoutHasTheFasterRouteBanner() throws IOException
  {
    final File res = new File("src/main/res");
    assertTrue(res.getAbsolutePath(), res.isDirectory());
    final List<File> layouts = new ArrayList<>();
    final File[] dirs = res.listFiles((dir, name) -> name.startsWith("layout"));
    assertTrue(dirs != null);
    for (File dir : dirs)
    {
      final File layout = new File(dir, "layout_nav_top.xml");
      if (layout.exists())
        layouts.add(layout);
    }
    assertFalse(layouts.isEmpty());
    for (File layout : layouts)
    {
      final String xml = new String(Files.readAllBytes(layout.toPath()), StandardCharsets.UTF_8);
      assertTrue(layout.getPath(), xml.contains("@layout/layout_nav_faster_route"));
    }
    final String banner = new String(Files.readAllBytes(new File(res, "layout/layout_nav_faster_route.xml").toPath()),
                                     StandardCharsets.UTF_8);
    for (String id : new String[] {"nav_faster_route", "nav_faster_route_title", "nav_faster_route_details",
                                   "nav_faster_route_switch", "nav_faster_route_keep", "nav_faster_route_countdown"})
      assertTrue(id, banner.contains("@+id/" + id + "\""));
  }
}
