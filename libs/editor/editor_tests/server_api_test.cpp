#include "testing/testing.hpp"

#include "editor/changeset_wrapper.hpp"
#include "editor/server_api.hpp"

#include <string>
#include <string_view>

#include <pugixml.hpp>

namespace server_api_test
{
UNIT_TEST(ServerApi06_ChangesetTagsToXML_Escaping)
{
  osm::ServerApi06::KeyValueTags const tags = {
      {"comment", "Updated a Coffee & Tea shop; server returned:\n<osm version=\"0.6\">\n\t<node />\n</osm>"},
      {"created_by", "Shortcut"},
  };
  auto const xml = osm::ServerApi06::ChangesetTagsToXML(tags);
  pugi::xml_document doc;
  TEST(doc.load_string(xml.c_str()), (xml));

  auto const changeset = doc.child("osm").child("changeset");
  TEST(changeset && !changeset.next_sibling(), (xml));
  osm::ServerApi06::KeyValueTags parsed;
  for (auto const & tag : changeset.children())
  {
    TEST_EQUAL(std::string_view(tag.name()), "tag", (xml));
    TEST(parsed.emplace(tag.attribute("k").value(), tag.attribute("v").value()).second, (xml));
  }
  TEST_EQUAL(parsed, tags, (xml));
}

// Tags go from ChangesetWrapper to the request body and must be escaped exactly once.
UNIT_TEST(ChangesetWrapper_TagsAreEscapedOnce)
{
  std::string const kValue = "Bar & Grill <x> \"q\"";
  std::string const kError = "it's <osm> & more";

  // No requests are sent until the first Create/Modify/Delete call.
  osm::ChangesetWrapper changeset("", {{"created_by", "Shortcut"}});
  changeset.AddChangesetTag("comment", kValue);
  changeset.AddToChangesetKeyList("upload_attempt_error", kError);
  changeset.AddToChangesetKeyList("upload_attempt_error", kError);

  osm::ServerApi06::KeyValueTags const expected = {
      {"comment", kValue},
      {"created_by", "Shortcut"},
      {"upload_attempt_error", kError + "; " + kError},
  };
  TEST_EQUAL(changeset.GetChangesetTags(), expected, ());

  auto const xml = osm::ServerApi06::ChangesetTagsToXML(changeset.GetChangesetTags());
  TEST(xml.find("Bar &amp; Grill &lt;x&gt; &quot;q&quot;") != std::string::npos, (xml));
  TEST(xml.find("&amp;amp;") == std::string::npos, (xml));
  TEST(xml.find("&amp;lt;") == std::string::npos, (xml));
  TEST(xml.find("&amp;quot;") == std::string::npos, (xml));

  // The server sees the original values after it parses the body.
  pugi::xml_document doc;
  TEST(doc.load_string(xml.c_str()), (xml));
  osm::ServerApi06::KeyValueTags parsed;
  for (auto const & tag : doc.child("osm").child("changeset").children("tag"))
    TEST(parsed.emplace(tag.attribute("k").value(), tag.attribute("v").value()).second, (xml));
  TEST_EQUAL(parsed, expected, (xml));
}
}  // namespace server_api_test
