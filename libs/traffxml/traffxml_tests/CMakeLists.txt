project(traffxml_tests)

set(SRC
  traff_decoder_tests.cpp
  traff_model_xml_tests.cpp
  traff_source_tests.cpp
)

omim_add_test(${PROJECT_NAME} ${SRC} REQUIRE_QT)

target_link_libraries(${PROJECT_NAME}
  PRIVATE
    indexer
    platform
    routing
    storage
    traffic
    traffxml
)
