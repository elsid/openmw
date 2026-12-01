openmw_add_executable(openmw_sceneutil_workqueue_benchmark workqueue.cpp)
target_link_libraries(openmw_sceneutil_workqueue_benchmark benchmark::benchmark components)

if (MSVC AND PRECOMPILE_HEADERS_WITH_MSVC)
    target_precompile_headers(openmw_sceneutil_workqueue_benchmark REUSE_FROM components)
endif()

if (BUILD_WITH_CODE_COVERAGE)
    target_compile_options(openmw_sceneutil_workqueue_benchmark PRIVATE --coverage)
    target_link_libraries(openmw_sceneutil_workqueue_benchmark gcov)
endif()

if (WIN32)
    target_sources(openmw_sceneutil_workqueue_benchmark PRIVATE ${CMAKE_SOURCE_DIR}/files/windows/other-apps.manifest)
endif()
