cmake_minimum_required(VERSION 3.8)
project(tron1_model)

# the generated code runs in the 1 kHz control loop: optimised unless asked otherwise
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tron1_description REQUIRED)

# the URDF the model is generated from: the one of tron1_description (its only copy)
set(TRON1_URDF "${tron1_description_DIR}/../urdf/tron1.urdf")
set(CHECK_SOURCES ${CMAKE_COMMAND} -DURDF=${TRON1_URDF} -DYAML=${CMAKE_CURRENT_SOURCE_DIR}/config/tron1.yaml
  -DSOURCES=${CMAKE_CURRENT_SOURCE_DIR}/generated/SOURCES)    # then -P cmake/check_sources.cmake (the -D before -P)
set(CHECK_SOURCES_SCRIPT -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_sources.cmake)
add_custom_target(check_sources ALL COMMAND ${CHECK_SOURCES} ${CHECK_SOURCES_SCRIPT} VERBATIM)    # every build: warns if stale

# thunder generated code (generate_tron1_model.bash in Tron1/), class thunder_tron1
add_library(tron1_model SHARED generated/thunder_tron1.cpp generated/tron1_gen.cpp)
target_compile_features(tron1_model PUBLIC cxx_std_17)
target_include_directories(tron1_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/generated>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(tron1_model PUBLIC Eigen3::Eigen yaml-cpp)

install(TARGETS tron1_model EXPORT export_tron1_model LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(FILES generated/thunder_tron1.h generated/tron1_gen.h DESTINATION include/${PROJECT_NAME})
install(FILES generated/tron1_par.yaml generated/tron1_conf.yaml config/tron1.yaml DESTINATION share/${PROJECT_NAME}/config)
ament_export_targets(export_tron1_model HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(pinocchio REQUIRED)
  ament_add_gtest(test_model test/test_model.cpp TIMEOUT 120)
  target_link_libraries(test_model tron1_model pinocchio::pinocchio)
  target_compile_definitions(test_model PRIVATE TRON1_URDF="${TRON1_URDF}")
  ament_add_test(test_sources GENERATE_RESULT_FOR_RETURN_CODE_ZERO COMMAND ${CHECK_SOURCES} -DSTRICT=ON ${CHECK_SOURCES_SCRIPT})
endif()

ament_package()
