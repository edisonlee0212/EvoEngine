cmake_minimum_required(VERSION 3.18)
project(SoybeanTraining LANGUAGES CXX)

# Configure this directory alone so training workers never load the editor or a GPU runtime.
set(third_party "${CMAKE_CURRENT_SOURCE_DIR}/../../Extern/3rdParty")
foreach(dep IN ITEMS glm pybind11)
  if(NOT EXISTS "${third_party}/${dep}/${dep}/CMakeLists.txt")
    message(FATAL_ERROR "From the repo root run git submodule update --init Extern/3rdParty/${dep}/${dep}")
  endif()
endforeach()
find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
add_subdirectory("${third_party}/pybind11/pybind11" pybind11 EXCLUDE_FROM_ALL)
pybind11_add_module(soybean NO_EXTRAS Binding.cpp)
target_compile_features(soybean PRIVATE cxx_std_17)
target_include_directories(soybean SYSTEM PRIVATE "${third_party}/glm/glm")
set_target_properties(soybean PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python$<0:>")
install(TARGETS soybean LIBRARY DESTINATION . RUNTIME DESTINATION .)

include(CTest)
if(BUILD_TESTING)
  add_test(NAME soybean_training COMMAND "${CMAKE_COMMAND}" -E env
    "PYTHONPATH=$<TARGET_FILE_DIR:soybean>" "${Python_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_soybean.py")
endif()
