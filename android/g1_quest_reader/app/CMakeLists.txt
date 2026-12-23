cmake_minimum_required(VERSION 3.22)
project(g1reader LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(meta "${DEPS}/Meta-OpenXR-SDK-85/Samples")
set(oxr "${DEPS}/openxr_loader_for_android-1.1.53")
add_library(OpenXR::openxr_loader SHARED IMPORTED GLOBAL)
set_target_properties(OpenXR::openxr_loader PROPERTIES
  IMPORTED_LOCATION "${oxr}/jni/arm64-v8a/libopenxr_loader.so"
  INTERFACE_INCLUDE_DIRECTORIES "${oxr}/prefab/modules/headers/include")
add_subdirectory("${meta}/3rdParty" thirdparty)
add_subdirectory("${meta}/SampleXrFramework" framework)
add_library(g1reader MODULE "${READER_SOURCE}")
target_link_libraries(g1reader PRIVATE android EGL GLESv3 log ktx samplexrframework)
target_link_options(g1reader PRIVATE -u ANativeActivity_onCreate)
