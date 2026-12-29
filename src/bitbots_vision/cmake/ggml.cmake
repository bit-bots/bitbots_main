# Builds the vendored version of ggml, including a Vulkan backend that is able
# to run our own kernels.
#
# It contains changes that are not part of the upstream repository. They add an
# interface for pre-recorded graphs of application-provided kernels, see
# ggml-vulkan.h. They also make the built-in operations of the Vulkan backend
# optional, because they are not used and require to build a shader compiler.
set(GGML_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../lib/ggml)

set(BUILD_SHARED_LIBS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(GGML_VULKAN
    ON
    CACHE BOOL "" FORCE)
set(GGML_VULKAN_PROGRAMS_ONLY
    ON
    CACHE BOOL "" FORCE)
set(GGML_BUILD_TESTS
    OFF
    CACHE BOOL "" FORCE)
set(GGML_BUILD_EXAMPLES
    OFF
    CACHE BOOL "" FORCE)

# It is linked statically, so there is no need to install it
add_subdirectory(${GGML_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR}/ggml
                 EXCLUDE_FROM_ALL)
unset(BUILD_SHARED_LIBS)

# The warnings of the workspace do not apply to external code
foreach(target ggml ggml-base ggml-cpu ggml-vulkan)
  target_compile_options(${target} PRIVATE -w)
  get_target_property(directories ${target} INTERFACE_INCLUDE_DIRECTORIES)
  if(directories)
    target_include_directories(${target} SYSTEM INTERFACE ${directories})
  endif()
endforeach()

# A function of the Vulkan backend is too large for the tracking of variables in
# the debug information. GCC would print a note and compile it a second time.
target_compile_options(
  ggml-vulkan
  PRIVATE $<$<COMPILE_LANG_AND_ID:CXX,GNU>:-fno-var-tracking-assignments>)
