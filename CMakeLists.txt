cmake_minimum_required(VERSION 3.20)
project(Afterburner C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_OSX_DEPLOYMENT_TARGET "12.0" CACHE STRING "")

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
  set(AB_IOS TRUE)
endif()

# ------------------------------------------------------------------- SDL2
# On the desktop SDL comes from the system. There is no such thing for iOS --
# Homebrew's is a macOS dylib -- so it is built from vendored source as a static
# library. Added BEFORE the warning flags below on purpose: -Wall -Wextra over
# SDL's own source buries our warnings under thousands of someone else's.
if(AB_IOS)
  if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vendor/SDL/CMakeLists.txt")
    message(FATAL_ERROR
      "vendor/SDL is missing. An iOS build needs SDL2 from source:\n"
      "  curl -L -o /tmp/SDL2.tar.gz https://github.com/libsdl-org/SDL/releases/download/release-2.32.10/SDL2-2.32.10.tar.gz\n"
      "  mkdir -p vendor/SDL && tar xzf /tmp/SDL2.tar.gz -C vendor/SDL --strip-components=1")
  endif()
  set(SDL_SHARED OFF CACHE BOOL "" FORCE)
  set(SDL_STATIC ON  CACHE BOOL "" FORCE)
  set(SDL_TEST   OFF CACHE BOOL "" FORCE)
  add_subdirectory(vendor/SDL EXCLUDE_FROM_ALL)
  set(AB_SDL SDL2::SDL2main SDL2::SDL2-static)
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
  set(AB_SDL PkgConfig::SDL2)
endif()

# -ffp-contract=off: keep FMA contraction from silently changing results between
# the test binary and the sim binary. Physics regressions are asserted numerically.
# -Wundef: AB_GLES selects the whole iOS path through #if. An include that goes
# missing would make it silently evaluate to false -- the app would build, run,
# and simply never turn the on-screen controls on -- so being told is worth it.
add_compile_options(-Wall -Wextra -Wno-unused-parameter -Wundef -ffp-contract=off)

# cglm is header-only, so the host's copy is the right one even when
# cross-compiling -- which is why the find has to be told to ignore the iOS
# sysroot it would otherwise be confined to.
find_path(CGLM_INCLUDE_DIR cglm/cglm.h
          HINTS /usr/local/include /opt/homebrew/include
          NO_CMAKE_FIND_ROOT_PATH REQUIRED)

if(AB_IOS)
  find_library(FW_OPENGL OpenGLES REQUIRED)
else()
  find_library(FW_OPENGL OpenGL REQUIRED)
endif()

# Where the assets live for a build that reads them from the source tree. An
# iOS build overrides this at runtime with SDL_GetBasePath(); see util.c.
set(ASSET_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/assets")

# ---------------------------------------------------------------- physics core
# No SDL, no GL, no I/O. Linked into both the sim and the test binary so the
# tests exercise byte-for-byte the same code the simulator flies.
add_library(abphys STATIC
  src/physics/atmosphere.c
  src/physics/aero_f16.c
  src/physics/engine.c
  src/physics/rigidbody.c
  src/physics/gear.c
  src/physics/fcs.c
  src/physics/flightmodel.c
  src/physics/trim.c
  src/physics/aero_extra.c
  src/physics/turbulence.c
  src/world/heightfield.c
  src/combat/weapon.c
  src/combat/ai.c
  src/combat/combat.c
)
target_include_directories(abphys PUBLIC src ${CGLM_INCLUDE_DIR})
target_link_libraries(abphys PUBLIC m)

# ---------------------------------------------------------------------- the sim
add_executable(afterburner MACOSX_BUNDLE
  src/main.c
  src/core/input.c
  src/core/stick.c
  src/core/touch.c
  src/core/util.c
  src/render/shader.c
  src/render/camera.c
  src/render/renderer.c
  src/render/hud.c
  src/render/sky.c
  src/render/navmap.c
  src/render/effects.c
  src/world/terrain.c
  src/world/scatter.c
  src/model/model_gltf.c
  vendor/vendor_impl.c
)
target_include_directories(afterburner PRIVATE src vendor ${CGLM_INCLUDE_DIR})
target_compile_definitions(afterburner PRIVATE
  GL_SILENCE_DEPRECATION
  ASSET_ROOT="${ASSET_ROOT}")
target_link_libraries(afterburner PRIVATE abphys ${AB_SDL} ${FW_OPENGL})
set_target_properties(afterburner PROPERTIES
  MACOSX_BUNDLE_BUNDLE_NAME "AFTERBURNER"
  MACOSX_BUNDLE_GUI_IDENTIFIER "local.afterburner"
  # Xcode warns on every build if this disagrees with the Info.plist value.
  XCODE_ATTRIBUTE_PRODUCT_BUNDLE_IDENTIFIER "local.afterburner"
  XCODE_GENERATE_SCHEME YES
  XCODE_SCHEME_WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")

if(AB_IOS)
  set_target_properties(afterburner PROPERTIES
    MACOSX_BUNDLE_INFO_PLIST "${CMAKE_CURRENT_SOURCE_DIR}/ios/Info.plist.in"
    XCODE_ATTRIBUTE_TARGETED_DEVICE_FAMILY "2"          # iPad
    XCODE_ATTRIBUTE_PRODUCT_BUNDLE_IDENTIFIER "local.afterburner"
    # Signing is left to whoever is installing it: an automatic team on a free
    # Apple ID for a seven day build, a real one otherwise. Configure it in
    # Xcode on the afterburner target, or pass -DCMAKE_XCODE_ATTRIBUTE_DEVELOPMENT_TEAM=...
    XCODE_ATTRIBUTE_CODE_SIGN_STYLE "Automatic")

  # The assets go into the bundle as a directory rather than as enumerated
  # resources, because the loader builds paths like "models/f16/scene.gltf" and
  # a flat Resources folder would lose the structure those paths describe.
  # On iOS the bundle content dir IS the .app, which is what SDL_GetBasePath()
  # returns -- so <base>/assets lines up with what util.c builds.
  add_custom_command(TARGET afterburner POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${ASSET_ROOT}" "$<TARGET_BUNDLE_CONTENT_DIR:afterburner>/assets"
    COMMENT "copying assets into the app bundle")
endif()

# ----------------------------------------------------------------- input probe
# Answers "why does my controller not work" by looking instead of guessing.
# Desktop only: it is a terminal program and there is no terminal on a tablet.
if(NOT AB_IOS)
  add_executable(probe_input tools/probe_input.c)
  target_link_libraries(probe_input PRIVATE ${AB_SDL})
endif()

# ------------------------------------------------------------------- the tests
# Desktop only. They are console programs that print and exit; an iOS build
# would produce four app bundles nobody can read the output of, and the code
# they cover is platform-independent by construction anyway.
if(NOT AB_IOS)
add_executable(flight_test tests/flight_test.c)
target_include_directories(flight_test PRIVATE src ${CGLM_INCLUDE_DIR})
target_link_libraries(flight_test PRIVATE abphys)
set_target_properties(flight_test PROPERTIES XCODE_GENERATE_SCHEME YES)

add_executable(handling_test tests/handling_test.c src/core/stick.c)
target_include_directories(handling_test PRIVATE src ${CGLM_INCLUDE_DIR})
target_link_libraries(handling_test PRIVATE abphys)
set_target_properties(handling_test PROPERTIES XCODE_GENERATE_SCHEME YES)

add_executable(combat_test tests/combat_test.c)
target_include_directories(combat_test PRIVATE src ${CGLM_INCLUDE_DIR})
target_link_libraries(combat_test PRIVATE abphys)
set_target_properties(combat_test PROPERTIES XCODE_GENERATE_SCHEME YES)

# touch.c is GL-free and SDL-free, so the on-screen controls the tablet ships
# with are the ones this exercises.
add_executable(touch_test tests/touch_test.c src/core/touch.c)
target_include_directories(touch_test PRIVATE src ${CGLM_INCLUDE_DIR})
target_link_libraries(touch_test PRIVATE m)
set_target_properties(touch_test PROPERTIES XCODE_GENERATE_SCHEME YES)

enable_testing()
add_test(NAME flight   COMMAND flight_test)
add_test(NAME handling COMMAND handling_test)
add_test(NAME combat   COMMAND combat_test)
add_test(NAME touch    COMMAND touch_test)
endif()
