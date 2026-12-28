cmake_minimum_required(VERSION 3.10)

message (STATUS "CMake version: " ${CMAKE_VERSION} )

project( toffy )

SET(CMAKE_COLOR_MAKEFILE ON)
SET(CMAKE_VERBOSE_MAKEFILE OFF)

# The floor compiler is gcc 7.5.0 (Ubuntu 18.04, aarch64) -- the toolchain on the deployed
# camera machine, which also carries the proprietary BTA SDK and is not ours to move. So this
# declares C++17 as implemented by gcc 7.5, not C++17 as implemented by gcc 13: `std::filesystem`
# is absent there, and `[[deprecated]]` on an enumerator is a parse error on both compilers in
# c++98/11/14/17 (measured). Requirements, the dependency minimums and the probe that re-measures
# all of it live in REQUIREMENTS.md.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

################################################################################
# Platform policy (P2-2)
################################################################################
# toffy builds on POSIX -- Linux and macOS with GCC or Clang. Cygwin is allowed for, since
# it provides the dlfcn() that modules/core needs. Windows is not supported, and saying so
# here beats failing later with a wall of errors about a missing <dlfcn.h>.
#
# The tree used to carry 15 MSVC-guarded branches, including a LoadLibrary/GetProcAddress
# plug-in loader in modules/core. Only apps/ consumes the DEFINITIONS list that used to
# define MSVC, so the library never defined the macro and compiled the dlfcn() half on
# every platform -- including Windows, where <dlfcn.h> does not exist. Those branches were
# not untested, they were unreachable: libtoffy could not be built by MSVC at all. Deleting
# them changes no output of any build this tree has ever produced.
# cleanup/plan/build-and-hygiene.md P2-2, cleanup/findings/build.md.
if(WIN32 AND NOT CYGWIN)
    message(FATAL_ERROR
        "toffy supports POSIX only. modules/core loads plug-ins with POSIX dlfcn() "
        "(controller.cpp, filterbank.cpp) and there are no Windows code paths left in the "
        "tree. Build on Linux or macOS with GCC or Clang; a Windows port needs a platform "
        "abstraction around the plug-in loader first. See cleanup/plan/build-and-hygiene.md (P2-2).")
endif()

################################################################################
# Cmake modules
################################################################################

#Including local extra cmake modules
list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

#Function for generation of export macros for libraries
# No GenerateExportHeader: P3-10 deleted TOFFY_EXPORT, which expanded to
# __attribute__((visibility("default"))) on both sides of a `toffy_EXPORTS` test the
# build never made true. See cleanup/findings/build.md for the measurement.
# Include module with fuction 'write_basic_package_version_file' for ToffyConfig.cmake
include(CMakePackageConfigHelpers)


################################################################################
#Version stuff
################################################################################

# Make a version file containing the current version from git.
include(GetGitRevisionDescription)

# An explicit version always wins: -DTOFFY_VERSION=2.1.0 is the supported way to
# build from a tarball, a shallow checkout, or anywhere git_describe cannot work.
if(TOFFY_VERSION)
  # The parsers below expect describe's `v` prefix, so accept either spelling
  # here rather than producing `2.0.0.2.0.0.2.0.02.0.0` from a well-meant
  # -DTOFFY_VERSION=2.0.0. (Measured; that is what the unprefixed form used to
  # yield — a footgun added by this very guard, and caught by testing it.)
  if(TOFFY_VERSION MATCHES "^v[0-9]")
    set(VERSION "${TOFFY_VERSION}")
  else()
    set(VERSION "v${TOFFY_VERSION}")
  endif()
else()
  git_describe(VERSION --tag --long)
endif()

# A version that does not parse is not a cosmetic failure, and this tree used to
# discover that the hard way: git_describe yields "-GIT-NOTFOUND"/"-128-NOTFOUND"
# when there are no tags — which is exactly what a shallow `actions/checkout` gives
# you — and every regex below then leaves the literal NOTFOUND string in place.
# That string becomes the library VERSION and SOVERSION, and the installed
# toffyConfigVersion.cmake, so `find_package(toffy 2.0)` from a consumer is
# refused by a library that is 2.0.0 — with no error anywhere in the build that
# produced it. This is the bug that made the CI consumer job report a consumer
# breakage on 2026-10-30 when the staging job was the thing that was broken.
# Fail loudly here instead; the two fixes are `fetch-depth: 0` on the checkout or
# -DTOFFY_VERSION=<ver>.
if(NOT VERSION MATCHES "^v[0-9]+\\.[0-9]+\\.[0-9]+")
  message(WARNING
    "toffy version is '${VERSION}' — not a vX.Y.Z tag description.\n"
    "  git_describe found no reachable tag (a shallow clone, or a tree without "
    "git history). The build will continue, but VERSION, SOVERSION and the "
    "installed toffyConfigVersion.cmake will all carry this string, and a "
    "consumer's find_package(toffy <version>) will reject this install.\n"
    "  Fix the checkout (fetch tags / fetch-depth: 0) or configure with "
    "-DTOFFY_VERSION=<X.Y.Z>.")
endif()

##parse the version information into pieces.
string(REGEX REPLACE "^v([0-9]+)\\..*" "\\1" PROJECT_VERSION_MAJOR "${VERSION}")
string(REGEX REPLACE "^v[0-9]+\\.([0-9]+).*" "\\1" PROJECT_VERSION_MINOR "${VERSION}")
string(REGEX REPLACE "^v[0-9]+\\.[0-9]+\\.([0-9]+).*" "\\1" PROJECT_VERSION_PATCH "${VERSION}")
string(REGEX REPLACE "^v[0-9]+\\.[0-9]+\\.[0-9]+(.*)" "\\1" PROJECT_VERSION_TWEAK "${VERSION}")
set(PROJECT_VERSION "${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}.${PROJECT_VERSION_PATCH}")
set(PROJECT_DESCRIPTION "Toffy 3D computer vision framework")

set(PROJECT_VERSION_FULL "${PROJECT_VERSION}${PROJECT_VERSION_TWEAK}")

message (STATUS "version: " ${VERSION} )
message (STATUS ${PROJECT_NAME}" version: " ${PROJECT_VERSION_FULL} )

################################################################################
# User project configuration
################################################################################
option (BUILD_STATIC "Build static version of the library" OFF)
option (WITHOUT_PCL "Exclude pointclouds-based classes" OFF)
# BTA was previously not a setting at all: `find_package(bta)` either found the
# proprietary SDK in the prefix or it did not, and the build silently became a
# different library. `WITHOUT_BTA` makes the off state *choosable*, which is what
# a consumer needs in order to test against it — and what a packager needs in
# order to ship a libtoffy that does not mention a camera protocol. The *result*
# is exported either way as `toffy_WITH_BTA`; see the bta block below.
option (WITHOUT_BTA "Exclude the BTA capturer and toffy/bta headers even if the bta SDK is found" OFF)
option (WITH_PCL_CLOUDVIEW "Build pcl-based viewer" OFF)
option (WITH_VISUALIZATION "Add viewer objects. Requires GUI" ON)
option (BUILD_TESTS "Build test code." ON)

message (STATUS "${CMAKE_PROJECT_NAME} options: ")
message (STATUS "\t BUILD_STATIC: " ${BUILD_STATIC})
message (STATUS "\t WITHOUT_PCL: " ${WITHOUT_PCL})
message (STATUS "\t WITHOUT_BTA: " ${WITHOUT_BTA})
message (STATUS "\t WITH_VISUALIZATION: " ${WITH_VISUALIZATION})

################################################################################
# Install options
################################################################################
MESSAGE(STATUS "CMAKE_INSTALL_PREFIX: " ${CMAKE_INSTALL_PREFIX})

set(INSTALL_LIB_DIR lib/ CACHE PATH "Installation directory for libraries")
set(INSTALL_BIN_DIR bin/ CACHE PATH "Installation directory for executables")
set(INSTALL_INCLUDE_DIR include/${PROJECT_NAME} CACHE PATH "Installation directory for header files")
# POSIX layout, unconditionally. The `if(WIN32 AND NOT CYGWIN)` arm that used to choose
# between this and a top-level `cmake/` directory is deleted (P3-13): the platform policy
# near the top of this file refuses a Windows configure, so the branch could never be taken
# — and a branch that can never be taken is not support, it is a reader's trap.
set(DEF_INSTALL_CMAKE_DIR lib/cmake/${PROJECT_NAME})
set(INSTALL_CMAKE_DIR ${DEF_INSTALL_CMAKE_DIR} CACHE PATH "Installation directory for CMake files")



#Collect project definitions
set(DEFINITIONS)
set(LIBS)

#
# devel settings:
#
set(DEVEL_USER $ENV{USER})
set(USER_${DEVEL_USER} 1)

################################################################################
# Build types stuff
################################################################################
set( CMAKE_CONFIGURATION_TYPES "Debug;Release" )

if("${CMAKE_BUILD_TYPE}" STREQUAL "")
   set(CMAKE_BUILD_TYPE Release CACHE STRING "build type default to Release" FORCE)
endif("${CMAKE_BUILD_TYPE}" STREQUAL "")

if(CMAKE_BUILD_TYPE MATCHES Debug)
    set(${PROJECT_NAME}_DEBUG 1)
    add_definitions(-DCM_DEBUG )
endif()
MESSAGE(STATUS "Build type: " ${CMAKE_BUILD_TYPE})
set(CMAKE_DEBUG_POSTFIX -d)

# (PLAT_WINDOWS and its -DPLAT_WINDOWS removed, P3-13: unreachable behind the platform
# policy. The one consumer, apps/tst_pb.cpp, is handled in the same commit.)
if (${CMAKE_SYSTEM_NAME} MATCHES "Linux")
    set(PLAT_LINUX "yes")
    add_definitions(-DPLAT_LINUX)
endif()
if (${CMAKE_SYSTEM_NAME} MATCHES "Darwin")
    set(PLAT_APPLE "yes")
    add_definitions(-DPLAT_APPLE)

    # for macports:
    include_directories ("/opt/local/include")
    link_directories("/opt/local/lib")
endif()

################################################################################
# Install options
################################################################################
MESSAGE(STATUS "CMAKE_INSTALL_PREFIX: " ${CMAKE_INSTALL_PREFIX})

set(INSTALL_LIB_DIR lib/ CACHE PATH "Installation directory for libraries")
set(INSTALL_BIN_DIR bin/ CACHE PATH "Installation directory for executables")
set(INSTALL_INCLUDE_DIR include/${PROJECT_NAME} CACHE PATH "Installation directory for header files")
# POSIX layout, unconditionally. The `if(WIN32 AND NOT CYGWIN)` arm that used to choose
# between this and a top-level `cmake/` directory is deleted (P3-13): the platform policy
# near the top of this file refuses a Windows configure, so the branch could never be taken
# — and a branch that can never be taken is not support, it is a reader's trap.
set(DEF_INSTALL_CMAKE_DIR lib/cmake/${PROJECT_NAME})
set(INSTALL_CMAKE_DIR ${DEF_INSTALL_CMAKE_DIR} CACHE PATH "Installation directory for CMake files")


#
# set these early to override pollution by installed versions
#
# `libraries/internal/` is on the include path but has no install rule, unlike
# `libraries/include/` (which `libraries/CMakeLists.txt` installs wholesale). That
# is the whole point of the split: headers under `internal/` are toffy's own and
# never become shipped API. `toffy_internal/fs_posix.hpp` lives there.
include_directories(
        "${CMAKE_CURRENT_SOURCE_DIR}/libraries/internal/"
        "${CMAKE_CURRENT_SOURCE_DIR}/libraries/include/"
        "${CMAKE_CURRENT_SOURCE_DIR}/modules/core/include/"
        "${CMAKE_CURRENT_SOURCE_DIR}/modules/bta/include/"
        "${CMAKE_CURRENT_SOURCE_DIR}/modules/camera/include/"
        "${CMAKE_CURRENT_SOURCE_DIR}/modules/filters/include/"
        "${CMAKE_CURRENT_BINARY_DIR}/generated/"        
        )

################################################################################
# Build config windows - unix - arm
################################################################################
# The compiler-option choice used to be `if(MSVC) ... else(CMAKE_COMPILER_IS_GNUCC OR
# CMAKE_COMPILER_IS_GNUCXX) ... endif()`. The MSVC arm (a generate_product_version()
# call for Windows resources, a `/W4` forcing block, commented-out VS Express settings,
# and a stale Findbta MODULE_PATH line) is deleted: P3-2's platform policy makes a Windows
# configure stop before any of it, and `else(<condition>)` in CMake ignores the condition,
# so the arm labelled GNU was simply the build. What remains is that arm, unconditional,
# byte-for-byte — verified by diffing CMakeFiles/toffy.dir/flags.make across the change,
# not by eyeballing the block. `cmake/generate_product_version.cmake`, which only this
# call reached, is deleted with it.
#Unix build options

# TODO check compile options for build type, Debug, Release, ....
list(APPEND DEFINITIONS -DEIGEN_DONT_VECTORIZE -DEIGEN_DISABLE_UNALIGNED_ARRAY_ASSERT -DEIGEN_SUPPORT_STAGE=99)
# -Werror=return-type, deliberately this ONE diagnostic and not the blanket -Werror that
# the note further down declines (28 warnings elsewhere, counters.md 15a).
#
# Why this one: falling off the end of a value-returning function is undefined behaviour,
# not style, and `updateConfig` becoming `int` (A23) made that shape live in 45 classes at
# once. Nothing else enumerates them -- the vtable is unchanged, a linker cannot see a
# missing return, and abi_surface.sh compares names. The compiler named all 25 bodies plus
# one trailing `return;` with no value, and the full build (Debug, PCL ON, BTA ON, tests)
# compiles clean with it -- verified in a directory configured with no CMAKE_CXX_FLAGS of
# its own, because an earlier "clean" claim in this session was inherited from a configured
# flag and proved nothing about this line.
#
# If it fires on a configuration not built here (gcc 7.5 on the target), that is a true
# positive with a one-line fix: a caller is reading an unset return register.
add_compile_options(-pthread -g -ggdb -Wall -Wextra -Wno-long-long -Werror=return-type)
#ARM complains if pthread not added explicitly
list(APPEND LIBS pthread)

#######################################
# Build static of dynamic version of the lib. Common options
#######################################
if(BUILD_STATIC)
#Ajust to include also dependencies as static
    set(OpenCV_STATIC ON)
    set(Boost_USE_STATIC_LIBS ON)
    set(Boost_USE_STATIC_RUNTIME ON)
    set (LIB_LINK STATIC)
else(NOT BUILD_STATIC)
#Shared obtions
    list(APPEND DEFINITIONS -DBOOST_ALL_DYN_LINK -DBOOST_ALL_NO_LIB) #Pcl log and ???, dynamic
    set (LIB_LINK SHARED)
endif()
        
################################################################################
# Find dependencies
################################################################################

# rapidjson
#include(ExternalProject)
#include("${CMAKE_SOURCE_DIR}/cmake/rapidjson.cmake")
#include_directories(
#    ${RAPIDJSON_INCLUDE_DIR}
#)
#    ${CMAKE_SOURCE_DIR}/include
#    ${GFLAGS_INCLUDE_DIR}
#    ${BENCHMARK_INCLUDE_DIR}


# Boost
#
# P2-7: no `thread` component. The tree used boost::thread, boost::mutex and
# boost::condition_variable in four classes -- two of them in installed headers,
# where they also forced the headers on every consumer -- and they are
# std::thread, std::mutex and std::condition_variable now.
#
# Measured, so that nobody reads more into this than it says: dropping the
# component changes *nothing* in today's build. `Boost::log_setup`'s imported
# target requires `Boost::thread`, so it stays on the link line and in
# `readelf -d libtoffy.so`'s NEEDED list either way -- diffing the generated
# link command with and without the component gives the same twelve Boost
# libraries. It is dropped because it is no longer ours to ask for, and because
# the logging core is next: the moment Boost.Log goes, an explicit `thread`
# entry would be the only thing keeping a library nobody calls in the link.
# `chrono` stays for now -- boost::date_time, which several filters use for
# timestamps, is a separate library and still needed.
#
# CMP0167: CMake 3.30 deprecated the FindBoost module and CMake 4 removed it.
#
# The contract is CMake 3.x. toffy is deployed on embedded systems whose
# toolchains ship CMake 3 and nothing else, so CMake 3 is what CI is pinned to
# (.github/actions/setup-cmake3) and what this file is written against. Under
# that contract the FindBoost module is not a legacy shim to opt out of: it is
# the lookup that works against a Boost with no CMake package files at all,
# which is the normal shape of a cross-compilation sysroot.
#
# This block used to set CMP0167 to NEW wherever the policy was known, on the
# reasoning that Ubuntu ships Boost's own package files and every other project
# in the chain resolves to them. That is the opposite of the contract, and it
# kept CI red on a *pinned* CMake 3.31.6: NEW forces config mode, config mode
# needs Boost's per-component package files, and the runner's Boost 1.90 does
# not ship them (its BoostConfig.cmake:141 asks for boost_system-config.cmake
# and finds none). Measured 2026-10-28 with cmake 3.31.6 on a machine that has
# those files: with NEW, Boost resolves through
# /usr/lib/aarch64-linux-gnu/cmake/Boost-1.83.0/BoostConfig.cmake; with OLD it
# resolves through FindBoost. Both succeed here, which is exactly why the
# difference was invisible until it was a red pipeline -- the local build cannot
# see the runner's packaging, and the policy chose the path that depends on it.
#
# So: OLD under CMake 3, explicitly, which silences the 3.30 deprecation rather
# than ignoring it and keeps the lookup independent of how Boost was packaged.
# And if someone does build with CMake 4 -- where the module is gone and config
# mode is the only possibility -- say so once, in words, instead of dying on
# "The FindBoost module is removed".
# One more thing, and it is the part that actually decides the runner case:
# FindBoost itself looks for BoostConfig.cmake and, if it finds one, loads it and
# returns — module mode is not a refusal to use the package file, it is a fallback
# if the package file is absent (FindBoost.cmake:584-648 in 3.31). So the policy
# alone still routes a CMake 3 build into whatever BoostConfig the image happens
# to ship, which is the packaging dependency we are trying to get out of. Boost_NO_BOOST_CMAKE
# turns that lookup off and leaves the module to find headers and libraries, the
# same way a sysroot with no CMake package files at all forces it to.
if(CMAKE_VERSION VERSION_LESS 4)
    if(POLICY CMP0167)
        cmake_policy(SET CMP0167 OLD)
    endif()
    set(Boost_NO_BOOST_CMAKE ON
        CACHE BOOL "toffy builds against Boost the way an embedded sysroot provides it: headers and libraries, no CMake package files")
else()
    message(WARNING
        "toffy is built and tested against CMake 3.x, the toolchain the embedded "
        "targets ship (see .github/actions/setup-cmake3). CMake ${CMAKE_VERSION} "
        "has no FindBoost module, so Boost must provide its own package files -- "
        "BoostConfig.cmake plus one per component. If the lookup below fails, the "
        "toolchain is the problem, not this file.")
    if(POLICY CMP0167)
        cmake_policy(SET CMP0167 NEW)
    endif()
endif()
# `filesystem` is gone from this list. Nine shipped files included
# `<boost/filesystem.hpp>`; seven used nothing from it at all (one of them an
# *installed* header, `toffy/base/distAmpl.hpp`), and the two that did
# (`capturerFilter.cpp`, `bta.cpp`) now use POSIX `stat`/`opendir`/`mkdir` via
# `toffy_internal/fs_posix.hpp`. `libtoffy` therefore no longer links
# `libboost_filesystem` -- the same dependency-surface removal `P2-17` did for
# Boost.Log, measured with `readelf -d`.
find_package(Boost
    COMPONENTS program_options system
        date_time serialization chrono
    REQUIRED)
#include_directories(${Boost_INCLUDE_DIRS})
list(APPEND LIBS ${Boost_LIBRARIES})
add_definitions(-DBOOST_ALL_DYN_LINK )

# Unconditional (P3-13): this was `if(NOT MSVC)`, and the platform policy at the top
# of this file means every configure this tree allows takes this arm. The work inside
# — pkg-config, Eigen3, log4cplus — is what actually runs on every supported build.
find_package(PkgConfig)
pkg_search_module(Eigen3 REQUIRED eigen3)
include_directories(${Eigen3_INCLUDE_DIRS})

# log4cplus (P2-17) — the logging backend.
#
# `toffy/logging.hpp` names no backend and no consumer includes this; it is
# here so that `libtoffy.so`'s own link line carries the library.
#
# Found through pkg-config, NOT through `find_package(log4cplus)`, and that
# is a workaround for a measured packaging defect rather than a style
# choice. Ubuntu's liblog4cplus-dev exports
#
#   INTERFACE_LINK_LIBRARIES "/usr/.../librt.a;/usr/.../libnsl.so"
#
# in log4cplusTargets.cmake, and it does not depend on libnsl-dev, so on a
# machine that has liblog4cplus-dev and not libnsl-dev — which is what
# `apt-get install liblog4cplus-dev` produces — the imported target names a
# file that is not there and every link fails with
# "No rule to make target '/usr/.../libnsl.so'". pkg-config gives
# `-llog4cplus` and nothing else. Re-test `find_package(log4cplus)` if the
# package is ever fixed; the imported target is the better mechanism.
# log4cplus: pkg-config first, CMake package config as the fallback. The order is deliberate and it
# is NOT a preference for pkg-config as a mechanism -- see the libnsl note above. On Debian and Ubuntu
# `apt-get install liblog4cplus-dev` provides a .pc but a broken imported target (it names a
# libnsl.so that the package does not depend on, so every link dies on "No rule to make target
# /usr/.../libnsl.so"); a from-source install may ship only the CMake package, and then pkg-config
# alone cannot see it. Both routes are tried, and the threading check below runs whichever answered.
#
# Being exact about why the fallback is here, because it was written on a belief that turned out false.
# I assumed the deployed target's from-source log4cplus shipped a CMake config and no .pc, and that the
# hand-written .pc added to make the build work was therefore unavoidable. It was not: that prefix does
# have lib/pkgconfig/log4cplus.pc, and pkg-config finds it on its own from CMAKE_PREFIX_PATH. The
# hand-written file was never needed, and it named a single-threaded library -- which is precisely how a
# threaded compile came to link a library with no locks in it (toffy#16). The fallback stays because the
# two mechanisms genuinely need not co-occur, not because of this prefix. Both branches were exercised
# on the target: CONFIG forced with -DPKG_CONFIG_EXECUTABLE=/bin/false (reports "discovered via CMake
# package config", threading consistent, so the per-configuration IMPORTED_LOCATION probe resolves the
# real file), and the failure case with neither available (FATAL_ERROR with the remediation).
#
# Worth knowing before trusting any prefix on that machine: the .pc that shipped inside it declares
# Version 2.2.1 -- a toffy version, not a log4cplus one -- for a tree whose headers are 2.0.8, and the
# same lib/ holds liblog4cplus.so.3 (single-threaded, 0 pthread symbols, what liblog4cplus.so points
# at) and liblog4cplus.so.11 (threaded, 12). That prefix is an overlay of two different installs.
pkg_search_module(LOG4CPLUS log4cplus)
set(TOFFY_LOG4CPLUS_DISCOVERY "pkg-config")
set(TOFFY_LOG4CPLUS_LIBFILE "")
if(NOT LOG4CPLUS_FOUND)
    find_package(log4cplus CONFIG QUIET)
    if(TARGET log4cplus::log4cplus)
        set(TOFFY_LOG4CPLUS_DISCOVERY "CMake package config")
        get_target_property(LOG4CPLUS_INCLUDE_DIRS log4cplus::log4cplus
                            INTERFACE_INCLUDE_DIRECTORIES)
        # Resolve the real library file so the threading check has something to inspect and
        # link_directories() has a directory. Imported locations are per-configuration and which one
        # exists depends on how the package was built, so probe the usual names rather than guess.
        get_target_property(TOFFY_LOG4CPLUS_LIBFILE log4cplus::log4cplus IMPORTED_LOCATION)
        if(NOT TOFFY_LOG4CPLUS_LIBFILE OR TOFFY_LOG4CPLUS_LIBFILE MATCHES "NOTFOUND")
            foreach(_l4c_cfg RELEASE RELWITHDEBINFO MINSIZEREL DEBUG)
                get_target_property(_l4c_loc log4cplus::log4cplus
                                    IMPORTED_LOCATION_${_l4c_cfg})
                if(_l4c_loc AND NOT _l4c_loc MATCHES "NOTFOUND")
                    set(TOFFY_LOG4CPLUS_LIBFILE "${_l4c_loc}")
                    break()
                endif()
            endforeach()
        endif()
        if(TOFFY_LOG4CPLUS_LIBFILE AND NOT TOFFY_LOG4CPLUS_LIBFILE MATCHES "NOTFOUND")
            get_filename_component(LOG4CPLUS_LIBRARY_DIRS "${TOFFY_LOG4CPLUS_LIBFILE}" DIRECTORY)
        else()
            set(LOG4CPLUS_LIBRARY_DIRS "")
        endif()
        # The imported target, not a bare -llog4cplus: it carries its own location and usage
        # requirements, so a prefix that is not on the default search path still links.
        set(LOG4CPLUS_LIBRARIES log4cplus::log4cplus)
    endif()
endif()
if(NOT LOG4CPLUS_FOUND AND NOT TARGET log4cplus::log4cplus)
    message(FATAL_ERROR
            "log4cplus not found by pkg-config or as a CMake package. Install liblog4cplus-dev, or "
            "point CMake at a from-source install with -DCMAKE_PREFIX_PATH=<prefix> (that install "
            "ships lib/cmake/log4cplus/log4cplusConfig.cmake and no .pc, so CMAKE_PREFIX_PATH is the "
            "only way it is seen).")
endif()
message(STATUS "log4cplus discovered via ${TOFFY_LOG4CPLUS_DISCOVERY}: "
               "include=${LOG4CPLUS_INCLUDE_DIRS} libs=${LOG4CPLUS_LIBRARIES}")
include_directories(${LOG4CPLUS_INCLUDE_DIRS})
if(LOG4CPLUS_LIBRARY_DIRS)
    link_directories(${LOG4CPLUS_LIBRARY_DIRS})
endif()
list(APPEND LIBS ${LOG4CPLUS_LIBRARIES})

# ── log4cplus threading must agree between header and library ──────────────────────────────
# log4cplus selects the implementation of every internal lock from one macro,
# LOG4CPLUS_SINGLE_THREADED, and defining it is the CONSUMER's job: the library records its choice
# only in which symbols it references. Compile against threaded headers and link a single-threaded
# build, and caller and library disagree about the shape and behaviour of every lock in the library.
# That is not a slower path; it is a data race plus an ODR violation. Measured on the deployed
# target: concurrent toffy::log calls tore their own output and then corrupted the heap
# (`_int_free` inside `DatePatternConverter::convert`), SIGSEGV on some runs and SIGABRT on others,
# while single-threaded logging was untouched — which is why 17 of 21 tests passed and the failure
# looked like it belonged to the one threaded test rather than to the logging backend (toffy#16).
#
# Checked mechanically, both ends: what the header the compiler sees defines, and whether the
# library that will actually be linked references pthreads at all. They have to agree.
option(TOFFY_SKIP_LOG4CPLUS_THREAD_CHECK
       "Skip the log4cplus header/library threading agreement check" OFF)
if(NOT TOFFY_SKIP_LOG4CPLUS_THREAD_CHECK)
    include(CheckCXXSourceCompiles)
    set(CMAKE_REQUIRED_INCLUDES "${LOG4CPLUS_INCLUDE_DIRS}")
    check_cxx_source_compiles(
        "#ifdef LOG4CPLUS_SINGLE_THREADED\n#error \"this backend is single-threaded\"\n#endif\nint main() { return 0; }"
        TOFFY_LOG4CPLUS_HEADERS_THREADED)
    unset(CMAKE_REQUIRED_INCLUDES)

    set(TOFFY_LOG4CPLUS_LIB_PTHREADS "-1")
    # The CMake-config route already knows the exact file; the pkg-config route only names a
    # -L/-l pair, so find the soname-bearing dev symlink there.
    if(NOT TOFFY_LOG4CPLUS_LIBFILE)
        find_path(TOFFY_LOG4CPLUS_LIBDIR NAMES liblog4cplus.so liblog4cplus.dylib
                  PATHS ${LOG4CPLUS_LIBRARY_DIRS} NO_DEFAULT_PATH)
        if(TOFFY_LOG4CPLUS_LIBDIR)
            set(TOFFY_LOG4CPLUS_LIBFILE "${TOFFY_LOG4CPLUS_LIBDIR}/liblog4cplus.so")
        endif()
    endif()
    find_program(TOFFY_NM NAMES nm)
    if(TOFFY_LOG4CPLUS_LIBFILE AND TOFFY_NM)
        execute_process(
            COMMAND sh -c "nm -D '${TOFFY_LOG4CPLUS_LIBFILE}' 2>/dev/null | grep -c pthread || true"
            OUTPUT_VARIABLE TOFFY_LOG4CPLUS_LIB_PTHREADS OUTPUT_STRIP_TRAILING_WHITESPACE)
    endif()

    if(TOFFY_LOG4CPLUS_LIB_PTHREADS STREQUAL "" OR TOFFY_LOG4CPLUS_LIB_PTHREADS LESS 0)
        message(WARNING
            "log4cplus threading check skipped: could not locate the library file or nm. A "
            "single-threaded log4cplus linked against threaded headers corrupts memory under "
            "concurrent logging (toffy#16); check by hand with `nm -D <lib> | grep -c pthread`.")
    elseif(TOFFY_LOG4CPLUS_HEADERS_THREADED AND TOFFY_LOG4CPLUS_LIB_PTHREADS EQUAL 0)
        message(FATAL_ERROR
            "log4cplus threading mismatch: the headers describe a THREADED backend, but the library "
            "${TOFFY_LOG4CPLUS_LIBFILE} references no pthread symbols at all — it was "
            "built with LOG4CPLUS_SINGLE_THREADED=ON. Compiling as threaded against it is a data race "
            "inside the logger and corrupts the heap as soon as two threads log at once (measured: "
            "torn log output, then SIGSEGV/SIGABRT in _int_free — toffy#16). Install or point CMake "
            "at a threaded log4cplus. Define LOG4CPLUS_SINGLE_THREADED, and serialise logging "
            "yourself, only if this process really is single-threaded. Last resort: "
            "-DTOFFY_SKIP_LOG4CPLUS_THREAD_CHECK=ON.")
    elseif(NOT TOFFY_LOG4CPLUS_HEADERS_THREADED AND TOFFY_LOG4CPLUS_LIB_PTHREADS GREATER 0)
        message(WARNING
            "log4cplus threading mismatch the other way: the library at ${TOFFY_LOG4CPLUS_LIBDIR} is "
            "threaded (${TOFFY_LOG4CPLUS_LIB_PTHREADS} pthread symbols) but the headers define "
            "LOG4CPLUS_SINGLE_THREADED, so every lock is compiled away in this build and concurrent "
            "logging will race. Drop that define (or the pkg-config flags that carry it).")
    else()
        message(STATUS "log4cplus threading: headers threaded=${TOFFY_LOG4CPLUS_HEADERS_THREADED}, "
                       "library pthread symbols=${TOFFY_LOG4CPLUS_LIB_PTHREADS} — consistent")
    endif()
endif()

# PCL
if(NOT WITHOUT_PCL)
    find_package(PCL COMPONENTS common filters io sample_consensus segmentation features visualization)
    include_directories(${PCL_INCLUDE_DIRS})
    add_definitions(${PCL_DEFINITIONS})
    list(APPEND LIBS ${PCL_LIBRARIES})
    message (STATUS "PCL_INCLUDE_DIRS: " ${PCL_INCLUDE_DIRS})
    message (STATUS "PCL_LIBRARIES: " ${PCL_LIBRARIES})
    message (STATUS "PCL_VIZ: " ${PCL_VISUALIZATION_FOUND})

    add_definitions(-DPCL_FOUND=1)
    message (STATUS "PCL_FOUND: " ${PCL_FOUND})
    if (NOT PCL_FOUND)
        set(WITHOUT_PCL 1)
    endif()
endif()

# OpenCV

find_package( OpenCV COMPONENTS core imgproc highgui calib3d videoio OPTIONAL_COMPONENTS viz tracking REQUIRED )
message("  OpenCV libs " ${OpenCV_LIBS} )
list(APPEND LIBS ${OpenCV_LIBS})
message("OpenCV " ${OpenCV_VERSION_MAJOR} "." ${OpenCV_VERSION_MAJOR} "." ${OpenCV_VERSION_PATCH})
add_definitions(-DOCV_VERSION_MAJOR=${OpenCV_VERSION_MAJOR} -DOCV_VERSION_MINOR=${OpenCV_VERSION_MINOR} -DOCV_VERSION_PATCH=${OpenCV_VERSION_PATCH})

if(TARGET opencv_viz)
    message("  OpenCV modules: VIZ FOUND " ${OpenCV_LIBS} )
endif()
if(TARGET opencv_tracking)
    message("  OpenCV modules: TRACKING FOUND " ${OpenCV_LIBS} )
endif()

# `OPENCV_TRACKING` used to be added only inside `modules/filters/src/{smoothing,
# tracking}/`, which is the exact bug class that made the old `createFilter()`
# chain unable to reach `kalmanAverage`: the guard tested a macro the build set
# somewhere the guarded code could not see. Defining it here makes one flag mean
# one thing tree-wide, so a guard in any directory -- including `tests/`, which
# needs it to tell "not registered" from "not compiled" -- is honest.
#
# It changes no shipped code: the only sources that test it are the two `init.cpp`
# files that already saw it (measured: `grep -rl OPENCV_TRACKING --include=*.cpp`).
if(OPENCV_TRACKING_FOUND)
    add_definitions(-DOPENCV_TRACKING=1)
endif()

include_directories(${OpenCV_INCLUDE_DIRS})

list(APPEND LIBS ${OpenCV_LIBS})

# Optimisation level is deliberately NOT set here. The `add_definitions(-O2 -fPIC)`
# that used to follow this line landed *after* CMAKE_CXX_FLAGS_<CONFIG> on the
# compiler command line, so it did two kinds of damage: in Debug it was the only
# -O flag at all (CMAKE_CXX_FLAGS_DEBUG is just `-g`), giving an optimised,
# hard-to-debug "Debug" build; in Release it overrode CMake's default -O3 down to
# -O2, so nobody ever got -O3. Letting CMAKE_BUILD_TYPE decide now yields Debug
# -O0, Release -O3, RelWithDebInfo -O2 (all verified from flags.make).
#
# No -fPIC either: the property below makes CMake emit it on every target, which
# is the supported way to ask for position-independent code.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

#
# bta library -- communication with Becom Systems cameras (Argos, Sentis, ...)
#
# TOFFY_WITH_BTA is the exported answer to "is BTA in this libtoffy", and it is
# ALWAYS defined, 0 or 1. That is the whole design: a package-config variable that
# is left undefined reads as false to `if()` and as unknown to everything else, so
# a consumer cannot tell "built without BTA" from "so old it does not say", and the
# silent version of that mistake is a web API that quietly stops exposing the
# endpoints for hardware the build did have. `cmake/Config.cmake.in` substitutes it
# unconditionally, exports it as `toffy_WITH_BTA` and as the component result
# `toffy_BTA_FOUND` (so `find_package(toffy 2.0 REQUIRED COMPONENTS BTA)` fails at
# configure with CMake's own message instead of at compile with "no such file"),
# and puts `TOFFY_WITH_BTA=0|1` on the imported target's interface so an `#ifdef`
# in a consumer reads the library it is linking, not the consumer's guess. That
# last part is the `${toffy__DEFINITIONS}` lesson (P1-3) applied to a feature flag:
# a definition that changes what a consumer compiles belongs to the package.
#
# It is not an ABI switch -- no installed header tests it (measured: `grep HAS_BTA`
# over an install tree is empty; the only in-tree test is modules/core/src/
# filterfactory.cpp) -- it is a *link-surface* switch: `toffy/bta/*.hpp` and the
# `toffy::capturers::Bta` type exist only in a BTA-on build, which is exactly what
# P1-13 is about.
if (WITHOUT_BTA)
    set(TOFFY_WITH_BTA 0)
    message(STATUS "BTA support: OFF (WITHOUT_BTA=ON) -- toffy/bta/*.hpp will not be "
                   "installed and no BTA symbols will be exported")
else()
    find_package( bta )
    if (bta_FOUND)
        message(INFO " bta inc  ${bta_INCLUDE_DIRS}")
        message(INFO " bta lib  ${bta_LIBRARIES}")
        message(INFO " bta defs ${bta_DEFINITIONS}")
        include_directories(${bta_INCLUDE_DIRS})
        list(APPEND LIBS ${bta_LIBRARIES} )
        set(TOFFY_WITH_BTA 1)
        add_definitions(-DHAS_BTA=1)
        message(STATUS "BTA support: ON -- consumers may use toffy/bta/*.hpp and "
                       "find_package(toffy COMPONENTS BTA)")

        if (PLAT_LINUX)
            # for shm_*
            list(APPEND LIBS -lrt)
        endif()
    else()
        set(TOFFY_WITH_BTA 0)
        message(WARNING "BTA support: OFF -- the bta SDK was not found, so toffy/bta/*.hpp "
                        "will not be installed and no BTA symbols will be exported. A "
                        "consumer that needs them must be built against a BTA-on toffy; "
                        "one that asks with COMPONENTS BTA fails at configure. "
                        "Pass -DWITHOUT_BTA=ON to make this deliberate.")
    endif()
endif()
# Internal name, kept in sync: `HAS_BTA` is what the sources and the module guard
# test. Exported code and consumers use TOFFY_WITH_BTA.
set(HAS_BTA ${TOFFY_WITH_BTA})

# Warning flags come from the Unix branch of the compiler check above
# (`add_compile_options(-pthread -g -ggdb -Wall -Wextra -Wno-long-long)`). The
# unconditional `add_definitions(-Wall)` that used to sit here was both redundant
# and wrong twice over: it was outside the compiler check, so it also reached
# MSVC, which does not accept -Wall.
#
# -Werror is NOT enabled globally, and the rest of the tree is what stops it: 28
# warnings outside modules/core (counters.md 15a) would fail every build. It IS
# enabled for toffy_core -- modules/core has been warning-free since P3-4, which
# cleared its 3 warnings with one `using Filter::filter;` in mux.hpp (the root
# cause was Mux *hiding* Filter's overload set, not the P2-12 API change this
# comment used to blame). See modules/core/src/CMakeLists.txt and the CORE_WERROR
# option there. tools/warning_report.sh reports the rest on every CI build.
# See cleanup/dod/programme.md criterion 15.

add_subdirectory(libraries)

add_subdirectory(modules)


# ################################################################################
# # Create lib and target
# ################################################################################

# toffy_3d is only created when PCL is enabled (an OBJECT library needs at least one
# source), so its objects are referenced conditionally here and in
# modules/filters/CMakeLists.txt.
set(TOFFY_3D_OBJ "")
if (PCL_FOUND)
    set(TOFFY_3D_OBJ $<TARGET_OBJECTS:toffy_3d>)
endif()

# Same pattern as toffy_3d: the bta module is only added when the proprietary bta
# library was found, so its objects are referenced conditionally.
set(TOFFY_BTA_OBJ "")
if (HAS_BTA)
    set(TOFFY_BTA_OBJ $<TARGET_OBJECTS:toffy_bta>)
endif()

# This list is flat, and it has to be (P3-14). An attempt to introduce two aggregate
# object targets — one per layer — and reach them instead of enumerating, failed three ways
# in a scratch copy, counted from `CMakeFiles/toffy.dir/link.txt`:
#
#   | reaching the aggregate via                     | objects arriving |
#   |------------------------------------------------|------------------|
#   | `$<TARGET_OBJECTS:toffy_libs>`                  | 0                |
#   | `target_link_libraries(toffy PRIVATE <agg>)`, sourceless | configure error: `No SOURCES given to target` |
#   | the same, with a stub translation unit         | 1 — the stub. The members still arrive as 0 |
#
# `$<TARGET_OBJECTS:t>` is `t`'s own compiled objects; an aggregate whose members are object
# libraries compiles nothing and propagates nothing. The `toffy_libs`/`toffy_filters`
# targets that had been sitting on that misunderstanding are deleted; the enumeration below
# is the single honest source of `libtoffy.so`'s contents, and
# `tools/object_contributions.sh` fails CI if any declared OBJECT library exists in a build
# while contributing no object to it.
#
# Measured, because the reasoning is attractive and wrong. `$<TARGET_OBJECTS:t>` expands to
# the object files **`t` compiles itself**. When `t`'s own sources are `$<TARGET_OBJECTS:u>`
# expressions — which is exactly what `toffy_libs` and `toffy_filters` are — `t` compiles
# nothing, and the nesting does not propagate: referencing the aggregate yields nothing
# (cmake 3.28, aarch64). So those two aggregate targets contribute 0 objects, and the flat
# enumeration below is the only thing putting code into `libtoffy.so`. Decorative targets
# worth removing in their own right — recorded in `cleanup/plan/build-and-hygiene.md` — but
# removing the enumeration is not a cleanup, it is a broken build.
#
# What this list *did* hide is the `P3-8` inversion: `toffy_tracking` was named here, in
# `modules/filters`, and in `libraries/` — three routes for the same three objects, so
# deleting any one changed nothing and no experiment could distinguish the honest edge from
# the lying one. The fix therefore had to be measured on the object list rather than
# deduced, and the verification command for any future edit to this block is:
#
#   cmake --build <build> && tr ' ' '\n' < <build>/CMakeFiles/toffy.dir/link.txt \
#     | grep '\.o$' | sort | diff - /tmp/toffy-objects.baseline
#
add_library( ${PROJECT_NAME} SHARED 
    # libraries/ layer — see P3-14: these are enumerated, not aggregated
    $<TARGET_OBJECTS:toffy_lib_common> 
    $<TARGET_OBJECTS:toffy_lib_tracer> 
    $<TARGET_OBJECTS:toffy_lib_graphs> 
    $<TARGET_OBJECTS:toffy_lib_skel> 

    # modules:
    ${TOFFY_BTA_OBJ} 
    $<TARGET_OBJECTS:toffy_core> 
    # filters layer — same, and toffy_3d only when PCL was found

    $<TARGET_OBJECTS:toffy_base> 
    ${TOFFY_3D_OBJ} 
    $<TARGET_OBJECTS:toffy_capture> 
    $<TARGET_OBJECTS:toffy_detection> 
    $<TARGET_OBJECTS:toffy_import> 
    $<TARGET_OBJECTS:toffy_reproject> 
    $<TARGET_OBJECTS:toffy_smoothing> 
    $<TARGET_OBJECTS:toffy_tracking> 
    $<TARGET_OBJECTS:toffy_viewers> 
    )

target_link_libraries( ${PROJECT_NAME} PUBLIC    ${LIBS}  )
set_property(TARGET ${PROJECT_NAME} PROPERTY VERSION ${PROJECT_VERSION})
#
# SOVERSION is the **major** (`libtoffy.so.2`), not the full version. It used to be
# `${PROJECT_VERSION}`, so the SONAME moved on every patch and a `2.0.1` could not
# be dropped into a deployment without relinking `libtoffy_oatpp`, `boxes` and
# every other consumer — which is where the "one clean rebuild of the whole chain,
# never a partial field deployment" rule came from. Major-only makes an
# ABI-compatible patch drop work with no relink at all.
#
# What that gives up is specific and worth stating, because the loader is the one
# check that was doing it: with the full version in the SONAME, a consumer meets a
# library it was not linked against and **refuses to load**. Measured on this
# toolchain — a consumer needing `libdemo.so.1.0.0`, presented with `1.0.1`, dies
# at exec with "error while loading shared libraries"; the same pair under a
# major-only SONAME loads, and when the change was a return type (toffy's `P2-5`,
# `createFilter` returning `FilterPtr` by value) the mangled name is byte-identical
# across the break, so it loads, calls with every argument one register off, and
# returns garbage with no diagnostic of any kind.
#
# So the SONAME no longer enforces the rule; the release process has to. The rule
# is: any change to a return type, a vtable, or the layout of a public type is a
# new major. `tools/abi_surface.sh` makes the mechanical part of that visible —
# it diffs the exported symbol table against the blessed ABI baseline (kept with the CI wiring in
# the upstream repository) and fails on
# removals and signature changes, which is how `v1.10.0` (deleting `toffy::Event`
# and the virtual `Filter::processEvent`, one vtable slot shorter) would have been
# caught rather than remembered. `tools/api_change_report.sh` covers the part no
# symbol table can see: a changed installed header is a version decision, and the
# decision this property used to make for you.
set_property(TARGET ${PROJECT_NAME} PROPERTY SOVERSION ${PROJECT_VERSION_MAJOR})

# The feature flag a consumer compiles against, on the target's own interface, so
# it travels into the exported `toffyTargets.cmake` and an `#ifdef TOFFY_WITH_BTA`
# in a consumer describes the library it is linking rather than the build it
# happens to be standing in. Always defined, 0 or 1, for the same reason the
# package-config variable is: see the bta block above and P1-13.
target_compile_definitions(${PROJECT_NAME} PUBLIC "TOFFY_WITH_BTA=${TOFFY_WITH_BTA}")
install (TARGETS ${PROJECT_NAME} 
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)


# #Build target dir for config, export and package files
set(generated_dir "${CMAKE_CURRENT_BINARY_DIR}/generated")

# # Add definitions for targets
# # Values:
# #   * Debug: -Dtoffy_DEBUG=1
# #   * Release: -Dtoffy_DEBUG=0
# #   * other: -Dtoffy_DEBUG=X
# #message (DEBUG "DEFINITIONS: ${DEFINITIONS}")
# target_compile_definitions(${PROJECT_NAME} PUBLIC ${DEFINITIONS})
# # toffy_DEBUG only get set alone
# target_compile_definitions(${PROJECT_NAME} PUBLIC "${PROJECT_NAME}_DEBUG=$<CONFIG:Debug>")


# No toffy_export.h. It used to be generated here, added to `headers` and installed,
# which meant `make install` shipped a CMake build artifact to every consumer so
# that 6 public headers could include a macro that did nothing (P3-10).
#
# `generated_dir` stays, and stays on the include path: toffy_config.h is generated
# there too and is genuinely used.

# Generate Config file toffy_config.h
set(config_h_in "${CMAKE_CURRENT_SOURCE_DIR}/cmake/${PROJECT_NAME}_config.h.in")
set(config_h "${generated_dir}/${PROJECT_NAME}/${PROJECT_NAME}_config.h")
configure_file("${config_h_in}" "${config_h}")
list(APPEND headers ${config_h})
install(
   FILES ${config_h}
   DESTINATION "${INSTALL_INCLUDE_DIR}/common"
)

#######################################
# Tests
#######################################

if (BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

#######################################
# Demo app
#######################################

add_subdirectory(apps)

################################################################################
# Install Stuff
################################################################################

#######################################
# Config cmake
#######################################
set(version_config "${generated_dir}/${PROJECT_NAME}ConfigVersion.cmake") #output
set(project_config "${generated_dir}/${PROJECT_NAME}Config.cmake") #output

#Targets name
#   * ${INSTALL_CMAKE_DIR}/${targets_export_name}.cmake
set(targets_export_name "${PROJECT_NAME}Targets")
set(namespace "${PROJECT_NAME}::")

# Set version required to config
write_basic_package_version_file(
    "${version_config}"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

# Configure '<PROJECT-NAME>Config.cmake'
configure_package_config_file("cmake/Config.cmake.in"
    "${project_config}"
    INSTALL_DESTINATION "${INSTALL_CMAKE_DIR}"
)

# Instal config
#   * <prefix>/lib/cmake/toffy/toffyConfig.cmake --> ${project_config}
#   * <prefix>/lib/cmake/toffy/toffyConfigVersion.cmake --> ${version_config}
install(
    FILES "${project_config}" "${version_config}"
    DESTINATION "${INSTALL_CMAKE_DIR}"
)

install(
    EXPORT "${targets_export_name}"
    NAMESPACE "${namespace}"
    DESTINATION "${INSTALL_CMAKE_DIR}/"
)

#Install
#if( NOT BUILD_STATIC)
# There used to be a stray `INCLUDES` on the LIBRARY line here; CMake then
# parsed the following token as the include-dir argument and every consumer's
# exported INTERFACE_INCLUDE_DIRECTORIES gained a literal "${_IMPORT_PREFIX}/
# DESTINATION" entry — a nonexistent path that CMake rejects at generate time
# (reproduced with a 10-line project). The INCLUDES DESTINATION below is the
# real one.
install(
    TARGETS ${PROJECT_NAME}
    EXPORT ${targets_export_name} 
    LIBRARY
        DESTINATION "${INSTALL_LIB_DIR}" COMPONENT library NAMELINK_SKIP
    ARCHIVE
        DESTINATION lib
    RUNTIME
        DESTINATION "${INSTALL_BIN_DIR}" COMPONENT bin
    INCLUDES
        DESTINATION "${INSTALL_INCLUDE_DIR}"
    #We create only the include folder. Our headers have a specfic folder hierarchy
    PUBLIC_HEADER
        DESTINATION "${INSTALL_INCLUDE_DIR}" COMPONENT headers
	)

INSTALL( PROGRAMS ${binaries}
    DESTINATION ${INSTALL_BIN_DIR}
)


#else()
#install(TARGETS toffy
#    EXPORT ${targets_export_name}
#    LIBRARY DESTINATION "${INSTALL_LIB_DIR}" COMPONENT library  INCLUDES NAMELINK_SKIP
#    ARCHIVE DESTINATION lib
#    RUNTIME DESTINATION "${INSTALL_BIN_DIR}" COMPONENT bin
#    PUBLIC_HEADER DESTINATION "${INSTALL_INCLUDE_DIR}" COMPONENT library
#)
#endif()

# #######################################
# # Install well looking header
# #######################################

# #Look for all headers and get path fomarted nicely
# foreach( file ${headers} )
#     #message (DEBUG "dir: ${file}")
#     get_filename_component( dir ${file} DIRECTORY )
#     #message (DEBUG "dir: ${dir}")
#     if(NOT dir MATCHES "(.*)toffy/")
#         LIST( APPEND headers_dirs "${dir}" )
#     else()
#         string(FIND "${dir}" "toffy" pos REVERSE)
#         MATH(EXPR pos "${pos}+4")
#         #MATH(EXPR <output variable> <math expression>)
#         string(SUBSTRING "${dir}" 0 "${pos}" subdir)
#         #message (DEBUG "dir: ${dir}")
#         #message (DEBUG "pos: ${pos}")
#         #message (DEBUG "subdir: ${subdir}")
#         LIST( APPEND headers_dirs "${subdir}" )
#     endif()
# endforeach()
# list( REMOVE_DUPLICATES headers_dirs )

# #Install toffy headers
# INSTALL( FILES ${headers}
#     #DIRECTORY ${headers_dirs}
#     #DESTINATION include
#     DESTINATION ${INSTALL_INCLUDE_DIR}
#     COMPONENT headers
#     #FILES_MATCHING PATTERN "*.hpp"
# )

#######################################
# Copying headers to build directory for windows
#######################################
# Copying headers to the build directory for a Windows IDE: deleted (P3-13).
# Unreachable since P2-2 — and note that the `export(TARGETS ...)` call inside it was
# not Windows-specific, it simply never ran on any platform this tree supports. The
# package config consumers actually use comes from install(EXPORT ...) above, which is
# why removing this changed nothing: no build tree has ever had this file generated.

#######################################
# uninstall target
#######################################
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/cmake_uninstall.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
    IMMEDIATE @ONLY)

add_custom_target(uninstall
    COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake
)

#######################################
# Generating .pc file for pk-config
#######################################
# SET(PKG_CONFIG_REQUIRES "opencv boost") # TODO bta missing pk, pcl?
SET(PKG_CONFIG_LIBDIR
    "\${prefix}/lib/"
)
SET(PKG_CONFIG_INCLUDEDIR
    "\${prefix}/include/"
)
SET(PKG_CONFIG_LIBS
    "-L\${libdir} -l${PROJECT_NAME}"
)
SET(PKG_CONFIG_CFLAGS
    "-I\${includedir}"
)

CONFIGURE_FILE(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/pkg-config.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.pc"
)

install(
    FILES "${CMAKE_BINARY_DIR}/${PROJECT_NAME}.pc"
    DESTINATION lib/pkgconfig
)

################################################################################
# Formatting (P2-15)
################################################################################
# 'make format' and 'make format-check' over modules/core. Scoped there for the
# same reason CORE_WERROR is: that is the part of the tree held to a standard.
# See cmake/Formatting.cmake for the pinned version and for why format-check is
# red until the tree is actually formatted.
include(Formatting)

################################################################################
# Documentation
################################################################################
# add a target to generate API documentation with Doxygen
include(docs/CMakeLists.txt OPTIONAL)

################################################################################
# Test
################################################################################
# TODO move to a file
#CPACK
include(InstallRequiredSystemLibraries)

SET (CPACK_GENERATOR "DEB;TGZ")
SET (CPACK_SOURCE_GENERATOR "TGZ")
SET (CPACK_INCLUDE_TOPLEVEL_DIRECTORY "1")
SET (CPACK_PACKAGE_NAME ${PROJECT_NAME})
set (CPACK_RESOURCE_FILE_LICENSE "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE")
set (CPACK_RESOURCE_FILE_README "${CMAKE_CURRENT_SOURCE_DIR}/README.md")
set (CPACK_RESOURCE_FILE_WELCOME "${CMAKE_CURRENT_SOURCE_DIR}/Welcome.txt")
#set (CPACK_PACKAGE_ICON ".ico")
set (CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
SET (CPACK_PACKAGE_FILE_NAME "${CPACK_PACKAGE_NAME}-${CPACK_PACKAGE_VERSION}-${CMAKE_SYSTEM_NAME}-${CPACK_DEBIAN_PACKAGE_ARCHITECTURE}")
set(CPACK_SOURCE_PACKAGE_FILE_NAME "${CPACK_PACKAGE_NAME}-${CPACK_PACKAGE_VERSION}-${CMAKE_SYSTEM_NAME}-${CPACK_DEBIAN_PACKAGE_ARCHITECTURE}")

SET (CPACK_PACKAGE_VENDOR " VoXel Interaction Design ")
SET (CPACK_PACKAGE_DESCRIPTION "Linz 3D computer vision library")
#set (CPACK_PACKAGE_DESCRIPTION_FILE "description.txt")

SET (CPACK_PACKAGE_DESCRIPTION_SUMMARY "Linz 3D computer vision library")
SET (CPACK_PACKAGE_CONTACT "VoXel Interaction Design <office@voxel.at>")
SET (CPACK_SOURCE_IGNORE_FILES ".*~;")

if ("${CPACK_GENERATOR}" STREQUAL "DEB")
    set(CPACK_DEB_COMPONENT_INSTALL ON)
    set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "amd64")
    if(LINUX32)
        set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "i386")
    endif(LINUX32)
    set(CPACK_DEBIAN_PACKAGE_NAME ${CPACK_PACKAGE_NAME})
    set(CPACK_DEBIAN_PACKAGE_MAINTAINER ${CPACK_PACKAGE_CONTACT})
    set(CPACK_DEBIAN_PACKAGE_HOMEPAGE "http://www.voxel.at/")
endif()
if ("${CPACK_GENERATOR}" STREQUAL "TGZ")
    set(CPACK_TGZ_COMPONENT_INSTALL ON)
    set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY ON)
    set(CPACK_COMPONENT_INCLUDE_TOPLEVEL_DIRECTORY ON)
    set(CPACK_ARCHIVE_COMPONENT_INSTALL ON)
endif()
SET (CPACK_TOPLEVEL_TAG ".${CMAKE_SYSTEM_NAME}-${CPACK_DEBIAN_PACKAGE_ARCHITECTURE}")
SET (CPACK_OUTPUT_FILE_PREFIX "${CMAKE_SYSTEM_NAME}-${CPACK_DEBIAN_PACKAGE_ARCHITECTURE}")
include (CPack)

# ── Complete the public header set (2026-12-27) ──────────────────────────────────────────
# The PUBLIC_HEADER property above only carries what each target declared, and the filter
# modules declare almost none of it: the installed prefix shipped 38 of 68 public headers, so
# e.g. toffy/capture/capturerFilter.hpp was absent while the installed toffy/bta/bta.hpp
# includes it. Nothing noticed, because a stale /usr/local install (toffy 2.0.0, Nov 25)
# happened to supply the gap -- a consumer build that "passed" was compiling against two
# different toffys. Install every public header so the prefix is self-sufficient and the
# standalone-header gate measures the install instead of the host. toffy_internal/ stays out:
# those are implementation helpers, deliberately not shipped (P2-18).
install(
    DIRECTORY
        modules/core/include/
        modules/filters/include/
        modules/bta/include/
        libraries/include/
    DESTINATION "include"
    FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h"
    PATTERN "toffy_internal" EXCLUDE
)
