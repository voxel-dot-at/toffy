add_subdirectory(src)

# No aggregate target here, and that is a measured decision, not an omission (P3-14).
#
# `add_library(toffy_libs OBJECT $<TARGET_OBJECTS:toffy_lib_common> …)` used to sit here.
# It contributed **zero objects** to `libtoffy.so`: `$<TARGET_OBJECTS:t>` expands to what
# `t` compiles itself, and when `t`'s sources are other targets' object expressions, `t`
# compiles nothing. Three forms were tried, in a scratch copy, each counted from
# `CMakeFiles/toffy.dir/link.txt`:
#
#   | aggregate reached by                                   | objects arriving |
#   |--------------------------------------------------------|------------------|
#   | `$<TARGET_OBJECTS:toffy_libs>`                          | 0                |
#   | `target_link_libraries(toffy PRIVATE toffy_libs)`, sourceless | configure error: `No SOURCES given to target` |
#   | same, with a stub translation unit added                | 1 — the stub. The linked members still arrive as 0 |
#
# So an aggregate of object libraries cannot aggregate, in cmake 3.28, in either spelling
# available. What remains is the flat enumeration in the top-level `add_library(toffy
# SHARED …)`, which is the thing that has always put code in the library, and
# `tools/object_contributions.sh`, which fails CI if any enumerated or declared object
# source exists in a build while contributing nothing to it.

install(DIRECTORY "include/" DESTINATION "include/")
