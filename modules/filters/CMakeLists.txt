
add_subdirectory(src)

# No aggregate target here either — see `libraries/CMakeLists.txt` for the measurements
# (P3-14). `toffy_filters` used to list every filter module's objects and delivered none of
# them to the link; the modules are enumerated directly in the top-level
# `add_library(toffy SHARED …)`, which is where the conditional `TOFFY_3D_OBJ` handling lives
# now that nothing here needs it.