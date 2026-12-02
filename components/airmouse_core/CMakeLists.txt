# Hardware-independent logic (no FreeRTOS, BLE or drivers) so it can be
# unit-tested on the host: see ../../host_test
idf_component_register(SRCS "tap.c" "motion.c" "surface.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES log)

# sqrtf/sinf/... come from libm (linked implicitly on ESP targets, not on linux)
target_link_libraries(${COMPONENT_LIB} PUBLIC m)
