idf_component_register(SRCS "test_main.c" "test_tap.c" "test_motion.c" "test_surface.c"
                       INCLUDE_DIRS "."
                       REQUIRES unity airmouse_core
                       WHOLE_ARCHIVE)
