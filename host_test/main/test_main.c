#include <stdlib.h>
#include "unity.h"

void setUp(void) {}
void tearDown(void) {}

void run_motion_tests(void);
void run_tap_tests(void);
void run_surface_tests(void);

/* On the IDF linux target the FreeRTOS POSIX port provides main() and calls
 * app_main(); exit() so the process ends with the failure count as status. */
void app_main(void)
{
    UNITY_BEGIN();
    run_motion_tests();
    run_tap_tests();
    run_surface_tests();
    exit(UNITY_END());
}
