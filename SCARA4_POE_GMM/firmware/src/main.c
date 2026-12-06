/* main.c - SCARA4 firmware entry point (MAX32690 EV kit). */
#include "hal.h"
#include "app.h"
#include "controller.h"

int main(void)
{
    hal_init();
    app_init();                               /* TMC2209 setup, encoder sync, self-test */
    hal_start_timers(step_isr, ctrl_isr);     /* 40 kHz step generator, 1 kHz control    */
    for (;;) app_poll();                      /* host commands + homing                 */
}
