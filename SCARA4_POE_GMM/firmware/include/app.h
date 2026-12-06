#ifndef S4_APP_H
#define S4_APP_H
void app_init(void);
void app_poll(void);
int  app_busy(void);       /* homing or moving */
#endif
