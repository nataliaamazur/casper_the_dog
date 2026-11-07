#ifndef CONSOLE_H
#define CONSOLE_H

/* Text commands over the USB serial monitor, for bench testing. Non-blocking. */

void console_init(void);
void console_update(void);    /* call every loop */

#endif
