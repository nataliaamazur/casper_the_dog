#ifndef SIM_ARDUINO_H
#define SIM_ARDUINO_H

/* FAKE Arduino.h, only used by the laptop simulation ([env:native]).
 * The real robot code includes <Arduino.h>; on the laptop it gets this file instead,
 * which provides just enough for leg.cpp, homing.cpp, state_machine.cpp, console.cpp. */

#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdarg.h>

#define LOW          0
#define HIGH         1
#define INPUT        0
#define OUTPUT       1
#define INPUT_PULLUP 2

uint32_t millis(void);                 /* simulated time, see sim.cpp */
void     delay(uint32_t ms);
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int  digitalRead(int) { return HIGH; }

class SimSerial {
public:
    void begin(unsigned long) {}
    int  available(void);              /* commands fed in by sim_main.cpp */
    int  read(void);
    void print(const char *s)   { fputs(s, stdout); }
    void println(const char *s) { puts(s); }
    void println(void)          { putchar('\n'); }
    int  printf(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
        va_list ap; va_start(ap, fmt);
        int n = vprintf(fmt, ap);
        va_end(ap);
        return n;
    }
};
extern SimSerial Serial;

#endif
