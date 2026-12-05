#pragma once

// when the chip crashes (panic, watchdog, stack overflow) esp-idf saves a core dump to the coredump partition
// before restarting. crash_check reads it on the next boot, turns it into two short lines and clears it, and
// crash_send sends those lines to the server, so we find out what crashed even when the robot was on battery
// with no usb cable. console.py turns the backtrace addresses into file:line

// call once at boot, before wifi
void crash_check(void);

// sends the crash lines (if the last restart was a crash). called every time we connect to the server
void crash_send(void);
