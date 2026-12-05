/*
    pinMode and digitalRead/Write for the Raspberry Pi Pico W RP2040
    Copyright (c) 2022 Earle F. Philhower, III <earlephilhower@yahoo.com>

    This library is free software; you can redistribute it and/or
    modify it under the terms of the GNU Lesser General Public
    License as published by the Free Software Foundation; either
    version 2.1 of the License, or (at your option) any later version.

    This library is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
    Lesser General Public License for more details.

    You should have received a copy of the GNU Lesser General Public
    License along with this library; if not, write to the Free Software
    Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

#include "Arduino.h"
#include <cyw43_wrappers.h>

// Since arduino-pico #3657 (post-6.4.0, commit fa2485a7), cores/rp2040/cyw43_wrappers.cpp
// provides strong definitions of pinMode/digitalWrite/digitalRead for every CYW43 board.
// Older arduino-pico releases only provide weak defaults in wiring_digital.cpp and rely on
// the variant's digital.cpp to route them through cyw43_*.
//
// Marking these definitions weak handles both:
//   - On post-#3657 cores, libFrameworkArduino.a(cyw43_wrappers.cpp.o)'s strong symbols
//     override these without a multiple-definition link error.
//   - On pre-#3657 cores, this object file is linked before libFrameworkArduino.a, so
//     these weak definitions win over wiring_digital.cpp.o's weak defaults.
extern "C" void pinMode(pin_size_t pin, PinMode mode) __attribute__((weak));
extern "C" void pinMode(pin_size_t pin, PinMode mode) {
    cyw43_pinMode(pin, mode);
}

extern "C" void digitalWrite(pin_size_t pin, PinStatus val) __attribute__((weak));
extern "C" void digitalWrite(pin_size_t pin, PinStatus val) {
    cyw43_digitalWrite(pin, val);
}

extern "C" PinStatus digitalRead(pin_size_t pin) __attribute__((weak));
extern "C" PinStatus digitalRead(pin_size_t pin) {
    return cyw43_digitalRead(pin);
}
