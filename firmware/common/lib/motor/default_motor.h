// Copyright (c) 2021 Juan Miguel Jimeno
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DEFAULT_MOTOR
#define DEFAULT_MOTOR

#include <Arduino.h>
#ifdef ESP32
#include <ESP32Servo.h>
#else
#include <Servo.h>
#endif
#include "config.h"
#if defined(ESP32) && ESP_ARDUINO_VERSION_MAJOR < 3
inline void analogWriteFrequency(uint8_t pin, double frequency)
{
  analogWriteFrequency(frequency);
}
#elif defined(PICO)
inline void analogWriteFrequency(double frequency)
{
  analogWriteFreq(frequency);
}
inline void analogWriteFrequency(uint8_t pin, double frequency)
{
  analogWriteFreq(frequency);
}
#endif
#if !defined(ESP32) || ESP_ARDUINO_VERSION_MAJOR < 3
// ESP32 Arduino core 3.x sets the resolution per pin; elsewhere it is global
inline void analogWriteResolution(uint8_t pin, uint8_t bits)
{
  analogWriteResolution(bits);
}
#endif

#include "motor_interface.h"
#include "mcu_env.h"

// Short brake: both half-bridges pulled to the same rail so the motor windings
// are shorted and the rotor is damped, instead of letting it coast.
//
// This was `#ifdef USE_SHORT_BRAKE`, emitted by nothing -- not the generator,
// not platformio.ini, not any config -- so the coast branch is the only one
// that has ever been compiled, on every board, and the brake() of a BTS7960
// robot has been releasing the wheels rather than holding them. It is an env
// key now (`short_brake`), read once in initMotors(), and it defaults ON
// because that is what the code was written to do.
bool motorShortBrake();

// A motor pin's first state is LOW, set before it becomes an output: the level is
// latched first, so the pin goes from floating straight to low with no glitch to
// whatever the output register held. Every driver below does this for every pin
// before it enables anything (user, 2026-10-08: "For real robots, the motor output
// must be initialized to stop immediately" -- a BTS7960 robot's constructor raised
// its enable pin while IN_A / IN_B were still floating inputs).
inline void motorPinLow(int pin)
{
    if (pin < 0) return;
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

class Generic2: public MotorInterface
{
    private:
        float pwm_frequency_;
        int pwm_bits_;
        int in_a_pin_;
        int in_b_pin_;
        int pwm_pin_;

    protected:
        void forward(int pwm) override
        {
            if (in_a_pin_ < 0) return;
            digitalWrite(in_a_pin_, HIGH);
            digitalWrite(in_b_pin_, LOW);
            analogWrite(pwm_pin_, abs(pwm));
        }

        void reverse(int pwm) override
        {
            if (in_a_pin_ < 0) return;
            digitalWrite(in_a_pin_, LOW);
            digitalWrite(in_b_pin_, HIGH);
            analogWrite(pwm_pin_, abs(pwm));
        }

    public:
        Generic2(float pwm_frequency, int pwm_bits, bool invert, int pwm_pin, int in_a_pin, int in_b_pin): 
            MotorInterface(invert),
            pwm_frequency_(pwm_frequency),
            pwm_bits_(pwm_bits),
            in_a_pin_(in_a_pin),
            in_b_pin_(in_b_pin),
            pwm_pin_(pwm_pin)
        {
        }

        void begin() override
        {
            if (in_a_pin_ < 0) return;
            motorPinLow(pwm_pin_);
            motorPinLow(in_a_pin_);
            motorPinLow(in_b_pin_);

            if(pwm_frequency_ > 0)
            {
                analogWriteFrequency(pwm_pin_, pwm_frequency_);
            }
            analogWriteResolution(pwm_pin_, pwm_bits_);

            //ensure that the motor is in neutral state during bootup
            analogWrite(pwm_pin_, abs(0));
        }

        void brake() override
        {
            if (in_a_pin_ < 0) return;
            analogWrite(pwm_pin_, 0);
            if (motorShortBrake()) {
                digitalWrite(in_a_pin_, HIGH); // short brake
                digitalWrite(in_b_pin_, HIGH);
            }
        }
};

class Generic1: public MotorInterface
{
    private:
        float pwm_frequency_;
        int pwm_bits_;
        int in_pin_;
        int pwm_pin_;

    protected:
        void forward(int pwm) override
        {
            if (in_pin_ < 0) return;
            digitalWrite(in_pin_, HIGH);
            analogWrite(pwm_pin_, abs(pwm));
        }

        void reverse(int pwm) override
        {
            if (in_pin_ < 0) return;
            digitalWrite(in_pin_, LOW);
            analogWrite(pwm_pin_, abs(pwm));
        }

    public:
        Generic1(float pwm_frequency, int pwm_bits, bool invert, int pwm_pin, int in_pin, int unused=-1): 
            MotorInterface(invert),
            pwm_frequency_(pwm_frequency),
            pwm_bits_(pwm_bits),
            in_pin_(in_pin),
            pwm_pin_(pwm_pin)
        {
        }

        void begin() override
        {
            if (in_pin_ < 0) return;
            motorPinLow(pwm_pin_);
            motorPinLow(in_pin_);

            if(pwm_frequency_ > 0)
            {
                analogWriteFrequency(pwm_pin_, pwm_frequency_);
            }
            analogWriteResolution(pwm_pin_, pwm_bits_);

            //ensure that the motor is in neutral state during bootup
            analogWrite(pwm_pin_, abs(0));
        }

        void brake() override
        {
            if (in_pin_ < 0) return;
            analogWrite(pwm_pin_, 0);
        }
};

class BTS7960: public MotorInterface
{
    private:
        float pwm_frequency_;
        int pwm_bits_;
        int enable_pin_;
        int in_a_pin_;
        int in_b_pin_;
        int pwm_max_;

        // In the two-PWM scheme the "pwm" pin is not a PWM pin at all: IN_A and
        // IN_B carry the complementary PWM and the third pin is the driver's
        // enable, held high for as long as the motor exists. A BTS7960 module
        // has R_EN / L_EN; the Waveshare General Driver's TB6612 has its PWMA /
        // PWMB tied to the same role. Doing it here, from the pin the config
        // already names, is what makes `gpio_out: 25=1,26=1` unnecessary --
        // the enable lines are part of the driver, not of the board init.
        static void enable(int pin)
        {
            if (pin < 0) return;
            pinMode(pin, OUTPUT);
            digitalWrite(pin, HIGH);
        }

    protected:
        void forward(int pwm) override
        {
            if (in_a_pin_ < 0) return;
            if (motorShortBrake()) {
                analogWrite(in_a_pin_, pwm_max_ - abs(pwm));
                analogWrite(in_b_pin_, pwm_max_); // short brake
            } else {
                analogWrite(in_a_pin_, 0);
                analogWrite(in_b_pin_, abs(pwm));
            }
        }

        void reverse(int pwm) override
        {
            if (in_a_pin_ < 0) return;
            if (motorShortBrake()) {
                analogWrite(in_b_pin_, pwm_max_ - abs(pwm));
                analogWrite(in_a_pin_, pwm_max_); // short brake
            } else {
                analogWrite(in_b_pin_, 0);
                analogWrite(in_a_pin_, abs(pwm));
            }
        }

    public:
        BTS7960(float pwm_frequency, int pwm_bits, bool invert, int enable_pin, int in_a_pin, int in_b_pin): 
            MotorInterface(invert),
            pwm_frequency_(pwm_frequency),
            pwm_bits_(pwm_bits),
            enable_pin_(enable_pin),
            in_a_pin_(in_a_pin),
            in_b_pin_(in_b_pin),
            pwm_max_((1 << pwm_bits) - 1)
        {
        }
    
        BTS7960(float pwm_frequency, int pwm_bits, bool invert, int in_a_pin, int in_b_pin): 
            MotorInterface(invert),
            pwm_frequency_(pwm_frequency),
            pwm_bits_(pwm_bits),
            enable_pin_(-1),
            in_a_pin_(in_a_pin),
            in_b_pin_(in_b_pin),
            pwm_max_((1 << pwm_bits) - 1)
        {
        }

        void begin() override
        {
            if (in_a_pin_ < 0) return;
            // Both inputs low before the bridge is enabled, never after: enabled
            // with floating inputs, a half-bridge drives the motor.
            motorPinLow(enable_pin_);
            motorPinLow(in_a_pin_);
            motorPinLow(in_b_pin_);

            if(pwm_frequency_ > 0)
            {
                analogWriteFrequency(in_a_pin_, pwm_frequency_);
                analogWriteFrequency(in_b_pin_, pwm_frequency_);
            }
            analogWriteResolution(in_a_pin_, pwm_bits_);
            analogWriteResolution(in_b_pin_, pwm_bits_);

            //ensure that the motor is in neutral state during bootup
            analogWrite(in_a_pin_, 0);
            analogWrite(in_b_pin_, 0);
            enable(enable_pin_);
        }

        void brake() override
        {
            if (in_a_pin_ < 0) return;
            if (motorShortBrake()) {
                analogWrite(in_a_pin_, pwm_max_);
                analogWrite(in_b_pin_, pwm_max_); // short brake
            } else {
                analogWrite(in_b_pin_, 0);
                analogWrite(in_a_pin_, 0);
            }
        }
};

class ESC: public MotorInterface
{
    private:
        Servo motor_;
        int pwm_pin_;

    protected:
        void forward(int pwm) override
        {
            if (pwm_pin_ < 0) return;
            motor_.writeMicroseconds(1500 + pwm);
        }

        void reverse(int pwm) override
        {
            if (pwm_pin_ < 0) return;
            motor_.writeMicroseconds(1500 + pwm);
        }

    public:
        ESC(float pwm_frequency, int pwm_bits, bool invert, int pwm_pin, int unused=-1, int unused2=-1): 
            MotorInterface(invert),
            pwm_pin_(pwm_pin)
        {
        }

        void begin() override
        {
            if (pwm_pin_ < 0) return;
            motor_.attach(pwm_pin_);
            
            //ensure that the motor is in neutral state during bootup
            motor_.writeMicroseconds(1500);
        }

        void brake() override
        {
            if (pwm_pin_ < 0) return;
            motor_.writeMicroseconds(1500);         
        }
};

#endif