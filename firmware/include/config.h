// Rover drive firmware configuration. Two ESP32s drive the rover, one per side, each with a W5500 on the rover's
// network switch. The base station laptop sends them commands over the radio (LINK.md).
#pragma once

#include <stdint.h>

#define FIRMWARE_VERSION_MAJOR 3  // 3.x: the Ethernet (W5500) edition, branch ethernet-udp; 2.x is the USB serial one
#define FIRMWARE_VERSION_MINOR 1  // 3.1: two ESP32s (left and right) on the radio network, driven from the base station
#define FIRMWARE_VERSION_PATCH 0

// Which side this board drives. The PlatformIO environment sets it: pio run -e left / pio run -e right.
#define DRIVE_SIDE_LEFT 0
#define DRIVE_SIDE_RIGHT 1
#ifndef DRIVE_SIDE
#error "Build with -e left or -e right (DRIVE_SIDE): each ESP32 drives one side of the rover"
#endif

// USB: flashing only, plus a few lines of bring-up text at this baud. The packets travel over Ethernet.
#define SERIAL_BAUD 115200

<<<<<<< HEAD
// The W5500 module on SPI. The ESP32's usual SPI pins are not used, so the bus is routed to free GPIOs; at this clock
// that works through the GPIO matrix.
// SCLK, MOSI, MISO and INT differ between the boards as they are wired: the left board uses the ESP32's native VSPI
// pins (18/23/19) and has no INT wire; the right one uses free GPIOs through the GPIO matrix.
=======
// W5500 SPI wiring. The left ESP32 (192.168.1.71) uses the pins wired on that
// board; the right ESP32 (192.168.1.72) keeps the original pin assignment.
>>>>>>> cf2386b (W5500 working)
#if DRIVE_SIDE == DRIVE_SIDE_LEFT
#define W5500_SCLK_PIN 18
#define W5500_MOSI_PIN 23
#define W5500_MISO_PIN 19
<<<<<<< HEAD
#define W5500_INT_PIN -1   // not wired: the driver polls the W5500 every 10 ms
=======
#define W5500_INT_PIN -1   // left-board INT is not wired; use polling
>>>>>>> cf2386b (W5500 working)
#else
#define W5500_SCLK_PIN 16
#define W5500_MOSI_PIN 17
#define W5500_MISO_PIN 34  // input-only GPIO: fine for an input
<<<<<<< HEAD
#define W5500_INT_PIN 35   // input-only GPIO; -1 if INT is not wired (the driver then polls the W5500 every 10 ms)
=======
#define W5500_INT_PIN 35   // right-board INT wire
>>>>>>> cf2386b (W5500 working)
#endif
#define W5500_CS_PIN 5     // a strapping pin, but its boot level (high) is a chip select's idle level
#define W5500_RST_PIN 4
#define W5500_SPI_MHZ 8   // through the GPIO matrix and jumper wires; 50 small packets a second need no more

// Addresses on the radio network (the MikroTik link, 192.168.1.0/24). Each ESP32 has a static address and takes
// commands only from the base station laptop's address, which must therefore be static too. All three must match the
// drive node's left_host / right_host (config/drive.yaml) and the base station's network settings (LINK.md).
#define BASE_IP_OCTETS 192, 168, 1, 2
#define LEFT_ESP_IP_OCTETS 192, 168, 1, 71
#define RIGHT_ESP_IP_OCTETS 192, 168, 1, 72
#define NETMASK_OCTETS 255, 255, 255, 0
#define ESP_UDP_PORT 47700        // both ESP32s receive DRIVE_COMMAND here, only from BASE_IP
#define LEFT_BASE_UDP_PORT 47701  // the left one sends DRIVE_STATUS (and PROFILE) to BASE_IP here
#define RIGHT_BASE_UDP_PORT 47702 // the right one here

#if DRIVE_SIDE == DRIVE_SIDE_LEFT
#define ESP_IP_OCTETS LEFT_ESP_IP_OCTETS
#define BASE_UDP_PORT LEFT_BASE_UDP_PORT
#define DRIVE_SIDE_NAME "left"
#else
#define ESP_IP_OCTETS RIGHT_ESP_IP_OCTETS
#define BASE_UDP_PORT RIGHT_BASE_UDP_PORT
#define DRIVE_SIDE_NAME "right"
#endif

// Open-loop calibration: PWM 255 drives a wheel at this many rpm. 94.7 rpm on a 0.28 m wheel is 5 km/h.
// Must match the drive node's `max_wheel_rpm` parameter (the node warns if they differ). It is a motor property, so it
// stays the same when the wheels are swapped; only the drive node's wheel diameter changes.
#define MAX_WHEEL_RPM 94.7f

// Safety and smoothness.
#define COMMAND_TIMEOUT_MS 300  // stop if no valid DRIVE_COMMAND for this long (15 lost commands in a row on the radio)
// The W5500 can drop out while the ESP32 keeps running (lib/udp_frames/src/link_watchdog.h): once commands have been
// heard, this long without one restarts the ESP32, which initialises the W5500 again. A radio dropout longer than this
// also restarts it, which is harmless: the motors are already off. 0 turns it off.
#define LINK_RESTART_SILENCE_MS 2000
#define SLEW_PWM_PER_S 1020.0f  // max PWM change per second while driving (255 in 250 ms); 0 = unlimited. Stops are immediate.

// Timing.
#define LOOP_WATCHDOG_MS 1000  // a loop that stops running for this long resets the ESP32 (it boots with motors off)
#define CONTROL_PERIOD_MS 10  // state machine + PWM update
#define STATUS_PERIOD_MS 100  // DRIVE_STATUS to the base station

// Status LED (on-board LED of the DOIT DevKit V1): solid = driving, fast blink = e-stop, slow blink = waiting.
#define STATUS_LED_PIN 2

// Motor drivers: one direction pin and one PWM pin each. forward_level is the direction pin level that drives the
// wheel forward.
struct MotorPins {
  uint8_t dir_pin;
  uint8_t pwm_pin;
  uint8_t forward_level;
};

// Each board has a front and a rear motor driver. The motors of
// the right side are mounted mirrored; if a wheel turns backward on the bench (README, "First test on the bench"),
// flip its forward_level here for that side and reflash that board.
#if DRIVE_SIDE == DRIVE_SIDE_LEFT
<<<<<<< HEAD
// As wired on the left board. GPIO 12 (rear DIR) is a strapping pin: if the board fails to boot with the motor
// driver connected (the driver pulls it high at power-up), move that wire to a free non-strapping GPIO.
static const MotorPins kFrontMotor = {32, 33, 1};
static const MotorPins kRearMotor = {12, 13, 1};
=======
static const MotorPins kFrontMotor = {32, 33, 1};
static const MotorPins kRearMotor = {12, 14, 1};
>>>>>>> cf2386b (W5500 working)
#else
static const MotorPins kFrontMotor = {25, 26, 1};
static const MotorPins kRearMotor = {12, 13, 1};
#endif

// The middle wheel of the 6-wheel chassis on this side. Not driven on this rover; its pins are held at PWM 0.
// Set DRIVE_MIDDLE_WHEEL to 1 to drive it with the average of the front and rear wheels. The left board has no middle
// motor pins (32/33 are its front motor).
#define DRIVE_MIDDLE_WHEEL 0
#if DRIVE_SIDE == DRIVE_SIDE_RIGHT
#define HAS_MIDDLE_MOTOR 1
static const MotorPins kMiddleMotor = {32, 33, 0};
#else
#define HAS_MIDDLE_MOTOR 0
#endif
#if DRIVE_MIDDLE_WHEEL && !HAS_MIDDLE_MOTOR
#error "DRIVE_MIDDLE_WHEEL needs middle motor pins on this side"
#endif
