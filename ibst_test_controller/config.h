// config.h - hardware and build settings for the iBooster test controller (spare Series-M VCU, V2 hardware)
//
// Hardware facts below are taken from the VCU V2 schematic and harness drawings and from Munro-VCU
// (stable/VehicleOS): Config_Common_SeriesM.h, _Config_VP1.h, CANHandler.cpp, docs/can.md.
#ifndef IBST_CONFIG_H
#define IBST_CONFIG_H

// ---------------- CAN channels ----------------
// VCU V2: CAN0 = "traction" TJA1051 transceiver, harness VCU_B.1 (H) / VCU_B.2 (L)  -> production: inverter network
//         CAN1 = "vehicle"  TJA1051 transceiver, harness VCU_B.3 (H) / VCU_B.4 (L)  -> production: vehicle network
// The TJA1051 S (silent) pins are not connected, so listen-only on vehicle CAN is done in the CAN controller (ABM).
//
// YAW CAN (read/write): iBooster yaw pair via the YAW_CONNECT flying plug, CAN tool, logger.
#define YAW_CAN            Can0
#define YAW_CAN_BAUD       500000UL
// VEHICLE CAN (READ ONLY): ABS M5 wheel speeds and P_FA, iBooster alert matrix. Never transmit here.
#define VEH_CAN            Can1
#define VEH_CAN_HW         CAN1        // SAM3X controller behind VEH_CAN (must match the line above)
#define VEH_CAN_PMC_ID     ID_CAN1     // its peripheral clock ID
#define VEH_CAN_BAUD       500000UL    // CAN_VEHICLE_NETWORK_SPEED in Munro-VCU

// due_can drives pins 50 (CAN0) and 48 (CAN1) as transceiver enables unless told not to. On the V2 VCU pin 50
// is a relay output (VP1: BMS relay), so the enable-pin feature is always disabled here.
#define CAN_NO_ENABLE_PIN  255

// ---------------- vehicle CAN decoding ----------------
// ABS M5 wheel speeds read 2.0x GPS speed on VP8. Check VP1 against GPS before Stage 2 (work instruction).
// Prefer fixing the ABS M5 wheel configuration; otherwise set 0.5f here and rebuild.
#define WHEEL_SPEED_CORRECTION 1.0f

// ---------------- outputs held in their safe (off) state ----------------
// The test controller drives nothing on the vehicle. In case the spare VCU sits in a full V2 harness, every
// relay and indicator output is driven to "off" at power-up exactly as production does (Munro-VCU setup()).
// Relay drivers are switched low (VCU_RELAY_PINS_SWITCHED_LOW = true), so off = HIGH. Pins from VP1 config.
#define RELAY_PINS_OFF_HIGH { 46, 47, 49, 50, 51 }   // brakes/steering, immob lock, PDMS, BMS, inverter
#define OUTPUT_PINS_OFF_LOW { 39, 41, 43, 4 }        // drive/neutral/reverse indicators, fan PWM

// ---------------- supervision and diagnostics ----------------
#define WATCHDOG_MS        250     // hardware watchdog: a stalled loop resets the controller (all frames stop)
#define LED_PIN            13      // Due "L" LED: slow blink idle, solid during a run, fast blink = halted
#define SERIAL_BAUD        115200  // programming port, same as Munro-VCU
#define DIAG_PERIOD_MS     1000    // one status line per second on the serial port
#define RX_DRAIN_LIMIT     32      // frames read per channel per loop pass

#endif
