#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
#include <Arduino.h>

// TODO(adc): TEMPORARY - set back to 0 once the MCP3428 answers on I2C.
// 1 lets the laser (DAC) run while the ADC is not responding: the ADC no longer
// raises the i2c fault (a failing DAC still does). With the ADC silent there is
// NO over-current trip and NO thermistor / over-temperature protection, so use it
// only with the laser diode disconnected or on a dummy load. Builds print a warning
// and the GUI shows a banner while it is in effect.
#define CFG_LASER_WITHOUT_ADC 1
// EXPERIMENT (2026-12-05, not committed): cap.arm command, 100 us capture of Vs+/Vs-
// around the next laser ramp end. See src/drivers/FastCapture.h.
#define CFG_FAST_CAPTURE 1

// Every board-specific number lives here. Values marked TODO(board) are
// placeholders that must be checked against the schematic before the laser
// diode is connected.
namespace cfg {
constexpr char FW_VERSION[] = "viridian-0.1.1";

// ---- I2C ----------------------------------------------------------------
constexpr uint8_t DAC_I2C_ADDR = 0x60;  // MCP47FEB22A0
constexpr uint32_t I2C_HZ = 400000;

// ---- DAC (MCP47FEB22, 12 bit, 2 channels) ---------------------------------
constexpr float DAC_VREF = 3.3f;            // VDD used as reference, gain x1
constexpr uint8_t DAC_CH_LASER = 0;         // TODO(board): confirm channel

// ---- ADC (the Nano ESP32's own, A0-A3/A6/A7; A4/A5 are I2C) ---------------
// Channels are pins. Usable range is 0 to about 3.1 V; never above 3.3 V.
constexpr uint8_t ADC_CH_SENSE_P = A0;      // Vs+, laser current sense resistor
constexpr uint8_t ADC_CH_SENSE_N = A1;      // Vs-
constexpr uint8_t ADC_CH_THERM = A2;        // 10k NTC / 10k divider (confirmed by warming it)
constexpr uint8_t ADC_CH_TIA = A3;          // TODO(board): photodiode TIA output (A3 sits near the 0.1 V dark offset)
constexpr float ADC_FULL_SCALE_V = 3.1f;
constexpr uint32_t ADC_PERIOD_MS = 100;
// Each reading averages ADC_SAMPLES samples spread evenly over ADC_WINDOW_US, so the
// TEC's PWM ripple averages out: 10 ms is 100 periods of the 10 kHz PWM, and the
// 156.25 us sample spacing (1.5625 periods) lands on 16 evenly spaced PWM phases.
constexpr uint8_t ADC_SAMPLES = 64;
constexpr uint32_t ADC_WINDOW_US = 10000;
static_assert(ADC_WINDOW_US / 1000 < ADC_PERIOD_MS, "the averaging window must fit in the period");
// Volts at the measured node per volt at the ADC pin (1.0 = no divider).
constexpr float ADC_SCALE_THERM = 1.0f;     // TODO(board)
constexpr float ADC_SCALE_TIA = 1.0f;       // TODO(board)

// ---- Laser --------------------------------------------------------------
// Laser diode: 800 mA max current, case 20-50 C, 2 V max reverse voltage, 1058 nm at
// 25 C, threshold 102.26 mA, 250 mW at 663 mA. (A 210 mW maximum was also quoted;
// TODO(characterize) which applies.) The current limit, 663 mA for now, is the last row
// of the calibration table in src/lookup/LaserCalibration.cpp.
// Wavelength tunes about +0.3 nm/C with case temperature (1064.2 nm near 45.7 C).
// Hard limit, two uses: the set point is clamped to it, and a measured current
// (Safety::laserCurrent_mA) above it while the laser is driven trips over_current: the
// DAC goes to 0 at once and the fault latches until fault.clear.
// 700 mA is provisional (2026-12-05), below the diode's 800 mA maximum. The ESP32's
// measured current reads about 3 % high (724-735 mA where the calibration gives 707), so
// this trips near 680 mA real; TODO(recalibrate) the measured-current reading too.
constexpr float LASER_I_HARD_LIMIT_mA = 700.0f;
// Operating limit for laser.set: 250 mW at 663 mA on the provisional P-I line.
constexpr float LASER_I_MAX_mA = 663.0f;
// Calibration mode (laser.cal, dummy load only): laser.set may go to the table's last
// row (the DAC maximum) and the over-current trip moves to the diode's absolute maximum.
constexpr float LASER_CAL_TRIP_mA = 800.0f;
constexpr float LASER_RAMP_mA_PER_S = 50.0f;
// Measured laser current (Safety::laserCurrent_mA):
//   I = (Vin - Vs-) / (R_TOP + R_BOT) + (Vs+ - Vs-) / R_SENSE
// Vin is the DAC output feeding the setpoint divider (R_TOP, then R_BOT to Vs-); that
// divider current returns through the diode too (under 10 uA); R_TOP + R_BOT = 338.2 k.
// That raw value is then corrected with the calibration below (LASER_ILD_*), which also
// sets its uncertainty (ild_u). The over-current trip uses the corrected value.
constexpr float LASER_SENSE_R_OHMS = 0.1f;
constexpr float LASER_DIV_R_TOP_OHMS = 330.0e3f;
constexpr float LASER_DIV_R_BOT_OHMS = 8.2e3f;
// Relative standard uncertainty of each resistor's value: 1 % parts.
constexpr float LASER_R_REL_UNCERTAINTY = 0.01f;
// Calibration of the measured current (2026-12-07, dummy load): the ESP32 reading against
// the DAC table (itself measured with the user's meter), 60 steps 0-745 mA up and down
// (experiments/2026-12-07_dac_calibration/esp32_vs_dac.csv): reading = 1.0004 x true
// + 3.94 mA. ild = (reading - OFFSET) / GAIN. About that line the reading scatters by
// 13.6 mA (SD) and not repeatably (up and down at one DAC voltage differ by 17 mA SD):
// the ESP32 ADC's nonlinearity as the pin voltages drift. ild_u combines that with the
// fit's gain and offset uncertainty; it replaces the resistor-tolerance estimate (the
// resistors' tolerance is inside the measured gain).
constexpr float LASER_ILD_OFFSET_mA = 3.94f;
constexpr float LASER_ILD_GAIN = 1.0004f;
constexpr float LASER_ILD_U_GAIN = 0.0087f;       // relative
constexpr float LASER_ILD_U_OFFSET_mA = 3.93f;
constexpr float LASER_ILD_U_ADC_mA = 13.6f;
constexpr int8_t PIN_LASER_ENABLE = -1;          // TODO(board): -1 = no enable pin

// ---- TEC (DRV8871 H-bridge on D6/D7, both inputs PWM, no sleep pin) --------------
// IN1 high + IN2 low drives OUT1 -> OUT2, the reverse drives OUT2 -> OUT1, both high
// brakes, both low coasts and sleeps after 1 ms (also the state the DRV8871's 100 k
// pull-downs give while the MCU resets). PWM is drive/brake: duty is the fraction of
// each period the TEC is driven, braked for the rest (see TecOutput.cpp).
constexpr uint8_t PIN_TEC_IN1 = D6;
constexpr uint8_t PIN_TEC_IN2 = D7;
// TEC leads: P (red) on OUT1, N (black) on OUT2. Current OUT1 -> P -> N cools the cold
// plate (simulation), so IN1 driven = cooling. TODO(board): confirm once with a
// thermometer; swapped leads reverse it. If wrong, the loop runs away until over_temp /
// under_temp turn the TEC off.
constexpr bool TEC_HEAT_IS_IN1 = false;
constexpr uint32_t TEC_PWM_HZ = 10000;
constexpr uint8_t TEC_PWM_BITS = 10;
// Duty caps. The DRV8871 runs out of thermal headroom before the TEC (CP30138H, 3.0 A,
// 3.8 V): 30 % duty at 12 V (1.66 A) put its junction at 111 C on a JEDEC board, 60 %
// tripped thermal shutdown. Keep the average TEC voltage near 3 V (about 1.5 A).
constexpr float TEC_VM = 12.0f;                          // H-bridge supply, V
constexpr float TEC_MAX_AVG_V = 3.0f;
constexpr float TEC_MAX_COOL_DRIVE = TEC_MAX_AVG_V / TEC_VM;  // 25 % at 12 V
// Heating needs less: Joule heating and the Peltier effect both warm the plate.
constexpr float TEC_MAX_HEAT_DRIVE = 0.20f;
constexpr float TEC_SLEW_PER_S = 0.5f;          // duty change limit: 5 % per 100 ms
constexpr uint32_t TEC_REVERSE_DWELL_MS = 1000; // held at 0 before reversing (back-EMF)
constexpr float TEC_DEADBAND = 0.02f;           // |command| below this = off, no flip-flop
// The hardware ILIM (64 / R_ILIM(kOhm) A; 24 k = 2.7 A) is a backstop only; about
// 36 k (1.8 A) would match the software cap. There is no heatsink sensor, so no
// heatsink cut-off: TEMP_FAULT_HIGH_C below is for the laser / cold plate.

// Thermistor: TDK B57541G1103F000 (R25 = 10 k +-1 %, B25/100 = 3492 K, R/T curve 8307).
// Steinhart-Hart 1/T = A + B ln R + C (ln R)^3, least-squares fit to the datasheet R/T
// table over 0-70 C; matches it to 0.001 C (the Beta equation is off by up to 0.5 C).
constexpr float THERM_SH_A = 8.4721689e-04f;
constexpr float THERM_SH_B = 2.6121171e-04f;
constexpr float THERM_SH_C = 1.2919964e-07f;
// Divider: THERM_VREF -> THERM_R_FIXED -> A2 -> NTC -> GND (A2 falls as it warms).
constexpr float THERM_R_FIXED = 10000.0f;   // TODO(measure): 10 k nominal - measure it and enter the real value
// TODO(board): confirm the divider supply. 3.3 V assumed: A2 read 1.67-1.76 V near room
// temperature, which is 22-24 C at 3.3 V but 38-40 C at 5 V. A 5 V supply would also put
// up to 5 V on A2 if the thermistor opened, above the ESP32's 3.3 V limit. Every 1 % error
// in this supply is about 0.5 C of temperature error.
constexpr float THERM_VREF = 3.3f;

constexpr float TEMP_SET_MIN_C = 20.0f;      // laser case range 20-50 C
constexpr float TEMP_SET_MAX_C = 40.0f;
constexpr float TEMP_SET_DEFAULT_C = 25.0f;
constexpr float TEMP_FAULT_LOW_C = 15.0f;
constexpr float TEMP_FAULT_HIGH_C = 50.0f;
constexpr float TEMP_LOCK_WINDOW_C = 0.5f;

// Output is PWM duty (capped at -0.25 / +0.2), so these are duty per degree C. Held the
// bench setup at 30 C within about +-0.7 C. Gains saved from the GUI override these.
constexpr float PID_KP = 0.1f;              // TODO(tune)
constexpr float PID_KI = 0.01f;
constexpr float PID_KD = 0.0f;
constexpr float PID_D_FILTER_HZ = 1.0f;

// ---- Photodiode amplifier -------------------------------------------------
// TIA output = 0.1 V offset + 1 M x photocurrent (feedback resistor changed from 10 M,
// 2026-12-11). At 0.3 A/W that is 0.3 V per uW, so the ADC's 3.1 V range ends at 10 uW;
// the theory model predicts 0.6-5.5 uW at the detector. Above about 10.7 uW the output
// passes 3.3 V, the ADC pin's limit, if the op-amp runs from 5 V.
constexpr float TIA_FEEDBACK_OHMS = 1.0e6f;
// TODO(datasheet): nominal silicon photodiode at 532 nm until the real part's value is in.
constexpr float TIA_RESPONSIVITY_A_PER_W = 0.3f;
constexpr float TIA_SIGN = 1.0f;                  // output rises with light
constexpr float TIA_OFFSET_V = 0.1f;              // TIA output with no light

// ---- Stage (stepper motor through an A4988 driver) ------------------------
constexpr uint8_t PIN_STAGE_STEP = D3;
constexpr uint8_t PIN_STAGE_DIR = D4;
constexpr uint8_t PIN_STAGE_ENABLE = D5;       // active low
constexpr int STAGE_DIR_POSITIVE_LEVEL = HIGH;  // DIR level for increasing angle
constexpr int STAGE_STEPS_PER_REV = 200;
// MUST match the A4988 MS1-MS3 setting, which is fixed on the board:
// 16 = 1/16 step = 0.1125 degrees, needs MS1, MS2 and MS3 all HIGH.
// If the driver is really in another mode, every move is wrong by that factor
// (a board left in full-step mode would turn 16 times further than commanded).
constexpr int STAGE_MICROSTEPS = 16;
static_assert(STAGE_MICROSTEPS == 1 || STAGE_MICROSTEPS == 2 || STAGE_MICROSTEPS == 4 ||
              STAGE_MICROSTEPS == 8 || STAGE_MICROSTEPS == 16,
              "the A4988 supports 1, 2, 4, 8 or 16 microsteps");
// A4988 microstep-select pins. -1 = not connected to the microcontroller (set by
// jumpers or solder on the board). If all three are given, the firmware sets the
// mode itself from STAGE_MICROSTEPS at start-up, so the two cannot disagree.
constexpr int8_t PIN_STAGE_MS1 = -1;
constexpr int8_t PIN_STAGE_MS2 = -1;
constexpr int8_t PIN_STAGE_MS3 = -1;
constexpr float STAGE_GEAR_RATIO = 1.0f;       // motor turns per stage turn (1 = direct drive)
constexpr uint32_t STAGE_MIN_STEP_INTERVAL_US = 3000;
// STEP high time. The A4988 needs 1 us, but 5 us pulses did not move the motor on
// this board while the 1 ms pulses of the bench sketch do. Must be well under
// STAGE_MIN_STEP_INTERVAL_US.
constexpr uint32_t STAGE_STEP_PULSE_US = 1000;
static_assert(STAGE_STEP_PULSE_US * 2 <= STAGE_MIN_STEP_INTERVAL_US, "STEP pulse must leave time low between steps");
// Travel is measured from where the stage sat at power-up (there is no home switch).
// +-180 deg = one full turn either way; check cables and any hard stops allow it.
constexpr float STAGE_MIN_DEG = -180.0f;
constexpr float STAGE_MAX_DEG = 180.0f;
constexpr float STAGE_JOG_SPEED_DEG_S = 2.0f;

// ---- Host link ------------------------------------------------------------
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;
constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr uint32_t HOST_TIMEOUT_MS = 5000;  // no command for this long -> ramp laser down
// TinyUSB CDC transmit FIFO on the Nano ESP32 core (CONFIG_TINYUSB_CDC_TX_BUFSIZE).
// Telemetry is skipped while less than this is free, i.e. the last line has not drained.
constexpr int SERIAL_TX_FIFO_BYTES = 64;

}
#endif
