#ifndef SAFETY_MODES_VOLKSWAGEN_MEB_H
#define SAFETY_MODES_VOLKSWAGEN_MEB_H

// infiniteCable2's MEB / MQB Evo safety (stock and openpilot longitudinal, Gen 2 CRCs, radar disable, stock AEB) on
// sunnypilot's redundant safety state: every mutable value lives in safety / safety_setup, never in a global.

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/volkswagen_common.h"

#define MSG_ESC_51           0xFCU    // RX, for wheel speeds
#define MSG_HCA_03           0x303U   // TX by OP, Heading Control Assist steering curvature
#define MSG_QFK_01           0x13DU   // RX, for steering angle
#define MSG_ACC_19           0x300U   // TX by OP, ACC HUD data to the instrument cluster
#define MSG_ACC_18           0x14DU   // TX by OP, ACC control instructions to the drivetrain coordinator
#define MSG_ACC_06           0x122U   // TX by OP (experimental legacy ACC), classic 8-byte ACC request
#define MSG_ACC_07           0x12EU   // TX by OP (experimental legacy ACC), classic 8-byte ACC request
#define MSG_Motor_51         0x10BU   // RX for TSK state and accel pedal
#define MSG_TA_01            0x26BU   // TX for Travel Assist status
#define MSG_EA_01            0x1A4U   // TX, for EA mitigation
#define MSG_EA_02            0x1F0U   // TX, for EA mitigation
#define MSG_KLR_01           0x25DU   // TX, for capacitive steering wheel
#define MSG_ESP_21           0xFDU    // RX, redundant vehicle speed source
#define MSG_DIAGNOSTIC       0x700U   // TX, for general tester present on bus for radar disable
#define MSG_AWV_03           0xDBU    // TX, radar AEB control message replacement
#define MSG_MEB_AWV_01       0x16A954ADU   // TX, radar AEB HUD message replacement
#define MSG_MEB_DISTANCE_01  0x24FU   // TX, radar objects message replacement

// ACC_18.ACC_Anforderung_HMS, the states openpilot is allowed to request
#define VOLKSWAGEN_MEB_HMS_KEINE_ANFORDERUNG   0U
#define VOLKSWAGEN_MEB_HMS_HALTEN              1U
#define VOLKSWAGEN_MEB_HMS_ANFAHREN            4U
#define VOLKSWAGEN_MEB_HMS_LOESEN_UEBER_RAMPE  5U

// ACC_18.ACC_Status_ACC, the states that tell the drivetrain ACC is regulating
#define VOLKSWAGEN_MEB_ACC_AKTIV_REGELT        3U
#define VOLKSWAGEN_MEB_ACC_OVERRIDE            4U

#define VW_MEB_COMMON_RX_CHECKS                                                                     \
  {.msg = {{MSG_LH_EPS_03, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_MOTOR_14, 0, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   \
  {.msg = {{MSG_GRA_ACC_01, 0, 8, 33U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_QFK_01, 0, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    \
  {.msg = {{MSG_ESP_21, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},     \

#define VW_MEB_RX_CHECKS                                                                            \
  {.msg = {{MSG_Motor_51, 0, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_ESC_51, 0, 48, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    \

#define VW_MEB_GEN2_RX_CHECKS                                                                       \
  {.msg = {{MSG_Motor_51, 0, 48, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_ESC_51, 0, 64, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    \

#define VW_MEB_RADAR_RX_CHECKS                                                                      \
  {.msg = {{MSG_AWV_03, 2, 48, 1U, .max_counter = 15U, .ignore_frequency_check = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

// Camera harness: the radar (and so AWV_03) is on bus 0, not behind the relay on bus 2.
#define VW_MEB_CAM_RADAR_RX_CHECKS                                                                  \
  {.msg = {{MSG_AWV_03, 0, 48, 1U, .max_counter = 15U, .ignore_frequency_check = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define VW_MEB_LONG_TX_MSGS                                                            \
  {MSG_HCA_03, 0, 24, .check_relay = true},                                            \
  {MSG_ACC_19, 0, 48, .check_relay = true}, {MSG_ACC_18, 0, 32, .check_relay = true},  \
  {MSG_EA_01, 0, 8, .check_relay = false}, {MSG_EA_02, 0, 8, .check_relay = true},     \
  {MSG_KLR_01, 0, 8, .check_relay = false}, {MSG_KLR_01, 2, 8, .check_relay = true},   \
  {MSG_LDW_02, 0, 8, .check_relay = true}, {MSG_TA_01, 0, 8, .check_relay = true},     \

// Experimental legacy pair: the radar keeps transmitting ACC_18/ACC_19 and the camera forwards them,
// so they must not be in our TX list (check_relay would trip a relayMalfunction on the same bus).
// Only selected by the LEGACY_ACC safety flag; the normal long list stays untouched.
#define VW_MEB_LEGACY_LONG_TX_MSGS                                                     \
  {MSG_HCA_03, 0, 24, .check_relay = true},                                            \
  {MSG_ACC_06, 0, 8, .check_relay = false}, {MSG_ACC_07, 0, 8, .check_relay = false},  \
  {MSG_EA_01, 0, 8, .check_relay = false}, {MSG_EA_02, 0, 8, .check_relay = true},     \
  {MSG_KLR_01, 0, 8, .check_relay = false}, {MSG_KLR_01, 2, 8, .check_relay = true},   \
  {MSG_LDW_02, 0, 8, .check_relay = true}, {MSG_TA_01, 0, 8, .check_relay = true},     \

#define VW_MEB_RADAR_TX_MSGS                          \
  {MSG_AWV_03, 0, 48, .check_relay = true},           \
  {MSG_MEB_AWV_01, 0, 8, .check_relay = true},        \
  {MSG_MEB_DISTANCE_01, 0, 64, .check_relay = true},  \

// CRC-8H2F/AUTOSAR over the whole message, with a counter-dependent salt per message
static uint32_t volkswagen_meb_compute_crc(const CANPacket_t *msg) {
  uint8_t salt = 0U;  // undefined message: no salt, the CRC check is expected to fail
  uint8_t counter = volkswagen_mxb_get_counter(msg);
  if (msg->addr == MSG_LH_EPS_03) {
    salt = 0xF5U;
  }
  if (msg->addr == MSG_GRA_ACC_01) {
    salt = (uint8_t[]){0x6A, 0x38, 0xB4, 0x27, 0x22, 0xEF, 0xE1, 0xBB, 0xF8, 0x80, 0x84, 0x49, 0xC7, 0x9E, 0x1E, 0x2B}[counter];
  }
  if (msg->addr == MSG_QFK_01) {
    salt = (uint8_t[]){0x20, 0xCA, 0x68, 0xD5, 0x1B, 0x31, 0xE2, 0xDA, 0x08, 0x0A, 0xD4, 0xDE, 0x9C, 0xE4, 0x35, 0x5B}[counter];
  }
  if (msg->addr == MSG_ESC_51) {
    salt = (uint8_t[]){0x77, 0x5C, 0xA0, 0x89, 0x4B, 0x7C, 0xBB, 0xD6, 0x1F, 0x6C, 0x4F, 0xF6, 0x20, 0x2B, 0x43, 0xDD}[counter];
  }
  if (msg->addr == MSG_ESP_21) {
    salt = (uint8_t[]){0xB4, 0xEF, 0xF8, 0x49, 0x1E, 0xE5, 0xC2, 0xC0, 0x97, 0x19, 0x3C, 0xC9, 0xF1, 0x98, 0xD6, 0x61}[counter];
  }
  if (msg->addr == MSG_Motor_51) {
    salt = (uint8_t[]){0x77, 0x5C, 0xA0, 0x89, 0x4B, 0x7C, 0xBB, 0xD6, 0x1F, 0x6C, 0x4F, 0xF6, 0x20, 0x2B, 0x43, 0xDD}[counter];
  }
  if (msg->addr == MSG_MOTOR_14) {
    salt = (uint8_t[]){0x1F, 0x28, 0xC6, 0x85, 0xE6, 0xF8, 0xB0, 0x19, 0x5B, 0x64, 0x35, 0x21, 0xE4, 0xF7, 0x9C, 0x24}[counter];
  }
  if (msg->addr == MSG_KLR_01) {
    salt = (uint8_t[]){0xDA, 0x6B, 0x0E, 0xB2, 0x78, 0xBD, 0x5A, 0x81, 0x7B, 0xD6, 0x41, 0x39, 0x76, 0xB6, 0xD7, 0x35}[counter];
  }
  if (msg->addr == MSG_EA_02) {
    salt = (uint8_t[]){0x2F, 0x3C, 0x22, 0x60, 0x18, 0xEB, 0x63, 0x76, 0xC5, 0x91, 0x0F, 0x27, 0x34, 0x04, 0x7F, 0x02}[counter];
  }
  if (msg->addr == MSG_AWV_03) {
    salt = (uint8_t[]){0x09, 0xFA, 0xCA, 0x8E, 0x62, 0xD5, 0xD1, 0xF0, 0x31, 0xA0, 0xAF, 0xDA, 0x4D, 0x1A, 0x0A, 0x97}[counter];
  }
  return volkswagen_compute_crc(msg, GET_LEN(msg), salt);
}

// Gen 2 variants (MEB Gen 2, MQB Evo Gen 2) compute some CRCs over a shorter signal length with other salts; a message
// whose CRC does not match that falls back to the full-length CRC
static uint32_t volkswagen_meb_gen2_compute_crc(const CANPacket_t *msg) {
  uint32_t crc = volkswagen_meb_compute_crc(msg);
  if (safety_setup.volkswagen_alt_crc_variant_1) {
    uint32_t alt_crc = crc;
    uint8_t counter = volkswagen_mxb_get_counter(msg);
    if (msg->addr == MSG_QFK_01) {
      alt_crc = volkswagen_compute_crc(msg, 28U, (uint8_t[]){0x18, 0x71, 0x10, 0x8D, 0xD7, 0xAA, 0xB0, 0x78, 0xAC, 0x12, 0xAE, 0x0C, 0xDD, 0xF1, 0x85, 0x68}[counter]);
    }
    if (msg->addr == MSG_ESC_51) {
      alt_crc = volkswagen_compute_crc(msg, 60U, (uint8_t[]){0x69, 0xDC, 0xF9, 0x64, 0x6A, 0xCE, 0x55, 0x2C, 0xC4, 0x38, 0x8F, 0xD1, 0xC6, 0x43, 0xB4, 0xB1}[counter]);
    }
    if (msg->addr == MSG_Motor_51) {
      alt_crc = volkswagen_compute_crc(msg, 44U, (uint8_t[]){0x2C, 0xB1, 0x1A, 0x75, 0xBB, 0x65, 0x79, 0x47, 0x81, 0x2B, 0xCC, 0x96, 0x17, 0xDB, 0xC0, 0x94}[counter]);
    }
    if (msg->addr == MSG_AWV_03) {
      alt_crc = volkswagen_compute_crc(msg, 42U, (uint8_t[]){0x09, 0xFA, 0xCA, 0x8E, 0x62, 0xD5, 0xD1, 0xF0, 0x31, 0xA0, 0xAF, 0xDA, 0x4D, 0x1A, 0x0A, 0x97}[counter]);
    }
    if (alt_crc == msg->data[0]) {
      crc = alt_crc;
    }
  }
  return crc;
}

static safety_config volkswagen_meb_init(uint16_t param) {
  const uint16_t FLAG_VOLKSWAGEN_ALT_CRC_VARIANT_1 = 2;  // the same bit as sunnypilot's FLAG_VOLKSWAGEN_MEB_ALT_CRC

  // Transmit of GRA_ACC_01 is allowed on bus 0 and 2 to keep compatibility with gateway and camera integration
  static const CanMsg VOLKSWAGEN_MEB_STOCK_TX_MSGS[] = {{MSG_HCA_03, 0, 24, .check_relay = true}, {MSG_GRA_ACC_01, 0, 8, .check_relay = false},
                                                        {MSG_EA_01, 0, 8, .check_relay = false}, {MSG_EA_02, 0, 8, .check_relay = true},
                                                        {MSG_KLR_01, 0, 8, .check_relay = false}, {MSG_KLR_01, 2, 8, .check_relay = true},
                                                        {MSG_GRA_ACC_01, 2, 8, .check_relay = false}, {MSG_LDW_02, 0, 8, .check_relay = true}};

  static const CanMsg VOLKSWAGEN_MEB_LONG_TX_MSGS[] = {
    VW_MEB_LONG_TX_MSGS
  };

  static const CanMsg VOLKSWAGEN_MEB_LEGACY_LONG_TX_MSGS[] = {
    VW_MEB_LEGACY_LONG_TX_MSGS
  };

  static const CanMsg VOLKSWAGEN_MEB_LONG_NO_RADAR_TX_MSGS[] = {
    VW_MEB_LONG_TX_MSGS
    VW_MEB_RADAR_TX_MSGS
    {MSG_DIAGNOSTIC, 0, 8, .check_relay = false},
  };

  static const RxCheck volkswagen_meb_rx_checks[] = {
    VW_MEB_COMMON_RX_CHECKS
    VW_MEB_RX_CHECKS
    VW_MEB_RADAR_RX_CHECKS
  };

  static const RxCheck volkswagen_meb_no_radar_rx_checks[] = {
    VW_MEB_COMMON_RX_CHECKS
    VW_MEB_RX_CHECKS
  };

  static const RxCheck volkswagen_meb_gen2_rx_checks[] = {
    VW_MEB_COMMON_RX_CHECKS
    VW_MEB_GEN2_RX_CHECKS
    VW_MEB_RADAR_RX_CHECKS
  };

  static const RxCheck volkswagen_meb_gen2_no_radar_rx_checks[] = {
    VW_MEB_COMMON_RX_CHECKS
    VW_MEB_GEN2_RX_CHECKS
  };

  static const RxCheck volkswagen_meb_gen2_legacy_rx_checks[] = {
    VW_MEB_COMMON_RX_CHECKS
    VW_MEB_GEN2_RX_CHECKS
    VW_MEB_CAM_RADAR_RX_CHECKS
  };

  volkswagen_common_init();
  safety.volkswagen_stock_aeb = false;
  safety_setup.volkswagen_alt_crc_variant_1 = GET_FLAG(param, FLAG_VOLKSWAGEN_ALT_CRC_VARIANT_1);
  safety_setup.volkswagen_disable_radar = false;
  safety_setup.volkswagen_legacy_acc = false;

#ifdef ALLOW_DEBUG
  const uint16_t FLAG_VOLKSWAGEN_DISABLE_RADAR = 8;
  const uint16_t FLAG_VOLKSWAGEN_LEGACY_ACC = 16;
  safety_setup.volkswagen_longitudinal = GET_FLAG(param, FLAG_VOLKSWAGEN_LONG_CONTROL);
  safety_setup.volkswagen_disable_radar = GET_FLAG(param, FLAG_VOLKSWAGEN_DISABLE_RADAR);
  safety_setup.volkswagen_legacy_acc = GET_FLAG(param, FLAG_VOLKSWAGEN_LEGACY_ACC);
#endif

  safety_config ret;

  if (safety_setup.volkswagen_longitudinal) {
    if (safety_setup.volkswagen_legacy_acc) {
      SET_TX_MSGS(VOLKSWAGEN_MEB_LEGACY_LONG_TX_MSGS, ret);
    } else if (safety_setup.volkswagen_disable_radar) {
      SET_TX_MSGS(VOLKSWAGEN_MEB_LONG_NO_RADAR_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(VOLKSWAGEN_MEB_LONG_TX_MSGS, ret);
    }
  } else {
    SET_TX_MSGS(VOLKSWAGEN_MEB_STOCK_TX_MSGS, ret);
  }

  if (safety_setup.volkswagen_legacy_acc) {
    SET_RX_CHECKS(volkswagen_meb_gen2_legacy_rx_checks, ret);
  } else if (safety_setup.volkswagen_alt_crc_variant_1) {
    if (safety_setup.volkswagen_disable_radar || !safety_setup.volkswagen_longitudinal) {
      SET_RX_CHECKS(volkswagen_meb_gen2_no_radar_rx_checks, ret);
    } else {
      SET_RX_CHECKS(volkswagen_meb_gen2_rx_checks, ret);
    }
  } else {
    if (safety_setup.volkswagen_disable_radar || !safety_setup.volkswagen_longitudinal) {
      SET_RX_CHECKS(volkswagen_meb_no_radar_rx_checks, ret);
    } else {
      SET_RX_CHECKS(volkswagen_meb_rx_checks, ret);
    }
  }

  return ret;
}

static void volkswagen_meb_rx_hook(const CANPacket_t *msg) {
  // Update in-motion state by sampling wheel speeds
  if (msg_matches(msg, MSG_ESC_51, 0U)) {
    uint32_t fl = GET_BYTES_LE(msg, 8, 2);
    uint32_t fr = GET_BYTES_LE(msg, 10, 2);
    uint32_t rl = GET_BYTES_LE(msg, 12, 2);
    uint32_t rr = GET_BYTES_LE(msg, 14, 2);
    safety.vehicle_moving = (fr | rr | rl | fl) != 0U;
    uint32_t wheel_speed_sum = fr + rr + rl + fl;
    UPDATE_VEHICLE_SPEED((float)wheel_speed_sum / 4.0f * 0.0075f * KPH_TO_MS);
  }

  // Check vehicle speed with redundant source
  if (msg_matches(msg, MSG_ESP_21, 0U)) {
    // Signal: ESP_v_Signal
    float esp_speed = (float)GET_BYTES_LE(msg, 4, 2) * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED_2(esp_speed);
  }

  if (msg_matches(msg, MSG_QFK_01, 0U)) {
    int current_curvature = sign_magnitude(GET_BYTES_LE(msg, 5, 2) & 0x7FFFU, !GET_BIT(msg, 55U));
    update_sample(&safety.curvature_state.meas, current_curvature);
  }

  // Update driver input torque samples
  if (msg_matches(msg, MSG_LH_EPS_03, 0U)) {
    update_sample(&safety.torque_driver, volkswagen_mlb_mqb_driver_input_torque(msg));
  }

  // Update cruise state
  if (msg_matches(msg, MSG_Motor_51, 0U)) {
    // When using stock ACC, enter controls on rising edge of stock ACC engage, exit on disengage
    // Always exit controls on main switch off
    // Signal: Motor_51.TSK_Status
    uint8_t tsk_status = msg->data[11] & 0x07U;
    volkswagen_tsk_status_check((int)tsk_status, !safety_setup.volkswagen_longitudinal);

    // Signal: Motor_51 accel pedal
    uint32_t accel_pedal_value = (GET_BYTES_LE(msg, 1, 2) >> 4) & 0x1FFU;
    safety.gas_pressed = accel_pedal_value > 0U;
  }

  // update cruise buttons
  if (msg_matches(msg, MSG_GRA_ACC_01, 0U)) {
    // If using openpilot longitudinal, enter controls on falling edge of Set or Resume with main switch on
    // Signal: GRA_ACC_01.GRA_Tip_Setzen
    // Signal: GRA_ACC_01.GRA_Tip_Wiederaufnahme
    if (safety_setup.volkswagen_longitudinal) {
      volkswagen_set_resume_check(GET_BIT(msg, 16U), GET_BIT(msg, 19U));
    }
    // Always exit controls on rising edge of Cancel
    // Signal: GRA_ACC_01.GRA_Abbrechen
    if (GET_BIT(msg, 13U)) {
      exit_controls();
    }
  }

  // update brake pedal
  if (msg_matches(msg, MSG_MOTOR_14, 0U)) {
    safety.brake_pressed = GET_BIT(msg, 28U);
  }

  // update AEB
  // Camera harness: AWV_03 comes from the radar on bus 0, not from behind the relay on bus 2.
  if (msg_matches(msg, MSG_AWV_03, 2U) || (safety_setup.volkswagen_legacy_acc && msg_matches(msg, MSG_AWV_03, 0U))) {
    if (safety_setup.volkswagen_longitudinal) {
      safety.volkswagen_stock_aeb = GET_BIT(msg, 65U);
    }
  }
}

static bool volkswagen_meb_tx_hook(const CANPacket_t *msg) {
  // longitudinal limits
  // acceleration in m/s2 * 1000 to avoid floating point math
  const LongitudinalLimits VOLKSWAGEN_MEB_LONG_LIMITS = {
    .max_accel = 2000,
    .min_accel = -3500,
    .inactive_accel = 3010,  // VW sends one increment above the max range when inactive
  };

  bool tx = true;

  // Safety check for HCA_03 Heading Control Assist curvature
  if (msg->addr == MSG_HCA_03) {
    const CurvatureSteeringLimits VOLKSWAGEN_MEB_STEERING_LIMITS = {
      .max_curvature = 29105,
      .curvature_to_can = 149253.7313f,
      .frequency = 50,                    // Hz
      .max_curvature_error = 0,           // disabled, MEB doesn't track rack
      .curvature_error_min_speed = 0.0f,  // disabled
      .max_steer_power = 125,
      .inactive_curvature_is_measured = true,  // MEB winds down with measured curvature
    };

    // the sign bit is set for positive curvature
    int desired_curvature_raw = sign_magnitude(GET_BYTES_LE(msg, 3, 2) & 0x7FFFU, !GET_BIT(msg, 39U));

    bool steer_req = (((msg->data[1] >> 4) & 0x0FU) == 4U);
    int steer_power = (int)msg->data[2];

    if (steer_curvature_cmd_checks(desired_curvature_raw, steer_power, steer_req, VOLKSWAGEN_MEB_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Safety check for MSG_ACC_18 acceleration requests
  // To avoid floating point math, scale upward and compare to pre-scaled safety m/s2 boundaries
  if (msg->addr == MSG_ACC_18) {
    // WARNING: IF WE TAKE THE SIGNAL FROM THE CAR WHILE ACC ACTIVE AND BELOW ABOUT 3km/h, THE CAR ERRORS AND PUTS ITSELF IN PARKING MODE WITH EPB!
    // Signal: ACC_18.ACC_Sollbeschleunigung_02 (acceleration in m/s2, scale 0.005, offset -7.22)
    int desired_accel = from_offset((GET_BYTES_LE(msg, 3, 2) & 0x7FFU) * 5U, 7220);
    // MEB inactive accel is 3.01, but we also need to send 0.0 for gas override.
    bool accel_override = safety.controls_allowed && (desired_accel == 0);
    if (!accel_override && longitudinal_accel_checks(desired_accel, VOLKSWAGEN_MEB_LONG_LIMITS)) {
      tx = false;
    }

    // Fallback: Don't send ACC_18 longitudinal control when the stock AEB system is active
    // In normal operation, openpilot sends inactive_accel via carcontroller when AEB is detected.
    // This check is a last-line defense against transient states that that didn't happen.
    if (safety.volkswagen_stock_aeb && (desired_accel != VOLKSWAGEN_MEB_LONG_LIMITS.inactive_accel)) {
      tx = false;
    }

    // Signal: ACC_18.ACC_Anforderung_HMS
    // PARKEN can engage the EPB even while disengaged, and HALTEN can hold the car at standstill.
    // Only no-request and ramp-release are unconditional because the disengage path sends the latter.
    uint8_t hold_type = (msg->data[9] >> 5) & 0x07U;
    bool hold_type_allowed = (hold_type == VOLKSWAGEN_MEB_HMS_KEINE_ANFORDERUNG) ||
                             (hold_type == VOLKSWAGEN_MEB_HMS_LOESEN_UEBER_RAMPE) ||
                             (safety.controls_allowed && ((hold_type == VOLKSWAGEN_MEB_HMS_HALTEN) ||
                                                          (hold_type == VOLKSWAGEN_MEB_HMS_ANFAHREN)));
    if (!hold_type_allowed) {
      tx = false;
    }

    // Signal: ACC_18.ACC_Anfahren, ACC_18.ACC_Anhalten
    // These bits carry the same drive-off and hold requests as the hold type.
    bool acc_anfahren = GET_BIT(msg, 56U);
    bool acc_anhalten = GET_BIT(msg, 57U);
    if ((acc_anfahren || acc_anhalten) && !safety.controls_allowed) {
      tx = false;
    }

    // Signal: ACC_18.ACC_Status_ACC
    // Claiming that ACC is regulating makes the drivetrain act on the request.
    uint8_t acc_status = (msg->data[7] >> 4) & 0x07U;
    bool acc_status_active = (acc_status == VOLKSWAGEN_MEB_ACC_AKTIV_REGELT) ||
                             (acc_status == VOLKSWAGEN_MEB_ACC_OVERRIDE);
    if (acc_status_active && !safety.controls_allowed) {
      tx = false;
    }
  }

  // Experimental legacy ACC_06/ACC_07 checks (same signal layout as the classic MQB pair).
  // The MQB_EVO ESP receives these alongside the radar's ACC_18; this platform tests whether it
  // honors them. Keep the same accel limits and stock-AEB fallback as the ACC_18 path.
  if ((msg->addr == MSG_ACC_06) || (msg->addr == MSG_ACC_07)) {
    bool violation = false;
    int desired_accel = 0;

    if (msg->addr == MSG_ACC_06) {
      desired_accel = from_offset((GET_BYTES_LE(msg, 3, 2) & 0x7FFU) * 5U, 7220);
    } else {
      int secondary_accel = ((int)msg->data[4] * 30) - 4600;
      violation = (secondary_accel != 3020);  // enforce always inactive
      desired_accel = from_offset(((GET_BYTES_LE(msg, 6, 2) >> 5) & 0x7FFU) * 5U, 7220);
    }

    const bool accel_override = safety.controls_allowed && (desired_accel == 0);
    const bool accel_violation = !accel_override && longitudinal_accel_checks(desired_accel, VOLKSWAGEN_MEB_LONG_LIMITS);
    violation = violation || accel_violation;

    if (safety.volkswagen_stock_aeb && (desired_accel != VOLKSWAGEN_MEB_LONG_LIMITS.inactive_accel)) {
      violation = true;
    }

    if (violation) {
      tx = false;
    }
  }

  // FORCE CANCEL: ensuring that only the cancel button press is sent when controls are off.
  // This avoids unintended engagements while still allowing resume spam
  if ((msg->addr == MSG_GRA_ACC_01) && !safety.controls_allowed) {
    // disallow set and resume (bits 16 and 19), the rocker up / down (bits 17 and 18, which sunnypilot ICBM's
    // 10 km/h steps send on MEB / MQB Evo) and the distance button (bits 20 and 21, never sent by openpilot):
    // only cancel while controls are off
    if ((msg->data[2] & 0x3FU) != 0U) {
      tx = false;
    }
  }

  // UDS: Only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (msg->addr == MSG_DIAGNOSTIC) {
    if ((GET_BYTES_LE(msg, 0, 4) != 0x00803E02U) || (GET_BYTES_LE(msg, 4, 4) != 0x0U)) {
      tx = false;
    }
  }

  return tx;
}

static const safety_hooks volkswagen_meb_hooks = {
  .init = volkswagen_meb_init,
  .rx = volkswagen_meb_rx_hook,
  .tx = volkswagen_meb_tx_hook,
  .get_counter = volkswagen_mxb_get_counter,
  .get_checksum = volkswagen_mxb_get_checksum,
  .compute_checksum = volkswagen_meb_gen2_compute_crc,
};

#endif  // SAFETY_MODES_VOLKSWAGEN_MEB_H
