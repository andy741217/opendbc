#ifndef SAFETY_MODES_HYUNDAI_CANFD_H
#define SAFETY_MODES_HYUNDAI_CANFD_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(bus) \
  {0x1CF, (bus), 8, .check_relay = false},  /* CRUISE_BUTTON */   \

#define HYUNDAI_CANFD_CRUISE_BUTTON_ALT_TX_MSGS(bus) \
  {0x1AA, bus, 16, .check_relay = false},  /* CRUISE_BUTTONS_ALT */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x50,  (a_can), 16, .check_relay = (a_can) == 0},  /* LKAS */      \
  {0x2A4, (a_can), 24, .check_relay = (a_can) == 0},  /* CAM_0x2A4 */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x110, (a_can), 32, .check_relay = (a_can) == 0},  /* LKAS_ALT */  \
  {0x362, (a_can), 32, .check_relay = (a_can) == 0},  /* CAM_0x362 */ \

#define HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(e_can)  \
  {0x12A, (e_can), 16, .check_relay = (e_can) == 0},  /* LFA */            \
  {0x1E0, (e_can), 16, .check_relay = (e_can) == 0},  /* LFAHDA_CLUSTER */ \

#define HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(e_can, longitudinal) \
  {0x1A0, (e_can), 32, .check_relay = (longitudinal)},  /* SCC_CONTROL */ \

// *** Addresses checked in rx hook ***
#define HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(pt_bus)                                                                  \
  {.msg = {{0x35, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                  \
           {0x105, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }}},        \

// ICE: ACCELERATOR_BRAKE_ALT (0x100). Some ICE cars also send an invalid ACCELERATOR_ALT (0x105)
#define HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(pt_bus)                                                                        \
  {.msg = {{0x100, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                          \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(pt_bus)                                                                                            \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                       \
  {.msg = {{0x1cf, (pt_bus), 8, 50U, .ignore_checksum = true, .max_counter = 0xfU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(pt_bus)                                                                                              \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                         \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x1a0, (scc_bus), 32, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static unsigned int hyundai_canfd_get_lka_addr(void) {
  return safety_setup.hyundai_canfd_lka_steer_msg_alt ? 0x110U : 0x50U;
}

static uint8_t hyundai_canfd_get_counter(const CANPacket_t *msg) {
  uint8_t ret = 0;
  if (GET_LEN(msg) == 8U) {
    ret = msg->data[1] >> 4;
  } else {
    ret = msg->data[2];
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = GET_BYTES_LE(msg, 0, 2);
  return chksum;
}

// ESCC: a red panda in front of the ADAS unit holds back the messages that we send ourselves, from the first one on.
// If the unit is still heard next to us, there is no ESCC or it does not work, and we must not send another frame.
#define HYUNDAI_ESCC_TX_BREAK 500000U  // us without a frame of ours, then the unit may be heard again
#define HYUNDAI_ESCC_GRACE 200000U     // us for the ESCC to react

static int hyundai_canfd_escc_index(uint32_t addr) {
  static const uint32_t HYUNDAI_ESCC_ADDRS[] = {0x12AU, 0x1A0U, 0x1E0U, 0x1EAU, 0x200U};
  int ret = -1;
  for (int i = 0; i < 5; i++) {
    if (HYUNDAI_ESCC_ADDRS[i] == addr) {
      ret = i;
    }
  }
  return ret;
}

static void hyundai_canfd_escc_sent(const CANPacket_t *msg) {
  const int i = hyundai_canfd_escc_index(msg->addr);
  if (i >= 0) {
    if (!safety.hyundai_escc_tx_seen[i] || (safety_get_ts_elapsed(safety_ts, safety.hyundai_escc_tx_last[i]) > HYUNDAI_ESCC_TX_BREAK)) {
      safety.hyundai_escc_tx_start[i] = safety_ts;
    }
    safety.hyundai_escc_tx_last[i] = safety_ts;
    safety.hyundai_escc_tx_seen[i] = true;
  }
}

static bool hyundai_canfd_escc_missing(const CANPacket_t *msg) {
  const int i = (msg->bus == 0U) ? hyundai_canfd_escc_index(msg->addr) : -1;
  bool ret = false;
  if (safety_setup.hyundai_canfd_escc && (i >= 0) && safety.hyundai_escc_tx_seen[i]) {
    ret = (safety_get_ts_elapsed(safety_ts, safety.hyundai_escc_tx_last[i]) <= HYUNDAI_ESCC_TX_BREAK) &&
          (safety_get_ts_elapsed(safety.hyundai_escc_tx_last[i], safety.hyundai_escc_tx_start[i]) > HYUNDAI_ESCC_GRACE);
  }
  return ret;
}

static void hyundai_canfd_rx_hook(const CANPacket_t *msg) {
  // Carrot camera-SCC / ADAS harness keeps ECAN on bus 0 even for LKA/HDA2 steering.
  const unsigned pt_bus = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_camera_scc) ? 1U : 0U;
  const unsigned int scc_bus = safety_setup.hyundai_camera_scc ? 2U : pt_bus;

  // driver torque
  if (msg_matches(msg, 0xeaU, pt_bus)) {
    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 10, 2) & 0x1FFFU, 4095);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // cruise buttons
  const unsigned int button_addr = safety_setup.hyundai_canfd_alt_buttons ? 0x1aaU : 0x1cfU;
  if (msg_matches(msg, button_addr, pt_bus)) {
    bool main_button = false;
    uint8_t cruise_button = 0U;
    if (msg_matches(msg, 0x1cfU, pt_bus)) {
      cruise_button = msg->data[2] & 0x7U;
      main_button = GET_BIT(msg, 19U);
      safety.mads_button_press = GET_BIT(msg, 23U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    } else {
      cruise_button = (msg->data[4] >> 4) & 0x7U;
      main_button = GET_BIT(msg, 34U);
      safety.mads_button_press = GET_BIT(msg, 39U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
  }

  // gas press, different for EV, hybrid, and ICE models
  if (msg_matches(msg, 0x35U, pt_bus) && safety_setup.hyundai_ev_gas_signal) {
    safety.gas_pressed = msg->data[5] != 0U;
  }
  if (msg_matches(msg, 0x105U, pt_bus) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = ((msg->data[12] >> 7) | msg->data[13] | (msg->data[14] & 1U)) != 0U;
  }
  if (msg_matches(msg, 0x100U, pt_bus)) {
    safety.gas_pressed = GET_BIT(msg, 176U);
  }

  // brake press
  if (msg_matches(msg, 0x175U, pt_bus)) {
    safety.brake_pressed = GET_BIT(msg, 81U);
  }

  // vehicle moving
  if (msg_matches(msg, 0xa0U, pt_bus)) {
    uint32_t fl = (GET_BYTES_LE(msg, 8, 2)) & 0x3FFFU;
    uint32_t fr = (GET_BYTES_LE(msg, 10, 2)) & 0x3FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 12, 2)) & 0x3FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 14, 2)) & 0x3FFFU;
    safety.vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                     (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);
    // wheel speeds are 0.03125 kph per count; track speed for the low-speed torque limits
    const float wheel_speed_avg_kph = (float)(fl + fr + rl + rr) * 0.03125f / 4.0f;
    UPDATE_VEHICLE_SPEED(wheel_speed_avg_kph * KPH_TO_MS);
  }

  // cruise state
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, scc_bus)) {
    // 1=enabled, 2=driver override
    uint8_t cruise_status = (msg->data[8] >> 4) & 0x7U;
    bool cruise_engaged = (cruise_status == 1U) || (cruise_status == 2U);
    hyundai_common_cruise_state_check(cruise_engaged);
    safety.acc_main_on = GET_BIT(msg, 66U);
  }

  hyundai_common_reset_acc_main_on_mismatches();
}

static bool hyundai_canfd_tx_hook(const CANPacket_t *msg) {
  // Increased low-speed torque, mirroring commaai/openpilot 9ee8015 and the
  // control-layer CarControllerParams: below 11 m/s allow 384 with faster ramps.
  const bool low_speed = vehicle_speed_ms(safety.vehicle_speed.values[0]) < 11.0f;
  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_torque = low_speed ? 384 : 330,
    .max_rt_delta = 112,
    .max_rate_up = low_speed ? 10 : 2,
    .max_rate_down = low_speed ? 10 : 3,
    .driver_torque_allowance = 350,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  bool tx = true;
  const bool carrot_camera_scc_hda2 = safety_setup.hyundai_canfd_lka_steer_msg && safety_setup.hyundai_camera_scc;

  // steering
  const unsigned int steer_addr = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_longitudinal) ? hyundai_canfd_get_lka_addr() : 0x12aU;
  if (msg->addr == steer_addr) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 5, 2) >> 1U) & 0x7FFU, 1024);
    bool steer_req = GET_BIT(msg, 52U);

    if (carrot_camera_scc_hda2 && safety_setup.hyundai_longitudinal) {
      // Carrot's camera-SCC ADAS-harness path can steer while longitudinal is not engaged (AlwaysLateral).
      // Keep the hard torque bound while relaxing the controls_allowed gate used by stock sunnypilot.
      if ((desired_torque > HYUNDAI_CANFD_STEERING_LIMITS.max_torque) ||
          (desired_torque < -HYUNDAI_CANFD_STEERING_LIMITS.max_torque)) {
        tx = false;
      }
      // keep the shared steer_req bookkeeping state alive without gating on controls_allowed
      safety.valid_steer_req_count = safety_min_int(safety.valid_steer_req_count + 1, HYUNDAI_CANFD_STEERING_LIMITS.min_valid_request_frames);
      safety.invalid_steer_req_count = 0;
    } else if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // cruise buttons check
  if (((msg->addr == 0x1cfU) || (msg->addr == 0x1aaU)) &&
      !(safety_setup.hyundai_ccnc && safety_setup.hyundai_camera_scc && safety_setup.hyundai_longitudinal) &&
      !(safety_setup.hyundai_camera_scc && safety_setup.hyundai_canfd_lka_steer_msg)) {
    uint8_t button = (msg->addr == 0x1cfU) ? (msg->data[2] & 0x7U) : ((msg->data[4] >> 4) & 0x7U);
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_resume = (button == HYUNDAI_BTN_RESUME);
    bool is_set = (button == HYUNDAI_BTN_SET);

    bool allowed = (is_cancel && safety.cruise_engaged_prev) || ((is_resume || is_set) && safety.controls_allowed);
    if (!allowed) {
      tx = false;
    }
  }

  // UDS: only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if ((safety_setup.hyundai_canfd_lka_steer_msg && (msg->addr == 0x730U)) || (!safety_setup.hyundai_camera_scc && (msg->addr == 0x7D0U))) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // Carrot CanfdBlinkerKick: APRK UDS request (0x7B1) only when the harness/params requested it.
  if (msg->addr == 0x7B1U) {
    if (!safety_setup.hyundai_canfd_blinker_kick) {
      tx = false;
    } else {
      uint32_t uds = GET_BYTES_LE(msg, 0, 4);
      bool uds_ok = (uds == 0x00031002U) || (uds == 0x01832803U) || (uds == 0x00011002U) || (uds == 0x00803E02U);
      if (!uds_ok || (GET_BYTES_LE(msg, 4, 4) != 0U)) {
        tx = false;
      }
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x1a0U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 16, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 17, 2) >> 4, 1023);

    bool violation = false;

    if (safety_setup.hyundai_longitudinal) {
      const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
      const bool val_violation = longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
      violation = raw_violation || val_violation;
    } else {
      // only used to cancel on here
      const uint8_t acc_mode = (msg->data[8] >> 4) & 0x7U;
      if (acc_mode != 4U) {
        violation = true;
      }

      if ((desired_accel_raw != 0) || (desired_accel_val != 0)) {
        violation = true;
      }
    }

    if (violation) {
      tx = false;
    }

    safety.hyundai_acc_main_on_tx = GET_BIT(msg, 66U);
    hyundai_common_acc_main_on_sync();
  }

  if (tx && safety_setup.hyundai_canfd_escc) {
    hyundai_canfd_escc_sent(msg);
  }

  return tx;
}

static safety_config hyundai_canfd_init(uint16_t param) {
  const uint16_t HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT = 128;
  const uint16_t HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
  const uint16_t HYUNDAI_PARAM_CANFD_ESCC = 4096;

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_BUTTONS_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_CRUISE_BUTTON_ALT_TX_MSGS(1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_ALT_BUTTONS_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_CRUISE_BUTTON_ALT_TX_MSGS(1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(1)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(1, true)
    {0x51,  0, 32, .check_relay = false},  // ADRV_0x51
    {0x730, 1,  8, .check_relay = false},  // tester present for ADAS ECU disable
    {0x160, 1, 16, .check_relay = false},  // ADRV_0x160
    {0x1EA, 1, 32, .check_relay = false},  // ADRV_0x1ea
    {0x200, 1,  8, .check_relay = false},  // ADRV_0x200
    {0x345, 1,  8, .check_relay = false},  // ADRV_0x345
    {0x1DA, 1, 32, .check_relay = false},  // ADRV_0x1da
  };

  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
  };

  // ADRV_0x160 is checked for radar liveness
  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
    {0x160, 0, 16, .check_relay = true},  // ADRV_0x160
    {0x7D0, 0, 8, .check_relay = false},  // tester present for radar ECU disable
  };

  // ADRV_0x160 is checked for relay malfunction
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2) \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, (longitudinal)) \
    {0x160, 0, 16, .check_relay = (longitudinal)}, /* ADRV_0x160 */ \

  hyundai_common_init(param);

  safety_setup.hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  safety_setup.hyundai_canfd_lka_steer_msg_alt = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT);

  safety_setup.hyundai_canfd_escc = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ESCC) && safety_setup.hyundai_camera_scc &&
                                    safety_setup.hyundai_canfd_lka_steer_msg && safety_setup.hyundai_ev_gas_signal;

  const bool ice_gas = !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal;

  safety_config ret;
  if (safety_setup.hyundai_canfd_escc) {
    // At the camera, relay closed, the panda numbers the buses as the ADAS harness does: ECAN=bus0, ACAN=bus1. Only the E-CAN is written.
    static const RxCheck hyundai_canfd_escc_rx_checks[] = {
      HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
    };
    // The ADAS unit is heard until our first frame. hyundai_canfd_escc_missing takes the place of the relay check
    static const CanMsg hyundai_canfd_escc_tx_msgs[] = {
      {0x12A, 0, 16, .check_relay = false},  // LFA
      {0x1A0, 0, 32, .check_relay = false},  // SCC_CONTROL
      {0x1E0, 0, 16, .check_relay = false},  // LFAHDA_CLUSTER
      {0x1EA, 0, 32, .check_relay = false},  // ADRV_0x1ea
      {0x200, 0,  8, .check_relay = false},  // ADRV_0x200
      {0x7B1, 0,  8, .check_relay = false},  // CanfdBlinkerKick UDS
      {0x165, 0, 24, .check_relay = false},  // SPAS1
      {0x16A, 0, 32, .check_relay = false},  // SPAS2
    };
    SET_RX_CHECKS(hyundai_canfd_escc_rx_checks, ret);
    SET_TX_MSGS(hyundai_canfd_escc_tx_msgs, ret);
    ret.disable_forwarding = true;  // buses 0 and 2 are different ones here
  } else if (safety_setup.hyundai_canfd_lka_steer_msg && safety_setup.hyundai_camera_scc) {
    // Carrot ADAS-harness / camera-SCC HDA2 topology: ECAN=bus0, ACAN=bus1, CAM=bus2.
    static const RxCheck hyundai_canfd_hda2_camera_scc_long_rx_checks[] = {
      HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
    };
    static const RxCheck hyundai_canfd_hda2_camera_scc_long_ice_rx_checks[] = {
      HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
    };
    static const RxCheck hyundai_canfd_hda2_camera_scc_long_alt_buttons_rx_checks[] = {
      HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
      HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
    };
    static const RxCheck hyundai_canfd_hda2_camera_scc_long_alt_buttons_ice_rx_checks[] = {
      HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
      HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
    };
    static const CanMsg hyundai_canfd_hda2_camera_scc_tx_msgs[] = {
      {0x12A, 0, 16, .check_relay = true},   // LFA from openpilot on ECAN
      {0x1A0, 0, 32, .check_relay = true},   // SCC_CONTROL replacement on ECAN
      {0x1E0, 0, 16, .check_relay = true},   // LFAHDA_CLUSTER replacement
      {0x1EA, 0, 32, .check_relay = true},   // ADRV_0x1ea replacement
      {0x200, 0,  8, .check_relay = true},   // ADRV_0x200 replacement
      {0x1CF, 2,  8, .check_relay = true},   // CRUISE_BUTTONS to camera bus
      {0x175, 2, 24, .check_relay = true},   // TCS feedback to camera bus
      {0xEA,  2, 24, .check_relay = true},   // MDPS feedback to camera bus
      {0x4B9, 2,  8, .check_relay = false},  // corner radar request pulses
    };
    static const CanMsg hyundai_canfd_hda2_camera_scc_kick_tx_msgs[] = {
      {0x12A, 0, 16, .check_relay = true},
      {0x1A0, 0, 32, .check_relay = true},
      {0x1E0, 0, 16, .check_relay = true},
      {0x1EA, 0, 32, .check_relay = true},
      {0x200, 0,  8, .check_relay = true},
      {0x1CF, 2,  8, .check_relay = true},
      {0x175, 2, 24, .check_relay = true},
      {0xEA,  2, 24, .check_relay = true},
      {0x4B9, 2,  8, .check_relay = false},
      {0x7B1, 0,  8, .check_relay = false},  // CanfdBlinkerKick UDS
      {0x7B1, 1,  8, .check_relay = false},
      {0x165, 0, 24, .check_relay = false},  // SPAS1
      {0x16A, 0, 32, .check_relay = false},  // SPAS2
    };

    if (safety_setup.hyundai_canfd_alt_buttons) {
      if (ice_gas) {
        SET_RX_CHECKS(hyundai_canfd_hda2_camera_scc_long_alt_buttons_ice_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_hda2_camera_scc_long_alt_buttons_rx_checks, ret);
      }
    } else {
      if (ice_gas) {
        SET_RX_CHECKS(hyundai_canfd_hda2_camera_scc_long_ice_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_hda2_camera_scc_long_rx_checks, ret);
      }
    }
    if (safety_setup.hyundai_canfd_blinker_kick) {
      SET_TX_MSGS(hyundai_canfd_hda2_camera_scc_kick_tx_msgs, ret);
    } else {
      SET_TX_MSGS(hyundai_canfd_hda2_camera_scc_tx_msgs, ret);
    }
  } else if (safety_setup.hyundai_longitudinal) {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      static const RxCheck hyundai_canfd_lka_steer_msg_long_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_long_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      if (ice_gas) {
        SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_long_ice_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_long_rx_checks, ret);
      }
      SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS, ret);
    } else {
      // Longitudinal checks for LFA steering
      static const RxCheck hyundai_canfd_long_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_long_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(true)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
        HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
        {0x1CF, 2,  8, .check_relay = true},  // CRUISE_BUTTONS
        {0x161, 0, 32, .check_relay = true},  // CCNC_0x161
        {0x162, 0, 32, .check_relay = true},  // CCNC_0x162
        {0xEA,  2, 24, .check_relay = true},  // MDPS
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_rx_checks, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_long_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_long_rx_checks, ret);
        }
      }

      if (safety_setup.hyundai_camera_scc) {
        if (safety_setup.hyundai_ccnc) {
          SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs, ret);
        } else {
          SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
        }
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS, ret);
      }
    }
  } else {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      // *** LKA steering checks ***
      // E-CAN is on bus 1, SCC messages are sent on cars with ADRV ECU.
      static const RxCheck hyundai_canfd_lka_steer_msg_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_alt_buttons_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_alt_buttons_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_alt_buttons_rx_checks, ret);
        }
        if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_ALT_BUTTONS_TX_MSGS, ret);
        } else {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_BUTTONS_TX_MSGS, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_rx_checks, ret);
        }
        if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS, ret);
        } else {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS, ret);
        }
      }
    } else if (!safety_setup.hyundai_camera_scc) {
      // Radar sends SCC messages on these cars instead of camera
      static const RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_radar_scc_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_TX_MSGS, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_rx_checks, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_radar_scc_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_radar_scc_rx_checks, ret);
        }
      }
    } else {
      // *** LFA steering checks ***
      // Camera sends SCC messages on LFA steering cars.
      // Both button messages exist on some platforms, so we ensure we track the correct one using flag
      static const RxCheck hyundai_canfd_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
        {0x161, 0, 32, .check_relay = true},  // CCNC_0x161
        {0x162, 0, 32, .check_relay = true},  // CCNC_0x162
        {0xEA,  2, 24, .check_relay = true},  // MDPS
      };

      if (safety_setup.hyundai_ccnc) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs, ret);
      } else {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      }

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_rx_checks, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_rx_checks, ret);
        }
      }
    }
  }

  return ret;
}

static const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .tx = hyundai_canfd_tx_hook,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_CANFD_H
