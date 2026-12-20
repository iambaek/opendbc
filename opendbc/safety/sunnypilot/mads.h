/**
 * Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.
 *
 * This file is part of sunnypilot and is licensed under the MIT License.
 * See the LICENSE.md file in the root directory for more details.
 */

#pragma once

#include "opendbc/safety/declarations.h"

// MADS (Modular Assistive Driving System): lateral control allowed independently of longitudinal.
// All state lives in safety.mads and safety.controls_allowed_lateral, so the dual computation covers it.

static bool lateral_controls_allowed(void) {
  return safety.controls_allowed || safety.controls_allowed_lateral;
}

static bool mads_rising_edge(bool current, bool previous) {
  return current && !previous;
}

static bool mads_falling_edge(bool current, bool previous) {
  return !current && previous;
}

// the only writers of controls_allowed_lateral
static void mads_enter_controls(void) {
  safety.mads.controls_requested = false;
  safety.controls_allowed_lateral = true;
  safety.mads.active_reason = MADS_DISENGAGE_REASON_NONE;
  safety.mads.pending_reasons = MADS_DISENGAGE_REASON_NONE;
  safety.mads.heartbeat_engaged_mismatches = 0U;
}

static void mads_exit_controls(uint32_t reason) {
  if (safety.controls_allowed_lateral) {
    safety.mads.pending_reasons |= reason;
    safety.mads.active_reason = reason;
    safety.mads.controls_requested = false;
    safety.controls_allowed_lateral = false;
  } else if (safety.mads.active_reason != MADS_DISENGAGE_REASON_NONE) {
    // after a disengagement, track every reason that would have disengaged lateral, so brake
    // release only resumes lateral when the brake was the ONLY reason. Before any disengagement
    // there's nothing to resume, and mads_enter_controls clears these
    safety.mads.pending_reasons |= reason;
  } else {
  }
}

// called on every rx message, after the safety mode's rx hook and the generic rx checks
static void mads_rx_update(void) {
  const int alt_exp = safety_setup.alternative_experience;
  const bool system_enabled = GET_FLAG(alt_exp, ALT_EXP_ENABLE_MADS);
  const bool disengage_lateral_on_brake = GET_FLAG(alt_exp, ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE);
  const bool pause_lateral_on_brake = GET_FLAG(alt_exp, ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE);

  const bool braking = safety.brake_pressed || safety.regen_braking;

  const bool acc_main_rising = mads_rising_edge(safety.acc_main_on, safety.mads.acc_main_prev);
  const bool acc_main_falling = mads_falling_edge(safety.acc_main_on, safety.mads.acc_main_prev);
  const bool button_rising = mads_rising_edge(safety.mads.button_pressed, safety.mads.button_pressed_prev);
  const bool controls_allowed_rising = mads_rising_edge(safety.controls_allowed, safety.mads.controls_allowed_prev);
  const bool braking_rising = mads_rising_edge(braking, safety.mads.braking_prev);
  const bool braking_falling = mads_falling_edge(braking, safety.mads.braking_prev);
  const bool steering_disengage_rising = mads_rising_edge(safety.steering_disengage, safety.mads.steering_disengage_prev);

  safety.mads.acc_main_prev = safety.acc_main_on;
  safety.mads.button_pressed_prev = safety.mads.button_pressed;
  safety.mads.controls_allowed_prev = safety.controls_allowed;
  safety.mads.braking_prev = braking;
  safety.mads.steering_disengage_prev = safety.steering_disengage;

  bool allowed = true;

  // initial control requests from button, ACC main, or openpilot engagement
  if (acc_main_rising || button_rising || controls_allowed_rising) {
    safety.mads.controls_requested = true;
  }

  // primary control blockers, no further control processing on this cycle
  if (acc_main_falling) {
    mads_exit_controls(MADS_DISENGAGE_REASON_ACC_MAIN_OFF);
    allowed = false;
  }

  if (steering_disengage_rising) {
    mads_exit_controls(MADS_DISENGAGE_REASON_STEERING_DISENGAGE);
    allowed = false;
  }

  if (disengage_lateral_on_brake && braking_rising) {
    mads_exit_controls(MADS_DISENGAGE_REASON_BRAKE);
    allowed = false;
  }

  // secondary control conditions, only if the primary ones didn't block
  if (allowed && pause_lateral_on_brake) {
    // brake rising edge blocks controls, brake release requests controls if brake was the ONLY reason for disengagement
    if (braking_rising) {
      mads_exit_controls(MADS_DISENGAGE_REASON_BRAKE);
      allowed = false;
    } else if (braking_falling &&
               (safety.mads.active_reason == MADS_DISENGAGE_REASON_BRAKE) &&
               (safety.mads.pending_reasons == MADS_DISENGAGE_REASON_BRAKE)) {
      safety.mads.controls_requested = true;
    } else if (braking) {
      allowed = false;
    } else {
    }
  }

  // grant a pending request, only with MADS enabled so stock builds never allow lateral on their own
  if (allowed && system_enabled && safety.mads.controls_requested && !safety.controls_allowed_lateral) {
    mads_enter_controls();
  }
}

// exit lateral controls allowed if unused by openpilot for a few seconds
static void mads_heartbeat_check(void) {
  if (safety.controls_allowed_lateral && !safety.mads.heartbeat_engaged) {
    safety.mads.heartbeat_engaged_mismatches += 1U;
    if (safety.mads.heartbeat_engaged_mismatches >= 3U) {
      mads_exit_controls(MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH);
    }
  } else {
    safety.mads.heartbeat_engaged_mismatches = 0U;
  }
}
