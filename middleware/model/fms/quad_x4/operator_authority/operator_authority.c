/*
 * M4-02 ModeManager and M4-03 AuthorityManager.
 *
 * Authority is only granted by an explicit, authenticated edge with fresh RC;
 * stick centring, link recovery and mode-switch changes never grant or release
 * authority by themselves (06 §2).
 */
#include <string.h>
#include "flight_state_machine/fms_internal.h"

void fms_authority_init(FmsEngine *e)
{
  memset(&e->authority, 0, sizeof(e->authority));
  e->authority.owner = AUTHORITY_NONE;
  e->authority.epoch = 1u;
  e->authority.last_mode_bits = 0u;
  e->flight.authority_epoch = 1u;
}

void fms_authority_set(FmsEngine *e, uint8_t owner, uint16_t source_id, uint16_t reason)
{
  if (owner > AUTHORITY_GCS_SUPERVISED) {
    return;
  }
  if (e->authority.owner == owner && e->authority.source_id == source_id) {
    return; /* link recovery / repeat does not bump authority_epoch */
  }
  e->authority.owner = owner;
  e->authority.source_id = source_id;
  e->authority.epoch++;
  if (e->authority.epoch == 0u) {
    e->authority.epoch = 1u;
  }
  e->flight.authority_epoch = e->authority.epoch;
  e->flight.directive_epoch++;
  if (e->flight.directive_epoch == 0u) {
    e->flight.directive_epoch = 1u;
  }
  fms_record_decision(e, DECISION_ACCEPT, reason, 0u);
}

/* ------------------------------------------------------------------ */
/* mode transitions                                                   */
/* ------------------------------------------------------------------ */

static uint8_t fms_mode_legal(const FmsEngine *e, uint8_t mode, uint8_t internal_request)
{
  if (mode > FLIGHT_MODE_EMERGENCY_LAND) {
    return 0u;
  }
  if (e->flight.arm_state == ARM_STATE_DISARMED) {
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    /* Bench closed loop: the real M4->M5->M6->M7 chain must execute while the
     * airframe stays DISARMED, so pilot modes are legal in this test image.
     * Automatic modes still require the armed lifecycle. */
    if (e->bench_closed_loop != 0u && fms_mode_is_pilot(mode)) {
      return 1u;
    }
#endif
    return (uint8_t)(mode == FLIGHT_MODE_NONE);
  }
  if (mode == FLIGHT_MODE_NONE) {
    return 0u; /* ARMED requires a non-NONE mode (06 §2) */
  }
  if (mode == FLIGHT_MODE_AUTO_MISSION &&
      e->mission.state != MISSION_STATE_RUNNING &&
      !(internal_request != 0u && (e->mission.state == MISSION_STATE_LOADED ||
                                   e->mission.state == MISSION_STATE_PAUSED))) {
    return 0u;
  }
  if (mode == FLIGHT_MODE_AUTO_RETURN &&
      e->home.snap.validity != PRODUCT_HOME_VALID) {
    return 0u;
  }
  return 1u;
}

uint8_t fms_mode_transition(FmsEngine *e, uint8_t mode, const FmsInputs *in,
                           uint8_t internal_request)
{
  if (!fms_mode_legal(e, mode, internal_request)) {
    return 0u;
  }
  if (internal_request == 0u && fms_mode_is_pilot(mode) &&
      e->authority.owner != AUTHORITY_PILOT) {
    return 0u; /* a GCS/mission request may not select a pilot mode */
  }
  if (mode != FLIGHT_MODE_NONE && in != NULL &&
      !fms_capable_for_mode(e, in, mode, 1u)) {
    return 0u;
  }
  if (mode != e->flight.flight_mode) {
    e->flight.flight_mode = mode;
    e->flight.obstacle_recovery_mode = FLIGHT_MODE_NONE;
    e->flight.mode_since_us = (in != NULL) ? in->now_us : e->clock.now_us;
    e->flight.directive_epoch++;
    if (e->flight.directive_epoch == 0u) {
      e->flight.directive_epoch = 1u;
    }
  }
  return 1u;
}

/* ------------------------------------------------------------------ */
/* authority arbitration                                              */
/* ------------------------------------------------------------------ */

#ifndef FLIGHT_MBD_OPERATOR_AUTHORITY
void fms_authority_update(FmsEngine *e, const FmsInputs *in)
{
  uint32_t bits = 0u;
  uint8_t pilot_mode = 0u;
  uint8_t edge = 0u;

  if (in->op_ok != 0u) {
    bits = in->op->payload.mode_switch_bits;
    pilot_mode = (uint8_t)(bits & PRODUCT_MODE_SWITCH_MASK);
    edge = (uint8_t)(((bits & PRODUCT_MODE_TAKEOVER_EDGE) != 0u) &&
                     ((e->authority.last_mode_bits & PRODUCT_MODE_TAKEOVER_EDGE) == 0u));
  }

  if (e->flight.arm_state != ARM_STATE_ARMED) {
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    /* Bench closed loop: a fresh authenticated operator input may latch pilot
     * authority while the airframe stays DISARMED so M5 receives the real
     * authorized stick/mode input. The same takeover gates as the armed path
     * apply (fresh RC, no terminal/critical-energy latch, capability-ready
     * pilot mode). Disabling the bench flag restores the product early return. */
    if (e->bench_closed_loop != 0u) {
      uint8_t latched = 0u;
      if (edge != 0u && !e->flight.critical_energy_latched &&
          !e->flight.terminal_latched && in->rc_fresh != 0u && in->op_ok != 0u &&
          fms_mode_is_pilot(pilot_mode) &&
          fms_capable_for_mode(e, in, pilot_mode, 1u)) {
        e->authority.latched = 1u;
        e->authority.pilot_since_us = in->now_us;
        fms_authority_set(e, AUTHORITY_PILOT, 1u, 0u);
        fms_mission_on_pilot_takeover(e);
        fms_permit_revoke(e, 11u);
        (void)fms_mode_transition(e, pilot_mode, in, 1u);
        latched = 1u;
      }
      if (in->rc_fresh == 0u && e->authority.owner == AUTHORITY_PILOT) {
        /* Pilot input is not authoritative without a fresh authenticated link. */
        fms_authority_set(e, AUTHORITY_NONE, 0u, 0u);
      }
      if (latched == 0u && e->authority.owner != AUTHORITY_PILOT) {
        /* Keep the explicit takeover edge pending while the navigation
         * capability gate is still converging: consuming it now would lose the
         * only takeover request before nav_ready_mask admits POS_HOLD. */
        bits &= ~PRODUCT_MODE_TAKEOVER_EDGE;
      }
    }
#endif
    e->authority.last_mode_bits = bits;
    e->authority.mapped_mode_pending = 0u;
    return;
  }

  if (edge != 0u && !e->flight.critical_energy_latched && !e->flight.terminal_latched &&
      (e->flight.obstacle_recovery_mode == FLIGHT_MODE_NONE || pilot_mode != FLIGHT_MODE_POS_HOLD) &&
      in->rc_fresh != 0u && in->op_ok != 0u &&
      pilot_mode >= FLIGHT_MODE_MANUAL_RATE && pilot_mode <= FLIGHT_MODE_POS_HOLD) {
    if (fms_capable_for_mode(e, in, pilot_mode, 1u)) {
      e->authority.latched = 1u;
      e->authority.pilot_since_us = in->now_us;
      fms_authority_set(e, AUTHORITY_PILOT, 1u, 0u);
      fms_mission_on_pilot_takeover(e);
      fms_permit_revoke(e, 11u);
      (void)fms_mode_transition(e, pilot_mode, in, 1u);
    }
  } else if (e->authority.latched != 0u && edge == 0u && in->rc_fresh != 0u &&
             in->op_ok != 0u && pilot_mode >= FLIGHT_MODE_AUTO_MISSION) {
    /* Explicit release: switch deliberately returned to an automatic position. */
    e->authority.latched = 0u;
    fms_authority_set(e, (e->mission.state == MISSION_STATE_RUNNING) ? AUTHORITY_MISSION
                                                                    : AUTHORITY_NONE,
                     0u, 0u);
  }

  /* A mapped switch can change mode only after explicit pilot takeover.
   * Use a stable position for 150 ms and require an edge after link acquisition. */
  if (e->authority.owner != AUTHORITY_PILOT || in->rc_fresh == 0u ||
      e->flight.failsafe_level >= FAILSAFE_ACTION_REQUIRED ||
      e->flight.critical_energy_latched || e->flight.terminal_latched ||
      (bits & e->authority.last_mode_bits & PRODUCT_MODE_SWITCH_MAPPED) == 0u ||
      pilot_mode < FLIGHT_MODE_MANUAL_RATE || pilot_mode > FLIGHT_MODE_POS_HOLD) {
    e->authority.mapped_mode_pending = 0u;
  } else if (pilot_mode != (e->authority.last_mode_bits & PRODUCT_MODE_SWITCH_MASK)) {
    e->authority.mapped_mode_pending = pilot_mode;
    e->authority.mapped_mode_since_us = in->now_us;
  } else if (e->authority.mapped_mode_pending == pilot_mode &&
             in->now_us - e->authority.mapped_mode_since_us >= 150000u) {
    e->authority.mapped_mode_pending = 0u;
    (void)fms_mode_transition(e, pilot_mode, in, 1u);
  }

  if (in->rc_fresh == 0u && e->authority.owner == AUTHORITY_PILOT) {
    /* Pilot input is not authoritative without a fresh authenticated link. */
    fms_authority_set(e, AUTHORITY_NONE, 0u, 0u);
  }

  e->authority.last_mode_bits = in->rc_fresh ? bits : bits & ~PRODUCT_MODE_SWITCH_MAPPED;
}
#endif

/* ------------------------------------------------------------------ */
/* failsafe level and forced safe action                              */
/* ------------------------------------------------------------------ */

static uint8_t fms_nav_attitude_invalid(const FmsInputs *in)
{
  if (in->nav_ok == 0u || in->cap_ok == 0u) {
    return 1u;
  }
  if (((in->cap->capability_mask & in->nav->core.valid_mask) & NAV_VALID_ATTITUDE) == 0u) {
    return 1u;
  }
  if (in->cap->solution_state == 3u) {
    return 1u;
  }
  return 0u;
}

/* ARM starts without any control reference, so the first Control capability
 * frames legitimately carry a partial controllable DOF mask (or none at all).
 * The permit path already grants one absolute first-reference window
 * (first_reference_timeout_us, 06: 100 ms). The failsafe path must use the same
 * deadline instead of declaring TERMINAL on the ARM frame itself; genuine
 * failures (health FAILED, actuator faults, fault severity) still latch
 * immediately and the window never applies once the control link is up. */
static uint8_t fms_first_reference_pending(const FmsEngine *e, const FmsInputs *in)
{
  return e->flight.arm_state == ARM_STATE_ARMED && e->flight.control_link_established == 0u &&
      fms_first_reference_within_window(e, in->now_us);
}

#ifdef FLIGHT_M5_HOST_PLANNER
static uint8_t fms_obstacle_recovery_mode(const FmsEngine *e, const FmsInputs *in)
{
  if (in->rc_fresh && in->op_ok && e->authority.owner == AUTHORITY_PILOT &&
      !e->flight.critical_energy_latched &&
      !(e->flight.energy_monitor_active && in->energy_state == ENERGY_UNKNOWN)) {
    if (fms_capable_for_mode(e, in, FLIGHT_MODE_ALT_HOLD, 1u)) return FLIGHT_MODE_ALT_HOLD;
    if (fms_capable_for_mode(e, in, FLIGHT_MODE_MANUAL_ATTITUDE, 1u))
      return FLIGHT_MODE_MANUAL_ATTITUDE;
  }
  /* Require a current ground plane. With a fence, select the 3-D LAND
   * candidate only with horizontal control. M5 certifies the swept
   * trajectory before M4 can release a replacement permit. */
  const ProductHomeTargetSnapshot *home = &e->home.snap;
  if (e->home.valid && home->validity == PRODUCT_HOME_VALID &&
      home->frame_id == FRAME_LOCAL_NED && home->home_expires_at_us > in->now_us &&
      home->state_epoch == in->nav->state_epoch && home->origin_id == in->nav->origin_id &&
      fms_finite3(home->position_ned_m)) {
    if (e->geofence.fence_count == 0u && !e->config.payload.geofence_required &&
        fms_capable_for_mode(e, in, FLIGHT_MODE_EMERGENCY_LAND, 1u))
      return FLIGHT_MODE_EMERGENCY_LAND;
    if (e->geofence.fence_count && fms_capable_for_mode(e, in, FLIGHT_MODE_POS_HOLD, 0u) &&
        fms_capable_for_mode(e, in, FLIGHT_MODE_AUTO_LAND, 1u)) {
      const float *position = in->nav->core.position_ned_m;
      const float touchdown[3] = {position[0], position[1], home->position_ned_m[2]};
      if (fms_geofence_contains(&e->geofence, position, home->position_ned_m[2]) &&
          fms_geofence_contains(&e->geofence, touchdown, home->position_ned_m[2]))
        return FLIGHT_MODE_AUTO_LAND;
    }
  }
  return FLIGHT_MODE_NONE;
}
#endif

void fms_failsafe_update(FmsEngine *e, const FmsInputs *in)
{
  uint8_t level = FAILSAFE_NORMAL;
  uint8_t rc_lost;
  uint8_t first_reference_pending;

  if (e->flight.terminal_latched != 0u) {
    e->flight.failsafe_level = FAILSAFE_TERMINAL;
    fms_permit_revoke(e, 18u);
    return;
  }
  uint32_t evidence = 0u;

  first_reference_pending = fms_first_reference_pending(e, in);

  rc_lost = (uint8_t)(in->rc_seen == 0u || in->rc_fresh == 0u);
  const uint8_t energy_evidence_lost = (uint8_t)(e->flight.energy_monitor_active &&
      in->energy_state == ENERGY_UNKNOWN);
  const uint8_t guidance_rejected = (uint8_t)(in->guidance_ok && in->feas_ok && in->nav_ok &&
      in->guidance->guidance_state == GUIDANCE_STATE_REJECTED && in->feas->feasible == 0u &&
      in->guidance->authority_epoch == e->authority.epoch &&
      in->guidance->directive_epoch == e->flight.directive_epoch &&
      in->guidance->state_epoch == in->nav->state_epoch && in->guidance->origin_id == in->nav->origin_id &&
      in->guidance->reference_epoch == in->feas->reference_epoch &&
      in->guidance->reference_id == in->feas->reference_id);
  const uint8_t return_rejected = (uint8_t)(guidance_rejected &&
      e->flight.flight_mode == FLIGHT_MODE_AUTO_RETURN);
  const uint8_t mission_rejected = (uint8_t)(guidance_rejected &&
      e->mission.state == MISSION_STATE_RUNNING);
#ifdef FLIGHT_M5_HOST_PLANNER
  const uint8_t obstacle_recovery_active = e->flight.obstacle_recovery_mode != FLIGHT_MODE_NONE;
  const uint8_t covered_mode = e->flight.flight_mode == FLIGHT_MODE_POS_HOLD ||
      e->flight.flight_mode == FLIGHT_MODE_AUTO_MISSION ||
      e->flight.flight_mode == FLIGHT_MODE_AUTO_RETURN;
  const uint8_t obstacle_rejected = (uint8_t)(covered_mode && guidance_rejected &&
      in->guidance->reference_kind == GUIDANCE_REFERENCE_TRAJECTORY &&
      (in->guidance->reason_code == M5_VALIDATION_OBSTACLE_INVALID ||
       in->guidance->reason_code == M5_VALIDATION_OBSTACLE_UNKNOWN ||
       in->guidance->reason_code == M5_VALIDATION_CLEARANCE_UNPROVEN ||
       in->guidance->reason_code == M5_VALIDATION_STATIC_COLLISION ||
       in->guidance->reason_code == M5_VALIDATION_DYNAMIC_COLLISION ||
       in->guidance->reason_code == M5_VALIDATION_INTERVAL_BUDGET_EXCEEDED));
  const uint8_t rejected_active_reference = (uint8_t)(obstacle_rejected && e->permit.active &&
      e->permit.scope == PERMIT_SCOPE_CONTROL_ACTIVE &&
      e->permit.directive_epoch == e->flight.directive_epoch &&
      e->permit.authority_epoch == e->authority.epoch &&
      e->permit.state_epoch == in->nav->state_epoch &&
      e->permit.reference_epoch == in->guidance->reference_epoch &&
      in->now_us <= fms_add_us(e->permit.expires_at_us, FMS_PERMIT_LEASE_US));
#else
  const uint8_t obstacle_recovery_active = 0u;
  const uint8_t obstacle_rejected = 0u;
  const uint8_t rejected_active_reference = 0u;
#endif

  if (e->flight.arm_state == ARM_STATE_ARMED) {
    if (in->control_ok != 0u && e->permit.active != 0u &&
        e->permit.scope == PERMIT_SCOPE_CONTROL_ACTIVE &&
        in->control->header.timestamp_publish_us > e->permit.binding_since_us) {
      e->permit.reference_rebind_until_us = 0u;
    }
    const uint8_t critical_summary = in->faults_ok && in->faults->highest_severity >= FAULT_SEVERITY_CRITICAL;
    const uint8_t attitude_lost = e->land.state != LANDED_STATE_LANDED && fms_nav_attitude_invalid(in);
    const uint8_t actuator_failed = !in->act_ok || in->act_status->fault_mask ||
        (in->act_cap->available_mask & 0x0Fu) != 0x0Fu;
    /* Missing DOFs before a ground reference are expected until timeout disarms. */
    const uint8_t ground_first_reference = e->land.state == LANDED_STATE_LANDED &&
        !e->flight.control_link_established;
    const uint8_t control_failed = in->control_ok ?
        (in->control->health_state >= MODULE_HEALTH_FAILED || (!first_reference_pending &&
        !ground_first_reference && (in->control->controllable_dof_mask & 0x0Fu) != 0x0Fu)) :
        (!first_reference_pending && !rejected_active_reference &&
         in->now_us >= e->permit.reference_rebind_until_us &&
         (e->flight.control_link_established || e->land.state != LANDED_STATE_LANDED));
    const uint8_t mode_lost = !fms_capable_for_mode(e, in, e->flight.flight_mode, 0u);
    const uint8_t nav_degraded = !in->cap_ok || in->cap->solution_state == 2u;
    if (rc_lost) evidence |= FMS_EVIDENCE_RC_LOST;
    if (in->rc_state == LINK_STATE_DEGRADED) evidence |= FMS_EVIDENCE_RC_DEGRADED;
    if (in->energy_state == ENERGY_LOW) evidence |= FMS_EVIDENCE_ENERGY_LOW;
    if (e->flight.critical_energy_latched) evidence |= FMS_EVIDENCE_ENERGY_CRITICAL;
    if (energy_evidence_lost) evidence |= FMS_EVIDENCE_ENERGY_STALE;
    if (attitude_lost) evidence |= FMS_EVIDENCE_NAV_ATTITUDE;
    if (mode_lost) evidence |= FMS_EVIDENCE_NAV_MODE;
    if (nav_degraded) evidence |= FMS_EVIDENCE_NAV_DEGRADED;
    if (actuator_failed) evidence |= FMS_EVIDENCE_ACTUATOR;
    if (control_failed) evidence |= FMS_EVIDENCE_CONTROL;
    if (guidance_rejected) evidence |= FMS_EVIDENCE_GUIDANCE;
    if (obstacle_rejected || obstacle_recovery_active) evidence |= FMS_EVIDENCE_OBSTACLE;
    if (critical_summary) evidence |= FMS_EVIDENCE_FAULT_SUMMARY;
    if (!e->flight.control_link_established && !first_reference_pending)
      evidence |= FMS_EVIDENCE_FIRST_REFERENCE_TIMEOUT;

    if (critical_summary || attitude_lost || actuator_failed || control_failed) {
      level = FAILSAFE_TERMINAL;
    } else if (rc_lost != 0u || e->flight.critical_energy_latched || energy_evidence_lost ||
               obstacle_rejected || obstacle_recovery_active) {
      level = FAILSAFE_ACTION_REQUIRED;
    } else if (mode_lost || return_rejected || mission_rejected) {
      level = FAILSAFE_ACTION_REQUIRED;
    } else if (in->rc_state == LINK_STATE_DEGRADED || in->energy_state == ENERGY_LOW ||
               nav_degraded) {
      level = FAILSAFE_DEGRADED;
    }
  } else if (e->flight.arm_state == ARM_STATE_DISARMED) {
    level = FAILSAFE_NORMAL;
    e->flight.obstacle_recovery_mode = FLIGHT_MODE_NONE;
  }
  e->flight.failsafe_evidence = level == FAILSAFE_NORMAL ? 0u : evidence;

  if (level == FAILSAFE_TERMINAL) {
    e->flight.terminal_latched = 1u;
    e->flight.failsafe_level = FAILSAFE_TERMINAL;
    fms_mission_suspend(e, 18u);
    fms_permit_revoke(e, 18u);
    fms_record_decision(e, DECISION_FORCE_SAFE_ACTION, 18u, 0u);
    return;
  }

  if (level == FAILSAFE_ACTION_REQUIRED &&
      e->flight.failsafe_level < FAILSAFE_ACTION_REQUIRED) {
    fms_record_decision(e, DECISION_FORCE_SAFE_ACTION, 0u, 0u);
  }

  e->flight.failsafe_level = level;

  if (level == FAILSAFE_ACTION_REQUIRED && e->flight.arm_state == ARM_STATE_ARMED) {
#ifdef FLIGHT_M5_HOST_PLANNER
    if (obstacle_rejected || obstacle_recovery_active) {
      const uint8_t recovery_mode = fms_obstacle_recovery_mode(e, in);
      if (obstacle_recovery_active && recovery_mode == e->flight.flight_mode && !guidance_rejected)
        return;
      if (recovery_mode != FLIGHT_MODE_NONE && recovery_mode != e->flight.flight_mode &&
          fms_mode_transition(e, recovery_mode, in, 1u)) {
        e->flight.obstacle_recovery_mode = recovery_mode;
        fms_permit_revoke(e, 12u);
        /* Allow M5 and M6 to bind a new reference across two Mission cycles.
         * M7 sees the revocation immediately and still requires a new permit. */
        e->permit.reference_rebind_until_us = fms_add_us(in->now_us, 2u * FMS_PERMIT_LEASE_US);
        fms_mission_on_failsafe(e);
        return;
      }
      e->flight.terminal_latched = 1u;
      e->flight.failsafe_level = FAILSAFE_TERMINAL;
      e->flight.failsafe_evidence |= FMS_EVIDENCE_NO_RECOVERY;
      fms_mission_suspend(e, 18u);
      fms_permit_revoke(e, 18u);
      fms_record_decision(e, DECISION_FORCE_SAFE_ACTION, 18u, 0u);
      return;
    }
#endif
    if (rc_lost != 0u && e->authority.owner == AUTHORITY_PILOT) {
      fms_authority_set(e, AUTHORITY_NONE, 0u, 0u);
    }
    if ((e->flight.flight_mode == FLIGHT_MODE_AUTO_LAND ||
         e->flight.flight_mode == FLIGHT_MODE_EMERGENCY_LAND) &&
        fms_capable_for_mode(e, in, e->flight.flight_mode, 0u)) {
      return; /* A feasible descent already satisfies the forced action. */
    }
    if (rc_lost || e->flight.critical_energy_latched || energy_evidence_lost ||
        !fms_capable_for_mode(e, in, e->flight.flight_mode, 0u) ||
        return_rejected || mission_rejected) {
      if (!e->flight.critical_energy_latched && !energy_evidence_lost &&
          in->energy_state != ENERGY_LOW && !return_rejected && rc_lost &&
          fms_capable_for_mode(e, in, FLIGHT_MODE_AUTO_RETURN, 1u)) {
        (void)fms_mode_transition(e, FLIGHT_MODE_AUTO_RETURN, in, 1u);
      } else if (fms_capable_for_mode(e, in, FLIGHT_MODE_AUTO_LAND, 1u)) {
        (void)fms_mode_transition(e, FLIGHT_MODE_AUTO_LAND, in, 1u);
      } else if (in->rc_fresh && e->authority.owner == AUTHORITY_PILOT &&
                 fms_capable_for_mode(e, in, FLIGHT_MODE_MANUAL_ATTITUDE, 1u)) {
        (void)fms_mode_transition(e, FLIGHT_MODE_MANUAL_ATTITUDE, in, 1u);
      } else {
        e->flight.terminal_latched = 1u;
        e->flight.failsafe_level = FAILSAFE_TERMINAL;
        e->flight.failsafe_evidence |= FMS_EVIDENCE_NO_RECOVERY;
        fms_permit_revoke(e, 18u);
      }
      fms_mission_on_failsafe(e);
    }
  }
}
