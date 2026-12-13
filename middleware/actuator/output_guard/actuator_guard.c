#include "output_guard/actuator_guard.h"
#include "contract_checks/algorithm_checks.h"
#include <string.h>

#ifdef FLIGHT_BENCH_CLOSED_LOOP
/* Acceptance probe: guard state and permit/demand evidence, read over SWD. */
volatile int32_t flight_bench_guard_probe[8];
#endif

static struct {
  ProductActuatorConfig config;
  ActuationPermit permit;
  ActuatorDemand latest;
  ActuatorCommitReceipt receipt;
  ActuatorHealth health;
  ClockInstant clock;
  float last_thrust[4];
  uint64_t last_commit, last_submit_us, last_frame, last_demand;
  uint32_t state, sequence, watermark, demand_sequence, faults, revocation_hold_epoch;
  uint8_t initialized, has_demand, has_commit, has_frame;
  uint8_t commit_pending, pending_ground_stop, pending_zero;
  uint32_t pending_limit_flags, pending_control_sequence, pending_output_policy_id;
  uint64_t pending_commit_time_us, pending_apply_time_us;
  ActuationPermit pending_permit;
  float pending_thrust[4];
} a;
static ActuatorDriver io;
#ifdef FLIGHT_HOST_TEST
static void (*g_before_commit_hook)(void);
void actuator_guard_test_set_before_commit_hook(void (*hook)(void))
{
  g_before_commit_hook = hook;
}

static void run_before_commit_hook(void)
{
  if (g_before_commit_hook) {
    void (*hook)(void) = g_before_commit_hook;
    g_before_commit_hook = NULL;
    hook();
  }
}
#endif
/* Ground stop transaction. `latched` survives until actuator_init(): once the
 * ramp has confirmed zero thrust the output stays at zero and DISARMED, so a
 * later demand cannot resurrect it without a fresh initialisation. */
static struct {
  uint8_t active, latched;
  uint32_t stop_code;
  float ramp_nps;
  uint64_t start_us;
  float start_thrust[4];
} gs;
static void lock(void) { if (io.lock) io.lock(); }
static void unlock(void) { if (io.unlock) io.unlock(); }
static void inhibit_locked(void) {
  if (io.inhibit) io.inhibit();
  /* A revoked permit can stop an accepted frame before the DMA tail. This
   * intentional cancellation has no receipt and must not latch a fault. */
  a.commit_pending = 0u;
}
static void inhibit(void) { lock(); inhibit_locked(); unlock(); }
static int newer(uint32_t x, uint32_t y) { return x != y && (uint32_t)(x-y) < 0x80000000u; }
static int clock_at_or_after(uint64_t now, ClockInstant *clock) {
  return !clock_read_fast(clock) && clock->boot_id == a.clock.boot_id &&
         clock->time_epoch == a.clock.time_epoch && now <= clock->monotonic_us;
}
static void header(ContractHeader *h, uint16_t type, uint64_t now) {
  memset(h, 0, sizeof(*h));
  h->schema_major=CONTRACT_SCHEMA_MAJOR; h->schema_minor=CONTRACT_SCHEMA_MINOR;
  h->message_type=type; h->source_id=SOURCE_M7; h->profile_id=PRODUCT_PROFILE_ID;
  h->boot_id=a.clock.boot_id; h->time_epoch=a.clock.time_epoch;
  h->frame_id=FRAME_BODY_FRD; h->sequence=++a.sequence;
  h->timestamp_sample_us=now; h->timestamp_publish_us=now; h->valid_until_us=now+5000;
  h->timestamp_quality=TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
  h->timestamp_flags=TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED; h->validity_flags=3;
}
static int bound(const ActuationPermit *p, uint64_t now) {
  return a.revocation_hold_epoch==0u && header_valid(&p->header,now) && p->header.source_id==SOURCE_M4 &&
    p->header.boot_id==a.clock.boot_id && p->header.time_epoch==a.clock.time_epoch &&
    p->permit_epoch && p->permit_epoch==a.watermark &&
    p->output_policy_id==a.config.payload.output_policy_id &&
    p->permit_expires_at_us>now && p->permit_flags==PERMIT_SCOPE_CONTROL_ACTIVE &&
    p->authority_epoch && p->directive_epoch && p->state_epoch && p->reference_epoch;
}
static Status safe_locked(Status s, uint32_t state) {
  inhibit_locked(); a.has_demand=0; a.state=state;
  a.health.last_error_code=(uint32_t)s;
  a.health.health_state=state==ACTUATOR_GUARD_FAULT_LATCHED ? MODULE_HEALTH_FAILED : MODULE_HEALTH_DEGRADED;
  return s;
}
static Status safe(Status s, uint32_t state) {
  lock();
  Status result = safe_locked(s, state);
  unlock();
  return result;
}

/* Complete a submitted frame outside the permit critical section. The DShot
 * adapter returns STATUS_NOT_READY until the ISR has observed frame completion;
 * only that completion may update thrust history or publish a commit receipt. */
static Status complete_pending_commit(uint64_t now) {
  uint64_t actual, submitted;
  ClockInstant clock;
  Status r = STATUS_OK;
  uint8_t ground_stop, zero, latch_zero = 0u;

  lock();
  if (!a.commit_pending) {
    unlock();
    return STATUS_OK;
  }
  actual = a.pending_apply_time_us;
  submitted = a.pending_commit_time_us;
  unlock();

  /* Poll the physical frame outside the permit lock. This callback is nonblocking. */
  if (io.poll_apply)
    r = io.poll_apply(&actual);

  lock();
  /* Permit publication can cancel the transaction during an unlocked poll. */
  if (!a.commit_pending || a.pending_commit_time_us != submitted) {
    unlock();
    return STATUS_NOT_READY;
  }
  ground_stop = a.pending_ground_stop;
  if (!clock_at_or_after(now, &clock) || clock.monotonic_us < submitted) {
    r = STATUS_STALE_DATA;
  } else if (r == STATUS_NOT_READY) {
    if (clock.monotonic_us - submitted >= ACTUATOR_FRAME_CONFIRM_US ||
        (ground_stop && clock.monotonic_us - gs.start_us >= ACTUATOR_GROUND_STOP_MAX_APPLY_US))
      r = STATUS_DEADLINE_MISSED;
  } else if (r == STATUS_OK) {
    if (actual < submitted || actual > clock.monotonic_us)
      r = STATUS_STALE_DATA;
    else if (actual - submitted > ACTUATOR_FRAME_CONFIRM_US ||
             (ground_stop && actual - gs.start_us > ACTUATOR_GROUND_STOP_MAX_APPLY_US))
      r = STATUS_DEADLINE_MISSED;
  }
  if (r != STATUS_OK) {
    if (r != STATUS_NOT_READY)
      r = safe_locked(r, ACTUATOR_GUARD_FAULT_LATCHED);
    unlock();
    return r;
  }
  now = clock.monotonic_us;
  zero = a.pending_zero;

  memset(&a.receipt, 0, sizeof(a.receipt));
  header(&a.receipt.header, MSG_ACTUATOR_COMMIT_RECEIPT, now);
  a.receipt.applied_control_sequence = ground_stop ? 0u : a.pending_control_sequence;
  a.receipt.permit_epoch = a.pending_permit.permit_epoch;
  a.receipt.directive_epoch = a.pending_permit.directive_epoch;
  a.receipt.authority_epoch = a.pending_permit.authority_epoch;
  a.receipt.state_epoch = a.pending_permit.state_epoch;
  a.receipt.reference_epoch = a.pending_permit.reference_epoch;
  a.receipt.commit_time_us = a.pending_commit_time_us;
  a.receipt.estimated_apply_time_us = actual;
  a.receipt.receipt_expires_at_us = now + 5000u;
  a.receipt.output_policy_id = (uint16_t)a.pending_output_policy_id;
  a.receipt.limit_flags = a.pending_limit_flags;
  a.receipt.result_code = ground_stop && zero ?
      ACTUATOR_RECEIPT_ZERO_TARGET_APPLIED : ACTUATOR_RECEIPT_COMMITTED;
  a.receipt.committed_demand.valid_mask = 15u;
  memcpy(a.receipt.committed_demand.motor_thrust_n, a.pending_thrust,
         sizeof(a.pending_thrust));

  memcpy(a.last_thrust, a.pending_thrust, sizeof(a.last_thrust));
  a.last_commit = actual;
  /* Slew is bounded per commanded frame interval. The separate actual apply
   * timestamp remains authoritative for receipts and ground-stop deadlines. */
  a.last_submit_us = a.pending_commit_time_us;
  a.has_commit = 1u;
  a.commit_pending = 0u;
  a.pending_ground_stop = 0u;
  a.pending_zero = 0u;

  if (ground_stop && zero) {
    gs.active = 0u;
    gs.latched = 1u;
    a.has_demand = 0u;
    a.state = ACTUATOR_GUARD_DISARMED;
    a.health.health_state = MODULE_HEALTH_DEGRADED;
    latch_zero = 1u;
  } else if (ground_stop) {
    a.state = ACTUATOR_GUARD_SAFE_ACTION;
    a.health.health_state = MODULE_HEALTH_DEGRADED;
  } else {
    a.state = ACTUATOR_GUARD_ACTIVE;
    a.health.health_state = MODULE_HEALTH_HEALTHY;
  }
  unlock();

  if (latch_zero)
    inhibit();
  return STATUS_OK;
}
Status actuator_guard_set_driver(const ActuatorDriver *d) {
  if (a.initialized || !d || (!!d->lock != !!d->unlock)) return STATUS_INVALID_ARGUMENT;
  io=*d; return STATUS_OK;
}
Status actuator_validate(const ProductProfile *p) {
  return p && p->product_profile_id==PRODUCT_PROFILE_ID &&
    p->actuator_layout_id==PRODUCT_ACTUATOR_LAYOUT_ID ? STATUS_OK : STATUS_PROFILE_MISMATCH;
}
Status actuator_init(const ProductActuatorConfig *c) {
  unsigned m,j,seen=0;
  if (!c || !c->profile_hash || !c->config_version) return STATUS_INVALID_ARGUMENT;
  inhibit(); memset(&a,0,sizeof(a)); memset(&gs,0,sizeof(gs));
  if (clock_read(&a.clock)) return STATUS_NOT_READY;
  /* Normal H723 images allow only BENCH_INHIBIT. Policy 2 is compiled into
   * the host harness and dedicated closed-loop acceptance images. */
  if (c->payload.output_policy_id!=1u
#if defined(FLIGHT_HOST_TEST) || defined(FLIGHT_BENCH_CLOSED_LOOP)
      && c->payload.output_policy_id!=2u
#endif
     ) return STATUS_UNSUPPORTED;
  if (c->payload.output_policy_id!=1u) {
    if (!c->calibration_hash || !c->calibration_set_id || !c->payload.calibration_version ||
        (c->payload.esc_bit_rate!=300000 && c->payload.esc_bit_rate!=600000)) return STATUS_INVALID_ARGUMENT;
    for(m=0;m<4;++m) {
      unsigned n=c->payload.thrust_curve_count[m],ch=c->payload.motor_to_timer_channel[m];
      if(n<2 || n>16 || ch<1 || ch>4 || (seen & (1u<<ch))) return STATUS_INVALID_ARGUMENT;
      seen|=1u<<ch;
      if (!isfinite(c->payload.min_thrust_n[m]) || !isfinite(c->payload.max_thrust_n[m]) ||
          !isfinite(c->payload.max_slew_nps[m]) || c->payload.min_thrust_n[m]<0 ||
          c->payload.max_thrust_n[m]<=c->payload.min_thrust_n[m] || c->payload.max_slew_nps[m]<=0)
        return STATUS_INVALID_ARGUMENT;
      for(j=0;j<n;++j) if(!isfinite(c->payload.thrust_curve_n[m][j]) ||
          c->payload.dshot_curve_code[m][j]<ACTUATOR_DSHOT_MIN_THROTTLE ||
          c->payload.dshot_curve_code[m][j]>ACTUATOR_DSHOT_MAX_THROTTLE ||
          (j && (c->payload.thrust_curve_n[m][j]<=c->payload.thrust_curve_n[m][j-1] ||
                 c->payload.dshot_curve_code[m][j]<=c->payload.dshot_curve_code[m][j-1])))
        return STATUS_INVALID_ARGUMENT;
      if(c->payload.thrust_curve_n[m][0]>c->payload.min_thrust_n[m] ||
         c->payload.thrust_curve_n[m][n-1]<c->payload.max_thrust_n[m]) return STATUS_INVALID_ARGUMENT;
    }
    if(!io.commit || !io.inhibit) return STATUS_NOT_READY;
  }
  a.config=*c; a.initialized=1; a.state=ACTUATOR_GUARD_DISARMED;
  a.health.health_state=MODULE_HEALTH_DEGRADED; return STATUS_OK;
}
Status actuator_stop(void) {
  lock();
  inhibit_locked();
  a.initialized=0; a.has_demand=0;
  a.state=ACTUATOR_GUARD_DISARMED;
  memset(&gs,0,sizeof(gs));
  unlock();
  return STATUS_OK;
}

void actuator_guard_hold_failed_revocation(uint32_t permit_epoch) {
  lock();
  if (a.initialized && !gs.active && !gs.latched && permit_epoch &&
      (!a.watermark || newer(permit_epoch,a.watermark) ||
       (permit_epoch==a.watermark && a.permit.permit_flags!=PERMIT_FLAG_REVOKED)) &&
      (!a.revocation_hold_epoch || newer(permit_epoch,a.revocation_hold_epoch))) {
    a.revocation_hold_epoch = permit_epoch;
    a.has_demand = 0u;
    inhibit_locked();
  }
  unlock();
}

Status actuator_update_permit(const ActuationPermit *p, uint64_t now) {
  ClockInstant clock;
  int next_generation;
  if(!a.initialized) return STATUS_NOT_READY;
  if(!p || !clock_at_or_after(now,&clock) || !header_valid(&p->header,now) ||
     p->header.message_type!=MSG_ACTUATION_PERMIT || p->header.source_id!=SOURCE_M4 ||
     p->header.boot_id!=a.clock.boot_id ||
     p->header.time_epoch!=a.clock.time_epoch || !p->permit_epoch) return STATUS_NOT_PERMITTED;
  if(p->permit_flags!=PERMIT_SCOPE_IDLE_ONLY && p->permit_flags!=PERMIT_SCOPE_CONTROL_ACTIVE &&
     p->permit_flags!=PERMIT_FLAG_REVOKED) return STATUS_NOT_PERMITTED;
  lock();
  if(!a.initialized) { unlock(); return STATUS_NOT_READY; }
  /* A ground-stop transaction owns the output until zero is committed and
   * latched. A newer permit must not be able to replace that terminal action. */
  if(gs.active || gs.latched) { unlock(); return STATUS_NOT_PERMITTED; }
  if(a.revocation_hold_epoch &&
     (p->permit_flags!=PERMIT_FLAG_REVOKED ||
      (p->permit_epoch!=a.revocation_hold_epoch && !newer(p->permit_epoch,a.revocation_hold_epoch)))) {
    unlock(); return STATUS_NOT_PERMITTED;
  }
  next_generation=p->permit_epoch!=a.watermark;
  if(a.watermark && next_generation && !newer(p->permit_epoch,a.watermark)) {
    unlock(); return STATUS_STALE_DATA;
  }
  /* Renewal preserves the scope and binding. Revocation is irreversible. */
  if(!next_generation && p->permit_flags!=PERMIT_FLAG_REVOKED &&
     (p->permit_flags!=a.permit.permit_flags ||
      p->authority_epoch!=a.permit.authority_epoch || p->directive_epoch!=a.permit.directive_epoch ||
      p->state_epoch!=a.permit.state_epoch || p->reference_epoch!=a.permit.reference_epoch ||
      p->output_policy_id!=a.permit.output_policy_id)) { unlock(); return STATUS_NOT_PERMITTED; }
  if(!next_generation &&
     (p->header.sequence<a.permit.header.sequence ||
      p->header.timestamp_publish_us<a.permit.header.timestamp_publish_us)) {
    unlock(); return STATUS_STALE_DATA;
  }
  a.permit=*p; a.watermark=p->permit_epoch;
  a.revocation_hold_epoch=0u;
  /* A new binding does not inherit the previous generation's pending frame. */
  if(!bound(p,now) || (next_generation && a.commit_pending)) inhibit_locked();
  unlock();
  return STATUS_OK;
}
static int demand_valid(const ActuatorDemand *d,const ActuationPermit *p,uint64_t now) {
  return bound(p,now) && header_valid(&d->header,now) &&
    same_clock(&d->header,&p->header) && d->header.message_type==MSG_ACTUATOR_DEMAND &&
    d->header.source_id==SOURCE_M6 &&
    d->header.frame_id==FRAME_BODY_FRD && d->actuator_layout_id==PRODUCT_ACTUATOR_LAYOUT_ID &&
    d->valid_channel_mask==15 && d->demand.valid_mask==15 && d->control_sequence &&
    d->permit_epoch==p->permit_epoch && d->directive_epoch==p->directive_epoch &&
    d->authority_epoch==p->authority_epoch && d->state_epoch==p->state_epoch &&
    d->reference_epoch==p->reference_epoch && d->demand_expires_at_us>now &&
    now-d->header.timestamp_publish_us<=5000 && finite_array(d->demand.motor_thrust_n,4);
}
Status actuator_apply(const ActuatorDemand *d,const ActuationPermit *p,ActuatorStatus *s) {
  ClockInstant c; ActuationPermit current; Status r;
  if(!s || !d || !p) return STATUS_INVALID_ARGUMENT;
  /* The ramp owns every frame once accepted; do not acknowledge new demands
   * while it is in progress, and keep the completed zero latch terminal. */
  if(gs.active) return STATUS_NOT_PERMITTED;
  if(gs.latched) { a.has_demand=0; inhibit(); return STATUS_NOT_PERMITTED; }
  if(!a.initialized || a.state==ACTUATOR_GUARD_FAULT_LATCHED || clock_read(&c)) return STATUS_NOT_READY;
  r=actuator_update_permit(p,c.monotonic_us); if(r) return r;
  lock(); current=a.permit; unlock();
  if(!demand_valid(d,&current,c.monotonic_us)) return safe(STATUS_NOT_PERMITTED,ACTUATOR_GUARD_SAFE_ACTION);
  if(a.demand_sequence && !newer(d->control_sequence,a.demand_sequence)) return STATUS_STALE_DATA;
  a.latest=*d; a.demand_sequence=d->control_sequence; a.last_demand=c.monotonic_us; a.has_demand=1;
  /* Publishing a demand is deliberately not a commit receipt. */
  return actuator_poll(c.monotonic_us,s);
}
/* Map one motor's thrust to its frame code through the configured curve. Shared
 * by the demand path and the ground-stop ramp so there is exactly one mapping. */
static uint16_t thrust_to_code(unsigned m,float thrust_n) {
  const ProductActuatorConfigPayload *c=&a.config.payload;
  const unsigned last = c->thrust_curve_count[m] - 1u;
  thrust_n = clip(thrust_n, c->thrust_curve_n[m][0], c->thrust_curve_n[m][last]);
  unsigned j;
  for(j=1;j<last && thrust_n>c->thrust_curve_n[m][j];++j) {}
  return (uint16_t)lroundf(c->dshot_curve_code[m][j-1]+(thrust_n-c->thrust_curve_n[m][j-1])/
    (c->thrust_curve_n[m][j]-c->thrust_curve_n[m][j-1])*
    (c->dshot_curve_code[m][j]-c->dshot_curve_code[m][j-1]));
}

/* A positive ramp target below the calibration curve uses its first point.
 * Ramp progress is timed from acceptance so that this minimum cannot stall it.
 * An exact zero target uses the dedicated stop command. */
static Status ground_stop_frame(uint64_t now) {
  uint16_t commands[4]; float applied[4]; uint64_t actual; Status r;
  ClockInstant clock;
  unsigned m; int zero=1;
  if (a.commit_pending) return STATUS_NOT_READY;
  const uint64_t elapsed = now >= gs.start_us ? now - gs.start_us : 0u;
  {
    const float step = gs.ramp_nps*(float)elapsed*1e-6f;
    for(m=0;m<4;++m) {
      const float next = gs.start_thrust[m] - step;
      const unsigned channel = a.config.payload.motor_to_timer_channel[m] - 1u;
      if (next > 0.0f) {
        applied[m] = fmaxf(next, a.config.payload.thrust_curve_n[m][0]);
        commands[channel] = thrust_to_code(m, applied[m]);
        zero = 0;
      } else {
        applied[m] = 0.0f;
        commands[channel] = ACTUATOR_DSHOT_STOP;
      }
    }
  }
#ifdef FLIGHT_HOST_TEST
  run_before_commit_hook();
#endif
  lock();
  if (!a.initialized || !gs.active || a.state == ACTUATOR_GUARD_FAULT_LATCHED || a.commit_pending) {
    unlock();
    return STATUS_NOT_READY;
  }
  if (!clock_at_or_after(now, &clock) || clock.monotonic_us < gs.start_us)
    r = STATUS_STALE_DATA;
  else if (clock.monotonic_us - gs.start_us >= ACTUATOR_GROUND_STOP_MAX_APPLY_US)
    r = STATUS_DEADLINE_MISSED;
  else if (io.fault_count && io.fault_count() != a.faults)
    r = STATUS_NOT_READY;
  else
    r = STATUS_OK;
  if (r != STATUS_OK) {
    r = safe_locked(r, ACTUATOR_GUARD_FAULT_LATCHED);
    unlock();
    return r;
  }
  now = clock.monotonic_us;
  actual=now;
  r=io.commit ? io.commit(commands,&actual) : STATUS_NOT_READY;
  if (r == STATUS_OK) {
    a.commit_pending=1u;
    a.pending_ground_stop=1u;
    a.pending_zero=(uint8_t)zero;
    a.pending_limit_flags=0u;
    a.pending_control_sequence=0u;
    a.pending_output_policy_id=a.config.payload.output_policy_id;
    a.pending_commit_time_us=now;
    a.pending_apply_time_us=actual;
    a.pending_permit=a.permit;
    memcpy(a.pending_thrust,applied,sizeof(applied));
    memset(&a.receipt,0,sizeof(a.receipt));
  } else {
    r = safe_locked(r, ACTUATOR_GUARD_FAULT_LATCHED);
  }
  unlock();
  if(r) return r;
  r=complete_pending_commit(now);
  return r==STATUS_NOT_READY ? STATUS_OK : r;
}

Status actuator_guard_ground_stop(const GroundStopCertificate *c,uint64_t now) {
  ClockInstant clock; ActuationPermit current;
  float max_thrust=0.0f,worst_us; unsigned m;
  if(!c) return STATUS_INVALID_ARGUMENT;
  if(!a.initialized) return STATUS_NOT_READY;
  if(!clock_at_or_after(now,&clock)) return STATUS_STALE_DATA;
  if(!header_valid(&c->header,now) || c->header.message_type!=MSG_GROUND_STOP_CERTIFICATE ||
     c->header.source_id!=SOURCE_M4 || c->header.boot_id!=a.clock.boot_id ||
     c->header.time_epoch!=a.clock.time_epoch) return STATUS_NOT_PERMITTED;
  /* The certificate is only meaningful while it is still current. */
  if(c->certificate_expires_at_us<=now) return STATUS_STALE_DATA;
  if(c->stop_code!=ACTUATOR_GROUND_STOP_CODE_ZERO) return STATUS_OUT_OF_RANGE;
  if(!(c->ramp_nps>0.0f) || c->ramp_nps>ACTUATOR_GROUND_STOP_MAX_RAMP_NPS) return STATUS_OUT_OF_RANGE;
  /* A stop that is not backed by a landed or disarming lifecycle is refused. */
  if(c->lifecycle!=ACTUATOR_GROUND_STOP_LIFECYCLE_LANDED &&
     c->lifecycle!=ACTUATOR_GROUND_STOP_LIFECYCLE_DISARMING) return STATUS_NOT_PERMITTED;
  /* BENCH_INHIBIT has no driver, so there is nothing to ramp. */
  if(a.config.payload.output_policy_id!=2u) return STATUS_NOT_PERMITTED;
  for(m=0;m<4;++m) if(a.config.payload.max_thrust_n[m]>max_thrust) max_thrust=a.config.payload.max_thrust_n[m];
  if(!(max_thrust>0.0f)) return STATUS_OUT_OF_RANGE;
  worst_us=max_thrust/c->ramp_nps*1e6f+(float)ACTUATOR_GROUND_STOP_FRAME_US+
           (float)ACTUATOR_GROUND_STOP_APPLY_LATENCY_US;
  /* Refuse a rate that cannot meet the apply-time budget from the configured
   * maximum thrust instead of silently overrunning it later. */
  if(worst_us>(float)ACTUATOR_GROUND_STOP_MAX_APPLY_US) return STATUS_OUT_OF_RANGE;

  /* Permit publication may run concurrently with the serialized actuator
   * owner. Read the bound epochs and claim the transaction under the same lock
   * used by permit updates, so no newer permit can slip between the check and
   * the ground-stop latch. */
  lock();
  if(!a.initialized || a.state == ACTUATOR_GUARD_FAULT_LATCHED) { unlock(); return STATUS_NOT_READY; }
  current=a.permit;
  if(a.commit_pending) { unlock(); return STATUS_NOT_READY; }
  if(gs.latched) { unlock(); return STATUS_NOT_READY; }
  if(!current.permit_epoch ||
     (current.permit_flags & PERMIT_FLAG_REVOKED)==0u ||
     !c->authority_epoch || !c->directive_epoch ||
     c->authority_epoch!=current.authority_epoch ||
     c->directive_epoch!=current.directive_epoch) {
    unlock();
    return STATUS_NOT_PERMITTED;
  }
  /* Publishers repeat their message every cycle. A repeat of the running
   * transaction must not restart it: moving start_us forward would push the
   * apply-time budget with it and hide an overrun. A different stop code or rate
   * mid-ramp is a new transaction and is refused rather than silently applied. */
  if(gs.active) {
    int same = c->stop_code==gs.stop_code && c->ramp_nps==gs.ramp_nps;
    unlock();
    return same ? STATUS_OK : STATUS_NOT_PERMITTED;
  }
  gs.active=1; gs.latched=0;
  gs.stop_code=c->stop_code; gs.ramp_nps=c->ramp_nps;
  gs.start_us=now;
  for (m = 0; m < 4; ++m)
    gs.start_thrust[m] = a.has_commit ? a.last_thrust[m] : 0.0f;
  a.state=ACTUATOR_GUARD_SAFE_ACTION;
  unlock();
  return STATUS_OK;
}

Status actuator_guard_frame_boundary(uint64_t now) {
  ActuationPermit p; float applied[4]; uint16_t commands[4]; unsigned m; uint32_t limits=0;
  ClockInstant clock;
  uint64_t actual; Status r;
  if(!a.initialized || a.state==ACTUATOR_GUARD_FAULT_LATCHED) return STATUS_NOT_READY;
  if(!clock_at_or_after(now,&clock)) return safe(STATUS_STALE_DATA,ACTUATOR_GUARD_FAULT_LATCHED);
  r=complete_pending_commit(now);
  if(r==STATUS_NOT_READY) return STATUS_NOT_READY;
  if(r!=STATUS_OK) return r;
  if(a.has_frame && now<a.last_frame) return STATUS_STALE_DATA;
  if(a.has_frame && now-a.last_frame<2500) return STATUS_NOT_READY;
  a.last_frame=now; a.has_frame=1;
  /* A completed ground stop owns the output: nothing else may commit. */
  if(gs.latched) return safe(STATUS_NOT_PERMITTED,ACTUATOR_GUARD_DISARMED);
  if(gs.active) return ground_stop_frame(now);
  if(a.config.payload.output_policy_id==1) return safe(STATUS_NOT_PERMITTED,ACTUATOR_GUARD_DISARMED);
  if(io.fault_count && io.fault_count()!=a.faults) return safe(STATUS_NOT_READY,ACTUATOR_GUARD_FAULT_LATCHED);
  lock(); p=a.permit; unlock();
  if(!a.has_demand || !demand_valid(&a.latest,&p,now) || now-a.last_demand>5000)
    return safe(STATUS_STALE_DATA,ACTUATOR_GUARD_SAFE_ACTION);
  for(m=0;m<4;++m) {
    const ProductActuatorConfigPayload *c=&a.config.payload;
    float lo=c->min_thrust_n[m],hi=c->max_thrust_n[m],x=a.latest.demand.motor_thrust_n[m];
    if(a.has_commit) {
      const uint64_t elapsed=now>=a.last_submit_us ? now-a.last_submit_us : 0;
      float delta=c->max_slew_nps[m]*(float)elapsed*1e-6f;
      lo=fmaxf(lo,a.last_thrust[m]-delta); hi=fminf(hi,a.last_thrust[m]+delta);
    }
    applied[m]=clip(x,lo,hi); if(applied[m]!=x) limits|=1u<<m;
    commands[c->motor_to_timer_channel[m]-1]=thrust_to_code(m,applied[m]);
  }
#ifdef FLIGHT_HOST_TEST
  /* Deterministically inject a Stop in the pre-commit preemption window.
   * This hook is absent from every firmware build. */
  run_before_commit_hook();
#endif
  /* Recheck against the clock at submission, since frame preparation can
   * be preempted. Permit revocation and the nonblocking driver call serialize. */
  lock();
  /* Revalidate shutdown/ground-stop state under the same lock as submission.
   * actuator_stop() may run after the optimistic checks above while
   * complete_pending_commit() polls outside the lock; without this final gate
   * a stale frame could be committed after the Runtime has inhibited output. */
  if(!a.initialized || a.state==ACTUATOR_GUARD_FAULT_LATCHED ||
     gs.active || gs.latched || !a.has_demand) {
    unlock();
    return STATUS_NOT_READY;
  }
  if(!clock_at_or_after(now,&clock)) { unlock(); return safe(STATUS_STALE_DATA,ACTUATOR_GUARD_FAULT_LATCHED); }
  if(io.fault_count && io.fault_count()!=a.faults) { unlock(); return safe(STATUS_NOT_READY,ACTUATOR_GUARD_FAULT_LATCHED); }
  now=clock.monotonic_us;
  if(!demand_valid(&a.latest,&a.permit,now) || now-a.last_demand>5000) {
    unlock(); return safe(STATUS_NOT_PERMITTED,ACTUATOR_GUARD_SAFE_ACTION);
  }
  if(a.commit_pending) { unlock(); return STATUS_NOT_READY; }
  actual=now;
  r=io.commit(commands,&actual);
  if(r==STATUS_OK) {
    a.commit_pending=1u;
    a.pending_ground_stop=0u;
    a.pending_zero=0u;
    a.pending_limit_flags=limits;
    a.pending_control_sequence=a.latest.control_sequence;
    a.pending_output_policy_id=a.config.payload.output_policy_id;
    a.pending_commit_time_us=now;
    a.pending_apply_time_us=actual;
    a.pending_permit=a.permit;
    memcpy(a.pending_thrust,applied,sizeof(applied));
    memset(&a.receipt,0,sizeof(a.receipt));
  }
  unlock();
  if(r) return safe(r,ACTUATOR_GUARD_FAULT_LATCHED);
  r=complete_pending_commit(now);
  return r==STATUS_NOT_READY ? STATUS_OK : r;
}
Status actuator_poll(uint64_t now,ActuatorStatus *s) {
  ActuationPermit p;
  ClockInstant clock;
  uint8_t ground_stop_active, ground_stop_latched;
  if(!s) return STATUS_INVALID_ARGUMENT;
  memset(s,0,sizeof(*s)); if(!a.initialized) return STATUS_NOT_READY;
  header(&s->header,MSG_ACTUATOR_STATUS,now); s->actuator_layout_id=PRODUCT_ACTUATOR_LAYOUT_ID;
  if(a.state==ACTUATOR_GUARD_FAULT_LATCHED) { s->fault_mask=15; return STATUS_NOT_READY; }
  if(!clock_at_or_after(now,&clock)) { s->fault_mask=15; return safe(STATUS_STALE_DATA,ACTUATOR_GUARD_FAULT_LATCHED); }
  {
    Status pending_status = complete_pending_commit(now);
    if (pending_status != STATUS_OK && pending_status != STATUS_NOT_READY) {
      s->fault_mask=15;
      return pending_status;
    }
  }
  if(io.fault_count && io.fault_count()!=a.faults) { s->fault_mask=15; return safe(STATUS_NOT_READY,ACTUATOR_GUARD_FAULT_LATCHED); }
  lock();
  p=a.permit;
  ground_stop_active=gs.active;
  ground_stop_latched=gs.latched;
  unlock();
  if(a.config.payload.output_policy_id==1) {
    inhibit();
    a.state=ACTUATOR_GUARD_DISARMED;
  } else if(ground_stop_latched) {
    /* A revoked permit is expected after a completed ground-stop transaction.
     * Preserve its terminal DISARMED state instead of downgrading it to
     * SAFE_ACTION as though this were an ordinary stale-demand condition. */
    a.has_demand=0u;
    a.state=ACTUATOR_GUARD_DISARMED;
    a.health.health_state=MODULE_HEALTH_DEGRADED;
    s->available_mask=0u;
  } else if (!ground_stop_active) {
    s->available_mask=15;
    if(!bound(&p,now) || (a.has_demand && !demand_valid(&a.latest,&p,now)))
      (void)safe(STATUS_STALE_DATA,ACTUATOR_GUARD_SAFE_ACTION);
  }
#ifdef FLIGHT_BENCH_CLOSED_LOOP
  flight_bench_guard_probe[0]=(int32_t)a.state;
  flight_bench_guard_probe[1]=(int32_t)gs.latched;
  flight_bench_guard_probe[2]=(int32_t)a.permit.permit_epoch;
  flight_bench_guard_probe[3]=(int32_t)a.permit.permit_flags;
  flight_bench_guard_probe[4]=(int32_t)a.has_demand;
  flight_bench_guard_probe[5]=(int32_t)a.receipt.applied_control_sequence;
  flight_bench_guard_probe[6]=(int32_t)a.health.last_error_code;
  flight_bench_guard_probe[7]=(int32_t)a.faults;
#endif
  /* ESC_FEEDBACK_CAPABILITY=NONE: both feedback validity masks stay zero. */
  return STATUS_OK;
}
Status actuator_get_capability(ActuatorCapability *c) {
  ClockInstant now;
  uint8_t ground_stop_owns_output;
  uint32_t state;
  if(!c) return STATUS_INVALID_ARGUMENT;
  memset(c,0,sizeof(*c)); if(!a.initialized || !clock_at_or_after(0u,&now)) return STATUS_NOT_READY;
  header(&c->header,MSG_ACTUATOR_CAPABILITY,now.monotonic_us); c->actuator_layout_id=PRODUCT_ACTUATOR_LAYOUT_ID;
  lock();
  ground_stop_owns_output=gs.active || gs.latched;
  state=a.state;
  unlock();
  if(a.config.payload.output_policy_id!=1 && !ground_stop_owns_output &&
     state!=ACTUATOR_GUARD_FAULT_LATCHED) {
    c->available_mask=15; c->controllable_dof_mask=15;
    memcpy(&c->vehicle_extension.min_thrust_n,a.config.payload.min_thrust_n,sizeof(float)*4);
    memcpy(&c->vehicle_extension.max_thrust_n,a.config.payload.max_thrust_n,sizeof(float)*4);
    memcpy(&c->vehicle_extension.max_slew_nps,a.config.payload.max_slew_nps,sizeof(float)*4);
  }
  return STATUS_OK;
}
Status actuator_get_health(ActuatorHealth *h) { if(!h) return STATUS_INVALID_ARGUMENT; *h=a.health; return a.initialized?STATUS_OK:STATUS_NOT_READY; }
/* HIL adapter support. The thrust-curve range is configuration, not output
 * capability: this call grants nothing, stages nothing and commits nothing.
 * It exists because the BENCH_INHIBIT capability intentionally reports a zero
 * available mask, while a HIL run still has to normalize motor[0..3] demand. */
Status actuator_guard_get_thrust_limits(float min_n[4],float max_n[4]) {
  unsigned m;
  if(!min_n || !max_n) return STATUS_INVALID_ARGUMENT;
  if(!a.initialized) return STATUS_NOT_READY;
  for(m=0;m<4;++m) { min_n[m]=a.config.payload.min_thrust_n[m]; max_n[m]=a.config.payload.max_thrust_n[m]; }
  return STATUS_OK;
}
Status actuator_get_commit_receipt(ActuatorCommitReceipt *r) {
  if(!r) return STATUS_INVALID_ARGUMENT;
  *r=a.receipt;
  return a.receipt.header.sequence ? STATUS_OK : STATUS_NOT_READY;
}
uint32_t actuator_guard_state(void) { return a.state; }
