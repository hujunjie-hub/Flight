/*
 * Sensor Integrity Manager implementation (spec 05 §8).
 *
 * Plain C11, no RTOS or HAL dependency, no heap.
 */

#include "source_health/sensor_integrity.h"

#include <string.h>

static si_source_t *find_source(si_manager_t *manager, uint32_t source_id) {
    uint32_t i;
    if (manager == NULL) {
        return NULL;
    }
    for (i = 0; i < manager->count; ++i) {
        if (manager->sources[i].registered && (manager->sources[i].source_id == source_id)) {
            return &manager->sources[i];
        }
    }
    return NULL;
}

static const si_source_t *find_source_const(const si_manager_t *manager, uint32_t source_id) {
    uint32_t i;
    if (manager == NULL) {
        return NULL;
    }
    for (i = 0; i < manager->count; ++i) {
        if (manager->sources[i].registered && (manager->sources[i].source_id == source_id)) {
            return &manager->sources[i];
        }
    }
    return NULL;
}

static void enter_state(si_source_t *source, si_state_t state, uint64_t now_us) {
    if (source->state != state) {
        source->state = state;
        source->state_since_us = now_us;
        source->accept_streak = 0u;
    }
}

static bool sustained(const si_manager_t *manager, const si_source_t *source, uint64_t now_us) {
    if (source->first_reject_us == 0u) {
        return false;
    }
    return (now_us >= source->first_reject_us) &&
           ((now_us - source->first_reject_us) <= manager->config.isolate_window_us);
}

si_status_t si_init(si_manager_t *manager, const si_config_t *config) {
    if ((manager == NULL) || (config == NULL)) {
        return SI_ERR_ARGUMENT;
    }
    if ((config->suspect_after_rejects == 0u) ||
        (config->isolate_after_rejects < config->suspect_after_rejects) ||
        (config->probation_after_accepts == 0u) || !(config->timeout_us > 0u)) {
        return SI_ERR_ARGUMENT;
    }
    memset(manager, 0, sizeof(*manager));
    manager->config = *config;
    return SI_OK;
}

si_status_t si_register(si_manager_t *manager, uint32_t source_id, bool critical) {
    si_source_t *existing;
    if (manager == NULL) {
        return SI_ERR_ARGUMENT;
    }
    existing = find_source(manager, source_id);
    if (existing != NULL) {
        existing->critical = critical;
        return SI_OK;
    }
    if (manager->count >= SI_MAX_SOURCES) {
        return SI_ERR_FULL;
    }
    si_source_t *source = &manager->sources[manager->count++];
    memset(source, 0, sizeof(*source));
    source->source_id = source_id;
    source->timeout_us = manager->config.timeout_us;
    source->registered = true;
    source->critical = critical;
    source->state = SI_SOURCE_OK;
    source->soft_isolation_allowed = true;
    return SI_OK;
}

si_status_t si_set_source_timeout(si_manager_t *manager, uint32_t source_id, uint64_t timeout_us) {
    if (manager == NULL || timeout_us == 0u)
        return SI_ERR_ARGUMENT;
    si_source_t *source = find_source(manager, source_id);
    if (source == NULL)
        return SI_ERR_UNKNOWN_SOURCE;
    source->timeout_us = timeout_us;
    return SI_OK;
}

#if defined(FLIGHT_M3_COST_PROBE)
/* TEMPORARY bench diagnostic: which path isolated a source.
 * [0] soft reject [1] device fault [2] shadow inconsistent
 * [3] tick timeout [4] probation shadow gap timeout */
volatile int32_t si_iso_reason[8];
#endif

si_status_t si_set_soft_isolation_allowed(si_manager_t *manager, uint32_t source_id,
                                         bool allowed) {
    si_source_t *source;
    if (manager == NULL) {
        return SI_ERR_ARGUMENT;
    }
    source = find_source(manager, source_id);
    if (source == NULL) {
        return SI_ERR_UNKNOWN_SOURCE;
    }
    source->soft_isolation_allowed = allowed;
    return SI_OK;
}

si_status_t si_report(si_manager_t *manager, uint32_t source_id, si_evidence_t evidence,
                      uint64_t now_us) {
    si_source_t *source;
    if (manager == NULL) {
        return SI_ERR_ARGUMENT;
    }
    source = find_source(manager, source_id);
    if (source == NULL) {
        return SI_ERR_UNKNOWN_SOURCE;
    }

    switch (evidence) {
    case SI_EVIDENCE_SAMPLE_RECEIVED:
        if (now_us > source->last_received_us)
            source->last_received_us = now_us;
        break;

    case SI_EVIDENCE_SAMPLE_REJECTED:
        /* A single gated observation must never isolate a source. */
        source->accept_streak = 0u;
        if (source->reject_streak == 0u) {
            source->first_reject_us = now_us;
        }
        ++source->reject_streak;

        if (source->state == SI_SOURCE_ISOLATED) {
            /* Already isolated: keep counting, do not re-enter. */
            break;
        }
        if ((source->reject_streak >= manager->config.isolate_after_rejects) &&
            sustained(manager, source, now_us)) {
            if (!source->soft_isolation_allowed) {
                /* Continuously received aiding source: degrade, do not exclude
                 * it. Per-sample NIS gating still rejects inconsistent data and
                 * device faults / no-data timeouts still isolate. */
                source->reject_streak = 0u;
                source->first_reject_us = 0u;
                source->recovery_degraded = true;
                if (source->state != SI_SOURCE_SUSPECT)
                    enter_state(source, SI_SOURCE_SUSPECT, now_us);
            } else {
#if defined(FLIGHT_M3_COST_PROBE)
                ++si_iso_reason[0];
#endif
                enter_state(source, SI_SOURCE_ISOLATED, now_us);
                ++source->isolation_count;
            }
        } else if ((source->reject_streak >= manager->config.suspect_after_rejects) &&
                   (source->state == SI_SOURCE_OK)) {
            enter_state(source, SI_SOURCE_SUSPECT, now_us);
        }
        break;

    case SI_EVIDENCE_SAMPLE_ACCEPTED:
        /* PROBATION is a degraded-but-usable recovery state: an accepted sample
         * is liveness evidence, otherwise the no-evidence timeout isolates a
         * source that is already producing good data. Promotion still needs the
         * configured accepted-sample streak and dwell. */
        if(source->state!=SI_SOURCE_ISOLATED)
            source->last_valid_us = now_us;
        if (source->state == SI_SOURCE_PROBATION) {
            source->reject_streak = 0u;
            source->first_reject_us = 0u;
            ++source->accept_streak;
            if(source->accept_streak>=manager->config.probation_after_accepts &&
               now_us-source->state_since_us>=manager->config.probation_min_us) {
                enter_state(source,SI_SOURCE_SUSPECT,now_us);
                source->accept_streak=0u;
                source->recovery_degraded=true;
            }
            break;
        }
        if (source->state == SI_SOURCE_SUSPECT) {
            if(source->recovery_degraded) {
                ++source->accept_streak;
                if(source->accept_streak<manager->config.probation_after_accepts ||
                   now_us-source->state_since_us<manager->config.probation_min_us) break;
                source->recovery_degraded=false;
            }
            source->reject_streak = 0u;
            source->first_reject_us = 0u;
            enter_state(source, SI_SOURCE_OK, now_us);
            break;
        }
        if ((source->state == SI_SOURCE_PROBATION) || (source->state == SI_SOURCE_ISOLATED)) {
            /* This proves reception/transport only, not recovery consistency. */
            break;
        }
        source->reject_streak = 0u;
        source->first_reject_us = 0u;
        break;

    case SI_EVIDENCE_DEVICE_FAULT:
        /* Hard fault: isolate immediately, no streak needed. */
        source->device_fault = true;
        source->recovery_degraded=false;
        if (source->state != SI_SOURCE_ISOLATED) {
            ++source->isolation_count;
        }
#if defined(FLIGHT_M3_COST_PROBE)
        ++si_iso_reason[1];
#endif
        enter_state(source, SI_SOURCE_ISOLATED, now_us);
        break;

    case SI_EVIDENCE_RECEPTION_RESTORED:
        /* Data is flowing again after a no-data isolation. This proves
         * reception, not consistency: hand the source to PROBATION so it is
         * usable at degraded trust instead of excluding valid measurements.
         * Promotion to OK still needs the accepted streak; a hard device fault
         * is not cleared here. */
        if (source->state == SI_SOURCE_ISOLATED && !source->device_fault) {
            enter_state(source, SI_SOURCE_PROBATION, now_us);
        }
        break;

    case SI_EVIDENCE_RECOVERED:
        source->device_fault = false;
        /* Health is a prerequisite for probation, not a promotion. */
        if (source->state == SI_SOURCE_ISOLATED) {
            enter_state(source, SI_SOURCE_PROBATION, now_us);
        }
        break;

    default:
        return SI_ERR_ARGUMENT;
    }
    return SI_OK;
}

si_status_t si_report_shadow(si_manager_t *manager,uint32_t id,bool consistent,
                              uint32_t sequence,uint64_t now_us) {
    si_source_t *source;
    if(!manager || !sequence) return SI_ERR_ARGUMENT;
    source=find_source(manager,id);
    if(!source) return SI_ERR_UNKNOWN_SOURCE;
    if(source->device_fault || (source->state!=SI_SOURCE_ISOLATED && source->state!=SI_SOURCE_PROBATION))
        return SI_ERR_ARGUMENT;
    if((source->last_shadow_sequence && (sequence==source->last_shadow_sequence ||
          (uint32_t)(sequence-source->last_shadow_sequence)>=0x80000000u)) ||
       now_us<source->last_shadow_time_us) return SI_ERR_ARGUMENT;
    if(source->last_shadow_time_us && now_us-source->last_shadow_time_us>source->timeout_us &&
       source->state==SI_SOURCE_PROBATION) {
#if defined(FLIGHT_M3_COST_PROBE)
        ++si_iso_reason[4];
#endif
        ++source->isolation_count; enter_state(source,SI_SOURCE_ISOLATED,now_us);
    }
    source->last_shadow_sequence=sequence; source->last_shadow_time_us=now_us;
    if(!consistent) {
        source->accept_streak=0;
        if(source->state==SI_SOURCE_PROBATION) {
#if defined(FLIGHT_M3_COST_PROBE)
            ++si_iso_reason[2];
#endif
            ++source->isolation_count; enter_state(source,SI_SOURCE_ISOLATED,now_us);
        }
        return SI_OK;
    }
    if(source->state==SI_SOURCE_ISOLATED) enter_state(source,SI_SOURCE_PROBATION,now_us);
    source->last_valid_us=now_us; source->reject_streak=0; source->first_reject_us=0;
    ++source->accept_streak;
    if(source->accept_streak>=manager->config.probation_after_accepts &&
       now_us-source->state_since_us>=manager->config.probation_min_us) {
        enter_state(source,SI_SOURCE_SUSPECT,now_us); source->accept_streak=0;
        source->recovery_degraded=true;
    }
    return SI_OK;
}

si_status_t si_tick(si_manager_t *manager, uint64_t now_us) {
    uint32_t i;
    if (manager == NULL) {
        return SI_ERR_ARGUMENT;
    }
    for (i = 0; i < manager->count; ++i) {
        si_source_t *source = &manager->sources[i];
        if (!source->registered) {
            continue;
        }
        /* Admitted observations establish liveness even if innovations fail
         * the estimation gate. Sources without a separate reception report
         * retain the accepted-sample timeout behavior. */
        uint64_t reference = source->last_received_us ? source->last_received_us
                                                     : source->last_valid_us;
        if(source->state==SI_SOURCE_PROBATION && source->state_since_us>reference)
            reference=source->state_since_us;
        if ((reference != 0u) && (now_us > reference) &&
            ((now_us - reference) > source->timeout_us)) {
            if (source->state != SI_SOURCE_ISOLATED) {
                ++source->isolation_count;
            }
#if defined(FLIGHT_M3_COST_PROBE)
            ++si_iso_reason[3];
#endif
            enter_state(source, SI_SOURCE_ISOLATED, now_us);
            continue;
        }
        /* A probation that produces nothing for the timeout window falls back
         * to isolation: recovery needs continuous evidence. */
        if ((source->state == SI_SOURCE_PROBATION) && (now_us > source->state_since_us) &&
            ((now_us - source->state_since_us) > source->timeout_us) &&
            (source->accept_streak == 0u)) {
            enter_state(source, SI_SOURCE_ISOLATED, now_us);
        }
    }
    return SI_OK;
}

si_policy_t si_policy(const si_manager_t *manager, uint32_t source_id) {
    const si_source_t *source = find_source_const(manager, source_id);
    if (source == NULL) {
        return SI_POLICY_REJECT;
    }
    switch (source->state) {
    case SI_SOURCE_OK:
        return SI_POLICY_USABLE;
    case SI_SOURCE_SUSPECT:
        return SI_POLICY_DEGRADED;
    case SI_SOURCE_PROBATION:
        /* Recovery probation is usable at degraded trust: the caller keeps NIS
         * gating and inflated recovery noise, and promotion to OK still needs
         * the accepted streak. Hard isolation remains fail-closed. */
        return SI_POLICY_DEGRADED;
    case SI_SOURCE_ISOLATED:
    default:
        return SI_POLICY_REJECT;
    }
}

si_state_t si_state(const si_manager_t *manager, uint32_t source_id) {
    const si_source_t *source = find_source_const(manager, source_id);
    return (source == NULL) ? SI_SOURCE_ISOLATED : source->state;
}

bool si_has_redundancy(const si_manager_t *manager, uint32_t source_id) {
    const si_source_t *source = find_source_const(manager, source_id);
    uint32_t i;
    uint32_t instances = 0u;
    if ((manager == NULL) || (source == NULL)) {
        return false;
    }
    /* Redundancy is counted over registered instances of the same source id;
     * the QUAD_X4 baseline has one ADIS16505, one BMP585 and one BMM350. */
    for (i = 0; i < manager->count; ++i) {
        if (manager->sources[i].registered && (manager->sources[i].source_id == source_id)) {
            ++instances;
        }
    }
    return instances > 1u;
}

si_status_t si_report_m2_result(si_manager_t *manager, uint32_t source_id, si_m2_result_t result,
                                uint64_t now_us) {
    if (manager == NULL) {
        return SI_ERR_ARGUMENT;
    }
    switch (result) {
    case SI_M2_OK:
        return si_report(manager, source_id, SI_EVIDENCE_SAMPLE_ACCEPTED, now_us);
    case SI_M2_CHECKSUM:
    case SI_M2_LENGTH:
        /* A corrupted burst is a device/bus fact, not a filtering outlier. */
        return si_report(manager, source_id, SI_EVIDENCE_DEVICE_FAULT, now_us);
    case SI_M2_RANGE:
    case SI_M2_STALE:
        return si_report(manager, source_id, SI_EVIDENCE_SAMPLE_REJECTED, now_us);
    case SI_M2_NOT_CONFIGURED:
        return SI_OK; /* configuration problem, not a sensor-health fact */
    default:
        return SI_ERR_ARGUMENT;
    }
}

bool si_critical_usable(const si_manager_t *manager) {
    uint32_t i;
    if (manager == NULL) {
        return false;
    }
    for (i = 0; i < manager->count; ++i) {
        if (manager->sources[i].registered && manager->sources[i].critical &&
            (si_policy(manager, manager->sources[i].source_id) != SI_POLICY_USABLE)) {
            return false;
        }
    }
    return true;
}
