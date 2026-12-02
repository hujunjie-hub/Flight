#include "source_health/sensor_integrity.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const si_config_t config = {3, 10, 20, 2000000, 200000, 2000000};
    si_manager_t manager;
    assert(si_init(&manager, &config) == SI_OK);
    assert(si_register(&manager, 2, false) == SI_OK);
    assert(si_register(&manager, 4, false) == SI_OK);
    assert(si_set_source_timeout(&manager, 4, 250000) == SI_OK);

    assert(si_report(&manager, 2, SI_EVIDENCE_SAMPLE_ACCEPTED, 1000000) == SI_OK);
    assert(si_report(&manager, 4, SI_EVIDENCE_SAMPLE_ACCEPTED, 1000000) == SI_OK);
    assert(si_tick(&manager, 1249999) == SI_OK);
    assert(si_state(&manager, 2) == SI_SOURCE_ISOLATED);
    assert(si_state(&manager, 4) == SI_SOURCE_OK);
    assert(si_tick(&manager, 1250001) == SI_OK);
    assert(si_state(&manager, 4) == SI_SOURCE_ISOLATED);
    assert(si_report(&manager, 4, SI_EVIDENCE_RECEPTION_RESTORED, 1250500) == SI_OK);
    assert(si_state(&manager, 4) == SI_SOURCE_PROBATION);
    assert(si_policy(&manager, 4) == SI_POLICY_DEGRADED);
    assert(si_report(&manager, 4, SI_EVIDENCE_DEVICE_FAULT, 1250600) == SI_OK);
    assert(si_state(&manager, 4) == SI_SOURCE_ISOLATED);
    assert(si_report(&manager, 4, SI_EVIDENCE_RECEPTION_RESTORED, 1250700) == SI_OK);
    assert(si_state(&manager, 4) == SI_SOURCE_ISOLATED);

    assert(si_init(&manager, &config) == SI_OK);
    assert(si_register(&manager, 4, false) == SI_OK);
    assert(si_set_source_timeout(&manager, 4, 250000) == SI_OK);
    assert(si_set_soft_isolation_allowed(&manager, 4, false) == SI_OK);
    assert(si_report(&manager, 4, SI_EVIDENCE_SAMPLE_ACCEPTED, 1000000) == SI_OK);
    for (uint64_t time = 1100000; time <= 1400000; time += 100000) {
        assert(si_report(&manager, 4, SI_EVIDENCE_SAMPLE_RECEIVED, time) == SI_OK);
        assert(si_report(&manager, 4, SI_EVIDENCE_SAMPLE_REJECTED, time) == SI_OK);
        assert(si_tick(&manager, time) == SI_OK);
        assert(si_state(&manager, 4) != SI_SOURCE_ISOLATED);
    }
    assert(si_policy(&manager, 4) == SI_POLICY_DEGRADED);
    assert(si_report(&manager, 4, SI_EVIDENCE_SAMPLE_ACCEPTED, 1600000) == SI_OK);
    assert(si_tick(&manager, 1650000) == SI_OK);
    assert(si_state(&manager, 4) != SI_SOURCE_ISOLATED);
    assert(si_tick(&manager, 1650001) == SI_OK);
    assert(si_state(&manager, 4) == SI_SOURCE_ISOLATED);
    assert(si_report(&manager, 4, SI_EVIDENCE_DEVICE_FAULT, 1650100) == SI_OK);
    assert(si_report(&manager, 4, SI_EVIDENCE_SAMPLE_RECEIVED, 1650200) == SI_OK);
    assert(si_state(&manager, 4) == SI_SOURCE_ISOLATED);

    puts("Source-specific GNSS cadence, no-data detection and hard-fault isolation: PASS");
    return 0;
}
