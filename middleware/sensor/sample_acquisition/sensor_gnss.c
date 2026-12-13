#include "sample_acquisition/sensor_input.h"
#include "um982.h"
#include "unicore_ascii/unicore_ascii.h"
#include "systime.h"
#include "contract_checks/algorithm_checks.h"
#include <math.h>
#include <string.h>

/* RECTIME/PPS pairing budget. The UTC epoch log is emitted by the receiver
 * after its declared Output Delay; the PPS edge that belongs to it must
 * already be submitted to the Time Service by then. Keep the age bound well
 * below one second (a one-second-old edge is the next epoch, not a pair) and
 * large enough for the declared output delay plus the 2 ms capture drain. */
#define GNSS_RECTIME_MAX_EDGE_AGE_US 200000u
#define GNSS_RECTIME_MAX_OUTPUT_DELAY_MS 150u
#define GNSS_RECTIME_DELAY_HEADROOM_US 10000u
/* mapping_reference_time freshness for BESTNAV: the UTC mapping must have been
 * anchored by an accepted RECTIME recently. */
#define GNSS_REFERENCE_MAX_AGE_US 2500000u

/* Default GNSS sample contract. 'stale_age_us' is the M2 admission TTL for the
 * mapped measurement epoch and must match the ContractHeader expiry budget. */
const sensor_gnss_config_t sensor_gnss_default_config = {
    100.0, 100000.0, 10000.0, GNSS_EVENT_VALIDITY_US};

typedef struct
{
    uint64_t mono_us;       /* mapped FCU monotonic epoch */
    uint32_t mapping_epoch; /* mapping used; 0 when unavailable */
    uint64_t uncertainty_ns;
    uint8_t mapping_state;  /* ClockMappingState at admission; never relabelled */
} GnssTimeMap;

#if defined(FLIGHT_M3_COST_PROBE)
volatile uint32_t gnss_time_probe[4]; /* over-bound, max bound ns, max reference age ms, last bound ns */
volatile uint32_t gnss_rectime_probe[3]; /* accepted, receiver no solution, max accepted gap ms */
#endif

static Status gnss_time_map_from_status(const ClockDomainMappingStatus *status, uint64_t source_time_ns,
                               GnssTimeMap *out)
{
    if ((status == NULL) || (out == NULL))
    {
        return SENSOR_ERR_ARGUMENT;
    }
    if (status->mapping_state != CLOCK_MAPPING_LOCKED &&
        status->mapping_state != CLOCK_MAPPING_HOLDOVER &&
        status->mapping_state != CLOCK_MAPPING_DEGRADED)
    {
        return SENSOR_ERR_NOT_CONFIGURED;
    }
    if (status->mapping_epoch == 0u)
    {
        return SENSOR_ERR_NOT_CONFIGURED;
    }
    /* F2 observation-delivery bound (spec 05 section 8.2: thresholds are per
     * use). A DEGRADED mapping may deliver aiding observations while its
     * conservative bound stays <= 1 ms, but it is never relabelled LOCKED: the
     * caller records map.mapping_state unchanged and carries the uncertainty
     * in header.event_time_uncertainty_us. Anything above the delivery bound
     * is rejected as out of range so the caller can attribute the failure. */
    if (status->uncertainty_ns > GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS)
    {
        return SENSOR_ERR_RANGE;
    }

    const int64_t delta_ns = (int64_t)source_time_ns - (int64_t)status->anchor_source_time_ns;
    const double scaled_us =
        (double)delta_ns * 1.0e-3 * (1.0 + ((double)status->source_rate_error_ppb * 1.0e-9));
    const double mono = (double)status->anchor_local_time_us + scaled_us;
    if (!(mono >= 0.0) || !isfinite(mono))
    {
        return SENSOR_ERR_RANGE;
    }

    out->mono_us = (uint64_t)(mono + 0.5);
    out->mapping_epoch = status->mapping_epoch;
    out->uncertainty_ns = status->uncertainty_ns;
    out->mapping_state = status->mapping_state;
    return SENSOR_OK;
}

static Status gnss_time_map_source(uint32_t source_clock_domain_id, uint64_t source_time_ns,
                          GnssTimeMap *out)
{
    ClockDomainMappingStatus status;
    memset(&status, 0, sizeof(status));
    if (time_get_mapping_status(source_clock_domain_id, &status) != 0)
    {
        return SENSOR_ERR_NOT_CONFIGURED;
    }
    {
        ClockInstant now;
        if (clock_read(&now) != STATUS_OK || status.local_time_epoch != now.time_epoch ||
            status.valid_until_local_us <= now.monotonic_us)
        {
            return SENSOR_ERR_NOT_CONFIGURED;
        }
#if defined(FLIGHT_M3_COST_PROBE)
        if (status.uncertainty_ns > GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS)
        {
            const uint64_t age_ms = now.monotonic_us >= status.last_sync_local_us ?
                (now.monotonic_us - status.last_sync_local_us) / 1000u : 0u;
            const uint32_t bound = status.uncertainty_ns > UINT32_MAX ?
                UINT32_MAX : (uint32_t)status.uncertainty_ns;
            ++gnss_time_probe[0];
            if (bound > gnss_time_probe[1]) gnss_time_probe[1] = bound;
            if (age_ms > gnss_time_probe[2]) gnss_time_probe[2] =
                age_ms > UINT32_MAX ? UINT32_MAX : (uint32_t)age_ms;
            gnss_time_probe[3] = bound;
        }
#endif
    }
    return gnss_time_map_from_status(&status, source_time_ns, out);
}

static UnicoreAsciiParser gnss_parser;
static UnicoreAsciiMessage gnss_message;
static sensor_gnss_state_t gnss_state;
static sensor_context_t gnss_context;
static uint64_t last_receiver_time, mapping_reference_time;
static int64_t gps_to_utc_ns;
static uint32_t gnss_unmapped, gnss_rejected;
static uint32_t gnss_stream_gaps, gnss_budget_exhausted, gnss_requests_queued;
static uint32_t gnss_future_clamped; /* mapped observation time beyond arrival */
static uint32_t gnss_rx_overwritten, gnss_rx_errors;
static uint32_t gnss_submitted, gnss_late_pvt, gnss_max_mapped_age_us;
#if defined(FLIGHT_M3_COST_PROBE)
/* Maximum GNSS poll interval, and the age, poll interval and parse/dispatch
 * time at the last late epoch. All times are local microseconds. */
volatile uint32_t gnss_deadline_probe[4];
static uint64_t gnss_last_poll_us;
static uint32_t gnss_poll_interval_us;
#endif
static int32_t last_receiver_clock_offset_ns;
static uint64_t last_bestnav_arrival, last_rectime_arrival;
static bool gnss_pps_configuration_valid;
static rt_size_t log_request_offset;
static uint64_t next_log_request;
/* Diagnostics only: one counter per rejected admission condition. The total
 * gnss_unmapped counter stays authoritative for the log/GCS schema; these
 * per-condition counters make "which gate blocked the frame" a board-visible
 * fact instead of an inference. Admission behaviour is unchanged by them. */
#define SENSOR_GNSS_UNMAPPED_REASON_COUNT 10u
enum {
    SENSOR_GNSS_RECTIME_PPS = 0,     /* PPS config/edge/epoch unavailable */
    SENSOR_GNSS_RECTIME_EDGE_AGE,    /* edge age or output-delay budget */
    SENSOR_GNSS_RECTIME_TRANSPORT,   /* tick->monotonic conversion failed */
    SENSOR_GNSS_RECTIME_ACCURACY,    /* receiver accuracy over UTC LOCK bound */
    SENSOR_GNSS_RECTIME_SUBMIT,      /* Time Service rejected the epoch */
    SENSOR_GNSS_BESTNAV_REFERENCE,   /* no/stale mapping reference or PPS config */
    SENSOR_GNSS_BESTNAV_REPLAY,      /* non-increasing receiver epoch */
    SENSOR_GNSS_BESTNAV_MAPPING,     /* mapping unavailable/expired/epoch mismatch */
    SENSOR_GNSS_BESTNAV_UNCERTAINTY, /* mapping uncertainty over delivery bound */
    SENSOR_GNSS_BESTNAV_CLOCK        /* clock_read failed */
};
static uint32_t gnss_unmapped_reason[SENSOR_GNSS_UNMAPPED_REASON_COUNT];
static uint16_t last_rectime_output_delay_ms;
static uint64_t last_rectime_age_us;
static uint8_t last_bestnav_mapping_state;
static uint64_t last_bestnav_uncertainty_ns;

/* Admission helper shared by the RECTIME guard and the Host pairing
 * regression: the submitted PPS edge must belong to this second and the
 * receiver's declared output delay must fit the observed arrival age. */
bool sensor_gnss_rectime_pairing_ok(uint64_t now, uint64_t pps_mono_us, bool have_pps,
                                    uint16_t output_delay_ms)
{
    if (!have_pps || now < pps_mono_us) {
        return false;
    }
    const uint64_t age_us = now - pps_mono_us;
    return age_us <= GNSS_RECTIME_MAX_EDGE_AGE_US &&
           output_delay_ms <= GNSS_RECTIME_MAX_OUTPUT_DELAY_MS &&
           age_us + GNSS_RECTIME_DELAY_HEADROOM_US >= (uint64_t)output_delay_ms * 1000u;
}

/* Unicore ASCII requires the output port token; the board workbook labels the
 * module-side pins as TX2/RX2 but the physical port number must be proven on
 * the target, so the request cycles the candidates until logs are parsed. */
static const char *const gnss_log_ports[] = {"COM1", "COM2", "COM3"};
#define GNSS_LOG_PORT_COUNT (sizeof(gnss_log_ports) / sizeof(gnss_log_ports[0]))
static unsigned gnss_log_port_index;
static rt_device_t gnss;
#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_SIM_LINK)
static uint8_t rtcm_pending[1029];
static size_t rtcm_offset, rtcm_length;
static bool rtcm_copying;
static unsigned rtcm_sent, rtcm_dropped;

void sensor_gnss_queue_rtcm(const uint8_t *data, size_t length)
{
  rt_base_t level = rt_hw_interrupt_disable();
  if (rtcm_copying || rtcm_length != 0u || !data || length == 0u ||
      length > sizeof(rtcm_pending)) {
    ++rtcm_dropped;
    rt_hw_interrupt_enable(level);
    return;
  }
  rtcm_copying = true;
  rt_hw_interrupt_enable(level);
  memcpy(rtcm_pending, data, length);
  level = rt_hw_interrupt_disable();
  rtcm_offset = 0u;
  rtcm_length = length;
  rtcm_copying = false;
  rt_hw_interrupt_enable(level);
}
#endif
static GnssSample latest_fix;
static double latest_altitude_msl_m;
#ifdef FLIGHT_LOGGER_ENABLE
static GnssLogStatus log_status;

void sensor_gnss_log_status(GnssLogStatus *out)
{
    rt_base_t level = rt_hw_interrupt_disable();
    *out = log_status;
    out->unmapped = gnss_unmapped;
    out->rejected = gnss_rejected;
    rt_hw_interrupt_enable(level);
}
#endif

bool sensor_gnss_latest(uint64_t now, GnssSample *sample, double *altitude_msl_m)
{
    /* Display age is independent of the estimator's tighter admission TTL. */
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint64_t measured = latest_fix.header.timestamp_sample_us;
    const bool current = latest_fix.header.sequence && now >= measured &&
        now - measured < 500000u;
    if (current) {
        *sample = latest_fix;
        *altitude_msl_m = latest_altitude_msl_m;
    }
    rt_hw_interrupt_enable(level);
    return current;
}

Status sensor_gnss_stop(void)
{
    rt_device_t device = gnss;
    gnss = RT_NULL;
    memset(&gnss_parser, 0, sizeof(gnss_parser));
    log_request_offset = 0u;
    next_log_request = 0u;
    gnss_pps_configuration_valid = false;
    mapping_reference_time = 0u;
    last_bestnav_arrival = last_rectime_arrival = 0u;
    const rt_base_t level = rt_hw_interrupt_disable();
    latest_fix.header.sequence = 0u;
#ifdef FLIGHT_LOGGER_ENABLE
    memset(&log_status, 0, sizeof(log_status));
#endif
#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_SIM_LINK)
    rtcm_offset = rtcm_length = 0u;
    rtcm_copying = false;
#endif
    rt_hw_interrupt_enable(level);
    if (!device)
        return STATUS_OK;
    const rt_err_t result = rt_device_close(device);
    return result == RT_EOK || result == -RT_ENOSYS ? STATUS_OK : STATUS_NOT_READY;
}

static void process_gnss_log(const UnicoreAsciiMessage *m, uint64_t now, SensorMeasurementSink submit_measurement) {
  if(m->kind==UNICORE_ASCII_PPS_CONFIGURATION) {
    gnss_pps_configuration_valid=m->pps_configuration_valid;
    if(!gnss_pps_configuration_valid) mapping_reference_time=0;
    return;
  }
  if(m->kind==UNICORE_ASCII_RECTIME) {
    last_rectime_arrival = now;
    last_rectime_output_delay_ms = m->output_delay_ms;
    PpsCaptureEvent pps; uint64_t mono;
    GnssTimeObservation observation;
    if(!gnss_pps_configuration_valid || time_get_latest_pps(&pps)) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_RECTIME_PPS]; return;
    }
    if(clock_ticks_to_mono_us(pps.capture_tick64,pps.time_epoch,&mono)) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_RECTIME_TRANSPORT]; return;
    }
    last_rectime_age_us = now>=mono ? now-mono : 0u;
    if(!sensor_gnss_rectime_pairing_ok(now,mono,true,m->output_delay_ms)) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_RECTIME_EDGE_AGE]; return;
    }
    memset(&observation,0,sizeof(observation));
    observation.utc_time_ns=m->utc_time_ns; observation.paired_pps_tick64=pps.capture_tick64;
    observation.pps_edge_sequence=pps.edge_sequence; observation.time_epoch=pps.time_epoch;
    observation.receiver_accuracy_ns=m->receiver_accuracy_ns;
    observation.time_scale=TIME_SCALE_UTC;
    observation.validity_flags=GNSS_TIME_UTC_VALID|GNSS_TIME_PPS_PAIRED;
    /* F2: never fix a low-quality receiver epoch as the UTC anchor. The
     * receiver's own accuracy already exceeds the UTC LOCKED bound, so the
     * resulting mapping can only be DEGRADED and would permanently poison
     * every later observation (the 2026-11-28 bench fixed a 2.55 ms epoch at
     * 20.7 s and lost all following RECTIMEs). Refuse the anchor and wait for
     * a qualified epoch; the previous mapping keeps serving the 50 ms
     * delivery window and the 2.5 s reference gate. */
    if(m->receiver_accuracy_ns>TIME_UTC_LOCK_UNCERTAINTY_NS) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_RECTIME_ACCURACY]; return;
    }
    if(time_submit_gnss_time(&observation)) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_RECTIME_SUBMIT]; return;
    }
#if defined(FLIGHT_M3_COST_PROBE)
    ++gnss_rectime_probe[0];
    if (mapping_reference_time != 0u && now >= mapping_reference_time) {
      const uint64_t gap_ms = (now - mapping_reference_time) / 1000u;
      if (gap_ms > gnss_rectime_probe[2]) {
        gnss_rectime_probe[2] = gap_ms > UINT32_MAX ? UINT32_MAX : (uint32_t)gap_ms;
      }
    }
#endif
    last_receiver_clock_offset_ns=m->receiver_clock_offset_ns;
    gps_to_utc_ns=(int64_t)m->utc_time_ns-(int64_t)m->gps_time_ns;
    mapping_reference_time=now; return;
  }
  if(m->kind==UNICORE_ASCII_BESTNAV) {
    last_bestnav_arrival = now;
    SensorMeasurement measurement; GnssTimeMap map; ClockInstant clock;
    const UnicorePvt *decoded = &m->pvt;
#ifdef FLIGHT_LOGGER_ENABLE
    rt_base_t level = rt_hw_interrupt_disable();
    log_status.arrival_us = now;
    log_status.flags = decoded->valid_flags;
    log_status.fix_type = decoded->fix_type;
    log_status.satellites = decoded->satellites;
    rt_hw_interrupt_enable(level);
#endif
    /* Receiver status is for display only. The estimator still requires
     * the timestamp mapping and validated observations below. */
    const rt_base_t fix_level = rt_hw_interrupt_disable();
    latest_fix.header.sequence = 1;
    latest_fix.header.timestamp_sample_us = now;
    latest_fix.latitude_deg = decoded->latitude_deg;
    latest_fix.longitude_deg = decoded->longitude_deg;
    latest_fix.altitude_m = (float)decoded->altitude_m;
    latest_altitude_msl_m = decoded->altitude_msl_m;
    latest_fix.fix_type = decoded->fix_type;
    latest_fix.satellite_count = decoded->satellites;
    latest_fix.quality_flags =
      (decoded->valid_flags & UNICORE_PVT_POSITION_VALID ? GNSS_Q_POSITION_VALID : 0u) |
      (decoded->valid_flags & UNICORE_PVT_VELOCITY_VALID ? GNSS_Q_VELOCITY_VALID : 0u);
    memcpy(latest_fix.velocity_ned_mps, decoded->velocity_ned_mps, sizeof(latest_fix.velocity_ned_mps));
    rt_hw_interrupt_enable(fix_level);
    if(!gnss_pps_configuration_valid || !mapping_reference_time ||
       now-mapping_reference_time>GNSS_REFERENCE_MAX_AGE_US) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_REFERENCE]; return;
    }
    if(m->gps_time_ns<=last_receiver_time) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_REPLAY]; return;
    }
    {
      const Status map_status=gnss_time_map_source(CLOCK_DOMAIN_UTC_POSIX,
          (uint64_t)((int64_t)m->gps_time_ns+gps_to_utc_ns),&map);
      if(map_status) {
        ++gnss_unmapped;
        ++gnss_unmapped_reason[map_status==SENSOR_ERR_RANGE
                                   ? SENSOR_GNSS_BESTNAV_UNCERTAINTY
                                   : SENSOR_GNSS_BESTNAV_MAPPING];
        return;
      }
    }
    last_bestnav_uncertainty_ns=map.uncertainty_ns;
    last_bestnav_mapping_state=map.mapping_state;
    /* A mapped observation time can never be in the future: a receiver epoch
     * that maps beyond the arrival instant would make M3 queue a batch whose
     * replay target does not exist yet, stalling every subsequent observation
     * until the job deadline expires. Clamp to the arrival time; the mapping
     * uncertainty still bounds the timestamp error and no data is discarded. */
    if (map.mono_us > now) {
      ++gnss_future_clamped;
      map.mono_us = now;
    }
    if(clock_read(&clock)) {
      ++gnss_unmapped; ++gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_CLOCK]; return;
    }
    if(now>=map.mono_us) {
      const uint64_t age=now-map.mono_us;
      if(age>gnss_max_mapped_age_us)
        gnss_max_mapped_age_us=age>UINT32_MAX ? UINT32_MAX : (uint32_t)age;
      if(age>sensor_gnss_default_config.stale_age_us) {
        ++gnss_late_pvt;
#if defined(FLIGHT_M3_COST_PROBE)
        gnss_deadline_probe[1] = age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
        gnss_deadline_probe[2] = gnss_poll_interval_us;
        const uint64_t dispatch_us = now >= gnss_last_poll_us ? now - gnss_last_poll_us : 0u;
        gnss_deadline_probe[3] = dispatch_us > UINT32_MAX ? UINT32_MAX : (uint32_t)dispatch_us;
#endif
      }
    }
    sensor_gnss_pvt_t pvt = {
      .latitude_deg = decoded->latitude_deg,
      .longitude_deg = decoded->longitude_deg,
      .altitude_m = decoded->altitude_m,
      .fix_type = decoded->fix_type,
      .satellites = decoded->satellites,
      .valid_flags =
          ((decoded->valid_flags & UNICORE_PVT_POSITION_VALID) ? SENSOR_GNSS_PVT_POSITION_VALID : 0u) |
          ((decoded->valid_flags & UNICORE_PVT_VELOCITY_VALID) ? SENSOR_GNSS_PVT_VELOCITY_VALID : 0u) |
          ((decoded->valid_flags & UNICORE_PVT_POSITION_COV_VALID) ? SENSOR_GNSS_PVT_POSITION_COV_VALID : 0u) |
          ((decoded->valid_flags & UNICORE_PVT_VELOCITY_COV_VALID) ? SENSOR_GNSS_PVT_VELOCITY_COV_VALID : 0u),
    };
    memcpy(pvt.velocity_ned_mps, decoded->velocity_ned_mps, sizeof(pvt.velocity_ned_mps));
    memcpy(pvt.position_variance_m2, decoded->position_variance_m2, sizeof(pvt.position_variance_m2));
    memcpy(pvt.velocity_variance_m2ps2, decoded->velocity_variance_m2ps2, sizeof(pvt.velocity_variance_m2ps2));
    gnss_context.boot_id=clock.boot_id; gnss_context.time_epoch=clock.time_epoch;
    gnss_context.profile_id=PRODUCT_PROFILE_ID; gnss_context.sensor_instance_id=4;
    memset(&measurement,0,sizeof(measurement));
    if(sensor_gnss_build_sample(&sensor_gnss_default_config,&gnss_context,&gnss_state,&pvt,map.mono_us,now,map.mapping_epoch,
                          &measurement.payload.gnss)) { gnss_rejected++; return; }
    measurement.payload.gnss.calibration_version=1;
    measurement.payload.gnss.header.source_clock_domain_id=CLOCK_DOMAIN_UTC_POSIX;
    measurement.payload.gnss.header.timestamp_flags|=TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
    measurement.payload.gnss.header.event_time_uncertainty_us=(uint32_t)((map.uncertainty_ns+999)/1000);
    measurement.header=measurement.payload.gnss.header; measurement.sensor_instance_id=4;
    measurement.measurement_kind=PRODUCT_MEASUREMENT_GNSS;
    if(submit_measurement(&measurement)) {
      gnss_rejected++;
    } else {
      gnss_submitted++;
      last_receiver_time=m->gps_time_ns;
    }
  }
}

static bool gnss_rx_discontinuity(void)
{
  uint32_t overwritten, errors;
  if (!um982_rx_losses(&overwritten, &errors) ||
      (overwritten == gnss_rx_overwritten && errors == gnss_rx_errors)) {
    return false;
  }
  gnss_rx_overwritten = overwritten;
  gnss_rx_errors = errors;
  gnss_parser.length = 0u;
  gnss_parser.collecting = 0u;
  gnss_pps_configuration_valid = false;
  mapping_reference_time = 0u;
  ++gnss_stream_gaps;
  return true;
}

void sensor_gnss_poll(uint64_t now, SensorMeasurementSink submit_measurement) {
  uint8_t bytes[256]; rt_ssize_t n; unsigned i;
#if defined(FLIGHT_M3_COST_PROBE)
  if (gnss_last_poll_us && now >= gnss_last_poll_us) {
    const uint64_t interval = now - gnss_last_poll_us;
    gnss_poll_interval_us = interval > UINT32_MAX ? UINT32_MAX : (uint32_t)interval;
    if (gnss_poll_interval_us > gnss_deadline_probe[0])
      gnss_deadline_probe[0] = gnss_poll_interval_us;
  }
  gnss_last_poll_us = now;
#endif
  if (!gnss) gnss = um982_open();
  if(gnss) {
    bool command_allowed = true;
#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_SIM_LINK)
    /* One owner serializes all UART writes. A partly written ASCII command
     * must finish before an RTCM frame starts. */
    const rt_base_t rtcm_level = rt_hw_interrupt_disable();
    const size_t pending = rtcm_length;
    rt_hw_interrupt_enable(rtcm_level);
    if (pending != 0u && log_request_offset == 0u && gnss_requests_queued != 0u) {
      const rt_ssize_t written = rt_device_write(gnss, 0, rtcm_pending + rtcm_offset,
                                                pending - rtcm_offset);
      if (written > 0) rtcm_offset += (size_t)written;
      if (rtcm_offset == pending) {
        const rt_base_t level = rt_hw_interrupt_disable();
        rtcm_length = 0u;
        ++rtcm_sent;
        rt_hw_interrupt_enable(level);
      } else {
        command_allowed = false;
      }
    }
#endif
    /* A queued command only confirms local TX. Retry volatile requests until
     * both CRC-checked native logs have been observed recently. */
    const bool logs_stale =
        (last_bestnav_arrival != 0u && now - last_bestnav_arrival > 5000000u) ||
        (last_rectime_arrival != 0u && now - last_rectime_arrival > 5000000u);
    const bool logs_missing = logs_stale || !last_bestnav_arrival || !last_rectime_arrival;
    if (logs_stale) {
      gnss_pps_configuration_valid = false;
      mapping_reference_time = 0u;
    }
    if (command_allowed && (log_request_offset != 0u ||
                           ((logs_missing || !gnss_pps_configuration_valid) &&
                            now >= next_log_request))) {
      const char *port = gnss_log_ports[gnss_log_port_index];
      if (um982_request_navigation_logs(gnss, port, &log_request_offset)) {
        ++gnss_requests_queued;
        gnss_log_port_index = (gnss_log_port_index + 1u) % GNSS_LOG_PORT_COUNT;
      }
      next_log_request = now + 5000000u;
    }
    (void)gnss_rx_discontinuity();
    /* At most 1024 bytes per wake; damaged streams cannot monopolize CPU. */
    for(i=0;i<4;++i) {
      unsigned j; n=rt_device_read(gnss,0,bytes,sizeof(bytes)); if(n<=0) break;
      if (gnss_rx_discontinuity()) continue;
      for(j=0;j<(unsigned)n;++j) {
        const int fed = unicore_ascii_feed(&gnss_parser,bytes[j],&gnss_message);
        if (fed == 1 || fed == 2) {
          uint64_t arrival=now; (void)clock_now_us(&arrival);
          if (fed == 1) process_gnss_log(&gnss_message, arrival, submit_measurement);
          else if (gnss_message.kind == UNICORE_ASCII_BESTNAV) last_bestnav_arrival = arrival;
          else if (gnss_message.kind == UNICORE_ASCII_RECTIME) {
            last_rectime_arrival = arrival;
#if defined(FLIGHT_M3_COST_PROBE)
            ++gnss_rectime_probe[1];
#endif
          }
        }
      }
    }
    if (i == 4u && n == (rt_ssize_t)sizeof(bytes)) ++gnss_budget_exhausted;
  }
}

void sensor_gnss_print_diagnostics(void) {
  rt_kprintf("GNSS frames=%u crc=%u malformed=%u overflow=%u unmapped=%u rejected=%u nosol=%u\n",
    gnss_parser.valid_frames,gnss_parser.crc_errors,gnss_parser.malformed_frames,
    gnss_parser.overflows,gnss_unmapped,gnss_rejected,gnss_parser.no_solution_frames);
  rt_kprintf("GNSS unmapped_reasons rectime_pps=%u rectime_age=%u rectime_transport=%u "
    "rectime_accuracy=%u rectime_submit=%u bestnav_ref=%u bestnav_replay=%u "
    "bestnav_mapping=%u bestnav_uncertainty=%u bestnav_clock=%u\n",
    gnss_unmapped_reason[SENSOR_GNSS_RECTIME_PPS],
    gnss_unmapped_reason[SENSOR_GNSS_RECTIME_EDGE_AGE],
    gnss_unmapped_reason[SENSOR_GNSS_RECTIME_TRANSPORT],
    gnss_unmapped_reason[SENSOR_GNSS_RECTIME_ACCURACY],
    gnss_unmapped_reason[SENSOR_GNSS_RECTIME_SUBMIT],
    gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_REFERENCE],
    gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_REPLAY],
    gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_MAPPING],
    gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_UNCERTAINTY],
    gnss_unmapped_reason[SENSOR_GNSS_BESTNAV_CLOCK]);
  rt_kprintf("GNSS rectime_age_us=%u output_delay_ms=%u bestnav_map_state=%u uncertainty_ns=%u\n",
    (unsigned)last_rectime_age_us,(unsigned)last_rectime_output_delay_ms,
    (unsigned)last_bestnav_mapping_state,(unsigned)last_bestnav_uncertainty_ns);
  rt_kprintf("GNSS stream_gaps=%u budget_full=%u log_requests=%u\n",
    gnss_stream_gaps, gnss_budget_exhausted, gnss_requests_queued);
  rt_kprintf("GNSS pps_verified=%u receiver_offset_ns=%d submitted=%u late=%u max_age_us=%u\n",
    (unsigned)gnss_pps_configuration_valid,last_receiver_clock_offset_ns,gnss_submitted,
    gnss_late_pvt,gnss_max_mapped_age_us);
#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_SIM_LINK)
  rt_kprintf("GNSS RTCM queued to UART=%u dropped=%u\n", rtcm_sent, rtcm_dropped);
#endif
}
