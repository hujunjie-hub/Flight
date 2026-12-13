#include "telemetry_link/telemetry_link.h"
#include "mavlink/mavlink_frame.h"
#include "mavlink/mavlink_rtcm.h"
#include "telemetry/data_radio/data_radio.h"
#include "telemetry/elrs/elrs.h"
#include <rtthread.h>
#include <string.h>
#if defined(FLIGHT_GCS_SIGNING_ENABLED) && defined(FLIGHT_LOGGER_ENABLE)
#include "mavlink/mavlink_log.h"
#endif

static uint32_t radio_rx, tx_dropped;
static uint8_t tx_sequence;
static uint8_t radio_active;
static uint8_t radio_released;
static uint8_t tx_queue_ready;
enum { TX_CAPACITY = 8, TX_FRAME_SIZE = 128 };
static struct rt_messagequeue tx_queue;
rt_align(RT_ALIGN_SIZE) static uint8_t tx_pool[RT_MQ_BUF_SIZE(TX_FRAME_SIZE, TX_CAPACITY)];
static uint8_t tx_frame[TX_FRAME_SIZE];
static unsigned tx_pending;

static Status open_radio(void);

static uint8_t rx_frame[280]; /* 10-byte header, 255-byte payload, CRC, signature */
static unsigned rx_length;
static uint32_t last_rx_tick;

#ifdef FLIGHT_GCS_SIGNING_ENABLED
static MavlinkSigning signing;
static TelemetrySigningClock signing_clock;
static uint8_t signing_pending[sizeof(rx_frame)];
static size_t signing_pending_size;
static rt_tick_t signing_pending_at;

bool telemetry_link_configure_signing(const MavlinkSigningCredential *credential,
                                     uint64_t rx_floor, MavlinkSigningStoreFloor store_floor,
                                     TelemetrySigningClock clock, void *context)
{
  if (radio_active || tx_queue_ready)
    return false;
  signing_clock = NULL;
  signing_pending_size = 0u;
  if (!clock) {
    mavlink_signing_close(&signing);
    return false;
  }
  if (!mavlink_signing_open(&signing, credential, rx_floor, store_floor, context))
    return false;
  signing_clock = clock;
  return true;
}
#endif

static uint16_t read_u16(const uint8_t *p)
{
  return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static void deliver(const uint8_t *frame, bool v2, TelemetryReceive receive, uint32_t session)
{
  /* MAVLink 2 can omit trailing zero bytes. */
  uint8_t payload[2 + MAVLINK_RTCM_CHUNK] = {0};
  memcpy(payload, frame + (v2 ? MAVLINK_V2_HEADER_SIZE : 6u), frame[1]);
  if (receive)
    receive(frame[v2 ? 7u : 5u], payload, frame[v2 ? 5u : 3u], frame[v2 ? 6u : 4u], session);
}

#ifdef FLIGHT_GCS_SIGNING_ENABLED
static void poll_signing_pending(TelemetryReceive receive, rt_tick_t now)
{
  if (!signing_pending_size)
    return;
  if (now - signing_pending_at >= rt_tick_from_millisecond(600u)) {
    signing_pending_size = 0u;
    return;
  }
  const MavlinkSigningResult result = mavlink_signing_verify(&signing, signing_pending,
      signing_pending_size, signing_clock(signing.context));
  if (result == MAVLINK_SIGNING_PENDING)
    return;
  signing_pending_size = 0u;
  if (result == MAVLINK_SIGNING_VERIFIED)
    deliver(signing_pending, true, receive, signing.credential.credential_epoch);
}
#endif

static void receive_byte(uint8_t byte, TelemetryReceive receive)
{
  if (!rx_length && byte != MAVLINK_V2_MAGIC && byte != 0xfeu) return;
  rx_frame[rx_length++] = byte;
  if (rx_length < 3) return;
  const bool v2 = rx_frame[0] == MAVLINK_V2_MAGIC;
  const unsigned header = v2 ? MAVLINK_V2_HEADER_SIZE : 6u;
  const unsigned length = rx_frame[1];
  const unsigned end = header + length;
  const bool signed_frame = v2 && (rx_frame[2] & 1u);
  const size_t wire_length = end + 2u + (signed_frame ? 13u : 0u);
  if (rx_length < wire_length) return;
  rx_length = 0;
  if (v2 && ((rx_frame[2] & ~1u) || rx_frame[8] || rx_frame[9])) return;
  const uint8_t system = rx_frame[v2 ? 5 : 3], component = rx_frame[v2 ? 6 : 4];
  if (!system || system == 1 || !component) return;
  const uint8_t id = rx_frame[v2 ? 7 : 5];
  unsigned extra, base, max;
  switch (id) {
    case PARAM_REQUEST_READ: extra = 214; base = max = 20; break;
    case PARAM_REQUEST_LIST: extra = 159; base = max = 2; break;
    case PARAM_SET: extra = 168; base = max = 23; break;
    case MISSION_REQUEST_LIST: extra = 132; base = 2; max = 3; break;
    case MISSION_COUNT: extra = 221; base = 4; max = 9; break;
    case MISSION_CLEAR_ALL: extra = 232; base = 2; max = 3; break;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    case MISSION_REQUEST_INT: extra = 196; base = 4; max = 5; break;
    case MISSION_ITEM_INT: extra = 38; base = 37; max = 38; break;
#ifdef FLIGHT_LOGGER_ENABLE
    case FLIGHT_LOG_REQUEST_LIST:
      extra = FLIGHT_LOG_LIST_CRC; base = max = FLIGHT_LOG_LIST_LEN; break;
    case FLIGHT_LOG_REQUEST_DATA:
      extra = FLIGHT_LOG_REQUEST_DATA_CRC; base = max = FLIGHT_LOG_REQUEST_DATA_LEN; break;
    case FLIGHT_LOG_REQUEST_END:
      extra = FLIGHT_LOG_END_CRC; base = max = FLIGHT_LOG_END_LEN; break;
#endif
#endif
    case COMMAND_INT: extra = 158; base = max = 35; break;
    case COMMAND_LONG: extra = 152; base = max = 33; break;
#ifndef FLIGHT_SIM_LINK
    case MAVLINK_GPS_RTCM_DATA: extra = 35; base = max = 2u + MAVLINK_RTCM_CHUNK; break;
#endif
    default: return;
  }
  if ((!v2 && length != base) || (v2 && (!length || length > max))) return;
  uint16_t crc = 0xffffu;
  for (unsigned i = 1; i < end; ++i) crc = mavlink_crc_accumulate(crc, rx_frame[i]);
  if (mavlink_crc_accumulate(crc, (uint8_t)extra) != read_u16(rx_frame + end)) return;
  uint32_t verified_session = 0u;
  if (signed_frame) {
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    if (!signing_clock || signing_pending_size) return;
    const MavlinkSigningResult result = mavlink_signing_verify(&signing, rx_frame, wire_length,
                                                               signing_clock(signing.context));
    if (result == MAVLINK_SIGNING_PENDING) {
      memcpy(signing_pending, rx_frame, wire_length);
      signing_pending_size = wire_length;
      signing_pending_at = rt_tick_get();
    }
    if (result != MAVLINK_SIGNING_VERIFIED) return;
    verified_session = signing.credential.credential_epoch;
#else
    return;
#endif
  }
  deliver(rx_frame, v2, receive, verified_session);
}

static Status close_radio(bool abort_tx)
{
  /* The adapter may own the UART even after a partial open. Keep the queue
   * registration on failure so release or reclaim can retry the same close. */
  if (!(abort_tx ? data_radio_stop() : data_radio_close()))
  {
    return STATUS_NOT_READY;
  }
  radio_active = 0u;

  if (tx_queue_ready)
  {
    if (rt_mq_detach(&tx_queue) != RT_EOK)
    {
      return STATUS_NOT_READY;
    }
    tx_queue_ready = 0u;
  }

  tx_pending = 0u;
  rx_length = 0u;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  signing_pending_size = 0u;
#endif
  return STATUS_OK;
}

Status telemetry_link_release_radio(void)
{
  radio_released = 1u;
  return close_radio(false);
}

void telemetry_link_start(bool use_radio)
{
  radio_released = !use_radio;
}

Status telemetry_link_stop(void)
{
  radio_released = 1u;
  const Status radio_status = close_radio(true);
  const bool rc_closed = elrs_close();
  return rc_closed ? radio_status : STATUS_NOT_READY;
}

Status telemetry_link_reclaim_radio(void)
{
  if (!radio_released)
  {
    return STATUS_OK;
  }

  /* Complete a previous partial release before allocating a new TX queue. */
  if (close_radio(false) != STATUS_OK)
  {
    return STATUS_NOT_READY;
  }

  radio_released = 0u;
  if (open_radio() != STATUS_OK)
  {
    radio_released = 1u;
    return STATUS_NOT_READY;
  }
  return STATUS_OK;
}

#ifdef FLIGHT_GCS_SIGNING_ENABLED
static bool send_signed(uint32_t id, uint8_t extra, const uint8_t *payload, size_t length, uint64_t now)
{
  if (!now ||
      radio_released || !radio_active || tx_pending + data_radio_tx_busy() >= TX_CAPACITY)
    return false;
  uint8_t frame[TX_FRAME_SIZE];
  const size_t body = wire_encode_signed_header(id, extra, payload, length, tx_sequence++,
                                                frame, sizeof(frame) - MAVLINK_SIGNATURE_SIZE);
  if (!body)
    return false;
  const size_t size = mavlink_signing_append(&signing, frame, body, sizeof(frame), now);
  if (!size || rt_mq_send(&tx_queue, frame, size) != RT_EOK)
    return false;
  ++tx_pending;
  return true;
}

bool telemetry_link_send_authenticated(uint32_t session, uint32_t id, uint8_t extra,
                                       const uint8_t *payload, size_t length)
{
  return session && signing_clock && session == signing.credential.credential_epoch &&
         send_signed(id, extra, payload, length, signing_clock(signing.context));
}
#endif

void telemetry_link_send(uint32_t id,unsigned extra,const uint8_t *payload,unsigned len) {
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  /* A provisioned FCU advertises its key with the regular signed heartbeat.
   * After the first signature, temporary loss of UTC never downgrades TX. */
  if (signing_clock) {
    const uint64_t now = signing_clock(signing.context);
    if (now || signing.last_tx) {
      if (!send_signed(id, (uint8_t)extra, payload, len, now))
        ++tx_dropped;
      return;
    }
  }
#endif
  uint8_t frame[TX_FRAME_SIZE];
  if(radio_released || !radio_active || tx_pending+data_radio_tx_busy()>=TX_CAPACITY) { tx_dropped++; return; }
  const size_t size=wire_encode(id,(uint8_t)extra,payload,len,tx_sequence++,frame,sizeof(frame));
  if(!size || rt_mq_send(&tx_queue,frame,size)!=RT_EOK) { tx_dropped++; return; }
  ++tx_pending;
}
void telemetry_link_poll_transmit(void) {
  if(radio_released || !radio_active || data_radio_tx_busy() || !tx_pending) return;
  const rt_ssize_t expected=rt_mq_recv(&tx_queue,tx_frame,sizeof(tx_frame),0);
  if(expected<=0) return;
  --tx_pending;
  if(data_radio_write(tx_frame,(size_t)expected)!=(size_t)expected) tx_dropped++;
}
bool telemetry_link_tx_idle(void) {
  return !radio_released && radio_active && !tx_pending && !data_radio_tx_busy();
}

static Status open_radio(void)
{
  if (radio_active)
  {
    return STATUS_OK;
  }
  if (tx_queue_ready || !data_radio_open())
  {
    return STATUS_NOT_READY;
  }
  if (rt_mq_init(&tx_queue, "telem", tx_pool, TX_FRAME_SIZE,
                 sizeof(tx_pool), RT_IPC_FLAG_FIFO) != RT_EOK)
  {
    (void)data_radio_close();
    return STATUS_NOT_READY;
  }
  tx_queue_ready = 1u;
  radio_active = 1u;
  return STATUS_OK;
}

uint32_t telemetry_link_poll_rc(void)
{
  uint8_t bytes[256];
  return elrs_open() ? (uint32_t)elrs_read(bytes, sizeof(bytes)) : 0u;
}

uint32_t telemetry_link_poll_rc_channels(uint16_t channels[16], uint8_t *link_quality)
{
  return elrs_open() ? elrs_poll_channels(channels, link_quality) : 0u;
}

int16_t telemetry_link_rc_rssi_dbm(void)
{
  return elrs_open() ? elrs_rssi_dbm() : TELEMETRY_LINK_RSSI_UNKNOWN;
}

bool telemetry_link_request_rc_bind(void)
{
  return elrs_send_bind();
}

void telemetry_link_poll_receive(TelemetryReceive receive) {
  uint8_t bytes[256];
  if (!radio_released) {
    if (!radio_active) (void)open_radio();
    if (radio_active) {
      const uint32_t tick = rt_tick_get();
#ifdef FLIGHT_GCS_SIGNING_ENABLED
      poll_signing_pending(receive, tick);
#endif
      if (tick - last_rx_tick > rt_tick_from_millisecond(100)) rx_length = 0;
      const size_t count = data_radio_read(bytes, sizeof(bytes));
      radio_rx += (uint32_t)count;
      if (count) last_rx_tick = tick;
      for (size_t i = 0; i < count; ++i) receive_byte(bytes[i], receive);
    }
  }
}

void telemetry_link_print_diagnostics(void) {
  rt_kprintf("Radio RX bytes=%u TX drops=%u\n",radio_rx,tx_dropped);
}
