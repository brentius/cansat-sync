/* GPL-3.0-only. C twin of telemetry.encode/decode and link.apply_nav.
 * Struct contains wire-coded values (names match telemetry.Telemetry).
 * Encoding uses those integers directly; SI conversion helpers use Python's
 * ties-to-even rounding, unlike link's floor(x+0.5). NA is INT16_MIN,
 * UINT8_MAX or UINT16_MAX. Pressure is Pa-50000; battery is (V-2.5)/0.01.
 */
#ifndef CS_TELEMETRY_H
#define CS_TELEMETRY_H
#include "cs_link.h"
#define CS_TELEMETRY_SIZE 40u
#define CS_TELEMETRY_MAGIC 0xc5u
#define CS_FLAG_GPS_VALID 0x10u
typedef struct {
    uint16_t seq; uint32_t t_ms; uint8_t state, flags;
    uint16_t pressure_pa;
    int16_t temperature_c, altitude_m, gps_e, gps_n, gps_u, trn_e, trn_n;
    uint8_t trn_major_m, trn_minor_m, trn_angle_rad, protection_m, landmarks;
    int16_t pred_e, pred_n;
    uint8_t time_to_go_s, pred_major_m, pred_minor_m, pred_angle_rad, battery_v;
} cs_telemetry_t;
/* Initialise all unavailable fields to NA; angles/landmarks/state/counters to 0. */
void cs_telemetry_init(cs_telemetry_t *packet);
size_t cs_telemetry_encode(uint8_t *dst, size_t cap, const cs_telemetry_t *packet);
bool cs_telemetry_decode(cs_telemetry_t *packet, const uint8_t *src, size_t len);
int16_t cs_telemetry_i16(double value, double step);
uint8_t cs_telemetry_u8(double value, double step, double offset);
uint16_t cs_telemetry_u16(double value, double step, double offset);
uint8_t cs_telemetry_angle(double radians);
/* Mutates only navigation fields/flags; negative max_age_s disables age check.
 * Age is unsigned modular microseconds; exact threshold is accepted. NULL nav
 * or stale nav clears fields to NA and camera/TRN/pred flags. */
void cs_apply_nav(cs_telemetry_t *packet, const cs_link_nav_t *nav, double max_age_s, uint32_t now_tick);

/* CS-AIR v2 uplink CMD (0x5C, 12 B) and diagnostic REPLY (0xC6, 19 B).
 * Both are little endian and end with CRC-16/CCITT-FALSE over all prior bytes.
 * cs_config_misr32 hashes the canonical 28-byte configuration tuple of the
 * protocol document (section 9.2); signed fields are stored as wire bytes. */
#define CS_CMD_SIZE 12u
#define CS_CMD_MAGIC 0x5cu
#define CS_REPLY_SIZE 19u
#define CS_REPLY_MAGIC 0xc6u
#define CS_TOKEN_XOR 0xa5u
#define CS_CONFIRM_RADIO_MAGIC UINT32_C(0x52464f4b)
#define CS_RESET_PAD_MAGIC UINT32_C(0x50414421)

#define CS_STATE_PHASE_MASK 0x03u
#define CS_STATE_CMD_TOGGLE 0x04u
#define CS_STATE_ERRSUM_NZ  0x08u

#define CS_RADIO_CHANNELS 9u
#define CS_RADIO_DEFAULT_CH 4u
#define CS_RADIO_BASE_HZ 869462500u
#define CS_RADIO_STEP_HZ 15625u

#define CS_OP_PING            0x01u
#define CS_OP_SET_RADIO_STAGE 0x10u
#define CS_OP_CONFIRM_RADIO   0x11u
#define CS_OP_CAL_BARO_ORIGIN 0x20u
#define CS_OP_SET_TRIG_CFG    0x21u
#define CS_OP_SET_BEACON      0x30u
#define CS_OP_PI_CONTROL      0x31u
#define CS_OP_RESET_FSM_PAD   0x32u

#define CS_CMD_REQ_REPLY    0x01u
#define CS_CMD_CLEAR_ERRSUM 0x02u
#define CS_CMD_PERSIST      0x04u

#define CS_STATUS_OK                 1u
#define CS_STATUS_BAD_ARG            2u
#define CS_STATUS_EPOCH_MISMATCH     3u
#define CS_STATUS_CONTRACT_VIOLATION 4u
#define CS_STATUS_STAGE_ARMED        5u
#define CS_STATUS_RETUNE_REVERTED    6u
#define CS_STATUS_SUBSYSTEM_FAULT    7u
#define CS_STATUS_UNKNOWN_OPCODE     8u

#define CS_ERR_RADIO_RX_CRC 0x01u
#define CS_ERR_CMD_SEQ_GAP  0x02u
#define CS_ERR_CMD_BAD_ARG  0x04u
#define CS_ERR_CONTRACT     0x08u
#define CS_ERR_DUTY_OVR     0x10u
#define CS_ERR_PI_LINK      0x20u
#define CS_ERR_SENSOR       0x40u
#define CS_ERR_STORAGE      0x80u

#define CS_PAGE_SYS_HEALTH     0u
#define CS_PAGE_LINK_STATS     1u
#define CS_PAGE_RADIO_CFG      2u
#define CS_PAGE_NAV_COMPARISON 3u

typedef struct {
    uint8_t cmd_seq, epoch_target, opcode, cmd_flags, token, arg[4];
} cs_cmd_t;

typedef struct {
    uint8_t cmd_seq_echo, epoch, status, errsum, token_reply;
    int8_t rx_rssi_dbm, rx_snr_q2;
    uint8_t page_id, data[8];
} cs_reply_t;

typedef struct {
    uint32_t frequency_hz;
    uint8_t sf;
    int8_t power_dbm;
    uint8_t epoch, last_cmd_seq;
    uint32_t baseline_cpa;
    int32_t origin_lat, origin_lon, origin_h_mm;
    uint16_t trig_period_ms, trig_pulse_us;
} cs_config_digest_t;

/* Channel ch outside 0..8 yields 0; a frequency off the 15.625 kHz grid (or
 * outside the grid) yields 255, the "custom frequency" readback value. */
uint32_t cs_radio_channel_hz(uint8_t ch);
uint8_t cs_radio_freq_channel(uint32_t hz);
size_t cs_cmd_encode(uint8_t *dst, size_t cap, const cs_cmd_t *cmd);
bool cs_cmd_decode(cs_cmd_t *cmd, const uint8_t *src, size_t len);
/* Defaults: OK status, token_reply 0xA5, RSSI/SNR "not available" (-128). */
void cs_reply_init(cs_reply_t *reply);
size_t cs_reply_encode(uint8_t *dst, size_t cap, const cs_reply_t *reply);
bool cs_reply_decode(cs_reply_t *reply, const uint8_t *src, size_t len);
/* Galois MISR-32: poly 0x04c11db7, MSB-first, no reflection. */
uint32_t cs_misr32(const uint8_t *data, size_t len, uint32_t init);
uint32_t cs_config_misr32(const cs_config_digest_t *cfg);
void cs_reply_pack_sys_health(cs_reply_t *r, uint16_t health, uint16_t battery_mv, uint32_t misr32);
void cs_reply_pack_link_stats(cs_reply_t *r, uint16_t pi_rx_crc, uint16_t pi_rx_lost, uint8_t pi_age_ds, int8_t mcu_temp_c, uint16_t duty_rem_cs);
void cs_reply_pack_radio_cfg(cs_reply_t *r, uint32_t freq_hz, uint8_t ch_idx, int8_t power_dbm, uint16_t rx_cmd_count);
void cs_reply_pack_nav_comparison(cs_reply_t *r, int16_t gps_pred_e, int16_t gps_pred_n, int16_t imu_pred_e, int16_t imu_pred_n);
#endif
