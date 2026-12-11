"""GPL-3.0-only. Fixed 40-byte downlink packet shared by flight and ground.

One packet per second carries the primary mission (pressure, temperature) and
the secondary mission summary (GPS truth, TRN position with uncertainty, and
the landing prediction). Full-rate data stays in the onboard log; the packet is
deliberately coarse. Positions are east/north/up metres from the launch pad.

Layout, little-endian:

    offset size field           unit / coding
    0      1    magic           protocol identifier
    1      2    seq             packet counter, wraps at 65536
    3      4    t_ms            milliseconds since boot
    7      1    state|flags     low nibble flight state, high nibble flags
    8      2    pressure        Pa - 50000, 1 Pa steps
    10     2    temperature     0.01 degC steps, signed
    12     2    altitude        0.1 m above pad, signed
    14     6    gps e, n, u     0.1 m, signed
    20     4    trn e, n        0.1 m, signed
    24     3    trn ellipse     major, minor in 0.1 m; angle in 180/256 deg
    27     1    protection      0.5 m steps
    28     1    landmarks       accepted landmarks in the last fix
    29     4    predicted e, n  0.1 m, signed
    33     1    time to go      0.2 s steps
    34     3    pred. ellipse   major, minor in 0.5 m; angle in 180/256 deg
    37     1    battery         2.50 V + 0.01 V steps, mean cell voltage (2S pack / 2)
    38     2    crc             CRC-16/CCITT-FALSE over bytes 0..37

Signed 16-bit fields use -32768 for "not available"; unsigned 8-bit fields
saturate at 254 and use 255 for "not available".

CS-AIR v2 (wiki/software/cansat_ground_radio_protocol.md) adds, without
changing anything above: the uplink `CMD` packet (0x5C, 12 B), the on-demand
`REPLY` diagnostic packet (0xC6, 19 B) with its four 8-byte pages, the Rule 14
nine-channel grid, and the 28-byte configuration digest folded into a 32-bit
Galois MISR. Bits 2:3 of TELEM byte 7 carry the command-acknowledge toggle and
the sticky-error flag; `state` still occupies only bits 1:0.
"""
import math
import struct
from dataclasses import dataclass, fields

MAGIC = 0xC5
_BODY = struct.Struct('<BHIBHhhhhhhhBBBBBhhBBBBB')
PACKET_SIZE = _BODY.size + 2

FLAG_GPS_VALID = 0x10
FLAG_TRN_VALID = 0x20
FLAG_PRED_VALID = 0x40
FLAG_CAMERA_OK = 0x80

_I16_NA = -32768
_U8_NA = 255
NAN = float('nan')


@dataclass
class Telemetry:
    seq: int = 0
    t_ms: int = 0
    state: int = 0
    flags: int = 0
    pressure_pa: float = NAN
    temperature_c: float = NAN
    altitude_m: float = NAN
    gps_e: float = NAN
    gps_n: float = NAN
    gps_u: float = NAN
    trn_e: float = NAN
    trn_n: float = NAN
    trn_major_m: float = NAN
    trn_minor_m: float = NAN
    trn_angle_rad: float = 0.0
    protection_m: float = NAN
    landmarks: int = 0
    pred_e: float = NAN
    pred_n: float = NAN
    time_to_go_s: float = NAN
    pred_major_m: float = NAN
    pred_minor_m: float = NAN
    pred_angle_rad: float = 0.0
    battery_v: float = NAN

    def as_dict(self):
        return {f.name: getattr(self, f.name) for f in fields(self)}


def crc16(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xFFFF, no reflection."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _i16(value, step):
    if value is None or not math.isfinite(value):
        return _I16_NA
    return max(-32767, min(32767, round(value/step)))


def _u8(value, step, offset=0.0):
    if value is None or not math.isfinite(value):
        return _U8_NA
    return max(0, min(254, round((value - offset)/step)))


def _u16(value, step, offset=0.0):
    if value is None or not math.isfinite(value):
        return 0xFFFF
    return max(0, min(0xFFFE, round((value - offset)/step)))


def _angle(value):
    if value is None or not math.isfinite(value):
        return 0
    return round((value % math.pi)/math.pi*256) % 256


def _from_i16(raw, step):
    return NAN if raw == _I16_NA else raw*step


def _from_u8(raw, step, offset=0.0):
    return NAN if raw == _U8_NA else raw*step + offset


def encode(t, magic=MAGIC):
    body = _BODY.pack(
        magic, t.seq & 0xFFFF, t.t_ms & 0xFFFFFFFF, (t.state & 0x0F) | (t.flags & 0xF0),
        _u16(t.pressure_pa, 1.0, 50000.0), _i16(t.temperature_c, 0.01), _i16(t.altitude_m, 0.1),
        _i16(t.gps_e, 0.1), _i16(t.gps_n, 0.1), _i16(t.gps_u, 0.1),
        _i16(t.trn_e, 0.1), _i16(t.trn_n, 0.1),
        _u8(t.trn_major_m, 0.1), _u8(t.trn_minor_m, 0.1), _angle(t.trn_angle_rad),
        _u8(t.protection_m, 0.5), max(0, min(255, int(t.landmarks))),
        _i16(t.pred_e, 0.1), _i16(t.pred_n, 0.1), _u8(t.time_to_go_s, 0.2),
        _u8(t.pred_major_m, 0.5), _u8(t.pred_minor_m, 0.5), _angle(t.pred_angle_rad),
        _u8(t.battery_v, 0.01, 2.5))
    return body + struct.pack('<H', crc16(body))


def decode(packet, magic=MAGIC):
    """Raises ValueError for a wrong length, foreign magic or failed CRC."""
    if len(packet) != PACKET_SIZE:
        raise ValueError('wrong packet length')
    body = packet[:-2]
    if struct.unpack('<H', packet[-2:])[0] != crc16(body):
        raise ValueError('CRC mismatch')
    v = _BODY.unpack(body)
    if v[0] != magic:
        raise ValueError('foreign packet')
    return Telemetry(
        seq=v[1], t_ms=v[2], state=v[3] & 0x0F, flags=v[3] & 0xF0,
        pressure_pa=NAN if v[4] == 0xFFFF else v[4] + 50000.0,
        temperature_c=_from_i16(v[5], 0.01), altitude_m=_from_i16(v[6], 0.1),
        gps_e=_from_i16(v[7], 0.1), gps_n=_from_i16(v[8], 0.1), gps_u=_from_i16(v[9], 0.1),
        trn_e=_from_i16(v[10], 0.1), trn_n=_from_i16(v[11], 0.1),
        trn_major_m=_from_u8(v[12], 0.1), trn_minor_m=_from_u8(v[13], 0.1),
        trn_angle_rad=v[14]*math.pi/256,
        protection_m=_from_u8(v[15], 0.5), landmarks=v[16],
        pred_e=_from_i16(v[17], 0.1), pred_n=_from_i16(v[18], 0.1),
        time_to_go_s=_from_u8(v[19], 0.2),
        pred_major_m=_from_u8(v[20], 0.5), pred_minor_m=_from_u8(v[21], 0.5),
        pred_angle_rad=v[22]*math.pi/256,
        battery_v=_from_u8(v[23], 0.01, 2.5))


def cov_to_ellipse(cxx, cxy, cyy):
    """1-sigma semi-axes and major-axis angle from east, in [0, pi)."""
    mean = (cxx + cyy)/2
    half = math.hypot((cxx - cyy)/2, cxy)
    if mean - half < -1e-9*max(1.0, mean + half):
        raise ValueError('covariance is not positive semidefinite')
    angle = 0.5*math.atan2(2*cxy, cxx - cyy) % math.pi
    return math.sqrt(mean + half), math.sqrt(max(mean - half, 0.0)), angle


def ellipse_to_cov(major, minor, angle):
    c, s = math.cos(angle), math.sin(angle)
    a, b = major*major, minor*minor
    return a*c*c + b*s*s, (a - b)*c*s, a*s*s + b*c*c


# --- CS-AIR v2: TELEM byte 7 link bits ---------------------------------------

STATE_PHASE_MASK = 0x03        # flight state lives in bits 1:0
STATE_CMD_TOGGLE = 0x04        # bit 2: toggles on every accepted CMD
STATE_ERRSUM_NZ = 0x08         # bit 3: sticky errsum is non-zero

INT32_MIN = -0x80000000
UINT32_MAX = 0xFFFFFFFF


# --- Rule 14 channel plan (spec section 3.2) ---------------------------------

CHANNEL_COUNT = 9
DEFAULT_CHANNEL = 4
CHANNEL_BASE_HZ = 869_462_500
CHANNEL_STEP_HZ = 15_625
CHANNELS_HZ = tuple(CHANNEL_BASE_HZ + i*CHANNEL_STEP_HZ for i in range(CHANNEL_COUNT))


def channel_to_freq_hz(ch):
    """Carrier frequency of a pre-validated IR2030 channel index."""
    ch = int(ch)
    if not 0 <= ch < CHANNEL_COUNT:
        raise ValueError('channel out of range')
    return CHANNEL_BASE_HZ + ch*CHANNEL_STEP_HZ


def freq_hz_to_channel(freq_hz):
    """Index of the channel whose centre is `freq_hz`, or 255 if it is off the grid."""
    offset = int(freq_hz) - CHANNEL_BASE_HZ
    if offset % CHANNEL_STEP_HZ:
        return 255
    ch = offset // CHANNEL_STEP_HZ
    return ch if 0 <= ch < CHANNEL_COUNT else 255


# --- 0x5C CMD: ground -> CanSat uplink (spec section 6.2) --------------------

CMD_MAGIC = 0x5C
CMD_SIZE = 12
_CMD_BODY = struct.Struct('<BBBBBB4s')

OP_PING = 0x01
OP_SET_RADIO_STAGE = 0x10
OP_CONFIRM_RADIO = 0x11
OP_CAL_BARO_ORIGIN = 0x20
OP_SET_TRIG_CFG = 0x21
OP_SET_BEACON = 0x30
OP_PI_CONTROL = 0x31
OP_RESET_FSM_PAD = 0x32

CMD_FLAG_REQ_REPLY = 0x01
CMD_FLAG_CLEAR_ERRSUM = 0x02
CMD_FLAG_PERSIST = 0x04

CONFIRM_RADIO_MAGIC = 0x52464F4B     # "RFOK"
RESET_PAD_MAGIC = 0x50414421         # "PAD!"
TOKEN_XOR = 0xA5                     # REPLY carries cmd.token ^ TOKEN_XOR


def _arg_bytes(arg):
    """Normalise a 4-byte argument: bytes/bytearray kept, int packed as <I."""
    if isinstance(arg, int) and not isinstance(arg, bool):
        if not 0 <= arg <= UINT32_MAX:
            raise ValueError('argument out of range')
        return struct.pack('<I', arg)
    arg = bytes(arg)
    if len(arg) != 4:
        raise ValueError('argument must be 4 bytes')
    return arg


def _page_bytes(data):
    data = bytes(data)
    if len(data) != 8:
        raise ValueError('page must be 8 bytes')
    return data


@dataclass
class Command:
    """One 0x5C uplink command. `arg` is the opcode-specific 4-byte payload."""
    cmd_seq: int = 1
    epoch_target: int = 0
    opcode: int = OP_PING
    cmd_flags: int = CMD_FLAG_REQ_REPLY
    token: int = 0
    arg: bytes = b'\x00\x00\x00\x00'

    def __post_init__(self):
        self.arg = _arg_bytes(self.arg)

    def arg_u32(self):
        return struct.unpack('<I', self.arg)[0]


def encode_cmd(cmd, magic=CMD_MAGIC):
    body = _CMD_BODY.pack(magic, cmd.cmd_seq, cmd.epoch_target, cmd.opcode, cmd.cmd_flags,
                          cmd.token, _arg_bytes(cmd.arg))
    return body + struct.pack('<H', crc16(body))


def decode_cmd(packet, magic=CMD_MAGIC):
    """Raises ValueError for a wrong length, failed CRC or foreign magic."""
    if len(packet) != CMD_SIZE:
        raise ValueError('wrong command length')
    body = bytes(packet[:-2])
    if struct.unpack('<H', packet[-2:])[0] != crc16(body):
        raise ValueError('CRC mismatch')
    v = _CMD_BODY.unpack(body)
    if v[0] != magic:
        raise ValueError('foreign command')
    return Command(cmd_seq=v[1], epoch_target=v[2], opcode=v[3], cmd_flags=v[4], token=v[5], arg=v[6])


def pack_arg_ping(page_id=0):
    if not 0 <= page_id <= 3:
        raise ValueError('page_id out of range')
    return struct.pack('<BBBB', page_id, 0, 0, 0)


def pack_arg_radio_stage(ch_idx=DEFAULT_CHANNEL, sf=7, power_dbm=14, trial_s=5):
    if not 0 <= ch_idx < CHANNEL_COUNT:
        raise ValueError('channel out of range')
    if not (0 <= sf <= 0xFF and -128 <= power_dbm <= 127 and 0 <= trial_s <= 0xFF):
        raise ValueError('radio stage argument out of range')
    return struct.pack('<BBbB', ch_idx, sf, power_dbm, trial_s)


def pack_arg_confirm_radio():
    return struct.pack('<I', CONFIRM_RADIO_MAGIC)


def pack_arg_cal_baro_origin(relatch_baro=True, relatch_origin=False):
    flags = (0x01 if relatch_baro else 0) | (0x02 if relatch_origin else 0)
    return struct.pack('<BBBB', flags, 0, 0, 0)


def pack_arg_trig_cfg(period_ms=200, pulse_us=486):
    return struct.pack('<HH', period_ms & 0xFFFF, pulse_us & 0xFFFF)


def pack_arg_beacon(mode=0, duration_s=0):
    return struct.pack('<BHB', mode & 0xFF, duration_s & 0xFFFF, 0)


def pack_arg_pi_control(action=1, timeout_s=30):
    return struct.pack('<BHB', action & 0xFF, timeout_s & 0xFFFF, 0)


def pack_arg_reset_pad():
    return struct.pack('<I', RESET_PAD_MAGIC)


# --- 0xC6 REPLY: CanSat -> ground diagnostics (spec section 6.3) -------------

REPLY_MAGIC = 0xC6
REPLY_SIZE = 19
_REPLY_BODY = struct.Struct('<BBBBBBbbB8s')

STATUS_OK = 1
STATUS_BAD_ARG = 2
STATUS_EPOCH_MISMATCH = 3
STATUS_CONTRACT_VIOLATION = 4
STATUS_STAGE_ARMED = 5
STATUS_RETUNE_REVERTED = 6
STATUS_SUBSYSTEM_FAULT = 7
STATUS_UNKNOWN_OPCODE = 8

ERR_RADIO_RX_CRC = 0x01
ERR_CMD_SEQ_GAP = 0x02
ERR_CMD_BAD_ARG = 0x04
ERR_CONTRACT = 0x08
ERR_DUTY_OVR = 0x10
ERR_PI_LINK = 0x20
ERR_SENSOR = 0x40
ERR_STORAGE = 0x80

PAGE_SYS_HEALTH = 0
PAGE_LINK_STATS = 1
PAGE_RADIO_CFG = 2
PAGE_NAV_COMPARISON = 3


@dataclass
class Reply:
    cmd_seq_echo: int = 0
    epoch: int = 0
    status: int = STATUS_OK
    errsum: int = 0
    token_reply: int = TOKEN_XOR
    rx_rssi_dbm: int = -128
    rx_snr_q2: int = -128
    page_id: int = PAGE_SYS_HEALTH
    data: bytes = b'\x00'*8

    def __post_init__(self):
        self.data = _page_bytes(self.data)


def encode_reply(reply, magic=REPLY_MAGIC):
    body = _REPLY_BODY.pack(magic, reply.cmd_seq_echo, reply.epoch, reply.status, reply.errsum,
                            reply.token_reply, reply.rx_rssi_dbm, reply.rx_snr_q2,
                            reply.page_id, _page_bytes(reply.data))
    return body + struct.pack('<H', crc16(body))


def decode_reply(packet, magic=REPLY_MAGIC):
    """Raises ValueError for a wrong length, failed CRC or foreign magic."""
    if len(packet) != REPLY_SIZE:
        raise ValueError('wrong reply length')
    body = bytes(packet[:-2])
    if struct.unpack('<H', packet[-2:])[0] != crc16(body):
        raise ValueError('CRC mismatch')
    v = _REPLY_BODY.unpack(body)
    if v[0] != magic:
        raise ValueError('foreign reply')
    return Reply(cmd_seq_echo=v[1], epoch=v[2], status=v[3], errsum=v[4], token_reply=v[5],
                 rx_rssi_dbm=v[6], rx_snr_q2=v[7], page_id=v[8], data=v[9])


# --- REPLY diagnostic pages (spec section 6.4) -------------------------------

_PAGE_SYS_HEALTH = struct.Struct('<HHI')
_PAGE_LINK_STATS = struct.Struct('<HHBbH')
_PAGE_RADIO_CFG = struct.Struct('<IBbH')
_PAGE_NAV_COMPARISON = struct.Struct('<hhhh')


def pack_page_sys_health(health, battery_mv, misr):
    return _PAGE_SYS_HEALTH.pack(health & 0xFFFF, battery_mv & 0xFFFF, misr & UINT32_MAX)


def unpack_page_sys_health(data):
    health, battery_mv, misr = _PAGE_SYS_HEALTH.unpack(_page_bytes(data))
    return {'health': health, 'battery_mv': battery_mv, 'misr32': misr}


def pack_page_link_stats(pi_rx_crc, pi_rx_lost, pi_age_ds, mcu_temp_c, duty_rem_cs):
    return _PAGE_LINK_STATS.pack(pi_rx_crc & 0xFFFF, pi_rx_lost & 0xFFFF,
                                 pi_age_ds & 0xFF, mcu_temp_c, duty_rem_cs & 0xFFFF)


def unpack_page_link_stats(data):
    crc, lost, age, temp, duty = _PAGE_LINK_STATS.unpack(_page_bytes(data))
    return {'pi_rx_crc': crc, 'pi_rx_lost': lost, 'pi_age_ds': age,
            'mcu_temp_c': temp, 'duty_rem_cs': duty}


def pack_page_radio_cfg(frequency_hz, ch_idx, power_dbm, rx_cmd_count):
    return _PAGE_RADIO_CFG.pack(frequency_hz & UINT32_MAX, ch_idx & 0xFF, power_dbm,
                                rx_cmd_count & 0xFFFF)


def unpack_page_radio_cfg(data):
    freq, ch, power, count = _PAGE_RADIO_CFG.unpack(_page_bytes(data))
    return {'frequency_hz': freq, 'ch_idx': ch, 'power_dbm': power, 'rx_cmd_count': count}


def pack_page_nav_comparison(gps_pred_e_m, gps_pred_n_m, imu_pred_e_m, imu_pred_n_m):
    return _PAGE_NAV_COMPARISON.pack(_i16(gps_pred_e_m, 0.1), _i16(gps_pred_n_m, 0.1),
                                     _i16(imu_pred_e_m, 0.1), _i16(imu_pred_n_m, 0.1))


def unpack_page_nav_comparison(data):
    e, n, ie, i_n = _PAGE_NAV_COMPARISON.unpack(_page_bytes(data))
    return {'gps_pred_e_m': _from_i16(e, 0.1), 'gps_pred_n_m': _from_i16(n, 0.1),
            'imu_pred_e_m': _from_i16(ie, 0.1), 'imu_pred_n_m': _from_i16(i_n, 0.1)}


def decode_any(packet):
    """Decode whichever CS-AIR v2 packet `packet` is, by its magic byte."""
    if not packet:
        raise ValueError('empty packet')
    magic = packet[0]
    if magic == MAGIC:
        return decode(packet)
    if magic == CMD_MAGIC:
        return decode_cmd(packet)
    if magic == REPLY_MAGIC:
        return decode_reply(packet)
    raise ValueError('unknown packet type')


# --- Configuration digest (spec section 9.2) --------------------------------

MISR_POLY = 0x04C11DB7

# frequency_hz, sf, power_dbm, epoch, last_cmd_seq,
# baseline_cpa, origin_lat, origin_lon, origin_h_mm, trig_period_ms, trig_pulse_us
_CONFIG_STATE = struct.Struct('<IBbBBIiiiHH')
CONFIG_STATE_SIZE = _CONFIG_STATE.size


def misr32(data, init=0xFFFFFFFF):
    """32-bit Galois signature: poly 0x04C11DB7, MSB first, no reflection."""
    m = init & UINT32_MAX
    for byte in data:
        m ^= (byte << 24) & UINT32_MAX
        for _ in range(8):
            m = (((m << 1) & UINT32_MAX) ^ MISR_POLY) if (m & 0x80000000) else ((m << 1) & UINT32_MAX)
    return m


def config_misr32(frequency_hz, sf, power_dbm, epoch, last_cmd_seq, baseline_cpa=UINT32_MAX,
                  origin_lat=INT32_MIN, origin_lon=INT32_MIN, origin_h_mm=INT32_MIN,
                  trig_period_ms=200, trig_pulse_us=486):
    """MISR over the canonical 28-byte configuration tuple of spec section 9.2."""
    state = _CONFIG_STATE.pack(frequency_hz & UINT32_MAX, sf & 0xFF, power_dbm, epoch & 0xFF,
                               last_cmd_seq & 0xFF, baseline_cpa & UINT32_MAX,
                               origin_lat, origin_lon, origin_h_mm,
                               trig_period_ms & 0xFFFF, trig_pulse_us & 0xFFFF)
    return misr32(state)
