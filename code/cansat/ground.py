"""GPL-3.0-only. CS-AIR v2 ground station and the Python model of its flight peer.

The radio protocol is specified in wiki/software/cansat_ground_radio_protocol.md.
Nothing here touches hardware: it is the executable model the ground bridge
firmware and the STM32 command handler are checked against.

What is modelled, and why:

    Ground Bridge framing (section 10)
        The receive-only E22 is attached to a small USB microcontroller that
        owns the real-time Slot R1 timing and talks to the laptop with the same
        COBS + CRC-16/CCITT-FALSE frames as cansat.link. GndRx carries a whole
        air packet with its capture time, frequency, RSSI, SNR and flags;
        GndStatus reports the bridge; GndTxCmd asks for a CMD to be sent now or
        in the next Slot R1; GndCfg sets the channel and scan mode.

    CanSatAirEndpoint
        Reference flight-side responder: the PAD/ASCENT/DESCENT/LANDED state,
        the 150 ms (80 ms in flight) receive window that follows each 1 Hz
        TELEM, the section 7 epoch and flight-phase gate, replay of a repeated
        cmd_seq without repeating side effects, the section 8 two-phase Rule 14
        retune with its 5 s "listen before speak" rollback, and the section 9
        sticky errsum and MISR-32 configuration digest.

    GroundStation
        Ground-side controller: 1 Hz downlink reception and sequence-gap
        counting, primary-mission series extraction, Slot R1 scheduling 12 ms
        after each TELEM RxDone, held-out challenge-token checking, the ground
        half of the two-phase retune, and the "play by ear" channel scan that
        steps 4, 0, 8, 1, 2, 3, 5, 6, 7 at 1.15 s per channel.

Airtimes are the calculated values of section 4 at SF7, BW 125 kHz, CR 4/5:
TELEM 82.176 ms, CMD 41.216 ms, REPLY 51.456 ms. Time is a monotonic clock in
seconds, supplied by the caller; the bridge's microsecond tick is converted to
it where a GndRx or GndStatus is built.

Bridge payload note. Section 10 lists GndRx as 9 + B bytes while its own field
list (u32 tick, u32 frequency, i8 RSSI, i8 SNR, u8 flags) sums to 11 + B; the
other three messages agree with their field lists exactly. The field list is
followed here, so a TELEM GndRx payload is 51 bytes, not 49.
"""
import math
import struct
from collections import deque
from dataclasses import dataclass

from . import link
from . import telemetry as tm
from .atmosphere import pressure_altitude
from .lora import DutyCycleLimiter

# --- Flight states and bridge states -----------------------------------------

PAD, ASCENT, DESCENT, LANDED = 0, 1, 2, 3
STATE_NAMES = ('PAD', 'ASCENT', 'DESCENT', 'LANDED')

BRIDGE_SCAN, BRIDGE_LOCKED, BRIDGE_TX_ARMED, BRIDGE_RETUNE_TRIAL = range(4)
BRIDGE_STATE_NAMES = ('SCAN', 'LOCKED', 'TX_ARMED', 'RETUNE_TRIAL')

TX_WAIT_SLOT, TX_IMMEDIATE = 0, 1

# --- Calculated airtimes (spec section 4) ------------------------------------

TELEM_AIRTIME_S = 0.082176
CMD_AIRTIME_S = 0.041216
REPLY_AIRTIME_S = 0.051456

# --- TDD superframe, milliseconds from the TELEM SetTx start -----------------

SLOT_R1_START_S = 0.085             # CanSat RXEN=1
SLOT_R1_END_PAD_S = 0.235           # PAD / LANDED receive window close
SLOT_R1_END_FLIGHT_S = 0.165        # ASCENT / DESCENT receive window close
SLOT_R1_TX_DELAY_S = 0.012          # ground TX after TELEM RxDone (~82.2 ms)
SLOT_T2_START_S = 0.240             # CanSat REPLY TX

SCAN_ORDER = (4, 0, 8, 1, 2, 3, 5, 6, 7)
SCAN_DWELL_S = 1.15

GROUND_DUTY_LIMIT = 0.10
GROUND_WINDOW_S = 3600.0
PAD_FLIGHT_RESERVE_S = 240*TELEM_AIRTIME_S      # 19.72 s held back for flight


def _i8(value):
    return max(-128, min(127, int(value)))


# --- Ground Bridge <-> laptop COBS framing (spec section 10) -----------------

GND_RX_ID = 0x40
GND_STATUS_ID = 0x41
GND_TX_CMD_ID = 0xC0
GND_CFG_ID = 0xC1


@dataclass
class GndRx:
    """Bridge -> laptop: one air packet and the circumstances it was heard in."""
    ID = GND_RX_ID
    HEADER = struct.Struct('<IIbbB')

    rx_tick_us: int = 0
    freq_hz: int = tm.CHANNELS_HZ[tm.DEFAULT_CHANNEL]
    rssi_dbm: int = -128
    snr_q2: int = -128
    rx_flags: int = 1                   # bit 0 air CRC OK, bit 1 in trial scan
    raw: bytes = b''

    def pack(self):
        raw = bytes(self.raw)
        if len(raw) > link.MAX_PAYLOAD - self.HEADER.size:
            raise ValueError('raw packet too long')
        return self.HEADER.pack(self.rx_tick_us & 0xFFFFFFFF, self.freq_hz & 0xFFFFFFFF,
                                _i8(self.rssi_dbm), _i8(self.snr_q2), self.rx_flags & 0xFF) + raw

    @classmethod
    def unpack(cls, payload):
        payload = bytes(payload)
        if len(payload) < cls.HEADER.size:
            raise ValueError('short GndRx payload')
        tick, freq, rssi, snr, flags = cls.HEADER.unpack_from(payload)
        return cls(rx_tick_us=tick, freq_hz=freq, rssi_dbm=rssi, snr_q2=snr,
                   rx_flags=flags, raw=payload[cls.HEADER.size:])


@dataclass
class GndStatus:
    """Bridge -> laptop: 20-byte health and configuration report."""
    ID = GND_STATUS_ID
    STRUCT = struct.Struct('<IIBBbBBHHHB')

    tick_us: int = 0
    freq_hz: int = tm.CHANNELS_HZ[tm.DEFAULT_CHANNEL]
    ch_idx: int = tm.DEFAULT_CHANNEL
    sf: int = 7
    power_dbm: int = 14
    bridge_state: int = BRIDGE_LOCKED
    errsum: int = 0
    rx_ok: int = 0
    rx_crc_err: int = 0
    tx_sent: int = 0
    duty_rem_pct: int = 100

    def pack(self):
        return self.STRUCT.pack(self.tick_us & 0xFFFFFFFF, self.freq_hz & 0xFFFFFFFF,
                                self.ch_idx & 0xFF, self.sf & 0xFF, _i8(self.power_dbm),
                                self.bridge_state & 0xFF, self.errsum & 0xFF,
                                self.rx_ok & 0xFFFF, self.rx_crc_err & 0xFFFF,
                                self.tx_sent & 0xFFFF, self.duty_rem_pct & 0xFF)

    @classmethod
    def unpack(cls, payload):
        payload = bytes(payload)
        if len(payload) != cls.STRUCT.size:
            raise ValueError('wrong GndStatus length')
        return cls(*cls.STRUCT.unpack(payload))


@dataclass
class GndTxCmd:
    """Laptop -> bridge: send this 12-byte CMD, now or in the next Slot R1."""
    ID = GND_TX_CMD_ID
    STRUCT = struct.Struct('<BBBB12s')

    tx_mode: int = TX_WAIT_SLOT
    delay_ms: int = 12
    max_retries: int = 0
    target_ch: int = 0xFF               # 255 means "the channel we are on"
    cmd_wire: bytes = bytes(tm.CMD_SIZE)

    def pack(self):
        wire = bytes(self.cmd_wire)
        if len(wire) != tm.CMD_SIZE:
            raise ValueError('cmd_wire must be a 12-byte CMD packet')
        return self.STRUCT.pack(self.tx_mode & 0xFF, self.delay_ms & 0xFF,
                                self.max_retries & 0xFF, self.target_ch & 0xFF, wire)

    @classmethod
    def unpack(cls, payload):
        payload = bytes(payload)
        if len(payload) != cls.STRUCT.size:
            raise ValueError('wrong GndTxCmd length')
        mode, delay, retries, target, wire = cls.STRUCT.unpack(payload)
        return cls(tx_mode=mode, delay_ms=delay, max_retries=retries,
                   target_ch=target, cmd_wire=wire)

    @classmethod
    def from_command(cls, cmd, tx_mode=TX_WAIT_SLOT, delay_ms=12, max_retries=0,
                     target_ch=0xFF):
        return cls(tx_mode=tx_mode, delay_ms=delay_ms, max_retries=max_retries,
                   target_ch=target_ch, cmd_wire=tm.encode_cmd(cmd))

    def command(self):
        return tm.decode_cmd(self.cmd_wire)


@dataclass
class GndCfg:
    """Laptop -> bridge: channel, modulation and scan mode."""
    ID = GND_CFG_ID
    STRUCT = struct.Struct('<BBbBI')

    ch_idx: int = tm.DEFAULT_CHANNEL
    sf: int = 7
    power_dbm: int = 14
    scan_mode: int = 0                  # 0 fixed channel, 1 auto-discover
    reserved: int = 0

    def pack(self):
        return self.STRUCT.pack(self.ch_idx & 0xFF, self.sf & 0xFF, _i8(self.power_dbm),
                                self.scan_mode & 0xFF, self.reserved & 0xFFFFFFFF)

    @classmethod
    def unpack(cls, payload):
        payload = bytes(payload)
        if len(payload) != cls.STRUCT.size:
            raise ValueError('wrong GndCfg length')
        return cls(*cls.STRUCT.unpack(payload))


BRIDGE_MESSAGES = {GndRx.ID: GndRx, GndStatus.ID: GndStatus,
                   GndTxCmd.ID: GndTxCmd, GndCfg.ID: GndCfg}


def encode_bridge_frame(message, seq=0):
    """Wire bytes of one bridge frame, delimiter included."""
    return link.frame(message.ID, seq, message.pack())


class BridgeDecoder:
    """Streaming decoder for either direction of the bridge link.

    Wraps cansat.link.Decoder, so stuffing, CRC and sequence handling are
    shared with the STM32 <-> Pi link. Frames with an id this module does not
    know are counted in `bad_id`; known ids with the wrong payload length are
    counted in `bad_length`.
    """

    def __init__(self):
        self._decoder = link.Decoder(raw_unknown=True)
        self.frames = 0
        self.bad_id = 0
        self.bad_length = 0

    def stats(self):
        out = self._decoder.stats()
        out.update(frames=self.frames, bad_id=self.bad_id, bad_length=self.bad_length)
        return out

    def feed(self, data):
        out = []
        for frame in self._decoder.feed(data):
            cls = BRIDGE_MESSAGES.get(frame.msg_id)
            if cls is None:
                self.bad_id += 1
                continue
            try:
                message = cls.unpack(frame.data)
            except ValueError:
                self.bad_length += 1
                continue
            message.seq = frame.seq
            self.frames += 1
            out.append(message)
        return out


# --- Reference flight-side responder ----------------------------------------

_ALLOWED_STATES = {
    tm.OP_PING: 0b1111,
    tm.OP_SET_RADIO_STAGE: 0b1001,          # PAD, LANDED
    tm.OP_CONFIRM_RADIO: 0b1001,
    tm.OP_CAL_BARO_ORIGIN: 0b0001,          # PAD only
    tm.OP_SET_TRIG_CFG: 0b1001,
    tm.OP_SET_BEACON: 0b1001,
    tm.OP_PI_CONTROL: 0b1001,
    tm.OP_RESET_FSM_PAD: 0b1000,            # LANDED only
}


class CanSatAirEndpoint:
    """Model of the CanSat's CS-AIR v2 command handler and RF state machine.

    The caller plays the radio: it says when a TELEM was started, hands over
    every packet heard while the window is open, and transmits whatever this
    returns. `last_reply_channel` says on which channel that reply belongs,
    which matters only for the STAGE_ARMED reply: it goes out on the old
    channel, and every reply after the commit goes out on the new one.
    """

    def __init__(self, epoch=1, ch_idx=tm.DEFAULT_CHANNEL, sf=7, power_dbm=14, state=PAD,
                 duty_limit=GROUND_DUTY_LIMIT, window_s=GROUND_WINDOW_S,
                 pad_reserve_s=PAD_FLIGHT_RESERVE_S, baseline_cpa=0xFFFFFFFF,
                 origin_lat=tm.INT32_MIN, origin_lon=tm.INT32_MIN,
                 origin_h_mm=tm.INT32_MIN, trig_period_ms=200, trig_pulse_us=486,
                 reply_airtime_s=REPLY_AIRTIME_S, telem_airtime_s=TELEM_AIRTIME_S):
        self.epoch = int(epoch) & 0xFF
        self.ch_idx = int(ch_idx)
        if not 0 <= self.ch_idx < tm.CHANNEL_COUNT:
            raise ValueError('channel out of range')
        self.sf = int(sf)
        self.power_dbm = int(power_dbm)
        self.state = int(state)
        self.reply_airtime_s = float(reply_airtime_s)
        self.telem_airtime_s = float(telem_airtime_s)
        self.pad_reserve_s = float(pad_reserve_s)

        self.errsum = 0
        self.cmd_ack_toggle = 0
        self.last_cmd_seq = 0
        self.last_reply = None
        self.last_reply_channel = self.ch_idx
        self.reply_cache = {}
        self._cache_order = deque()

        self.baseline_cpa = baseline_cpa & 0xFFFFFFFF
        self.origin_lat = int(origin_lat)
        self.origin_lon = int(origin_lon)
        self.origin_h_mm = int(origin_h_mm)
        self.trig_period_ms = int(trig_period_ms)
        self.trig_pulse_us = int(trig_pulse_us)
        self.latest_baseline_cpa = None
        self.latest_origin = None

        self.trial_active = False
        self.trial_ch = None
        self.trial_power_dbm = self.power_dbm
        self.trial_token = 0
        self.trial_s = 5.0
        self.trial_started_s = None
        self.trial_deadline_s = 0.0

        self.superframe_t0 = None
        self.telem_tx_start_s = None
        self.telem_tx_done_s = None

        self.limiter = DutyCycleLimiter(duty_limit, window_s)

        self.flags = 0
        self.telemetry_seq = 0
        self.health = 0xFFFF
        self.battery_mv = 7400
        self.pi_rx_crc = 0
        self.pi_rx_lost = 0
        self.pi_age_ds = 0
        self.mcu_temp_c = 25
        self.rx_cmd_count = 0
        self.gps_pred = (0.0, 0.0)
        self.imu_pred = (0.0, 0.0)
        self.beacon_mode = 0
        self.beacon_duration_s = 0
        self.pi_action = 0
        self.pi_timeout_s = 0

        self.rx_attempts = 0
        self.rx_outside_window = 0
        self.rx_wrong_channel = 0
        self.rx_crc_err = 0
        self.replays = 0
        self.accepted = 0
        self.replies_sent = 0
        self.duty_refusals = 0
        self.retunes_committed = 0
        self.retunes_reverted = 0

    # -- superframe and receive window --------------------------------------

    def on_telem_tx_start(self, t_s):
        """The 1 Hz TELEM SetTx has just been issued: this is superframe t=0."""
        self.superframe_t0 = float(t_s)
        self.telem_tx_start_s = float(t_s)

    def on_telem_tx_done(self, t_s):
        """TxDone arrives when the 82.176 ms TELEM has left the antenna."""
        self.superframe_t0 = float(t_s) - self.telem_airtime_s
        self.telem_tx_done_s = float(t_s)

    def rx_window_bounds(self):
        """(open, close) in absolute seconds, or None before the first TELEM."""
        if self.superframe_t0 is None:
            return None
        end = SLOT_R1_END_FLIGHT_S if self.state in (ASCENT, DESCENT) else SLOT_R1_END_PAD_S
        return (self.superframe_t0 + SLOT_R1_START_S, self.superframe_t0 + end)

    @property
    def listening_channel(self):
        return self.trial_ch if self.trial_active else self.ch_idx

    @property
    def trial_listening(self):
        return self.trial_active

    def rx_window_open(self, t_s):
        """Continuous RX while in TRIAL_LISTEN, otherwise the bounded slot."""
        if self.trial_active:
            return float(t_s) <= self.trial_deadline_s
        bounds = self.rx_window_bounds()
        return bounds is not None and bounds[0] <= t_s <= bounds[1]

    # -- command reception --------------------------------------------------

    def receive(self, packet, t_s, rssi_dbm=-128, snr_q2=-128, ch_idx=None):
        """Handle one packet heard in the window; the Reply to transmit, or None.

        `ch_idx` is the channel the packet arrived on. It is optional, but
        passing it exercises the channel check the SX1262 applies.
        """
        t_s = float(t_s)
        self.rx_attempts += 1
        if not self.rx_window_open(t_s):
            self.rx_outside_window += 1
            return None
        if ch_idx is not None and int(ch_idx) != self.listening_channel:
            self.rx_wrong_channel += 1
            return None
        try:
            cmd = tm.decode_cmd(packet)
        except ValueError:
            self.rx_crc_err += 1
            self.errsum |= tm.ERR_RADIO_RX_CRC
            return None
        self.rx_cmd_count = (self.rx_cmd_count + 1) & 0xFFFF

        cached = self.reply_cache.get(cmd.cmd_seq)
        if cached is not None:
            # A repeated sequence number re-sends the cached reply and must not
            # repeat side effects (spec section 7, precondition 2).
            self.replays += 1
            self.last_reply = cached
            return cached if cmd.cmd_flags & tm.CMD_FLAG_REQ_REPLY else None

        if self.last_cmd_seq and cmd.cmd_seq != (self.last_cmd_seq % 255) + 1:
            self.errsum |= tm.ERR_CMD_SEQ_GAP

        if not (cmd.opcode == tm.OP_PING and cmd.epoch_target == 0) \
                and cmd.epoch_target != self.epoch:
            self.errsum |= tm.ERR_CONTRACT
            return self._refuse(cmd, t_s, tm.STATUS_EPOCH_MISMATCH)

        allowed = _ALLOWED_STATES.get(cmd.opcode)
        if allowed is None:
            self.errsum |= tm.ERR_CMD_BAD_ARG
            return self._refuse(cmd, t_s, tm.STATUS_UNKNOWN_OPCODE)
        if not allowed & (1 << self.state):
            self.errsum |= tm.ERR_CONTRACT
            return self._refuse(cmd, t_s, tm.STATUS_CONTRACT_VIOLATION)

        if self.trial_active:
            return self._trial_command(cmd, t_s, rssi_dbm, snr_q2)
        return self._execute(cmd, t_s, rssi_dbm, snr_q2)

    def _trial_command(self, cmd, t_s, rssi_dbm, snr_q2):
        """Commands accepted while listening on the staged channel."""
        if cmd.opcode == tm.OP_CONFIRM_RADIO:
            if cmd.arg_u32() != tm.CONFIRM_RADIO_MAGIC or cmd.token != self.trial_token:
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG, page=tm.PAGE_RADIO_CFG)
            self.ch_idx = self.trial_ch
            self.power_dbm = self.trial_power_dbm
            self.trial_active = False
            self.trial_ch = None
            self.trial_token = 0
            self.retunes_committed += 1
            return self._accept(cmd, t_s, rssi_dbm, snr_q2, tm.STATUS_OK, tm.PAGE_RADIO_CFG)
        if cmd.opcode == tm.OP_SET_RADIO_STAGE:
            # Already listening: report the armed stage without restarting it.
            return self._accept(cmd, t_s, rssi_dbm, snr_q2, tm.STATUS_STAGE_ARMED,
                                tm.PAGE_RADIO_CFG)
        if cmd.opcode != tm.OP_PING:
            # The rest of the catalogue would change state the trial has not
            # committed yet, so it fails closed.
            self.errsum |= tm.ERR_CONTRACT
            return self._refuse(cmd, t_s, tm.STATUS_CONTRACT_VIOLATION)
        page = cmd.arg[0]
        if page > tm.PAGE_NAV_COMPARISON or cmd.arg[1:] != b'\x00\x00\x00':
            self.errsum |= tm.ERR_CMD_BAD_ARG
            return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG)
        return self._accept(cmd, t_s, rssi_dbm, snr_q2, tm.STATUS_OK, page)

    def _execute(self, cmd, t_s, rssi_dbm, snr_q2):
        op = cmd.opcode
        page = tm.PAGE_SYS_HEALTH

        if op == tm.OP_PING:
            page = cmd.arg[0]
            if page > tm.PAGE_NAV_COMPARISON or cmd.arg[1:] != b'\x00\x00\x00':
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG)

        elif op == tm.OP_SET_RADIO_STAGE:
            ch, sf, power, trial_s = struct.unpack('<BBbB', cmd.arg)
            if not (0 <= ch < tm.CHANNEL_COUNT and 7 <= sf <= 12
                    and -9 <= power <= 14 and 3 <= trial_s <= 15):
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG, page=tm.PAGE_RADIO_CFG)
            self.trial_ch = ch
            self.trial_power_dbm = power
            self.trial_s = float(trial_s)
            self.trial_token = cmd.token
            self.trial_active = True
            self.trial_started_s = t_s
            self.trial_deadline_s = t_s + trial_s
            page = tm.PAGE_RADIO_CFG
            return self._accept(cmd, t_s, rssi_dbm, snr_q2, tm.STATUS_STAGE_ARMED, page)

        elif op == tm.OP_CONFIRM_RADIO:
            # Valid only while listening on the staged channel.
            self.errsum |= tm.ERR_CMD_BAD_ARG
            return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG, page=tm.PAGE_RADIO_CFG)

        elif op == tm.OP_CAL_BARO_ORIGIN:
            flags = cmd.arg[0]
            if flags & ~0x03 or cmd.arg[1:] != b'\x00\x00\x00':
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG)
            if flags & 0x01:
                if self.latest_baseline_cpa is None:
                    self.errsum |= tm.ERR_SENSOR
                    return self._refuse(cmd, t_s, tm.STATUS_SUBSYSTEM_FAULT)
                self.baseline_cpa = self.latest_baseline_cpa & 0xFFFFFFFF
            if flags & 0x02:
                if self.latest_origin is None:
                    self.errsum |= tm.ERR_SENSOR
                    return self._refuse(cmd, t_s, tm.STATUS_SUBSYSTEM_FAULT)
                self.origin_lat, self.origin_lon, self.origin_h_mm = self.latest_origin

        elif op == tm.OP_SET_TRIG_CFG:
            period, pulse = struct.unpack('<HH', cmd.arg)
            if not ((period == 0 or 50 <= period <= 10000) and 100 <= pulse <= 20000):
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG)
            self.trig_period_ms, self.trig_pulse_us = period, pulse

        elif op == tm.OP_SET_BEACON:
            mode, duration, reserved = struct.unpack('<BHB', cmd.arg)
            if mode > 2 or reserved != 0:
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG)
            self.beacon_mode = mode
            self.beacon_duration_s = duration

        elif op == tm.OP_PI_CONTROL:
            action, timeout, reserved = struct.unpack('<BHB', cmd.arg)
            if action not in (1, 2) or reserved != 0:
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG)
            self.pi_action = action
            self.pi_timeout_s = timeout

        elif op == tm.OP_RESET_FSM_PAD:
            if cmd.arg_u32() != tm.RESET_PAD_MAGIC:
                self.errsum |= tm.ERR_CMD_BAD_ARG
                return self._refuse(cmd, t_s, tm.STATUS_BAD_ARG)
            self.state = PAD

        return self._accept(cmd, t_s, rssi_dbm, snr_q2, tm.STATUS_OK, page)

    # -- reply construction and transmission --------------------------------

    def config_misr32(self):
        return tm.config_misr32(tm.channel_to_freq_hz(self.ch_idx), self.sf, self.power_dbm,
                                self.epoch, self.last_cmd_seq, self.baseline_cpa,
                                self.origin_lat, self.origin_lon, self.origin_h_mm,
                                self.trig_period_ms, self.trig_pulse_us)

    def page_data(self, page_id, t_s):
        if page_id == tm.PAGE_SYS_HEALTH:
            return tm.pack_page_sys_health(self.health, self.battery_mv, self.config_misr32())
        if page_id == tm.PAGE_LINK_STATS:
            remaining_cs = min(0xFFFF, max(0, int(round(self.limiter.remaining(t_s)*100))))
            return tm.pack_page_link_stats(self.pi_rx_crc, self.pi_rx_lost, self.pi_age_ds,
                                           self.mcu_temp_c, remaining_cs)
        if page_id == tm.PAGE_RADIO_CFG:
            return tm.pack_page_radio_cfg(tm.channel_to_freq_hz(self.ch_idx), self.ch_idx,
                                          self.power_dbm, self.rx_cmd_count)
        return tm.pack_page_nav_comparison(self.gps_pred[0], self.gps_pred[1],
                                           self.imu_pred[0], self.imu_pred[1])

    def _reply(self, cmd, status, page, rssi_dbm, snr_q2, t_s):
        return tm.Reply(cmd_seq_echo=cmd.cmd_seq, epoch=self.epoch, status=status, errsum=0,
                        token_reply=cmd.token ^ tm.TOKEN_XOR, rx_rssi_dbm=_i8(rssi_dbm),
                        rx_snr_q2=_i8(snr_q2), page_id=page, data=self.page_data(page, t_s))

    def _accept(self, cmd, t_s, rssi_dbm, snr_q2, status, page):
        # Book-keeping first: the MISR covers `last_cmd_seq`, and a page built
        # for this reply must already show this command.
        self.cmd_ack_toggle ^= 1
        self.last_cmd_seq = cmd.cmd_seq
        self.accepted += 1
        reply = self._reply(cmd, status, page, rssi_dbm, snr_q2, t_s)
        return self._emit(cmd, reply, t_s, clear=bool(cmd.cmd_flags & tm.CMD_FLAG_CLEAR_ERRSUM))

    def _refuse(self, cmd, t_s, status, page=tm.PAGE_SYS_HEALTH):
        return self._emit(cmd, self._reply(cmd, status, page, -128, -128, t_s), t_s)

    def _emit(self, cmd, reply, t_s, clear=False):
        self.last_reply_channel = self.ch_idx
        reply.errsum = self.errsum
        if clear:
            self.errsum = 0
        self._remember(cmd.cmd_seq, reply)
        if not cmd.cmd_flags & tm.CMD_FLAG_REQ_REPLY:
            return None
        reserve = self.telem_airtime_s
        if self.state in (PAD, LANDED):
            reserve += self.pad_reserve_s
        if not self.limiter.allowed(t_s, self.reply_airtime_s, reserve):
            # Priority rule: a REPLY may never delay the next 1 Hz TELEM.
            self.errsum |= tm.ERR_DUTY_OVR
            self.duty_refusals += 1
            return None
        self.limiter.record(t_s, self.reply_airtime_s)
        self.replies_sent += 1
        return reply

    def _remember(self, cmd_seq, reply):
        if cmd_seq not in self.reply_cache:
            self._cache_order.append(cmd_seq)
            while len(self._cache_order) > 16:
                self.reply_cache.pop(self._cache_order.popleft(), None)
        self.reply_cache[cmd_seq] = reply
        self.last_reply = reply

    # -- timers -------------------------------------------------------------

    def poll(self, t_s):
        """Expire TRIAL_LISTEN. Returns the RETUNE_REVERTED notice, or None."""
        if not self.trial_active or t_s < self.trial_deadline_s:
            return None
        self.trial_active = False
        self.trial_ch = None
        self.trial_token = 0
        self.retunes_reverted += 1
        reply = tm.Reply(cmd_seq_echo=0, epoch=self.epoch, status=tm.STATUS_RETUNE_REVERTED,
                         errsum=self.errsum, token_reply=tm.TOKEN_XOR,
                         page_id=tm.PAGE_RADIO_CFG, data=self.page_data(tm.PAGE_RADIO_CFG, t_s))
        self.last_reply = reply
        self.last_reply_channel = self.ch_idx
        if self.limiter.allowed(t_s, self.reply_airtime_s):
            self.limiter.record(t_s, self.reply_airtime_s)
            self.replies_sent += 1
        return reply

    def set_state(self, state):
        if int(state) not in (PAD, ASCENT, DESCENT, LANDED):
            raise ValueError('unknown flight state')
        self.state = int(state)

    # -- downlink -----------------------------------------------------------

    def build_telemetry(self, t_s, seq=None, **fields):
        """The 40-byte packet this endpoint would transmit, with the v2 link bits."""
        if seq is None:
            seq = self.telemetry_seq
        self.telemetry_seq = (seq + 1) & 0xFFFF
        state_byte = (self.state & tm.STATE_PHASE_MASK)
        if self.cmd_ack_toggle:
            state_byte |= tm.STATE_CMD_TOGGLE
        if self.errsum:
            state_byte |= tm.STATE_ERRSUM_NZ
        fields.setdefault('flags', self.flags)
        return tm.Telemetry(seq=seq, t_ms=int(round(float(t_s)*1000)) & 0xFFFFFFFF,
                            state=state_byte, **fields)


# --- Ground station ----------------------------------------------------------

@dataclass
class PendingCommand:
    cmd: tm.Command
    ch_idx: int
    due_t: float | None = None
    mode: int = TX_WAIT_SLOT


@dataclass
class Retune:
    """The ground half of the two-phase Rule 14 transaction."""
    old_ch: int
    target_ch: int
    power_dbm: int
    token: int
    trial_s: int
    phase: str = 'STAGE'        # STAGE, ARMED, CONFIRM, DONE, REVERTED, TIMEOUT
    stage_seq: int | None = None
    confirm_seq: int | None = None
    deadline_s: float | None = None
    status: int | None = None


class GroundStation:
    """Ground-side controller and logger for the 1 Hz downlink and Slot R1 uplink."""

    def __init__(self, ch_idx=tm.DEFAULT_CHANNEL, sf=7, power_dbm=14, epoch=None,
                 duty_limit=GROUND_DUTY_LIMIT, window_s=GROUND_WINDOW_S,
                 mean_temperature_k=283.15, reference_pa=None, scan_mode=False,
                 max_queue=64):
        if not 0 <= int(ch_idx) < tm.CHANNEL_COUNT:
            raise ValueError('channel out of range')
        self.ch_idx = int(ch_idx)
        self.sf = int(sf)
        self.power_dbm = int(power_dbm)
        self.epoch = None if epoch is None else int(epoch) & 0xFF
        self.mean_temperature_k = float(mean_temperature_k)
        self.reference_pa = reference_pa
        self.max_queue = int(max_queue)

        self.limiter = DutyCycleLimiter(duty_limit, window_s)

        self.scanning = bool(scan_mode)
        self.locked = not self.scanning
        self._scan_index = SCAN_ORDER.index(self.ch_idx) if self.ch_idx in SCAN_ORDER else 0
        self._scan_next_t = None

        self.rx_ok = 0
        self.rx_crc_err = 0
        self.replies = 0
        self.seq_expected = None
        self.seq_gaps = 0
        self.seq_repeats = 0
        self.missing = 0

        self.series = {'t_s': [], 'pressure_pa': [], 'temperature_c': [], 'altitude_m': []}
        self.last_telem = None
        self.last_reply = None
        self.last_rx_t = None
        self.last_telem_rx_t = None
        self.last_freq_hz = None
        self.state = None
        self.errsum_nz = False
        self.cmd_ack_toggle = 0

        self.cmds_sent = 0
        self.duty_refusals = 0
        self.token_ok = 0
        self.token_bad = 0
        self.retune = None
        self.events = deque(maxlen=256)

        self._queue = deque()
        self._inflight = {}
        self._cmd_seq = 0

    # -- commands -----------------------------------------------------------

    def next_cmd_seq(self):
        """1..255, wrapping from 255 back to 1; 0 is reserved."""
        self._cmd_seq = self._cmd_seq % 255 + 1
        return self._cmd_seq

    def command(self, opcode, arg=b'\x00\x00\x00\x00', token=0x42, req_reply=True,
                epoch_target=None, flags=0):
        """Build a CMD addressed to the epoch learned from the last REPLY."""
        if epoch_target is None:
            epoch_target = self.epoch if self.epoch is not None else 0
        cmd_flags = flags | (tm.CMD_FLAG_REQ_REPLY if req_reply else 0)
        return tm.Command(cmd_seq=self.next_cmd_seq(), epoch_target=epoch_target,
                          opcode=opcode, cmd_flags=cmd_flags, token=token, arg=arg)

    def queue_command(self, cmd, ch_idx=None, due_t=None, mode=TX_WAIT_SLOT):
        """Send `cmd` in the next Slot R1, or at `due_t` when given."""
        if len(self._queue) >= self.max_queue:
            raise ValueError('command queue full')
        pending = PendingCommand(cmd, self.ch_idx if ch_idx is None else int(ch_idx),
                                 due_t, mode)
        self._queue.append(pending)
        return pending

    def next_tx(self, t_s):
        """[(Command, ch_idx, tx_mode)] whose Slot R1 window is open now."""
        out = []
        for pending in list(self._queue):
            if pending.due_t is None or t_s < pending.due_t:
                continue
            if not self.limiter.allowed(t_s, CMD_AIRTIME_S):
                self.duty_refusals += 1
                self.events.append((t_s, 'duty_refused', pending.cmd.cmd_seq))
                continue
            self.limiter.record(t_s, CMD_AIRTIME_S)
            self._queue.remove(pending)
            if len(self._inflight) >= 256:
                self._inflight.pop(next(iter(self._inflight)))     # replies never came back
            self._inflight[pending.cmd.cmd_seq] = pending.cmd
            self.cmds_sent += 1
            rt = self.retune
            if rt is not None and pending.cmd.cmd_seq == rt.stage_seq and rt.deadline_s is None:
                rt.deadline_s = t_s + rt.trial_s + 1.0
            out.append((pending.cmd, pending.ch_idx, pending.mode))
        return out

    def _schedule_after_telem(self, t_s):
        for pending in self._queue:
            if pending.due_t is None and pending.mode == TX_WAIT_SLOT \
                    and pending.ch_idx == self.ch_idx:
                pending.due_t = t_s + SLOT_R1_TX_DELAY_S

    def _drop_pending(self, ch_idx):
        for pending in list(self._queue):
            if pending.ch_idx == ch_idx:
                self._queue.remove(pending)

    # -- reception ----------------------------------------------------------

    def on_packet(self, raw, t_s, freq_hz=None, rssi_dbm=-128, snr_q2=-128):
        """Decode and account for one downlink packet; returns it or None."""
        t_s = float(t_s)
        try:
            message = tm.decode_any(raw)
        except ValueError:
            self.rx_crc_err += 1
            self.events.append((t_s, 'crc', None))
            return None
        if isinstance(message, tm.Telemetry):
            self._on_telem(message, t_s, freq_hz, rssi_dbm, snr_q2)
        elif isinstance(message, tm.Reply):
            self._on_reply(message, t_s, freq_hz, rssi_dbm, snr_q2)
        else:
            return None
        if self.scanning:
            self.lock_channel(self.ch_idx)
            self.events.append((t_s, 'locked', self.ch_idx))
        return message

    def _on_telem(self, message, t_s, freq_hz, rssi_dbm, snr_q2):
        self.rx_ok += 1
        self.last_rx_t = t_s
        self.last_telem_rx_t = t_s
        self.last_telem = message
        self.last_freq_hz = tm.channel_to_freq_hz(self.ch_idx) if freq_hz is None else int(freq_hz)
        self.state = message.state & tm.STATE_PHASE_MASK
        self.errsum_nz = bool(message.state & tm.STATE_ERRSUM_NZ)
        self.cmd_ack_toggle = 1 if message.state & tm.STATE_CMD_TOGGLE else 0

        seq = message.seq
        if self.seq_expected is None:
            self.seq_expected = (seq + 1) & 0xFFFF
        else:
            gap = (seq - self.seq_expected) & 0xFFFF
            if gap == 0:
                self.seq_expected = (seq + 1) & 0xFFFF
            elif gap < 0x8000:
                self.seq_gaps += 1
                self.missing += gap
                self.seq_expected = (seq + 1) & 0xFFFF
            else:
                self.seq_repeats += 1

        self._record_series(t_s, message)
        self._schedule_after_telem(t_s)

    def _record_series(self, t_s, message):
        altitude = message.altitude_m
        if self.reference_pa is not None and math.isfinite(message.pressure_pa) \
                and self.mean_temperature_k > 0:
            altitude = pressure_altitude(message.pressure_pa, self.reference_pa,
                                         self.mean_temperature_k)
        self.series['t_s'].append(t_s)
        self.series['pressure_pa'].append(message.pressure_pa)
        self.series['temperature_c'].append(message.temperature_c)
        self.series['altitude_m'].append(altitude)

    def _on_reply(self, reply, t_s, freq_hz, rssi_dbm, snr_q2):
        self.rx_ok += 1
        self.replies += 1
        self.last_rx_t = t_s
        self.last_reply = reply
        self.epoch = reply.epoch
        if freq_hz is not None:
            self.last_freq_hz = int(freq_hz)

        cmd = self._inflight.pop(reply.cmd_seq_echo, None) if reply.cmd_seq_echo else None
        if cmd is not None:
            if reply.token_reply == (cmd.token ^ tm.TOKEN_XOR):
                self.token_ok += 1
            else:
                self.token_bad += 1
                self.events.append((t_s, 'token', reply.cmd_seq_echo))
        self._check_retune(reply, t_s)

    # -- Rule 14 two-phase retune -------------------------------------------

    def begin_retune(self, ch_idx, power_dbm=14, token=0x42, trial_s=5):
        """Stage channel `ch_idx` on the current channel; returns the stage CMD."""
        ch_idx = int(ch_idx)
        if not 0 <= ch_idx < tm.CHANNEL_COUNT:
            raise ValueError('channel out of range')
        if not 3 <= int(trial_s) <= 15:
            raise ValueError('trial_s must be 3..15')
        if self.retune is not None and self.retune.phase in ('STAGE', 'ARMED', 'CONFIRM'):
            raise ValueError('retune already in progress')
        cmd = self.command(tm.OP_SET_RADIO_STAGE,
                           tm.pack_arg_radio_stage(ch_idx, self.sf, power_dbm, trial_s),
                           token=token)
        self.retune = Retune(old_ch=self.ch_idx, target_ch=ch_idx, power_dbm=int(power_dbm),
                             token=token, trial_s=int(trial_s), stage_seq=cmd.cmd_seq)
        self.queue_command(cmd)
        return cmd

    def _check_retune(self, reply, t_s):
        rt = self.retune
        if rt is None:
            return
        if reply.cmd_seq_echo == 0 and reply.status == tm.STATUS_RETUNE_REVERTED:
            if rt.phase in ('STAGE', 'ARMED', 'CONFIRM'):
                rt.phase = 'REVERTED'
                rt.status = reply.status
                self.ch_idx = rt.old_ch
                self.events.append((t_s, 'retune_reverted', rt.target_ch))
            return
        if reply.cmd_seq_echo == rt.stage_seq:
            rt.status = reply.status
            if reply.status == tm.STATUS_STAGE_ARMED and rt.phase == 'STAGE':
                rt.phase = 'ARMED'
                self.lock_channel(rt.target_ch)
                confirm = self.command(tm.OP_CONFIRM_RADIO, tm.pack_arg_confirm_radio(),
                                       token=rt.token)
                rt.confirm_seq = confirm.cmd_seq
                rt.phase = 'CONFIRM'
                rt.deadline_s = t_s + rt.trial_s + 1.0
                self.queue_command(confirm, ch_idx=rt.target_ch, due_t=t_s + 0.05,
                                   mode=TX_IMMEDIATE)
                self.events.append((t_s, 'retune_armed', rt.target_ch))
            elif reply.status != tm.STATUS_STAGE_ARMED:
                rt.phase = 'REVERTED'
                self.ch_idx = rt.old_ch
                self.events.append((t_s, 'retune_refused', reply.status))
        elif rt.confirm_seq is not None and reply.cmd_seq_echo == rt.confirm_seq:
            rt.status = reply.status
            if reply.status == tm.STATUS_OK:
                rt.phase = 'DONE'
                self.lock_channel(rt.target_ch)
                self.events.append((t_s, 'retune_done', rt.target_ch))
            else:
                rt.phase = 'REVERTED'
                self.ch_idx = rt.old_ch
                self.events.append((t_s, 'retune_failed', reply.status))

    def step_retune(self, t_s):
        """Give up on a retune the CanSat is about to roll back anyway; True if it timed out."""
        rt = self.retune
        if rt is None or rt.phase not in ('STAGE', 'ARMED', 'CONFIRM'):
            return False
        if rt.deadline_s is None or t_s < rt.deadline_s:
            return False
        rt.phase = 'TIMEOUT'
        self.ch_idx = rt.old_ch
        self._drop_pending(rt.target_ch)
        self.events.append((t_s, 'retune_timeout', rt.target_ch))
        return True

    # -- channel scan -------------------------------------------------------

    def start_scan(self, t_s=None):
        self.scanning = True
        self.locked = False
        self._scan_index = 0
        self._scan_next_t = None if t_s is None else float(t_s) + SCAN_DWELL_S
        self.ch_idx = SCAN_ORDER[0]
        return self.ch_idx

    def lock_channel(self, ch_idx):
        ch_idx = int(ch_idx)
        if not 0 <= ch_idx < tm.CHANNEL_COUNT:
            raise ValueError('channel out of range')
        self.ch_idx = ch_idx
        self.scanning = False
        self.locked = True
        if ch_idx in SCAN_ORDER:
            self._scan_index = SCAN_ORDER.index(ch_idx)
        return ch_idx

    def step_scanner(self, t_s):
        """Advance the play-by-ear scan as needed; returns the channel to listen on."""
        t_s = float(t_s)
        if not self.scanning:
            return self.ch_idx
        if self._scan_next_t is None:
            self._scan_index = 0
            self.ch_idx = SCAN_ORDER[0]
            self._scan_next_t = t_s + SCAN_DWELL_S
            return self.ch_idx
        while t_s >= self._scan_next_t:
            self._scan_index = (self._scan_index + 1) % len(SCAN_ORDER)
            self.ch_idx = SCAN_ORDER[self._scan_index]
            self._scan_next_t += SCAN_DWELL_S
        return self.ch_idx

    # -- status -------------------------------------------------------------

    def duty_remaining_pct(self, t_s):
        remaining = max(0.0, self.limiter.remaining(t_s))
        budget = self.limiter.duty_limit*self.limiter.window_s
        return 0 if budget <= 0 else min(100, int(round(100*remaining/budget)))

    def bridge_state(self):
        if self.retune is not None and self.retune.phase in ('ARMED', 'CONFIRM'):
            return BRIDGE_RETUNE_TRIAL
        if self.scanning:
            return BRIDGE_SCAN
        return BRIDGE_TX_ARMED if self._queue else BRIDGE_LOCKED

    def status(self, t_s):
        return GndStatus(tick_us=int(round(float(t_s)*1e6)) & 0xFFFFFFFF,
                         freq_hz=tm.channel_to_freq_hz(self.ch_idx), ch_idx=self.ch_idx,
                         sf=self.sf, power_dbm=self.power_dbm,
                         bridge_state=self.bridge_state(),
                         errsum=tm.ERR_DUTY_OVR if self.duty_refusals else 0,
                         rx_ok=min(0xFFFF, self.rx_ok), rx_crc_err=min(0xFFFF, self.rx_crc_err),
                         tx_sent=min(0xFFFF, self.cmds_sent),
                         duty_rem_pct=self.duty_remaining_pct(t_s))

    def set_pad_reference(self, pressure_pa, temperature_c=None, mean_temperature_k=None):
        """Pad pressure baseline for the mission series; temperature in degC."""
        self.reference_pa = float(pressure_pa)
        if mean_temperature_k is not None:
            self.mean_temperature_k = float(mean_temperature_k)
        elif temperature_c is not None and math.isfinite(temperature_c):
            self.mean_temperature_k = float(temperature_c) + 273.15
