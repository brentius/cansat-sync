"""GPL-3.0-only. CS-AIR v2 ground bridge framing, flight responder and ground station."""
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cansat import ground as gd  # noqa: E402
from cansat import link  # noqa: E402
from cansat import telemetry as tm  # noqa: E402
from cansat.atmosphere import pressure_altitude  # noqa: E402


def pump(endpoint, station, t_s, rssi=-70, snr=28):
    """Run one TDD superframe: TELEM down, Slot R1 CMD up, Slot T2 REPLY down.

    The endpoint is silent during TRIAL_LISTEN, as the real CanSat is.
    """
    if not endpoint.trial_listening:
        endpoint.on_telem_tx_start(t_s)
        telem = endpoint.build_telemetry(t_s, pressure_pa=101325.0, temperature_c=21.0,
                                         altitude_m=0.0)
        station.on_packet(tm.encode(telem), t_s + gd.TELEM_AIRTIME_S,
                          freq_hz=tm.channel_to_freq_hz(endpoint.ch_idx))
    station.step_retune(t_s + 0.02)
    station.step_scanner(t_s + 0.02)
    for cmd, ch, _mode in station.next_tx(t_s + 0.1):
        reply = endpoint.receive(tm.encode_cmd(cmd), t_s + 0.1, rssi, snr, ch_idx=ch)
        if reply is not None:
            station.on_packet(tm.encode_reply(reply), t_s + gd.SLOT_T2_START_S + 0.005,
                              freq_hz=tm.channel_to_freq_hz(endpoint.ch_idx))


class SuperframeTiming(unittest.TestCase):
    def test_constants_match_the_spec(self):
        self.assertAlmostEqual(gd.SLOT_R1_START_S, 0.085)
        self.assertAlmostEqual(gd.SLOT_R1_END_PAD_S, 0.235)
        self.assertAlmostEqual(gd.SLOT_R1_END_FLIGHT_S, 0.165)
        self.assertAlmostEqual(gd.SLOT_R1_TX_DELAY_S, 0.012)
        self.assertAlmostEqual(gd.SLOT_T2_START_S, 0.240)
        self.assertEqual(gd.SCAN_ORDER, (4, 0, 8, 1, 2, 3, 5, 6, 7))
        self.assertAlmostEqual(gd.SCAN_DWELL_S, 1.15)
        self.assertAlmostEqual(gd.TELEM_AIRTIME_S, 0.082176)
        self.assertAlmostEqual(gd.CMD_AIRTIME_S, 0.041216)
        self.assertAlmostEqual(gd.REPLY_AIRTIME_S, 0.051456)

    def test_window_bounds_follow_the_flight_state(self):
        endpoint = gd.CanSatAirEndpoint()
        self.assertIsNone(endpoint.rx_window_bounds())
        endpoint.on_telem_tx_start(10.0)
        self.assertEqual(endpoint.rx_window_bounds(), (10.085, 10.235))
        self.assertFalse(endpoint.rx_window_open(10.08))
        self.assertTrue(endpoint.rx_window_open(10.10))
        self.assertTrue(endpoint.rx_window_open(10.235))
        self.assertFalse(endpoint.rx_window_open(10.236))

        endpoint.set_state(gd.ASCENT)
        self.assertEqual(endpoint.rx_window_bounds(), (10.085, 10.165))
        self.assertFalse(endpoint.rx_window_open(10.20))

    def test_tx_done_anchors_the_superframe_at_the_telem_start(self):
        endpoint = gd.CanSatAirEndpoint()
        endpoint.on_telem_tx_done(10.0 + gd.TELEM_AIRTIME_S)
        self.assertAlmostEqual(endpoint.superframe_t0, 10.0, places=9)
        self.assertAlmostEqual(endpoint.rx_window_bounds()[0], 10.085, places=9)


class BridgeFraming(unittest.TestCase):
    def test_ids_and_sizes(self):
        self.assertEqual((gd.GND_RX_ID, gd.GND_STATUS_ID, gd.GND_TX_CMD_ID, gd.GND_CFG_ID),
                         (0x40, 0x41, 0xC0, 0xC1))
        self.assertEqual(len(gd.GndStatus().pack()), 20)
        self.assertEqual(len(gd.GndCfg().pack()), 8)
        self.assertEqual(len(gd.GndTxCmd().pack()), 16)
        self.assertEqual(len(gd.GndRx(raw=b'\x00'*tm.PACKET_SIZE).pack()),
                         gd.GndRx.HEADER.size + tm.PACKET_SIZE)
        self.assertEqual(len(gd.GndRx(raw=b'\x00'*tm.REPLY_SIZE).pack()),
                         gd.GndRx.HEADER.size + tm.REPLY_SIZE)

    def test_message_round_trips(self):
        rx = gd.GndRx(rx_tick_us=123456, freq_hz=869_525_000, rssi_dbm=-91, snr_q2=17,
                      rx_flags=3, raw=bytes(range(tm.PACKET_SIZE)))
        self.assertEqual(gd.GndRx.unpack(rx.pack()), rx)

        status = gd.GndStatus(tick_us=99, freq_hz=869_587_500, ch_idx=8, sf=7, power_dbm=14,
                              bridge_state=gd.BRIDGE_TX_ARMED, errsum=0x10, rx_ok=600,
                              rx_crc_err=3, tx_sent=41, duty_rem_pct=88)
        self.assertEqual(gd.GndStatus.unpack(status.pack()), status)

        cfg = gd.GndCfg(ch_idx=0, sf=9, power_dbm=-3, scan_mode=1, reserved=7)
        self.assertEqual(gd.GndCfg.unpack(cfg.pack()), cfg)

        cmd = tm.Command(cmd_seq=5, epoch_target=2, opcode=tm.OP_SET_BEACON,
                         token=0x42, arg=tm.pack_arg_beacon(1, 60))
        tx = gd.GndTxCmd.from_command(cmd, tx_mode=gd.TX_IMMEDIATE, target_ch=8)
        self.assertEqual(gd.GndTxCmd.unpack(tx.pack()), tx)
        self.assertEqual(gd.GndTxCmd.unpack(tx.pack()).command(), cmd)

    def test_streaming_decoder_handles_any_chunking(self):
        cfg = gd.GndCfg(ch_idx=8, scan_mode=1)
        status = gd.GndStatus(ch_idx=8, rx_ok=12)
        wire = gd.encode_bridge_frame(cfg, seq=1) + gd.encode_bridge_frame(status, seq=2)
        decoder = gd.BridgeDecoder()
        got = []
        for byte in wire:
            got.extend(decoder.feed(bytes((byte,))))
        self.assertEqual(len(got), 2)
        self.assertEqual(got[0], cfg)
        self.assertEqual(got[1], status)
        self.assertEqual((got[0].seq, got[1].seq), (1, 2))
        self.assertEqual(decoder.frames, 2)
        self.assertEqual(decoder.stats()['crc'], 0)

    def test_corruption_is_counted_and_dropped(self):
        wire = bytearray(gd.encode_bridge_frame(gd.GndStatus()))
        wire[-3] ^= 0x01
        decoder = gd.BridgeDecoder()
        self.assertEqual(decoder.feed(bytes(wire)), [])
        stats = decoder.stats()
        self.assertGreaterEqual(stats['crc'] + stats['stuffing'] + stats['short']
                                + stats['too_long'], 1)
        self.assertEqual(decoder.frames, 0)

    def test_unknown_id_and_wrong_length_are_counted(self):
        decoder = gd.BridgeDecoder()
        self.assertEqual(decoder.feed(link.frame(0x99, 0, b'\x01')), [])
        self.assertEqual(decoder.bad_id, 1)
        self.assertEqual(decoder.feed(link.frame(gd.GND_STATUS_ID, 0, b'\x00'*19)), [])
        self.assertEqual(decoder.bad_length, 1)
        self.assertEqual(decoder.frames, 0)


class EndpointCommands(unittest.TestCase):
    def setUp(self):
        self.endpoint = gd.CanSatAirEndpoint(epoch=3)
        self.endpoint.on_telem_tx_start(0.0)

    def send(self, cmd, t_s=0.10, **kwargs):
        return self.endpoint.receive(tm.encode_cmd(cmd), t_s, -70, 28, **kwargs)

    def test_ping_returns_the_requested_page_and_the_held_out_token(self):
        cmd = tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_PING, token=0x42,
                         arg=tm.pack_arg_ping(tm.PAGE_RADIO_CFG))
        reply = self.send(cmd)
        self.assertEqual(reply.cmd_seq_echo, 1)
        self.assertEqual(reply.epoch, 3)
        self.assertEqual(reply.status, tm.STATUS_OK)
        self.assertEqual(reply.page_id, tm.PAGE_RADIO_CFG)
        self.assertEqual(reply.token_reply, 0x42 ^ tm.TOKEN_XOR)
        self.assertEqual(reply.rx_rssi_dbm, -70)
        self.assertEqual(reply.rx_snr_q2, 28)
        page = tm.unpack_page_radio_cfg(reply.data)
        self.assertEqual(page['frequency_hz'], tm.channel_to_freq_hz(tm.DEFAULT_CHANNEL))
        self.assertEqual(page['ch_idx'], tm.DEFAULT_CHANNEL)
        self.assertEqual(page['power_dbm'], 14)
        self.assertEqual(page['rx_cmd_count'], 1)
        self.assertEqual(self.endpoint.cmd_ack_toggle, 1)

    def test_all_four_pages_are_served(self):
        for page in range(4):
            cmd = tm.Command(cmd_seq=page + 1, epoch_target=3, opcode=tm.OP_PING,
                             arg=tm.pack_arg_ping(page))
            reply = self.send(cmd, t_s=0.10 + 0.001*page)
            self.assertEqual(reply.page_id, page)
            self.assertEqual(len(reply.data), 8)

    def test_sys_health_page_carries_the_digest(self):
        cmd = tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_PING,
                         arg=tm.pack_arg_ping(tm.PAGE_SYS_HEALTH))
        reply = self.send(cmd)
        self.assertEqual(tm.unpack_page_sys_health(reply.data)['misr32'],
                         self.endpoint.config_misr32())

    def test_outside_the_window_nothing_is_heard(self):
        cmd = tm.Command(cmd_seq=1, epoch_target=3)
        self.assertIsNone(self.send(cmd, t_s=0.05))
        self.assertIsNone(self.send(cmd, t_s=0.30))
        self.assertEqual(self.endpoint.rx_outside_window, 2)
        self.assertEqual(self.endpoint.rx_cmd_count, 0)

    def test_wrong_channel_is_ignored(self):
        cmd = tm.Command(cmd_seq=1, epoch_target=3)
        self.assertIsNone(self.send(cmd, ch_idx=8))
        self.assertEqual(self.endpoint.rx_wrong_channel, 1)

    def test_bad_crc_latches_the_radio_error_bit(self):
        wire = bytearray(tm.encode_cmd(tm.Command(epoch_target=3)))
        wire[3] ^= 0x01
        self.assertIsNone(self.endpoint.receive(bytes(wire), 0.10))
        self.assertTrue(self.endpoint.errsum & tm.ERR_RADIO_RX_CRC)
        self.assertEqual(self.endpoint.rx_crc_err, 1)

    def test_epoch_gate(self):
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=2, opcode=tm.OP_SET_BEACON,
                                     arg=tm.pack_arg_beacon(1, 10)))
        self.assertEqual(reply.status, tm.STATUS_EPOCH_MISMATCH)
        self.assertTrue(self.endpoint.errsum & tm.ERR_CONTRACT)
        self.assertEqual(self.endpoint.beacon_mode, 0)
        self.assertEqual(self.endpoint.cmd_ack_toggle, 0)
        self.assertEqual(self.endpoint.last_cmd_seq, 0)

    def test_ping_accepts_the_epoch_zero_wildcard(self):
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=0))
        self.assertEqual(reply.status, tm.STATUS_OK)

    def test_flight_phase_contract_refuses_in_flight(self):
        self.endpoint.set_state(gd.DESCENT)
        self.endpoint.on_telem_tx_start(0.0)
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_SET_BEACON,
                                     arg=tm.pack_arg_beacon(1, 10)), t_s=0.12)
        self.assertEqual(reply.status, tm.STATUS_CONTRACT_VIOLATION)
        self.assertTrue(self.endpoint.errsum & tm.ERR_CONTRACT)
        self.assertEqual(self.endpoint.beacon_mode, 0)
        # PING is legal in every state.
        reply = self.send(tm.Command(cmd_seq=2, epoch_target=3))
        self.assertEqual(reply.status, tm.STATUS_OK)

    def test_unknown_opcode_and_bad_argument(self):
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=3, opcode=0x7F))
        self.assertEqual(reply.status, tm.STATUS_UNKNOWN_OPCODE)
        self.assertTrue(self.endpoint.errsum & tm.ERR_CMD_BAD_ARG)

        reply = self.send(tm.Command(cmd_seq=2, epoch_target=3, opcode=tm.OP_SET_RADIO_STAGE,
                                     arg=bytes((9, 7, 14, 5))))
        self.assertEqual(reply.status, tm.STATUS_BAD_ARG)

    def test_duplicate_sequence_replays_without_side_effects(self):
        first = self.send(tm.Command(cmd_seq=5, epoch_target=3, opcode=tm.OP_SET_BEACON,
                                     token=0x11, arg=tm.pack_arg_beacon(1, 10)))
        self.assertEqual(first.status, tm.STATUS_OK)
        self.assertEqual(self.endpoint.beacon_mode, 1)
        self.assertEqual(self.endpoint.cmd_ack_toggle, 1)

        again = self.send(tm.Command(cmd_seq=5, epoch_target=3, opcode=tm.OP_SET_BEACON,
                                     token=0x22, arg=tm.pack_arg_beacon(2, 99)),
                          t_s=0.12)
        self.assertEqual(again, first)
        self.assertEqual(self.endpoint.beacon_mode, 1)
        self.assertEqual(self.endpoint.cmd_ack_toggle, 1)
        self.assertEqual(self.endpoint.replays, 1)

    def test_sequence_gap_latches(self):
        self.send(tm.Command(cmd_seq=5, epoch_target=3))
        reply = self.send(tm.Command(cmd_seq=9, epoch_target=3), t_s=0.12)
        self.assertEqual(reply.status, tm.STATUS_OK)
        self.assertTrue(self.endpoint.errsum & tm.ERR_CMD_SEQ_GAP)
        self.assertTrue(reply.errsum & tm.ERR_CMD_SEQ_GAP)
        self.assertEqual(self.endpoint.last_cmd_seq, 9)

    def test_clear_errsum_snapshots_then_clears(self):
        self.send(tm.Command(cmd_seq=1, epoch_target=2))           # epoch mismatch
        self.assertTrue(self.endpoint.errsum)
        reply = self.send(tm.Command(cmd_seq=2, epoch_target=3,
                                     cmd_flags=tm.CMD_FLAG_REQ_REPLY | tm.CMD_FLAG_CLEAR_ERRSUM))
        self.assertTrue(reply.errsum & tm.ERR_CONTRACT)
        self.assertEqual(self.endpoint.errsum, 0)

    def test_duty_limiter_refuses_the_reply_but_not_the_command(self):
        endpoint = gd.CanSatAirEndpoint(epoch=3, duty_limit=1e-6)
        endpoint.on_telem_tx_start(0.0)
        cmd = tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_SET_BEACON,
                         arg=tm.pack_arg_beacon(2, 5))
        self.assertIsNone(endpoint.receive(tm.encode_cmd(cmd), 0.10))
        self.assertTrue(endpoint.errsum & tm.ERR_DUTY_OVR)
        self.assertEqual(endpoint.duty_refusals, 1)
        self.assertEqual(endpoint.replies_sent, 0)
        # The command itself still executed and the reply was cached.
        self.assertEqual(endpoint.beacon_mode, 2)
        self.assertEqual(endpoint.last_reply.status, tm.STATUS_OK)

    def test_cal_baro_origin_needs_a_valid_sample(self):
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_CAL_BARO_ORIGIN,
                                     arg=tm.pack_arg_cal_baro_origin(True, False)))
        self.assertEqual(reply.status, tm.STATUS_SUBSYSTEM_FAULT)
        self.assertTrue(self.endpoint.errsum & tm.ERR_SENSOR)

        before = self.endpoint.config_misr32()
        self.endpoint.latest_baseline_cpa = 10_132_500
        self.endpoint.latest_origin = (-1_234_567, 51_234_567, 52_000)
        reply = self.send(tm.Command(cmd_seq=2, epoch_target=3, opcode=tm.OP_CAL_BARO_ORIGIN,
                                     arg=tm.pack_arg_cal_baro_origin(True, True)), t_s=0.12)
        self.assertEqual(reply.status, tm.STATUS_OK)
        self.assertEqual(self.endpoint.baseline_cpa, 10_132_500)
        self.assertEqual(self.endpoint.origin_lat, -1_234_567)
        self.assertNotEqual(self.endpoint.config_misr32(), before)

    def test_trigger_beacon_and_pi_commands(self):
        self.assertEqual(self.send(tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_SET_TRIG_CFG,
                                              arg=tm.pack_arg_trig_cfg(250, 700))).status,
                         tm.STATUS_OK)
        self.assertEqual((self.endpoint.trig_period_ms, self.endpoint.trig_pulse_us), (250, 700))

        self.assertEqual(self.send(tm.Command(cmd_seq=2, epoch_target=3, opcode=tm.OP_SET_BEACON,
                                              arg=tm.pack_arg_beacon(2, 30)),
                                   t_s=0.11).status, tm.STATUS_OK)
        self.assertEqual((self.endpoint.beacon_mode, self.endpoint.beacon_duration_s), (2, 30))

        self.assertEqual(self.send(tm.Command(cmd_seq=3, epoch_target=3, opcode=tm.OP_PI_CONTROL,
                                              arg=tm.pack_arg_pi_control(2, 45)),
                                   t_s=0.12).status, tm.STATUS_OK)
        self.assertEqual((self.endpoint.pi_action, self.endpoint.pi_timeout_s), (2, 45))

    def test_out_of_range_arguments_are_refused(self):
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_SET_TRIG_CFG,
                                     arg=struct.pack('<HH', 0, 0)))
        self.assertEqual(reply.status, tm.STATUS_BAD_ARG)
        reply = self.send(tm.Command(cmd_seq=2, epoch_target=3, opcode=tm.OP_PI_CONTROL,
                                     arg=struct.pack('<BHB', 3, 30, 0)), t_s=0.11)
        self.assertEqual(reply.status, tm.STATUS_BAD_ARG)
        reply = self.send(tm.Command(cmd_seq=3, epoch_target=3, opcode=tm.OP_SET_BEACON,
                                     arg=struct.pack('<BHB', 0, 10, 1)), t_s=0.12)
        self.assertEqual(reply.status, tm.STATUS_BAD_ARG)

    def test_reset_fsm_only_from_landed(self):
        self.endpoint.set_state(gd.LANDED)
        self.endpoint.on_telem_tx_start(0.0)
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=3, opcode=tm.OP_RESET_FSM_PAD,
                                     arg=tm.pack_arg_reset_pad()))
        self.assertEqual(reply.status, tm.STATUS_OK)
        self.assertEqual(self.endpoint.state, gd.PAD)

        self.assertEqual(self.send(tm.Command(cmd_seq=2, epoch_target=3,
                                              opcode=tm.OP_RESET_FSM_PAD,
                                              arg=tm.pack_arg_reset_pad()), t_s=0.12).status,
                         tm.STATUS_CONTRACT_VIOLATION)

    def test_telemetry_carries_the_link_bits(self):
        plain = tm.decode(tm.encode(self.endpoint.build_telemetry(1.5)))
        self.assertEqual(plain.t_ms, 1500)
        self.assertEqual(plain.state & tm.STATE_PHASE_MASK, gd.PAD)
        self.assertFalse(plain.state & tm.STATE_CMD_TOGGLE)

        self.send(tm.Command(cmd_seq=1, epoch_target=3))
        self.endpoint.errsum |= tm.ERR_SENSOR
        flagged = tm.decode(tm.encode(self.endpoint.build_telemetry(2.5)))
        self.assertTrue(flagged.state & tm.STATE_CMD_TOGGLE)
        self.assertTrue(flagged.state & tm.STATE_ERRSUM_NZ)

    def test_persist_flag_does_not_change_the_wire_contract(self):
        reply = self.send(tm.Command(cmd_seq=1, epoch_target=3,
                                     cmd_flags=tm.CMD_FLAG_REQ_REPLY | tm.CMD_FLAG_PERSIST))
        self.assertEqual(reply.status, tm.STATUS_OK)


class Retune(unittest.TestCase):
    def test_stage_then_confirm_commits_the_new_channel(self):
        endpoint = gd.CanSatAirEndpoint(epoch=3, ch_idx=4)
        station = gd.GroundStation(epoch=3)
        stage = station.begin_retune(8, power_dbm=14, token=0x42, trial_s=5)
        self.assertEqual(stage.opcode, tm.OP_SET_RADIO_STAGE)
        self.assertEqual(stage.epoch_target, 3)

        pump(endpoint, station, 0.0)
        self.assertTrue(endpoint.trial_listening)
        self.assertEqual(endpoint.listening_channel, 8)
        self.assertEqual(endpoint.trial_token, 0x42)
        self.assertEqual(station.retune.phase, 'CONFIRM')
        self.assertEqual(station.ch_idx, 8)
        self.assertEqual(station.last_reply.status, tm.STATUS_STAGE_ARMED)

        pump(endpoint, station, 1.0)
        self.assertFalse(endpoint.trial_listening)
        self.assertEqual(endpoint.ch_idx, 8)
        self.assertEqual(endpoint.power_dbm, 14)
        self.assertEqual(endpoint.retunes_committed, 1)
        self.assertEqual(station.retune.phase, 'DONE')
        self.assertEqual(station.token_ok, 2)
        self.assertEqual(station.token_bad, 0)

        pump(endpoint, station, 2.0)
        self.assertEqual(station.last_freq_hz, tm.channel_to_freq_hz(8))
        self.assertEqual(station.last_telem.seq, endpoint.telemetry_seq - 1)

    def test_unconfirmed_trial_reverts_on_the_old_channel(self):
        endpoint = gd.CanSatAirEndpoint(epoch=5)
        endpoint.on_telem_tx_start(10.0)
        cmd = tm.Command(cmd_seq=1, epoch_target=5, opcode=tm.OP_SET_RADIO_STAGE, token=0x99,
                         arg=tm.pack_arg_radio_stage(0, 7, 14, 3))
        reply = endpoint.receive(tm.encode_cmd(cmd), 10.1)
        self.assertEqual(reply.status, tm.STATUS_STAGE_ARMED)
        self.assertEqual(endpoint.ch_idx, 4)
        self.assertIsNone(endpoint.poll(13.09))
        notice = endpoint.poll(13.1)
        self.assertEqual(notice.status, tm.STATUS_RETUNE_REVERTED)
        self.assertEqual(notice.cmd_seq_echo, 0)
        self.assertFalse(endpoint.trial_listening)
        self.assertEqual(endpoint.ch_idx, 4)
        self.assertEqual(endpoint.retunes_reverted, 1)
        self.assertEqual(endpoint.replies_sent, 2)

    def test_confirm_with_the_wrong_token_is_refused(self):
        endpoint = gd.CanSatAirEndpoint(epoch=5)
        endpoint.on_telem_tx_start(0.0)
        stage = tm.Command(cmd_seq=1, epoch_target=5, opcode=tm.OP_SET_RADIO_STAGE, token=0x42,
                           arg=tm.pack_arg_radio_stage(8, 7, 14, 5))
        endpoint.receive(tm.encode_cmd(stage), 0.10)
        confirm = tm.Command(cmd_seq=2, epoch_target=5, opcode=tm.OP_CONFIRM_RADIO, token=0x43,
                             arg=tm.pack_arg_confirm_radio())
        reply = endpoint.receive(tm.encode_cmd(confirm), 1.0, ch_idx=8)
        self.assertEqual(reply.status, tm.STATUS_BAD_ARG)
        self.assertTrue(endpoint.trial_listening)
        self.assertEqual(endpoint.ch_idx, 4)

    def test_confirm_outside_trial_is_refused(self):
        endpoint = gd.CanSatAirEndpoint(epoch=5)
        endpoint.on_telem_tx_start(0.0)
        confirm = tm.Command(cmd_seq=1, epoch_target=5, opcode=tm.OP_CONFIRM_RADIO,
                             arg=tm.pack_arg_confirm_radio())
        reply = endpoint.receive(tm.encode_cmd(confirm), 0.10)
        self.assertEqual(reply.status, tm.STATUS_BAD_ARG)

    def test_ground_times_out_and_returns_to_the_old_channel(self):
        endpoint = gd.CanSatAirEndpoint(epoch=3)
        station = gd.GroundStation(epoch=3)
        station.begin_retune(8, token=0x42, trial_s=3)
        pump(endpoint, station, 0.0)
        self.assertEqual(station.retune.phase, 'CONFIRM')
        self.assertEqual(station.ch_idx, 8)
        self.assertTrue(station.step_retune(100.0))
        self.assertEqual(station.retune.phase, 'TIMEOUT')
        self.assertEqual(station.ch_idx, 4)
        self.assertFalse(station.step_retune(200.0))

    def test_retune_argument_checks(self):
        station = gd.GroundStation(epoch=3)
        with self.assertRaises(ValueError):
            station.begin_retune(9)
        with self.assertRaises(ValueError):
            station.begin_retune(8, trial_s=2)
        station.begin_retune(8, trial_s=5)
        with self.assertRaises(ValueError):
            station.begin_retune(0)


class GroundReception(unittest.TestCase):
    def test_series_and_sequence_gaps(self):
        station = gd.GroundStation(reference_pa=101325.0)
        for seq in (10, 11, 13):
            station.on_packet(tm.encode(tm.Telemetry(seq=seq, pressure_pa=101325.0,
                                                     temperature_c=21.0)), float(seq))
        self.assertEqual(station.rx_ok, 3)
        self.assertEqual(station.seq_gaps, 1)
        self.assertEqual(station.missing, 1)
        self.assertEqual(len(station.series['t_s']), 3)
        self.assertEqual(station.series['t_s'][-1], 13.0)
        self.assertAlmostEqual(station.series['altitude_m'][0], 0.0, places=6)
        self.assertEqual(station.last_telem.seq, 13)

        station.on_packet(tm.encode(tm.Telemetry(seq=13)), 14.0)
        self.assertEqual(station.seq_repeats, 1)

    def test_altitude_comes_from_the_pressure_reference(self):
        station = gd.GroundStation(reference_pa=101325.0, mean_temperature_k=283.15)
        station.on_packet(tm.encode(tm.Telemetry(seq=1, pressure_pa=90000.0,
                                                 temperature_c=5.0)), 1.0)
        expected = pressure_altitude(90000.0, 101325.0, 283.15)
        self.assertAlmostEqual(station.series['altitude_m'][0], expected, places=9)
        self.assertGreater(expected, 0)

        station.set_pad_reference(100000.0, temperature_c=15.0)
        self.assertAlmostEqual(station.mean_temperature_k, 288.15, places=9)

    def test_bad_packets_are_counted_not_raised(self):
        station = gd.GroundStation()
        self.assertIsNone(station.on_packet(b'\x00'*40, 0.0))
        self.assertIsNone(station.on_packet(b'', 0.1))
        self.assertEqual(station.rx_crc_err, 2)
        self.assertEqual(station.rx_ok, 0)

    def test_slot_r1_delay_and_token_check(self):
        endpoint = gd.CanSatAirEndpoint(epoch=3)
        station = gd.GroundStation(epoch=3)
        cmd = station.command(tm.OP_PING, tm.pack_arg_ping(), token=0x37)
        pending = station.queue_command(cmd)

        endpoint.on_telem_tx_start(0.0)
        station.on_packet(tm.encode(endpoint.build_telemetry(0.0)), gd.TELEM_AIRTIME_S)
        self.assertAlmostEqual(pending.due_t, gd.TELEM_AIRTIME_S + gd.SLOT_R1_TX_DELAY_S, places=9)
        self.assertEqual(station.next_tx(gd.TELEM_AIRTIME_S + 0.005), [])
        self.assertEqual(station.bridge_state(), gd.BRIDGE_TX_ARMED)

        sent = station.next_tx(0.10)
        self.assertEqual(len(sent), 1)
        self.assertEqual(sent[0][0], cmd)
        self.assertEqual(station.cmds_sent, 1)
        self.assertIn(cmd.cmd_seq, station._inflight)

        reply = endpoint.receive(tm.encode_cmd(cmd), 0.10)
        station.on_packet(tm.encode_reply(reply), gd.SLOT_T2_START_S)
        self.assertEqual(station.token_ok, 1)
        self.assertEqual(station.token_bad, 0)
        self.assertEqual(station.epoch, 3)

    def test_epoch_is_learned_from_the_first_reply(self):
        endpoint = gd.CanSatAirEndpoint(epoch=9)
        station = gd.GroundStation()
        self.assertEqual(station.command(tm.OP_PING).epoch_target, 0)
        station.queue_command(station.command(tm.OP_PING))
        pump(endpoint, station, 0.0)
        self.assertEqual(station.epoch, 9)
        self.assertEqual(station.command(tm.OP_PING).epoch_target, 9)

    def test_scan_order_and_lock(self):
        station = gd.GroundStation(scan_mode=True)
        self.assertTrue(station.scanning)
        self.assertEqual(station.step_scanner(0.0), 4)
        self.assertEqual(station.step_scanner(1.14), 4)
        self.assertEqual(station.step_scanner(1.15), 0)
        self.assertEqual(station.step_scanner(2.30), 8)
        self.assertEqual(station.ch_idx, 8)
        station.on_packet(tm.encode(tm.Telemetry(seq=1)), 2.31)
        self.assertFalse(station.scanning)
        self.assertTrue(station.locked)
        self.assertEqual(station.step_scanner(100.0), 8)

    def test_manual_scan_restart(self):
        station = gd.GroundStation(ch_idx=2)
        station.start_scan(5.0)
        self.assertEqual(station.ch_idx, 4)
        self.assertEqual(station.step_scanner(5.0), 4)
        self.assertEqual(station.step_scanner(6.15), 0)
        self.assertTrue(station.scanning)

    def test_status_message(self):
        station = gd.GroundStation(epoch=3, ch_idx=8)
        status = station.status(1.5)
        self.assertIsInstance(status, gd.GndStatus)
        self.assertEqual(status.ch_idx, 8)
        self.assertEqual(status.freq_hz, tm.channel_to_freq_hz(8))
        self.assertEqual(status.bridge_state, gd.BRIDGE_LOCKED)
        self.assertEqual(len(status.pack()), 20)
        self.assertTrue(0 <= status.duty_rem_pct <= 100)

        station.begin_retune(0, token=0x42, trial_s=5)
        self.assertEqual(station.bridge_state(), gd.BRIDGE_TX_ARMED)
        station.start_scan(2.0)
        self.assertEqual(station.bridge_state(), gd.BRIDGE_SCAN)

    def test_ground_duty_refusal(self):
        station = gd.GroundStation(epoch=3, duty_limit=1e-6)
        station.queue_command(station.command(tm.OP_PING), due_t=0.0)
        self.assertEqual(station.next_tx(1.0), [])
        self.assertEqual(station.duty_refusals, 1)


if __name__ == '__main__':
    unittest.main()
