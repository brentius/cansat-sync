"""GPL-3.0-only. Telemetry packet codec."""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cansat import telemetry as tm  # noqa: E402

# Field -> quantisation step of the packet.
STEPS = dict(pressure_pa=1.0, temperature_c=0.01, altitude_m=0.1, gps_e=0.1, gps_n=0.1, gps_u=0.1,
             trn_e=0.1, trn_n=0.1, trn_major_m=0.1, trn_minor_m=0.1, protection_m=0.5,
             pred_e=0.1, pred_n=0.1, time_to_go_s=0.2, pred_major_m=0.5, pred_minor_m=0.5,
             battery_v=0.01)


def sample(rng):
    return tm.Telemetry(
        seq=rng.randrange(65536), t_ms=rng.randrange(2**32), state=rng.randrange(4),
        flags=tm.FLAG_GPS_VALID | tm.FLAG_TRN_VALID,
        pressure_pa=rng.uniform(95000, 104000), temperature_c=rng.uniform(-10, 35),
        altitude_m=rng.uniform(-20, 420), gps_e=rng.uniform(-900, 900), gps_n=rng.uniform(-900, 900),
        gps_u=rng.uniform(-20, 420), trn_e=rng.uniform(-900, 900), trn_n=rng.uniform(-900, 900),
        trn_major_m=rng.uniform(0, 25), trn_minor_m=rng.uniform(0, 25), trn_angle_rad=rng.uniform(0, math.pi),
        protection_m=rng.uniform(0, 120), landmarks=rng.randrange(60),
        pred_e=rng.uniform(-900, 900), pred_n=rng.uniform(-900, 900), time_to_go_s=rng.uniform(0, 45),
        pred_major_m=rng.uniform(0, 120), pred_minor_m=rng.uniform(0, 120),
        pred_angle_rad=rng.uniform(0, math.pi), battery_v=rng.uniform(3.0, 4.2))


class Codec(unittest.TestCase):
    def test_size_is_forty_bytes(self):
        self.assertEqual(tm.PACKET_SIZE, 40)
        self.assertEqual(len(tm.encode(tm.Telemetry())), 40)

    def test_crc_check_value(self):
        self.assertEqual(tm.crc16(b'123456789'), 0x29B1)

    def test_round_trip_within_half_a_step(self):
        rng = random.Random(1)
        for _ in range(500):
            sent = sample(rng)
            got = tm.decode(tm.encode(sent))
            for name in ('seq', 't_ms', 'state', 'flags', 'landmarks'):
                self.assertEqual(getattr(got, name), getattr(sent, name), name)
            for name, step in STEPS.items():
                self.assertLessEqual(abs(getattr(got, name) - getattr(sent, name)), step/2 + 1e-9, name)
            for name in ('trn_angle_rad', 'pred_angle_rad'):
                error = (getattr(got, name) - getattr(sent, name) + math.pi/2) % math.pi - math.pi/2
                self.assertLessEqual(abs(error), math.pi/512 + 1e-12, name)

    def test_missing_values_survive(self):
        got = tm.decode(tm.encode(tm.Telemetry(seq=7, pressure_pa=101325.0)))
        self.assertEqual(got.pressure_pa, 101325.0)
        for name in STEPS:
            if name != 'pressure_pa':
                self.assertTrue(math.isnan(getattr(got, name)), name)

    def test_out_of_range_saturates_without_aliasing_missing(self):
        got = tm.decode(tm.encode(tm.Telemetry(gps_e=1e6, gps_n=-1e6, trn_major_m=1e3, pressure_pa=2e5,
                                               temperature_c=-1e4, battery_v=9.0, time_to_go_s=1e3)))
        self.assertAlmostEqual(got.gps_e, 3276.7)
        self.assertAlmostEqual(got.gps_n, -3276.7)
        self.assertAlmostEqual(got.trn_major_m, 25.4)
        self.assertEqual(got.pressure_pa, 50000 + 0xFFFE)
        self.assertAlmostEqual(got.temperature_c, -327.67)
        self.assertAlmostEqual(got.battery_v, 5.04)
        self.assertAlmostEqual(got.time_to_go_s, 50.8)

    def test_every_single_bit_error_is_rejected(self):
        packet = tm.encode(sample(random.Random(2)))
        for bit in range(len(packet)*8):
            damaged = bytearray(packet)
            damaged[bit//8] ^= 1 << (bit % 8)
            with self.assertRaises(ValueError):
                tm.decode(bytes(damaged))

    def test_rejects_foreign_and_malformed_packets(self):
        packet = tm.encode(tm.Telemetry())
        with self.assertRaises(ValueError):
            tm.decode(packet[:-1])
        with self.assertRaises(ValueError):
            tm.decode(tm.encode(tm.Telemetry(), magic=0x11))
        self.assertEqual(tm.decode(tm.encode(tm.Telemetry(seq=3), magic=0x11), magic=0x11).seq, 3)

    def test_ellipse_round_trip(self):
        rng = random.Random(3)
        for _ in range(500):
            major, minor = sorted((rng.uniform(0.1, 30), rng.uniform(0.1, 30)), reverse=True)
            angle = rng.uniform(0, math.pi)
            cov = tm.ellipse_to_cov(major, minor, angle)
            got = tm.cov_to_ellipse(*cov)
            self.assertAlmostEqual(got[0], major, places=9)
            self.assertAlmostEqual(got[1], minor, places=9)
            for a, b in zip(tm.ellipse_to_cov(*got), cov):
                self.assertAlmostEqual(a, b, places=8)

    def test_ellipse_rejects_indefinite_matrix(self):
        with self.assertRaises(ValueError):
            tm.cov_to_ellipse(1.0, 2.0, 1.0)


class LinkBits(unittest.TestCase):
    def test_masks_do_not_overlap_the_flight_state(self):
        self.assertEqual(tm.STATE_PHASE_MASK & tm.STATE_CMD_TOGGLE, 0)
        self.assertEqual(tm.STATE_PHASE_MASK & tm.STATE_ERRSUM_NZ, 0)
        self.assertEqual(tm.STATE_CMD_TOGGLE, 0x04)
        self.assertEqual(tm.STATE_ERRSUM_NZ, 0x08)

    def test_state_bits_2_and_3_survive_the_40_byte_packet(self):
        packet = tm.encode(tm.Telemetry(state=2 | tm.STATE_CMD_TOGGLE | tm.STATE_ERRSUM_NZ))
        got = tm.decode(packet)
        self.assertEqual(got.state & tm.STATE_PHASE_MASK, 2)
        self.assertTrue(got.state & tm.STATE_CMD_TOGGLE)
        self.assertTrue(got.state & tm.STATE_ERRSUM_NZ)


class ChannelPlan(unittest.TestCase):
    def test_grid(self):
        self.assertEqual(tm.CHANNEL_COUNT, 9)
        self.assertEqual(tm.DEFAULT_CHANNEL, 4)
        self.assertEqual(tm.CHANNEL_BASE_HZ, 869_462_500)
        self.assertEqual(tm.CHANNEL_STEP_HZ, 15_625)
        self.assertEqual(len(tm.CHANNELS_HZ), 9)
        self.assertEqual(tm.CHANNELS_HZ[0], 869_462_500)
        self.assertEqual(tm.CHANNELS_HZ[4], 869_525_000)
        self.assertEqual(tm.CHANNELS_HZ[8], 869_587_500)
        self.assertEqual(tm.channel_to_freq_hz(4), 869_525_000)

    def test_round_trip_and_off_grid(self):
        for ch in range(tm.CHANNEL_COUNT):
            self.assertEqual(tm.freq_hz_to_channel(tm.channel_to_freq_hz(ch)), ch)
        self.assertEqual(tm.freq_hz_to_channel(869_500_000), 255)
        self.assertEqual(tm.freq_hz_to_channel(863_000_000), 255)
        self.assertEqual(tm.freq_hz_to_channel(869_600_000), 255)

    def test_out_of_range_channel_rejected(self):
        for ch in (-1, 9, 255):
            with self.assertRaises(ValueError):
                tm.channel_to_freq_hz(ch)


class CommandCodec(unittest.TestCase):
    def test_size_and_round_trip(self):
        cmd = tm.Command(cmd_seq=17, epoch_target=3, opcode=tm.OP_SET_TRIG_CFG,
                         cmd_flags=tm.CMD_FLAG_REQ_REPLY | tm.CMD_FLAG_PERSIST, token=0x42,
                         arg=tm.pack_arg_trig_cfg(250, 700))
        wire = tm.encode_cmd(cmd)
        self.assertEqual(len(wire), tm.CMD_SIZE)
        self.assertEqual(len(wire), 12)
        self.assertEqual(tm.decode_cmd(wire), cmd)

    def test_integer_argument_is_packed_little_endian(self):
        cmd = tm.Command(arg=0x52464F4B)
        self.assertEqual(cmd.arg, tm.pack_arg_confirm_radio())
        self.assertEqual(cmd.arg_u32(), 0x52464F4B)
        self.assertEqual(tm.decode_cmd(tm.encode_cmd(cmd)).arg_u32(), 0x52464F4B)

    def test_rejects_bad_length_crc_and_magic(self):
        wire = tm.encode_cmd(tm.Command())
        with self.assertRaises(ValueError):
            tm.decode_cmd(wire[:-1])
        with self.assertRaises(ValueError):
            tm.decode_cmd(tm.encode_cmd(tm.Command(), magic=0x11))
        damaged = bytearray(wire)
        damaged[4] ^= 0x01
        with self.assertRaises(ValueError):
            tm.decode_cmd(bytes(damaged))

    def test_every_single_bit_error_is_rejected(self):
        wire = tm.encode_cmd(tm.Command(cmd_seq=9, epoch_target=1, opcode=tm.OP_SET_BEACON,
                                        arg=tm.pack_arg_beacon(2, 30)))
        for bit in range(len(wire)*8):
            damaged = bytearray(wire)
            damaged[bit//8] ^= 1 << (bit % 8)
            with self.assertRaises(ValueError):
                tm.decode_cmd(bytes(damaged))

    def test_argument_helpers(self):
        self.assertEqual(tm.pack_arg_ping(2), bytes((2, 0, 0, 0)))
        self.assertEqual(tm.pack_arg_radio_stage(8, 7, 14, 5), bytes((8, 7, 14, 5)))
        self.assertEqual(tm.pack_arg_beacon(1, 60), bytes((1, 60, 0, 0)))
        self.assertEqual(tm.pack_arg_pi_control(2, 30), bytes((2, 30, 0, 0)))
        for helper in (tm.pack_arg_confirm_radio, tm.pack_arg_reset_pad):
            self.assertEqual(len(helper()), 4)
        self.assertEqual(tm.pack_arg_cal_baro_origin(True, False), bytes((1, 0, 0, 0)))
        self.assertEqual(tm.pack_arg_cal_baro_origin(False, True), bytes((2, 0, 0, 0)))
        self.assertEqual(tm.pack_arg_cal_baro_origin(), bytes((1, 0, 0, 0)))
        self.assertEqual(tm.pack_arg_trig_cfg(), bytes((200, 0, 0xE6, 0x01)))

    def test_argument_helpers_reject_out_of_range_values(self):
        with self.assertRaises(ValueError):
            tm.pack_arg_ping(4)
        with self.assertRaises(ValueError):
            tm.pack_arg_radio_stage(9)
        with self.assertRaises(ValueError):
            tm.Command(arg=b'\x00\x00\x00')
        with self.assertRaises(ValueError):
            tm.Command(arg=1 << 32)


class ReplyCodec(unittest.TestCase):
    def test_size_and_round_trip(self):
        reply = tm.Reply(cmd_seq_echo=44, epoch=7, status=tm.STATUS_CONTRACT_VIOLATION,
                         errsum=tm.ERR_CONTRACT | tm.ERR_CMD_BAD_ARG, token_reply=0xE7,
                         rx_rssi_dbm=-87, rx_snr_q2=21, page_id=tm.PAGE_LINK_STATS,
                         data=tm.pack_page_link_stats(2, 1, 5, -3, 6400))
        wire = tm.encode_reply(reply)
        self.assertEqual(len(wire), tm.REPLY_SIZE)
        self.assertEqual(len(wire), 19)
        self.assertEqual(tm.decode_reply(wire), reply)

    def test_rejects_bad_length_crc_and_magic(self):
        wire = tm.encode_reply(tm.Reply())
        with self.assertRaises(ValueError):
            tm.decode_reply(wire + b'\x00')
        with self.assertRaises(ValueError):
            tm.decode_reply(tm.encode_reply(tm.Reply(), magic=0x11))
        damaged = bytearray(wire)
        damaged[2] ^= 0x80
        with self.assertRaises(ValueError):
            tm.decode_reply(bytes(damaged))

    def test_every_status_and_errsum_bit_round_trips(self):
        statuses = (tm.STATUS_OK, tm.STATUS_BAD_ARG, tm.STATUS_EPOCH_MISMATCH,
                    tm.STATUS_CONTRACT_VIOLATION, tm.STATUS_STAGE_ARMED,
                    tm.STATUS_RETUNE_REVERTED, tm.STATUS_SUBSYSTEM_FAULT,
                    tm.STATUS_UNKNOWN_OPCODE)
        for status in statuses:
            got = tm.decode_reply(tm.encode_reply(tm.Reply(status=status, errsum=0xFF)))
            self.assertEqual(got.status, status)
            self.assertEqual(got.errsum, 0xFF)

    def test_data_must_be_eight_bytes(self):
        with self.assertRaises(ValueError):
            tm.Reply(data=b'\x00'*7)


class ReplyPages(unittest.TestCase):
    def test_sys_health(self):
        data = tm.pack_page_sys_health(0x4321, 7400, 0xDEADBEEF)
        self.assertEqual(len(data), 8)
        self.assertEqual(tm.unpack_page_sys_health(data),
                         {'health': 0x4321, 'battery_mv': 7400, 'misr32': 0xDEADBEEF})

    def test_link_stats(self):
        data = tm.pack_page_link_stats(2, 3, 7, -5, 1234)
        self.assertEqual(len(data), 8)
        self.assertEqual(tm.unpack_page_link_stats(data),
                         {'pi_rx_crc': 2, 'pi_rx_lost': 3, 'pi_age_ds': 7,
                          'mcu_temp_c': -5, 'duty_rem_cs': 1234})

    def test_radio_cfg(self):
        data = tm.pack_page_radio_cfg(869_587_500, 8, 14, 99)
        self.assertEqual(len(data), 8)
        self.assertEqual(tm.unpack_page_radio_cfg(data),
                         {'frequency_hz': 869_587_500, 'ch_idx': 8, 'power_dbm': 14,
                          'rx_cmd_count': 99})

    def test_nav_comparison_quantises_to_0_1_m(self):
        data = tm.pack_page_nav_comparison(12.34, -5.06, 0.0, 100.0)
        self.assertEqual(len(data), 8)
        got = tm.unpack_page_nav_comparison(data)
        self.assertAlmostEqual(got['gps_pred_e_m'], 12.3, places=9)
        self.assertAlmostEqual(got['gps_pred_n_m'], -5.1, places=9)
        self.assertEqual(got['imu_pred_e_m'], 0.0)
        self.assertAlmostEqual(got['imu_pred_n_m'], 100.0, places=9)

    def test_nav_comparison_keeps_not_available(self):
        got = tm.unpack_page_nav_comparison(
            tm.pack_page_nav_comparison(math.nan, math.nan, math.nan, math.nan))
        for value in got.values():
            self.assertTrue(math.isnan(value))


class Digest(unittest.TestCase):
    def test_golden_values_from_the_spec_pseudocode(self):
        # Computed with the loop printed in wiki/software/cansat_ground_radio_protocol.md
        # section 9.2, independently of this module.
        self.assertEqual(tm.misr32(b''), 0xFFFFFFFF)
        self.assertEqual(tm.misr32(b'123456789'), 0x0376E6E7)

    def test_configuration_tuple_is_28_bytes(self):
        self.assertEqual(tm.CONFIG_STATE_SIZE, 28)
        self.assertEqual(tm.config_misr32(869_525_000, 7, 14, 3, 9), 0x55EE51AD)

    def test_every_field_changes_the_digest(self):
        base = dict(frequency_hz=869_525_000, sf=7, power_dbm=14, epoch=3, last_cmd_seq=9)
        reference = tm.config_misr32(**base)
        changes = (dict(frequency_hz=869_540_625), dict(sf=8), dict(power_dbm=13),
                   dict(epoch=4), dict(last_cmd_seq=10), dict(baseline_cpa=10132500),
                   dict(origin_lat=-2147483647), dict(origin_lon=1),
                   dict(origin_h_mm=52000), dict(trig_period_ms=250),
                   dict(trig_pulse_us=500))
        seen = {reference}
        for change in changes:
            value = tm.config_misr32(**{**base, **change})
            self.assertNotIn(value, seen)
            seen.add(value)

    def test_first_bit_change_moves_the_signature(self):
        self.assertNotEqual(tm.misr32(b'\x00'), tm.misr32(b'\x80'))
        self.assertNotEqual(tm.misr32(b'\x00'*28), tm.misr32(b'\x00'*27 + b'\x01'))


class DecodeAny(unittest.TestCase):
    def test_dispatches_on_magic(self):
        self.assertIsInstance(tm.decode_any(tm.encode(tm.Telemetry(seq=1))), tm.Telemetry)
        self.assertIsInstance(tm.decode_any(tm.encode_cmd(tm.Command())), tm.Command)
        self.assertIsInstance(tm.decode_any(tm.encode_reply(tm.Reply())), tm.Reply)

    def test_rejects_unknown_or_empty(self):
        with self.assertRaises(ValueError):
            tm.decode_any(b'')
        with self.assertRaises(ValueError):
            tm.decode_any(b'\x00'*tm.PACKET_SIZE)


if __name__ == '__main__':
    unittest.main()
