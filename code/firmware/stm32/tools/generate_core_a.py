"""GPL-3.0-only. Generate CORE-A wire headers and oracle fixtures from Python references.
Run with --headers once before publishing HEADERS_A.ready; default only refreshes tests.
"""
import json
import random
import struct
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parents[1]))
from cansat import link, telemetry
TYPES = {'B':'uint8_t', 'b':'int8_t', 'H':'uint16_t', 'h':'int16_t', 'I':'uint32_t', 'i':'int32_t'}
def cname(cls):
    return {'PiStatus':'pi_status','TrigCfg':'trig_cfg'}.get(cls.__name__, cls.__name__.lower())
def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
def headers():
    out = ["/* GPL-3.0-only. C twin of cansat/link.py; structs contain wire-coded integers,",
           " * including fields whose Python names end in _pa, _m, _rad, _s or _v.",
           " * Pack/unpack use explicit little endian; reserved padding is zero on pack.",
           " * Length-returning functions return 0 on capacity/argument failure. */",
           "#ifndef CS_LINK_H", "#define CS_LINK_H", "#include <stdbool.h>", "#include <stddef.h>", "#include <stdint.h>",
           "#define CS_LINK_MAX_PAYLOAD 249u", "#define CS_LINK_MAX_FRAME 253u", "#define CS_LINK_MAX_WIRE 255u"]
    for name,value in vars(link).items():
        if name.isupper() and not name.startswith('_') and isinstance(value,int):
            out.append(f'#define CS_{name} {value}u')
    for cls in link.MESSAGES.values():
        n=cname(cls)
        out += [f'#define CS_LINK_{n.upper()}_ID 0x{cls.ID:02x}u',f'#define CS_LINK_{n.upper()}_SIZE {cls.SIZE}u', 'typedef struct {']
        for name,code,kind in cls.LAYOUT:
            if name is None: continue
            arr = f'[{code[:-1]}]' if len(code)>1 else ''
            out.append(f'    {TYPES[code[-1]]} {name}{arr};')
        out += [f'}} cs_link_{n}_t;',f'size_t cs_link_pack_{n}(uint8_t *dst, size_t cap, const cs_link_{n}_t *msg);',f'bool cs_link_unpack_{n}(cs_link_{n}_t *msg, const uint8_t *src, size_t len);']
    out += ['/* Scaling: link floor(x/step+0.5), reserve signed minimum/unsigned maximum for NA. */',
            'int32_t cs_link_scale_signed(double value, double step, unsigned bits);',
            'uint32_t cs_link_scale_unsigned(double value, double step, unsigned bits);',
            'uint8_t cs_link_angle(double radians);',
            'size_t cs_link_payload_size(uint8_t id);',
            'size_t cs_link_frame(uint8_t *dst, size_t cap, uint8_t id, uint8_t seq, const uint8_t *payload, size_t len);',
            'typedef struct { uint8_t seq; } cs_link_encoder_t;',
            'void cs_link_encoder_init(cs_link_encoder_t *encoder);',
            'size_t cs_link_encode(cs_link_encoder_t *encoder, uint8_t *dst, size_t cap, uint8_t id, const uint8_t *payload, size_t len);',
            'typedef struct {',
            '    uint64_t bytes, frames, empty, too_long, stuffing, short_frame, crc, unknown, length, lost, repeats, ignored, faults;',
            '} cs_link_counters_t;',
            '/* short_frame corresponds to Python stats["short"]. Callback payload valid only during callback. */',
            'typedef void (*cs_link_receive_fn)(void *context, uint8_t id, uint8_t seq, const uint8_t *payload, size_t len);',
            'typedef struct {',
            '    uint8_t buf[CS_LINK_MAX_WIRE - 1u], last_seq;',
            '    size_t used;',
            '    bool skip, have_seq, raw_unknown;',
            '    cs_link_counters_t stats;',
            '} cs_link_decoder_t;',
            'void cs_link_decoder_init(cs_link_decoder_t *decoder, bool raw_unknown);',
            'void cs_link_decoder_reset_sequence(cs_link_decoder_t *decoder);',
            'void cs_link_decoder_feed(cs_link_decoder_t *decoder, const uint8_t *data, size_t len, cs_link_receive_fn receive, void *context);',
            '#endif', '']
    write(ROOT/'core/cs_link.h', '\n'.join(out))
if __name__ == '__main__' and '--headers' in sys.argv:
    headers()

def literal(v):
    return '(-2147483647 - 1)' if v == -2147483648 else str(v)

def bytes_decl(name, data):
    return f'static const uint8_t {name}[] = {{'+(','.join(str(b) for b in data) or '0')+'};'

# CS-AIR v2 helpers. Deliberately self-contained (struct + local CRC + local
# MISR-32) so golden vectors do not depend on telemetry.py being updated yet.
CMD_MAGIC = 0x5C
REPLY_MAGIC = 0xC6

def air_crc16(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection (§3.1)."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def cmd_packet(cmd_seq, epoch_target, opcode, cmd_flags, token, arg, magic=CMD_MAGIC):
    body = struct.pack('<6B', magic, cmd_seq, epoch_target, opcode, cmd_flags, token) + bytes(arg)
    return body + struct.pack('<H', air_crc16(body))

def reply_packet(cmd_seq_echo, epoch, status, errsum, token_reply, rssi, snr, page, data, magic=REPLY_MAGIC):
    body = struct.pack('<6B', magic, cmd_seq_echo, epoch, status, errsum, token_reply)
    body += struct.pack('<2bB', rssi, snr, page) + bytes(data)
    return body + struct.pack('<H', air_crc16(body))

def misr32(data, init=0xFFFFFFFF):
    """MISR-32 Galois signature (§9.2): poly 0x04C11DB7, MSB-first, no reflection."""
    m = init
    for byte in data:
        m ^= (byte << 24) & 0xFFFFFFFF
        for _ in range(8):
            m = (((m << 1) & 0xFFFFFFFF) ^ 0x04C11DB7) if (m & 0x80000000) else ((m << 1) & 0xFFFFFFFF)
    return m

def config_tuple(frequency_hz, sf, power_dbm, epoch, last_cmd_seq, baseline_cpa,
                 origin_lat, origin_lon, origin_h_mm, trig_period_ms, trig_pulse_us):
    """Canonical 28-byte configuration digest tuple of §9.2."""
    return struct.pack('<IBbBBIiiiHH', frequency_hz, sf, power_dbm, epoch, last_cmd_seq,
                       baseline_cpa, origin_lat, origin_lon, origin_h_mm,
                       trig_period_ms, trig_pulse_us)

def fixtures():
    vectors=json.loads((ROOT.parents[1]/'tests/link_vectors.json').read_text())
    # Differential noise campaign: expected acceptance and every counter come
    # from the unchanged Python streaming decoder, not from the C code.
    rng=random.Random(261026)
    for _ in range(40):
        wire=bytearray()
        for j in range(12):
            if j%3==0:
                wire.extend(rng.randbytes(rng.randrange(0,300)))
                wire.append(0)
            good=bytearray(link.encode(link.Ack(cmd_seq=j),rng.randrange(256)))
            if j%4==1: good[rng.randrange(len(good)-1)]^=rng.randrange(1,256)
            elif j%4==2: del good[rng.randrange(len(good)-1)]
            wire.extend(good)
        decoder=link.Decoder()
        decoded=decoder.feed(wire)
        vectors['streams'].append({'wire':wire.hex(), 'decoded':[[type(x).__name__,x.seq] for x in decoded], 'counters':decoder.stats()})
    out=['/* GPL-3.0-only. Generated oracle fixtures; do not hand edit. */']
    for i,v in enumerate(vectors['messages']):
        cls=link.MESSAGES[v['id']]; n=cname(cls)
        out += [f'static void message_{i}(void) {{',f'cs_link_{n}_t a = {{0}}, b = {{0}};', 'uint8_t payload[249], wire[255];']
        for field,value in v['raw'].items():
            if isinstance(value,list): out += [f'a.{field}[{j}] = {literal(x)};' for j,x in enumerate(value)]
            else: out += [f'a.{field} = {literal(value)};']
        out += [bytes_decl('p',bytes.fromhex(v['payload'])),bytes_decl('w',bytes.fromhex(v['wire'])),
                f'CS_CHECK_EQ_U(cs_link_pack_{n}(payload, sizeof payload, &a), sizeof p);',
                'CS_CHECK_MEM(payload,p,sizeof p);',
                f'CS_CHECK(cs_link_unpack_{n}(&b,p,sizeof p));',
                f'CS_CHECK(!cs_link_unpack_{n}(&b,p,sizeof p-1));',
                f'CS_CHECK_EQ_U(cs_link_pack_{n}(payload, sizeof p-1, &a), 0);']
        for field,value in v['raw'].items():
            if isinstance(value,list): out += [f'CS_CHECK_EQ(b.{field}[{j}], a.{field}[{j}]);' for j in range(len(value))]
            else: out += [f'CS_CHECK_EQ(b.{field},a.{field});']
        out += [f'CS_CHECK_EQ_U(cs_link_frame(wire,sizeof wire,{v["id"]},{v["seq"]},p,sizeof p),sizeof w);','CS_CHECK_MEM(wire,w,sizeof w);','}']
    out += ['static void crc_and_cobs(void) { uint8_t outbuf[1024], back[1024]; size_t n, m;']
    for v in vectors['crc16']:
        data=bytes.fromhex(v['data']);out += ['{',bytes_decl('d',data),f'CS_CHECK_EQ_U(cs_crc16(d,{len(data)},0xffff),{v["crc"]});','}']
    for v in vectors['cobs']:
        data=bytes.fromhex(v['data']); stuffed=bytes.fromhex(v['stuffed'])
        out += ['{',bytes_decl('d',data),bytes_decl('w',stuffed),f'CS_CHECK(cs_cobs_encode(d,{len(data)},outbuf,sizeof outbuf,&n));',f'CS_CHECK_EQ_U(n,{len(stuffed)});','CS_CHECK_MEM(outbuf,w,n);',f'CS_CHECK(cs_cobs_decode(w,sizeof w,back,sizeof back,&m));',f'CS_CHECK_EQ_U(m,{len(data)});','CS_CHECK_MEM(back,d,m);','}']
    out += ['}']
    for i,v in enumerate(vectors['streams']):
        out += [f'static void stream_{i}(void) {{',bytes_decl('w',bytes.fromhex(v['wire'])), 'size_t chunk; for(chunk=1;chunk<=sizeof w;chunk+=17) { cs_link_decoder_t d; size_t at; received=0; cs_link_decoder_init(&d,false);',
                'for(at=0;at<sizeof w;at+=chunk) cs_link_decoder_feed(&d,w+at,(sizeof w-at<chunk)?sizeof w-at:chunk,capture,NULL);',f'CS_CHECK_EQ_U(received,{len(v["decoded"])});']
        for j,(name,seq) in enumerate(v['decoded']): out += [f'CS_CHECK_EQ_U(ids[{j}],{getattr(link,name).ID});',f'CS_CHECK_EQ_U(seqs[{j}],{seq});']
        for k in link.COUNTERS: out += [f'CS_CHECK_EQ_U(d.stats.{"short_frame" if k=="short" else k},{v["counters"].get(k,0)});']
        out += ['}}']
    for i,model in enumerate(vectors['imu_model']):
        out += [f'static void imu_model_{i}(void) {{ cs_imu_t s; cs_link_imu_t msg; cs_imu_init(&s,{model["epoch"]});']
        for step,snapshot in zip(model['steps'],model['snapshots']):
            for rate,force in step['samples']:
                out += ['{ const float r[3] = {'+','.join(str(x)+'f' for x in rate)+'}; const float f[3] = {'+','.join(str(x)+'f' for x in force)+'};',f'CS_CHECK(cs_imu_add_sample(&s,r,f,{model["h"]},0));','}']
            out += [f'CS_CHECK(cs_imu_snapshot(&s,{step["tick"]},&msg));',f'CS_CHECK_EQ_U(msg.flags,{snapshot["flags"]});','CS_CHECK_EQ_U(msg.n_gyro,10); CS_CHECK_EQ_U(msg.n_accel,10);']
            for k in range(4): out += [f'CS_CHECK_NEAR(msg.q[{k}],{snapshot["q"][k]},{model["q_tolerance"]});']
            for k in range(3): out += [f'CS_CHECK_NEAR(msg.u[{k}],{snapshot["u"][k]},{model["u_tolerance"]});']
        out += ['}']
    out += ['static void telemetry_vectors(void) { cs_telemetry_t tp, td; uint8_t b[40];']
    cases=[telemetry.Telemetry(),telemetry.Telemetry(seq=65535,t_ms=0xffffffff,state=7,flags=0xf0,pressure_pa=101325,temperature_c=-2.125,altitude_m=1.25,gps_e=-1.25,gps_n=1e6,gps_u=-1e6,trn_e=23.4,trn_n=-12.3,trn_major_m=2.5,trn_minor_m=.85,trn_angle_rad=-.1,protection_m=100,landmarks=255,pred_e=99,pred_n=-87,time_to_go_s=40,pred_major_m=2.25,pred_minor_m=.75,pred_angle_rad=3.141592653589793,battery_v=3.875)]
    for case in cases:
        raw=list(telemetry._BODY.unpack(telemetry.encode(case)[:38]))[1:]
        fields=list(case.as_dict());out += ['{',bytes_decl('want',telemetry.encode(case)),'cs_telemetry_init(&tp);']
        for name,val in zip(fields,raw[:2]+[raw[2]&15,raw[2]&240]+raw[3:]): out += [f'tp.{name} = {literal(val)};']
        out += ['CS_CHECK_EQ_U(cs_telemetry_encode(b,sizeof b,&tp),40); CS_CHECK_MEM(b,want,40);','CS_CHECK(cs_telemetry_decode(&td,want,40)); CS_CHECK_EQ_U(cs_telemetry_encode(b,sizeof b,&td),40); CS_CHECK_MEM(b,want,40);','}']
    # CS-AIR v2: all eight uplink opcodes, then framing rejections.
    cmd_cases = [
        dict(cmd_seq=1, epoch_target=0x00, opcode=0x01, cmd_flags=0x01, token=0x00, arg=(0,0,0,0)),
        dict(cmd_seq=2, epoch_target=7, opcode=0x10, cmd_flags=0x05, token=0x42, arg=(8,7,14,5)),
        dict(cmd_seq=3, epoch_target=7, opcode=0x11, cmd_flags=0x01, token=0x42, arg=(0x4b,0x4f,0x46,0x52)),
        dict(cmd_seq=4, epoch_target=7, opcode=0x20, cmd_flags=0x03, token=0xa5, arg=(3,0,0,0)),
        dict(cmd_seq=5, epoch_target=7, opcode=0x21, cmd_flags=0x05, token=0x5a, arg=(0x10,0x27,0xe6,0x01)),
        dict(cmd_seq=6, epoch_target=0x80, opcode=0x30, cmd_flags=0x01, token=0x11, arg=(1,0x3c,0,0)),
        dict(cmd_seq=7, epoch_target=0xff, opcode=0x31, cmd_flags=0x01, token=0x22, arg=(2,0x0a,0,0)),
        dict(cmd_seq=8, epoch_target=0x80, opcode=0x32, cmd_flags=0x04, token=0x33, arg=(0x21,0x44,0x41,0x50)),
    ]
    for case in cmd_cases:
        out += ['{', 'cs_cmd_t c, d; uint8_t wire[12];', bytes_decl('want', cmd_packet(**case)), 'memset(&c,0,sizeof c);',
                f'c.cmd_seq={case["cmd_seq"]}; c.epoch_target={case["epoch_target"]}; c.opcode={case["opcode"]};',
                f'c.cmd_flags={case["cmd_flags"]}; c.token={case["token"]};']
        out += [f'c.arg[{j}]={a};' for j,a in enumerate(case['arg'])]
        out += ['CS_CHECK_EQ_U(cs_cmd_encode(wire,sizeof wire,&c),12); CS_CHECK_MEM(wire,want,12);',
                'CS_CHECK(cs_cmd_decode(&d,want,12));',
                'CS_CHECK_EQ_U(d.cmd_seq,c.cmd_seq); CS_CHECK_EQ_U(d.epoch_target,c.epoch_target);',
                'CS_CHECK_EQ_U(d.opcode,c.opcode); CS_CHECK_EQ_U(d.cmd_flags,c.cmd_flags); CS_CHECK_EQ_U(d.token,c.token);',
                'CS_CHECK_MEM(d.arg,c.arg,4);', '}']
    bad_magic = cmd_packet(cmd_seq=9, epoch_target=0, opcode=0x01, cmd_flags=0, token=0x77, arg=(0,0,0,0), magic=0xC5)
    out += ['{', 'cs_cmd_t c, d; uint8_t wire[12];', bytes_decl('want', cmd_packet(**cmd_cases[0])),
            bytes_decl('bad_magic', bad_magic),
            'memset(&c,0,sizeof c); memset(&d,0,sizeof d);',
            'CS_CHECK_EQ_U(cs_cmd_encode(wire,sizeof wire,&c),12);',
            'CS_CHECK(!cs_cmd_decode(&d,want,11)); CS_CHECK(!cs_cmd_decode(&d,want,13));',
            'CS_CHECK(!cs_cmd_decode(&d,bad_magic,12));',
            'memcpy(wire,want,12); wire[6]^=0x01; CS_CHECK(!cs_cmd_decode(&d,wire,12));',
            'memcpy(wire,want,12); wire[11]^=0x80; CS_CHECK(!cs_cmd_decode(&d,wire,12));',
            'CS_CHECK_EQ_U(cs_cmd_encode(wire,11,&c),0);',
            'CS_CHECK(!cs_cmd_decode(&d,want,0));', '}']
    # Four diagnostic REPLY pages plus the autonomous revert notice.
    reply_cases = [
        dict(cmd_seq_echo=1, epoch=7, status=1, errsum=0x41, token_reply=0xa5, rssi=-81, snr=32, page=0,
             data=struct.pack('<HHI', 0xabcd, 8300, 0x12345678)),
        dict(cmd_seq_echo=2, epoch=7, status=1, errsum=0x00, token_reply=0xe7, rssi=-66, snr=-12, page=1,
             data=struct.pack('<HHBbH', 300, 7, 42, -5, 1234)),
        dict(cmd_seq_echo=3, epoch=0x80, status=5, errsum=0x10, token_reply=0x11, rssi=-128, snr=-128, page=2,
             data=struct.pack('<IBbH', 869587500, 8, 14, 99)),
        dict(cmd_seq_echo=4, epoch=7, status=1, errsum=0x09, token_reply=0x5a, rssi=-59, snr=48, page=3,
             data=struct.pack('<hhhh', 1234, -567, -89, 4321)),
        dict(cmd_seq_echo=0, epoch=7, status=6, errsum=0x08, token_reply=0xa5, rssi=-128, snr=-128, page=2,
             data=struct.pack('<IBbH', 869525000, 4, 14, 100)),
    ]
    for case in reply_cases:
        out += ['{', 'cs_reply_t r, d; uint8_t wire[19];', bytes_decl('want', reply_packet(**case)),
                'memset(&r,0,sizeof r);',
                f'r.cmd_seq_echo={case["cmd_seq_echo"]}; r.epoch={case["epoch"]}; r.status={case["status"]};',
                f'r.errsum={case["errsum"]}; r.token_reply={case["token_reply"]};',
                f'r.rx_rssi_dbm={literal(case["rssi"])}; r.rx_snr_q2={literal(case["snr"])}; r.page_id={case["page"]};']
        out += [f'r.data[{j}]={b};' for j,b in enumerate(case['data'])]
        out += ['CS_CHECK_EQ_U(cs_reply_encode(wire,sizeof wire,&r),19); CS_CHECK_MEM(wire,want,19);',
                'CS_CHECK(cs_reply_decode(&d,want,19));',
                'CS_CHECK_EQ_U(d.cmd_seq_echo,r.cmd_seq_echo); CS_CHECK_EQ_U(d.epoch,r.epoch);',
                'CS_CHECK_EQ_U(d.status,r.status); CS_CHECK_EQ_U(d.errsum,r.errsum);',
                'CS_CHECK_EQ_U(d.token_reply,r.token_reply); CS_CHECK_EQ(d.rx_rssi_dbm,r.rx_rssi_dbm);',
                'CS_CHECK_EQ(d.rx_snr_q2,r.rx_snr_q2); CS_CHECK_EQ_U(d.page_id,r.page_id);',
                'CS_CHECK_MEM(d.data,r.data,8);', '}']
    bad_reply_magic = reply_packet(cmd_seq_echo=1, epoch=7, status=1, errsum=0, token_reply=0xa5,
                                   rssi=-70, snr=8, page=0, data=bytes(8), magic=0xC5)
    out += ['{', 'cs_reply_t r, d; uint8_t wire[19];', bytes_decl('want', reply_packet(**reply_cases[0])),
            bytes_decl('bad_magic', bad_reply_magic),
            'cs_reply_init(&r);',
            'CS_CHECK_EQ_U(cs_reply_encode(wire,sizeof wire,&r),19);',
            'CS_CHECK(!cs_reply_decode(&d,want,18)); CS_CHECK(!cs_reply_decode(&d,want,20));',
            'CS_CHECK(!cs_reply_decode(&d,bad_magic,19));',
            'memcpy(wire,want,19); wire[9]^=0x10; CS_CHECK(!cs_reply_decode(&d,wire,19));',
            'memcpy(wire,want,19); wire[17]^=0x01; CS_CHECK(!cs_reply_decode(&d,wire,19));',
            'CS_CHECK_EQ_U(cs_reply_encode(wire,18,&r),0);', '}']
    # MISR-32 raw vectors and canonical 28-byte configuration digests.
    misr_cases = [
        (b'123456789', 0xFFFFFFFF),
        (bytes(range(28)), 0xFFFFFFFF),
        (bytes(range(28)), 0x00000000),
    ]
    for data, init in misr_cases:
        out += ['{', bytes_decl('s', data),
                f'CS_CHECK_EQ_U(cs_misr32(s,sizeof s,UINT32_C(0x{init:08x})),UINT32_C(0x{misr32(data,init):08x}));}}']
    config_cases = [
        dict(frequency_hz=869525000, sf=7, power_dbm=14, epoch=7, last_cmd_seq=2, baseline_cpa=10132500,
             origin_lat=515000000, origin_lon=-1250000, origin_h_mm=35000, trig_period_ms=1000, trig_pulse_us=486),
        dict(frequency_hz=869587500, sf=7, power_dbm=-9, epoch=0x80, last_cmd_seq=255,
             baseline_cpa=0xFFFFFFFF, origin_lat=-2147483648, origin_lon=-2147483648, origin_h_mm=-2147483648,
             trig_period_ms=0, trig_pulse_us=0),
    ]
    for case in config_cases:
        out += ['{', 'cs_config_digest_t g;',
                f'g.frequency_hz={case["frequency_hz"]}u; g.sf={case["sf"]}; g.power_dbm={literal(case["power_dbm"])};',
                f'g.epoch={case["epoch"]}; g.last_cmd_seq={case["last_cmd_seq"]}; g.baseline_cpa={case["baseline_cpa"]}u;',
                f'g.origin_lat={literal(case["origin_lat"])}; g.origin_lon={literal(case["origin_lon"])};',
                f'g.origin_h_mm={literal(case["origin_h_mm"])};',
                f'g.trig_period_ms={case["trig_period_ms"]}; g.trig_pulse_us={case["trig_pulse_us"]};',
                f'CS_CHECK_EQ_U(cs_config_misr32(&g),UINT32_C(0x{misr32(config_tuple(**case)):08x}));}}']
    out += ['}']
    write(ROOT/'tests/core_a_vectors.inc','\n'.join(out)+'\n')
    names=['crc_and_cobs']+[f'message_{i}' for i in range(len(vectors['messages']))]+[f'stream_{i}' for i in range(len(vectors['streams']))]+['imu_model_0','telemetry_vectors']
    write(ROOT/'tests/test_core_a_vectors.c','''/* GPL-3.0-only. Python golden vectors, fragmented/malformed streams and IMU model.
 * CS_SOURCES: cs_crc16.c cs_cobs.c cs_link.c cs_imu.c cs_telemetry.c */
#include "cs_test.h"
#include "cs_crc16.h"
#include "cs_cobs.h"
#include "cs_link.h"
#include "cs_imu.h"
#include "cs_telemetry.h"
static size_t received;
static uint8_t ids[256], seqs[256];
static void capture(void *ctx,uint8_t id,uint8_t seq,const uint8_t *p,size_t n) {
    (void)ctx; (void)p; (void)n;
    if(received<256) { ids[received]=id;seqs[received]=seq; } received++;
}
#include "core_a_vectors.inc"
CS_MAIN('''+','.join(names)+')\n')

if __name__ == '__main__':
    fixtures()
