/* GPL-3.0-only. CORE-A edge cases, asynchronous analytic motion, TX priority.
 * CS_SOURCES: cs_crc16.c cs_cobs.c cs_link.c cs_txqueue.c cs_imu.c cs_telemetry.c */
#include "cs_test.h"
#include "cs_crc16.h"
#include "cs_cobs.h"
#include "cs_link.h"
#include "cs_imu.h"
#include "cs_txqueue.h"
#include "cs_telemetry.h"

static void rounding_and_na(void)
{
    CS_CHECK_EQ(cs_link_scale_signed(-1.25,0.1,16),-12);
    CS_CHECK_EQ(cs_link_scale_signed(1.25,0.1,16),13);
    CS_CHECK_EQ(cs_link_scale_signed((double)NAN,0.1,16),-32768);
    CS_CHECK_EQ(cs_link_scale_signed(-1e100,0.1,16),-32767);
    CS_CHECK_EQ_U(cs_link_scale_unsigned(1e100,0.01,32),4294967294u);
    CS_CHECK_EQ_U(cs_link_scale_unsigned((double)NAN,0.1,8),255);
    CS_CHECK_EQ_U(cs_link_scale_unsigned(-1,0.1,16),0);
    CS_CHECK_EQ(cs_telemetry_i16(1.25,0.1),12);
    CS_CHECK_EQ(cs_telemetry_i16(-1.25,0.1),-12);
    CS_CHECK_EQ(cs_telemetry_i16(1.75,0.1),18);
    CS_CHECK_EQ(cs_telemetry_i16((double)NAN,1),-32768);
    CS_CHECK_EQ_U(cs_telemetry_u16(101325,1,50000),51325);
    CS_CHECK_EQ_U(cs_telemetry_u16((double)INFINITY,1,0),65535);
    CS_CHECK_EQ_U(cs_telemetry_u8(3.875,0.01,2.5),138);
    CS_CHECK_EQ_U(cs_link_angle(-0.1),248);
    CS_CHECK_EQ_U(cs_telemetry_angle(-0.1),248);
    CS_CHECK_EQ_U(cs_link_angle((double)NAN),0);
}

static void nav_age_and_crc(void)
{
    cs_telemetry_t t, back;
    cs_link_nav_t n={0}; uint8_t b[40];
    cs_telemetry_init(&t); t.flags=CS_FLAG_GPS_VALID; t.seq=99;
    n.tick=0xfffffff0u; n.flags=0xff; n.trn_e=123; n.trn_n=-88;
    n.trn_major_m=7; n.protection_m=9; n.pred_n=-99; n.landmarks=4;
    cs_apply_nav(&t,&n,0.001,984);
    CS_CHECK_EQ(t.trn_e,123); CS_CHECK_EQ_U(t.flags,0xf0); CS_CHECK_EQ_U(t.seq,99);
    cs_apply_nav(&t,&n,0.001,985);
    CS_CHECK_EQ(t.trn_e,-32768); CS_CHECK_EQ_U(t.trn_major_m,255);
    CS_CHECK_EQ_U(t.flags,0x10); CS_CHECK_EQ_U(t.landmarks,0);
    cs_apply_nav(&t,&n,-1,985); CS_CHECK_EQ(t.pred_n,-99);
    cs_apply_nav(&t,NULL,-1,985); CS_CHECK_EQ(t.pred_n,-32768);
    CS_CHECK_EQ_U(cs_telemetry_encode(b,39,&t),0);
    CS_CHECK_EQ_U(cs_telemetry_encode(b,40,&t),40);
    CS_CHECK(cs_telemetry_decode(&back,b,40));
    b[9]^=1; CS_CHECK(!cs_telemetry_decode(&back,b,40));
    b[9]^=1; b[0]=0; { uint16_t c=cs_crc16(b,38,65535); b[38]=(uint8_t)c; b[39]=(uint8_t)(c>>8); }
    CS_CHECK(!cs_telemetry_decode(&back,b,40));
    CS_CHECK(!cs_telemetry_decode(&back,b,39));
}

static void queue_priority_and_overflow(void)
{
    cs_txqueue_t q; size_t len; const uint8_t *p;
    uint8_t a[]={1,2,0}, b[]={3,4,0}, c[]={5,6,0}; size_t i;
    cs_txqueue_init(&q);
    CS_CHECK(cs_txqueue_push(&q,a,3,false));
    p=cs_txqueue_peek(&q,&len); CS_CHECK_EQ_U(len,3); CS_CHECK_EQ_U(p[0],1);
    CS_CHECK(cs_txqueue_consume(&q,1));
    CS_CHECK(cs_txqueue_push(&q,b,3,false)); CS_CHECK(cs_txqueue_push(&q,c,3,true));
    p=cs_txqueue_peek(&q,&len); CS_CHECK_EQ_U(len,2); CS_CHECK_EQ_U(p[0],2);
    CS_CHECK(!cs_txqueue_consume(&q,3)); CS_CHECK(cs_txqueue_consume(&q,2));
    p=cs_txqueue_peek(&q,&len); CS_CHECK_EQ_U(p[0],5); CS_CHECK(cs_txqueue_consume(&q,3));
    p=cs_txqueue_peek(&q,&len); CS_CHECK_EQ_U(p[0],3); CS_CHECK(cs_txqueue_consume(&q,3));
    CS_CHECK(cs_txqueue_peek(&q,&len)==NULL);
    for(i=0;i<CS_TXQUEUE_CAPACITY;i++) CS_CHECK(cs_txqueue_push(&q,a,3,false));
    CS_CHECK(!cs_txqueue_push(&q,b,3,false)); CS_CHECK_EQ_U(q.tx_dropped,1);
    CS_CHECK(cs_txqueue_push(&q,c,3,true)); CS_CHECK_EQ_U(q.tx_dropped,2);
    p=cs_txqueue_peek(&q,&len); CS_CHECK_EQ_U(p[0],5);
    cs_txqueue_init(&q);
    for(i=0;i<CS_TXQUEUE_CAPACITY;i++) CS_CHECK(cs_txqueue_push(&q,c,3,true));
    CS_CHECK(!cs_txqueue_push(&q,c,3,true)); CS_CHECK_EQ_U(q.tx_dropped,1);
}

static void cobs_capacity_and_encoder(void)
{
    uint8_t buf[300], out[300], back[300], malformed[]={0}, overrun[]={4,1};
    size_t n=99; cs_link_encoder_t e;
    memset(buf,1,sizeof buf);
    CS_CHECK(!cs_cobs_encode(buf,254,out,255,&n)); CS_CHECK_EQ_U(n,0);
    CS_CHECK(cs_cobs_encode(buf,254,out,256,&n)); CS_CHECK_EQ_U(n,256);
    CS_CHECK(!cs_cobs_decode(out,n,back,253,&n));
    CS_CHECK(!cs_cobs_decode(malformed,1,back,sizeof back,&n));
    CS_CHECK(!cs_cobs_decode(overrun,2,back,sizeof back,&n));
    cs_link_encoder_init(&e); e.seq=255;
    CS_CHECK_EQ_U(cs_link_encode(&e,out,1,0x90,NULL,0),0); CS_CHECK_EQ_U(e.seq,255);
    CS_CHECK_EQ_U(cs_link_encode(&e,out,sizeof out,0x90,NULL,0),6); CS_CHECK_EQ_U(e.seq,0);
    CS_CHECK_EQ_U(cs_link_frame(out,sizeof out,1,0,buf,250),0);
    CS_CHECK_EQ_U(cs_link_frame(out,sizeof out,1,0,buf,249),255);
}

static void async_analytic_motion(void)
{
    cs_imu_t s; cs_link_imu_t msg; uint32_t g=0,a=0, origin=0xffff0000u;
    const float rate[3]={0,0,2}, force[3]={3,0,9};
    unsigned snapshots=0;
    cs_imu_init(&s,7);
    while(g<=2002000u || a<=2002000u) {
        if(g<=a) { CS_CHECK(cs_imu_add_gyro(&s,origin+g,rate,0)); g+=1000; }
        else { CS_CHECK(cs_imu_add_accel(&s,origin+a,force,0)); a+=625; }
        if(g%10000==1000 && cs_imu_snapshot_latest(&s,&msg)) {
            double t=(double)(uint32_t)(msg.tick-origin)*1e-6;
            CS_CHECK_NEAR((double)msg.q[0]/1073741824.0,cos(t),1e-8);
            CS_CHECK_NEAR((double)msg.q[3]/1073741824.0,sin(t),1e-8);
            CS_CHECK_NEAR((double)msg.u[0]/65536.0,1.5*sin(2*t),2e-5);
            CS_CHECK_NEAR((double)msg.u[1]/65536.0,1.5*(1-cos(2*t)),2e-5);
            CS_CHECK_NEAR((double)msg.u[2]/65536.0,9*t,1e-5);
            CS_CHECK_EQ_U(msg.epoch,7); snapshots++;
        }
    }
    CS_CHECK(snapshots>190); CS_CHECK_EQ_U(s.rejected,0);
}

static void async_bracketing_counts_and_restart(void)
{
    cs_imu_t s; cs_link_imu_t msg;
    const float r[3]={0,0,0}, f0[3]={0,0,0}, f1[3]={2,0,0};
    cs_imu_init(&s,255);
    CS_CHECK(cs_imu_add_gyro(&s,0,r,0)); CS_CHECK(cs_imu_add_accel(&s,0,f0,0));
    CS_CHECK(cs_imu_add_gyro(&s,1000,r,CS_IMU_GYRO_SATURATED));
    CS_CHECK(!cs_imu_snapshot(&s,1000,&msg));
    CS_CHECK(cs_imu_add_accel(&s,1250,f1,CS_IMU_ACCEL_SATURATED));
    CS_CHECK(!cs_imu_snapshot(&s,1000,&msg));
    CS_CHECK(cs_imu_add_gyro(&s,2000,r,0));
    CS_CHECK(cs_imu_snapshot(&s,1000,&msg));
    CS_CHECK_NEAR((double)msg.u[0]/65536.0,0.0008,1e-5);
    CS_CHECK_EQ_U(msg.n_gyro,2); CS_CHECK_EQ_U(msg.n_accel,1);
    CS_CHECK((msg.flags&(CS_IMU_RESTART|CS_IMU_GYRO_SATURATED|CS_IMU_ACCEL_SATURATED))==19);
    CS_CHECK(!cs_imu_snapshot(&s,1000,&msg));
    CS_CHECK(!cs_imu_add_gyro(&s,1000,r,0)); CS_CHECK_EQ_U(s.rejected,1);
    cs_imu_init(&s,0); CS_CHECK(cs_imu_add_sample(&s,r,f0,0.001,0));
    s.u[0]=65536; s.u[1]=-32768; s.u[2]=100000.00001;
    CS_CHECK(cs_imu_snapshot(&s,0xffffffffu,&msg));
    CS_CHECK_EQ(msg.u[0],0); CS_CHECK_EQ(msg.u[1],(-2147483647-1));
    CS_CHECK_EQ(msg.u[2],-2036334591); /* retains a count at 100000 m/s */
    CS_CHECK_EQ_U(msg.epoch,0); CS_CHECK(msg.flags&CS_IMU_RESTART);
}

static void imu_bad_samples_overflow_and_counts(void)
{
    cs_imu_t s; cs_link_imu_t msg; size_t i;
    const float r[3]={0,0,0}, f[3]={0,0,9}, bad[3]={0,NAN,0};
    cs_imu_init(&s,1);
    for(i=0;i<300;i++) CS_CHECK(cs_imu_add_sample(&s,r,f,0.001,0));
    CS_CHECK(cs_imu_snapshot(&s,300000,&msg));
    CS_CHECK_EQ_U(msg.n_gyro,255); CS_CHECK_EQ_U(msg.n_accel,255);
    CS_CHECK(!cs_imu_add_sample(&s,bad,f,0.001,0));
    CS_CHECK(!cs_imu_add_sample(&s,r,f,(double)NAN,0));
    CS_CHECK(!cs_imu_add_sample(&s,r,f,1e300,0));
    CS_CHECK(cs_imu_snapshot(&s,301000,&msg));
    CS_CHECK_EQ_U(msg.n_gyro,0); CS_CHECK_EQ_U(msg.n_accel,0);
    CS_CHECK_EQ_U(msg.flags,CS_IMU_GYRO_FAULT|CS_IMU_ACCEL_FAULT);
    cs_imu_init(&s,2);
    for(i=0;i<CS_IMU_HISTORY;i++) CS_CHECK(cs_imu_add_accel(&s,(uint32_t)i*625,f,0));
    CS_CHECK(!cs_imu_add_accel(&s,40000,f,0)); CS_CHECK_EQ_U(s.rejected,1);
    CS_CHECK_EQ_U(s.pending_count,CS_IMU_HISTORY);
    CS_CHECK(cs_imu_add_gyro(&s,0,r,0));
    CS_CHECK(cs_imu_add_gyro(&s,1000,r,0));
    CS_CHECK(cs_imu_snapshot_latest(&s,&msg));
    CS_CHECK(msg.flags&CS_IMU_ACCEL_MISSED);
    CS_CHECK(!cs_imu_add_sample(&s,r,f,0.001,0));
}

static size_t callbacks;
static void count_frame(void *ctx,uint8_t id,uint8_t seq,const uint8_t *p,size_t len)
{
    (void)ctx;(void)id;(void)seq;(void)p;(void)len;callbacks++;
}
static void decoder_unknown_repeats_and_recovery(void)
{
    cs_link_decoder_t d; uint8_t wire[255], huge[1000]; size_t n;
    cs_link_decoder_init(&d,true);callbacks=0;
    n=cs_link_frame(wire,sizeof wire,0xf0,255,NULL,0);
    cs_link_decoder_feed(&d,wire,n,count_frame,NULL);
    cs_link_decoder_feed(&d,wire,n,count_frame,NULL);
    CS_CHECK_EQ_U(callbacks,2); CS_CHECK_EQ_U(d.stats.repeats,1); CS_CHECK_EQ_U(d.stats.unknown,2);
    cs_link_decoder_reset_sequence(&d);
    n=cs_link_frame(wire,sizeof wire,0xf0,17,NULL,0);
    cs_link_decoder_feed(&d,wire,n,count_frame,NULL); CS_CHECK_EQ_U(d.stats.lost,0);
    cs_link_decoder_feed(&d,NULL,1,count_frame,NULL); CS_CHECK_EQ_U(d.stats.ignored,1);
    memset(huge,1,sizeof huge);cs_link_decoder_feed(&d,huge,sizeof huge,count_frame,NULL);
    CS_CHECK_EQ_U(d.stats.too_long,1); CS_CHECK_EQ_U(d.used,0);
    cs_link_decoder_feed(&d,(const uint8_t *)"",1,count_frame,NULL);
    cs_link_decoder_feed(&d,wire,n,count_frame,NULL); CS_CHECK_EQ_U(callbacks,4);
    cs_link_decoder_feed(&d,(const uint8_t *)"\1",2,count_frame,NULL);
    CS_CHECK_EQ_U(d.stats.short_frame,1); CS_CHECK_EQ_U(d.stats.faults,0);
}

static void radio_channel_grid(void)
{
    unsigned ch;
    CS_CHECK_EQ_U(cs_radio_channel_hz(0), 869462500u);
    CS_CHECK_EQ_U(cs_radio_channel_hz(CS_RADIO_DEFAULT_CH), 869525000u);
    CS_CHECK_EQ_U(cs_radio_channel_hz(8), 869587500u);
    CS_CHECK_EQ_U(cs_radio_channel_hz(CS_RADIO_CHANNELS), 0);
    CS_CHECK_EQ_U(cs_radio_channel_hz(255), 0);
    for (ch = 0; ch < CS_RADIO_CHANNELS; ch++)
        CS_CHECK_EQ_U(cs_radio_freq_channel(cs_radio_channel_hz((uint8_t)ch)), ch);
    CS_CHECK_EQ_U(cs_radio_freq_channel(869525001u), 255);
    CS_CHECK_EQ_U(cs_radio_freq_channel(869462499u), 255);
    CS_CHECK_EQ_U(cs_radio_freq_channel(869603125u), 255);
    CS_CHECK_EQ_U(cs_radio_freq_channel(869600000u), 255);
    CS_CHECK_EQ_U(cs_radio_freq_channel(0), 255);
}

static void cmd_codec_and_rejection(void)
{
    cs_cmd_t c, d; uint8_t b[16], bad[16]; uint16_t crc; size_t i;
    memset(&c, 0, sizeof c); memset(&d, 0, sizeof d);
    c.cmd_seq = 42; c.epoch_target = 7; c.opcode = CS_OP_SET_RADIO_STAGE;
    c.cmd_flags = CS_CMD_REQ_REPLY | CS_CMD_PERSIST; c.token = 0x42;
    c.arg[0] = 8; c.arg[1] = 7; c.arg[2] = 0xf7; c.arg[3] = 5;
    CS_CHECK_EQ_U(cs_cmd_encode(b, CS_CMD_SIZE - 1u, &c), 0);
    CS_CHECK_EQ_U(cs_cmd_encode(NULL, sizeof b, &c), 0);
    CS_CHECK_EQ_U(cs_cmd_encode(b, sizeof b, NULL), 0);
    CS_CHECK_EQ_U(cs_cmd_encode(b, sizeof b, &c), CS_CMD_SIZE);
    CS_CHECK_EQ_U(b[0], CS_CMD_MAGIC);
    CS_CHECK_EQ_U(b[1], 42); CS_CHECK_EQ_U(b[2], 7); CS_CHECK_EQ_U(b[3], 0x10);
    CS_CHECK_EQ_U(b[4], 0x05); CS_CHECK_EQ_U(b[5], 0x42);
    CS_CHECK_EQ_U(b[6], 8); CS_CHECK_EQ_U(b[7], 7); CS_CHECK_EQ_U(b[8], 0xf7); CS_CHECK_EQ_U(b[9], 5);
    crc = cs_crc16(b, 10, 0xffff);
    CS_CHECK_EQ_U(b[10], (uint8_t)crc); CS_CHECK_EQ_U(b[11], (uint8_t)(crc >> 8));
    CS_CHECK(cs_cmd_decode(&d, b, CS_CMD_SIZE));
    CS_CHECK_EQ_U(d.cmd_seq, c.cmd_seq); CS_CHECK_EQ_U(d.epoch_target, c.epoch_target);
    CS_CHECK_EQ_U(d.opcode, c.opcode); CS_CHECK_EQ_U(d.cmd_flags, c.cmd_flags);
    CS_CHECK_EQ_U(d.token, c.token); CS_CHECK_MEM(d.arg, c.arg, 4);
    CS_CHECK(!cs_cmd_decode(NULL, b, CS_CMD_SIZE));
    CS_CHECK(!cs_cmd_decode(&d, NULL, CS_CMD_SIZE));
    CS_CHECK(!cs_cmd_decode(&d, b, CS_CMD_SIZE - 1u));
    CS_CHECK(!cs_cmd_decode(&d, b, CS_CMD_SIZE + 1u));
    for (i = 0; i < CS_CMD_SIZE; i++) {
        memcpy(bad, b, CS_CMD_SIZE); bad[i] ^= 0x01;
        CS_CHECK(!cs_cmd_decode(&d, bad, CS_CMD_SIZE));
    }
    memcpy(bad, b, CS_CMD_SIZE); bad[0] = CS_TELEMETRY_MAGIC;
    crc = cs_crc16(bad, 10, 0xffff); bad[10] = (uint8_t)crc; bad[11] = (uint8_t)(crc >> 8);
    CS_CHECK(!cs_cmd_decode(&d, bad, CS_CMD_SIZE));
}

static void reply_codec_and_rejection(void)
{
    cs_reply_t r, d; uint8_t b[24], bad[24]; uint16_t crc; size_t i;
    cs_reply_init(&r);
    CS_CHECK_EQ_U(r.status, CS_STATUS_OK);
    CS_CHECK_EQ_U(r.token_reply, CS_TOKEN_XOR);
    CS_CHECK_EQ(r.rx_rssi_dbm, -128); CS_CHECK_EQ(r.rx_snr_q2, -128);
    CS_CHECK_EQ_U(r.page_id, 0); CS_CHECK_EQ_U(r.errsum, 0);
    CS_CHECK_MEM(r.data, (const uint8_t[8]){0}, 8);
    r.cmd_seq_echo = 42; r.epoch = 7; r.errsum = CS_ERR_DUTY_OVR | CS_ERR_SENSOR;
    r.rx_rssi_dbm = -40; r.rx_snr_q2 = -12; r.page_id = CS_PAGE_SYS_HEALTH;
    for (i = 0; i < 8; i++) r.data[i] = (uint8_t)(0xa0u + i);
    CS_CHECK_EQ_U(cs_reply_encode(b, CS_REPLY_SIZE - 1u, &r), 0);
    CS_CHECK_EQ_U(cs_reply_encode(NULL, sizeof b, &r), 0);
    CS_CHECK_EQ_U(cs_reply_encode(b, sizeof b, NULL), 0);
    CS_CHECK_EQ_U(cs_reply_encode(b, sizeof b, &r), CS_REPLY_SIZE);
    CS_CHECK_EQ_U(b[0], CS_REPLY_MAGIC);
    CS_CHECK_EQ_U(b[1], 42); CS_CHECK_EQ_U(b[2], 7); CS_CHECK_EQ_U(b[3], CS_STATUS_OK);
    CS_CHECK_EQ_U(b[4], 0x50); CS_CHECK_EQ_U(b[5], CS_TOKEN_XOR);
    CS_CHECK_EQ_U(b[6], 0xd8); CS_CHECK_EQ_U(b[7], 0xf4); CS_CHECK_EQ_U(b[8], 0);
    CS_CHECK_MEM(b + 9, r.data, 8);
    crc = cs_crc16(b, 17, 0xffff);
    CS_CHECK_EQ_U(b[17], (uint8_t)crc); CS_CHECK_EQ_U(b[18], (uint8_t)(crc >> 8));
    CS_CHECK(cs_reply_decode(&d, b, CS_REPLY_SIZE));
    CS_CHECK_EQ_U(d.cmd_seq_echo, r.cmd_seq_echo); CS_CHECK_EQ_U(d.epoch, r.epoch);
    CS_CHECK_EQ_U(d.status, r.status); CS_CHECK_EQ_U(d.errsum, r.errsum);
    CS_CHECK_EQ_U(d.token_reply, r.token_reply); CS_CHECK_EQ(d.rx_rssi_dbm, -40);
    CS_CHECK_EQ(d.rx_snr_q2, -12); CS_CHECK_EQ_U(d.page_id, r.page_id);
    CS_CHECK_MEM(d.data, r.data, 8);
    CS_CHECK(!cs_reply_decode(NULL, b, CS_REPLY_SIZE));
    CS_CHECK(!cs_reply_decode(&d, NULL, CS_REPLY_SIZE));
    CS_CHECK(!cs_reply_decode(&d, b, CS_REPLY_SIZE - 1u));
    CS_CHECK(!cs_reply_decode(&d, b, CS_REPLY_SIZE + 1u));
    for (i = 0; i < CS_REPLY_SIZE; i++) {
        memcpy(bad, b, CS_REPLY_SIZE); bad[i] ^= 0x80;
        CS_CHECK(!cs_reply_decode(&d, bad, CS_REPLY_SIZE));
    }
    memcpy(bad, b, CS_REPLY_SIZE); bad[0] = CS_TELEMETRY_MAGIC;
    crc = cs_crc16(bad, 17, 0xffff); bad[17] = (uint8_t)crc; bad[18] = (uint8_t)(crc >> 8);
    CS_CHECK(!cs_reply_decode(&d, bad, CS_REPLY_SIZE));
}

static void reply_page_packers(void)
{
    cs_reply_t r;
    cs_reply_init(&r); r.status = CS_STATUS_STAGE_ARMED; r.cmd_seq_echo = 5;
    cs_reply_pack_sys_health(&r, 0xabcd, 8300, 0x12345678u);
    CS_CHECK_EQ_U(r.page_id, CS_PAGE_SYS_HEALTH);
    CS_CHECK_EQ_U(r.data[0], 0xcd); CS_CHECK_EQ_U(r.data[1], 0xab);
    CS_CHECK_EQ_U(r.data[2], 0x6c); CS_CHECK_EQ_U(r.data[3], 0x20);
    CS_CHECK_EQ_U(r.data[4], 0x78); CS_CHECK_EQ_U(r.data[5], 0x56);
    CS_CHECK_EQ_U(r.data[6], 0x34); CS_CHECK_EQ_U(r.data[7], 0x12);
    CS_CHECK_EQ_U(r.status, CS_STATUS_STAGE_ARMED); CS_CHECK_EQ_U(r.cmd_seq_echo, 5);
    CS_CHECK_EQ_U(r.token_reply, CS_TOKEN_XOR);
    cs_reply_pack_link_stats(&r, 300, 7, 42, -5, 1234);
    CS_CHECK_EQ_U(r.page_id, CS_PAGE_LINK_STATS);
    CS_CHECK_EQ_U(r.data[0], 0x2c); CS_CHECK_EQ_U(r.data[1], 0x01);
    CS_CHECK_EQ_U(r.data[2], 7); CS_CHECK_EQ_U(r.data[3], 0);
    CS_CHECK_EQ_U(r.data[4], 42); CS_CHECK_EQ_U(r.data[5], 0xfb);
    CS_CHECK_EQ_U(r.data[6], 0xd2); CS_CHECK_EQ_U(r.data[7], 0x04);
    cs_reply_pack_radio_cfg(&r, 869525000u, CS_RADIO_DEFAULT_CH, 14, 99);
    CS_CHECK_EQ_U(r.page_id, CS_PAGE_RADIO_CFG);
    CS_CHECK_EQ_U(r.data[0], 0x08); CS_CHECK_EQ_U(r.data[1], 0xe6);
    CS_CHECK_EQ_U(r.data[2], 0xd3); CS_CHECK_EQ_U(r.data[3], 0x33);
    CS_CHECK_EQ_U(r.data[4], CS_RADIO_DEFAULT_CH); CS_CHECK_EQ_U(r.data[5], 14);
    CS_CHECK_EQ_U(r.data[6], 99); CS_CHECK_EQ_U(r.data[7], 0);
    cs_reply_pack_nav_comparison(&r, 1234, -2, -32768, 32767);
    CS_CHECK_EQ_U(r.page_id, CS_PAGE_NAV_COMPARISON);
    CS_CHECK_EQ_U(r.data[0], 0xd2); CS_CHECK_EQ_U(r.data[1], 0x04);
    CS_CHECK_EQ_U(r.data[2], 0xfe); CS_CHECK_EQ_U(r.data[3], 0xff);
    CS_CHECK_EQ_U(r.data[4], 0x00); CS_CHECK_EQ_U(r.data[5], 0x80);
    CS_CHECK_EQ_U(r.data[6], 0xff); CS_CHECK_EQ_U(r.data[7], 0x7f);
    cs_reply_pack_sys_health(NULL, 0, 0, 0);
    cs_reply_pack_link_stats(NULL, 0, 0, 0, 0, 0);
    cs_reply_pack_radio_cfg(NULL, 0, 0, 0, 0);
    cs_reply_pack_nav_comparison(NULL, 0, 0, 0, 0);
}

static void misr_and_config_digest(void)
{
    static const uint8_t zeros[4] = {0};
    static const uint8_t text[] = {'1','2','3','4','5','6','7','8','9'};
    cs_config_digest_t a, b;
    memset(&a, 0, sizeof a); memset(&b, 0, sizeof b);
    CS_CHECK_EQ_U(cs_misr32(zeros, 0, 0xffffffffu), 0xffffffffu);
    CS_CHECK_EQ_U(cs_misr32(text, 0, 0x12345678u), 0x12345678u);
    CS_CHECK_EQ_U(cs_misr32(zeros, 1, 0u), 0u);
    CS_CHECK_EQ_U(cs_misr32(text, sizeof text, 0xffffffffu), 0x0376e6e7u);
    CS_CHECK_EQ_U(cs_misr32(NULL, 4, 0xdeadbeefu), 0xdeadbeefu);
    a.frequency_hz = 869525000u; a.sf = 7; a.power_dbm = 14; a.epoch = 7;
    a.last_cmd_seq = 2; a.baseline_cpa = 10132500u;
    a.origin_lat = 515000000; a.origin_lon = -1250000; a.origin_h_mm = 35000;
    a.trig_period_ms = 1000; a.trig_pulse_us = 486;
    b = a;
    CS_CHECK_EQ_U(cs_config_misr32(&a), cs_config_misr32(&b));
    CS_CHECK_EQ_U(cs_config_misr32(NULL), 0xffffffffu);
    b.trig_pulse_us = 487; CS_CHECK(cs_config_misr32(&a) != cs_config_misr32(&b));
    b = a; b.power_dbm = -9; CS_CHECK(cs_config_misr32(&a) != cs_config_misr32(&b));
    b = a; b.origin_lon = -1250001; CS_CHECK(cs_config_misr32(&a) != cs_config_misr32(&b));
    b = a; b.frequency_hz = 869587500u; CS_CHECK(cs_config_misr32(&a) != cs_config_misr32(&b));
}

CS_MAIN(rounding_and_na,nav_age_and_crc,queue_priority_and_overflow,cobs_capacity_and_encoder,async_analytic_motion,async_bracketing_counts_and_restart,imu_bad_samples_overflow_and_counts,decoder_unknown_repeats_and_recovery,radio_channel_grid,cmd_codec_and_rejection,reply_codec_and_rejection,reply_page_packers,misr_and_config_digest)
