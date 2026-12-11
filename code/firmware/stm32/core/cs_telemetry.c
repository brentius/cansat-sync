/* GPL-3.0-only. C twin of telemetry.encode/decode and link.apply_nav. */
#include "cs_telemetry.h"
/* The bare Zig target supplies no libc headers; these are standard C99
 * runtime declarations, resolved by the final firmware runtime/libm. */
#if __STDC_HOSTED__
#include <math.h>
#include <string.h>
#else
extern void *memset(void *,int,size_t);
extern double floor(double);
extern double fmod(double,double);
#define isfinite(x) __builtin_isfinite(x)
#endif
#include "cs_crc16.h"
static double even_round(double x) {
    double lo=floor(x), f=x-lo;
    if(f>0.5 || (f==0.5 && fmod(lo,2.0)!=0)) lo+=1;
    return lo;
}
int16_t cs_telemetry_i16(double value,double step) {
    double x;
    if(!isfinite(value) || !isfinite(step) || step<=0) return INT16_MIN;
    x=even_round(value/step);
    if(x>32767) x=32767;
    if(x< -32767) x=-32767;
    return (int16_t)x;
}
static uint32_t unsigned_scaled(double value,double step,double offset,uint32_t na) {
    double x;
    if(!isfinite(value) || !isfinite(step) || !isfinite(offset) || step<=0) return na;
    x=even_round((value-offset)/step);
    if(x<0) x=0;
    if(x>(double)(na-1u)) x=(double)(na-1u);
    return (uint32_t)x;
}
uint8_t cs_telemetry_u8(double value,double step,double offset) { return (uint8_t)unsigned_scaled(value,step,offset,255); }
uint16_t cs_telemetry_u16(double value,double step,double offset) { return (uint16_t)unsigned_scaled(value,step,offset,65535); }
uint8_t cs_telemetry_angle(double radians) {
    const double pi=3.141592653589793; double x;
    if(!isfinite(radians)) return 0;
    x=fmod(radians,pi);if(x<0) x+=pi;
    return (uint8_t)((unsigned)even_round(x/pi*256.0)&255u);
}
void cs_telemetry_init(cs_telemetry_t *t) {
    memset(t,0,sizeof *t);
    t->pressure_pa=UINT16_MAX;
    t->temperature_c=t->altitude_m=t->gps_e=t->gps_n=t->gps_u=t->trn_e=t->trn_n=t->pred_e=t->pred_n=INT16_MIN;
    t->trn_major_m=t->trn_minor_m=t->protection_m=t->time_to_go_s=t->pred_major_m=t->pred_minor_m=t->battery_v=UINT8_MAX;
}
static void put(uint8_t *p,uint32_t value,size_t n) { size_t i;for(i=0;i<n;i++) p[i]=(uint8_t)(value>>(8u*i)); }
static uint32_t get(const uint8_t *p,size_t n) { size_t i;uint32_t v=0;for(i=0;i<n;i++) v|=(uint32_t)p[i]<<(8u*i);return v; }
static int16_t get_i16(const uint8_t *p) { uint32_t v=get(p,2);return v>32767u ? (int16_t)(-1-(int32_t)(65535u-v)) : (int16_t)v; }
size_t cs_telemetry_encode(uint8_t *dst,size_t cap,const cs_telemetry_t *t) {
    uint16_t crc;
    if(!dst || !t || cap<40) return 0;
    dst[0]=CS_TELEMETRY_MAGIC;
    put(dst+1,t->seq,2);put(dst+3,t->t_ms,4);dst[7]=(uint8_t)((t->state&15u)|(t->flags&240u));
    put(dst+8,t->pressure_pa,2);put(dst+10,(uint32_t)t->temperature_c,2);put(dst+12,(uint32_t)t->altitude_m,2);
    put(dst+14,(uint32_t)t->gps_e,2);put(dst+16,(uint32_t)t->gps_n,2);put(dst+18,(uint32_t)t->gps_u,2);
    put(dst+20,(uint32_t)t->trn_e,2);put(dst+22,(uint32_t)t->trn_n,2);
    dst[24]=t->trn_major_m;dst[25]=t->trn_minor_m;dst[26]=t->trn_angle_rad;dst[27]=t->protection_m;dst[28]=t->landmarks;
    put(dst+29,(uint32_t)t->pred_e,2);put(dst+31,(uint32_t)t->pred_n,2);
    dst[33]=t->time_to_go_s;dst[34]=t->pred_major_m;dst[35]=t->pred_minor_m;dst[36]=t->pred_angle_rad;dst[37]=t->battery_v;
    crc=cs_crc16(dst,38,65535);put(dst+38,crc,2);return 40;
}
bool cs_telemetry_decode(cs_telemetry_t *t,const uint8_t *src,size_t len) {
    if(!t || !src || len!=40 || src[0]!=CS_TELEMETRY_MAGIC || cs_crc16(src,38,65535)!=get(src+38,2)) return false;
    t->seq=(uint16_t)get(src+1,2);t->t_ms=get(src+3,4);t->state=src[7]&15u;t->flags=src[7]&240u;
    t->pressure_pa=(uint16_t)get(src+8,2);t->temperature_c=get_i16(src+10);t->altitude_m=get_i16(src+12);
    t->gps_e=get_i16(src+14);t->gps_n=get_i16(src+16);t->gps_u=get_i16(src+18);t->trn_e=get_i16(src+20);t->trn_n=get_i16(src+22);
    t->trn_major_m=src[24];t->trn_minor_m=src[25];t->trn_angle_rad=src[26];t->protection_m=src[27];t->landmarks=src[28];
    t->pred_e=get_i16(src+29);t->pred_n=get_i16(src+31);t->time_to_go_s=src[33];t->pred_major_m=src[34];t->pred_minor_m=src[35];t->pred_angle_rad=src[36];t->battery_v=src[37];
    return true;
}
void cs_apply_nav(cs_telemetry_t *t,const cs_link_nav_t *nav,double max_age_s,uint32_t now_tick) {
    const uint8_t mask=CS_FLAG_TRN_VALID|CS_FLAG_PRED_VALID|CS_FLAG_CAMERA_OK;
    bool stale=nav && max_age_s>=0 && ((double)(uint32_t)(now_tick-nav->tick)/1000000.0)>max_age_s;
    if(!t) return;
    t->flags&=(uint8_t)~mask;
    if(!nav || stale) {
        t->trn_e=t->trn_n=t->pred_e=t->pred_n=INT16_MIN;
        t->trn_major_m=t->trn_minor_m=t->protection_m=t->time_to_go_s=t->pred_major_m=t->pred_minor_m=UINT8_MAX;
        t->trn_angle_rad=t->pred_angle_rad=t->landmarks=0;
        return;
    }
    t->flags|=nav->flags&mask;
    t->trn_e=nav->trn_e;t->trn_n=nav->trn_n;t->trn_major_m=nav->trn_major_m;t->trn_minor_m=nav->trn_minor_m;t->trn_angle_rad=nav->trn_angle_rad;
    t->protection_m=nav->protection_m;t->landmarks=nav->landmarks;t->pred_e=nav->pred_e;t->pred_n=nav->pred_n;t->time_to_go_s=nav->time_to_go_s;
    t->pred_major_m=nav->pred_major_m;t->pred_minor_m=nav->pred_minor_m;t->pred_angle_rad=nav->pred_angle_rad;
}
/* ---- CS-AIR v2 uplink CMD (0x5C) and REPLY (0xC6) ---- */
static int8_t get_i8(const uint8_t *p) { return p[0]>127u ? (int8_t)(-1-(int32_t)(255u-p[0])) : (int8_t)p[0]; }
uint32_t cs_radio_channel_hz(uint8_t ch) {
    if(ch>=CS_RADIO_CHANNELS) return 0;
    return CS_RADIO_BASE_HZ+(uint32_t)ch*CS_RADIO_STEP_HZ;
}
uint8_t cs_radio_freq_channel(uint32_t hz) {
    uint32_t offset;
    if(hz<CS_RADIO_BASE_HZ) return 255u;
    offset=hz-CS_RADIO_BASE_HZ;
    if(offset%CS_RADIO_STEP_HZ!=0u) return 255u;
    offset/=CS_RADIO_STEP_HZ;
    return offset<CS_RADIO_CHANNELS ? (uint8_t)offset : 255u;
}
size_t cs_cmd_encode(uint8_t *dst,size_t cap,const cs_cmd_t *cmd) {
    uint16_t crc;
    if(!dst || !cmd || cap<CS_CMD_SIZE) return 0;
    dst[0]=CS_CMD_MAGIC;dst[1]=cmd->cmd_seq;dst[2]=cmd->epoch_target;dst[3]=cmd->opcode;
    dst[4]=cmd->cmd_flags;dst[5]=cmd->token;
    dst[6]=cmd->arg[0];dst[7]=cmd->arg[1];dst[8]=cmd->arg[2];dst[9]=cmd->arg[3];
    crc=cs_crc16(dst,10,65535);put(dst+10,crc,2);return CS_CMD_SIZE;
}
bool cs_cmd_decode(cs_cmd_t *cmd,const uint8_t *src,size_t len) {
    if(!cmd || !src || len!=CS_CMD_SIZE || src[0]!=CS_CMD_MAGIC || cs_crc16(src,10,65535)!=get(src+10,2)) return false;
    cmd->cmd_seq=src[1];cmd->epoch_target=src[2];cmd->opcode=src[3];cmd->cmd_flags=src[4];cmd->token=src[5];
    cmd->arg[0]=src[6];cmd->arg[1]=src[7];cmd->arg[2]=src[8];cmd->arg[3]=src[9];
    return true;
}
void cs_reply_init(cs_reply_t *reply) {
    if(!reply) return;
    memset(reply,0,sizeof *reply);
    reply->status=CS_STATUS_OK;reply->token_reply=CS_TOKEN_XOR;
    reply->rx_rssi_dbm=-128;reply->rx_snr_q2=-128;
}
size_t cs_reply_encode(uint8_t *dst,size_t cap,const cs_reply_t *reply) {
    uint16_t crc;
    if(!dst || !reply || cap<CS_REPLY_SIZE) return 0;
    dst[0]=CS_REPLY_MAGIC;dst[1]=reply->cmd_seq_echo;dst[2]=reply->epoch;dst[3]=reply->status;dst[4]=reply->errsum;
    dst[5]=reply->token_reply;dst[6]=(uint8_t)reply->rx_rssi_dbm;dst[7]=(uint8_t)reply->rx_snr_q2;dst[8]=reply->page_id;
    dst[9]=reply->data[0];dst[10]=reply->data[1];dst[11]=reply->data[2];dst[12]=reply->data[3];
    dst[13]=reply->data[4];dst[14]=reply->data[5];dst[15]=reply->data[6];dst[16]=reply->data[7];
    crc=cs_crc16(dst,17,65535);put(dst+17,crc,2);return CS_REPLY_SIZE;
}
bool cs_reply_decode(cs_reply_t *reply,const uint8_t *src,size_t len) {
    size_t i;
    if(!reply || !src || len!=CS_REPLY_SIZE || src[0]!=CS_REPLY_MAGIC || cs_crc16(src,17,65535)!=get(src+17,2)) return false;
    reply->cmd_seq_echo=src[1];reply->epoch=src[2];reply->status=src[3];reply->errsum=src[4];reply->token_reply=src[5];
    reply->rx_rssi_dbm=get_i8(src+6);reply->rx_snr_q2=get_i8(src+7);reply->page_id=src[8];
    for(i=0;i<8u;i++) reply->data[i]=src[9u+i];
    return true;
}
uint32_t cs_misr32(const uint8_t *data,size_t len,uint32_t init) {
    uint32_t m=init;size_t i;unsigned k;
    if(!data) return init;
    for(i=0;i<len;i++) {
        m^=(uint32_t)data[i]<<24;
        for(k=0;k<8u;k++) m=(m&UINT32_C(0x80000000))?(m<<1)^UINT32_C(0x04c11db7):(m<<1);
    }
    return m;
}
uint32_t cs_config_misr32(const cs_config_digest_t *cfg) {
    uint8_t s[28];
    if(!cfg) return UINT32_C(0xffffffff);
    put(s,cfg->frequency_hz,4);s[4]=cfg->sf;s[5]=(uint8_t)cfg->power_dbm;s[6]=cfg->epoch;s[7]=cfg->last_cmd_seq;
    put(s+8,cfg->baseline_cpa,4);
    put(s+12,(uint32_t)cfg->origin_lat,4);put(s+16,(uint32_t)cfg->origin_lon,4);put(s+20,(uint32_t)cfg->origin_h_mm,4);
    put(s+24,cfg->trig_period_ms,2);put(s+26,cfg->trig_pulse_us,2);
    return cs_misr32(s,sizeof s,UINT32_C(0xffffffff));
}
void cs_reply_pack_sys_health(cs_reply_t *r,uint16_t health,uint16_t battery_mv,uint32_t misr32) {
    if(!r) return;
    r->page_id=CS_PAGE_SYS_HEALTH;
    put(r->data,health,2);put(r->data+2,battery_mv,2);put(r->data+4,misr32,4);
}
void cs_reply_pack_link_stats(cs_reply_t *r,uint16_t pi_rx_crc,uint16_t pi_rx_lost,uint8_t pi_age_ds,int8_t mcu_temp_c,uint16_t duty_rem_cs) {
    if(!r) return;
    r->page_id=CS_PAGE_LINK_STATS;
    put(r->data,pi_rx_crc,2);put(r->data+2,pi_rx_lost,2);
    r->data[4]=pi_age_ds;r->data[5]=(uint8_t)mcu_temp_c;put(r->data+6,duty_rem_cs,2);
}
void cs_reply_pack_radio_cfg(cs_reply_t *r,uint32_t freq_hz,uint8_t ch_idx,int8_t power_dbm,uint16_t rx_cmd_count) {
    if(!r) return;
    r->page_id=CS_PAGE_RADIO_CFG;
    put(r->data,freq_hz,4);r->data[4]=ch_idx;r->data[5]=(uint8_t)power_dbm;put(r->data+6,rx_cmd_count,2);
}
void cs_reply_pack_nav_comparison(cs_reply_t *r,int16_t gps_pred_e,int16_t gps_pred_n,int16_t imu_pred_e,int16_t imu_pred_n) {
    if(!r) return;
    r->page_id=CS_PAGE_NAV_COMPARISON;
    put(r->data,(uint32_t)gps_pred_e,2);put(r->data+2,(uint32_t)gps_pred_n,2);
    put(r->data+4,(uint32_t)imu_pred_e,2);put(r->data+6,(uint32_t)imu_pred_n,2);
}
