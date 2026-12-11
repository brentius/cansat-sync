/* GPL-3.0-only. Command-level NOR and SX1262 device models.
 * CS_SOURCES: drivers/drv_devices.c */
#include "cs_test.h"
#include "../drivers/drv_devices.h"
typedef struct {
    uint8_t mem[8192], packet[255], rx_mem[256], status, packet_type, last[32];
    size_t len, max_n, rx_len;
    uint8_t rx_off, rssi_raw, snr;
    uint16_t irq;
    unsigned calls, reset_count, tx_start, irq_reads;
    bool fail, busy, txen, rxen, dio1, reset;
} fake_t;
static bool xfer(void *ctx,drv_spi_device_t dev,const uint8_t *tx,uint8_t *rx,size_t n)
{
    fake_t *f=ctx; size_t i; uint32_t addr;
    f->calls++; if(f->fail) return false;
    if(rx) memset(rx,0,n);
    if(dev==DRV_FLASH) {
        switch(tx[0]) {
        case 0x9f:
            /* W25Q128JV ignores identification commands during BUSY. */
            if(rx && !(f->status&1u)) { rx[1]=0xef; rx[2]=0x40; rx[3]=0x18; }
            break;
        case 0x05: if(rx) rx[1]=f->status; break;
        case 0x06: f->status|=2; break;
        case 0x03:
            addr=(uint32_t)tx[1]<<16|(uint32_t)tx[2]<<8|tx[3];
            for(i=4;i<n;i++) rx[i]=f->mem[(addr+i-4)%sizeof f->mem];
            break;
        case 0x02:
            if(!(f->status&2)) return false;
            addr=(uint32_t)tx[1]<<16|(uint32_t)tx[2]<<8|tx[3];
            for(i=4;i<n;i++) f->mem[(addr+i-4)%sizeof f->mem]&=tx[i];
            f->status=1; break;
        case 0x20:
            if(!(f->status&2)) return false;
            addr=(uint32_t)tx[1]<<16|(uint32_t)tx[2]<<8|tx[3];
            memset(f->mem+addr%sizeof f->mem,255,4096); f->status=1; break;
        default: break;
        }
    } else {
        if(n>f->max_n) f->max_n=n;
        f->len=n; memcpy(f->last,tx,n>32?32:n);
        switch(tx[0]) {
        case 0x8a: f->packet_type=tx[1]; break;
        case 0x11: if(rx) rx[2]=f->packet_type; break;
        case 0x12: f->irq_reads++; if(rx) { rx[2]=(uint8_t)(f->irq>>8); rx[3]=(uint8_t)f->irq; } break;
        case 0x13: if(rx) { rx[2]=(uint8_t)f->rx_len; rx[3]=f->rx_off; } break;
        case 0x14: if(rx) { rx[2]=f->rssi_raw; rx[3]=f->snr; } break;
        case 0x02: f->irq=0; break;
        case 0x0e: for(i=2;i<n;i++) f->packet[tx[1]+i-2]=tx[i]; break;
        case 0x1e:
            addr=(uint32_t)tx[1]+tx[2];
            for(i=3;i<n;i++) rx[i]=f->rx_mem[(addr+i-3)%sizeof f->rx_mem];
            break;
        case 0x83: f->tx_start++; break;
        default: break;
        }
    }
    return true;
}
static bool busy(void *ctx) { return ((fake_t *)ctx)->busy; }
static void reset(void *ctx,bool on) { fake_t *f=ctx; f->reset=on; f->reset_count++; }
static void txen(void *ctx,bool on) { fake_t *f=ctx; f->txen=on; if(on) f->rxen=false; }
static void rxen(void *ctx,bool on) { fake_t *f=ctx; f->rxen=on; if(on) f->txen=false; }
static bool dio1(void *ctx) { return ((fake_t *)ctx)->dio1; }
CS_TEST(nor_bounds_busy_and_failure)
{
    fake_t f={0}; drv_flash_t d; uint8_t buf[256],out[256];
    memset(f.mem,255,sizeof f.mem); memset(buf,0xa5,sizeof buf);
    drv_flash_init(&d,(drv_spi_t){&f,xfer}); CS_CHECK(d.ok);
    CS_CHECK(!drv_flash_program(&d,250,buf,10,0)); CS_CHECK(!drv_flash_erase(&d,1,0));
    CS_CHECK(!drv_flash_read(&d,0xffffffu,out,2)); CS_CHECK(!drv_flash_read(&d,0,out,257));
    CS_CHECK(drv_flash_program(&d,256,buf,256,0)); CS_CHECK(d.busy);
    CS_CHECK(!drv_flash_read(&d,256,out,256)); drv_flash_poll(&d,1000); CS_CHECK(d.busy);
    f.status=0; drv_flash_poll(&d,2000); CS_CHECK(!d.busy);
    CS_CHECK(drv_flash_read(&d,256,out,256)); CS_CHECK_MEM(out,buf,256);
    CS_CHECK(drv_flash_erase(&d,0,3000)); f.status=0; drv_flash_poll(&d,4000);
    CS_CHECK(drv_flash_read(&d,256,out,256)); memset(buf,255,sizeof buf); CS_CHECK_MEM(out,buf,256);
    CS_CHECK(drv_flash_program(&d,0,buf,1,5000)); drv_flash_poll(&d,1000000);
    CS_CHECK(!d.ok); CS_CHECK(d.errors>0); CS_CHECK(!d.busy);
    f.fail=true; drv_flash_init(&d,(drv_spi_t){&f,xfer}); CS_CHECK(!d.ok);
}
CS_TEST(radio_staged_tx_and_timeouts)
{
    fake_t f={0}; drv_radio_t d; uint8_t p[255]; uint32_t now;
    board_radio_cfg_t cfg={869525000,7,125000,1,8,true,false,false,14,1800};
    memset(p,0xa5,sizeof p);
    drv_radio_init(&d,(drv_spi_t){&f,xfer},(drv_radio_io_t){&f,busy,reset,txen,rxen,dio1},0);
    cfg.tcxo_mv=1900; CS_CHECK(!drv_radio_configure(&d,&cfg,0)); cfg.tcxo_mv=1800;
    CS_CHECK(drv_radio_configure(&d,&cfg,0));
    CS_CHECK(!drv_radio_send(&d,p,40,0));
    for(now=0;now<100000;now+=100) drv_radio_poll(&d,now);
    CS_CHECK(d.ok); CS_CHECK(!f.txen); CS_CHECK(!f.rxen); CS_CHECK(f.reset_count>=2);
    /* round(869525000 * 2^25 / 32000000), computed independently. */
    CS_CHECK_EQ(drv_radio_pll(869525000),911763046u);
    CS_CHECK(drv_radio_send(&d,p,255,now)); CS_CHECK(d.transmitting);
    CS_CHECK(!drv_radio_send(&d,p,40,now));
    for(;now<200000;now+=100) drv_radio_poll(&d,now);
    CS_CHECK_EQ(f.tx_start,1); CS_CHECK(f.txen); CS_CHECK_MEM(p,f.packet,255);
    CS_CHECK(f.max_n<=18); f.irq=1; drv_radio_poll(&d,now+2000);
    CS_CHECK_EQ(d.tx_count,1); CS_CHECK(!f.txen && !d.transmitting);
    CS_CHECK(drv_radio_send(&d,p,40,now+3000));
    drv_radio_poll(&d,now+6000000); CS_CHECK(!f.txen && !d.ok); CS_CHECK(d.errors>0);
    f.busy=true;
    for(now=7000000;now<7400000;now+=1000) drv_radio_poll(&d,now);
    CS_CHECK(!d.ok); CS_CHECK(!f.txen);
}
/* RXEN/DIO1 wiring, RxDone buffer readback, CrcErr, Timeout and TX preemption. */
CS_TEST(radio_rx_window_and_errors)
{
    fake_t f={0}; drv_radio_t d; board_radio_cfg_t cfg={869525000,7,125000,1,8,true,false,false,14,1800};
    uint8_t cmd[12]={0x5c,1,2,3,4,5,6,7,8,9,10,11},out[12]; int8_t rssi,snr;
    uint32_t now,t; unsigned i;
    drv_radio_init(&d,(drv_spi_t){&f,xfer},(drv_radio_io_t){&f,busy,reset,txen,rxen,dio1},0);
    CS_CHECK(drv_radio_configure(&d,&cfg,0));
    for(now=0;now<100000;now+=100) drv_radio_poll(&d,now);
    CS_CHECK(d.ok);
    /* Argument and state guards. */
    CS_CHECK(!drv_radio_listen(&d,0,now)); CS_CHECK(!drv_radio_listen(&d,17000000u,now));
    CS_CHECK(drv_radio_listen(&d,150000u,now));
    CS_CHECK(!drv_radio_listen(&d,150000u,now));
    t=now;
    for(;t<now+5000u;t+=100) drv_radio_poll(&d,t);
    CS_CHECK(d.receiving); CS_CHECK_EQ_U(d.rx_stage,4);
    CS_CHECK(f.rxen); CS_CHECK(!f.txen);              /* never both directions */
    CS_CHECK_EQ_U(f.last[0],0x82);                    /* SetRx, 150 ms in steps */
    CS_CHECK_EQ_U(f.last[1],0); CS_CHECK_EQ_U(f.last[2],0x25); CS_CHECK_EQ_U(f.last[3],0x80);
    /* DIO1 low: no SPI IRQ poll until the software fallback window. */
    { unsigned reads=f.irq_reads; uint32_t t2=t+1000u;
      for(;t2<t+15000u;t2+=1000u) drv_radio_poll(&d,t2);
      CS_CHECK_EQ_U(f.irq_reads,reads); CS_CHECK(d.receiving); }
    /* RxDone: GetRxBufferStatus, chunked ReadBuffer, GetPacketStatus. */
    f.dio1=true; f.irq=0x0002; f.rx_len=12; f.rx_off=0; f.rssi_raw=120; f.snr=24;
    memcpy(f.rx_mem,cmd,sizeof cmd);
    for(i=0;i<20u;i++) drv_radio_poll(&d,t+16000u+i*1000u);
    CS_CHECK(d.rx_ready); CS_CHECK(!d.receiving); CS_CHECK(!f.rxen);
    CS_CHECK_EQ_U(d.rx_count,1); CS_CHECK_EQ_U(d.rx_len,12);
    CS_CHECK_EQ_U(drv_radio_recv(&d,out,4,0,0),0);   /* too small: keeps frame */
    CS_CHECK_EQ_U(drv_radio_recv(&d,out,sizeof out,&rssi,&snr),12);
    CS_CHECK_MEM(out,cmd,12); CS_CHECK_EQ(rssi,-60); CS_CHECK_EQ(snr,24);
    CS_CHECK_EQ_U(drv_radio_recv(&d,out,sizeof out,&rssi,&snr),0);
    /* CrcErr closes the window and counts; no frame is queued. */
    now=t+40000u; f.irq=0; f.dio1=false;
    CS_CHECK(drv_radio_listen(&d,150000u,now));
    for(i=0;i<5u;i++) drv_radio_poll(&d,now+i*1000u);
    CS_CHECK_EQ_U(d.rx_stage,4); f.irq=0x0040; f.dio1=true;
    for(i=6;i<12u;i++) drv_radio_poll(&d,now+i*1000u);
    CS_CHECK_EQ_U(d.rx_crc_errors,1); CS_CHECK(!d.receiving); CS_CHECK(!d.rx_ready); CS_CHECK(!f.rxen);
    /* Timeout IRQ closes the window without an error or a frame. */
    now+=100000u; f.irq=0; f.dio1=false;
    CS_CHECK(drv_radio_listen(&d,150000u,now));
    for(i=0;i<5u;i++) drv_radio_poll(&d,now+i*1000u);
    f.irq=0x0200; f.dio1=true;
    for(i=6;i<12u;i++) drv_radio_poll(&d,now+i*1000u);
    CS_CHECK(!d.receiving); CS_CHECK_EQ_U(d.rx_count,1); CS_CHECK_EQ_U(d.rx_crc_errors,1); CS_CHECK(!f.rxen);
    /* A send preempts an open window (half duplex). */
    now+=100000u; f.irq=0; f.dio1=false;
    CS_CHECK(drv_radio_listen(&d,150000u,now));
    for(i=0;i<3u;i++) drv_radio_poll(&d,now+i*1000u);
    CS_CHECK(drv_radio_send(&d,cmd,sizeof cmd,now+3000u));
    CS_CHECK(!d.receiving); CS_CHECK_EQ_U(d.rx_stage,0); CS_CHECK(!f.rxen);
    /* A later listen is accepted once the frame has been consumed. */
    for(i=0;i<40u && d.transmitting;i++) { if(f.tx_start) f.irq=1; drv_radio_poll(&d,now+4000u+i*1000u); }
    CS_CHECK(!d.transmitting); CS_CHECK_EQ_U(d.tx_count,1); CS_CHECK(!f.txen);
    CS_CHECK(drv_radio_listen(&d,150000u,now+100000u));
}
CS_TEST(nor_reset_during_write)
{
    fake_t f={0}; drv_flash_t d;
    f.status=1;
    drv_flash_init(&d,(drv_spi_t){&f,xfer});
    CS_CHECK(!d.ok);
    drv_flash_poll(&d,1000); CS_CHECK(!d.ok);
    f.status=0;
    drv_flash_poll(&d,2000);
    /* Complete bounded startup probing after the interrupted erase finishes. */
    drv_flash_poll(&d,3000); drv_flash_poll(&d,4000); drv_flash_poll(&d,5000);
    CS_CHECK(d.ok); CS_CHECK(!d.busy); CS_CHECK_EQ_U(d.errors,0);
}
CS_MAIN(nor_bounds_busy_and_failure,radio_staged_tx_and_timeouts,radio_rx_window_and_errors,nor_reset_during_write)
