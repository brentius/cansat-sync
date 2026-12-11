/* GPL-3.0-only. W25Q128JV and SX1262 board.h backends; see SOURCES.md.
 * Poll never waits for BUSY or nonvolatile writes. Flash startup probing may
 * issue four short commands once BUSY clears; ordinary polling uses one.
 * Radio receive uses the same single-command-per-poll budget: a bounded RX
 * window is opened by drv_radio_listen() and its IRQ/buffer reads are staged
 * across calls so SPI2 stays available to the NOR logger. rxen/dio1 are
 * optional (NULL) so a TX-only IO table stays valid. */
#ifndef DRV_DEVICES_H
#define DRV_DEVICES_H
#include "drv_bus.h"
#include "../board/board.h"
typedef struct {
    drv_spi_t bus;
    uint32_t deadline, next_poll, errors;
    bool ok, busy, probing;
} drv_flash_t;
void drv_flash_init(drv_flash_t *, drv_spi_t);
void drv_flash_poll(drv_flash_t *, uint32_t);
bool drv_flash_read(drv_flash_t *,uint32_t,uint8_t *,size_t);
bool drv_flash_program(drv_flash_t *,uint32_t,const uint8_t *,size_t,uint32_t);
bool drv_flash_erase(drv_flash_t *,uint32_t,uint32_t);
typedef struct {
    void *ctx;
    bool (*busy)(void *);
    void (*reset)(void *,bool asserted);
    void (*txen)(void *,bool on);
    void (*rxen)(void *,bool on);
    bool (*dio1)(void *);
} drv_radio_io_t;
typedef struct {
    drv_spi_t bus;
    drv_radio_io_t io;
    board_radio_cfg_t cfg;
    uint32_t deadline, next_poll, errors, tx_count;
    uint8_t packet[255], len, offset, stage, tx_stage;
    uint32_t rx_count, rx_crc_errors;
    uint8_t rx_packet[255], rx_len, rx_offset, rx_stage;
    int8_t rx_rssi_dbm, rx_snr_q2;
    uint32_t rx_timeout_us;
    bool configured, ok, transmitting, receiving, rx_ready;
} drv_radio_t;
void drv_radio_init(drv_radio_t *,drv_spi_t,drv_radio_io_t,uint32_t);
bool drv_radio_configure(drv_radio_t *,const board_radio_cfg_t *,uint32_t);
bool drv_radio_send(drv_radio_t *,const uint8_t *,size_t,uint32_t);
/* Open a bounded RX window (<=16 s). Refused while another window or a
 * transmission is active; drv_radio_send() instead aborts an active window, so
 * TX always wins rather than silently overlapping RXEN and TXEN. */
bool drv_radio_listen(drv_radio_t *, uint32_t timeout_us, uint32_t now);
/* Copy the received frame and its RSSI/SNR; 0 when nothing is ready or the
 * caller's buffer is too small (the frame is then kept for a larger one). */
size_t drv_radio_recv(drv_radio_t *, uint8_t *out, size_t cap, int8_t *rssi_dbm, int8_t *snr_q2);
void drv_radio_poll(drv_radio_t *,uint32_t);
uint32_t drv_radio_pll(uint32_t hz);
#endif
