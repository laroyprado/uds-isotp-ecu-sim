/*
 * isotp.h - ISO 15765-2 (ISO-TP) transport layer for classic CAN.
 *
 * Portable C11, no heap, no OS calls, no global state. The caller owns every buffer and
 * provides the time: all functions that need it take a millisecond counter (uint32_t, wrap
 * around is handled). One `isotp_link_t` is one pair of CAN ids (tx_id/rx_id) and can send and
 * receive at the same time.
 *
 * Typical use:
 *
 *     static uint8_t rx_buf[4095];
 *     isotp_config_t cfg;
 *     isotp_config_init(&cfg);
 *     cfg.tx_id = 0x7E8; cfg.rx_id = 0x7E0;
 *     cfg.rx_buf = rx_buf; cfg.rx_cap = sizeof rx_buf;
 *     cfg.send = my_can_send;  cfg.on_message = my_handler;
 *     isotp_link_t link;
 *     isotp_init(&link, &cfg);
 *
 *     // for every received CAN frame:   isotp_on_frame(&link, now_ms, id, 0, data, len);
 *     // regularly (every ms or so):     isotp_poll(&link, now_ms);
 *     // to send:                        isotp_send(&link, now_ms, payload, payload_len);
 *
 * Not supported (see docs/isotp-state-machine.md): CAN FD, messages above 4095 bytes,
 * mixed or extended addressing bytes, receiver-generated flow control WAIT frames.
 */
#ifndef ISOTP_H
#define ISOTP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ISOTP_MAX_MESSAGE 4095u /* FF_DL is 12 bits */

typedef enum {
    ISOTP_OK = 0,
    ISOTP_E_ARG,        /* bad argument */
    ISOTP_E_BUSY,       /* a transmission is already in progress */
    ISOTP_E_TOO_LONG,   /* payload larger than ISOTP_MAX_MESSAGE */
    ISOTP_E_N_AS,       /* sender could not put a frame on the bus in time */
    ISOTP_E_N_AR,       /* receiver could not put its flow control on the bus in time */
    ISOTP_E_N_BS,       /* no flow control arrived after FF or at the end of a block */
    ISOTP_E_N_CR,       /* next consecutive frame did not arrive */
    ISOTP_E_WRONG_SN,   /* consecutive frame with the wrong sequence number */
    ISOTP_E_UNEXP_PDU,  /* a new SF or FF arrived while a message was being received */
    ISOTP_E_WFT_OVRN,   /* the peer sent too many flow control WAIT frames */
    ISOTP_E_BUF_OVFLW,  /* message does not fit in the receive buffer (or peer said OVFLW) */
    ISOTP_E_INVALID_FS, /* flow control with a reserved flow status */
    ISOTP_E_DLC,        /* frame shorter than its PCI says */
    ISOTP_E_BUS,        /* the send callback reported a hard error */
    ISOTP_E_STMIN       /* peer violated our STmin (only when strict_stmin is set) */
} isotp_result_t;

typedef enum {
    ISOTP_EV_TX_DONE,    /* whole message handed to the bus; result is ISOTP_OK */
    ISOTP_EV_TX_ABORTED, /* transmission failed; result says why */
    ISOTP_EV_RX_ABORTED  /* reception failed; result says why */
} isotp_event_t;

/* Return values of the send callback. */
#define ISOTP_SEND_OK 0
#define ISOTP_SEND_BUSY 1 /* try again later; N_As / N_Ar is running */
#define ISOTP_SEND_ERR (-1)

/* Puts one CAN frame on the bus. `len` is 1..8. */
typedef int (*isotp_send_fn)(void *ctx, uint32_t id, int extended, const uint8_t *data, uint8_t len);

/* Called when a whole message has been received. `data` is only valid during the call. */
typedef void (*isotp_message_fn)(void *ctx, const uint8_t *data, uint16_t len);

typedef void (*isotp_event_fn)(void *ctx, isotp_event_t ev, isotp_result_t result);

typedef struct {
    uint32_t tx_id;
    uint32_t rx_id;
    uint8_t extended; /* 1: 29-bit ids on both directions */

    uint8_t *rx_buf; /* reassembly buffer, owned by the caller */
    uint16_t rx_cap;

    /* Flow control we ask the peer to use when it sends to us. */
    uint8_t block_size; /* 0: send everything without another flow control */
    uint8_t st_min;     /* 0x00..0x7F ms, 0xF1..0xF9 = 100..900 us */

    /* Timeouts in ms. ISO 15765-2 uses 1000 for all four. */
    uint16_t n_as_ms, n_ar_ms, n_bs_ms, n_cr_ms;
    uint8_t max_fc_wait; /* how many peer WAIT frames we accept in a row */

    uint8_t padding;  /* 1: always send 8-byte frames filled with pad_byte */
    uint8_t pad_byte;

    uint8_t single_frame_only; /* functional addressing: FF is ignored, no flow control sent */
    uint8_t strict_stmin;      /* 1: abort when the peer sends CFs faster than st_min */

    isotp_send_fn send;
    void *send_ctx;
    isotp_message_fn on_message;
    isotp_event_fn on_event; /* optional */
    void *cb_ctx;            /* context for on_message and on_event */
} isotp_config_t;

typedef struct {
    uint32_t tx_messages, rx_messages;
    uint32_t tx_frames, rx_frames;
    uint32_t tx_aborts, rx_aborts;
    uint32_t rx_ignored;         /* frames for this link that were not valid in the current state */
    uint32_t stmin_violations;   /* CFs that arrived earlier than our st_min */
} isotp_stats_t;

/* Fields are public only so that links can be allocated statically. Do not touch them. */
typedef struct {
    isotp_config_t cfg;
    struct {
        uint8_t state, sn, blk, fs, armed, last_valid;
        uint16_t len, off;
        uint32_t deadline, last_cf;
    } rx;
    struct {
        uint8_t state, sn, armed, wft, blk_left, stmin_ms;
        uint8_t bs;
        uint16_t len, off;
        const uint8_t *data;
        uint32_t deadline, next_cf;
    } tx;
    isotp_stats_t stats;
} isotp_link_t;

/* Fills `cfg` with defaults: 1000 ms timeouts, BS 0, STmin 0, padding with 0xCC, 10 WAITs. */
void isotp_config_init(isotp_config_t *cfg);

/* Validates the configuration and resets the link. */
isotp_result_t isotp_init(isotp_link_t *link, const isotp_config_t *cfg);

/* Drops any transfer in progress in both directions without raising events. */
void isotp_reset(isotp_link_t *link);

/*
 * Starts sending `len` bytes (1..4095). The data is NOT copied: it must stay valid and
 * unchanged until ISOTP_EV_TX_DONE or ISOTP_EV_TX_ABORTED. Short messages can finish (and call
 * on_event) before this function returns.
 */
isotp_result_t isotp_send(isotp_link_t *link, uint32_t now_ms, const uint8_t *data, uint16_t len);

/* Feeds one CAN frame. Returns 1 if the frame belongs to this link (id matched), else 0. */
int isotp_on_frame(isotp_link_t *link, uint32_t now_ms, uint32_t id, int extended,
                   const uint8_t *data, uint8_t len);

/* Runs timers, STmin pacing and retries of busy sends. Call it often (every ms is plenty). */
void isotp_poll(isotp_link_t *link, uint32_t now_ms);

int isotp_tx_busy(const isotp_link_t *link);
int isotp_rx_busy(const isotp_link_t *link);
const isotp_stats_t *isotp_stats(const isotp_link_t *link);

/* Decodes an STmin byte to whole milliseconds (sub-millisecond codes round up to 1). */
uint8_t isotp_stmin_to_ms(uint8_t st_min);

const char *isotp_strerror(isotp_result_t r);

#ifdef __cplusplus
}
#endif

#endif /* ISOTP_H */
