#include "isotp/isotp.h"

#include <string.h>

enum { RX_IDLE, RX_SEND_FC, RX_WAIT_CF };
enum { TX_IDLE, TX_SEND, TX_WAIT_FC };
enum { PCI_SF = 0, PCI_FF = 1, PCI_CF = 2, PCI_FC = 3 };
enum { FS_CTS = 0, FS_WAIT = 1, FS_OVFLW = 2 };

/* true when `now` is at or past `deadline`, also across the 32-bit wrap around */
static int expired(uint32_t now, uint32_t deadline) { return (int32_t)(now - deadline) >= 0; }

static void event(isotp_link_t *l, isotp_event_t ev, isotp_result_t r) {
    if (l->cfg.on_event) l->cfg.on_event(l->cfg.cb_ctx, ev, r);
}

static void rx_abort(isotp_link_t *l, isotp_result_t r) {
    l->rx.state = RX_IDLE;
    l->stats.rx_aborts++;
    event(l, ISOTP_EV_RX_ABORTED, r);
}

static void tx_abort(isotp_link_t *l, isotp_result_t r) {
    l->tx.state = TX_IDLE;
    l->stats.tx_aborts++;
    event(l, ISOTP_EV_TX_ABORTED, r);
}

static void tx_done(isotp_link_t *l) {
    l->tx.state = TX_IDLE;
    l->stats.tx_messages++;
    event(l, ISOTP_EV_TX_DONE, ISOTP_OK);
}

static int put_frame(isotp_link_t *l, const uint8_t *f, uint8_t len) {
    uint8_t buf[8];
    if (l->cfg.padding) {
        memset(buf, l->cfg.pad_byte, sizeof buf);
        memcpy(buf, f, len);
        f = buf;
        len = 8;
    }
    int r = l->cfg.send(l->cfg.send_ctx, l->cfg.tx_id, l->cfg.extended, f, len);
    if (r == ISOTP_SEND_OK) l->stats.tx_frames++;
    return r;
}

uint8_t isotp_stmin_to_ms(uint8_t st) {
    if (st <= 0x7F) return st;
    if (st >= 0xF1 && st <= 0xF9) return 1; /* 100..900 us, rounded up to the ms tick */
    return 0x7F;                            /* reserved values: the standard says use the maximum */
}

void isotp_config_init(isotp_config_t *c) {
    memset(c, 0, sizeof *c);
    c->n_as_ms = c->n_ar_ms = c->n_bs_ms = c->n_cr_ms = 1000;
    c->max_fc_wait = 10;
    c->padding = 1;
    c->pad_byte = 0xCC;
}

isotp_result_t isotp_init(isotp_link_t *l, const isotp_config_t *c) {
    if (!l || !c || !c->send || !c->on_message) return ISOTP_E_ARG;
    if (!c->rx_buf || c->rx_cap == 0 || c->rx_cap > ISOTP_MAX_MESSAGE) return ISOTP_E_ARG;
    if (!c->n_as_ms || !c->n_ar_ms || !c->n_bs_ms || !c->n_cr_ms) return ISOTP_E_ARG;
    if (c->tx_id > (c->extended ? 0x1FFFFFFFu : 0x7FFu)) return ISOTP_E_ARG;
    if (c->rx_id > (c->extended ? 0x1FFFFFFFu : 0x7FFu)) return ISOTP_E_ARG;
    memset(l, 0, sizeof *l);
    l->cfg = *c;
    return ISOTP_OK;
}

void isotp_reset(isotp_link_t *l) {
    l->rx.state = RX_IDLE;
    l->tx.state = TX_IDLE;
}

int isotp_tx_busy(const isotp_link_t *l) { return l->tx.state != TX_IDLE; }
int isotp_rx_busy(const isotp_link_t *l) { return l->rx.state != RX_IDLE; }
const isotp_stats_t *isotp_stats(const isotp_link_t *l) { return &l->stats; }


static void rx_queue_fc(isotp_link_t *l, uint8_t fs) {
    l->rx.state = RX_SEND_FC;
    l->rx.fs = fs;
    l->rx.armed = 0;
}

static void service_rx(isotp_link_t *l, uint32_t now) {
    if (l->rx.state == RX_SEND_FC) {
        if (!l->rx.armed) {
            l->rx.armed = 1;
            l->rx.deadline = now + l->cfg.n_ar_ms;
        }
        uint8_t f[3] = {(uint8_t)(0x30 | l->rx.fs), l->cfg.block_size, l->cfg.st_min};
        int r = put_frame(l, f, 3);
        if (r == ISOTP_SEND_OK) {
            if (l->rx.fs == FS_CTS) {
                l->rx.state = RX_WAIT_CF;
                l->rx.deadline = now + l->cfg.n_cr_ms;
                l->rx.last_valid = 0;
            } else {
                l->rx.state = RX_IDLE; /* overflow notice sent, the abort was reported at the FF */
            }
        } else if (r == ISOTP_SEND_BUSY) {
            if (expired(now, l->rx.deadline)) {
                if (l->rx.fs == FS_CTS) rx_abort(l, ISOTP_E_N_AR);
                else l->rx.state = RX_IDLE;
            }
        } else {
            if (l->rx.fs == FS_CTS) rx_abort(l, ISOTP_E_BUS);
            else l->rx.state = RX_IDLE;
        }
    } else if (l->rx.state == RX_WAIT_CF && expired(now, l->rx.deadline)) {
        rx_abort(l, ISOTP_E_N_CR);
    }
}

static void rx_deliver(isotp_link_t *l, const uint8_t *data, uint16_t len) {
    l->stats.rx_messages++;
    l->cfg.on_message(l->cfg.cb_ctx, data, len);
}

static void rx_single(isotp_link_t *l, const uint8_t *d, uint8_t len) {
    uint8_t dl = d[0] & 0x0F;
    if (dl == 0 || dl > 7 || len < 1u + dl) { /* length 0 and >7 are reserved on classic CAN */
        l->stats.rx_ignored++;
        return;
    }
    if (l->rx.state != RX_IDLE) rx_abort(l, ISOTP_E_UNEXP_PDU);
    rx_deliver(l, d + 1, dl);
}

static void rx_first(isotp_link_t *l, const uint8_t *d, uint8_t len) {
    if (l->cfg.single_frame_only || len < 8) {
        l->stats.rx_ignored++;
        return;
    }
    uint16_t dl = (uint16_t)(((d[0] & 0x0F) << 8) | d[1]);
    if (dl < 8) { /* would have fitted in a single frame: invalid */
        l->stats.rx_ignored++;
        return;
    }
    if (l->rx.state != RX_IDLE) rx_abort(l, ISOTP_E_UNEXP_PDU);
    if (dl > l->cfg.rx_cap) {
        rx_queue_fc(l, FS_OVFLW);
        l->stats.rx_aborts++;
        event(l, ISOTP_EV_RX_ABORTED, ISOTP_E_BUF_OVFLW);
        return;
    }
    memcpy(l->cfg.rx_buf, d + 2, 6);
    l->rx.len = dl;
    l->rx.off = 6;
    l->rx.sn = 1;
    l->rx.blk = 0;
    rx_queue_fc(l, FS_CTS);
}

static void rx_consecutive(isotp_link_t *l, uint32_t now, const uint8_t *d, uint8_t len) {
    if (l->rx.state != RX_WAIT_CF) { /* includes "we still owe the peer a flow control" */
        l->stats.rx_ignored++;
        return;
    }
    if ((d[0] & 0x0F) != l->rx.sn) {
        rx_abort(l, ISOTP_E_WRONG_SN);
        return;
    }
    uint16_t want = (uint16_t)(l->rx.len - l->rx.off);
    uint8_t n = want > 7 ? 7 : (uint8_t)want;
    if (len < 1u + n) {
        rx_abort(l, ISOTP_E_DLC);
        return;
    }
    uint8_t st = l->cfg.st_min;
    if (st >= 1 && st <= 0x7F && l->rx.last_valid && (uint32_t)(now - l->rx.last_cf) < st) {
        l->stats.stmin_violations++;
        if (l->cfg.strict_stmin) {
            rx_abort(l, ISOTP_E_STMIN);
            return;
        }
    }
    l->rx.last_cf = now;
    l->rx.last_valid = 1;
    memcpy(l->cfg.rx_buf + l->rx.off, d + 1, n);
    l->rx.off = (uint16_t)(l->rx.off + n);
    l->rx.sn = (uint8_t)((l->rx.sn + 1) & 0x0F);
    if (l->rx.off >= l->rx.len) {
        l->rx.state = RX_IDLE;
        rx_deliver(l, l->cfg.rx_buf, l->rx.len);
        return;
    }
    if (l->cfg.block_size && ++l->rx.blk >= l->cfg.block_size) {
        l->rx.blk = 0;
        rx_queue_fc(l, FS_CTS);
    } else {
        l->rx.deadline = now + l->cfg.n_cr_ms;
    }
}


static void tx_flow_control(isotp_link_t *l, uint32_t now, const uint8_t *d, uint8_t len) {
    if (l->tx.state != TX_WAIT_FC) {
        l->stats.rx_ignored++;
        return;
    }
    if (len < 3) {
        tx_abort(l, ISOTP_E_DLC);
        return;
    }
    switch (d[0] & 0x0F) {
    case FS_CTS:
        l->tx.bs = d[1];
        l->tx.blk_left = d[1];
        l->tx.stmin_ms = isotp_stmin_to_ms(d[2]);
        l->tx.wft = 0;
        l->tx.state = TX_SEND;
        l->tx.armed = 0;
        l->tx.next_cf = now; /* the first CF of a block goes out right away */
        break;
    case FS_WAIT:
        if (++l->tx.wft > l->cfg.max_fc_wait) tx_abort(l, ISOTP_E_WFT_OVRN);
        else l->tx.deadline = now + l->cfg.n_bs_ms;
        break;
    case FS_OVFLW:
        tx_abort(l, ISOTP_E_BUF_OVFLW);
        break;
    default:
        tx_abort(l, ISOTP_E_INVALID_FS);
    }
}

static void service_tx(isotp_link_t *l, uint32_t now) {
    for (;;) {
        if (l->tx.state == TX_WAIT_FC) {
            if (expired(now, l->tx.deadline)) tx_abort(l, ISOTP_E_N_BS);
            return;
        }
        if (l->tx.state != TX_SEND) return;

        int is_cf = l->tx.off > 0;
        if (is_cf && !expired(now, l->tx.next_cf)) return; /* STmin pacing */
        if (!l->tx.armed) {
            l->tx.armed = 1;
            l->tx.deadline = now + l->cfg.n_as_ms;
        }

        uint8_t f[8];
        uint8_t n;
        uint16_t left = (uint16_t)(l->tx.len - l->tx.off);
        if (!is_cf && l->tx.len <= 7) {
            f[0] = (uint8_t)(PCI_SF << 4 | l->tx.len);
            n = (uint8_t)l->tx.len;
            memcpy(f + 1, l->tx.data, n);
            n++;
        } else if (!is_cf) {
            f[0] = (uint8_t)(PCI_FF << 4 | (l->tx.len >> 8));
            f[1] = (uint8_t)(l->tx.len & 0xFF);
            memcpy(f + 2, l->tx.data, 6);
            n = 8;
        } else {
            uint8_t chunk = left > 7 ? 7 : (uint8_t)left;
            f[0] = (uint8_t)(PCI_CF << 4 | l->tx.sn);
            memcpy(f + 1, l->tx.data + l->tx.off, chunk);
            n = (uint8_t)(chunk + 1);
        }

        int r = put_frame(l, f, n);
        if (r == ISOTP_SEND_BUSY) {
            if (expired(now, l->tx.deadline)) tx_abort(l, ISOTP_E_N_AS);
            return;
        }
        if (r != ISOTP_SEND_OK) {
            tx_abort(l, ISOTP_E_BUS);
            return;
        }
        l->tx.armed = 0;

        if (!is_cf && l->tx.len <= 7) {
            tx_done(l);
            return;
        }
        if (!is_cf) {
            l->tx.off = 6;
            l->tx.sn = 1;
            l->tx.wft = 0;
            l->tx.state = TX_WAIT_FC;
            l->tx.deadline = now + l->cfg.n_bs_ms;
            return;
        }
        l->tx.off = (uint16_t)(l->tx.off + (n - 1));
        l->tx.sn = (uint8_t)((l->tx.sn + 1) & 0x0F);
        if (l->tx.off >= l->tx.len) {
            tx_done(l);
            return;
        }
        if (l->tx.bs && --l->tx.blk_left == 0) {
            l->tx.state = TX_WAIT_FC;
            l->tx.deadline = now + l->cfg.n_bs_ms;
            return;
        }
        l->tx.next_cf = now + l->tx.stmin_ms;
    }
}


isotp_result_t isotp_send(isotp_link_t *l, uint32_t now, const uint8_t *data, uint16_t len) {
    if (!l || !data || len == 0) return ISOTP_E_ARG;
    if (len > ISOTP_MAX_MESSAGE) return ISOTP_E_TOO_LONG;
    if (l->tx.state != TX_IDLE) return ISOTP_E_BUSY;
    l->tx.data = data;
    l->tx.len = len;
    l->tx.off = 0;
    l->tx.armed = 0;
    l->tx.state = TX_SEND;
    service_tx(l, now);
    return ISOTP_OK;
}

int isotp_on_frame(isotp_link_t *l, uint32_t now, uint32_t id, int extended, const uint8_t *d,
                   uint8_t len) {
    if (id != l->cfg.rx_id || (extended != 0) != (l->cfg.extended != 0)) return 0;
    l->stats.rx_frames++;
    if (len == 0 || len > 8) {
        l->stats.rx_ignored++;
        return 1;
    }
    switch (d[0] >> 4) {
    case PCI_SF: rx_single(l, d, len); break;
    case PCI_FF: rx_first(l, d, len); break;
    case PCI_CF: rx_consecutive(l, now, d, len); break;
    case PCI_FC: tx_flow_control(l, now, d, len); break;
    default: l->stats.rx_ignored++; /* 4..F are reserved */
    }
    service_rx(l, now);
    service_tx(l, now);
    return 1;
}

void isotp_poll(isotp_link_t *l, uint32_t now) {
    service_rx(l, now);
    service_tx(l, now);
}

const char *isotp_strerror(isotp_result_t r) {
    switch (r) {
    case ISOTP_OK: return "ok";
    case ISOTP_E_ARG: return "bad argument";
    case ISOTP_E_BUSY: return "transmission already in progress";
    case ISOTP_E_TOO_LONG: return "message longer than 4095 bytes";
    case ISOTP_E_N_AS: return "N_As timeout";
    case ISOTP_E_N_AR: return "N_Ar timeout";
    case ISOTP_E_N_BS: return "N_Bs timeout (no flow control)";
    case ISOTP_E_N_CR: return "N_Cr timeout (no consecutive frame)";
    case ISOTP_E_WRONG_SN: return "wrong sequence number";
    case ISOTP_E_UNEXP_PDU: return "unexpected PDU";
    case ISOTP_E_WFT_OVRN: return "too many flow control WAIT frames";
    case ISOTP_E_BUF_OVFLW: return "buffer overflow";
    case ISOTP_E_INVALID_FS: return "invalid flow status";
    case ISOTP_E_DLC: return "frame too short";
    case ISOTP_E_BUS: return "bus error";
    case ISOTP_E_STMIN: return "STmin violated";
    }
    return "unknown";
}
