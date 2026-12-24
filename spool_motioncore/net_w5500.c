// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual
// The network settings follow grblHAL's networking for the W5500 (enet.c), Copyright (c) Terje Io

/*
  net_w5500.c - the A7's network on the W5500's own TCP/IP

  grblHAL's networking for the W5500 (networking/wiznet/enet.c) runs the chip as a plain network card, raw frames on
  its socket 0, under lwIP: every frame crosses the SPI bus the spool's card shares, and lwIP keeps its heap, packet
  pool and protocol state in the F446's RAM (~24 KB with its heap at 8 KB).
  The W5500 has TCP/IP in hardware: 8 sockets and 32 KB of buffer memory of its own. This module uses that instead,
  through WIZnet's register access (ioLibrary, in the driver tree), and takes enet.c's place in the driver: the same
  network settings ($70, $300-$307, the MAC), the same block in the settings store, allocated at the same point of
  start-up, so no plugin's settings move (switching firmwares that differ there resets them).

  Telnet, a grblHAL stream on socket 0. The websocket on socket 1: the HTTP
  upgrade (Sec-WebSocket-Accept from the key: SHA-1 and base64, networking/), the client's masked frames into the
  stream, output in text frames (binary when the client asks for grblHAL's "arduino" protocol), ping, pong and close,
  and a ping after 3 s without output, as grblHAL's websocket does. FTP (grblHAL's server's commands, passive and
  active data connections, over grblHAL's file system; refused while a
  spool job has the card), DHCP (the client in DHCP mode; on a static address the server grblHAL runs, as its
  dhcpserver.c), DNS (a resolver: lwIP's was built in, nothing asks it yet; $NETDNS=<name>).

  It all runs in grblHAL's foreground, from its 1 ms task, and never waits for the network. The task reads the chip's
  interrupt pin (a GPIO read, no SPI): the chip is asked only when it has something (a connection, data, a send
  completed, a time-out), when a connection has data waiting to go or received data still in the chip, and every
  50 ms to look after the connections. Nothing runs in an interrupt: the stream's buffers have one writer and one
  reader, both in the foreground, and no chip access can start in the middle of another or of a card transfer. Every
  chip access goes through w5x00_ll_driver.c's select, which lets the spool's card step in progress finish first
  . The only waits are for the chip to take a command (a few microseconds).

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).
*/

#if NET_W5500_SOCKETS

#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <time.h>

#include "driver.h"

#if ETHERNET_ENABLE && defined(_WIZCHIP_)

#include "grbl/stream_file.h"
#include "grbl/hal.h"
#include "grbl/protocol.h"
#include "grbl/report.h"
#include "grbl/settings.h"
#include "grbl/nvs_buffer.h"
#include "grbl/stream.h"
#include "grbl/task.h"

#include "networking/networking.h"
#include "networking/sha1.h"
#include "networking/base64.h"
#include "w5x00_ll_driver.h"
#include "wizchip_conf.h"

#include "net_w5500.h"

#define SOCK_TELNET     0
#define SOCK_WS         1
#define SOCK_FTP        2       // FTP's control connection
#define SOCK_FTPD       3       // FTP's data connection
#define SOCK_DHCP       4       // the DHCP client (DHCP mode), or the server grblHAL runs on a static address
#define SOCK_DNS        5
#define NET_RX_CHUNK    512     // most bytes moved from the chip into a stream per pass
#define NET_RX_FRONT    16      // most bytes looked at while the stream has no room (realtime commands)
#define NET_LINK_MS     200     // how often the PHY's link bit is read
#define NET_HOUSE_MS    50      // how often the connections are looked after without an interrupt
#define NET_CR_SPINS    1000    // the chip takes a command in microseconds: a bound, not a wait
#define NET_KEEPALIVE   2       // x 5 s without traffic, then the chip asks whether the client is still there
#define NET_INNER_MS    250     // the longest one pass of the task waits to send what grblHAL writes from inside it
#define WS_PING_MS      3000    // a websocket ping after this long without output (as grblHAL's)
#define WS_HTTP_MAX     512     // the longest upgrade request taken
#define WS_CTL_MAX      125     // a control frame's payload (RFC 6455)
#define WS_OUT_MAX      200     // what waits to go first: a control frame, or the HTTP answer to the upgrade

// The chip's 16 KB of send and of receive buffer, per socket, in KB: telnet on 0, the websocket on 1; FTP (control
// and data) and DHCP get theirs as they are ported.
static uint8_t chip_mem[2][8] = { { 4, 4, 2, 2, 2, 2, 0, 0 }, { 4, 4, 2, 2, 2, 2, 0, 0 } };

static nvs_address_t nvs_address;
static network_settings_t ethernet, network;   // as stored; as started
static network_services_t allowed_services, services;
static char netservices[NETWORK_SERVICES_LEN] = "";
static char if_name[8] = "e0";
static char ip_text[16];
static uint8_t mac_addr[6];
static network_flags_t network_status;
static stream_type_t active_stream = StreamType_Null;
static on_report_options_ptr on_report_options;
static on_stream_changed_ptr on_stream_changed;
static on_unknown_sys_command_ptr next_sys_command;

static struct {
    uint32_t rx_bytes, tx_bytes, sends, rx_chunks, connects, closes, send_timeouts, cr_stuck, polls, chip_passes, irqs;
    uint32_t puts, put_fails, full_waits, n_max;    // the streams' writes (diagnosis: $NETW)
    uint16_t fsr_min;
    uint32_t wr_jumps, checks, ws_upgrades, ws_bad, ws_pings, ws_pongs, ws_closes;
    uint16_t jump_last;
    uint32_t bus_skips;         // passes skipped: the spool's card held the bus
    uint32_t torn;              // received counts that changed while they were read (s_regs)
} st;

// ---- addresses (stored as 4 bytes in the settings' 16-character fields, as grblHAL's enet.c stores them) ----------

static bool ip_parse (const char *s, uint8_t out[4])
{
    for(int k = 0; k < 4; k++) {
        unsigned v = 0, digits = 0;
        while(*s >= '0' && *s <= '9' && digits < 4) {
            v = v * 10u + (unsigned)(*s++ - '0');
            digits++;
        }
        if(!digits || v > 255u || (k < 3 ? *s != '.' : *s != '\0'))
            return false;
        out[k] = (uint8_t)v;
        s++;
    }

    return true;
}

static char *ip_format (const char *ip4, char *out)
{
    const uint8_t *b = (const uint8_t *)ip4;

    snprintf(out, 16, "%u.%u.%u.%u", b[0], b[1], b[2], b[3]);

    return out;
}

// ---- the chip ----------------------------------------------------------------------------------------------------

// NET_PROFILE (a measuring build only): where the network task's time goes ($NETP, $NETPT). The chip library calls these
// two around every transaction.
#ifndef NET_PROFILE
#define NET_PROFILE 0
#endif
#if NET_PROFILE
static struct {
    uint32_t regs, bulks, bulk_bytes, parse_bytes;
    uint64_t reg_cyc, bulk_cyc, parse_cyc, pass_cyc0;
    uint32_t t0, bulk;
} prof;

static void prof_enter (void)
{
    prof.t0 = DWT->CYCCNT;
}

static void prof_exit (void)
{
    uint32_t c = DWT->CYCCNT - prof.t0;

    if(prof.bulk) {
        prof.bulks++;
        prof.bulk_bytes += prof.bulk;
        prof.bulk_cyc += c;
    } else {
        prof.regs++;
        prof.reg_cyc += c;
    }
}
#define PROF_BULK(n) prof.bulk = (n)
#else
#define PROF_BULK(n)
#endif

static bool cmd (uint8_t sn, uint8_t c)
{
    setSn_CR(sn, c);
    for(uint_fast16_t k = 0; k < NET_CR_SPINS; k++) {
        if(!getSn_CR(sn))
            return true;
    }
    st.cr_stuck++;

    return false;
}

static void chip_addresses (void)
{
    setSHAR(mac_addr);
    setSIPR((uint8_t *)network.ip);
    setSUBR((uint8_t *)network.mask);
    setGAR((uint8_t *)network.gateway);
}

// Bytes into a socket's send buffer at ptr, its 16-bit pointer (the chip wraps it in the buffer itself). A send is
// put together from several such writes at consecutive pointers, then the pointer is set once and the send command
// given: the W5500 reports a moved pointer only after the send command, so a second write that asked it where to go
// would land on the first (found on the A7 bench, as replies that lost their start).
static uint16_t chip_put (uint8_t sn, uint16_t ptr, const uint8_t *data, uint16_t len)
{
    PROF_BULK(len);
    if(len)
        WIZCHIP_WRITE_BUF(((uint32_t)ptr << 8) + (WIZCHIP_TXBUF_BLOCK(sn) << 3), (uint8_t *)data, len);
    PROF_BULK(0);

    return (uint16_t)(ptr + len);
}

// ---- a connection: a socket, and a grblHAL stream on it ----------------------------------------------------------

typedef enum { Sess_Telnet = 0, Sess_WebSocket } sess_kind_t;
typedef enum { Ws_Http = 0, Ws_Open, Ws_Closing } ws_state_t;

typedef struct {
    uint8_t sn;
    sess_kind_t kind;
    const io_stream_t *iostream;    // the stream this connection gives grblHAL
    const io_stream_t *stream;      // connected to grblHAL (NULL: not yet, or gone)
    enqueue_realtime_command_ptr enqueue_rt;
    stream_rx_buffer_t rxbuf;
    stream_tx_buffer_t txbuf;
    uint8_t sr;                     // the socket's state at the last look
    bool sending;                   // a send command is with the chip
    bool rx_pending;                // received data left in the chip (the stream's buffer was full)
    bool have_wr;
    uint16_t last_wr;               // the send pointer as the last send left it (diagnosis: $NETX)
    uint32_t last_out_ms;
    // the websocket
    ws_state_t ws;
    bool binary;                    // output in binary frames (the "arduino" protocol)
    uint8_t fh[14], fh_n;           // a frame's header as it arrives
    uint8_t opcode, mask[4];
    uint32_t plen, pidx;            // its payload's length; how much of it has arrived
    uint8_t ctl_in[WS_CTL_MAX], ctl_in_n;   // a ping's or close's payload, as it arrives
    uint8_t ctl_out[WS_OUT_MAX], ctl_out_n;     // a control frame (or the HTTP answer) waiting to go first
    bool ctl_raw;                   // ctl_out goes unframed (the HTTP answer)
    bool close_after;               // disconnect once ctl_out has gone
} sess_t;

static sess_t tn = { .sn = SOCK_TELNET, .kind = Sess_Telnet, .enqueue_rt = protocol_enqueue_realtime_command };
static sess_t ws = { .sn = SOCK_WS, .kind = Sess_WebSocket, .enqueue_rt = protocol_enqueue_realtime_command };
static bool rx_esc;                     // grblHAL's realtime check last saw ESC (its reboot is ESC and then Ctrl-T)
static char http[WS_HTTP_MAX + 1];      // the websocket's upgrade request as it arrives
static uint16_t http_n;

// The stream's side: grblHAL's reads and writes (the protocol loop, reports), all in the foreground.

static int32_t s_get_c (sess_t *s)
{
    if(s->rxbuf.tail == s->rxbuf.head)
        return SERIAL_NO_DATA;

    int32_t c = s->rxbuf.data[s->rxbuf.tail];
    s->rxbuf.tail = BUFNEXT(s->rxbuf.tail, s->rxbuf);

    return c;
}

static uint16_t s_rx_free (sess_t *s)
{
    uint_fast16_t head = s->rxbuf.head, tail = s->rxbuf.tail;

    return (sizeof(s->rxbuf.data) - 1) - BUFCOUNT(head, tail, sizeof(s->rxbuf.data));
}

static void s_rx_flush (sess_t *s)
{
    s->rxbuf.tail = s->rxbuf.head;
}

static void s_rx_cancel (sess_t *s)
{
    s->rxbuf.data[s->rxbuf.head] = ASCII_CAN;
    s->rxbuf.tail = s->rxbuf.head;
    s->rxbuf.head = BUFNEXT(s->rxbuf.head, s->rxbuf);
}

// A received character: realtime commands act at once, the rest is buffered for the protocol loop. False: the buffer
// is full and c is no realtime command, so it stays in the chip and is offered again.
static bool s_rx_put (sess_t *s, uint8_t c)
{
    if(hal.stream.type == StreamType_MPG)       // an MPG has the machine: input from here is dropped
        return true;
    if(!s_rx_free(s) && ((c >= ' ' && c < 0x7F && c != CMD_STATUS_REPORT_LEGACY && c != CMD_CYCLE_START_LEGACY &&
                           c != CMD_FEED_HOLD_LEGACY) || c == '\r' || c == '\n'))
        return false;                           // never a realtime command: not shown to the handler twice
    if(s->enqueue_rt == protocol_enqueue_realtime_command)
        rx_esc = c == ASCII_ESC;
    if(!s->enqueue_rt(c)) {
        uint_fast16_t next = BUFNEXT(s->rxbuf.head, s->rxbuf);
        if(next == s->rxbuf.tail)
            return false;
        s->rxbuf.data[s->rxbuf.head] = c;
        s->rxbuf.head = next;
    }

    return true;
}

static uint16_t s_tx_count (sess_t *s)
{
    uint_fast16_t head = s->txbuf.head, tail = s->txbuf.tail;

    return BUFCOUNT(head, tail, sizeof(s->txbuf.data));
}

static bool in_pass;            // the network task is running (net_poll)
static uint32_t pass_ms;        // since when

// A socket's pointers and counts, in one read (each register byte read on its own costs 5 us, nearly all of it
// overhead).
typedef struct {
    uint16_t tx_free, tx_wr, rx_n, rx_rd;
} regs_t;

static void s_send (sess_t *s, const regs_t *r);

// Room in a full send buffer when grblHAL writes from inside the network task (its messages as a stream connects or
// goes): the task does not run inside itself, so the sending is done here, for a bounded time. False: still full.
static bool s_make_room (sess_t *s)
{
    while(s->txbuf.tail == BUFNEXT(s->txbuf.head, s->txbuf)) {
        if(s->sr != SOCK_ESTABLISHED || getSn_SR(s->sn) != SOCK_ESTABLISHED ||
            hal.get_elapsed_ticks() - pass_ms > NET_INNER_MS || !hal.stream_blocking_callback())
            return false;
        if(getSn_IR(s->sn) & Sn_IR_SENDOK) {
            setSn_IR(s->sn, Sn_IR_SENDOK);
            s->sending = false;
        }
        s_send(s, NULL);
    }

    return true;
}

static bool s_put_c (sess_t *s, uint8_t c)
{
    if(in_pass && !s_make_room(s)) {
        st.put_fails++;
        return false;
    }

    uint_fast16_t next;

    if(s->txbuf.tail == BUFNEXT(s->txbuf.head, s->txbuf))
        st.full_waits++;
    // Full: grblHAL's own wait, which runs the 1 ms task that drains it. That task can write to this buffer too (another
    // client connects), so next is worked out again after each wait.
    while(s->txbuf.tail == (next = BUFNEXT(s->txbuf.head, s->txbuf))) {
        if(!hal.stream_blocking_callback() || !s->stream) {     // a reset, or the connection went meanwhile
            st.put_fails++;
            return false;
        }
    }
    s->txbuf.data[s->txbuf.head] = c;
    s->txbuf.head = next;
    st.puts++;

    return true;
}

static enqueue_realtime_command_ptr s_set_rt (sess_t *s, enqueue_realtime_command_ptr handler)
{
    enqueue_realtime_command_ptr prev = s->enqueue_rt;

    if(handler)
        s->enqueue_rt = handler;

    return prev;
}

static bool s_connected (sess_t *s)
{
    return s->stream != NULL && s->sr == SOCK_ESTABLISHED;
}

// grblHAL's stream calls carry no connection: one set per connection.
#define SESSION_STREAM(P, S, TYPE) \
static int32_t P##_get_c (void) { return s_get_c(&S); } \
static uint16_t P##_rx_free (void) { return s_rx_free(&S); } \
static void P##_rx_flush (void) { s_rx_flush(&S); } \
static void P##_rx_cancel (void) { s_rx_cancel(&S); } \
static bool P##_suspend (bool suspend) { return stream_rx_suspend(&S.rxbuf, suspend); } \
static bool P##_put_c (const uint8_t c) { return s_put_c(&S, c); } \
static void P##_write_s (const char *t) { while(*t) s_put_c(&S, (uint8_t)*t++); } \
static void P##_write_n (const uint8_t *t, uint16_t n) { while(n--) s_put_c(&S, *t++); } \
static bool P##_enqueue_rt (uint8_t c) { return S.enqueue_rt(c); } \
static enqueue_realtime_command_ptr P##_set_rt (enqueue_realtime_command_ptr h) { return s_set_rt(&S, h); } \
static bool P##_is_connected (void) { return s_connected(&S); } \
static const io_stream_t P##_stream = { \
    .type = TYPE, \
    .is_connected = P##_is_connected, \
    .read = P##_get_c, \
    .write = P##_write_s, \
    .write_n = P##_write_n, \
    .write_char = P##_put_c, \
    .enqueue_rt_command = P##_enqueue_rt, \
    .get_rx_buffer_free = P##_rx_free, \
    .reset_read_buffer = P##_rx_flush, \
    .cancel_read_buffer = P##_rx_cancel, \
    .suspend_read = P##_suspend, \
    .set_enqueue_rt_handler = P##_set_rt \
};

SESSION_STREAM(tn, tn, StreamType_Telnet)
SESSION_STREAM(ws, ws, StreamType_WebSocket)

static void s_drop_stream (sess_t *s)
{
    if(s->stream) {
        const io_stream_t *t = s->stream;
        s->stream = NULL;
        stream_disconnect(t);
    }
    s->sending = s->rx_pending = false;
}

// The cable is out: the chip would keep the connection open and never give it back to the stream.
static void s_link_lost (sess_t *s)
{
    cmd(s->sn, Sn_CR_CLOSE);
    setSn_IR(s->sn, 0xFF);
    s->sr = SOCK_CLOSED;
    s->ctl_out_n = 0;
    s->close_after = false;
}

static void s_reset (sess_t *s)
{
    memset(&s->rxbuf, 0, sizeof(s->rxbuf));
    memset(&s->txbuf, 0, sizeof(s->txbuf));
    s->sending = s->rx_pending = s->have_wr = false;
    s->ws = Ws_Http;
    s->binary = false;
    s->fh_n = s->ctl_in_n = s->ctl_out_n = 0;
    s->plen = s->pidx = 0;
    s->ctl_raw = s->close_after = false;
    s->last_out_ms = hal.get_elapsed_ticks();
}

static void s_connect_stream (sess_t *s)
{
    st.connects++;
    if(stream_connect(s->iostream))
        s->stream = s->iostream;
}

// ---- the websocket: the upgrade, the frames in ---------------------------------------------------------------------

static const char ws_guid[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

// The header's value after name (case-insensitive), trimmed, into out; false if absent.
static bool http_header (const char *req, const char *name, char *out, size_t size)
{
    size_t nlen = strlen(name);

    for(const char *p = req; *p; p++) {
        if((p == req || p[-1] == '\n') && !strncasecmp(p, name, nlen) && p[nlen] == ':') {
            p += nlen + 1;
            while(*p == ' ')
                p++;
            size_t k = 0;
            while(*p && *p != '\r' && *p != '\n' && k + 1 < size)
                out[k++] = *p++;
            while(k && out[k - 1] == ' ')
                k--;
            out[k] = '\0';
            return true;
        }
    }

    return false;
}

static void ws_queue_ctl (sess_t *s, uint8_t opcode, const uint8_t *payload, uint8_t len)
{
    if(len > WS_CTL_MAX)
        len = WS_CTL_MAX;
    s->ctl_out[0] = 0x80 | opcode;
    s->ctl_out[1] = len;
    memcpy(&s->ctl_out[2], payload, len);
    s->ctl_out_n = (uint8_t)(len + 2);
    s->ctl_raw = false;
}

// The upgrade request is complete: answer it (101 with the accept key, or 400) and open the stream.
static void ws_upgrade (sess_t *s)
{
    static char key[64 + sizeof(ws_guid)], proto[64];
    static uint8_t sha[SHA1_BLOCK_SIZE];

    if(!http_header(http, "Sec-WebSocket-Key", key, 64) || !*key) {
        static const char bad[] = "HTTP/1.1 400 Bad Request\r\n\r\n";
        memcpy(s->ctl_out, bad, sizeof(bad) - 1);
        s->ctl_out_n = sizeof(bad) - 1;
        s->ctl_raw = true;
        s->close_after = true;
        st.ws_bad++;
        return;
    }

    // grblHAL's choice of protocol: "arduino" (WebUI) in binary frames, else the first offered
    bool have_proto = http_header(http, "Sec-WebSocket-Protocol", proto, sizeof(proto)) && *proto;
    if(have_proto) {
        char *p, *list = proto;
        bool arduino = false;
        while((p = strsep(&list, ","))) {
            while(*p == ' ')
                p++;
            if(!strcmp(p, "arduino"))
                arduino = true;
        }
        // strsep cut the list at the commas: proto now holds the first one offered
        if(arduino) {
            strcpy(proto, "arduino");
            s->binary = true;
        }
    }

    strcat(key, ws_guid);
    SHA1_CTX ctx;
    sha1_init(&ctx);
    sha1_update(&ctx, (BYTE *)key, strlen(key));
    sha1_final(&ctx, sha);

    // The answer (~130 B, more with a protocol) into ctl_out; its length is what was written (snprintf returns what it
    // would have written: the A7 bench's first websocket build cut the answer at 127 B and sent past its end)
    char *out = (char *)s->ctl_out;
    size_t n = 0, size = sizeof(s->ctl_out);
    n += (size_t)snprintf(out, size, "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                          "Connection: Upgrade\r\nSec-WebSocket-Accept: ");
    n += base64_encode(sha, (BYTE *)out + n, SHA1_BLOCK_SIZE, 0);
    if(have_proto && n < size)
        n += (size_t)snprintf(out + n, size - n, "\r\nSec-WebSocket-Protocol: %s", proto);
    if(n < size)
        n += (size_t)snprintf(out + n, size - n, "\r\n\r\n");
    if(n >= size) {                             // cannot happen with the 64-character protocol cap; refuse rather
        s->ctl_out_n = 0;                       // than send a cut answer
        s->close_after = true;
        st.ws_bad++;
        return;
    }
    s->ctl_out_n = (uint8_t)n;
    s->ctl_raw = true;
    s->ws = Ws_Open;
    st.ws_upgrades++;
    s_connect_stream(s);
}

// A whole frame has arrived (its payload, for data frames, already in the stream).
static void ws_frame_done (sess_t *s)
{
    switch(s->opcode) {
        case 0x9:                               // ping: the same payload back in a pong
            st.ws_pings++;
            ws_queue_ctl(s, 0xA, s->ctl_in, s->ctl_in_n);
            break;
        case 0x8:                               // close: answered with its status, then the connection closed
            st.ws_closes++;
            ws_queue_ctl(s, 0x8, s->ctl_in, s->ctl_in_n >= 2 ? 2 : 0);
            s->close_after = true;
            s->ws = Ws_Closing;
            break;
        case 0xA:
            st.ws_pongs++;
            break;
        default:
            break;
    }
    s->fh_n = s->ctl_in_n = 0;
    s->plen = s->pidx = 0;
}

// One byte from the chip. False: a character of the stream's that its buffer has no room for: nothing has changed, and
// the same byte comes again.
static bool ws_rx_byte (sess_t *s, uint8_t b)
{
    if(s->ws == Ws_Http) {
        if(http_n < WS_HTTP_MAX) {
            http[http_n++] = (char)b;
            http[http_n] = '\0';
            if(http_n >= 4 && !memcmp(&http[http_n - 4], "\r\n\r\n", 4))
                ws_upgrade(s);
        } else if(!s->close_after) {            // too long to be an upgrade request
            s->close_after = true;
            st.ws_bad++;
        }
        return true;
    }

    if(s->ws != Ws_Open)
        return true;

    if(s->plen == 0 || s->pidx >= s->plen) {    // a frame's header
        s->fh[s->fh_n++] = b;
        if(s->fh_n < 2)
            return true;
        uint8_t len7 = s->fh[1] & 0x7F, ext = len7 == 126 ? 2 : len7 == 127 ? 8 : 0;
        uint8_t need = 2 + ext + ((s->fh[1] & 0x80) ? 4 : 0);
        if(s->fh_n < need)
            return true;
        s->opcode = s->fh[0] & 0x0F;
        uint32_t len = len7;
        if(ext == 2)
            len = ((uint32_t)s->fh[2] << 8) | s->fh[3];
        else if(ext == 8)
            len = ((uint32_t)s->fh[6] << 24) | ((uint32_t)s->fh[7] << 16) | ((uint32_t)s->fh[8] << 8) | s->fh[9];
        if(s->fh[1] & 0x80)
            memcpy(s->mask, &s->fh[2 + ext], 4);
        else
            memset(s->mask, 0, 4);
        s->plen = len;
        s->pidx = 0;
        s->fh_n = 0;
        s->ctl_in_n = 0;
        if(len == 0)
            ws_frame_done(s);
        return true;
    }

    uint8_t c = b ^ s->mask[s->pidx & 3];       // the payload, unmasked
    if(s->opcode <= 0x2) {                      // continuation, text, binary: the stream's input
        if(!s_rx_put(s, c))
            return false;
    } else if(s->ctl_in_n < WS_CTL_MAX)
        s->ctl_in[s->ctl_in_n++] = c;
    if(++s->pidx == s->plen)
        ws_frame_done(s);

    return true;
}

// ---- moving data between the chip and a connection ---------------------------------------------------------------

// The free room for sending only means something with no send under way (s_send), when nothing changes it. The received
// count can change as it is read: it must agree with the pointers read after it, else it is read as WIZnet's library
// does, twice until equal.
static void s_regs (uint8_t sn, regs_t *r)
{
    uint8_t b[12];                              // Sn_TX_FSR, TX_RD, TX_WR, RX_RSR, RX_RD, RX_WR

    WIZCHIP_READ_BUF(Sn_TX_FSR(sn), b, sizeof(b));
    r->tx_free = (uint16_t)(b[0] << 8 | b[1]);
    r->tx_wr = (uint16_t)(b[4] << 8 | b[5]);
    r->rx_n = (uint16_t)(b[6] << 8 | b[7]);
    r->rx_rd = (uint16_t)(b[8] << 8 | b[9]);
    if(r->rx_n != (uint16_t)((b[10] << 8 | b[11]) - r->rx_rd)) {
        st.torn++;
        r->rx_n = getSn_RX_RSR(sn);
    }
}

static void set_reg16 (uint32_t reg, uint16_t v)
{
    uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };

    WIZCHIP_WRITE_BUF(reg, b, 2);
}

// The ordinary characters at the front of what has arrived, straight into the stream: those grblHAL's realtime check
// always passes on (printable, and not ? ! ~ or $), while that check is the one in place (a tool change puts its own
// there). 0: the next one goes the long way (s_rx_put, ws_rx_byte).
static uint16_t s_rx_plain (sess_t *s, const uint8_t *p, uint16_t n)
{
    static const uint32_t plain[4] = { 0, 0x7FFFFFED, 0xFFFFFFFF, 0x3FFFFFFF };     // a bit for each of 0-127
    static const uint8_t no_mask[4] = { 0, 0, 0, 0 };
    const uint8_t *mask = no_mask;
    uint32_t at = 0;

    if(s->enqueue_rt != protocol_enqueue_realtime_command || rx_esc || hal.stream.type == StreamType_MPG)
        return 0;

    if(s->kind == Sess_WebSocket) {
        if(s->ws != Ws_Open || s->opcode > 0x2 || s->pidx >= s->plen)
            return 0;
        if(n > s->plen - s->pidx)
            n = (uint16_t)(s->plen - s->pidx);
        mask = s->mask;
        at = s->pidx;
    }

    uint16_t room = s_rx_free(s), k;
    uint_fast16_t head = s->rxbuf.head;

    if(n > room)
        n = room;
    for(k = 0; k < n; k++) {
        uint8_t c = p[k] ^ mask[(at + k) & 3];
        if(c > 127 || !(plain[c >> 5] >> (c & 31) & 1))
            break;
        s->rxbuf.data[head] = c;
        head = BUFNEXT(head, s->rxbuf);
    }
    s->rxbuf.head = head;

    if(k && s->kind == Sess_WebSocket && (s->pidx += k) == s->plen)
        ws_frame_done(s);

    return k;
}

// Bytes from the chip, taken in order up to the first that has to wait: how many were taken.
static uint16_t s_rx_bytes (sess_t *s, const uint8_t *p, uint16_t n)
{
    uint16_t k = 0, m;

    while(k < n) {
        if((m = s_rx_plain(s, p + k, n - k)))
            k += m;
        else if(s->kind == Sess_Telnet ? s_rx_put(s, p[k]) : ws_rx_byte(s, p[k]))
            k++;
        else
            break;
    }

    return k;
}

// What the chip has received, into the stream (through the websocket's frame parser for that one), as much as the
// stream's buffer takes; the rest waits in the chip (TCP's window holds the sender back) and is fetched as room frees.
// With no room at all (a feed hold: the buffer stays full) the front of what waits is still looked at, so that realtime
// commands act, up to the first character that has to wait. Only what was taken is released in the chip.
static void s_receive (sess_t *s, const regs_t *r)
{
    static uint8_t buf[NET_RX_CHUNK];
    uint16_t n = r->rx_n, room = s_rx_free(s), k;

    if(!n) {
        s->rx_pending = false;
        return;
    }
    if(room == 0)
        room = NET_RX_FRONT;
    if(n > room)
        n = room;
    if(n > sizeof(buf))
        n = sizeof(buf);

    PROF_BULK(n);
    WIZCHIP_READ_BUF(((uint32_t)r->rx_rd << 8) + (WIZCHIP_RXBUF_BLOCK(s->sn) << 3), buf, n);
    PROF_BULK(0);
#if NET_PROFILE
    uint32_t c0 = DWT->CYCCNT;
#endif
    k = s_rx_bytes(s, buf, n);
#if NET_PROFILE
    prof.parse_cyc += DWT->CYCCNT - c0;
    prof.parse_bytes += k;
#endif
    if(k) {
        set_reg16(Sn_RX_RD(s->sn), (uint16_t)(r->rx_rd + k));
        cmd(s->sn, Sn_CR_RECV);
        st.rx_bytes += k;
        st.rx_chunks++;
    }
    s->rx_pending = k < r->rx_n;                // what arrives from now on raises the chip's interrupt
}

// One send command: a waiting control frame (or the HTTP answer) first, else what the stream has to send, framed for
// the websocket. Put together at consecutive pointers, the pointer set once (chip_put).
static void s_send (sess_t *s, const regs_t *r)
{
    regs_t now;

    if(s->sending)
        return;

    if(!r) {
        s_regs(s->sn, &now);
        r = &now;
    }

    uint16_t room = r->tx_free;
    if(room < st.fsr_min)
        st.fsr_min = room;

    uint16_t wr = r->tx_wr, ptr = wr, total;
    st.checks++;
    if(s->have_wr && wr != s->last_wr) {
        st.wr_jumps++;
        st.jump_last = (uint16_t)(wr - s->last_wr);
    }

    if(s->ctl_out_n) {
        if(room < s->ctl_out_n)
            return;
        ptr = chip_put(s->sn, ptr, s->ctl_out, s->ctl_out_n);
        total = s->ctl_out_n;
        s->ctl_out_n = 0;
    } else {
        if(s->kind == Sess_WebSocket && s->ws != Ws_Open)
            return;
        uint16_t n = s_tx_count(s), hdr_len = s->kind == Sess_WebSocket ? 4 : 0;
        if(!n) {                                // the websocket's ping after a while without output
            if(s->kind == Sess_WebSocket && hal.get_elapsed_ticks() - s->last_out_ms >= WS_PING_MS && room >= 4) {
                ws_queue_ctl(s, 0x9, (const uint8_t *)"Hi", 2);
                s->last_out_ms = hal.get_elapsed_ticks();
            }
            return;
        }
        if(room <= hdr_len)
            return;
        if(n > room - hdr_len)
            n = room - hdr_len;
        if(s->kind == Sess_WebSocket) {
            uint8_t hdr[4];
            hdr[0] = s->binary ? 0x82 : 0x81;
            if(n < 126) {
                hdr[1] = (uint8_t)n;
                hdr_len = 2;
            } else {
                hdr[1] = 126;
                hdr[2] = (uint8_t)(n >> 8);
                hdr[3] = (uint8_t)n;
                hdr_len = 4;
            }
            ptr = chip_put(s->sn, ptr, hdr, hdr_len);
        }
        uint_fast16_t tail = s->txbuf.tail, to_end = sizeof(s->txbuf.data) - tail;
        if(n <= to_end)
            ptr = chip_put(s->sn, ptr, &s->txbuf.data[tail], n);
        else {                                  // the ring wraps: both parts, at consecutive pointers, one send
            ptr = chip_put(s->sn, ptr, &s->txbuf.data[tail], (uint16_t)to_end);
            ptr = chip_put(s->sn, ptr, s->txbuf.data, (uint16_t)(n - to_end));
        }
        s->txbuf.tail = (tail + n) & (sizeof(s->txbuf.data) - 1);
        total = hdr_len + n;
        if(n > st.n_max)
            st.n_max = n;
    }

    set_reg16(Sn_TX_WR(s->sn), ptr);
    cmd(s->sn, Sn_CR_SEND);
    s->sending = true;
    s->have_wr = true;
    s->last_wr = ptr;
    s->last_out_ms = hal.get_elapsed_ticks();
    st.tx_bytes += total;
    st.sends++;
}

static void s_open (sess_t *s, uint16_t port)
{
    setSn_MR(s->sn, Sn_MR_TCP | Sn_MR_ND);
    setSn_PORT(s->sn, port);
    setSn_IMR(s->sn, Sn_IR_CON | Sn_IR_DISCON | Sn_IR_RECV | Sn_IR_TIMEOUT | Sn_IR_SENDOK);
    if(s->kind == Sess_Telnet)                  // the websocket has its ping
        setSn_KPALVTR(s->sn, NET_KEEPALIVE);
    cmd(s->sn, Sn_CR_OPEN);
}

static void s_poll (sess_t *s, uint16_t port)
{
    uint8_t b[2], ir, sr, prev = s->sr;

    WIZCHIP_READ_BUF(Sn_IR(s->sn), b, 2);       // Sn_IR and, after it, Sn_SR
    ir = b[0] & 0x1F;
    sr = b[1];
    st.chip_passes++;
    if(ir) {                                    // seen: cleared, which lets the interrupt pin go
        setSn_IR(s->sn, ir);
        if(ir & Sn_IR_SENDOK)
            s->sending = false;
        if(ir & Sn_IR_TIMEOUT)
            st.send_timeouts++;
    }

    if(s->stream && sr != SOCK_ESTABLISHED)
        s_drop_stream(s);
    s->sr = sr;

    switch(sr) {

        case SOCK_CLOSED:
            s_open(s, port);
            break;

        case SOCK_INIT:
            cmd(s->sn, Sn_CR_LISTEN);
            break;

        case SOCK_ESTABLISHED:
            if((ir & Sn_IR_CON) || prev != SOCK_ESTABLISHED) {
                // a new connection: telnet is grblHAL's input from now on; the websocket once it has upgraded
                s_drop_stream(s);
                s_reset(s);
                if(s->kind == Sess_Telnet)
                    s_connect_stream(s);
                else
                    http_n = 0;
            }
            regs_t r;
            uint32_t sends = st.sends;
            s_regs(s->sn, &r);                  // after Sn_IR was cleared: what comes later raises it again
            s_receive(s, &r);
            s_send(s, st.sends == sends ? &r : NULL);   // sent from inside (s_make_room): the pointers have moved
            if(s->close_after && !s->ctl_out_n && !s->sending) {
                cmd(s->sn, Sn_CR_DISCON);
                st.closes++;
            }
            break;

        case SOCK_CLOSE_WAIT:                   // the client closed its side
            cmd(s->sn, Sn_CR_DISCON);
            st.closes++;
            break;

        default:                                // LISTEN, SYNRECV, FIN_WAIT, CLOSING, TIME_WAIT, LAST_ACK: the chip's
            break;
    }
}

// ---- UDP on the chip (DHCP, DNS) -----------------------------------------------------------------------------------

static void status_event (network_flags_t changed);

static uint8_t work[600] __attribute__((aligned(4)));  // one DHCP message, a DNS packet, an FTP data chunk (each used
                                                        // whole within one call)

static void w5_udp_open (uint8_t sn, uint16_t port)
{
    setSn_MR(sn, Sn_MR_UDP);
    setSn_PORT(sn, port);
    cmd(sn, Sn_CR_OPEN);
}

// A datagram to ip:port (the send pointer set once, as for TCP: chip_put). False when the socket is not open or has
// no room; the send's completion (or ARP's time-out) is cleared by the next w5_udp_ready().
static bool w5_udp_send (uint8_t sn, const uint8_t ip[4], uint16_t port, const uint8_t *data, uint16_t len)
{
    if(getSn_SR(sn) != SOCK_UDP || getSn_TX_FSR(sn) < len)
        return false;
    setSn_DIPR(sn, (uint8_t *)ip);
    setSn_DPORT(sn, port);
    uint16_t ptr = chip_put(sn, getSn_TX_WR(sn), data, len);    // setSn_TX_WR evaluates its argument twice
    setSn_TX_WR(sn, ptr);
    cmd(sn, Sn_CR_SEND);
    st.sends++;
    st.tx_bytes += len;

    return true;
}

// The UDP socket open on port; its interrupt flags cleared. False if it had to be opened (or reopened).
static bool w5_udp_ready (uint8_t sn, uint16_t port)
{
    uint8_t ir = getSn_IR(sn);

    if(ir)
        setSn_IR(sn, ir);
    if(getSn_SR(sn) != SOCK_UDP) {
        cmd(sn, Sn_CR_CLOSE);
        w5_udp_open(sn, port);
        return false;
    }

    return true;
}

// The next datagram into buf (at most max bytes, the rest dropped); 0 if none. The chip puts an 8-byte header before
// each: the sender's address, port and the datagram's length. A receive command after each read: the chip moves its
// read pointer on only then (as for the send pointer).
static uint16_t w5_udp_recv (uint8_t sn, uint8_t ip[4], uint16_t *port, uint8_t *buf, uint16_t max)
{
    uint8_t h[8];

    if(getSn_RX_RSR(sn) < 8)
        return 0;
    wiz_recv_data(sn, h, 8);
    cmd(sn, Sn_CR_RECV);
    memcpy(ip, h, 4);
    *port = (uint16_t)((h[4] << 8) | h[5]);
    uint16_t len = (uint16_t)((h[6] << 8) | h[7]), take = len > max ? max : len;
    if(take) {
        wiz_recv_data(sn, buf, take);
        cmd(sn, Sn_CR_RECV);
    }
    if(len > take) {
        wiz_recv_ignore(sn, len - take);
        cmd(sn, Sn_CR_RECV);
    }
    st.rx_bytes += len;

    return take;
}

static const uint8_t ip_any[4] = { 0, 0, 0, 0 }, ip_bcast[4] = { 255, 255, 255, 255 };

// ---- DHCP (RFC 2131): the client in DHCP mode, the server grblHAL runs on a static address ---------------------------

#define DHCP_SERVER_PORT    67
#define DHCP_CLIENT_PORT    68
#define DHCP_OPTS           240     // the options after the fixed part and the magic cookie
#define DHCP_DISCOVER       1
#define DHCP_OFFER          2
#define DHCP_REQUEST        3
#define DHCP_ACK            5
#define DHCP_NAK            6
#define DHCPS_BASE          16      // the server's addresses: <its subnet>.16 to .23, as grblHAL's (dhcpserver.c)
#define DHCPS_LEASES        8
#define DHCPS_LEASE_S       (24u * 60u * 60u)

typedef enum { Dhcp_Off = 0, Dhcp_Init, Dhcp_Selecting, Dhcp_Requesting, Dhcp_Bound, Dhcp_Renewing } dhcp_state_t;
static const char *const dhcp_names[] = { "off", "init", "selecting", "requesting", "bound", "renewing" };

static struct {
    dhcp_state_t state;
    uint32_t xid, t_next, t_bound, lease_s, wait_ms;
    uint8_t offered[4], server[4];
    uint32_t discovers, offers, requests, acks, naks;
} dc;

static struct {
    bool on;
    struct { uint8_t mac[6]; uint32_t expiry_ms; } lease[DHCPS_LEASES];
    uint32_t offers, acks;
} ds;

static uint8_t dns_server[4];       // from the DHCP server; on a static address $796 (0.0.0.0: none)

// Two settings of the module's own (the DNS
// server "the same"; 0.0.0.0 for none: "yes"): $795 grblHAL's DHCP server on a static address, on by default as grblHAL
// has it; $796 the DNS server on a static address, 0.0.0.0 (the default) for none, as grblHAL's lwIP build had none.
// Their own block, allocated after every plugin's
// (net_w5500_settings_init(), from the end of plugin start-up): a block allocated earlier would move every later one,
// and their settings would go back to defaults.
#define NET_SETTING_DHCPS   795
#define NET_SETTING_DNS     796

typedef struct {
    bool dhcp_server;
    uint8_t dns[4];
} net_extra_t;

static net_extra_t net_extra = { .dhcp_server = true };
static nvs_address_t net_extra_nvs;

static const uint8_t *dhcp_opt (const uint8_t *msg, uint16_t len, uint8_t code)
{
    for(uint16_t i = DHCP_OPTS; i + 1 < len && msg[i] != 255;) {
        if(msg[i] == 0) {
            i++;
            continue;
        }
        if(msg[i] == code && i + 2 + msg[i + 1] <= len)
            return &msg[i];
        i += 2 + msg[i + 1];
    }

    return NULL;
}

static uint8_t *opt_put (uint8_t *o, uint8_t code, const void *data, uint8_t len)
{
    *o++ = code;
    *o++ = len;
    memcpy(o, data, len);

    return o + len;
}

static uint16_t dhcp_build (uint8_t op, uint8_t type, const uint8_t ciaddr[4], bool broadcast)
{
    memset(work, 0, DHCP_OPTS + 64);
    work[0] = op;
    work[1] = 1;                            // Ethernet
    work[2] = 6;
    memcpy(&work[4], &dc.xid, 4);
    if(broadcast)
        work[10] = 0x80;
    memcpy(&work[12], ciaddr, 4);
    memcpy(&work[28], mac_addr, 6);
    work[236] = 99; work[237] = 130; work[238] = 83; work[239] = 99;    // the magic cookie

    uint8_t *o = &work[DHCP_OPTS];
    o = opt_put(o, 53, &type, 1);
    if(type == DHCP_REQUEST && dc.state == Dhcp_Requesting) {
        o = opt_put(o, 50, dc.offered, 4);
        o = opt_put(o, 54, dc.server, 4);
    }
    static const uint8_t params[] = { 1, 3, 6, 51, 54 };
    o = opt_put(o, 55, params, sizeof(params));
    if(*network.hostname)
        o = opt_put(o, 12, network.hostname, (uint8_t)strnlen(network.hostname, 32));
    *o++ = 255;

    return (uint16_t)(o - work);
}

static void dhcp_client_send (void)
{
    uint32_t now = hal.get_elapsed_ticks();
    uint16_t len;

    switch(dc.state) {
        case Dhcp_Selecting:
            len = dhcp_build(1, DHCP_DISCOVER, ip_any, true);
            if(w5_udp_send(SOCK_DHCP, ip_bcast, DHCP_SERVER_PORT, work, len))
                dc.discovers++;
            break;
        case Dhcp_Requesting:
            len = dhcp_build(1, DHCP_REQUEST, ip_any, true);
            if(w5_udp_send(SOCK_DHCP, ip_bcast, DHCP_SERVER_PORT, work, len))
                dc.requests++;
            break;
        case Dhcp_Renewing:                 // the lease's half-time: asked of its server, from the address it gave
            len = dhcp_build(1, DHCP_REQUEST, (const uint8_t *)network.ip, false);
            if(w5_udp_send(SOCK_DHCP, dc.server, DHCP_SERVER_PORT, work, len))
                dc.requests++;
            break;
        default:
            return;
    }
    dc.t_next = now + dc.wait_ms;
    if(dc.wait_ms < 32000u)                 // retries further apart, up to 32 s
        dc.wait_ms *= 2;
}

static void dhcp_set_address (const uint8_t ip[4], const uint8_t mask[4], const uint8_t gw[4])
{
    memcpy(network.ip, ip, 4);
    memcpy(network.mask, mask, 4);
    memcpy(network.gateway, gw, 4);
    setSIPR((uint8_t *)network.ip);
    setSUBR((uint8_t *)network.mask);
    setGAR((uint8_t *)network.gateway);
    ip_format(network.ip, ip_text);
}

static void dhcp_client_start (void)
{
    static const uint8_t zero[4] = { 0, 0, 0, 0 };

    dhcp_set_address(zero, zero, zero);
    *ip_text = '\0';
    if(network_status.ip_aquired) {
        network_status.ip_aquired = Off;
        status_event((network_flags_t){ .ip_aquired = On });
    }
    dc.state = Dhcp_Selecting;
    dc.xid = hal.get_elapsed_ticks() ^ ((uint32_t)mac_addr[3] << 24 | (uint32_t)mac_addr[4] << 16 | mac_addr[5]);
    dc.wait_ms = 4000;
    dc.t_next = hal.get_elapsed_ticks();
}

static void dhcp_client_poll (void)
{
    uint8_t ip[4];
    uint16_t port, len;
    uint32_t now = hal.get_elapsed_ticks();

    if(dc.state == Dhcp_Off)
        return;
    w5_udp_ready(SOCK_DHCP, DHCP_CLIENT_PORT);

    while((len = w5_udp_recv(SOCK_DHCP, ip, &port, work, sizeof(work))) > 0) {
        if(len < DHCP_OPTS + 3 || work[0] != 2 || memcmp(&work[4], &dc.xid, 4) || memcmp(&work[28], mac_addr, 6))
            continue;
        const uint8_t *t = dhcp_opt(work, len, 53), *sid = dhcp_opt(work, len, 54);
        if(!t)
            continue;
        if(t[2] == DHCP_OFFER && dc.state == Dhcp_Selecting && sid) {
            dc.offers++;
            memcpy(dc.offered, &work[16], 4);
            memcpy(dc.server, sid + 2, 4);
            dc.state = Dhcp_Requesting;
            dc.wait_ms = 4000;
            dhcp_client_send();
        } else if(t[2] == DHCP_ACK && (dc.state == Dhcp_Requesting || dc.state == Dhcp_Renewing)) {
            const uint8_t *m = dhcp_opt(work, len, 1), *r = dhcp_opt(work, len, 3), *d = dhcp_opt(work, len, 6),
                          *l = dhcp_opt(work, len, 51);
            static const uint8_t mask24[4] = { 255, 255, 255, 0 };
            dc.acks++;
            dhcp_set_address(&work[16], m ? m + 2 : mask24, r ? r + 2 : ip_any);
            if(d)
                memcpy(dns_server, d + 2, 4);
            dc.lease_s = l ? ((uint32_t)l[2] << 24 | (uint32_t)l[3] << 16 | (uint32_t)l[4] << 8 | l[5]) : 3600u;
            if(dc.lease_s < 60u)
                dc.lease_s = 60u;
            dc.state = Dhcp_Bound;
            dc.t_bound = now;
            if(!network_status.ip_aquired) {
                network_status.ip_aquired = On;
                status_event((network_flags_t){ .ip_aquired = On });
            }
        } else if(t[2] == DHCP_NAK && (dc.state == Dhcp_Requesting || dc.state == Dhcp_Renewing)) {
            dc.naks++;
            dhcp_client_start();
        }
    }

    uint32_t held_s = (now - dc.t_bound) / 1000u;
    if(dc.state == Dhcp_Bound && held_s >= dc.lease_s / 2u) {  // T1: renew
        dc.state = Dhcp_Renewing;
        dc.wait_ms = 10000;
        dc.t_next = now;
    }
    if(dc.state == Dhcp_Renewing && held_s >= dc.lease_s)      // the lease ran out: from the start
        dhcp_client_start();
    if((dc.state == Dhcp_Selecting || dc.state == Dhcp_Requesting || dc.state == Dhcp_Renewing) &&
       (int32_t)(now - dc.t_next) >= 0)
        dhcp_client_send();
}

// The server: as grblHAL's (dhcpserver.c), on a static address. It answers any request it hears: on a network with its
// own DHCP server it competes with it .
static void dhcp_server_poll (void)
{
    uint8_t ip[4];
    uint16_t port, len;
    uint32_t now = hal.get_elapsed_ticks();

    if(!ds.on)
        return;
    w5_udp_ready(SOCK_DHCP, DHCP_SERVER_PORT);

    while((len = w5_udp_recv(SOCK_DHCP, ip, &port, work, sizeof(work))) > 0) {
        if(len < DHCP_OPTS + 3 || work[0] != 1)
            continue;
        const uint8_t *t = dhcp_opt(work, len, 53);
        if(!t)
            continue;
        int yi = DHCPS_LEASES;
        if(t[2] == DHCP_DISCOVER) {
            for(int i = 0; i < DHCPS_LEASES; i++) {
                if(!memcmp(ds.lease[i].mac, &work[28], 6)) {
                    yi = i;
                    break;
                }
                if(yi == DHCPS_LEASES && (networking_ismemnull(ds.lease[i].mac, 6) ||
                                          (int32_t)(ds.lease[i].expiry_ms - now) < 0)) {
                    memset(ds.lease[i].mac, 0, 6);
                    yi = i;
                }
            }
        } else if(t[2] == DHCP_REQUEST) {
            const uint8_t *r = dhcp_opt(work, len, 50);
            if(r && !memcmp(r + 2, network.ip, 3) && r[5] >= DHCPS_BASE && r[5] < DHCPS_BASE + DHCPS_LEASES) {
                int i = r[5] - DHCPS_BASE;
                if(!memcmp(ds.lease[i].mac, &work[28], 6) || networking_ismemnull(ds.lease[i].mac, 6)) {
                    memcpy(ds.lease[i].mac, &work[28], 6);
                    ds.lease[i].expiry_ms = now + DHCPS_LEASE_S * 1000u;
                    yi = i;
                }
            }
        } else
            continue;
        if(yi == DHCPS_LEASES)
            continue;                       // none free, or not ours to give: no answer (as grblHAL's)

        uint8_t type = t[2] == DHCP_DISCOVER ? DHCP_OFFER : DHCP_ACK;
        static const uint8_t dns[4] = { 8, 8, 8, 8 };
        uint32_t lease = DHCPS_LEASE_S;
        uint8_t lease_be[4] = { (uint8_t)(lease >> 24), (uint8_t)(lease >> 16), (uint8_t)(lease >> 8), (uint8_t)lease };
        work[0] = 2;                        // a reply: the request's xid, flags and the client's address kept
        memcpy(&work[16], network.ip, 3);
        work[19] = (uint8_t)(DHCPS_BASE + yi);
        memset(&work[DHCP_OPTS], 0, sizeof(work) - DHCP_OPTS);
        uint8_t *o = &work[DHCP_OPTS];
        o = opt_put(o, 53, &type, 1);
        o = opt_put(o, 54, network.ip, 4);
        o = opt_put(o, 1, network.mask, 4);
        o = opt_put(o, 3, network.ip, 4);
        o = opt_put(o, 6, dns, 4);
        o = opt_put(o, 51, lease_be, 4);
        *o++ = 255;
        if(w5_udp_send(SOCK_DHCP, ip_bcast, DHCP_CLIENT_PORT, work, (uint16_t)(o - work))) {
            if(type == DHCP_OFFER)
                ds.offers++;
            else
                ds.acks++;
        }
    }
}

// ---- DNS: a resolver (lwIP's was built in; nothing in this build asks it yet: $NETDNS=<name> tries it) -------------

#define DNS_PORT_LOCAL  3053

static struct {
    bool waiting, done, ok;
    uint16_t id;
    uint8_t addr[4];
    uint32_t t_sent;
    char name[64];
} dq;

static bool dns_query (const char *name)
{
    uint8_t *p = work;
    size_t n = strlen(name);

    if(n == 0 || n >= sizeof(dq.name) || networking_ismemnull(dns_server, 4))
        return false;
    w5_udp_ready(SOCK_DNS, DNS_PORT_LOCAL);
    strcpy(dq.name, name);
    dq.id = (uint16_t)(hal.get_elapsed_ticks() * 2654435761u >> 16);
    *p++ = (uint8_t)(dq.id >> 8); *p++ = (uint8_t)dq.id;
    *p++ = 0x01; *p++ = 0x00;               // a standard query, recursion desired
    *p++ = 0; *p++ = 1;                     // one question
    memset(p, 0, 6);
    p += 6;
    for(const char *s = name; *s;) {        // the name as labels
        const char *dot = strchr(s, '.');
        size_t l = dot ? (size_t)(dot - s) : strlen(s);
        if(l == 0 || l > 63)
            return false;
        *p++ = (uint8_t)l;
        memcpy(p, s, l);
        p += l;
        s += l + (dot ? 1 : 0);
    }
    *p++ = 0;
    *p++ = 0; *p++ = 1;                     // A
    *p++ = 0; *p++ = 1;                     // IN
    dq.waiting = true;
    dq.done = dq.ok = false;
    dq.t_sent = hal.get_elapsed_ticks();

    return w5_udp_send(SOCK_DNS, dns_server, 53, work, (uint16_t)(p - work));
}

static void dns_poll (void)
{
    uint8_t ip[4];
    uint16_t port, len;

    if(!dq.waiting)
        return;
    w5_udp_ready(SOCK_DNS, DNS_PORT_LOCAL);
    while((len = w5_udp_recv(SOCK_DNS, ip, &port, work, sizeof(work))) > 0) {
        if(len < 12 || ((uint16_t)(work[0] << 8 | work[1])) != dq.id || !(work[2] & 0x80))
            continue;
        uint16_t qd = (uint16_t)(work[4] << 8 | work[5]), an = (uint16_t)(work[6] << 8 | work[7]), i = 12;
        while(qd--) {                       // skip the questions
            while(i < len && work[i] && !(work[i] & 0xC0))
                i += work[i] + 1;
            i += (i < len && (work[i] & 0xC0)) ? 2 : 1;
            i += 4;
        }
        while(an-- && i + 10 < len) {       // the first A record answers
            if(work[i] & 0xC0)
                i += 2;
            else {
                while(i < len && work[i])
                    i += work[i] + 1;
                i++;
            }
            uint16_t type = (uint16_t)(work[i] << 8 | work[i + 1]), rdlen = (uint16_t)(work[i + 8] << 8 | work[i + 9]);
            i += 10;
            if(type == 1 && rdlen == 4 && i + 4 <= len) {
                memcpy(dq.addr, &work[i], 4);
                dq.ok = true;
                break;
            }
            i += rdlen;
        }
        dq.waiting = false;
        dq.done = true;
    }
    if(dq.waiting && hal.get_elapsed_ticks() - dq.t_sent > 3000u) {
        dq.waiting = false;
        dq.done = true;
    }
}

// ---- FTP: grblHAL's server's commands, on the chip's sockets 2 (control) and 3 (data), over grblHAL's file system --

#if FTP_ENABLE

#include "grbl/vfs.h"

extern int mc_spool_job (uint32_t *executing, bool *complete) __attribute__((weak));

typedef enum { Ftp_None = 0, Ftp_List, Ftp_Nlst, Ftp_Retr, Ftp_Stor } ftp_xfer_t;

static struct {
    uint8_t sr, dsr;
    bool sending, dsending, quit;
    char line[160];
    uint16_t line_n;
    char out[384];
    uint16_t out_n;
    char cwd[128], rnfr[128];
    bool passive, data_wanted, data_open;
    uint8_t dip[4];
    uint16_t dport, pasv_port;
    ftp_xfer_t xfer;
    vfs_file_t *file;
    vfs_dir_t *dir;
    bool source_done, failed;
    uint32_t sessions, retr_bytes, stor_bytes, transfers;
} ftp = { .pasv_port = 4096 };
static uint32_t ftp_wait_ms;    // since when the client's data connection is waited for (0: not yet), or no data has moved

static void ftp_reply (const char *fmt, ...)
{
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(ftp.out + ftp.out_n, sizeof(ftp.out) - ftp.out_n - 2, fmt, ap);
    va_end(ap);
    if(n < 0)
        return;
    if((size_t)n > sizeof(ftp.out) - ftp.out_n - 3)
        n = (int)(sizeof(ftp.out) - ftp.out_n - 3);
    ftp.out_n += (uint16_t)n;
    ftp.out[ftp.out_n++] = '\r';
    ftp.out[ftp.out_n++] = '\n';
}

// An upload is written under this name and gets its own once it is complete: a job can't open half a file, and a broken
// upload leaves the file it was to replace. On the card, as every file here (a rename can't cross file systems).
#define FTP_TEMP "/FTPTEMP.UPL"

// The path an argument names: absolute, or under the working directory. NULL (and 501) without one. It stays through a
// transfer (the commands that name a file are refused meanwhile): ftp_store() names the upload by it.
static char ftp_name[sizeof(ftp.cwd) + 64];

static char *ftp_path (const char *arg)
{
    if(!arg || !*arg) {
        ftp_reply("501 Syntax error in parameters or arguments.");
        return NULL;
    }
    if(*arg == '/')
        snprintf(ftp_name, sizeof(ftp_name), "%s", arg);
    else
        snprintf(ftp_name, sizeof(ftp_name), "%s%s%s", ftp.cwd, ftp.cwd[1] ? "/" : "", arg);

    return ftp_name;
}

// Can path be uploaded to? Asked before the upload, as the file itself is only made after it.
static bool ftp_can_store (char *path)
{
    vfs_stat_t st;
    char *name = strrchr(path, '/');
    bool ok = name[1] && strcasecmp(name, FTP_TEMP);

    if(ok && name != path) {
        *name = '\0';
        ok = vfs_stat(path, &st) == 0 && st.st_mode.directory;
        *name = '/';
    }

    return ok && (vfs_stat(path, &st) != 0 || !(st.st_mode.directory || st.st_mode.read_only));
}

// The card belongs to a job: the spool's while one runs (as the SD card commands), or grblHAL's own from a file.
static bool ftp_card_busy (void)
{
    int job = mc_spool_job ? mc_spool_job(NULL, NULL) : 0;

    return job == 1 || job == 4 || stream_is_file();
}

// A complete upload gets its name, in place of the file that had it. Not while a job runs: it may be running that file.
static bool ftp_store (void)
{
    vfs_stat_t st;
    bool old = vfs_stat(ftp_name, &st) == 0;

    if(!ftp_card_busy() && !(old && vfs_unlink(ftp_name))) {
        if(vfs_rename(FTP_TEMP, ftp_name) == 0)
            return true;
        if(old)                             // the old file is gone: the upload is the only copy, so it stays
            return false;
    }
    vfs_unlink(FTP_TEMP);

    return false;
}

// The transfer's end: its file or directory closed, the data connection told to close (it finishes on its own: an
// immediate close could cut what the client has not acknowledged yet). ftp_data_reset() before the socket is reused.
// An upload that is not complete, or whose file does not close without an error, is deleted: true if it is stored.
static bool ftp_data_close (bool complete)
{
    bool stored = false;

    if(ftp.file) {
        vfs_close(ftp.file);
        ftp.file = NULL;
        if(ftp.xfer == Ftp_Stor) {
            if(complete && vfs_errno == 0)
                stored = ftp_store();
            else
                vfs_unlink(FTP_TEMP);
        }
    }
    if(ftp.dir) {
        vfs_closedir(ftp.dir);
        ftp.dir = NULL;
    }
    uint8_t sr = getSn_SR(SOCK_FTPD);
    if(sr == SOCK_ESTABLISHED || sr == SOCK_CLOSE_WAIT)
        cmd(SOCK_FTPD, Sn_CR_DISCON);
    ftp.xfer = Ftp_None;
    ftp.data_open = ftp.data_wanted = ftp.dsending = ftp.source_done = ftp.failed = false;
    ftp_wait_ms = 0;

    return stored;
}

// A transfer: the data connection (listening since PASV, or made now to the PORT address), then 150.
static void ftp_data_reset (void)
{
    if(getSn_SR(SOCK_FTPD) != SOCK_CLOSED)
        cmd(SOCK_FTPD, Sn_CR_CLOSE);
    setSn_IR(SOCK_FTPD, 0xFF);
}

static void ftp_start (ftp_xfer_t xfer, const char *msg150)
{
    ftp.xfer = xfer;
    ftp.source_done = ftp.failed = false;
    ftp_wait_ms = 0;
    ftp.transfers++;
    if(!ftp.passive) {
        ftp_data_reset();
        setSn_MR(SOCK_FTPD, Sn_MR_TCP | Sn_MR_ND);
        setSn_PORT(SOCK_FTPD, 20);
        cmd(SOCK_FTPD, Sn_CR_OPEN);
        setSn_DIPR(SOCK_FTPD, ftp.dip);
        setSn_DPORT(SOCK_FTPD, ftp.dport);
        cmd(SOCK_FTPD, Sn_CR_CONNECT);
    }
    ftp.data_wanted = true;
    ftp_reply("%s", msg150);
}

static void ftp_command (char *line)
{
    char *arg = strchr(line, ' ');

    if(arg) {
        *arg++ = '\0';
        while(*arg == ' ')
            arg++;
    }
    for(char *c = line; *c; c++)
        if(*c >= 'a' && *c <= 'z')
            *c -= 'a' - 'A';

    bool file_cmd = !strcmp(line, "LIST") || !strcmp(line, "NLST") || !strcmp(line, "RETR") || !strcmp(line, "STOR") ||
                    !strcmp(line, "DELE") || !strcmp(line, "MKD") || !strcmp(line, "XMKD") || !strcmp(line, "RMD") ||
                    !strcmp(line, "XRMD") || !strcmp(line, "RNFR") || !strcmp(line, "RNTO") || !strcmp(line, "SITE") ||
                    !strcmp(line, "CWD") || !strcmp(line, "CDUP");

    if(file_cmd && (ftp.xfer != Ftp_None || ftp_card_busy())) {
        ftp_reply("450 Requested file action not taken.");
        return;
    }

    if(!strcmp(line, "USER"))
        ftp_reply("331 User name okay, need password.");
    else if(!strcmp(line, "PASS"))
        ftp_reply("230 User logged in, proceed.");
    else if(!strcmp(line, "SYST"))
        ftp_reply("214 UNIX system type.");
    else if(!strcmp(line, "NOOP") || !strcmp(line, "TYPE"))
        ftp_reply("200 Command okay.");
    else if(!strcmp(line, "MODE"))
        ftp_reply("502 Command not implemented.");
    else if(!strcmp(line, "PWD") || !strcmp(line, "XPWD"))
        ftp_reply("257 \"%s\" is current directory.", ftp.cwd);
    else if(!strcmp(line, "QUIT")) {
        ftp_reply("221 Goodbye.");
        ftp.quit = true;
    } else if(!strcmp(line, "PORT")) {
        unsigned a[6], k = 0;
        char *p = arg;
        while(p && k < 6) {
            a[k++] = (unsigned)strtoul(p, &p, 10);
            if(*p == ',')
                p++;
            else
                break;
        }
        if(k != 6)
            ftp_reply("501 Syntax error in parameters or arguments.");
        else {
            for(int i = 0; i < 4; i++)
                ftp.dip[i] = (uint8_t)a[i];
            ftp.dport = (uint16_t)(a[4] << 8 | a[5]);
            ftp.passive = false;
            ftp_reply("200 Command okay.");
        }
    } else if(!strcmp(line, "PASV")) {
        ftp_data_close(false);
        ftp_data_reset();
        if(++ftp.pasv_port > 0x7FFF)
            ftp.pasv_port = 4096;
        setSn_MR(SOCK_FTPD, Sn_MR_TCP | Sn_MR_ND);
        setSn_PORT(SOCK_FTPD, ftp.pasv_port);
        cmd(SOCK_FTPD, Sn_CR_OPEN);
        cmd(SOCK_FTPD, Sn_CR_LISTEN);
        ftp.passive = true;
        const uint8_t *ip = (const uint8_t *)network.ip;
        ftp_reply("227 Entering Passive Mode (%u,%u,%u,%u,%u,%u).", ip[0], ip[1], ip[2], ip[3], ftp.pasv_port >> 8,
                  ftp.pasv_port & 0xFF);
    } else if(!strcmp(line, "CWD")) {
        char *path = arg && !strcmp(arg, "/") ? (char *)"/" : ftp_path(arg);
        vfs_stat_t st;
        if(!path)
            return;
        if(strcmp(path, "/") && (vfs_stat(path, &st) != 0 || !st.st_mode.directory))
            ftp_reply("550 Requested action not taken.");
        else {
            snprintf(ftp.cwd, sizeof(ftp.cwd), "%s", path);
            ftp_reply("250 Requested file action okay, completed.");
        }
    } else if(!strcmp(line, "CDUP")) {
        char *p = strrchr(ftp.cwd, '/');
        if(!p || p == ftp.cwd) {
            strcpy(ftp.cwd, "/");
            ftp_reply("250 Requested file action okay, completed.");
        } else {
            *p = '\0';
            ftp_reply("250 Requested file action okay, completed.");
        }
    } else if(!strcmp(line, "LIST") || !strcmp(line, "NLST")) {
        if(!(ftp.dir = vfs_opendir(ftp.cwd)))
            ftp_reply("451 Requested action aborted: local error in processing.");
        else
            ftp_start(line[0] == 'L' ? Ftp_List : Ftp_Nlst, "150 File status okay; about to open data connection.");
    } else if(!strcmp(line, "RETR")) {
        char *path = ftp_path(arg), msg[96];
        vfs_stat_t st;
        if(!path)
            return;
        if(vfs_stat(path, &st) != 0 || st.st_mode.directory || !(ftp.file = vfs_open(path, "rb")))
            ftp_reply("550 Requested action not taken.");
        else {
            snprintf(msg, sizeof(msg), "150 Opening BINARY mode data connection for %s (%lu bytes).", arg,
                     (unsigned long)st.st_size);
            ftp_start(Ftp_Retr, msg);
        }
    } else if(!strcmp(line, "STOR")) {
        char *path = ftp_path(arg), msg[96];
        if(!path)
            return;
        if(!ftp_can_store(path) || !(ftp.file = vfs_open(FTP_TEMP, "wb")))
            ftp_reply("550 Requested action not taken.");
        else {
            snprintf(msg, sizeof(msg), "150 Opening BINARY mode data connection for %s.", arg);
            ftp_start(Ftp_Stor, msg);
        }
    } else if(!strcmp(line, "DELE")) {
        char *path = ftp_path(arg);
        vfs_stat_t st;
        if(path)
            ftp_reply(vfs_stat(path, &st) != 0 || st.st_mode.directory || vfs_unlink(path) ?
                      "550 Requested action not taken." : "250 Requested file action okay, completed.");
    } else if(!strcmp(line, "MKD") || !strcmp(line, "XMKD")) {
        char *path = ftp_path(arg);
        if(path) {
            if(vfs_mkdir(path))
                ftp_reply("550 Requested action not taken.");
            else
                ftp_reply("257 \"%s\" created.", arg);
        }
    } else if(!strcmp(line, "RMD") || !strcmp(line, "XRMD")) {
        char *path = ftp_path(arg);
        vfs_stat_t st;
        if(path)
            ftp_reply(vfs_stat(path, &st) != 0 || !st.st_mode.directory || vfs_rmdir(path) ?
                      "550 Requested action not taken." : "250 Requested file action okay, completed.");
    } else if(!strcmp(line, "RNFR")) {
        char *path = ftp_path(arg);
        if(path) {
            snprintf(ftp.rnfr, sizeof(ftp.rnfr), "%s", path);
            ftp_reply("350 Requested file action pending further information.");
        }
    } else if(!strcmp(line, "RNTO")) {
        char *path;
        if(!*ftp.rnfr)
            ftp_reply("503 Bad sequence of commands.");
        else if((path = ftp_path(arg))) {
            ftp_reply(vfs_rename(ftp.rnfr, path) ? "450 Requested file action not taken." :
                                                   "250 Requested file action okay, completed.");
            *ftp.rnfr = '\0';
        }
    } else if(!strcmp(line, "SITE")) {
        if(arg && !strncasecmp(arg, "CHMOD ", 6)) {
            char *access = arg + 6, *name;
            while(*access == ' ')
                access++;
            name = access;
            while(*name && *name != ' ')
                name++;
            if(*name)
                *name++ = '\0';
            while(*name == ' ')
                name++;
            char *path = ftp_path(name);
            if(!path)
                return;
            if(strlen(access) == 4)
                access++;
            vfs_st_mode_t mode = {};
            mode.read_only = ((*access - '0') & 0b010) == 0;
            ftp_reply(vfs_chmod(path, mode, (vfs_st_mode_t){ .read_only = On }) == 0 ? "200 Command okay." :
                                                                                       "450 Requested file action not taken.");
        } else
            ftp_reply("502 Command not implemented.");
    } else if(!strcmp(line, "ABOR")) {
        bool was = ftp.xfer != Ftp_None;
        ftp_data_close(false);
        ftp_reply(was ? "426 Connection closed; transfer aborted." : "226 Closing data connection.");
        if(was)
            ftp_reply("226 Closing data connection.");
    } else
        ftp_reply("502 Command not implemented.");
}

static const char *const months[] = { "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec" };

// The next part of a listing or a file into work: its length; 0 at the end.
static uint16_t ftp_source (uint16_t room)
{
    uint16_t n = 0;

    if(room > sizeof(work))
        room = sizeof(work);
    if(ftp.xfer == Ftp_Retr) {
        size_t got = vfs_read(work, 1, room, ftp.file);
        if(vfs_errno) {                     // not the end of the file: the card
            ftp.failed = true;
            return 0;
        }
        if(got == 0 || vfs_eof(ftp.file))
            ftp.source_done = true;
        ftp.retr_bytes += got;
        return (uint16_t)got;
    }

    vfs_dirent_t *e;
    while(n + 160 < room) {                 // a listing: whole lines only
        if(!(e = vfs_readdir(ftp.dir))) {
            ftp.source_done = true;
            break;
        }
        if(e->st_mode.hidden)
            continue;
        if(ftp.xfer == Ftp_Nlst)
            n += (uint16_t)snprintf((char *)work + n, room - n, "%s\r\n", e->name);
        else {
            static char path[sizeof(ftp.cwd) + 260];
            vfs_stat_t st = {};
            struct tm tm = {};
            snprintf(path, sizeof(path), "%s%s%s", ftp.cwd, ftp.cwd[1] ? "/" : "", e->name);
            vfs_stat(path, &st);
            gmtime_r(&st.st_mtime, &tm);
            n += (uint16_t)snprintf((char *)work + n, room - n, "%s   1 user     ftp  %11lu %s %02d %5d %s\r\n",
                                    st.st_mode.directory ? "drwxrwxrwx" : "-rw-rw-rw-", (unsigned long)st.st_size,
                                    months[tm.tm_mon % 12], tm.tm_mday, tm.tm_year + 1900, e->name);
        }
    }
    return n;
}

static void ftp_finish (const char *msg)
{
    ftp_data_close(false);
    ftp_reply("%s", msg);
}

// No data has moved for a minute: the client hangs with its connection open, and would keep the file and the server.
static void ftp_check_stall (void)
{
    if(hal.get_elapsed_ticks() - ftp_wait_ms > 60000u)
        ftp_finish("426 Connection closed; transfer aborted.");
}

// The data connection: a listing or a file out, a file in; the end of each, 226 (or why not).
static void ftp_data_poll (void)
{
    if(ftp_card_busy()) {                   // a job has started: the card is its
        ftp_finish("451 Requested action aborted: local error in processing.");
        return;
    }

    uint8_t ir = getSn_IR(SOCK_FTPD), sr = getSn_SR(SOCK_FTPD);

    if(ir) {
        setSn_IR(SOCK_FTPD, ir);
        if(ir & Sn_IR_SENDOK) {
            ftp.dsending = false;
            ftp_wait_ms = hal.get_elapsed_ticks();
        }
        if(ir & Sn_IR_TIMEOUT)
            ftp.failed = true;
    }
    if(!ftp.data_open) {
        if(!ftp.data_wanted)
            return;
        // CLOSE_WAIT too: a client with a small file connects, sends it and closes between two polls (found in the stock
        // A7 port's review: such an upload waited 15 s and failed with 425)
        if(sr == SOCK_ESTABLISHED || sr == SOCK_CLOSE_WAIT) {
            ftp.data_open = true;
            ftp_wait_ms = hal.get_elapsed_ticks();
        } else {
            if(!ftp_wait_ms)
                ftp_wait_ms = hal.get_elapsed_ticks();
            if(ftp.failed || hal.get_elapsed_ticks() - ftp_wait_ms > 15000u)    // the client never connected
                ftp_finish("425 Can't open data connection.");
            return;
        }
    }
    if(ftp.failed || (sr != SOCK_ESTABLISHED && !(sr == SOCK_CLOSE_WAIT && ftp.xfer == Ftp_Stor))) {
        ftp_finish("426 Connection closed; transfer aborted.");     // timed out, reset, or gone before the end
        return;
    }
    if(ftp.xfer == Ftp_Stor) {
        uint16_t n, moved = 0;
        while(moved < 2048u && (n = getSn_RX_RSR(SOCK_FTPD)) > 0) {
            if(n > sizeof(work))
                n = sizeof(work);
            wiz_recv_data(SOCK_FTPD, work, n);
            cmd(SOCK_FTPD, Sn_CR_RECV);
            if(vfs_write(work, 1, n, ftp.file) != n) {
                ftp_finish("451 Requested action aborted: local error in processing.");
                return;
            }
            ftp.stor_bytes += n;
            moved += n;
        }
        if(moved)
            ftp_wait_ms = hal.get_elapsed_ticks();
        if(sr == SOCK_CLOSE_WAIT && getSn_RX_RSR(SOCK_FTPD) == 0)   // the client closed in order, and it is all here
            ftp_reply(ftp_data_close(true) ? "226 Closing data connection." :
                                             "451 Requested action aborted: local error in processing.");
        else
            ftp_check_stall();
        return;
    }

    if(ftp.dsending) {
        ftp_check_stall();
        return;
    }
    if(ftp.source_done) {
        ftp_finish("226 Closing data connection.");
        return;
    }
    uint16_t room = getSn_TX_FSR(SOCK_FTPD);
    if(room < 200) {
        ftp_check_stall();
        return;
    }
    uint16_t n = ftp_source(room);
    if(ftp.failed) {
        ftp_finish("451 Requested action aborted: local error in processing.");
        return;
    }
    if(n) {
        uint16_t ptr = chip_put(SOCK_FTPD, getSn_TX_WR(SOCK_FTPD), work, n);
        setSn_TX_WR(SOCK_FTPD, ptr);
        cmd(SOCK_FTPD, Sn_CR_SEND);
        ftp.dsending = true;
        st.tx_bytes += n;
        st.sends++;
    }
}

// The cable is out: the transfer given up, both connections closed.
static void ftp_link_lost (void)
{
    ftp_data_close(false);
    cmd(SOCK_FTPD, Sn_CR_CLOSE);
    cmd(SOCK_FTP, Sn_CR_CLOSE);
    setSn_IR(SOCK_FTPD, 0xFF);
    setSn_IR(SOCK_FTP, 0xFF);
    ftp.sr = SOCK_CLOSED;
    ftp.line_n = ftp.out_n = 0;
    ftp.sending = ftp.quit = ftp.passive = false;
}

static void ftp_poll (void)
{
    uint8_t ir = getSn_IR(SOCK_FTP), sr = getSn_SR(SOCK_FTP), prev = ftp.sr;

    if(ir) {
        setSn_IR(SOCK_FTP, ir);
        if(ir & Sn_IR_SENDOK)
            ftp.sending = false;
    }
    ftp.sr = sr;

    switch(sr) {

        case SOCK_CLOSED:
            ftp_data_close(false);
            setSn_MR(SOCK_FTP, Sn_MR_TCP | Sn_MR_ND);
            setSn_PORT(SOCK_FTP, network.ftp_port);
            setSn_IMR(SOCK_FTP, Sn_IR_CON | Sn_IR_DISCON | Sn_IR_RECV | Sn_IR_TIMEOUT | Sn_IR_SENDOK);
            setSn_KPALVTR(SOCK_FTP, NET_KEEPALIVE);
            cmd(SOCK_FTP, Sn_CR_OPEN);
            break;

        case SOCK_INIT:
            cmd(SOCK_FTP, Sn_CR_LISTEN);
            break;

        case SOCK_ESTABLISHED:
            if((ir & Sn_IR_CON) || prev != SOCK_ESTABLISHED) {     // a new session (one at a time, as grblHAL's)
                ftp_data_close(false);
                ftp.line_n = ftp.out_n = 0;
                ftp.sending = ftp.quit = ftp.passive = false;
                strcpy(ftp.cwd, "/");
                *ftp.rnfr = '\0';
                ftp.sessions++;
                ftp_reply("220 grblHAL FTP server ready.");
            }
            // commands in, while there is room for their replies
            while(!ftp.quit && ftp.out_n < sizeof(ftp.out) / 2 && getSn_RX_RSR(SOCK_FTP) > 0) {
                uint8_t c;
                wiz_recv_data(SOCK_FTP, &c, 1);
                cmd(SOCK_FTP, Sn_CR_RECV);
                if(c == '\n') {
                    ftp.line[ftp.line_n] = '\0';
                    if(ftp.line_n && ftp.line[ftp.line_n - 1] == '\r')
                        ftp.line[ftp.line_n - 1] = '\0';
                    ftp.line_n = 0;
                    if(*ftp.line)
                        ftp_command(ftp.line);
                } else if(ftp.line_n < sizeof(ftp.line) - 1)
                    ftp.line[ftp.line_n++] = (char)c;
            }
            // replies out
            if(!ftp.sending && ftp.out_n) {
                uint16_t room = getSn_TX_FSR(SOCK_FTP), n = ftp.out_n > room ? room : ftp.out_n;
                if(n) {
                    uint16_t ptr = chip_put(SOCK_FTP, getSn_TX_WR(SOCK_FTP), (uint8_t *)ftp.out, n);
                    setSn_TX_WR(SOCK_FTP, ptr);
                    cmd(SOCK_FTP, Sn_CR_SEND);
                    ftp.sending = true;
                    memmove(ftp.out, ftp.out + n, ftp.out_n - n);
                    ftp.out_n -= n;
                    st.tx_bytes += n;
                    st.sends++;
                }
            }
            if(ftp.quit && !ftp.out_n && !ftp.sending) {
                ftp_data_close(false);
                cmd(SOCK_FTP, Sn_CR_DISCON);
            }
            break;

        case SOCK_CLOSE_WAIT:
            ftp_data_close(false);
            cmd(SOCK_FTP, Sn_CR_DISCON);
            break;

        default:
            break;
    }

    if(ftp.xfer != Ftp_None)
        ftp_data_poll();
    else if(!ftp.data_wanted && (ir = getSn_IR(SOCK_FTPD)))
        setSn_IR(SOCK_FTPD, ir);    // the last transfer's end: left set, it holds the chip's interrupt line low and every
}                                   // pass reads the chip (~4 % of the CPU)

#endif // FTP_ENABLE

// ---- the 1 ms task -----------------------------------------------------------------------------------------------

static void status_event (network_flags_t changed)
{
    if(networking.event)
        networking.event(if_name, (network_status_t){ .changed = changed, .flags = network_status });
}

static bool s_busy (sess_t *s)
{
    return s->rx_pending || s->sending || s->ctl_out_n || s_tx_count(s) || s->close_after;
}

// The network code's own CPU time (the cycle counter around each pass): total, passes, the longest pass. With the
// clock's ms beside it in [NETW5500], two reads give the share of the CPU between them.
static struct { uint64_t cyc; uint32_t calls, max_cyc; } cpu;

static void net_poll_pass (void *data);

// Not inside itself: grblHAL's stream switch can wait 100 ms (hal.delay_ms), which runs the 1 ms tasks, this one too.
static void net_poll (void *data)
{
    if(in_pass)
        return;

    uint32_t c0 = DWT->CYCCNT;
    in_pass = true;
    pass_ms = hal.get_elapsed_ticks();
    net_poll_pass(data);
    in_pass = false;
    uint32_t c = DWT->CYCCNT - c0;
    cpu.cyc += c;
    cpu.calls++;
    if(c > cpu.max_cyc)
        cpu.max_cyc = c;
}

#if MCS_STORE_SD
extern bool spi_shared_bus_busy (void);     // mc_spool_sd.c: the spool's SD step holds SPI1 across passes
#endif

static void net_poll_pass (void *data)
{
    static uint32_t link_ms, house_ms;
    uint32_t now = hal.get_elapsed_ticks();

    (void)data;
#if MCS_STORE_SD
    // The spool's card holds the bus between passes while a read waits for its data token (tens of ms while the
    // card programs an earlier write: 22.6 ms seen on Ethernet). Waiting here stalled
    // the whole foreground that long; this pass steps aside instead and the next one (1 ms on) carries on.
    if(spi_shared_bus_busy()) {
        st.bus_skips++;
        return;
    }
#endif
    st.polls++;

    if(now - link_ms >= NET_LINK_MS) {
        link_ms = now;
        bool up = (getPHYCFGR() & PHYCFGR_LNK_ON) != 0;
        if(up != network_status.link_up) {
            network_status.link_up = up;
            if(network.ip_mode == IpMode_Static) {
                network_status.ip_aquired = up;
                status_event((network_flags_t){ .link_up = On, .ip_aquired = On });
            } else {
                status_event((network_flags_t){ .link_up = On });
                if(up)
                    dhcp_client_start();        // a new link may be a new network: an address afresh
            }
            if(!up) {
#if FTP_ENABLE
                ftp_link_lost();
#endif
                s_link_lost(&tn);               // both closed before grblHAL's messages about the switch
                s_link_lost(&ws);
                s_drop_stream(&tn);
                s_drop_stream(&ws);
            }
        }
    }

    if(!network_status.link_up)
        return;

    // The chip's interrupt pin (low: something to see): a GPIO read, no SPI. Otherwise only connections with work in
    // hand, and every NET_HOUSE_MS all of them.
    bool irq = !DIGITAL_IN(SPI_IRQ_PORT, SPI_IRQ_PIN), house = now - house_ms >= NET_HOUSE_MS;
    if(irq)
        st.irqs++;
    if(house)
        house_ms = now;

    if(services.telnet && (irq || house || s_busy(&tn)))
        s_poll(&tn, network.telnet_port);
    if(services.websocket && (irq || house || s_busy(&ws)))
        s_poll(&ws, network.websocket_port);
#if FTP_ENABLE
    if(services.ftp && (irq || house || ftp.out_n || ftp.sending || ftp.xfer != Ftp_None || ftp.quit))
        ftp_poll();
#endif
    if(dc.state != Dhcp_Off && (irq || house))
        dhcp_client_poll();
    if(ds.on && (irq || house))
        dhcp_server_poll();
    if(dq.waiting)
        dns_poll();
}

// ---- grblHAL's side: reports, info, settings ---------------------------------------------------------------------

static network_info_t *get_info (const char *interface)
{
    static network_info_t info;

    if(interface != if_name)
        return NULL;

    memcpy(&info.status, &network, sizeof(network_settings_t));
    info.interface = if_name;
    info.is_ethernet = true;
    info.link_up = network_status.link_up;
    info.dhcp = dc.state != Dhcp_Off;
    info.mbps = 100;
    info.status.services = services;
    strcpy(info.mac, networking_mac_to_string(mac_addr));
    if(network_status.link_up) {
        strcpy(info.status.ip, ip_text);
        ip_format(network.gateway, info.status.gateway);
        ip_format(network.mask, info.status.mask);
    } else
        *info.status.ip = *info.status.gateway = *info.status.mask = '\0';

    return &info;
}

static void report_options (bool newopt)
{
    on_report_options(newopt);

    if(newopt) {
        hal.stream.write(",ETH");
#if FTP_ENABLE
        if(services.ftp)
            hal.stream.write(",FTP");
#endif
        return;
    }

    static char line[200];
    hal.stream.write("[MAC:");
    hal.stream.write(networking_mac_to_string(mac_addr));
    hal.stream.write("]" ASCII_EOL "[IP:");
    hal.stream.write(network_status.link_up ? ip_text : "");
    hal.stream.write("]" ASCII_EOL);
    if(active_stream == StreamType_Telnet || active_stream == StreamType_WebSocket) {
        hal.stream.write("[NETCON:");
        hal.stream.write(active_stream == StreamType_Telnet ? "Telnet" : "Websocket");
        hal.stream.write("]" ASCII_EOL);
    }
    snprintf(line, sizeof(line), "[NETW5500:sockets|link=%d|telnet=%02X|websocket=%02X|rx=%lu|tx=%lu|sends=%lu|connects=%lu"
             "|closes=%lu|send_timeouts=%lu|cr_stuck=%lu|polls=%lu|chip_passes=%lu|irqs=%lu]" ASCII_EOL,
             (int)network_status.link_up, (unsigned)tn.sr, (unsigned)ws.sr, (unsigned long)st.rx_bytes,
             (unsigned long)st.tx_bytes, (unsigned long)st.sends, (unsigned long)st.connects, (unsigned long)st.closes,
             (unsigned long)st.send_timeouts, (unsigned long)st.cr_stuck, (unsigned long)st.polls,
             (unsigned long)st.chip_passes, (unsigned long)st.irqs);
    hal.stream.write(line);
    uint32_t mhz = SystemCoreClock / 1000000u;
    snprintf(line, sizeof(line), "[NETCPU:ms=%lu|us=%lu|passes=%lu|max_us=%lu|bus_skips=%lu]" ASCII_EOL,
             (unsigned long)hal.get_elapsed_ticks(), (unsigned long)(cpu.cyc / mhz), (unsigned long)cpu.calls,
             (unsigned long)(cpu.max_cyc / mhz), (unsigned long)st.bus_skips);
    hal.stream.write(line);
}

static void stream_changed (stream_type_t type)
{
    if(type != StreamType_SDCard)
        active_stream = type;
    if(on_stream_changed)
        on_stream_changed(type);
}

static status_code_t set_ip (setting_id_t setting, char *value)
{
    uint8_t b[4];

    if(!ip_parse(value, b))
        return Status_InvalidStatement;

    switch(setting) {
        case Setting_IpAddress: memcpy(ethernet.ip, b, 4); break;
        case Setting_Gateway:   memcpy(ethernet.gateway, b, 4); break;
        case Setting_NetMask:   memcpy(ethernet.mask, b, 4); break;
        default: return Status_Unhandled;
    }

    return Status_OK;
}

static char *get_ip (setting_id_t setting)
{
    static char text[16];

    switch(setting) {
        case Setting_IpAddress: return ip_format(ethernet.ip, text);
        case Setting_Gateway:   return ip_format(ethernet.gateway, text);
        case Setting_NetMask:   return ip_format(ethernet.mask, text);
        default: *text = '\0'; return text;
    }
}

static status_code_t set_services (setting_id_t setting, uint_fast16_t value)
{
    ethernet.services.mask = value & allowed_services.mask;

    return Status_OK;
}

static uint32_t get_services (setting_id_t setting)
{
    return (uint32_t)ethernet.services.mask;
}

static status_code_t set_mac (setting_id_t setting, char *value)
{
    return networking_string_to_mac(value, ethernet.mac) ? Status_OK : Status_InvalidStatement;
}

static char *get_mac (setting_id_t setting)
{
    return networking_mac_to_string(ethernet.mac);
}

static const setting_group_detail_t net_groups[] = {
    { Group_Root, Group_Networking, "Networking" }
};

// The same settings, formats and flags as grblHAL's W5500 networking (enet.c), so a board keeps its own.
static const setting_detail_t net_settings[] = {
    { Setting_NetworkServices, Group_Networking, "Network Services", NULL, Format_Bitfield, netservices, NULL, NULL, Setting_NonCoreFn, set_services, get_services, NULL, { .reboot_required = On } },
    { Setting_Hostname, Group_Networking, "Hostname", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, ethernet.hostname, NULL, NULL, { .reboot_required = On } },
    { Setting_IpMode, Group_Networking, "IP Mode", NULL, Format_RadioButtons, "Static,DHCP,AutoIP", NULL, NULL, Setting_NonCore, &ethernet.ip_mode, NULL, NULL, { .reboot_required = On } },
    { Setting_IpAddress, Group_Networking, "IP Address", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, set_ip, get_ip, NULL, { .reboot_required = On } },
    { Setting_Gateway, Group_Networking, "Gateway", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, set_ip, get_ip, NULL, { .reboot_required = On } },
    { Setting_NetMask, Group_Networking, "Netmask", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, set_ip, get_ip, NULL, { .reboot_required = On } },
    { Setting_NetworkMAC, Group_Networking, "MAC Address", NULL, Format_String, "x(17)", "17", "17", Setting_NonCoreFn, set_mac, get_mac, NULL, { .allow_null = On, .reboot_required = On } },
    { Setting_TelnetPort, Group_Networking, "Telnet port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.telnet_port, NULL, NULL, { .reboot_required = On } },
#if FTP_ENABLE
    { Setting_FtpPort, Group_Networking, "FTP port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.ftp_port, NULL, NULL, { .reboot_required = On } },
#endif
#if HTTP_ENABLE
    { Setting_HttpPort, Group_Networking, "HTTP port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.http_port, NULL, NULL, { .reboot_required = On } },
#endif
    { Setting_WebSocketPort, Group_Networking, "Websocket port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.websocket_port, NULL, NULL, { .reboot_required = On } }
};

static void net_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&ethernet, sizeof(network_settings_t), true);
}

static void net_settings_restore (void)
{
    uint8_t b[4];

    memset(&ethernet, 0, sizeof(network_settings_t));
    strcpy(ethernet.hostname, NETWORK_HOSTNAME);
    ethernet.ip_mode = (ip_mode_t)NETWORK_IPMODE;
    if(ip_parse(NETWORK_IP, b))
        memcpy(ethernet.ip, b, 4);
    if(ip_parse(NETWORK_GATEWAY, b))
        memcpy(ethernet.gateway, b, 4);
    if(ip_parse(NETWORK_IPMODE == 0 ? NETWORK_MASK : "255.255.255.0", b))
        memcpy(ethernet.mask, b, 4);
    bmac_eth_get(ethernet.mac);
    ethernet.ftp_port = NETWORK_FTP_PORT;
    ethernet.telnet_port = NETWORK_TELNET_PORT;
    ethernet.http_port = NETWORK_HTTP_PORT;
    ethernet.websocket_port = NETWORK_WEBSOCKET_PORT;
    ethernet.services.mask = allowed_services.mask;
    net_settings_save();
}

static void net_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&ethernet, nvs_address, sizeof(network_settings_t), true) != NVS_TransferResult_OK)
        net_settings_restore();
    ethernet.services.mask &= allowed_services.mask;
}

static void net_report_warning (void *data)
{
    report_message((char *)data, Message_Warning);
}

// ---- diagnosis: $NETW (traffic, connections, CPU), $NETX and $NETS (counters), $NETDNS=<name> (idle only) -----------

#if NET_PROFILE
extern void spi_read (uint8_t *data, uint16_t len);     // the driver's: DMA, waited for

static void prof_line (const char *what, uint32_t cyc, uint32_t n)
{
    static char text[96];

    snprintf(text, sizeof(text), "[NETPT:%s|n=%lu|cycles_each=%lu]" ASCII_EOL, what, (unsigned long)n,
             (unsigned long)(cyc / n));
    hal.stream.write(text);
}

#define PROF_TIME(what, n, code) do { uint32_t t = DWT->CYCCNT; for(uint32_t i = 0; i < (n); i++) { code; } \
                                      prof_line(what, DWT->CYCCNT - t, n); } while(0)

static uint32_t prof_sum (void)
{
    uint32_t v = 0;

    for(uint_fast16_t k = 0; k < 512; k++)
        v = v * 31u + work[k];

    return v;
}

// The pieces one by one, no cable needed. Idle, and the websocket not in use.
static status_code_t prof_test (void)
{
    static const uint8_t mask[4] = { 0x5A, 0xC3, 0x17, 0x88 };
    const uint32_t rxbuf = WIZCHIP_RXBUF_BLOCK(SOCK_WS) << 3;
    uint32_t a, b;

    PROF_TIME("one register read", 1000, (void)getSn_SR(SOCK_WS));
    PROF_TIME("one register write", 1000, setSn_KPALVTR(SOCK_WS, 0));
    PROF_TIME("getSn_RX_RSR, nothing there", 1000, (void)getSn_RX_RSR(SOCK_WS));
    PROF_TIME("getSn_TX_FSR", 1000, (void)getSn_TX_FSR(SOCK_WS));
    PROF_TIME("12 registers in one read", 1000, WIZCHIP_READ_BUF(Sn_TX_FSR(SOCK_WS), work, 12));
    PROF_TIME("64 bytes, one at a time", 200, WIZCHIP_READ_BUF(rxbuf, work, 64));
    PROF_TIME("512 bytes, one at a time", 200, WIZCHIP_READ_BUF(rxbuf, work, 512));
    a = prof_sum();
    memset(work, 0, 512);
    PROF_TIME("64 bytes, DMA", 200, WIZCHIP.CS._select(); WIZCHIP.IF.SPI._write_byte(0); WIZCHIP.IF.SPI._write_byte(0);
              WIZCHIP.IF.SPI._write_byte((uint8_t)rxbuf); spi_read(work, 64); WIZCHIP.CS._deselect());
    PROF_TIME("512 bytes, DMA", 200, WIZCHIP.CS._select(); WIZCHIP.IF.SPI._write_byte(0); WIZCHIP.IF.SPI._write_byte(0);
              WIZCHIP.IF.SPI._write_byte((uint8_t)rxbuf); spi_read(work, 512); WIZCHIP.CS._deselect());
    b = prof_sum();
    hal.stream.write(a == b ? "[NETPT:DMA read the same bytes]" ASCII_EOL : "[NETPT:DMA READ OTHER BYTES]" ASCII_EOL);

    // the websocket's parser: frames of 500 characters as the sender's lines are (base64), the stream's ring emptied
    s_reset(&ws);
    ws.ws = Ws_Open;
    for(uint_fast16_t k = 0; k < 508; k++)
        work[k] = k < 8 ? (const uint8_t[]){ 0x82, 0xFE, 500 >> 8, 500 & 0xFF, 0x5A, 0xC3, 0x17, 0x88 }[k] :
                          (uint8_t)('A' + k % 26) ^ mask[(k - 8) & 3];
    PROF_TIME("websocket receive, 508 bytes", 200, ws.rxbuf.tail = ws.rxbuf.head; (void)s_rx_bytes(&ws, work, 508));
    PROF_TIME("a socket's registers (s_regs)", 1000, regs_t r; s_regs(SOCK_WS, &r));
    PROF_TIME("websocket parser, 508 bytes", 200, ws.rxbuf.tail = ws.rxbuf.head;
              for(uint_fast16_t k = 0; k < 508; k++) (void)ws_rx_byte(&ws, work[k]));
    PROF_TIME("grblHAL's realtime check, 500 characters", 200,
              for(uint_fast16_t k = 0; k < 500; k++) (void)ws.enqueue_rt((uint8_t)('A' + k % 26)));
    s_reset(&ws);

    return Status_OK;
}
#endif

static status_code_t net_command (sys_state_t state, char *line)
{
    static char text[200];

#if NET_PROFILE
    if(!strcmp(line, "NETPT"))
        return state != STATE_IDLE || ws.sr == SOCK_ESTABLISHED ? Status_IdleError : prof_test();
    if(!strcmp(line, "NETP")) {                 // since the last ask, in us; the rest is what no part claims
        uint32_t mhz = SystemCoreClock / 1000000u;
        uint64_t pass = cpu.cyc - prof.pass_cyc0;
        snprintf(text, sizeof(text), "[NETP:pass_us=%lu|regs=%lu|reg_us=%lu|bulks=%lu|bulk_bytes=%lu|bulk_us=%lu"
                 "|parse_bytes=%lu|parse_us=%lu]" ASCII_EOL, (unsigned long)(pass / mhz), (unsigned long)prof.regs,
                 (unsigned long)(prof.reg_cyc / mhz), (unsigned long)prof.bulks, (unsigned long)prof.bulk_bytes,
                 (unsigned long)(prof.bulk_cyc / mhz), (unsigned long)prof.parse_bytes,
                 (unsigned long)(prof.parse_cyc / mhz));
        hal.stream.write(text);
        memset(&prof, 0, sizeof(prof));
        prof.pass_cyc0 = cpu.cyc;
        return Status_OK;
    }
#endif

    if(!strcmp(line, "NETW")) {
        snprintf(text, sizeof(text), "[NETW:puts=%lu|fails=%lu|waits=%lu|sends=%lu|tx=%lu|n_max=%lu|fsr_min=%u|ring=%u|torn=%lu]" ASCII_EOL,
                 (unsigned long)st.puts, (unsigned long)st.put_fails, (unsigned long)st.full_waits,
                 (unsigned long)st.sends, (unsigned long)st.tx_bytes, (unsigned long)st.n_max, (unsigned)st.fsr_min,
                 (unsigned)sizeof(tn.txbuf.data), (unsigned long)st.torn);
        hal.stream.write(text);
        st.puts = st.put_fails = st.full_waits = st.sends = st.tx_bytes = st.n_max = 0;
        st.fsr_min = 0xFFFF;
        return Status_OK;
    }
    if(!strcmp(line, "NETX")) {
        snprintf(text, sizeof(text), "[NETX:checks=%lu|wr_jumps=%lu|jump=%u|upgrades=%lu|bad=%lu|pings=%lu|pongs=%lu|closes=%lu"
                 "|polls=%lu|chip_passes=%lu|irqs=%lu]" ASCII_EOL, (unsigned long)st.checks, (unsigned long)st.wr_jumps,
                 (unsigned)st.jump_last, (unsigned long)st.ws_upgrades, (unsigned long)st.ws_bad,
                 (unsigned long)st.ws_pings, (unsigned long)st.ws_pongs, (unsigned long)st.ws_closes,
                 (unsigned long)st.polls, (unsigned long)st.chip_passes, (unsigned long)st.irqs);
        hal.stream.write(text);
        st.checks = st.wr_jumps = st.polls = st.chip_passes = st.irqs = 0;
        return Status_OK;
    }
    if(!strcmp(line, "NETS")) {
        char dns[16];
        snprintf(text, sizeof(text), "[NETS:dhcp=%s|discovers=%lu|offers=%lu|requests=%lu|acks=%lu|naks=%lu|lease=%lu"
                 "|server=%d,%lu,%lu|dns=%s", dhcp_names[dc.state], (unsigned long)dc.discovers, (unsigned long)dc.offers,
                 (unsigned long)dc.requests, (unsigned long)dc.acks, (unsigned long)dc.naks, (unsigned long)dc.lease_s,
                 (int)ds.on, (unsigned long)ds.offers, (unsigned long)ds.acks, ip_format((const char *)dns_server, dns));
        hal.stream.write(text);
#if FTP_ENABLE
        snprintf(text, sizeof(text), "|ftp=%d,%lu,%lu,%lu,%lu]" ASCII_EOL, (int)services.ftp, (unsigned long)ftp.sessions,
                 (unsigned long)ftp.transfers, (unsigned long)ftp.retr_bytes, (unsigned long)ftp.stor_bytes);
        hal.stream.write(text);
#else
        hal.stream.write("]" ASCII_EOL);
#endif
        return Status_OK;
    }
    if(!strncmp(line, "NETDNS=", 7)) {      // a name looked up through the resolver, waiting up to 4 s: idle only
        if(state != STATE_IDLE)
            return Status_IdleError;
        if(!dns_query(line + 7))
            hal.stream.write("[NETDNS:no server or bad name]" ASCII_EOL);
        else {
            uint32_t t0 = hal.get_elapsed_ticks();
            while(!dq.done && hal.get_elapsed_ticks() - t0 < 4000u) {
                if(!protocol_execute_realtime())
                    return Status_Reset;
            }
            char a[16];
            snprintf(text, sizeof(text), "[NETDNS:%s=%s]" ASCII_EOL, dq.name, dq.ok ? ip_format((const char *)dq.addr, a) :
                                                                                       "no answer");
            hal.stream.write(text);
        }
        return Status_OK;
    }

    return next_sys_command ? next_sys_command(state, line) : Status_Unhandled;
}

// ---- the module's own settings ($795, $796) ------------------------------------------------------------------------

static status_code_t set_dns (setting_id_t setting, char *value)
{
    return ip_parse(value, net_extra.dns) ? Status_OK : Status_InvalidStatement;
}

static char *get_dns (setting_id_t setting)
{
    static char text[16];

    return ip_format((const char *)net_extra.dns, text);
}

static const setting_detail_t net_extra_settings[] = {
    { NET_SETTING_DHCPS, Group_Networking, "DHCP server on a static address", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCore, &net_extra.dhcp_server, NULL, NULL, { .reboot_required = On } },
    { NET_SETTING_DNS, Group_Networking, "DNS server on a static address", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, set_dns, get_dns, NULL, { .reboot_required = On } }
};

static const setting_descr_t net_extra_descr[] = {
    { NET_SETTING_DHCPS, "Hand out addresses to a PC plugged straight into the board (on a network with its own DHCP server, turn it off)." },
    { NET_SETTING_DNS, "The DNS server to ask on a static address; 0.0.0.0 for none." }
};

static void net_extra_save (void)
{
    if(net_extra_nvs)
        hal.nvs.memcpy_to_nvs(net_extra_nvs, (uint8_t *)&net_extra, sizeof(net_extra), true);
}

static void net_extra_restore (void)
{
    memset(&net_extra, 0, sizeof(net_extra));
    net_extra.dhcp_server = true;
    net_extra_save();
}

static void net_extra_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&net_extra, net_extra_nvs, sizeof(net_extra), true) != NVS_TransferResult_OK)
        net_extra_restore();
}

bool net_w5500_settings_init (void)
{
    static setting_details_t details = {
        .settings = net_extra_settings,
        .n_settings = sizeof(net_extra_settings) / sizeof(setting_detail_t),
        .descriptions = net_extra_descr,
        .n_descriptions = sizeof(net_extra_descr) / sizeof(setting_descr_t),
        .save = net_extra_save,
        .load = net_extra_load,
        .restore = net_extra_restore
    };

    if((net_extra_nvs = nvs_alloc(sizeof(net_extra))))
        settings_register(&details);

    return net_extra_nvs != 0;
}

// ---- in the driver's place of enet_init() and enet_start() -------------------------------------------------------

bool net_w5500_init (void)
{
    static setting_details_t details = {
        .groups = net_groups,
        .n_groups = sizeof(net_groups) / sizeof(setting_group_detail_t),
        .settings = net_settings,
        .n_settings = sizeof(net_settings) / sizeof(setting_detail_t),
        .save = net_settings_save,
        .load = net_settings_load,
        .restore = net_settings_restore
    };

    tn.iostream = &tn_stream;
    ws.iostream = &ws_stream;

    if((nvs_address = nvs_alloc(sizeof(network_settings_t)))) {
        networking_init();
        on_report_options = grbl.on_report_options;
        grbl.on_report_options = report_options;
        on_stream_changed = grbl.on_stream_changed;
        grbl.on_stream_changed = stream_changed;
        settings_register(&details);
        next_sys_command = grbl.on_unknown_sys_command;
        grbl.on_unknown_sys_command = net_command;
        st.fsr_min = 0xFFFF;
        networking.get_info = get_info;
        allowed_services.mask = networking_get_services_list(netservices).mask;
    }

    return nvs_address != 0;
}

bool net_w5500_start (void)
{
    if(nvs_address == 0)
        return false;

    memcpy(&network, &ethernet, sizeof(network_settings_t));
    if(network.telnet_port == 0)
        network.telnet_port = NETWORK_TELNET_PORT;
    if(network.websocket_port == 0)
        network.websocket_port = NETWORK_WEBSOCKET_PORT;
    if(networking_ismemnull(network.mac, sizeof(network.mac)))
        bmac_eth_get(mac_addr);
    else
        memcpy(mac_addr, network.mac, sizeof(mac_addr));

    if(wizchip_initialize() != WizChipInit_OK) {
        strcpy(ip_text, "N/A");
        task_run_on_startup(net_report_warning, (void *)"W5500: the chip did not start");
        return false;
    }
    ctlwizchip(CW_INIT_WIZCHIP, (void *)chip_mem);  // the chip's buffers per socket (wizchip_initialize gave socket 0 all)
#if NET_PROFILE
    reg_wizchip_cris_cbfunc(prof_enter, prof_exit);
#endif
    ctlwizchip(CW_RESET_PHY, 0);

    // The address: static (and then grblHAL's DHCP server for a PC plugged straight in), or from a DHCP server once the
    // link is up (grblHAL's AutoIP mode is taken as DHCP: its lwIP build gave it no address at all)
    setSHAR(mac_addr);
    if(network.ip_mode == IpMode_Static) {
        chip_addresses();
        ip_format(network.ip, ip_text);
        memcpy(dns_server, net_extra.dns, 4);      // 0.0.0.0: none (dns_query refuses)
        ds.on = net_extra.dhcp_server;
    } else {
        *ip_text = '\0';
        dc.state = Dhcp_Init;
    }

    // The sockets' interrupts on the chip's pin (read, not taken as an interrupt: see net_poll)
    static const uint8_t imr = Sn_IR_CON | Sn_IR_DISCON | Sn_IR_RECV | Sn_IR_TIMEOUT | Sn_IR_SENDOK;
    setSn_IMR(SOCK_DHCP, imr);
    setSn_IMR(SOCK_DNS, imr);
    setSn_IMR(SOCK_FTPD, imr);
    setSIMR((uint8_t)((1u << SOCK_TELNET) | (1u << SOCK_WS) | (1u << SOCK_FTP) | (1u << SOCK_FTPD) | (1u << SOCK_DHCP) |
                      (1u << SOCK_DNS)));

    services.telnet = network.services.telnet;
    services.websocket = network.services.websocket;
#if FTP_ENABLE
    services.ftp = network.services.ftp;
#endif
    network_status.interface_up = On;
    status_event((network_flags_t){ .interface_up = On });

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    task_add_systick(net_poll, NULL);

    return true;
}

#endif // ETHERNET_ENABLE && _WIZCHIP_
#endif // NET_W5500_SOCKETS
