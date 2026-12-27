#include "lwip/tcp.h"
#include "lwip/priv/tcp_priv.h"
#include "lwip/prot/tcp.h"
#include "lwip/prot/ip4.h"
#include "lwip/sys.h"
#include "sdkconfig.h"
#include "lwip_hooks.h"

volatile bool g_aap_stale_session;
volatile uint32_t g_aap_stray_count, g_aap_stray_ms;

// Runs in the TCP/IP task for every segment, before lwIP handles it. pcb may be a listening one, so
// the state is checked first.
//
// A plain ACK in answer to our SYN is a "challenge ACK": the phone still holds a session on this
// port. lwIP answers it with a RST, which is what ends that session, and then repeats the SYN at
// once. Android Auto can miss a connection that arrives that early, so pretend the SYN retries are
// used up: the RST still goes out, the SYN does not. A RST+ACK (port closed) is not ours to touch.
int aap_tcp_inpacket_hook(struct tcp_pcb *pcb, const struct tcp_hdr *hdr) {
    if (pcb->state == SYN_SENT && pcb->local_port == AAP_LOCAL_PORT &&
        (TCPH_FLAGS(hdr) & (TCP_SYN | TCP_ACK | TCP_RST)) == TCP_ACK) {
        pcb->nrtx = TCP_SYNMAXRTX;
        g_aap_stale_session = true;
    }
    return ERR_OK;
}

// Runs in the TCP/IP task for every IPv4 packet; only looks, never drops (returns 0).
int aap_ip4_input_hook(const struct pbuf *p) {
    const struct ip_hdr *ip = (const struct ip_hdr *)p->payload;
    if (p->len < IP_HLEN || IPH_V(ip) != 4 || IPH_PROTO(ip) != IP_PROTO_TCP) return 0;
    u16_t hl = IPH_HL_BYTES(ip);
    if (hl < IP_HLEN || p->len < hl + TCP_HLEN || (IPH_OFFSET(ip) & PP_HTONS(IP_OFFMASK))) return 0;
    const struct tcp_hdr *tcp = (const struct tcp_hdr *)((const u8_t *)p->payload + hl);
    if (tcp->src != PP_HTONS(CONFIG_AAM_PHONE_PORT) || (TCPH_FLAGS(tcp) & (TCP_RST | TCP_SYN))) return 0;
    u16_t port = lwip_ntohs(tcp->dest);
    for (const struct tcp_pcb *c = tcp_active_pcbs; c; c = c->next) if (c->local_port == port) return 0;
    for (const struct tcp_pcb *c = tcp_tw_pcbs; c; c = c->next) if (c->local_port == port) return 0;
    g_aap_stray_ms = sys_now();
    g_aap_stray_count++;
    return 0;
}
