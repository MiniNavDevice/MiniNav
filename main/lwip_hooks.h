// lwIP hook that clears a stale session on the phone (see connect_phone in aap.cpp).
// The project CMakeLists.txt makes lwIP include this file through ESP_IDF_LWIP_HOOK_FILENAME.
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Every connection to the phone leaves from this port, so that after a reset the new SYN meets the
// old session on the phone. Below lwIP's own range for outgoing connections (49152 and up).
#define AAP_LOCAL_PORT 45277

#ifdef __cplusplus
extern "C" {
#endif

struct tcp_pcb;
struct tcp_hdr;
struct pbuf;

// Set by the hook when the phone answered our SYN from an old session; cleared by connect_phone.
extern volatile bool g_aap_stale_session;

// Packets from a phone session this board no longer has. lwIP answers each with a RST, which ends
// that session without connect_phone noticing. Count, and sys_now() time of the last one.
extern volatile uint32_t g_aap_stray_count, g_aap_stray_ms;

int aap_tcp_inpacket_hook(struct tcp_pcb *pcb, const struct tcp_hdr *hdr);
int aap_ip4_input_hook(const struct pbuf *p);

#ifdef __cplusplus
}
#endif

#define LWIP_HOOK_TCP_INPACKET_PCB(pcb, hdr, optlen, opt1len, opt2, p) aap_tcp_inpacket_hook((pcb), (hdr))
#define LWIP_HOOK_IP4_INPUT(p, inp) aap_ip4_input_hook(p)
