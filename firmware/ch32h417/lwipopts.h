#ifndef LWIPOPTS_H
#define LWIPOPTS_H

/* Bare-metal (NO_SYS = 1) lwIP configuration for CH32H417 AES67 + PTPv2 */
#define NO_SYS                      1
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0

/* Enable IGMPv2/v3 for AES67 (239.69.x.x), PTPv2 (224.0.1.129), and SAP (239.255.255.255) */
#define LWIP_IGMP                   1
#define LWIP_UDP                    1
#define LWIP_TCP                    1
#define LWIP_ICMP                   1
#define LWIP_DHCP                   1

/* Memory & PBUF tuning for 1 ms L24 RTP streams */
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    (32 * 1024)
#define MEMP_NUM_PBUF               32
#define MEMP_NUM_UDP_PCB            12
#define PBUF_POOL_SIZE              32
#define PBUF_POOL_BUFSIZE           1536

/* Checksum offload (adjust per CH32H417 MAC hardware checksum settings) */
#define CHECKSUM_BY_HARDWARE        1

#endif /* LWIPOPTS_H */
