#ifndef AES67_CONFIG_H
#define AES67_CONFIG_H

#include <stdint.h>

/* PHY / RGMII IDs (MDIO Reg 0x02) */
#define PHY_OUI_TI_DP83867IR        0x2000U
#define PHY_OUI_REALTEK_RTL8211F    0x001CU

/* Multicast & UDP Ports */
#define AES67_MCAST_BASE_IP         "239.69.0.1"
#define AES67_RTP_PORT              5004U
#define AES67_RTP_PAYLOAD_TYPE      96U

#define PTP_MCAST_IP                "224.0.1.129"
#define PTP_EVENT_PORT              319U
#define PTP_GENERAL_PORT            320U

#define SAP_MCAST_IP                "239.255.255.255"
#define SAP_UDP_PORT                9875U
#define SAP_ANNOUNCE_INTERVAL_MS    2000U

#define STACK_UDP_PORT              57260U  /* 0xDFAC */

/* Audio / TDM8 / RTP L24 Framing (48 kHz, 1 ms ptime) */
#define AES67_SAMPLE_RATE_HZ        48000U
#define AES67_CHANNELS_PER_STREAM   8U
#define AES67_SAMPLES_PER_PKT       48U     /* 1.00 ms ptime */
#define AES67_BYTES_PER_SAMPLE      3U      /* L24 big-endian */
#define AES67_RTP_HEADER_BYTES      12U
#define AES67_RTP_PAYLOAD_BYTES     (AES67_CHANNELS_PER_STREAM * AES67_SAMPLES_PER_PKT * AES67_BYTES_PER_SAMPLE) /* 1152 */
#define AES67_RX_JITTER_MS          3U      /* 2-4 ms ring buffer target */

/* Audio Master Clock (VCXO + 16-bit DAC primary; CS2100-CP I2C1 fallback) */
#define CS2100_FALLBACK_I2C_ADDR    0x4EU
#define MCLK_MASTER_HZ              24576000UL

#endif /* AES67_CONFIG_H */
