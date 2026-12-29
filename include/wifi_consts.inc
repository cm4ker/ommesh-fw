/* ============================================================================
 * MeshCore Pure Assembly — Lightweight Wi-Fi (802.11 / WPA2 / ESP-NOW) &
 * Minimal TCP/IP + MeshCore Network Services Constants & Struct Offsets
 *
 * Single Source of Truth for ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * After editing, regenerate tests/mc_consts.h: python tools/gen_c_consts.py
 * ============================================================================ */

/* --- 802.11 Frame Control & Subtypes --- */
.equ WLAN_FC_TYPE_MGMT,            0x00
.equ WLAN_FC_TYPE_CTRL,            0x04
.equ WLAN_FC_TYPE_DATA,            0x08

.equ WLAN_SUB_ASSOC_REQ,           0x00
.equ WLAN_SUB_ASSOC_RESP,          0x10
.equ WLAN_SUB_PROBE_REQ,           0x40
.equ WLAN_SUB_PROBE_RESP,          0x50
.equ WLAN_SUB_BEACON,              0x80
.equ WLAN_SUB_DISASSOC,            0xA0
.equ WLAN_SUB_AUTH,                0xB0
.equ WLAN_SUB_DEAUTH,              0xC0
.equ WLAN_SUB_ACTION,              0xD0
.equ WLAN_SUB_QOS_DATA,            0x88

.equ WLAN_FC1_TODS,                0x01
.equ WLAN_FC1_FROMDS,              0x02
.equ WLAN_FC1_PROTECTED,           0x40

.equ WLAN_HDR_LEN,                 24
.equ WLAN_CCMP_HDR_LEN,            8
.equ WLAN_CCMP_MIC_LEN,            8
.equ WLAN_LLC_LEN,                 8

/* --- ESP-NOW Vendor-Specific Action Frame --- */
.equ WLAN_ESPNOW_CAT,              0x7F
.equ WLAN_ESPNOW_OUI0,             0x18
.equ WLAN_ESPNOW_OUI1,             0xFE
.equ WLAN_ESPNOW_OUI2,             0x34
.equ WLAN_ESPNOW_TYPE,             0x04
.equ WLAN_ESPNOW_MAX_PAYLOAD,      250

/* --- EtherTypes --- */
.equ ETH_HDR_LEN,                  14
.equ ETHERTYPE_IPV4,               0x0800
.equ ETHERTYPE_ARP,                0x0806
.equ ETHERTYPE_EAPOL,              0x888E

/* --- WPA2-PSK / WPA3-SAE / EAPOL-Key (IEEE 802.11i / 802.11-2020) --- */
.equ EAPOL_VER_2,                  2
.equ EAPOL_TYPE_KEY,               3
.equ EAPOL_KEY_DESC_RSN,           2
.equ EAPOL_KEY_DESC_WPA1,          254
.equ WPA2_KEY_INFO_VER_MASK,       0x0007
.equ WPA2_KEY_INFO_VER_AKM,        0x0000
.equ WPA2_KEY_INFO_VER_TKIP,       0x0001
.equ WPA2_KEY_INFO_VER_AES,        0x0002
.equ WPA2_KEY_INFO_VER_CMAC,       0x0003
.equ WPA2_KEY_INFO_PAIRWISE,       0x0008
.equ WPA2_KEY_INFO_INSTALL,        0x0040
.equ WPA2_KEY_INFO_ACK,            0x0080
.equ WPA2_KEY_INFO_MIC,            0x0100
.equ WPA2_KEY_INFO_SECURE,         0x0200
.equ WPA2_KEY_INFO_ENC_DATA,       0x1000
.equ WPA2_M1_INFO,                 0x008A
.equ WPA2_M2_INFO,                 0x010A
.equ WPA2_M3_INFO,                 0x13CA
.equ WPA2_M4_INFO,                 0x030A
.equ WPA2_GM2_INFO,                0x0302
.equ WPA2_EAPOL_KEY_FIXED,         99
.equ WPA2_PMK_LEN,                 32
.equ WPA2_PTK_LEN,                 48
.equ WPA2_GTK_LEN,                 16
.equ WPA2_NONCE_LEN,               32

/* --- Negotiated AP Cipher / AKM / Capabilities & PHY TX Rates --- */
.equ WIFI_CIPHER_NONE,             0
.equ WIFI_CIPHER_TKIP,             2
.equ WIFI_CIPHER_CCMP,             4

.equ WIFI_AKM_OPEN,                0
.equ WIFI_AKM_WPA1_PSK,            1
.equ WIFI_AKM_WPA2_PSK,            2
.equ WIFI_AKM_WPA2_SHA256,         6
.equ WIFI_AKM_WPA3_SAE,            8

.equ WIFI_APCAP_PMF_CAP,           0x01
.equ WIFI_APCAP_PMF_REQ,           0x02
.equ WIFI_APCAP_PMF_ON,            0x04
.equ WIFI_APCAP_OFDM,              0x08
.equ WIFI_APCAP_REQ_HT,            0x10
.equ WIFI_APCAP_SAE_H2E,           0x20
.equ WIFI_APCAP_WPA1,              0x40
.equ WIFI_APCAP_PRIVACY,           0x80

.equ WIFI_TX_RATE_1M,              0x00
.equ WIFI_TX_RATE_6M,              0x0B

/* ESP32-S3 coexistence priorities (4-bit PTI). BLE control keeps PTI 15. */
.equ WIFI_PTI_DATA,                4
.equ WIFI_PTI_SCAN,                6
.equ WIFI_PTI_QUEUE,               8
.equ WIFI_PTI_BEACON,              9
.equ WIFI_PTI_JOIN,                10

/* --- WifiMacState Modes & FSM States --- */
.equ WIFI_MODE_OFF,                0
.equ WIFI_MODE_STA,                1
.equ WIFI_MODE_AP,                 2
.equ WIFI_MODE_ESPNOW,             3

.equ WIFI_ST_IDLE,                 0
.equ WIFI_ST_SCAN,                 1
.equ WIFI_ST_AUTH,                 2
.equ WIFI_ST_ASSOC,                3
.equ WIFI_ST_EAPOL_M1,             4
.equ WIFI_ST_EAPOL_M3,             5
.equ WIFI_ST_CONNECTED,            6
.equ WIFI_ST_AP_READY,             7

.equ WIFI_FLG_WPA2,                0x01
.equ WIFI_FLG_PTK_VALID,           0x02
.equ WIFI_FLG_GTK_VALID,           0x04
.equ WIFI_FLG_AP_CLI_ASSOC,        0x08
.equ WIFI_FLG_AP_CLI_AUTH,         0x10
.equ WIFI_FLG_POWER_SAVE,          0x20

/* --- WifiMacState Struct Offsets (384 bytes) --- */
.equ WIFI_OFF_MODE,                0
.equ WIFI_OFF_STATE,               1
.equ WIFI_OFF_CHANNEL,             2
.equ WIFI_OFF_FLAGS,               3
.equ WIFI_OFF_SEQ,                 4
.equ WIFI_OFF_AID,                 6
.equ WIFI_OFF_MAC,                 8
.equ WIFI_OFF_BSSID,               14
.equ WIFI_OFF_PEER_MAC,            20
.equ WIFI_OFF_SSID_LEN,            26
.equ WIFI_OFF_PWD_LEN,             27
.equ WIFI_OFF_SSID,                28
.equ WIFI_OFF_PWD,                 60
.equ WIFI_OFF_PMK,                 124
.equ WIFI_OFF_ANONCE,              156
.equ WIFI_OFF_SNONCE,              188
.equ WIFI_OFF_PTK,                 220
.equ WIFI_OFF_GTK,                 268
.equ WIFI_OFF_GTK_IDX,             284
.equ WIFI_OFF_SCAN_CH,             285
.equ WIFI_OFF_RETRY,               286
.equ WIFI_OFF_TX_PN,               288
.equ WIFI_OFF_RX_PN,               296
.equ WIFI_OFF_REPLAY_CNT,          304
.equ WIFI_OFF_STATE_MS,            312
.equ WIFI_OFF_BEACON_MS,           316
.equ WIFI_OFF_RX_COUNT,            320
.equ WIFI_OFF_TX_COUNT,            324
.equ WIFI_OFF_RSSI,                328
.equ WIFI_STATE_SIZE,              896

/* --- IPv4 / ARP / ICMP / UDP / DHCP / DNS / SNTP / TCP Constants --- */
.equ IP_PROTO_ICMP,                1
.equ IP_PROTO_TCP,                 6
.equ IP_PROTO_UDP,                 17
.equ IP_HDR_LEN,                   20
.equ UDP_HDR_LEN,                  8
.equ TCP_HDR_LEN,                  20
.equ ARP_PKT_LEN,                  28
.equ ARP_OP_REQUEST,               1
.equ ARP_OP_REPLY,                 2
.equ ICMP_ECHO_REPLY,              0
.equ ICMP_ECHO_REQUEST,            8

.equ UDP_PORT_DHCP_SRV,            67
.equ UDP_PORT_DHCP_CLI,            68
.equ UDP_PORT_DNS,                 53
.equ UDP_PORT_SNTP,                123
.equ TCP_PORT_HTTP,                80
.equ TCP_PORT_MQTT,                1883
.equ TCP_PORT_COMPANION,           5000

.equ DHCP_ST_IDLE,                 0
.equ DHCP_ST_DISCOVER,             1
.equ DHCP_ST_REQUEST,              2
.equ DHCP_ST_BOUND,                3
.equ DHCP_MSG_DISCOVER,            1
.equ DHCP_MSG_OFFER,               2
.equ DHCP_MSG_REQUEST,             3
.equ DHCP_MSG_ACK,                 5

.equ SNTP_EPOCH_OFFSET,            0x83AA7E80

/* --- TCP Flags & States --- */
.equ TCP_FLG_FIN,                  0x01
.equ TCP_FLG_SYN,                  0x02
.equ TCP_FLG_RST,                  0x04
.equ TCP_FLG_PSH,                  0x08
.equ TCP_FLG_ACK,                  0x10

.equ TCP_ST_CLOSED,                0
.equ TCP_ST_LISTEN,                1
.equ TCP_ST_SYN_SENT,              2
.equ TCP_ST_SYN_RCVD,              3
.equ TCP_ST_ESTABLISHED,           4
.equ TCP_ST_FIN_WAIT1,             5
.equ TCP_ST_CLOSE_WAIT,            6

.equ TCP_ROLE_NONE,                0
.equ TCP_ROLE_COMPANION,           1
.equ TCP_ROLE_HTTP_OTA,            2
.equ TCP_ROLE_MQTT0,               3
.equ TCP_ROLE_MQTT1,               4
.equ TCP_ROLE_TIMEFETCH,           5
.equ TCP_ROLE_FWSTREAM,            6

/* --- TcpSock Struct (64 bytes, 8 sockets in NetState) --- */
.equ TCPSOCK_MAX,                  8
.equ TCPSOCK_SIZE,                 64
.equ TCP_OFF_STATE,                0
.equ TCP_OFF_ROLE,                 1
.equ TCP_OFF_LPORT,                2
.equ TCP_OFF_RPORT,                4
.equ TCP_OFF_RETRIES,              6
.equ TCP_OFF_FLAGS,                7
.equ TCP_OFF_RIP,                  8
.equ TCP_OFF_SND_NXT,              12
.equ TCP_OFF_SND_UNA,              16
.equ TCP_OFF_RCV_NXT,              20
.equ TCP_OFF_TIMER_MS,             24
.equ TCP_OFF_LAST_TX_LEN,          28
.equ TCP_OFF_USER_STATE,           30
.equ TCP_OFF_RX_CB,                32
.equ TCP_OFF_CTX,                  36

/* --- ArpEntry Struct (12 bytes, 4 entries in NetState) --- */
.equ ARP_TBL_MAX,                  4
.equ ARP_ENT_SIZE,                 12
.equ ARP_ENT_IP,                   0
.equ ARP_ENT_MAC,                  4
.equ ARP_ENT_VALID,                10

/* --- NetState Struct Offsets (704 bytes) --- */
.equ NET_OFF_MAC,                  0
.equ NET_OFF_IS_AP,                6
.equ NET_OFF_DHCP_STATE,           7
.equ NET_OFF_IP,                   8
.equ NET_OFF_MASK,                 12
.equ NET_OFF_GW,                   16
.equ NET_OFF_DNS,                  20
.equ NET_OFF_DHCP_SRV,             24
.equ NET_OFF_DHCP_OFFER,           28
.equ NET_OFF_DHCP_XID,             32
.equ NET_OFF_DHCP_MS,              36
.equ NET_OFF_DNS_XID,              40
.equ NET_OFF_DNS_STATUS,           42
.equ NET_OFF_SNTP_STATUS,          43
.equ NET_OFF_DNS_RESULT,           44
.equ NET_OFF_SNTP_EPOCH,           48
.equ NET_OFF_IP_ID,                52
.equ NET_OFF_AP_NEXT_HOST,         54
.equ NET_OFF_SOCK_COUNT,           55
.equ NET_OFF_ARP_TBL,              56
.equ NET_OFF_SOCKS,                104
.equ NET_STATE_SIZE,               704

/* --- WifiAppState Struct (512 bytes) — All 7 MeshCore Wi-Fi Services --- */
.equ WAPP_OTA_MAX_BAD,             3
.equ WAPP_OTA_IDLE_MS_LIMIT,       900000
.equ WAPP_MQTT_OFF,                0
.equ WAPP_MQTT_WAIT,               1
.equ WAPP_MQTT_CONN,               2
.equ WAPP_MQTT_UP,                 3
.equ WAPP_MQTT_BACKOFF,            4
.equ WAPP_MQTT_KEEPALIVE_MS,       30000
.equ WAPP_MQTT_BACKOFF_MIN_MS,     10000
.equ WAPP_MQTT_BACKOFF_MAX_MS,     300000

.equ WAPP_OFF_OTA_CODE,            0
.equ WAPP_OFF_OTA_BAD,             4
.equ WAPP_OFF_OTA_ACTIVE,          5
.equ WAPP_OFF_OTA_PHASE,           6
.equ WAPP_OFF_OTA_SOCK,            7
.equ WAPP_OFF_OTA_START_MS,        8
.equ WAPP_OFF_OTA_CONTENT_LEN,     12
.equ WAPP_OFF_OTA_RX_BYTES,        16
.equ WAPP_OFF_OTA_DONE_OK,         20

/* Broker 0 & Broker 1 (each 32 bytes @ +24, +56) */
.equ WAPP_OFF_BROKER0,             24
.equ WAPP_OFF_BROKER1,             56
.equ WAPP_BROKER_SIZE,             32
.equ BRK_OFF_STATE,                0
.equ BRK_OFF_FAILS,                1
.equ BRK_OFF_SOCK,                 2
.equ BRK_OFF_ENABLED,              3
.equ BRK_OFF_IP,                   4
.equ BRK_OFF_PORT,                 8
.equ BRK_OFF_TIMER_MS,             12
.equ BRK_OFF_PING_MS,              16
.equ BRK_OFF_TX_COUNT,             20

/* HTTP TimeFetch (@ +88, 112 bytes) */
.equ WAPP_OFF_TF_STATE,            88
.equ WAPP_OFF_TF_SOCK,             89
.equ WAPP_OFF_TF_RX_LEN,           90
.equ WAPP_OFF_TF_IP,               92
.equ WAPP_OFF_TF_PORT,             96
.equ WAPP_OFF_TF_START_MS,         100
.equ WAPP_OFF_TF_NONCE,            104
.equ WAPP_OFF_TF_TOKEN,            112

/* HTTP FwStream (@ +200, 32 bytes) */
.equ WAPP_OFF_FS_STATE,            200
.equ WAPP_OFF_FS_SOCK,             201
.equ WAPP_OFF_FS_HDR_DONE,         202
.equ WAPP_OFF_FS_IP,               204
.equ WAPP_OFF_FS_PORT,             208
.equ WAPP_OFF_FS_RX_BYTES,         212
.equ WAPP_OFF_FS_CONTENT_LEN,      216
.equ WAPP_OFF_FS_START_MS,         220

/* TCP Companion (@ +232, 24 bytes) */
.equ WAPP_OFF_COMP_LISTEN_SOCK,    232
.equ WAPP_OFF_COMP_CLI_SOCK,       233
.equ WAPP_OFF_COMP_RX_NEED,        234
.equ WAPP_OFF_COMP_RX_GOT,         236
.equ WAPP_OFF_COMP_RX_FRAMES,      240
.equ WAPP_OFF_COMP_TX_FRAMES,      244

/* ESP-NOW Bridge stats (@ +256) */
.equ WAPP_OFF_ESPNOW_RX,           256
.equ WAPP_OFF_ESPNOW_TX,           260

.equ WAPP_STATE_SIZE,              512
