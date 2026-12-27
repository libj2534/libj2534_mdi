/*
 * SAE J2534 driver for the first generation GM MDI (Bosch / Vetronix, USB
 * 0525:A4A2) and its clones.
 *
 * The MDI is a small Linux computer that shows up as a USB network adapter. It
 * runs a D-PDU API (ISO 22900-2) server on TCP port 10123, and this driver maps
 * J2534 onto that. PROTOCOL.md describes the wire format and where each fact
 * comes from.
 *
 * Protocols: CAN, ISO15765, ISO9141, ISO14230, J1850VPW, J1850PWM and their _PS
 * forms, SW_CAN_PS, SW_ISO15765_PS, FT_CAN_PS, FT_ISO15765_PS, GM_UART_PS, SCI
 * (J2610), J1708_PS, J1939_PS, UART_ECHO_BYTE_PS, HONDA_DIAGH_PS, and with ids of
 * their own KW71, KW81, KW82, KW1281, KW309, DS2, SDL, Fiat and Subaru.
 *
 * Address: PassThruOpen(pName) with pName an IPv4 address, else $MDI_ADDR, else
 * 192.168.171.2. MDI_DEBUG=1 logs refused parameters and bus errors to stderr.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "j2534.h"

#ifndef TCP_RTO_MIN_US
#define TCP_RTO_MIN_US 45 /* Linux 6.15, older kernels refuse it */
#endif

#define DRIVER_VERSION "GM MDI 1.0.0"
#define DEFAULT_ADDR "192.168.171.2"
#define PORT_MANAGE 9000
#define PORT_OWNER 9002
#define PORT_PDU 10123
#define DEVICE_ID 1
#define CHAN_BASE 0x10
#define NCHAN 8
#define NFILT 80
#define NPER 20
#define NFUNCT 32
#define RXQ_MAX 16384
#define REPLY_MS 10000
#define CONNECT_MS 2000
#define SESSION_MS 5000 /* the MDI drops a session after this long without a heartbeat */
#define MAX_RECORD (1 << 20)
#define NO_LINK 0xFFFFFFFF
#define UNDEFINED 0xFFFFFFFE

/* Requests on port 10123; the reply carries opcode + 1. */
enum {
	OP_CREATE_LINK = 0x44F,
	OP_DESTROY_LINK = 0x451,
	OP_GET_PARAM = 0x457,
	OP_SET_PARAM = 0x459,
	OP_SET_RESPONSES = 0x45D,
	OP_CONNECT = 0x45F,
	OP_DISCONNECT = 0x461,
	OP_START = 0x463,
	OP_CANCEL = 0x465,
	OP_IOCTL = 0x467,
	OP_EV_ERROR = 0x5DF,
	OP_EV_RESULT = 0x5E1,
	OP_EV_INFO = 0x5E3,
	OP_EV_BATCH = 0x863,
	OP_REGISTER = 0x884,
	OP_RELEASE = 0x886,
	OP_HEARTBEAT = 0x888,
};

/* Requests on the management ports. */
enum { OP_INVENTORY = 0x82E, OP_INVENTORY_REPLY = 0x842, OP_APP_CONTROL = 0x830, OP_OWNER = 0x834, OP_OWNER_FREE = 0x836 };

enum { PRIM_STARTCOMM = 0x8001, PRIM_UPDATE = 0x8003, PRIM_SENDRECV = 0x8004 };
enum { IT_UNUM32 = 0x1000, IT_VOLTAGE = 0x1001, IT_FILTER = 0x1003, IT_PARAM = 0x1200 };
enum { IT_RESULT = 0x1300, IT_STATUS, IT_ERROR, IT_INFO };
enum { IT_RESPONSES = 0x1700 };
enum { ST_FINISHED = 0x8012, ST_CANCELLED = 0x8013 };
enum { T_UNUM32 = 0x105, T_BYTES = 0x107 };
enum { IO_READ_VBATT = 6, IO_SET_VOLTAGE = 7, IO_READ_VOLTAGE = 8, IO_START_FILTER = 12, IO_CLEAR_FILTER = 14, IO_CLEAR_TX = 18 };
enum { PIN_HI = 1, PIN_LOW, PIN_K, PIN_L, PIN_TX, PIN_RX, PIN_PLUS, PIN_MINUS, PIN_SINGLE };

#define ACCEPT_ID 0x2534 /* tag for results of our receive primitives */

/* ComParam: id in the low 12 bits, D-PDU parameter class above. */
#define CP(id, class) ((class) << 12 | (id))
enum { TIMING = 1, INIT, COM, ERRHDL, BUS, UNIQUE, TESTER };
enum {
	CP_5BaudAddressPhys = CP(2, COM),
	CP_5BaudMode = CP(5, INIT),
	CP_Baudrate = CP(9, BUS),
	CP_BecomeMaster = CP(10, COM),
	CP_BitSamplePoint = CP(12, BUS),
	CP_BlockSize = CP(14, COM),
	CP_BlockSizeOverride = CP(15, COM),
	CP_Br = CP(16, TIMING),
	CP_CanFillerByte = CP(21, COM),
	CP_CanFillerByteHandling = CP(22, COM),
	CP_CanFuncReqFormat = CP(25, COM),
	CP_CanMaxNumWaitFrames = CP(27, COM),
	CP_CanMixedFormat = CP(28, COM),
	CP_CanPhysReqExtAddr = CP(29, UNIQUE),
	CP_CanPhysReqFormat = CP(30, UNIQUE),
	CP_CanPhysReqId = CP(31, UNIQUE),
	CP_CanRespExtAddr = CP(32, UNIQUE),
	CP_CanRespFormat = CP(33, UNIQUE),
	CP_CanRespId = CP(34, UNIQUE),
	CP_ChangeSpeedCtrl = CP(43, COM),
	CP_ChangeSpeedMessage = CP(44, COM),
	CP_ChangeSpeedRate = CP(45, COM),
	CP_ChangeSpeedResCtrl = CP(46, COM),
	CP_ChangeSpeedTxDelay = CP(47, TIMING),
	CP_Cr = CP(51, TIMING),
	CP_Cs = CP(52, TIMING),
	CP_InitializationSettings = CP(86, INIT),
	CP_J1850IFRCtrl = CP(90, BUS),
	CP_J1939AddressNegotiationRule = CP(92, COM),
	CP_J1939Name = CP(95, INIT),
	CP_J1939PreferredAddress = CP(98, INIT),
	CP_J1939TargetAddress = CP(101, COM),
	CP_K_L_LineInit = CP(104, BUS),
	CP_Loopback = CP(112, COM),
	CP_MessagePriority = CP(116, COM),
	CP_NetworkLine = CP(121, BUS),
	CP_P1Max = CP(124, TIMING),
	CP_P2Max = CP(126, TIMING),
	CP_P2Min = CP(127, TIMING),
	CP_P3Func = CP(129, TIMING),
	CP_P3Max = CP(130, TIMING),
	CP_P3Min = CP(131, TIMING),
	CP_P3Phys = CP(133, TIMING),
	CP_P4Max = CP(134, TIMING),
	CP_P4Min = CP(135, TIMING),
	CP_PhysReqTargetAddr = CP(139, COM),
	CP_RepeatReqCountApp = CP(150, ERRHDL),
	CP_RequestAddrMode = CP(152, COM),
	CP_SetPollResponse = CP(160, COM),
	CP_StMin = CP(162, TIMING),
	CP_StMinOverride = CP(163, TIMING),
	CP_StartMsgIndEnable = CP(164, COM),
	CP_SwCan_HighVoltage = CP(166, COM),
	CP_SyncJumpWidth = CP(167, BUS),
	CP_T1Max = CP(172, TIMING),
	CP_T2Max = CP(173, TIMING),
	CP_T3Max = CP(174, TIMING),
	CP_T4Max = CP(175, TIMING),
	CP_T5Max = CP(176, TIMING),
	CP_TIdle = CP(169, INIT),
	CP_TInil = CP(170, INIT),
	CP_TWup = CP(171, INIT),
	CP_TerminationType = CP(177, BUS),
	CP_TesterPresentHandling = CP(183, TESTER),
	CP_TesterSourceAddress = CP(189, COM),
	CP_TransmitIndEnable = CP(190, COM),
	CP_UartConfig = CP(191, BUS),
	CP_W1Max = CP(194, INIT),
	CP_W1Min = CP(195, INIT),
	CP_W2Max = CP(196, INIT),
	CP_W2Min = CP(197, INIT),
	CP_W3Max = CP(198, INIT),
	CP_W3Min = CP(199, INIT),
	CP_W4Max = CP(200, INIT),
	CP_W4Min = CP(201, INIT),
	CP_SwCanSuppressHighVoltage = CP(204, BUS),
};

enum kind {
	K_CAN = 1,
	K_ISO15765 = 2,
	K_KLINE = 4,
	K_VPW = 8,
	K_PWM = 0x10,
	K_UART = 0x20,
	K_KW = 0x40,
	K_ECHO = 0x80,
	K_SCI = 0x100,
	K_J1708 = 0x200,
	K_J1939 = 0x400,
	K_SERIAL = 0x800, /* messages pass through untouched, no init */
};
#define F_SW 0x1000
#define F_9141 0x2000
#define F_KW71 0x4000
#define F_KW8X 0x8000
#define F_KW309 0x10000
#define F_DS2 0x20000
#define K_ANYCAN (K_CAN | K_ISO15765)
#define K_BLOCK (K_KW | K_ECHO) /* 5 baud init, then blocks with a length byte */
#define K_ALL 0xFFF
#define SEND_RECEIVES (K_BLOCK | F_DS2) /* a new primitive ends the receive before it, so a send goes on receiving */

static const struct proto {
	uint32_t id;
	uint32_t kind;              /* kind | F_* */
	uint8_t pin_a, pin_b;       /* pin types */
	uint8_t bus, pdu;           /* D-PDU bus type and protocol ids */
	uint16_t pins;              /* fixed J1962 pins, 0 = set with J1962_PINS */
	uint32_t flags;             /* ConnectFlags allowed */
	uint16_t min, max;          /* message size */
} protos[] = {
	{ CAN, K_CAN, PIN_HI, PIN_LOW, 3, 6, 0x060E, CAN_29BIT_ID | CAN_ID_BOTH, 4, 12 },
	{ CAN_PS, K_CAN, PIN_HI, PIN_LOW, 3, 6, 0, CAN_29BIT_ID | CAN_ID_BOTH, 4, 12 },
	{ FT_CAN_PS, K_CAN, PIN_HI, PIN_LOW, 4, 6, 0, CAN_29BIT_ID | CAN_ID_BOTH, 4, 12 },
	{ SW_CAN_PS, K_CAN | F_SW, PIN_SINGLE, 0, 14, 6, 0, CAN_29BIT_ID | CAN_ID_BOTH, 4, 12 },
	{ ISO15765, K_ISO15765, PIN_HI, PIN_LOW, 3, 36, 0x060E, CAN_29BIT_ID | CAN_ID_BOTH, 4, 4100 },
	{ ISO15765_PS, K_ISO15765, PIN_HI, PIN_LOW, 3, 36, 0, CAN_29BIT_ID | CAN_ID_BOTH, 4, 4100 },
	{ FT_ISO15765_PS, K_ISO15765, PIN_HI, PIN_LOW, 4, 36, 0, CAN_29BIT_ID | CAN_ID_BOTH, 4, 4100 },
	{ SW_ISO15765_PS, K_ISO15765 | F_SW, PIN_SINGLE, 0, 14, 36, 0, CAN_29BIT_ID | CAN_ID_BOTH, 4, 4100 },
	{ ISO9141, K_KLINE | F_9141, PIN_K, PIN_L, 7, 37, 0x070F, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 1, 4127 },
	{ ISO9141_PS, K_KLINE | F_9141, PIN_K, PIN_L, 7, 37, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 1, 4127 },
	{ ISO14230, K_KLINE, PIN_K, PIN_L, 6, 35, 0x070F, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 1, 4127 },
	{ ISO14230_PS, K_KLINE, PIN_K, PIN_L, 6, 35, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 1, 4127 },
	{ J1850VPW, K_VPW, PIN_PLUS, 0, 12, 40, 0x0200, 0, 1, 4128 },
	{ J1850VPW_PS, K_VPW, PIN_PLUS, 0, 12, 40, 0, 0, 1, 4128 },
	{ J1850PWM, K_PWM, PIN_PLUS, PIN_MINUS, 11, 39, 0x020A, 0, 3, 10 },
	{ J1850PWM_PS, K_PWM, PIN_PLUS, PIN_MINUS, 11, 39, 0, 0, 3, 10 },
	{ GM_UART_PS, K_UART, PIN_SINGLE, 0, 16, 46, 0, 0, 1, 4128 },
	{ KW71_PS, K_KW | F_KW71, PIN_K, PIN_L, 8, 23, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 2, 256 },
	{ KW81_PS, K_KW | F_KW8X, PIN_K, PIN_L, 8, 24, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 2, 256 },
	{ KW82_PS, K_KW | F_KW8X, PIN_K, PIN_L, 8, 25, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 3, 257 },
	{ KW1281_PS, K_KW | F_KW71, PIN_K, PIN_L, 8, 21, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 2, 256 },
	{ KW309_PS, K_KW | F_KW309, PIN_K, PIN_L, 8, 22, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 3, 257 },
	{ UART_ECHO_BYTE_PS, K_ECHO | F_KW71, PIN_K, PIN_L, 8, 23, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 4, 256 },
	{ HONDA_DIAGH_PS, K_KLINE, PIN_SINGLE, 0, 8, 4, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 1, 255 },
	{ FIAT_PS, K_KLINE | F_9141, PIN_K, PIN_L, 7, 2, 0, ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY, 1, 4127 },
	{ SCI_A_ENGINE, K_SCI, PIN_TX, PIN_RX, 15, 41, 0x0607, 0, 1, 4128 },
	{ SCI_A_TRANS, K_SCI, PIN_TX, PIN_RX, 15, 41, 0x0E07, 0, 1, 4128 },
	{ SCI_B_ENGINE, K_SCI, PIN_TX, PIN_RX, 15, 41, 0x0C07, 0, 1, 4128 },
	{ SCI_B_TRANS, K_SCI, PIN_TX, PIN_RX, 15, 41, 0x090F, 0, 1, 4128 },
	{ J2610_PS, K_SCI, PIN_TX, PIN_RX, 15, 41, 0, 0, 1, 4128 },
	{ J1708_PS, K_J1708, PIN_PLUS, PIN_MINUS, 10, 33, 0, ISO9141_NO_CHECKSUM, 1, 4094 },
	{ J1939_PS, K_J1939, PIN_HI, PIN_LOW, 13, 34, 0, CAN_29BIT_ID, 5, 1790 },
	{ DS2_PS, K_SERIAL | F_DS2, PIN_K, PIN_L, 1, 1, 0, ISO9141_K_LINE_ONLY, 3, 255 },
	{ SDL_PS, K_SERIAL, PIN_SINGLE, 0, 17, 42, 0, 0, 2, 13 },
	{ SUBARU_PS, K_SERIAL, PIN_TX, PIN_RX, 18, 43, 0, 0, 1, 260 },
};

/* How a J2534 value becomes a ComParam value. */
enum conv { RAW, MS, HALF_MS, STMIN, UART, NONE };

#define BOX_DEFAULT 0xFFFFFFFF /* read from the MDI once the link is up */

static const struct cfg {
	uint32_t id;
	uint32_t kinds; /* kinds that have it; F_* = only on those variants */
	uint8_t conv;
	uint32_t cp, def;
} cfgs[] = {
	{ DATA_RATE, K_ALL, RAW, CP_Baudrate, 0 },
	{ LOOPBACK, K_ALL, RAW, CP_Loopback, 0 },
	{ NODE_ADDRESS, K_PWM, RAW, CP_TesterSourceAddress, 0xFF },
	{ NETWORK_LINE, K_PWM, RAW, CP_NetworkLine, 0 },
	{ P1_MAX, K_KLINE, HALF_MS, CP_P1Max, 40 },
	{ P3_MIN, K_KLINE, HALF_MS, CP_P3Min, 110 },
	{ P3_MAX, K_KLINE | F_9141, NONE, 0, 0 }, /* accepted without effect, the MDI has it only on KW81 / KW82 */
	{ P4_MIN, K_KLINE, HALF_MS, CP_P4Min, 10 },
	{ W0, K_KLINE | F_9141, MS, CP_TIdle, 300 },
	{ W1, K_KLINE, MS, CP_W1Max, 300 },
	{ W2, K_KLINE, MS, CP_W2Max, 20 },
	{ W3, K_KLINE, MS, CP_W3Max, 20 },
	{ W4, K_KLINE, MS, CP_W4Min, 25 },
	{ W5, K_KLINE, MS, CP_TIdle, 300 },
	{ TIDLE, K_KLINE, MS, CP_TIdle, 300 },
	{ TINIL, K_KLINE, MS, CP_TInil, 25 },
	{ TWUP, K_KLINE, MS, CP_TWup, 50 },
	{ PARITY, K_KLINE, UART, CP_UartConfig, 0 },
	{ DATA_BITS, K_KLINE, UART, CP_UartConfig, 0 },
	{ FIVE_BAUD_MOD, K_KLINE, RAW, CP_5BaudMode, 0 },
	{ FIVE_BAUD_MOD, K_KW, RAW, CP_5BaudMode, 1 },
	{ P1_MAX, K_KW, HALF_MS, CP_P1Max, BOX_DEFAULT },
	{ P3_MIN, K_KW, HALF_MS, CP_P3Min, BOX_DEFAULT },
	{ P3_MAX, K_KW | F_KW8X, HALF_MS, CP_P3Max, BOX_DEFAULT },
	{ P4_MIN, K_KW, HALF_MS, CP_P4Min, BOX_DEFAULT },
	{ P4_MAX, K_KW | F_KW8X, HALF_MS, CP_P4Max, BOX_DEFAULT },
	{ P4_MAX, K_KW | F_KW71, NONE, 0, 0 }, /* the MDI has its own limit for the ECU's complement */
	{ P4_MAX, K_KW | F_KW309, HALF_MS, CP_P4Max, BOX_DEFAULT },
	{ W0, K_KW | F_KW71, MS, CP_TIdle, 300 },
	{ W0, K_KW | F_KW309, MS, CP_TIdle, 300 },
	{ W0, K_KW | F_KW8X, MS, CP_TIdle, 2100 },
	{ W1, K_KW, MS, CP_W1Max, BOX_DEFAULT },
	{ W2, K_KW, MS, CP_W2Max, BOX_DEFAULT },
	{ W3, K_KW, MS, CP_W3Max, BOX_DEFAULT },
	{ W4, K_KW, MS, CP_W4Min, 25 },
	{ UEB_T0_MIN, K_ECHO, MS, CP_TIdle, 10 },
	{ UEB_T1_MAX, K_ECHO, MS, CP_W1Max, 400 },
	{ UEB_T2_MAX, K_ECHO, MS, CP_W2Max, 200 },
	{ UEB_T3_MAX, K_ECHO, MS, CP_W3Max, 200 },
	{ UEB_T4_MIN, K_ECHO, MS, CP_W4Min, 1 },
	{ UEB_T5_MAX, K_ECHO, NONE, 0, 100 }, /* accepted without effect, the MDI has its own limits */
	{ UEB_T6_MAX, K_ECHO, NONE, 0, 50 },
	{ UEB_T7_MIN, K_ECHO, HALF_MS, CP_P4Min, 1 },
	{ UEB_T7_MAX, K_ECHO, HALF_MS, CP_P1Max, 40 },
	{ UEB_T9_MIN, K_ECHO, HALF_MS, CP_P3Min, 110 },
	{ T1_MAX, K_SCI, MS, CP_T1Max, 20 },
	{ T2_MAX, K_SCI, MS, CP_T2Max, 100 },
	{ T3_MAX, K_SCI, MS, CP_T3Max, 50 },
	{ T4_MAX, K_SCI, MS, CP_T4Max, 20 },
	{ T5_MAX, K_SCI, MS, CP_T5Max, 100 },
	{ P3_MIN, K_SERIAL, HALF_MS, CP_P3Min, BOX_DEFAULT },
	{ P4_MIN, K_SERIAL, HALF_MS, CP_P4Min, BOX_DEFAULT },
	{ BIT_SAMPLE_POINT, K_ANYCAN | K_J1939, RAW, CP_BitSamplePoint, 80 },
	{ SYNC_JUMP_WIDTH, K_ANYCAN | K_J1939, RAW, CP_SyncJumpWidth, 15 },
	{ ISO15765_BS, K_ISO15765, RAW, CP_BlockSize, 0 },
	{ ISO15765_STMIN, K_ISO15765, STMIN, CP_StMin, 0 },
	{ BS_TX, K_ISO15765, RAW, CP_BlockSizeOverride, 0xFFFF },
	{ STMIN_TX, K_ISO15765, STMIN, CP_StMinOverride, 0xFFFF },
	{ ISO15765_WFT_MAX, K_ISO15765, RAW, CP_CanMaxNumWaitFrames, 0 },
	{ CAN_MIXED_FORMAT, K_ISO15765, RAW, CP_CanMixedFormat, 0 },
	{ J1962_PINS, K_ALL, NONE, 0, 0 },
	{ SW_CAN_HS_DATA_RATE, K_ANYCAN | F_SW, NONE, 0, 83333 },
	{ SW_CAN_SPEEDCHANGE_ENABLE, K_ANYCAN | F_SW, NONE, 0, 0 },
	{ SW_CAN_RES_SWITCH, K_ANYCAN | F_SW, NONE, 0, 0 },
	{ HS_CAN_TERMINATION, K_ANYCAN | K_J1939, RAW, CP_TerminationType, 0 },
};
#define NCFG (sizeof cfgs / sizeof *cfgs)

/* ---- state ---- */

struct rxmsg {
	struct rxmsg *next;
	uint32_t proto, status, ts, size, edi;
	uint8_t data[];
};

struct filter {
	uint32_t id, type, n, flags;
	uint8_t mask[12], pat[12], fc[12];
};

struct chan {
	int used, up, started; /* up = link connected, started = K-line communication running */
	const struct proto *p;
	uint32_t flags, pins, link;
	uint32_t val[NCFG];
	struct rxmsg *head, *tail;
	unsigned n;
	int overflow;
	struct filter f[NFILT];
	uint32_t per[NPER]; /* primitive tokens */
	uint8_t funct[NFUNCT];
	unsigned nfunct;

	uint32_t init_token; /* STARTCOMM whose result is the init response */
	uint8_t init[256];
	uint32_t init_n, init_ts;

	uint32_t slow;   /* SW-CAN normal speed */
	int fast;        /* SW-CAN is at SW_CAN_HS_DATA_RATE */
	enum { ANY, HIGH, NORMAL } expect; /* where the next speed change leads */
	uint8_t trig[12]; /* message the MDI changes speed on */
	uint32_t trig_n;

	int claimed; /* J1939: addr is ours */
	uint8_t addr, name[8];
};

struct wait {
	struct wait *next;
	uint32_t token, err;
	int done;
};

static struct {
	int cmd, ev; /* sockets */
	uint32_t token, ev_token;
	pthread_t rx;
	_Atomic int running, dead;
	pthread_mutex_t mu;   /* everything below except wire/life/err */
	pthread_cond_t cv;
	pthread_mutex_t wire; /* command socket, recursive */
	pthread_mutex_t life; /* open/close/connect/disconnect */
	uint32_t next_id, next_token, next_link;
	struct wait *waits;
	struct chan ch[NCHAN];
	char fw[32];
	uint32_t vpp_pin;
	pthread_mutex_t errmu;
	char err[80], why[80];
	int debug;
} g = {
	.cmd = -1,
	.ev = -1,
	.vpp_pin = NO_LINK,
	.mu = PTHREAD_MUTEX_INITIALIZER,
	.life = PTHREAD_MUTEX_INITIALIZER,
	.errmu = PTHREAD_MUTEX_INITIALIZER,
};

/* ---- helpers ---- */

#ifdef __APPLE__ /* no CLOCK_MONOTONIC condvars */
#define CV_CLOCK CLOCK_REALTIME
#else
#define CV_CLOCK CLOCK_MONOTONIC
#endif

__attribute__((constructor)) static void init_sync(void)
{
	pthread_condattr_t a;
	pthread_condattr_init(&a);
#ifndef __APPLE__
	pthread_condattr_setclock(&a, CV_CLOCK);
#endif
	pthread_cond_init(&g.cv, &a);
	pthread_mutexattr_t m;
	pthread_mutexattr_init(&m);
	pthread_mutexattr_settype(&m, PTHREAD_MUTEX_RECURSIVE);
	pthread_mutex_init(&g.wire, &m);
	g.debug = getenv("MDI_DEBUG") != NULL;
}

static uint64_t now_ms(void)
{
	struct timespec t;
	clock_gettime(CV_CLOCK, &t);
	return (uint64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static struct timespec at_ms(uint64_t ms)
{
	return (struct timespec){ .tv_sec = ms / 1000, .tv_nsec = ms % 1000 * 1000000 };
}

static int32_t fail(int32_t code, const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	pthread_mutex_lock(&g.errmu);
	vsnprintf(g.err, sizeof g.err, fmt, ap);
	pthread_mutex_unlock(&g.errmu);
	va_end(ap);
	return code;
}

static void debug(const char *fmt, ...)
{
	if (!g.debug)
		return;
	va_list ap;
	va_start(ap, fmt);
	fputs("mdi: ", stderr);
	vfprintf(stderr, fmt, ap);
	fputc('\n', stderr);
	va_end(ap);
}

static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static uint32_t get32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }

/* Outgoing record. The largest is a response table with every flow control filter in it. */
struct out {
	size_t n;
	uint8_t d[20000];
};

static void o_begin(struct out *o, uint32_t op)
{
	put32(o->d + 4, op);
	o->n = 8;
}
static void o_bytes(struct out *o, const void *p, size_t n)
{
	if (n)
		memcpy(o->d + o->n, p, n);
	o->n += n;
}
static void o8(struct out *o, uint8_t v) { o->d[o->n++] = v; }
static void o32(struct out *o, uint32_t v)
{
	put32(o->d + o->n, v);
	o->n += 4;
}
static void o_blob(struct out *o, const void *p, size_t n)
{
	o32(o, n);
	o_bytes(o, p, n);
}
static void o_str(struct out *o, const char *s) { o_blob(o, s, strlen(s)); }
#define o_words(o, ...) \
	do { \
		const uint32_t w_[] = { __VA_ARGS__ }; \
		for (size_t i_ = 0; i_ < sizeof w_ / sizeof *w_; i_++) \
			o32(o, w_[i_]); \
	} while (0)

/* Incoming body. A read past the end gives zeros and sets bad. */
struct in {
	const uint8_t *p;
	size_t n;
	int bad;
};

static const uint8_t *i_bytes(struct in *i, size_t n)
{
	if (n > i->n) {
		i->bad = 1;
		i->n = 0;
		return NULL;
	}
	const uint8_t *p = i->p;
	i->p += n;
	i->n -= n;
	return p;
}
static uint32_t i32(struct in *i)
{
	const uint8_t *p = i_bytes(i, 4);
	return p ? get32(p) : 0;
}
static uint8_t i8(struct in *i)
{
	const uint8_t *p = i_bytes(i, 1);
	return p ? *p : 0;
}

/* ---- sockets ---- */

static int tcp_open(const char *addr, int port)
{
	struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(port) };
	if (inet_pton(AF_INET, addr, &sa.sin_addr) != 1) {
		errno = EINVAL;
		return -1;
	}
	int fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0)
		return -1;
	fcntl(fd, F_SETFD, FD_CLOEXEC);
	fcntl(fd, F_SETFL, O_NONBLOCK);
	int one = 1;
	setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
#ifdef __linux__
	/* The USB link drops a packet now and then; the stock 200 ms before a resend is too long for diagnostics. */
	int rto_us = 10000;
	setsockopt(fd, IPPROTO_TCP, TCP_RTO_MIN_US, &rto_us, sizeof rto_us);
#endif
#ifdef SO_NOSIGPIPE
	setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
	int err = connect(fd, (struct sockaddr *)&sa, sizeof sa) ? errno : 0;
	if (err == EINPROGRESS) {
		struct pollfd p = { .fd = fd, .events = POLLOUT };
		socklen_t l = sizeof err;
		if (poll(&p, 1, CONNECT_MS) != 1)
			err = ETIMEDOUT;
		else
			getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &l);
	}
	if (err) {
		close(fd);
		errno = err;
		return -1;
	}
	return fd;
}

static int sock_write(int fd, const uint8_t *p, size_t n)
{
#ifdef MSG_NOSIGNAL
	const int flags = MSG_NOSIGNAL;
#else
	const int flags = 0;
#endif
	while (n) {
		ssize_t k = send(fd, p, n, flags);
		if (k < 0) {
			struct pollfd w = { .fd = fd, .events = POLLOUT };
			if (errno == EINTR || (errno == EAGAIN && poll(&w, 1, REPLY_MS) == 1))
				continue;
			return -1;
		}
		p += k;
		n -= k;
	}
	return 0;
}

/* 1 = filled, 0 = nothing arrived before the deadline, -1 = lost (also mid-read). */
static int sock_read(int fd, uint8_t *p, size_t n, uint64_t deadline)
{
	size_t have = 0;
	while (have < n) {
		ssize_t k = recv(fd, p + have, n - have, 0);
		if (k > 0) {
			have += k;
			continue;
		}
		if (!k) {
			errno = ECONNRESET;
			return -1;
		}
		if (errno == EINTR)
			continue;
		if (errno != EAGAIN)
			return -1;
		uint64_t now = now_ms();
		struct pollfd w = { .fd = fd, .events = POLLIN };
		if (now >= deadline || poll(&w, 1, deadline - now) == 0) {
			if (!have)
				return 0;
			errno = ETIMEDOUT;
			return -1;
		}
	}
	return 1;
}

/* Reads one record; *body is malloced. Same return values as sock_read. */
static int record_read(int fd, uint32_t *op, uint8_t **body, size_t *n, uint64_t deadline)
{
	uint8_t h[8];
	int r = sock_read(fd, h, sizeof h, deadline);
	if (r <= 0)
		return r;
	uint32_t len = get32(h);
	if (len < 8 || len > MAX_RECORD) {
		errno = EPROTO;
		return -1;
	}
	*op = get32(h + 4);
	*n = len - 8;
	if (!(*body = malloc(*n + 1)))
		return -1;
	if (*n && sock_read(fd, *body, *n, now_ms() + REPLY_MS) != 1) {
		free(*body);
		return -1;
	}
	return 1;
}

/* Sends a record and reads its reply. The body is malloced, NULL on failure. */
static uint8_t *exchange(int fd, struct out *o, size_t *n)
{
	put32(o->d, o->n);
	uint32_t op = 0, want = get32(o->d + 4) + 1;
	if (want == OP_INVENTORY + 1)
		want = OP_INVENTORY_REPLY;
	uint8_t *body = NULL;
	if (sock_write(fd, o->d, o->n))
		return NULL;
	int r = record_read(fd, &op, &body, n, now_ms() + REPLY_MS);
	if (r <= 0) {
		if (!r)
			errno = ETIMEDOUT;
		return NULL;
	}
	if (op != want || *n < 4) {
		free(body);
		errno = EPROTO;
		return NULL;
	}
	return body;
}

/* ---- PDU server ---- */

static void lost(const char *why)
{
	pthread_mutex_lock(&g.mu);
	if (!g.dead) {
		snprintf(g.why, sizeof g.why, "%s", why);
		g.dead = 1;
	}
	pthread_cond_broadcast(&g.cv);
	pthread_mutex_unlock(&g.mu);
}

static int32_t pdu_rc(const char *what, uint32_t st)
{
	int32_t rc = ERR_FAILED;
	switch (st) {
	case 0: return STATUS_NOERROR;
	case 0x11: rc = ERR_DEVICE_NOT_CONNECTED; break;
	case 0x30: rc = ERR_CHANNEL_IN_USE; break;
	case 0x32:
	case 0x62:
	case 0x63:
	case 0x80:
	case 0x81: rc = ERR_NOT_SUPPORTED; break;
	case 0x40:
	case 0x41:
	case 0x60: rc = ERR_INVALID_CHANNEL_ID; break;
	case 0x50: rc = ERR_NOT_SUPPORTED; break;
	case 0x70: rc = ERR_BUFFER_FULL; break;
	}
	return fail(rc, "%s: PDU error 0x%X", what, st);
}

/* Request on the command socket. st gets the PDU status; reply (optional) what follows it, malloced. */
static int32_t rpc(struct out *o, uint32_t *st, uint8_t **reply, size_t *rn)
{
	if (g.dead || g.cmd < 0)
		return fail(ERR_DEVICE_NOT_CONNECTED, "MDI lost: %s", g.dead ? g.why : "not open");
	size_t n = 0;
	pthread_mutex_lock(&g.wire);
	uint8_t *b = exchange(g.cmd, o, &n);
	int e = errno;
	pthread_mutex_unlock(&g.wire);
	if (!b) {
		lost(strerror(e));
		return fail(ERR_DEVICE_NOT_CONNECTED, "MDI lost: %s", strerror(e));
	}
	*st = get32(b);
	if (reply) {
		*reply = b;
		*rn = n;
	} else
		free(b);
	return STATUS_NOERROR;
}

static int32_t rpc_ok(struct out *o, const char *what)
{
	uint32_t st;
	int32_t rc = rpc(o, &st, NULL, NULL);
	return rc ? rc : pdu_rc(what, st);
}

static int32_t link_op(uint32_t op, uint32_t link, const char *what)
{
	struct out o;
	o_begin(&o, op);
	o32(&o, link);
	return rpc_ok(&o, what);
}

static int32_t set_param(const struct chan *c, uint32_t cp, uint32_t v)
{
	struct out o;
	o_begin(&o, OP_SET_PARAM);
	o_words(&o, c->link, T_UNUM32, IT_PARAM);
	o8(&o, 1);
	o_words(&o, IT_PARAM, cp & 0xFFF, T_UNUM32, cp >> 12);
	o8(&o, 1);
	o32(&o, v);
	char what[32];
	snprintf(what, sizeof what, "ComParam %u = %u", cp & 0xFFF, v);
	int32_t rc = rpc_ok(&o, what);
	if (rc)
		debug("%s refused", what);
	return rc;
}

/* A byte field always travels at its full size, max. */
static int32_t set_param_bytes(const struct chan *c, uint32_t cp, const uint8_t *d, uint32_t n, uint32_t max)
{
	uint8_t pad[12] = { 0 };
	memcpy(pad, d, n);
	struct out o;
	o_begin(&o, OP_SET_PARAM);
	o_words(&o, c->link, T_BYTES, IT_PARAM);
	o8(&o, 1);
	o_words(&o, IT_PARAM, cp & 0xFFF, T_BYTES, cp >> 12);
	o8(&o, 1);
	o_words(&o, max, n);
	o_bytes(&o, pad, max);
	return rpc_ok(&o, "byte field ComParam");
}

static int32_t get_param(const struct chan *c, uint32_t cp, uint32_t *v)
{
	struct out o;
	uint32_t st;
	uint8_t *b;
	size_t n;
	o_begin(&o, OP_GET_PARAM);
	o_words(&o, c->link, cp & 0xFFF);
	int32_t rc = rpc(&o, &st, &b, &n);
	if (rc)
		return rc;
	/* status, u8, then what set_param sends after the link: 26 bytes before the value */
	struct in i = { b, n, 0 };
	i_bytes(&i, 5 + 26);
	uint32_t got = i32(&i);
	free(b);
	if (st)
		return pdu_rc("read ComParam", st);
	if (i.bad)
		return fail(ERR_FAILED, "ComParam %u: reply cut short", cp & 0xFFF);
	*v = got;
	return STATUS_NOERROR;
}

static uint32_t new_token(void)
{
	pthread_mutex_lock(&g.mu);
	uint32_t t = g.next_token++;
	pthread_mutex_unlock(&g.mu);
	return t;
}

struct prim {
	uint32_t type, time;
	int32_t send, recv;
	int temp;
	uint8_t flags[4];
	int nflags;
	const uint8_t *data;
	uint32_t n;
};

static int32_t start_prim(const struct chan *c, uint32_t token, const struct prim *p)
{
	struct out o;
	o_begin(&o, OP_START);
	o_words(&o, c->link, token, p->type);
	o_blob(&o, p->data, p->n);
	o8(&o, 1);
	o_words(&o, p->time, p->send, p->recv, p->temp);
	o_blob(&o, p->flags, p->nflags);
	o32(&o, p->recv != 0);
	if (p->recv) /* any response, tagged */
		o_words(&o, 0, ACCEPT_ID, 0, 0);
	return rpc_ok(&o, "start primitive");
}

static void wait_add(struct wait *w)
{
	pthread_mutex_lock(&g.mu);
	w->token = g.next_token++;
	w->next = g.waits;
	g.waits = w;
	pthread_mutex_unlock(&g.mu);
}

/* Waits for the primitive to end and unregisters it. */
static int32_t wait_end(struct wait *w, uint64_t deadline)
{
	struct timespec dl = at_ms(deadline);
	pthread_mutex_lock(&g.mu);
	while (!w->done && !g.dead)
		if (pthread_cond_timedwait(&g.cv, &g.mu, &dl) == ETIMEDOUT)
			break;
	for (struct wait **p = &g.waits; *p; p = &(*p)->next)
		if (*p == w) {
			*p = w->next;
			break;
		}
	int32_t rc = w->err ? fail(ERR_FAILED, "bus error 0x%X", w->err)
		: w->done   ? STATUS_NOERROR
		: g.dead    ? fail(ERR_DEVICE_NOT_CONNECTED, "MDI lost: %s", g.why)
			    : fail(ERR_TIMEOUT, "timed out");
	pthread_mutex_unlock(&g.mu);
	return rc;
}

static int32_t cancel(const struct chan *c, uint32_t token)
{
	struct out o;
	o_begin(&o, OP_CANCEL);
	o_words(&o, c->link, token);
	return rpc_ok(&o, "cancel");
}

static int32_t run_prim(const struct chan *c, const struct prim *p, uint32_t ms)
{
	struct wait w = { 0 };
	wait_add(&w);
	int32_t rc = start_prim(c, w.token, p);
	int32_t end = wait_end(&w, now_ms() + (rc ? 0 : ms));
	if (!rc && end == ERR_TIMEOUT)
		cancel(c, w.token);
	return rc ? rc : end;
}

/* Makes the parameters set since the last call take effect. */
static int32_t commit(const struct chan *c, int wait)
{
	struct prim p = { .type = PRIM_UPDATE };
	return wait ? run_prim(c, &p, 2000) : start_prim(c, new_token(), &p);
}

/* ---- parameters ---- */

static int has_cfg(const struct proto *p, const struct cfg *f)
{
	uint32_t only = f->kinds & ~K_ALL;
	return f->kinds & p->kind & K_ALL && (p->kind & only) == only &&
	       !(f->id == HS_CAN_TERMINATION && p->kind & F_SW);
}

static int cfg_index(const struct chan *c, uint32_t id)
{
	for (unsigned i = 0; i < NCFG; i++)
		if (cfgs[i].id == id && has_cfg(c->p, &cfgs[i]))
			return i;
	return -1;
}

/* Value of a parameter the caller knows the channel has. */
static uint32_t *cfg(struct chan *c, uint32_t id) { return &c->val[cfg_index(c, id)]; }

static uint32_t cp_value(struct chan *c, int i)
{
	uint32_t v = c->val[i];
	switch (cfgs[i].conv) {
	case MS: return v * 1000;
	case HALF_MS:
		if (!v && cfgs[i].cp == CP_P4Min && c->p->kind & F_KW71)
			v = 1; /* at 0 the MDI loses the end byte of a block and then never sends */
		return v * 500;
	case STMIN: return cfgs[i].id == ISO15765_STMIN || v == 0xFFFF ? v : v >= 0xF1 && v <= 0xF9 ? (v - 0xF0) * 100 : v * 1000;
	case UART: return (*cfg(c, DATA_BITS) ? 0 : 6) + *cfg(c, PARITY); /* 7N1 7O1 7E1 ... 8N1 8O1 8E1 */
	}
	return v;
}

static int cfg_valid(uint32_t id, uint32_t v)
{
	switch (id) {
	case DATA_RATE: return v > 0;
	case LOOPBACK:
	case SW_CAN_SPEEDCHANGE_ENABLE:
	case HS_CAN_TERMINATION:
	case DATA_BITS: return v <= 1;
	case PARITY:
	case CAN_MIXED_FORMAT:
	case SW_CAN_RES_SWITCH: return v <= 2;
	case FIVE_BAUD_MOD: return v <= 3;
	case NODE_ADDRESS:
	case ISO15765_BS:
	case ISO15765_STMIN: return v <= 0xFF;
	case BIT_SAMPLE_POINT:
	case SYNC_JUMP_WIDTH: return v <= 100;
	}
	return v <= 0xFFFF || id == SW_CAN_HS_DATA_RATE;
}

/* Parameters J2534 fixes by protocol. */
static int32_t set_protocol_params(struct chan *c)
{
	uint32_t kv[24][2], n = 0;
#define P(cp, v) (kv[n][0] = (cp), kv[n++][1] = (v))
	int kind = c->p->kind & K_ALL, sw = c->p->kind & F_SW;
	P(CP_RepeatReqCountApp, 0);
	if (kind & K_ANYCAN) {
		P(CP_CanFillerByteHandling, 0);
		P(CP_CanFillerByte, 0);
		P(CP_CanFuncReqFormat, sw && kind == K_CAN ? (c->flags & CAN_ID_BOTH ? 0x80 : 0x20) : c->flags & CAN_29BIT_ID ? 2 : 0);
		P(CP_P3Func, 0);
		P(CP_P3Phys, 0);
	}
	if (kind == K_ISO15765) {
		P(CP_TransmitIndEnable, 1);
		P(CP_StartMsgIndEnable, 1);
		P(CP_Cs, 0);
	}
	if (sw) {
		P(CP_ChangeSpeedRate, *cfg(c, SW_CAN_HS_DATA_RATE));
		P(CP_TerminationType, 0);
	}
	if (kind == K_KLINE) {
		P(CP_TesterPresentHandling, 0);
		P(CP_StartMsgIndEnable, 1);
		P(CP_RequestAddrMode, 1);
		P(CP_W4Max, 50000);
		if (!(c->p->kind & F_9141)) {
			P(CP_K_L_LineInit, !!(c->flags & ISO9141_K_LINE_ONLY));
			P(CP_P2Max, 2000000);
		}
	}
	if (kind == K_VPW)
		P(CP_J1850IFRCtrl, 0);
	if (kind == K_PWM) {
		P(CP_J1850IFRCtrl, 1);
		P(CP_TerminationType, 0);
	}
	if (kind == K_UART)
		P(CP_BecomeMaster, 0);
	if (kind & K_BLOCK) {
		P(CP_K_L_LineInit, c->flags & ISO9141_K_LINE_ONLY || !(c->pins & 0xFF));
		P(CP_W1Min, c->p->kind & F_KW309 ? 25000 : 60000);
		P(CP_W2Min, 0); /* the MDI's own minimums can be above a caller's W2 / W3 */
		P(CP_W3Min, 0);
	}
	if (kind == K_ECHO)
		P(CP_5BaudMode, 1);
	if (c->p->kind & (F_KW71 | F_KW309) || kind == K_SERIAL)
		P(CP_TesterPresentHandling, 0);
	if (kind == K_J1939) /* 1 = claim the address and defend it, 7 = send without one */
		P(CP_J1939AddressNegotiationRule, c->claimed ? 1 : 7);
	if (c->p->kind & F_KW8X) {
		P(CP_P2Min, c->p->id == KW82_PS ? 8000 : 5000);
		P(CP_P2Max, 300000);
	}
#undef P
	for (uint32_t i = 0; i < n; i++) {
		int32_t rc = set_param(c, kv[i][0], kv[i][1]);
		if (rc && rc != ERR_NOT_SUPPORTED)
			return rc;
	}
	if (c->claimed) {
		int32_t rc = set_param_bytes(c, CP_J1939Name, c->name, sizeof c->name, 12);
		if (!rc)
			rc = set_param_bytes(c, CP_J1939PreferredAddress, &c->addr, 1, 12);
		if (rc)
			return rc;
	}
	for (unsigned i = 0; i < NCFG; i++)
		if (has_cfg(c->p, &cfgs[i]) && cfgs[i].conv != NONE) {
			int32_t rc;
			if (kind & K_BLOCK && cfgs[i].id == DATA_RATE)
				continue; /* measured from the ECU's sync byte */
			if (c->val[i] == BOX_DEFAULT) {
				uint32_t v;
				if (!(rc = get_param(c, cfgs[i].cp, &v))) {
					pthread_mutex_lock(&g.mu);
					c->val[i] = v / (cfgs[i].conv == HALF_MS ? 500 : 1000);
					pthread_mutex_unlock(&g.mu);
				}
			} else
				rc = set_param(c, cfgs[i].cp, cp_value(c, i));
			if (rc && (rc != ERR_NOT_SUPPORTED || cfgs[i].id == DATA_RATE))
				return rc;
		}
	return STATUS_NOERROR;
}

/* ---- SW-CAN speed ---- */

/* Load resistor, turnaround delay and the rate the next automatic change goes to. */
static int32_t sw_speed_params(struct chan *c)
{
	uint32_t res = *cfg(c, SW_CAN_RES_SWITCH);
	int fast = c->fast;
	int32_t rc = set_param(c, CP_ChangeSpeedTxDelay, fast ? 1000 : 50);
	if (!rc)
		rc = set_param(c, CP_ChangeSpeedRate, fast ? c->slow : *cfg(c, SW_CAN_HS_DATA_RATE));
	if (!rc)
		rc = set_param(c, CP_ChangeSpeedResCtrl, res == 2 ? (fast ? 1 : 2) : 0);
	if (!rc)
		rc = set_param(c, CP_TerminationType, res == 1 || (res == 2 && fast) ? 4 : 0);
	return rc;
}

static int32_t sw_set_speed(struct chan *c, int fast)
{
	if (c->fast == fast)
		return STATUS_NOERROR;
	uint32_t baud = fast ? *cfg(c, SW_CAN_HS_DATA_RATE) : c->slow;
	int32_t rc = set_param(c, CP_Baudrate, baud);
	if (rc)
		return rc;
	pthread_mutex_lock(&g.mu);
	c->fast = fast;
	c->expect = fast ? HIGH : NORMAL;
	*cfg(c, DATA_RATE) = baud;
	pthread_mutex_unlock(&g.mu);
	rc = sw_speed_params(c);
	return rc ? rc : commit(c, 1);
}

/* The MDI changes speed by itself when it sees the first n bytes of trig. n = 0 stops that. */
static int32_t sw_arm(struct chan *c, const uint8_t *trig, uint32_t n, int expect)
{
	pthread_mutex_lock(&g.mu);
	memcpy(c->trig, trig, n);
	c->trig_n = n;
	c->expect = expect;
	pthread_mutex_unlock(&g.mu);
	int32_t rc = n ? set_param_bytes(c, CP_ChangeSpeedMessage, trig, n, sizeof c->trig) : STATUS_NOERROR;
	return rc ? rc : set_param(c, CP_ChangeSpeedCtrl, n != 0);
}

/* Offset of the service byte: extended address on the functional id, then the PCI byte on raw CAN. */
static uint32_t sw_service(const struct chan *c, const uint8_t *d, uint32_t n)
{
	return 4 + (n >= 4 && be32(d) == 0x101) + ((c->p->kind & K_ALL) == K_CAN);
}

/* $A5 $02 (get ready) leads to a change on the same message with $A5 $03. */
static uint32_t sw_high_trigger(const struct chan *c, const uint8_t *d, uint32_t n, uint8_t *trig)
{
	uint32_t at = sw_service(c, d, n);
	if (n < at + 2 || d[at] != 0xA5 || d[at + 1] != 2)
		return 0;
	memcpy(trig, d, at + 1);
	trig[at + 1] = 3;
	return at + 2;
}

/* $20 (return to normal mode) leads back. */
static uint32_t sw_normal_trigger(const struct chan *c, const uint8_t *d, uint32_t n, uint8_t *trig)
{
	uint32_t at = sw_service(c, d, n);
	if (n <= at || d[at] != 0x20)
		return 0;
	memcpy(trig, d, at + 1);
	return at + 1;
}

/*
 * After a change the MDI made by itself. At high speed it is armed right away
 * for the $20 that ends it, because it has to switch on that very message.
 */
static void sw_changed(struct chan *c)
{
	uint8_t t[12];
	uint32_t n = c->fast ? c->trig_n : 0;
	memcpy(t, c->trig, sizeof t);
	if (n) {
		n--;
		t[n - 1] = 0x20;
		if ((c->p->kind & K_ALL) == K_CAN)
			t[n - 2] = 1;
	}
	if (!sw_speed_params(c) && !sw_arm(c, t, n, n ? NORMAL : ANY))
		commit(c, 0);
}

/* ---- filters ---- */

static void o_urid_param(struct out *o, uint32_t cp, uint32_t v)
{
	o_words(o, T_UNUM32, IT_PARAM, cp & 0xFFF, T_UNUM32, cp >> 12);
	o8(o, 1);
	o32(o, v);
}

static void o_filter(struct out *o, const struct filter *f, uint32_t id, const uint8_t *mask, const uint8_t *pat)
{
	o_words(o, f->type, id, f->n);
	o_bytes(o, mask, 12);
	o_bytes(o, pat, 12);
}

/* Loads the channel's filters. A link with an empty response table receives nothing. */
static int32_t load_filters(struct chan *c)
{
	struct out o;
	uint32_t npass = 0, nflow = 0, extra = 0;
	for (int i = 0; i < NFILT; i++) {
		nflow += c->f[i].id && c->f[i].type == FLOW_CONTROL_FILTER;
		npass += c->f[i].id && c->f[i].type != FLOW_CONTROL_FILTER;
	}

	o_begin(&o, OP_IOCTL);
	o_words(&o, c->link, IO_CLEAR_FILTER);
	o8(&o, 0);
	int32_t rc = rpc_ok(&o, "clear filters");
	if (rc)
		return rc;

	if (npass) {
		o_begin(&o, OP_IOCTL);
		o_words(&o, c->link, IO_START_FILTER);
		o8(&o, 1);
		o_words(&o, IT_FILTER, IT_FILTER, IT_FILTER);
		o8(&o, 1);
		size_t count = o.n;
		o32(&o, 0);
		for (int i = 0; i < NFILT; i++) {
			const struct filter *f = &c->f[i];
			if (!f->id || f->type == FLOW_CONTROL_FILTER)
				continue;
			uint8_t mask[12], pat[12];
			if (c->p->kind & K_J1939) { /* the MDI's messages look different, see j1939_message */
				static const struct filter all = { .type = PASS_FILTER, .n = 1 };
				o_filter(&o, &all, f->id, all.mask, all.pat);
				continue;
			}
			memcpy(mask, f->mask, 12);
			memcpy(pat, f->pat, 12);
			/* PWM: a filter that leaves the target byte open means "addressed to me" */
			if (c->p->kind & K_PWM && !mask[1] && (mask[0] || mask[2] || c->nfunct)) {
				mask[1] = 0xFF;
				pat[1] = *cfg(c, NODE_ADDRESS);
				for (unsigned k = 0; k < c->nfunct && npass + extra < NFILT * 4; k++, extra++) {
					uint8_t fp[12];
					memcpy(fp, pat, 12);
					fp[1] = c->funct[k];
					o_filter(&o, f, f->id + (k + 1) * 0x10000, mask, fp);
				}
			}
			o_filter(&o, f, f->id, mask, pat);
		}
		put32(o.d + count, npass + extra);
		if ((rc = rpc_ok(&o, "start filters")))
			return rc;
	}

	int any = npass && !((c->p->kind & K_ISO15765) && *cfg(c, CAN_MIXED_FORMAT));
	o_begin(&o, OP_SET_RESPONSES);
	o_words(&o, c->link, IT_RESPONSES, IT_RESPONSES, nflow + any);
	for (int i = 0; i < NFILT; i++) {
		const struct filter *f = &c->f[i];
		if (!f->id || f->type != FLOW_CONTROL_FILTER)
			continue;
		int ext = f->flags & ISO15765_ADDR_TYPE;
		uint32_t fmt = 5 | (ext ? 8 : 0) | (f->flags & CAN_29BIT_ID ? 2 : 0) | (f->flags & ISO15765_FRAME_PAD ? 0x30 : 0);
		o_words(&o, 0, 6);
		o_urid_param(&o, CP_CanRespId, be32(f->pat));
		o_urid_param(&o, CP_CanRespFormat, fmt);
		o_urid_param(&o, CP_CanRespExtAddr, ext ? f->pat[4] : 0);
		o_urid_param(&o, CP_CanPhysReqId, be32(f->fc));
		o_urid_param(&o, CP_CanPhysReqFormat, fmt);
		o_urid_param(&o, CP_CanPhysReqExtAddr, ext ? f->fc[4] : 0);
	}
	if (any)
		o_words(&o, UNDEFINED, 0);
	if ((rc = rpc_ok(&o, "set response table")))
		return rc;
	return commit(c, 0);
}

/* ---- events ---- */

static uint8_t sum8(const uint8_t *d, uint32_t n)
{
	uint8_t s = 0;
	while (n--)
		s += *d++;
	return s;
}

static uint8_t checksum(const struct chan *c, const uint8_t *d, uint32_t n)
{
	uint8_t s = sum8(d, n);
	return c->p->kind & K_J1708 || c->p->id == HONDA_DIAGH_PS ? -s : s;
}

static struct chan *chan_by_link(uint32_t link)
{
	for (int i = 0; i < NCHAN; i++)
		if (g.ch[i].used && g.ch[i].link == link)
			return &g.ch[i];
	return NULL;
}

static void push(struct chan *c, uint32_t proto, uint32_t status, uint32_t ts, const uint8_t *d, uint32_t n)
{
	if (n > PASSTHRU_MSG_DATA_SIZE)
		n = PASSTHRU_MSG_DATA_SIZE;
	struct rxmsg *m = c->n < RXQ_MAX ? malloc(sizeof *m + n) : NULL;
	if (!m) {
		c->overflow = 1;
		return;
	}
	*m = (struct rxmsg){ .proto = proto, .status = status, .ts = ts, .size = n, .edi = n };
	memcpy(m->data, d, n);
	if (c->tail)
		c->tail->next = m;
	else
		c->head = m;
	c->tail = m;
	c->n++;
}

/* The raw protocol a CAN frame on an ISO15765 channel is reported as (CAN_MIXED_FORMAT). */
static uint32_t raw_proto(uint32_t p)
{
	switch (p) {
	case ISO15765: return CAN;
	case ISO15765_PS: return CAN_PS;
	case SW_ISO15765_PS: return SW_CAN_PS;
	case FT_ISO15765_PS: return FT_CAN_PS;
	}
	return p;
}

/* ---- J1939 ---- */

/*
 * Turns a message from the MDI (CAN id, data) into the J2534 form (CAN id,
 * destination address, data). A segmented one comes with the id of its TP.CM
 * frame and the parameter group number in front of the data. Returns the new
 * size, 0 for a frame of the transport protocol itself.
 */
static uint32_t j1939_message(uint8_t *out, const uint8_t *d, uint32_t n)
{
	if (n < 4 || n > 4 + 3 + 1785)
		return 0;
	uint8_t pf = d[1], dest = pf < 0xF0 ? d[2] : 0xFF;
	uint32_t skip = 4;
	memcpy(out, d, 4);
	if (pf == 0xEC || pf == 0xEB) {
		if (pf == 0xEB || n <= 12)
			return 0;
		out[0] = (d[0] & 0x1C) | (d[6] & 3);
		out[1] = d[5];
		out[2] = d[5] < 0xF0 ? dest : d[4];
		skip = 7;
	}
	out[4] = dest;
	memcpy(out + 5, d + skip, n - skip);
	return n - skip + 5;
}

static int passes(const struct chan *c, const uint8_t *d, uint32_t n)
{
	int pass = 0;
	for (int i = 0; i < NFILT; i++) {
		const struct filter *f = &c->f[i];
		uint32_t k = 0;
		if (!f->id || n < f->n)
			continue;
		while (k < f->n && !((d[k] ^ f->pat[k]) & f->mask[k]))
			k++;
		if (k < f->n)
			continue;
		if (f->type == BLOCK_FILTER)
			return 0;
		pass = 1;
	}
	return pass;
}

/* The lower NAME, sent least significant byte first, wins an address. */
static int name_beats(const uint8_t *a, const uint8_t *b)
{
	int i = 7;
	while (i && a[i] == b[i])
		i--;
	return a[i] < b[i];
}

static void on_j1939(struct chan *c, uint32_t status, uint32_t ts, const uint8_t *d, uint32_t n)
{
	uint8_t m[5 + 3 + 1785];
	if (!(n = j1939_message(m, d, n)))
		return;
	if (c->claimed && !(status & TX_MSG_TYPE) && m[1] == 0xEE && m[3] == c->addr && n == 13 && name_beats(m + 5, c->name)) {
		c->claimed = 0;
		push(c, c->p->id, J1939_ADDRESS_LOST, ts, &c->addr, 1);
	}
	if (status & TX_MSG_TYPE || passes(c, m, n))
		push(c, c->p->id, (status & TX_MSG_TYPE) | CAN_29BIT_ID, ts, m, n);
}

/* What the event thread has to send once it no longer holds g.mu. */
struct after {
	int speed_changed;
	uint8_t trig[12];
	uint32_t trig_n;
};

static void end_wait(uint32_t token, uint32_t err)
{
	for (struct wait *w = g.waits; w; w = w->next)
		if (w->token == token) {
			w->done = 1;
			if (err)
				w->err = err;
		}
}

static void on_result(struct chan *c, uint32_t token, uint32_t ts, struct in *i, struct after *a)
{
	uint8_t f[4] = { 0 };
	uint32_t nf = i32(i);
	const uint8_t *p = i_bytes(i, nf);
	if (p)
		memcpy(f, p, nf < 4 ? nf : 4);
	uint32_t unique = i32(i);
	i32(i); /* acceptance id */
	i_bytes(i, i32(i)); /* timestamp flags */
	i32(i); /* transmit done time */
	i32(i); /* start of message time */
	const uint8_t *hdr = NULL;
	uint32_t nh = 0;
	if (i8(i)) {
		nh = i32(i);
		uint32_t nt = i32(i);
		hdr = i_bytes(i, nh);
		i_bytes(i, nt);
	}
	uint32_t n = i32(i);
	const uint8_t *d = i_bytes(i, n);
	if (i->bad || !c)
		return;

	/* on KW71 / KW81 / KW82 the module's first blocks can follow the keywords under the same token */
	if (token == c->init_token && !(c->p->kind & K_BLOCK && c->init_n)) {
		c->init_n = n < sizeof c->init ? n : sizeof c->init;
		memcpy(c->init, d, c->init_n);
		c->init_ts = ts;
		if (c->p->kind & F_KW71)
			end_wait(token, 0);
		return;
	}

	int kind = c->p->kind & K_ALL;
	uint32_t status = f[3] & 0x9F, proto = unique == 0x11898 ? raw_proto(c->p->id) : c->p->id;
	if (f[2] & 1)
		status |= CAN_29BIT_ID;
	if (f[1] & 1)
		status |= SW_CAN_HV_RX;
	if (f[1] & 4 && c->p->kind & F_SW) {
		int fast = c->expect == ANY ? !c->fast : c->expect == HIGH;
		a->speed_changed = fast != c->fast;
		c->fast = fast;
		c->expect = ANY;
		*cfg(c, DATA_RATE) = fast ? *cfg(c, SW_CAN_HS_DATA_RATE) : c->slow;
		status |= c->fast ? SW_CAN_HS_RX : SW_CAN_NS_RX;
	}
	if (kind == K_J1939) {
		on_j1939(c, status, ts, d, n);
		return;
	}
	if (kind & (K_KLINE | K_J1708) && n && !(c->flags & ISO9141_NO_CHECKSUM)) {
		if (checksum(c, d, n - 1) != d[n - 1]) {
			debug("message with a bad checksum dropped, %u bytes", n);
			return;
		}
		n--;
	}
	if (kind == K_ISO15765 && proto == c->p->id && status & (TX_DONE | ISO15765_FIRST_FRAME)) {
		uint32_t want = status & ISO15765_ADDR_TYPE ? 5 : 4;
		const uint8_t *id = n ? d : hdr;
		n = n ? n : nh;
		if (status & TX_DONE)
			status |= TX_MSG_TYPE;
		push(c, proto, status, ts, id, n < want ? n : want);
	} else {
		if (kind != K_ISO15765)
			status &= ~TX_DONE;
		push(c, proto, status, ts, d, n);
	}
	if (c->p->kind & F_SW && *cfg(c, SW_CAN_SPEEDCHANGE_ENABLE) && !c->fast && !(status & TX_MSG_TYPE))
		a->trig_n = sw_high_trigger(c, d, n, a->trig);
}

static void on_item(struct chan *c, uint32_t link, struct in *i, struct after *a)
{
	uint32_t type = i32(i);
	if (i32(i) != type) {
		i->bad = 1;
		return;
	}
	uint32_t token = i32(i), ts = i32(i);
	if (!i8(i))
		return;
	if (type == IT_RESULT) {
		on_result(c, token, ts, i, a);
		return;
	}
	uint32_t code = i32(i), extra = i32(i);
	if (type == IT_ERROR)
		debug("link 0x%X primitive 0x%X: bus error 0x%X (0x%X)", link, token, code, extra);
	else if (type != IT_STATUS || (code != ST_FINISHED && code != ST_CANCELLED))
		return;
	end_wait(token, type == IT_ERROR ? code : 0);
}

static void on_event(uint32_t op, const uint8_t *body, size_t n)
{
	struct in i = { body, n, 0 };
	uint32_t link = i32(&i), count = 1;
	if (op == OP_EV_BATCH)
		count = i32(&i);
	else if (op != OP_EV_RESULT && op != OP_EV_ERROR && op != OP_EV_INFO)
		return;
	while (count-- && !i.bad) {
		struct after a = { 0 };
		if (op == OP_EV_BATCH)
			i32(&i); /* item type, repeated inside the item */
		pthread_mutex_lock(&g.mu);
		struct chan *c = chan_by_link(link);
		on_item(c, link, &i, &a);
		pthread_cond_broadcast(&g.cv);
		pthread_mutex_unlock(&g.mu);
		if (a.speed_changed)
			sw_changed(c);
		else if (a.trig_n && !sw_arm(c, a.trig, a.trig_n, HIGH))
			commit(c, 0);
	}
	if (i.bad)
		debug("event 0x%X cut short, %zu bytes", op, n);
}

static void *event_loop(void *arg)
{
	(void)arg;
	uint64_t beat = now_ms() + 1000;
	while (g.running && !g.dead) {
		uint32_t op;
		uint8_t *body;
		size_t n;
		int r = record_read(g.ev, &op, &body, &n, beat);
		if (r < 0) {
			if (g.running)
				lost(strerror(errno));
			break;
		}
		if (r) {
			on_event(op, body, n);
			free(body);
		}
		if (now_ms() >= beat && g.running) {
			struct out o;
			o_begin(&o, OP_HEARTBEAT);
			rpc_ok(&o, "heartbeat");
			beat = now_ms() + 1000;
		}
	}
	return NULL;
}

/* ---- device ---- */

static uint32_t registered(int fd, uint32_t session)
{
	struct out o;
	size_t n;
	o_begin(&o, OP_REGISTER);
	o_words(&o, 1, session, SESSION_MS);
	uint8_t *b = exchange(fd, &o, &n);
	uint32_t t = b && !get32(b) && n >= 16 ? get32(b + 12) : 0;
	free(b);
	return t;
}

/* One request on a management port, on its own connection. NULL if it failed. */
static uint8_t *manage(const char *addr, struct out *o, size_t *n)
{
	int fd = tcp_open(addr, PORT_MANAGE);
	if (fd < 0)
		return NULL;
	uint8_t *b = exchange(fd, o, n);
	int e = errno;
	close(fd);
	errno = e;
	return b;
}

static void read_firmware(const char *addr)
{
	struct out o;
	size_t n = 0;
	o_begin(&o, OP_INVENTORY);
	o32(&o, 1);
	uint8_t *b = manage(addr, &o, &n);
	/* status, ?, count, then per application: 0x841, 1, 0x85F, 2, version ... */
	uint32_t len = b && n >= 32 && get32(b + 12) == 0x841 && get32(b + 20) == 0x85F ? get32(b + 28) : 0;
	if (len && len < sizeof g.fw && 32 + len <= n)
		snprintf(g.fw, sizeof g.fw, "%.*s", (int)len, b + 32);
	else
		snprintf(g.fw, sizeof g.fw, "unknown");
	free(b);
}

static int32_t start_server(const char *addr)
{
	struct out o;
	size_t n;
	int fd = tcp_open(addr, PORT_OWNER);
	if (fd < 0)
		return fail(ERR_DEVICE_NOT_CONNECTED, "MDI at %s: %s", addr, strerror(errno));
	char who[48];
	snprintf(who, sizeof who, "libj2534_mdi-%d-%llu", (int)getpid(), (unsigned long long)now_ms());
	o_begin(&o, OP_OWNER);
	o32(&o, 7);
	o_str(&o, "libj2534_mdi");
	o32(&o, 0);
	o_str(&o, who);
	o_words(&o, 0x1241, 0, 1);
	o8(&o, 0);
	o8(&o, 1);
	o_words(&o, 0, 0);
	uint8_t *b = exchange(fd, &o, &n);
	uint32_t st = b ? get32(b) : 0, owner = b && n >= 12 ? get32(b + 8) : 0;
	int32_t rc = !b || st || n < 12 ? fail(ERR_FAILED, "MDI refused management access (0x%X)", st) : STATUS_NOERROR;
	free(b);
	if (!rc) {
		static const char *kv[] = { "APP_NAME", "PDU", "COMMAND", "START" };
		o_begin(&o, OP_APP_CONTROL);
		o_words(&o, 2, 0, 0x84B, 0, 1, 0, 2);
		for (int i = 0; i < 4; i += 2) {
			o_words(&o, 0x84A, 1);
			o_str(&o, kv[i]);
			o_str(&o, kv[i + 1]);
		}
		o32(&o, owner);
		b = manage(addr, &o, &n);
		if (!b || get32(b))
			rc = fail(ERR_FAILED, "MDI would not start its PDU server (0x%X)", b ? get32(b) : 0);
		free(b);
		o_begin(&o, OP_OWNER_FREE);
		o_words(&o, 1, owner, 0);
		free(exchange(fd, &o, &n));
	}
	close(fd);
	return rc;
}

static void close_sockets(void)
{
	if (g.cmd >= 0)
		close(g.cmd);
	if (g.ev >= 0)
		close(g.ev);
	g.cmd = g.ev = -1;
}

static int32_t device_open(const char *addr)
{
	int32_t rc;
	if ((g.cmd = tcp_open(addr, PORT_PDU)) < 0) {
		if (errno != ECONNREFUSED)
			return fail(ERR_DEVICE_NOT_CONNECTED, "no MDI at %s: %s", addr, strerror(errno));
		if ((rc = start_server(addr)))
			return rc;
		for (int i = 0; i < 25 && (g.cmd = tcp_open(addr, PORT_PDU)) < 0; i++)
			usleep(200000);
		if (g.cmd < 0)
			return fail(ERR_DEVICE_NOT_CONNECTED, "MDI's PDU server did not come up: %s", strerror(errno));
	}
	read_firmware(addr);
	if (!(g.token = registered(g.cmd, 0)))
		return fail(ERR_FAILED, "MDI refused the session");
	if ((g.ev = tcp_open(addr, PORT_PDU)) < 0 || !(g.ev_token = registered(g.ev, g.token)))
		return fail(ERR_FAILED, "MDI refused the event connection");
	return STATUS_NOERROR;
}

J2534_API int32_t PassThruOpen(void *pName, uint32_t *pDeviceID)
{
	if (!pDeviceID)
		return fail(ERR_NULL_PARAMETER, "pDeviceID is NULL");
	const char *addr = pName, *env = getenv("MDI_ADDR");
	struct in_addr ip;
	if (!addr || inet_pton(AF_INET, addr, &ip) != 1)
		addr = env && *env ? env : DEFAULT_ADDR;
	pthread_mutex_lock(&g.life);
	int32_t rc = STATUS_NOERROR;
	if (g.cmd >= 0)
		rc = fail(ERR_DEVICE_IN_USE, "MDI already open");
	else {
		g.dead = 0;
		g.vpp_pin = NO_LINK;
		if ((rc = device_open(addr)))
			close_sockets();
	}
	if (!rc && g.next_id == 0)
		g.next_id = 1;
	if (!rc) {
		uint32_t seed = (g.token & 0xFFF) << 8;
		g.next_link = 0x02000000 | seed | 1;
		g.next_token = 0x02100000 | seed | 1;
		g.running = 1;
		if (pthread_create(&g.rx, NULL, event_loop, NULL)) {
			g.running = 0;
			close_sockets();
			rc = fail(ERR_FAILED, "cannot start the event thread");
		}
	}
	if (!rc)
		*pDeviceID = DEVICE_ID;
	pthread_mutex_unlock(&g.life);
	return rc;
}

static void drop_rx(struct chan *c)
{
	while (c->head) {
		struct rxmsg *m = c->head;
		c->head = m->next;
		free(m);
	}
	c->tail = NULL;
	c->n = 0;
	c->overflow = 0;
}

static void drop_link(struct chan *c)
{
	if (c->up)
		link_op(OP_DISCONNECT, c->link, "disconnect");
	if (c->link)
		link_op(OP_DESTROY_LINK, c->link, "destroy link");
	pthread_mutex_lock(&g.mu);
	c->up = c->started = c->link = 0;
	pthread_mutex_unlock(&g.mu);
}

static void chan_close(struct chan *c)
{
	drop_link(c);
	pthread_mutex_lock(&g.mu);
	drop_rx(c);
	memset(c, 0, sizeof *c);
	pthread_cond_broadcast(&g.cv);
	pthread_mutex_unlock(&g.mu);
}

static int32_t set_voltage(uint32_t pin, uint32_t v)
{
	struct out o;
	o_begin(&o, OP_IOCTL);
	o_words(&o, NO_LINK, IO_SET_VOLTAGE);
	o8(&o, 1);
	o_words(&o, IT_VOLTAGE, IT_VOLTAGE, IT_VOLTAGE);
	o8(&o, 1);
	o_words(&o, v, pin);
	return rpc_ok(&o, "set programming voltage");
}

J2534_API int32_t PassThruClose(uint32_t DeviceID)
{
	if (DeviceID != DEVICE_ID || g.cmd < 0)
		return fail(ERR_INVALID_DEVICE_ID, "invalid DeviceID %u", DeviceID);
	pthread_mutex_lock(&g.life);
	for (int i = 0; i < NCHAN; i++)
		if (g.ch[i].used)
			chan_close(&g.ch[i]);
	if (g.vpp_pin != NO_LINK)
		set_voltage(g.vpp_pin, VOLTAGE_OFF);
	g.running = 0;
	shutdown(g.ev, SHUT_RDWR);
	pthread_join(g.rx, NULL);
	if (!g.dead) {
		struct out o;
		o_begin(&o, OP_RELEASE);
		o_words(&o, 1, g.token);
		rpc_ok(&o, "release session");
	}
	close_sockets();
	pthread_mutex_unlock(&g.life);
	return STATUS_NOERROR;
}

/* ---- channels ---- */

/* Caller holds g.mu. Channels still waiting for J1962_PINS answer ERR_PIN_INVALID. */
static struct chan *chan_get(uint32_t id, int32_t *rc)
{
	*rc = STATUS_NOERROR;
	if (g.cmd < 0 || g.dead)
		*rc = fail(ERR_DEVICE_NOT_CONNECTED, "MDI lost: %s", g.dead ? g.why : "not open");
	else if (id < CHAN_BASE || id >= CHAN_BASE + NCHAN || !g.ch[id - CHAN_BASE].used)
		*rc = fail(ERR_INVALID_CHANNEL_ID, "invalid ChannelID %u", id);
	else if (!g.ch[id - CHAN_BASE].up)
		*rc = fail(ERR_PIN_INVALID, "J1962_PINS not set yet");
	return *rc ? NULL : &g.ch[id - CHAN_BASE];
}

static struct chan *chan_take(uint32_t id, int32_t *rc)
{
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(id, rc);
	pthread_mutex_unlock(&g.mu);
	return c;
}

static int32_t start_receive(const struct chan *c)
{
	return start_prim(c, new_token(), &(struct prim){ .type = PRIM_SENDRECV, .recv = -1, .nflags = 4, .flags = { 0xA0, 1 } });
}

/* Creates and connects the PDU link on c->pins. Caller holds g.life. */
static int32_t chan_open(struct chan *c)
{
	const struct proto *p = c->p;
	uint32_t a = c->pins >> 8, b = c->pins & 0xFF;
	if (c->flags & ISO9141_K_LINE_ONLY)
		b = 0;
	if (!p->pin_b) {
		a = a ? a : b;
		b = 0;
	}
	if (!a || a > 16 || b > 16 || a == b)
		return fail(ERR_PIN_INVALID, "J1962_PINS 0x%04X not valid", c->pins);

	pthread_mutex_lock(&g.mu);
	uint32_t link = g.next_link++;
	pthread_mutex_unlock(&g.mu);

	struct out o;
	o_begin(&o, OP_CREATE_LINK);
	o32(&o, link);
	o8(&o, 1);
	o_words(&o, p->id == SDL_PS && a == 7 ? 7 : p->bus, p->pdu, b ? 2 : 1, a, p->pin_a);
	if (b)
		o_words(&o, b, p->pin_b);
	o32(&o, UNDEFINED);
	o8(&o, 1);
	o_blob(&o, "\xA0\x01\0", 4); /* raw mode: headers and checksums are the caller's */
	uint32_t st;
	int32_t rc = rpc(&o, &st, NULL, NULL);
	if (rc)
		return rc;
	if (st)
		return st == 0x50 || st == 0x81 || st == 0xA6 ? fail(ERR_PIN_INVALID, "pins 0x%04X not possible here (PDU 0x%X)", c->pins, st)
							     : pdu_rc("create link", st);
	pthread_mutex_lock(&g.mu);
	c->link = link;
	pthread_mutex_unlock(&g.mu);

	rc = set_protocol_params(c);
	if (!rc)
		rc = link_op(OP_CONNECT, link, "connect");
	if (!rc) {
		c->up = 1;
		rc = load_filters(c);
	}
	if (!rc && !(p->kind & K_BLOCK)) /* the init would end it */
		rc = start_receive(c);
	if (!rc && !(p->kind & (K_KLINE | K_BLOCK | K_J1708))) /* K-line starts with its init */
		rc = run_prim(c, &(struct prim){ .type = PRIM_STARTCOMM, .nflags = 4 }, 5000);
	return rc;
}

J2534_API int32_t PassThruConnect(uint32_t DeviceID, uint32_t ProtocolID, uint32_t Flags, uint32_t BaudRate, uint32_t *pChannelID)
{
	if (!pChannelID)
		return fail(ERR_NULL_PARAMETER, "pChannelID is NULL");
	if (DeviceID != DEVICE_ID || g.cmd < 0)
		return fail(ERR_INVALID_DEVICE_ID, "invalid DeviceID %u", DeviceID);
	const struct proto *p = NULL;
	for (size_t i = 0; i < sizeof protos / sizeof *protos; i++)
		if (protos[i].id == ProtocolID)
			p = &protos[i];
	if (!p)
		return fail(ERR_INVALID_PROTOCOL_ID, "ProtocolID 0x%X not supported", ProtocolID);
	if (Flags & ~p->flags)
		return fail(ERR_INVALID_FLAGS, "ConnectFlags 0x%X not valid for protocol 0x%X", Flags, ProtocolID);
	if (!BaudRate)
		return fail(ERR_INVALID_BAUDRATE, "baud rate 0");

	pthread_mutex_lock(&g.life);
	struct chan *c = NULL;
	int32_t rc = STATUS_NOERROR;
	pthread_mutex_lock(&g.mu);
	for (int i = 0; i < NCHAN; i++) {
		if (g.ch[i].used && g.ch[i].p == p && p->pins)
			rc = fail(ERR_CHANNEL_IN_USE, "a 0x%X channel is already open", ProtocolID);
		if (!g.ch[i].used && !c)
			c = &g.ch[i];
	}
	if (!rc && !c)
		rc = fail(ERR_EXCEEDED_LIMIT, "too many channels");
	if (!rc) {
		*c = (struct chan){ .used = 1, .p = p, .flags = Flags, .pins = p->pins, .slow = BaudRate };
		for (unsigned i = 0; i < NCFG; i++)
			c->val[i] = cfgs[i].id == DATA_RATE ? BaudRate : cfgs[i].def;
	}
	pthread_mutex_unlock(&g.mu);
	if (!rc && p->pins && (rc = chan_open(c)))
		chan_close(c);
	if (!rc)
		*pChannelID = CHAN_BASE + (c - g.ch);
	pthread_mutex_unlock(&g.life);
	return rc;
}

J2534_API int32_t PassThruDisconnect(uint32_t ChannelID)
{
	pthread_mutex_lock(&g.life);
	int32_t rc;
	struct chan *c = chan_take(ChannelID, &rc);
	if (!c && rc == ERR_PIN_INVALID) {
		c = &g.ch[ChannelID - CHAN_BASE];
		rc = STATUS_NOERROR;
	}
	if (c)
		chan_close(c);
	pthread_mutex_unlock(&g.life);
	return rc;
}

/* ---- messages ---- */

static int32_t msg_check(struct chan *c, const PASSTHRU_MSG *m, uint32_t max)
{
	int mixed = (c->p->kind & K_ISO15765) && m->ProtocolID == raw_proto(c->p->id) && *cfg(c, CAN_MIXED_FORMAT);
	if (m->ProtocolID != c->p->id && !mixed)
		return fail(ERR_MSG_PROTOCOL_ID, "message protocol 0x%X on a 0x%X channel", m->ProtocolID, c->p->id);
	uint32_t top = mixed ? 12 : c->p->max;
	if (max && max < top)
		top = max;
	if (m->DataSize < c->p->min + (m->TxFlags & ISO15765_ADDR_TYPE && c->p->kind & K_ISO15765 ? 1u : 0u) || m->DataSize > top)
		return fail(ERR_INVALID_MSG, "message of %u bytes", m->DataSize);
	if (c->p->kind & K_J1939) {
		if (m->Data[0] > 0x1F)
			return fail(ERR_INVALID_MSG, "CAN id 0x%X", be32(m->Data));
		if (m->DataSize > 13 && !(c->claimed && m->Data[3] == c->addr))
			return fail(ERR_ADDRESS_NOT_CLAIMED, "segmented message from 0x%02X, not claimed with PROTECT_J1939_ADDR", m->Data[3]);
	}
	if (c->p->kind & K_BLOCK && m->DataSize != m->Data[0] + (c->p->id == KW82_PS || c->p->id == KW309_PS ? 2u : 1u))
		return fail(ERR_INVALID_MSG, "block of %u bytes with length byte %u", m->DataSize, m->Data[0]);
	return STATUS_NOERROR;
}

static int has_flow(const struct chan *c, const PASSTHRU_MSG *m)
{
	uint32_t n = m->TxFlags & ISO15765_ADDR_TYPE ? 5 : 4;
	for (int i = 0; i < NFILT; i++)
		if (c->f[i].id && c->f[i].type == FLOW_CONTROL_FILTER && !memcmp(c->f[i].fc, m->Data, n))
			return 1;
	return 0;
}

/* Queues a message on the bus: once, or every period ms. */
static int32_t send_msg(struct chan *c, const PASSTHRU_MSG *m, uint32_t token, uint32_t period)
{
	int kind = c->p->kind & K_ALL, sw = c->p->kind & F_SW;
	uint8_t buf[PASSTHRU_MSG_DATA_SIZE + 1];
	struct prim p = { .type = PRIM_SENDRECV, .time = period, .send = period ? -1 : 1, .nflags = 4, .data = buf, .n = m->DataSize };
	memcpy(buf, m->Data, m->DataSize);
	if (kind & K_ANYCAN)
		p.flags[2] = m->TxFlags & CAN_29BIT_ID ? 1 : 0;
	if (kind == K_ISO15765 || sw)
		p.flags[0] = kind == K_ISO15765 && !sw ? 0x22 : 0x20;
	if (kind == K_ISO15765) {
		p.flags[3] = m->TxFlags & (ISO15765_ADDR_TYPE | ISO15765_FRAME_PAD);
		if (m->ProtocolID != c->p->id)
			p.flags[0] |= 4;
	}
	if (kind == K_KLINE) {
		p.flags[2] = m->TxFlags & WAIT_P3_MIN_ONLY ? 2 : 0;
	}
	if (kind & (K_KLINE | K_J1708) && !(c->flags & ISO9141_NO_CHECKSUM)) {
		buf[p.n] = checksum(c, buf, p.n);
		p.n++;
	}
	if (kind == K_SCI)
		p.flags[1] = (m->TxFlags & (SCI_MODE | SCI_TX_VOLTAGE)) >> 16;
	if (c->p->kind & SEND_RECEIVES)
		p.recv = -1;

	uint32_t temp[2][2], ntemp = 0; /* parameters of this one message */
#define T(cp, v) (temp[ntemp][0] = (cp), temp[ntemp++][1] = (v))
	if (sw && m->TxFlags & SW_CAN_HV_TX) {
		T(CP_SwCan_HighVoltage, 1);
		T(CP_RepeatReqCountApp, 60);
	}
	if (kind == K_J1708)
		T(CP_MessagePriority, J1708_PRIORITY(m->TxFlags) ? J1708_PRIORITY(m->TxFlags) : 8);
	if (c->p->kind & F_DS2)
		T(CP_PhysReqTargetAddr, buf[0]); /* answers from other addresses are dropped */
	if (kind == K_J1939) {
		uint8_t dest = buf[4];
		p.n--;
		memmove(buf + 4, buf + 5, p.n - 4);
		if (buf[1] < 0xF0)
			buf[2] = dest;
		else if (p.n > 12)
			T(CP_J1939TargetAddress, dest);
	}
#undef T
	if (!ntemp)
		return start_prim(c, token, &p);

	p.temp = 1;
	int32_t rc = STATUS_NOERROR;
	pthread_mutex_lock(&g.wire); /* nothing may come in between */
	for (uint32_t i = 0; !rc && i < ntemp; i++)
		rc = set_param(c, temp[i][0], temp[i][1]);
	if (!rc)
		rc = start_prim(c, token, &p);
	pthread_mutex_unlock(&g.wire);
	return rc;
}

static int32_t start_comm(struct chan *c, uint32_t init, const uint8_t *d, uint32_t n);

J2534_API int32_t PassThruWriteMsgs(uint32_t ChannelID, PASSTHRU_MSG *pMsg, uint32_t *pNumMsgs, uint32_t Timeout)
{
	if (!pMsg || !pNumMsgs)
		return fail(ERR_NULL_PARAMETER, "pMsg or pNumMsgs is NULL");
	uint32_t count = *pNumMsgs;
	*pNumMsgs = 0;
	int32_t rc;
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	for (uint32_t i = 0; c && !rc && i < count; i++) {
		const PASSTHRU_MSG *m = &pMsg[i];
		if (!(rc = msg_check(c, m, 0)) && c->p->kind & K_ISO15765 && m->ProtocolID == c->p->id && m->DataSize > 11 && !has_flow(c, m))
			rc = fail(ERR_NO_FLOW_CONTROL, "no flow control filter for a segmented message to 0x%X", be32(m->Data));
	}
	pthread_mutex_unlock(&g.mu);
	if (rc)
		return rc;

	if (c->p->kind & K_BLOCK && !c->started)
		return fail(ERR_FAILED, "no FIVE_BAUD_INIT done yet");
	if (c->p->kind & K_KLINE && !c->started && count && (rc = start_comm(c, 3, NULL, 0)))
		return rc;

	uint64_t deadline = now_ms() + Timeout;
	for (uint32_t i = 0; i < count; i++) {
		if (c->p->kind & F_SW && *cfg(c, SW_CAN_SPEEDCHANGE_ENABLE)) {
			uint8_t trig[12];
			int up = !c->fast;
			uint32_t n = (up ? sw_high_trigger : sw_normal_trigger)(c, pMsg[i].Data, pMsg[i].DataSize, trig);
			if (n && ((rc = sw_arm(c, trig, n, up ? HIGH : NORMAL)) || (rc = commit(c, 1))))
				return rc;
		}
		if (!Timeout || c->p->kind & SEND_RECEIVES) { /* never reports its end */
			if ((rc = send_msg(c, &pMsg[i], new_token(), 0)))
				return rc;
		} else {
			struct wait w = { 0 };
			wait_add(&w);
			rc = send_msg(c, &pMsg[i], w.token, 0);
			int32_t end = wait_end(&w, rc ? 0 : deadline);
			if (rc)
				return rc;
			if (end == ERR_TIMEOUT) {
				cancel(c, w.token);
				return fail(ERR_TIMEOUT, "message %u not sent within %u ms", i, Timeout);
			}
			if (end)
				return end;
		}
		++*pNumMsgs;
	}
	return STATUS_NOERROR;
}

J2534_API int32_t PassThruReadMsgs(uint32_t ChannelID, PASSTHRU_MSG *pMsg, uint32_t *pNumMsgs, uint32_t Timeout)
{
	if (!pMsg || !pNumMsgs)
		return fail(ERR_NULL_PARAMETER, "pMsg or pNumMsgs is NULL");
	uint32_t want = *pNumMsgs, got = 0;
	*pNumMsgs = 0;
	pthread_mutex_lock(&g.mu);
	int32_t rc;
	struct chan *c = chan_get(ChannelID, &rc);
	if (!c)
		goto out;
	struct timespec dl = at_ms(now_ms() + Timeout);
	while (Timeout && c->up && c->n < want && !g.dead)
		if (pthread_cond_timedwait(&g.cv, &g.mu, &dl) == ETIMEDOUT)
			break;
	if (!c->up) {
		rc = fail(ERR_INVALID_CHANNEL_ID, "channel disconnected");
		goto out;
	}
	for (; got < want && c->head; got++) {
		struct rxmsg *m = c->head;
		if (!(c->head = m->next))
			c->tail = NULL;
		c->n--;
		PASSTHRU_MSG *o = &pMsg[got];
		o->ProtocolID = m->proto;
		o->RxStatus = m->status;
		o->TxFlags = 0;
		o->Timestamp = m->ts;
		o->DataSize = m->size;
		o->ExtraDataIndex = m->edi;
		memcpy(o->Data, m->data, m->size);
		free(m);
	}
	*pNumMsgs = got;
	if (c->overflow) {
		c->overflow = 0;
		rc = fail(ERR_BUFFER_OVERFLOW, "receive buffer overflowed, messages were lost");
	} else if (!got)
		rc = g.dead ? fail(ERR_DEVICE_NOT_CONNECTED, "MDI lost: %s", g.why) : fail(ERR_BUFFER_EMPTY, "no messages");
	else if (Timeout && got < want)
		rc = fail(ERR_TIMEOUT, "%u of %u messages within %u ms", got, want, Timeout);
out:
	pthread_mutex_unlock(&g.mu);
	return rc;
}

J2534_API int32_t PassThruStartPeriodicMsg(uint32_t ChannelID, PASSTHRU_MSG *pMsg, uint32_t *pMsgID, uint32_t TimeInterval)
{
	if (!pMsg || !pMsgID)
		return fail(ERR_NULL_PARAMETER, "pMsg or pMsgID is NULL");
	if (TimeInterval < 5 || TimeInterval > 65535)
		return fail(ERR_INVALID_TIME_INTERVAL, "interval %u ms, 5..65535", TimeInterval);
	int32_t rc;
	uint32_t token = 0;
	int slot = 0;
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	if (c && c->p->kind & SEND_RECEIVES)
		rc = fail(ERR_NOT_SUPPORTED, "no periodic messages on protocol 0x%X", c->p->id);
	else if (c && !(rc = msg_check(c, pMsg, c->p->kind & K_ISO15765 ? 11 : c->p->kind & K_J1939 ? 13 : 12))) {
		while (slot < NPER && c->per[slot])
			slot++;
		if (slot == NPER)
			rc = fail(ERR_EXCEEDED_LIMIT, "more than %d periodic messages", NPER);
		else
			c->per[slot] = token = g.next_token++;
	}
	pthread_mutex_unlock(&g.mu);
	if (rc)
		return rc;
	if (c->p->kind & K_KLINE && !c->started)
		rc = start_comm(c, 3, NULL, 0);
	if (!rc)
		rc = send_msg(c, pMsg, token, TimeInterval);
	if (rc)
		c->per[slot] = 0;
	else
		*pMsgID = token;
	return rc;
}

J2534_API int32_t PassThruStopPeriodicMsg(uint32_t ChannelID, uint32_t MsgID)
{
	int32_t rc;
	struct chan *c = chan_take(ChannelID, &rc);
	if (!c)
		return rc;
	for (int i = 0; i < NPER; i++)
		if (MsgID && c->per[i] == MsgID) {
			if (!(rc = cancel(c, MsgID)))
				c->per[i] = 0;
			return rc;
		}
	return fail(ERR_INVALID_MSG_ID, "no periodic message %u", MsgID);
}

J2534_API int32_t PassThruStartMsgFilter(uint32_t ChannelID, uint32_t FilterType, PASSTHRU_MSG *pMaskMsg, PASSTHRU_MSG *pPatternMsg, PASSTHRU_MSG *pFlowControlMsg, uint32_t *pFilterID)
{
	if (!pMaskMsg || !pPatternMsg || !pFilterID || (FilterType == FLOW_CONTROL_FILTER && !pFlowControlMsg))
		return fail(ERR_NULL_PARAMETER, "filter message or pFilterID is NULL");
	if (FilterType < PASS_FILTER || FilterType > FLOW_CONTROL_FILTER)
		return fail(ERR_FAILED, "filter type %u", FilterType);
	int32_t rc;
	int slot = 0;
	struct filter f = { .type = FilterType, .n = pMaskMsg->DataSize };
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	if (!c)
		goto out;
	int flow = FilterType == FLOW_CONTROL_FILTER, iso = c->p->kind & K_ISO15765;
	if (flow && !iso)
		rc = fail(ERR_FAILED, "flow control filters need an ISO15765 channel");
	else if (!flow && pFlowControlMsg)
		rc = fail(ERR_FAILED, "pass and block filters take no flow control message");
	else if (!f.n || f.n > 12 || pPatternMsg->DataSize != f.n || (flow && (pFlowControlMsg->DataSize != f.n || f.n < 4 || f.n > 5)))
		rc = fail(ERR_INVALID_MSG, "filter messages must be the same size, 1..12 bytes (4 or 5 for flow control)");
	else if (flow && !(pFlowControlMsg->TxFlags & ISO15765_ADDR_TYPE) != (f.n == 4))
		rc = fail(ERR_INVALID_MSG, "extended addressing needs 5 byte filter messages");
	if (rc)
		goto out;
	memcpy(f.mask, pMaskMsg->Data, f.n);
	memcpy(f.pat, pPatternMsg->Data, f.n);
	if (flow) {
		memcpy(f.fc, pFlowControlMsg->Data, f.n);
		f.flags = pFlowControlMsg->TxFlags;
	}
	for (int i = 0; i < NFILT; i++)
		if (flow && c->f[i].id && c->f[i].type == FLOW_CONTROL_FILTER &&
		    (!memcmp(c->f[i].pat, f.pat, f.n) || !memcmp(c->f[i].fc, f.fc, f.n))) {
			rc = fail(ERR_NOT_UNIQUE, "that id pair is already in a flow control filter");
			goto out;
		}
	while (slot < NFILT && c->f[slot].id)
		slot++;
	if (slot == NFILT) {
		rc = fail(ERR_EXCEEDED_LIMIT, "more than %d filters", NFILT);
		goto out;
	}
	f.id = g.next_id++;
	c->f[slot] = f;
out:
	pthread_mutex_unlock(&g.mu);
	if (rc)
		return rc;
	if ((rc = load_filters(c)))
		c->f[slot].id = 0;
	else
		*pFilterID = f.id;
	return rc;
}

J2534_API int32_t PassThruStopMsgFilter(uint32_t ChannelID, uint32_t FilterID)
{
	int32_t rc;
	struct chan *c = chan_take(ChannelID, &rc);
	if (!c)
		return rc;
	for (int i = 0; i < NFILT; i++)
		if (FilterID && c->f[i].id == FilterID) {
			c->f[i].id = 0;
			return load_filters(c);
		}
	return fail(ERR_INVALID_FILTER_ID, "no filter %u", FilterID);
}

/* ---- voltage, versions ---- */

J2534_API int32_t PassThruSetProgrammingVoltage(uint32_t DeviceID, uint32_t PinNumber, uint32_t Voltage)
{
	if (DeviceID != DEVICE_ID || g.cmd < 0)
		return fail(ERR_INVALID_DEVICE_ID, "invalid DeviceID %u", DeviceID);
	int gnd = PinNumber == 15 || PinNumber == 9, vpp = PinNumber == 0 || PinNumber == 6 || PinNumber == 9 || (PinNumber >= 11 && PinNumber <= 14);
	if (!gnd && !vpp)
		return fail(ERR_PIN_INVALID, "no programming voltage on pin %u", PinNumber);
	if (Voltage == SHORT_TO_GROUND ? !gnd : Voltage != VOLTAGE_OFF && !vpp)
		return fail(ERR_PIN_INVALID, "pin %u cannot do that", PinNumber);
	if (Voltage != SHORT_TO_GROUND && Voltage != VOLTAGE_OFF && (Voltage < 5000 || Voltage > 20000))
		return fail(ERR_NOT_SUPPORTED, "%u mV, 5000..20000", Voltage);
	if (Voltage != VOLTAGE_OFF && g.vpp_pin != NO_LINK && g.vpp_pin != PinNumber)
		return fail(ERR_PIN_INVALID, "pin %u is still on", g.vpp_pin);
	int32_t rc = set_voltage(PinNumber, Voltage);
	if (!rc)
		g.vpp_pin = Voltage == VOLTAGE_OFF ? NO_LINK : PinNumber;
	return rc;
}

static int32_t read_voltage(uint32_t io, uint32_t *mv)
{
	struct out o;
	uint32_t st;
	uint8_t *b;
	size_t n;
	o_begin(&o, OP_IOCTL);
	o_words(&o, NO_LINK, io);
	o8(&o, 0);
	int32_t rc = rpc(&o, &st, &b, &n);
	if (rc)
		return rc;
	if (!(rc = pdu_rc("read voltage", st))) {
		struct in i = { b, n, 0 };
		i32(&i);
		i32(&i);
		int have = i8(&i);
		uint32_t type = i32(&i);
		i32(&i);
		i32(&i);
		have = i8(&i) && have;
		uint32_t v = i32(&i);
		if (!have || type != IT_UNUM32 || i.bad)
			rc = fail(ERR_FAILED, "the MDI gave no voltage");
		else
			*mv = v;
	}
	free(b);
	return rc;
}

J2534_API int32_t PassThruReadVersion(uint32_t DeviceID, char *pFirmwareVersion, char *pDllVersion, char *pApiVersion)
{
	if (!pFirmwareVersion || !pDllVersion || !pApiVersion)
		return fail(ERR_NULL_PARAMETER, "version buffer is NULL");
	if (DeviceID != DEVICE_ID || g.cmd < 0)
		return fail(ERR_INVALID_DEVICE_ID, "invalid DeviceID %u", DeviceID);
	snprintf(pFirmwareVersion, 80, "%s", g.fw);
	snprintf(pDllVersion, 80, "%s", DRIVER_VERSION);
	snprintf(pApiVersion, 80, "04.04");
	return STATUS_NOERROR;
}

J2534_API int32_t PassThruGetLastError(char *pErrorDescription)
{
	if (!pErrorDescription)
		return ERR_NULL_PARAMETER;
	pthread_mutex_lock(&g.errmu);
	memcpy(pErrorDescription, g.err, sizeof g.err);
	pthread_mutex_unlock(&g.errmu);
	return STATUS_NOERROR;
}

/* ---- ioctl ---- */

static int32_t get_config(uint32_t ChannelID, SCONFIG_LIST *l)
{
	int32_t rc;
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	if (!c && rc == ERR_PIN_INVALID) {
		c = &g.ch[ChannelID - CHAN_BASE];
		rc = STATUS_NOERROR;
	}
	for (uint32_t k = 0; c && !rc && k < l->NumOfParams; k++) {
		int i = cfg_index(c, l->ConfigPtr[k].Parameter);
		if (i < 0)
			rc = fail(ERR_NOT_SUPPORTED, "parameter 0x%X not supported on protocol 0x%X", l->ConfigPtr[k].Parameter, c->p->id);
		else
			l->ConfigPtr[k].Value = cfgs[i].id == J1962_PINS ? c->pins : c->val[i];
	}
	pthread_mutex_unlock(&g.mu);
	return rc;
}

static int32_t set_one(struct chan *c, int i, uint32_t v)
{
	uint32_t id = cfgs[i].id, old = c->val[i];
	pthread_mutex_lock(&g.mu);
	c->val[i] = v;
	if (cfgs[i].cp == CP_TIdle)
		for (unsigned k = 0; k < NCFG; k++)
			if (cfgs[k].cp == CP_TIdle)
				c->val[k] = v;
	if (id == DATA_RATE && !c->fast)
		c->slow = v;
	pthread_mutex_unlock(&g.mu);
	if (!c->up)
		return STATUS_NOERROR;
	int32_t rc = STATUS_NOERROR;
	if (cfgs[i].conv != NONE)
		rc = set_param(c, cfgs[i].cp, cp_value(c, i));
	else if (id == SW_CAN_SPEEDCHANGE_ENABLE && !v)
		rc = sw_arm(c, c->trig, 0, ANY);
	else if (c->p->kind & F_SW)
		rc = sw_speed_params(c);
	if (rc)
		c->val[i] = old;
	return rc;
}

static int32_t set_config(uint32_t ChannelID, const SCONFIG_LIST *l)
{
	pthread_mutex_lock(&g.life);
	int32_t rc;
	int pin = 0, changed = 0;
	struct chan *c = chan_take(ChannelID, &rc);
	if (!c && rc == ERR_PIN_INVALID) {
		c = &g.ch[ChannelID - CHAN_BASE];
		rc = STATUS_NOERROR;
	}
	for (uint32_t k = 0; c && !rc && k < l->NumOfParams; k++) {
		const SCONFIG *s = &l->ConfigPtr[k];
		int i = cfg_index(c, s->Parameter);
		if (i < 0)
			rc = fail(ERR_NOT_SUPPORTED, "parameter 0x%X not supported on protocol 0x%X", s->Parameter, c->p->id);
		else if (s->Parameter == J1962_PINS) {
			if (c->p->pins)
				rc = fail(ERR_NOT_SUPPORTED, "J1962_PINS is only for _PS protocols");
			else if (c->up)
				rc = fail(ERR_CHANNEL_IN_USE, "channel is already on pins 0x%04X", c->pins);
			else {
				c->pins = s->Value;
				pin = 1;
			}
		} else if (!cfg_valid(s->Parameter, s->Value))
			rc = fail(ERR_INVALID_IOCTL_VALUE, "parameter 0x%X cannot be %u", s->Parameter, s->Value);
		else if (!(rc = set_one(c, i, s->Value)))
			changed = c->up;
	}
	if (!rc && changed)
		rc = commit(c, 1);
	if (!rc && pin && (rc = chan_open(c))) {
		/* Leaves the channel as it was, ready for other pins. */
		char why[80];
		PassThruGetLastError(why);
		drop_link(c);
		fail(rc, "%s", why);
		c->pins = 0;
	}
	pthread_mutex_unlock(&g.life);
	return rc;
}

/* CP_InitializationSettings: 1 = 5 baud, 2 = fast, 3 = none. K_BLOCK protocols know only 5 baud. */
static int32_t start_comm(struct chan *c, uint32_t init, const uint8_t *d, uint32_t n)
{
	int32_t rc = c->p->kind & K_KLINE ? set_param(c, CP_InitializationSettings, init) : STATUS_NOERROR;
	if (!rc)
		rc = commit(c, 1);
	if (rc)
		return rc;
	struct prim p = { .type = PRIM_STARTCOMM, .nflags = 4, .data = d, .n = n, .send = n ? 1 : 0, .recv = init != 3 };
	struct wait w = { 0 };
	wait_add(&w);
	pthread_mutex_lock(&g.mu);
	c->init_token = w.token;
	c->init_n = 0;
	pthread_mutex_unlock(&g.mu);
	rc = start_prim(c, w.token, &p);
	int32_t end = wait_end(&w, now_ms() + (rc ? 0 : init == 1 ? 10000 : 5000));
	if (!rc && end == ERR_TIMEOUT)
		cancel(c, w.token);
	rc = rc ? rc : end;
	if (!rc)
		c->started = 1;
	return rc;
}

static int32_t fast_init(struct chan *c, const PASSTHRU_MSG *in, PASSTHRU_MSG *out)
{
	uint8_t buf[PASSTHRU_MSG_DATA_SIZE + 1];
	uint32_t n = 0;
	int32_t rc;
	if (in) {
		if ((rc = msg_check(c, in, 0)))
			return rc;
		n = in->DataSize;
		memcpy(buf, in->Data, n);
		if (!(c->flags & ISO9141_NO_CHECKSUM)) {
			buf[n] = checksum(c, buf, n);
			n++;
		}
	}
	if ((rc = start_comm(c, 2, buf, n)))
		return rc;
	if (!out)
		return STATUS_NOERROR;
	pthread_mutex_lock(&g.mu);
	n = c->init_n;
	if (n && !(c->flags & ISO9141_NO_CHECKSUM) && checksum(c, c->init, n - 1) == c->init[n - 1])
		n--;
	memset(out, 0, offsetof(PASSTHRU_MSG, Data));
	out->ProtocolID = c->p->id;
	out->Timestamp = c->init_ts;
	out->DataSize = out->ExtraDataIndex = n;
	memcpy(out->Data, c->init, n);
	pthread_mutex_unlock(&g.mu);
	return n ? STATUS_NOERROR : fail(ERR_FAILED, "no answer to the fast init");
}

static int32_t five_baud_init(struct chan *c, const SBYTE_ARRAY *in, SBYTE_ARRAY *out)
{
	if (!in || !in->BytePtr || !out || !out->BytePtr)
		return fail(ERR_NULL_PARAMETER, "FIVE_BAUD_INIT needs pInput and pOutput");
	if (in->NumOfBytes != 1)
		return fail(ERR_INVALID_IOCTL_VALUE, "FIVE_BAUD_INIT takes one address byte");
	int32_t rc;
	if (c->p->kind & K_BLOCK && c->init_token) { /* the MDI often fails a second init on the same link */
		drop_link(c);
		if ((rc = chan_open(c)))
			return rc;
	}
	if ((rc = set_param(c, CP_5BaudAddressPhys, in->BytePtr[0])) || (rc = start_comm(c, 1, NULL, 0)))
		return rc;
	if (c->p->kind & F_KW71) /* would hold every send back and acknowledge the ID blocks itself */
		cancel(c, c->init_token);
	if (c->p->kind & K_BLOCK && (rc = start_receive(c)))
		return rc;
	pthread_mutex_lock(&g.mu);
	uint32_t n = c->init_n < 2 ? c->init_n : 2;
	if (n > out->NumOfBytes)
		n = out->NumOfBytes;
	memcpy(out->BytePtr, c->init, n);
	out->NumOfBytes = n;
	pthread_mutex_unlock(&g.mu);
	uint32_t baud;
	if (n && c->p->kind & (F_KW8X | F_KW309) && !get_param(c, CP_Baudrate, &baud)) {
		pthread_mutex_lock(&g.mu);
		*cfg(c, DATA_RATE) = baud;
		pthread_mutex_unlock(&g.mu);
	}
	return n ? STATUS_NOERROR : fail(ERR_FAILED, "no keywords after the 5 baud address");
}

/* Claims happen when communication starts, so this builds the link again. */
static int32_t protect_address(struct chan *c, const SBYTE_ARRAY *in)
{
	if (!in || !in->BytePtr)
		return fail(ERR_NULL_PARAMETER, "PROTECT_J1939_ADDR needs an address and a NAME");
	if (in->NumOfBytes != 9 || in->BytePtr[0] > 0xFD)
		return fail(ERR_INVALID_IOCTL_VALUE, "PROTECT_J1939_ADDR takes an address 0..0xFD and 8 bytes of NAME");
	if (c->claimed && c->addr != in->BytePtr[0])
		return fail(ERR_EXCEEDED_LIMIT, "the MDI can hold one address, it has 0x%02X", c->addr);
	pthread_mutex_lock(&g.life);
	drop_link(c);
	pthread_mutex_lock(&g.mu);
	c->addr = in->BytePtr[0];
	memcpy(c->name, in->BytePtr + 1, sizeof c->name);
	c->claimed = 1;
	memset(c->per, 0, sizeof c->per);
	pthread_mutex_unlock(&g.mu);
	int32_t rc = chan_open(c);
	if (rc) {
		char why[80];
		PassThruGetLastError(why);
		drop_link(c);
		c->claimed = 0;
		chan_open(c);
		fail(rc, "%s", why);
	}
	pthread_mutex_lock(&g.mu);
	push(c, c->p->id, rc ? J1939_ADDRESS_LOST : J1939_ADDRESS_CLAIMED, 0, &c->addr, 1);
	pthread_cond_broadcast(&g.cv);
	pthread_mutex_unlock(&g.mu);
	pthread_mutex_unlock(&g.life);
	return rc;
}

static int32_t funct_table(struct chan *c, uint32_t id, const SBYTE_ARRAY *l)
{
	if (id != CLEAR_FUNCT_MSG_LOOKUP_TABLE && (!l || (l->NumOfBytes && !l->BytePtr)))
		return fail(ERR_NULL_PARAMETER, "address list is NULL");
	uint8_t t[NFUNCT];
	unsigned n = 0;
	if (id != CLEAR_FUNCT_MSG_LOOKUP_TABLE)
		for (unsigned i = 0; i < c->nfunct; i++)
			if (!memchr(l->BytePtr, c->funct[i], l->NumOfBytes))
				t[n++] = c->funct[i];
	if (id == ADD_TO_FUNCT_MSG_LOOKUP_TABLE) {
		if (n + l->NumOfBytes > NFUNCT)
			return fail(ERR_EXCEEDED_LIMIT, "more than %d functional addresses", NFUNCT);
		memcpy(t + n, l->BytePtr, l->NumOfBytes);
		n += l->NumOfBytes;
	}
	memcpy(c->funct, t, n);
	c->nfunct = n;
	return load_filters(c);
}

J2534_API int32_t PassThruIoctl(uint32_t ChannelID, uint32_t IoctlID, void *pInput, void *pOutput)
{
	int32_t rc;
	switch (IoctlID) {
	case READ_VBATT:
	case READ_PROG_VOLTAGE:
		if (!pOutput)
			return fail(ERR_NULL_PARAMETER, "pOutput is NULL");
		return read_voltage(IoctlID == READ_VBATT ? IO_READ_VBATT : IO_READ_VOLTAGE, pOutput);
	case GET_CONFIG:
	case SET_CONFIG: {
		SCONFIG_LIST *l = pInput;
		if (!l || (!l->ConfigPtr && l->NumOfParams))
			return fail(ERR_NULL_PARAMETER, "SCONFIG_LIST is NULL");
		return IoctlID == SET_CONFIG ? set_config(ChannelID, l) : get_config(ChannelID, l);
	}
	}

	struct chan *c = chan_take(ChannelID, &rc);
	if (!c)
		return rc;
	int kind = c->p->kind & K_ALL;

	switch (IoctlID) {
	case FAST_INIT:
	case FIVE_BAUD_INIT:
		if (kind != K_KLINE && !(kind & K_BLOCK && IoctlID == FIVE_BAUD_INIT))
			break;
		return IoctlID == FAST_INIT ? fast_init(c, pInput, pOutput) : five_baud_init(c, pInput, pOutput);
	case PROTECT_J1939_ADDR:
		if (kind != K_J1939)
			break;
		return protect_address(c, pInput);
	case CLEAR_TX_BUFFER: {
		struct out o;
		o_begin(&o, OP_IOCTL);
		o_words(&o, c->link, IO_CLEAR_TX);
		o8(&o, 0);
		return rpc_ok(&o, "clear transmit queue");
	}
	case CLEAR_RX_BUFFER:
		pthread_mutex_lock(&g.mu);
		drop_rx(c);
		pthread_mutex_unlock(&g.mu);
		return STATUS_NOERROR;
	case CLEAR_PERIODIC_MSGS:
		for (int i = 0; i < NPER; i++)
			if (c->per[i] && (rc = PassThruStopPeriodicMsg(ChannelID, c->per[i])))
				return rc;
		return STATUS_NOERROR;
	case CLEAR_MSG_FILTERS:
		pthread_mutex_lock(&g.mu);
		memset(c->f, 0, sizeof c->f);
		pthread_mutex_unlock(&g.mu);
		return load_filters(c);
	case CLEAR_FUNCT_MSG_LOOKUP_TABLE:
	case ADD_TO_FUNCT_MSG_LOOKUP_TABLE:
	case DELETE_FROM_FUNCT_MSG_LOOKUP_TABLE:
		if (kind != K_PWM)
			break;
		return funct_table(c, IoctlID, pInput);
	case SW_CAN_HS:
	case SW_CAN_NS:
		if (!(c->p->kind & F_SW))
			break;
		return sw_set_speed(c, IoctlID == SW_CAN_HS);
	case SET_POLL_RESPONSE: {
		const SBYTE_ARRAY *l = pInput;
		if (kind != K_UART)
			break;
		if (!l || !l->BytePtr)
			return fail(ERR_NULL_PARAMETER, "poll response is NULL");
		if (l->NumOfBytes > 8)
			return fail(ERR_INVALID_IOCTL_VALUE, "poll response of %u bytes, 8 at most", l->NumOfBytes);
		return set_param_bytes(c, CP_SetPollResponse, l->BytePtr, l->NumOfBytes, 8);
	}
	case BECOME_MASTER:
		if (kind != K_UART)
			break;
		if (!pInput)
			return fail(ERR_NULL_PARAMETER, "poll id is NULL");
		if ((rc = set_param(c, CP_BecomeMaster, *(const uint8_t *)pInput)) || (rc = commit(c, 1)))
			return rc;
		return run_prim(c, &(struct prim){ .type = PRIM_STARTCOMM, .nflags = 4 }, 5000);
	}
	return fail(ERR_INVALID_IOCTL_ID, "IoctlID 0x%X not valid on protocol 0x%X", IoctlID, c->p->id);
}
