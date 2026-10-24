// FatFs R0.12c configuration for the blackbox on the microSD card.
// Every option ff.c reads is listed; see ffconf_template.h in STM32Cube_FW_H7 for the long notes.

#define _FFCONF 68300           // must match ff.h's revision

// Functions
#define _FS_READONLY    0
#define _FS_MINIMIZE    0
#define _USE_STRFUNC    0
#define _USE_FIND       0
#define _USE_MKFS       0       // the card is formatted on the Mac, never by the FC
#define _USE_FASTSEEK   0
#define _USE_EXPAND     1       // f_expand: the log file gets one contiguous region
#define _USE_CHMOD      0
#define _USE_LABEL      0
#define _USE_FORWARD    0

// Names. exFAT needs long file names, and cards over 32 GB come formatted exFAT.
#define _CODE_PAGE      437
#define _USE_LFN        1       // static buffer: FatFs is used from one context only
#define _MAX_LFN        255
#define _LFN_UNICODE    0
#define _STRF_ENCODE    3
#define _FS_RPATH       0

// Drives: one card, one partition, 512-byte sectors
#define _VOLUMES        1
#define _STR_VOLUME_ID  0
#define _MULTI_PARTITION 0
#define _MIN_SS         512
#define _MAX_SS         512
#define _USE_TRIM       0
#define _FS_NOFSINFO    0

// System
#define _FS_TINY        0
#define _FS_EXFAT       1
#define _FS_NORTC       1       // no RTC battery on the board: every file gets this date
#define _NORTC_MON      1
#define _NORTC_MDAY     1
#define _NORTC_YEAR     2026
#define _FS_LOCK        0
#define _FS_REENTRANT   0
#define _FS_TIMEOUT     1000
#define _SYNC_t         int     // unused while _FS_REENTRANT is 0
