/*  DMC_CAN.H   -  include file for DMC_CAN.C  */


#if !defined(BYTE_DEF)
  typedef unsigned char BYTE;
  typedef unsigned int WORD;
  typedef unsigned long;
  #define BYTE_DEF
#endif  

//  *** Global Values ***
//  These values are owned by CAN.C module and
//  are "extern" to other modules.
//
#ifdef CAN_C
  #define  _EXTRN3_            // inside UART.C module
#else
  #define  _EXTRN3_  extern    // all other modules
#endif

//  *** Configuration Defines ***
//  To save memory and processing time, only define the maximum
//  number of RX object required.   Currently as many as 9 objects
//  can be handled (1 TX + 8 RX).  This can easily be expanded to
//  the full 32 if needed.
#define  CAN_NUM_OBJ    5       // # of OBJ's to handle (9 max)

_EXTRN3_ xdata BYTE can_tx_data[8];    /* data to transmit */
_EXTRN3_ bit can_tx_busy;  /* 1 = current TX in progress (don't call can_send()) */

//  For each RX object in use, define an 8 byte buffer
//  to hold RX data and a rx flag which is set when data is
//  stored in buffer.
#if CAN_NUM_OBJ >= 2
  _EXTRN3_ xdata BYTE can_rx2_data[8];   /* data received from obj 2 */
  _EXTRN3_ bit can_rx2_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx2_cnt;       /* count # of packets rcv'd */
  _EXTRN3_ bit can_rx2_ok;               /* 1=RX2 is currently being received OK */
#endif

#if CAN_NUM_OBJ >= 3
  _EXTRN3_ xdata BYTE can_rx3_data[8];   /* data received from obj 3 */
  _EXTRN3_ bit can_rx3_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx3_cnt;       /* count # of packets rcv'd */
  _EXTRN3_ bit can_rx3_ok;               /* 1=RX3 is currently being received OK */
#endif

#if CAN_NUM_OBJ >= 4
  _EXTRN3_ xdata BYTE can_rx4_data[8];   /* data received from obj 4 */
  _EXTRN3_ bit can_rx4_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx4_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 5
  _EXTRN3_ xdata BYTE can_rx5_data[8];   /* data received from obj 5 */
  _EXTRN3_ bit can_rx5_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx5_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 6
  _EXTRN3_ xdata BYTE can_rx6_data[8];   /* data received from obj 6 */
  _EXTRN3_ bit can_rx6_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx6_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 7
  _EXTRN3_ xdata BYTE can_rx7_data[8];   /* data received from obj 7 */
  _EXTRN3_ bit can_rx7_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx7_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 8
  _EXTRN3_ xdata BYTE can_rx8_data[8];   /* data received from obj 8 */
  _EXTRN3_ bit can_rx8_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx8_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 9
  _EXTRN3_ xdata BYTE can_rx9_data[8];   /* data received from obj 9 */
  _EXTRN3_ bit can_rx9_flag;             /* 1=RX data ready */
  _EXTRN3_ xdata BYTE can_rx9_cnt;       /* count # of packets rcv'd */
#endif


_EXTRN3_ xdata BYTE can_timer;           /* inc every 10msec */
_EXTRN3_ xdata WORD rx_pkt_cnt, tx_pkt_cnt;  /* inc each RX, TX packet */
_EXTRN3_ xdata BYTE can_stat;            /* CAN status register image */
_EXTRN3_ xdata BYTE can_overrun_cnt;     /* # of overrun packets */
_EXTRN3_ BYTE xdata can_tx_tmr;          /* TX timeout timer (x10msec) */

_EXTRN3_ xdata WORD can_tx_base_id;      /* Base ID for TX messages */
_EXTRN3_ xdata WORD can_rx_base_id;      /* Base ID for RX messages */


_EXTRN3_ xdata WORD  MC11_can_id, MC21_can_id;   // Periodic CAN message IDs
_EXTRN3_ xdata WORD  TM11_can_id, TM21_can_id;   // Periodic CAN message IDs

_EXTRN3_ xdata WORD  MC12_can_id, MC22_can_id;   // Event-based CAN message IDs
_EXTRN3_ xdata WORD  TM12_can_id, TM22_can_id;   // Event-based CAN message IDs


//  *** Function Prototypes ***
void can_init(void);
void can_update(void);
void can_set_rx_obj(
    BYTE  obj,       /* object #, 2..32 */
    WORD   id,       /* message ID,  0x000-0x7FF */
    WORD mask        /* ID mask, 1=must match, 0=skip bit */
    );
void can_send(WORD id);
void can_show_stat(void);
void can_tmr_task(void);

#undef _EXTRN3_       

