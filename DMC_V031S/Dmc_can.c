/*  9/17/2003
|=========================================================================
|
|  DMC_CAN.C  -  CAN routines for Cygnal 8051C041
|
|  This modules includes the necessary routines for CAN interface
|  using the Cygnal 8051C041 processor.   All of the special
|  CAN periperal tasks are handled here.
|
|  Functions included in this module:
|     CAN_INIT()  -  initialize CAN controller
|     CAN_UPDATE()  -  process CAN task functions
|     CAN_TMR_TASK()  -  execute CAN tasks from timer IRQ
|     CAN_SHOW_STAT()   -   show CAN debug status data
|     CAN_SEND()  -   send CAN data message
|     CAN_SET_RX_OBJ() -  setup RX object
|
|  Local Functions:
|     CAN_INT_HDL()  -  CAN interrupt handler
|     CAN_SET_TX_OBJ()  -  setup msg object for TX
|     CAN_DECODE_TM11()  -   Decode TM11 message
|     CAN_DECODE_TM21()  -   Decode TM21 message
|     CAN_DECODE_TM12()  -   Decode TM12 message
|     CAN_DECODE_TM22()  -   Decode TM22 message
|     CAN_SEND_MC11()  -   send motor#1's status
|     CAN_SEND_MC21()  -   send motor#2's status
|
|  General Notes of Interest:
|    1) Only 11-bit ID's are supported.  XTD not used.
|    2) Remote Frames are not supported.
|    3) All Transmit messages use message object #1.  Only one
|       TX message can be active at once.   TX_BUSY_FLAG indicates
|       state of transmit logic and caller should wait until
|       previous message is complete before sending next msg.
|    4) All other messages objects are available for RX objects
|    5) FIFO mode not currently supported.  Each RX object is
|       double buffered in that when message is received it is
|       copied to a private buffer which the application must
|       empty before a new message arrives.  If a new message
|       arrives before the buffer is read, then an overrun
|       condition will occur and the new data will overwrite the
|       old data with unpredicable results.
|    6) RX messages do not report the exact ID value received, rather
|       only the data.  It is assumed that for most applications
|       this information is not needed and not included for sake
|       of efficiency.  Likewise the number of data bytes received
|       is not reported, since in most applications all 8 bytes
|       are used.
|    7) The F041 utilizes the Bosch C_CAN periperal which supports
|       a total of 32 simulatenous message objects.  One of these
|       is dedicated here for all Transmit messages and the remaining
|       objects can be setup for RX messages with specific ID's.
|       Since most applications will not require all 32 objects, the
|       amount of code and memory storage can be optimzed somewhat
|       for only the required number of objects.   The define for
|       CAN_NUM_OBJ should be configured in the CAN.H file for the
|       maximum number of objects required.
|
|=========================================================================
*/

#include <stdio.h>       // printf...
#include "regf040.h"     // SFR declarations
#include "canregs.h"

#include "dmc.h"        // project defines
#include "dmc_mtr.h"      // mtr values
#include "dmc_cfg.h"      // config values
#define  CAN_C           // Take ownership of CAN values
#include "dmc_can.h"
#undef   CAN_C

/* ========================================================================= */
/*                                                                           */
/*                 Global Varibles                                           */
/*                                                                           */
/* ========================================================================= */


// *** local variables ***
static xdata BYTE tx_led_cnt, rx_led_cnt;
static xdata BYTE can_rx2_timer;
static xdata BYTE can_rx3_timer;

bit can_bus_off;    /* 1=BUS off state declared, 0=normal */
bit can_mc11_flag;   /* 1=time to send MC11 packet */
bit can_mc21_flag;   /* 1=time to send MC21 packet */


/* ========================================================================= */
/*                                                                           */
/*                 Functions                                                 */
/*                                                                           */
/* ========================================================================= */

/* local prototypes */
void can_decode_tm11(void);
void can_decode_tm21(void);
void can_send_mc11(void);
void can_send_mc21(void);

static void can_set_tx_obj(BYTE);

#if CAN_EVENT_MSG
void can_decode_tm_cmd(BYTE);
#endif

/*
|----------------------------------------------------------------------------
| CAN_INIT()  -  initialize CAN controller
|
| Initialization of CAN Controller and routines.   This routine must be called
| once during system initialization to setup the hardware and software items
| as required.
|
| Notes:
|   1)  This call should be made after hardware crossbar and I/O ports
|       have been configured.  Also serial ports for printf's must be
|       configured (unless printf's are removed below).
|
|--------------------------------------------------------------------------
*/
void can_init(void)
{
    BYTE i;

    W();printf("\nCAN init...");
    COM_LED_N = 0;   /* Wink ON during can_init() */
//    tx_led_cnt = 20;  /* turn ON TX LED for 200msec */
//    rx_led_cnt = 20;  /* turn ON RX LED for 200msec */

    /* Assumes Crossbar and CAN TX pin have been previously setup */

    SFRPAGE = CAN0_PAGE;   // CAN register page (1)
    CAN0CN = 0x41;         // CCE=1, INIT=1

    // Init Bit Timing
    //
    //  baud | N  BRP tq (ns)| sync tseg1 tseg2 |sjw|15--Bit Timing Reg--0 |
    // ------+---+---+-------+-----+-----+------+---+-+---+-------+--------|------
    //  125K | 24  8  333.3  |  1    16     7   | 4 |0 110.1111.11 00.0111 | 6FC7h
    //  250K | 16  6  250    |  1    10     5   | 4 |0 100.1001.11 00.0101 | 49C5h
    //  400K | 15  4  166.6  |  1     9     5   | 4 |0 100.1000.11 00.0011 | 48C3h
    //  500K | 16  3  125    |  1    10     5   | 4 |0 100.1001.11 00.0010 | 49C2h
    // 1000K | 24  1  41.6   |  1    16     7   | 4 |0 110.1111.11 00.0000 | 6FC0h
    //

    CAN0ADR = BITREG;      // Bit Timing Register
    CAN0DAT = 0x6FC7;      // 125kbit

    CAN0ADR = BRPEXT;      // BRP Extension Register
    CAN0DATL = 0x00;       //

    // clear message valid bits in ALL objects
    CAN0ADR = IF1CMDMSK;   // start at Command Mask Register 1
    CAN0DAT = 0x00FF;      // update everything
    CAN0DAT = 0xFFFF;      // MASK1 = 0xFFFF (all bits checked)
    CAN0DAT = 0xFFFF;      // MASK2 = 0xFFFF
    CAN0DAT = 0x0000;      // ARB1 = 0x0000
    CAN0DAT = 0x0000;      // ARB2 = 0x0000, MSGVAL=0
    CAN0DAT = 0x0000;      // Control = 0x0000
    CAN0DAT = 0x0000;      // DATA_A1 = 0x0000
    CAN0DAT = 0x0000;      // DATA_A2 = 0x0000
    CAN0DAT = 0x0000;      // DATA_B1 = 0x0000
    CAN0DAT = 0x0000;      // DATA_B2 = 0x0000

    // for each object, write message values
    for(i=1; i<=32; i++){
        CAN0ADR = IF1CMDRQST;
        CAN0DATL = i;         /* object # */
    }

    // Configure Object #1 as dedicated sender
    can_set_tx_obj(1);

    // Clear all data values
    can_timer = 0;
#if CAN_NUM_OBJ >= 2
    can_rx2_flag = 0;
    can_rx2_cnt = 0;
    can_rx2_timer = 0;
#endif
#if CAN_NUM_OBJ >= 3
    can_rx3_flag = 0;
    can_rx3_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 4
    can_rx4_flag = 0;
    can_rx4_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 5
    can_rx5_flag = 0;
    can_rx5_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 6
    can_rx6_flag = 0;
    can_rx6_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 7
    can_rx7_flag = 0;
    can_rx7_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 8
    can_rx8_flag = 0;
    can_rx8_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 9
    can_rx9_flag = 0;
    can_rx9_cnt = 0;
#endif

    for (i = 0; i < 8; i++) {
        can_tx_data[i] = 0x00;
#if CAN_NUM_OBJ >= 2
        can_rx2_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 3
        can_rx3_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 4
        can_rx4_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 5
        can_rx5_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 6
        can_rx6_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 7
        can_rx7_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 8
        can_rx8_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 9
        can_rx9_data[i] = 0x00;
#endif

    }
    rx_pkt_cnt = 0;
    tx_pkt_cnt = 0;
    can_tx_busy = 0;

    can_timer = 0;
    can_overrun_cnt = 0;

    can_rx2_ok = 0;
    can_rx3_ok = 0;
    can_mc11_flag = 0;
    can_mc21_flag = 0;

    // clear INIT and CCE bits, set IE
#if 1
    CAN0CN = 0x02;
    EIP2 |= 0x00;  /* PCAN0=0, low priority interrupt */
    EIE2 |= 0x20;  /* ECAN0=1, enable CAN interrupts */
#endif


    /*
     |  These Messages are Sent by DMC:
     |           ID  PKT   Usage
     |          ---  ----  --------------------------------------------
     |          5n1  MCn1  Motor#1 status (n = 1, 3, or 5)
     |          5m1  MCm1  Motor#2 status (m = 2, 4, or 6)
     |          5n2  MCn2  DMC Event Response regarding Motor#1
     |          5m2  MCm2  DMC Event Response regarding Motor#2
     |
     |  Setup RX Objects for various messages we need:
     |    Obj    ID  Pkt   Usage
     |    ---   ---  ----  --------------------------------------------
     |     2    2n1  TMn1  Motor#1 Control  (n = 1, 3, or 5)
     |     3    2m1  TMm1  Motor#2 Control  (m = 2, 4, or 6)
     |     4    2n2  TMn2  DMC Action command (event) regarding Motor#1
     |     5    2m2  TMm2  DMC Action command (event) regarding Motor#2
     */

    TM11_can_id = TM21_can_id = MC11_can_id = MC21_can_id = 0;
    TM12_can_id = TM22_can_id = MC12_can_id = MC22_can_id = 0;
    i = first_motor_id_with_CAN();
    if (i) {
        TM11_can_id = MC11_can_id = 0x00F0 & (i << 4);
        if (i != 0x03) {    // Z-axis motors will share only 1 CAN message
            TM21_can_id = MC21_can_id = 0x00F0 & ((i+0x01) << 4);
            TM21_can_id |= 0x201;
            MC21_can_id |= 0x501;
            TM22_can_id = TM21_can_id + 0x01;
            MC22_can_id = MC21_can_id + 0x01;
            can_set_rx_obj(3, TM21_can_id, config[CFG_CAN_RX_MASK]);
            can_set_rx_obj(5, TM22_can_id, config[CFG_CAN_RX_MASK]);
        }
        TM11_can_id |= 0x201;
        MC11_can_id |= 0x501;
        TM12_can_id = TM11_can_id + 0x01;
        MC12_can_id = MC11_can_id + 0x01;
        can_set_rx_obj(2, TM11_can_id, config[CFG_CAN_RX_MASK]);
        can_set_rx_obj(4, TM12_can_id, config[CFG_CAN_RX_MASK]);
    }
    else {
        TM11_can_id  = 0x211;
        TM21_can_id  = 0x221;
        MC11_can_id  = 0x511;
        MC21_can_id  = 0x521;
        TM12_can_id = TM11_can_id + 0x01;
        TM22_can_id = TM21_can_id + 0x01;
        MC12_can_id = MC11_can_id + 0x01;
        MC22_can_id = MC21_can_id + 0x01;
        can_set_rx_obj(2, TM11_can_id, config[CFG_CAN_RX_MASK]);
        can_set_rx_obj(4, TM12_can_id, config[CFG_CAN_RX_MASK]);
        can_set_rx_obj(3, TM21_can_id, config[CFG_CAN_RX_MASK]);
        can_set_rx_obj(5, TM22_can_id, config[CFG_CAN_RX_MASK]);
    }

    COM_LED_N = 1;   /* Wink ON-OFF during can_init() */
}





/*
 |--------------------------------------------------------------------------
 |   CAN_UPDATE()  -  process CAN task functions
 |
 |   This routine is called periodically from the main loop
 |   to process and update misc. CAN task functions.
 |
 |   Actions here are application specific and this routine will
 |   need to be modified as needed for any specific application.
 |--------------------------------------------------------------------------
 */
void can_update(void){
    /*
    | Process TM11 packets using OBJ 2
    */
    if(can_rx2_flag){
        /* decode packet from obj 2 */
        can_decode_tm11();
        can_rx2_cnt++;  /* count # of RX2 pkts */
        rx_pkt_cnt++;   /* count ALL RX pkts */
        no_comm_for_mtr1_in_motion = 0;
        if(!can_rx2_ok){
            can_rx2_ok = 1;  /* RX2 is active */
            W();printf("\nMC11 OK");
        }
        can_rx2_flag = 0;
        can_rx2_timer = 0;
    }
    else {  /* no RX2 data */
        if(can_rx2_timer > 200){  /* 2.0 second */
            if(can_rx2_ok){  /* was previously OK? */
                /* turn OFF RUN mode (if on)  */
                if(mtr1_st[MTR_USER_CMD] == CMD_RUN) {
                    no_comm_for_mtr1_in_motion = 1;
                    set_mtr_user_cmd(0, CMD_STOP);
                }
                W();printf("\nMC11 timeout");
            }
            can_rx2_ok = 0;
        }
    }
    W();

    /*
    | Process TM21 packets using OBJ 3
    */
    if(can_rx3_flag){
        /* decode packet from obj 3 */
        can_decode_tm21();
        can_rx3_cnt++;  /* count # of RX3 pkts */
        rx_pkt_cnt++;   /* count ALL RX pkts */
        no_comm_for_mtr2_in_motion = 0;
        if(!can_rx3_ok){
            can_rx3_ok = 1;  /* RX3 is active */
            W();printf("\nMC21 OK");
        }
        can_rx3_flag = 0;
        can_rx3_timer = 0;
    }
    else {  /* no RX3 data */
        if(can_rx3_timer > 200){  /* 2.0 second */
            if(can_rx3_ok){
                /* turn OFF RUN mode (if on)  */
                if(mtr2_st[MTR_USER_CMD] == CMD_RUN) {
                    no_comm_for_mtr2_in_motion = 1;
                    set_mtr_user_cmd(1, CMD_STOP);
                }
                W();printf("\nMC21 timeout");
            }
            can_rx3_ok = 0;
        }
    }

#if CAN_EVENT_MSG
    /*
    | Process TM21 packets using Obj 4
    */
    if(can_rx4_flag && !can_tx_busy){  /* don't decode until TX is free */
        /* decode packet from obj 4 */
        can_decode_tm_cmd(0x01);
        can_rx4_cnt++;  /* count # of RX4 pkts */
        rx_pkt_cnt++;   /* count ALL RX pkts */
        can_rx4_flag = 0;
    }
    /*
    | Process TM22 packets using Obj 5
    */
    if(can_rx5_flag && !can_tx_busy){  /* don't decode until TX is free */
        /* decode packet from obj 5 */
        can_decode_tm_cmd(0x02);
        can_rx5_cnt++;  /* count # of RX5 pkts */
        rx_pkt_cnt++;   /* count ALL RX pkts */
        can_rx5_flag = 0;
    }
#endif
    /* no timeout on events */


    /* Time to send periodic packets?
     | TX flags are set in timer interrupt routine
     | when it is time to send another packet
     |
     | Since TX routines are not buffered, only attempt to
     | send when the TX logic is not already busy with another
     | message (can_tx_busy).  Only send one message at a time here.
     |
     */
    if(can_mc11_flag && !can_tx_busy ){
        can_send_mc11();
        can_mc11_flag = 0;
    }

    else if(can_mc21_flag && !can_tx_busy){
        can_send_mc21();
        can_mc21_flag = 0;
    }


    if(can_tx_busy){
//      if(can_tx_tmr > 1){  /* more than 10msec */
        if(can_tx_tmr > 3){  /* more than 30msec */
            if(!can_bus_off) {
                W();printf("\nCAN TX Busy Timeout");
            }
            can_tx_busy = 0;
            can_tx_tmr = 0;
        }
    }

    if(can_timer >= 50){  /* every 500msec */
        can_timer = 0;
        /* Periodically check if CAN controller is in BUSOFF state
         | This occurs when there is nobody else on bus to talk to or
         | when a serious communication fault exists.  Our approach here
         | is to simply try again every 1/2 second.
         */
        SFRPAGE = CAN0_PAGE;   // CAN register page (1)
        can_stat = CAN0STA;
        if(can_stat & 0x80){  /* BOff? */
            // clear INIT and CCE bits, set IE
            CAN0CN = 0x02;
            if(!can_bus_off){
                W();printf("\nCAN BOFF, SR:%02bX", can_stat);
                can_bus_off = 1;
            }
            can_tx_busy = 0;
        }
        else if(can_bus_off){
            W();printf("\nCAN BOFF cleared, SR:%02bX", can_stat);
            can_bus_off = 0;
        }
    }
}

/*
|--------------------------------------------------------------------------
|   CAN_TMR_TASK()  -  execute CAN tasks from timer IRQ
|
|   This routine is called from the main loop once every 10msec
|   (10msec timing is implemented by timer0 ISR).
|
|   *** Caution ***
|   This routine executes under the timer interrupt thread, therefore
|   caution must be used.
|--------------------------------------------------------------------------
*/
void can_tmr_task(void){

    static xdata BYTE time_scaler;
//    P2_5_BLIP = 1;

    can_timer++;
    can_rx2_timer++;
    can_rx3_timer++;

    /* increment TX busy timer */
    if(can_tx_busy)
        can_tx_tmr++;

    /* Decide when to send periodic packets  */
    time_scaler++;
    if(time_scaler >= (BYTE)config[CFG_CAN_TX_RATE]){  /* every 50msec */
        can_mc11_flag = 1;
        time_scaler = 0;   /* restart sequence */
    }
    else if(time_scaler == (BYTE)config[CFG_CAN_TX_RATE]/2){    /* 20msec delay from DA41 */
        can_mc21_flag = 1;   /* time to send DA51 packet */
    }

    /* pulse CAN TX and RX leds
     | CAN routines will set these counters to a non-zero value
     | whenever the LEDs should blink.  The count represents
     | the number of 10msec interrupt periods to pulse the
     | LED ON.
     */
    if (tx_led_cnt){
        tx_led_cnt--;
        tx_led_cnt_slow--;
        tx_led_cnt_slow &= 0x03;
    }
    else if (rx_led_cnt){
        rx_led_cnt--;
        rx_led_cnt_slow--;
        rx_led_cnt_slow &= 0x03;
    }

    if (!(config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIPS)) {
        if (!rx_led_cnt_slow && motor1_online)      //ver0.18_#4 Blink CAN_LED if DMC online
            COM_LED_N = 0; //Turn ON CAN_COMM led
        else if (!tx_led_cnt_slow && motor1_online) //ver0.18_#4 Blink CAN_LED if DMC online
            COM_LED_N = 0; //Turn ON CAN_COMM led
        else
            COM_LED_N = 1;  /* OFF */
    }
}



/*
|--------------------------------------------------------------------------
| CAN_SET_RX_OBJ()  -  setup object for RX
|
| This routine will initialize a CAN message object for Receiving a
| particular ID message.   This routine should be called from the
| application program typically during initialization time to setup
| and configure message objects for receiving.
|
| Pass:
|     obj  - message object number (2..32)
|     id   - 11-bit ID value (0x000-0x7FF, 0xFFFF=disable)
|    mask  - 11-bit ID mask (1=must match, 0=ignore)
|            (each object has it's own ID mask)
|
| Notes:
|  1) Interface Register set #1 (IF1) are used here.
|  2) Only 11-bit ID's are used
|  3) RX objects do not currently support FIFO modes.
|--------------------------------------------------------------------------
*/
void can_set_rx_obj(
    BYTE  obj,       /* object #, 2..32 */
    WORD   id,       /* message ID,  0x000-0x7FF (0xFFFF = disable) */
    WORD mask        /* ID mask, 1=must match, 0=skip bit */
    )
{
    W();printf("\nCAN_SET_RX_OBJ: %bd, ID:%03X, Mask:%03X",
        obj, id, mask);

    if(obj < 2 || obj > CAN_NUM_OBJ)  /* must be legal object # */
        return;

    SFRPAGE = CAN0_PAGE;   // CAN register page (1)

    // CmdMask set to update: Wr+Mask+Arb+Control
    CAN0ADR = IF1CMDMSK;   // start at Command Mask Register 1
    CAN0DAT = 0x00F0;

    // setup MASK regs with selected MASK
    CAN0DAT = 0xFFFF;      // MASK1 = Msk15-0=1 (not used for 11-bit mode)
    CAN0DAT = (mask << 2) | 0xC003;  // MASK2= Msk28-18=mask, MXtd=1, MDir=1, Msk17-16=1

    if(id == 0xFFFF){  /* disable? */

        // setup Arbitration regs with commanded ID
        CAN0DAT = 0x0000;      // IF1ARB1: ID15-0 = 0x00
        CAN0DAT = 0x0000;      // IF1ARB2: ID28-18=0x00, MsgVal=0

        // Setup control regs
        CAN0DAT = 0x0000;      // IF1MSGC: IE = 0

        // Transfer message to selected OBJ
        CAN0ADR = IF1CMDRQST;
        CAN0DATL = obj;

        W();printf(" - Disabled ");
    }
    else {  /* normal */

        // setup Arbitration regs with commanded ID
        CAN0DAT = 0x0000;      // IF1ARB1: ID15-0 = 0x00
        CAN0DAT = (id << 2) | 0x8000;  // IF1ARB2: ID28-18=id, MsgVal=1, Dir=0 (RX)

        // Setup control regs
        CAN0DAT = 0x1480;      // IF1MSGC: UMask, RxIE, EoB, DLC=0 (don't care)

        // Transfer message to selected OBJ
        CAN0ADR = IF1CMDRQST;
        CAN0DATL = obj;

        W();printf(" - Enabled ");
    }
}

/*
|--------------------------------------------------------------------------
| CAN_SET_TX_OBJ()  -  setup object for TX
|
| This routine will initialize a CAN message object for Transmitting.
| Currently only this routine is only used internally here and is not
| a public routine.
|
| Notes:
|  1) Interface Register set #1 (IF1) are used here.
|  2) DLC setup for 8 bytes (always)
|--------------------------------------------------------------------------
*/
static void can_set_tx_obj(
    BYTE  obj       /* object #, 2..32 (normally only 1 is used for TX) */
    )
{
#if 0
    W();printf("\nCAN_SET_TX_OBJ: %bd", obj);
#endif

    SFRPAGE = CAN0_PAGE;   // CAN register page (1)

    // set CmdMask to update: Wr+Mask+Arb+Cntrl (skip data)
    CAN0ADR = IF1CMDMSK;   // Command Mask Register 1
    CAN0DATL = 0xF0;       // CMDMSK = update all values except data

    // setup MASK to all 1's (all bits must match)
    CAN0DAT = 0xFFFF;      // Mask1: Msk15-0 = 1 (match all)
    CAN0DAT = 0xFFFF;      // Mask2: Msk27-16 = 1, MXtd=1, MDir=1

    // setup Arbirtration Regs - ID don't matter here, so set to 0x000
    // ID will be updated later for each send
    CAN0DAT = 0x0000;      // ARB1: ID15-0 = 0 (not used)
    CAN0DAT = 0xA000;      // ARB2: ID28-16 = 0, MsgVal=1, Xtd=0, Dir=1 (TX)

    // setup MsgControl regs for TX
    CAN0DAT = 0x1888;      // MsgCtrl: UMask=1, TxIE=1, EoB=1, DLC=8

    // skip data for now, will be updated each send...

    // Transfer to selected Message Object
    CAN0ADR = IF1CMDRQST;
    CAN0DATL = obj;

}

/*
|--------------------------------------------------------------------------
| CAN_SEND()  -   send CAN data message
|
| Called to send message through message object #1.
|
| Pass:   id            = 11-bit right justified ID (0x000-0x7FF)
|         can_tx_data[] = 8 data bytes to send
|
| Notes:
|   1)  Interface Registers set #1 (IF1) are used here for TX
|   2)  8 bytes are always sent (DLC=8 setup in can_set_tx_obj())
|   3)  These routines are NOT buffered.  Therefore only one TX
|       message can be active at one time.   Once a message is sent
|       using this routine, the TX logic is "busy" until the
|       CAN periperal responds that the message TX is successful.  At
|       that time the CAN_TX_BUSY flag will be cleared and we can
|       then accept a new message for sending via this routine.
|
|       *********************************************************
|       *** Always check that CAN_TX_BUSY is clear before     ***
|       *** calling this routine.                             ***
|       *********************************************************
|--------------------------------------------------------------------------
*/
void can_send(WORD id)
{
    W();
    if(can_tx_busy) {
        W();printf("\nCAN TX Overrun!");
    }
    can_tx_busy = 1;       // Will be cleared when TX complete in IRQ handler...
    can_tx_tmr = 0;        // reset timeout timer

    SFRPAGE = CAN0_PAGE;   // CAN register page (1)

    // CmdMask set to update: Wr+Arb+NewDat+DataA+DataB
    CAN0ADR = IF1CMDMSK;   // start at Command Mask Register 1
    CAN0DAT = 0x00A7;

    // setup Arbitration regs with commanded ID
    CAN0ADR = IF1ARB1;     // Arbitration Register 1
    CAN0DAT = 0x0000;      // IF1ARB1: ID15-0=0 (not used for 11-bit ID's)
    CAN0DAT = (id << 2) | 0xA000;  // IF1ARB2: ID28-18=id, MsgVal=1, Dir=1

    CAN0ADR = IF1DATA1;    // IF1 Data Regs
    CAN0DATH = can_tx_data[1];   // note: write HIGH byte first
    CAN0DATL = can_tx_data[0];   //  writes to LOW byte inc's addr
    CAN0DATH = can_tx_data[3];
    CAN0DATL = can_tx_data[2];
    CAN0DATH = can_tx_data[5];
    CAN0DATL = can_tx_data[4];
    CAN0DATH = can_tx_data[7];
    CAN0DATL = can_tx_data[6];

    // Transfer message
    CAN0ADR = IF1CMDRQST;
    CAN0DATL = 1;   // sent via OBJ #1
}




/*
|--------------------------------------------------------------------------
| CAN_INT_HDL()  -  CAN interrupt handler
|
| CAN interrupt service routine.
|
| This routine is executed whenever the CAN periperal completes a TX
| or RX, or an error is detected.
|
| For RX events, the data is copied into a buffer assigned to each
| object and a ready flag is set.  The application program must poll these
| flags and process the data as required.
|
| For TX events, the TX_BUSY_FLAG is cleared, making way for the next
| message to be sent.
|
| For status errors, - these are not handled yet.
|
| Notes:
|   1)  Interface Registers #2 (IF2) are used here to avoid conflicts with
|       main application thread with uses IF1 registers.
|
|-------------------------------------------------------------------------
*/
void can_int_hdl(void) interrupt 19
{
    BYTE intid;
    BYTE statint;
    BYTE old_can0addr;

//    P2_5_BLIP = 1;

    SFRPAGE = CAN0_PAGE;   // CAN register page (1)
    old_can0addr = CAN0ADR;   // save ADDR & restore before exit

    while(1){  /* process all available interrupt sources.. */

        // Read Interrupt Register and decide what source of IRQ is
        CAN0ADR = INTREG;      // Interrupt Register
        statint = CAN0DATH;
        intid = CAN0DATL;
        if(statint){
            /* handle status Interrupt... */
            /* nothing to do right now except read status */
            can_stat = CAN0STA;
        }
        else if(intid){  /* process Message Object Interrupt */

            // for all message objects (both RX & TX), transfer
            // message object to IF2, and ClrPndInt.
            CAN0ADR = IF2CMDMSK;
            CAN0DAT = 0x000F;  // Rd+ClrIntPnd+ClrNewDat+DataA+DataB

            CAN0ADR = IF2CMDRQST;
            CAN0DATL = intid;


            switch(intid){
                case 1:   /* TX object */
                    tx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    tx_pkt_cnt++;               /* count # of successful TX's for debug */
                    can_tx_busy = 0;            /* TX complete - OK for next */
                    break;

#if CAN_NUM_OBJ >= 2
                case 2:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx2_data[1] = CAN0DATH;
                    can_rx2_data[0] = CAN0DATL;
                    can_rx2_data[3] = CAN0DATH;
                    can_rx2_data[2] = CAN0DATL;
                    can_rx2_data[5] = CAN0DATH;
                    can_rx2_data[4] = CAN0DATL;
                    can_rx2_data[7] = CAN0DATH;
                    can_rx2_data[6] = CAN0DATL;
                    if(can_rx2_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx2_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

#if CAN_NUM_OBJ >= 3
                case 3:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx3_data[1] = CAN0DATH;
                    can_rx3_data[0] = CAN0DATL;
                    can_rx3_data[3] = CAN0DATH;
                    can_rx3_data[2] = CAN0DATL;
                    can_rx3_data[5] = CAN0DATH;
                    can_rx3_data[4] = CAN0DATL;
                    can_rx3_data[7] = CAN0DATH;
                    can_rx3_data[6] = CAN0DATL;
                    if(can_rx3_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx3_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

#if CAN_NUM_OBJ >= 4
                case 4:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx4_data[1] = CAN0DATH;
                    can_rx4_data[0] = CAN0DATL;
                    can_rx4_data[3] = CAN0DATH;
                    can_rx4_data[2] = CAN0DATL;
                    can_rx4_data[5] = CAN0DATH;
                    can_rx4_data[4] = CAN0DATL;
                    can_rx4_data[7] = CAN0DATH;
                    can_rx4_data[6] = CAN0DATL;
                    if(can_rx4_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx4_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

#if CAN_NUM_OBJ >= 5
                case 5:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx5_data[1] = CAN0DATH;
                    can_rx5_data[0] = CAN0DATL;
                    can_rx5_data[3] = CAN0DATH;
                    can_rx5_data[2] = CAN0DATL;
                    can_rx5_data[5] = CAN0DATH;
                    can_rx5_data[4] = CAN0DATL;
                    can_rx5_data[7] = CAN0DATH;
                    can_rx5_data[6] = CAN0DATL;
                    if(can_rx5_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx5_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

#if CAN_NUM_OBJ >= 6
                case 6:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx6_data[1] = CAN0DATH;
                    can_rx6_data[0] = CAN0DATL;
                    can_rx6_data[3] = CAN0DATH;
                    can_rx6_data[2] = CAN0DATL;
                    can_rx6_data[5] = CAN0DATH;
                    can_rx6_data[4] = CAN0DATL;
                    can_rx6_data[7] = CAN0DATH;
                    can_rx6_data[6] = CAN0DATL;
                    if(can_rx6_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx6_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

#if CAN_NUM_OBJ >= 7
                case 7:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx7_data[1] = CAN0DATH;
                    can_rx7_data[0] = CAN0DATL;
                    can_rx7_data[3] = CAN0DATH;
                    can_rx7_data[2] = CAN0DATL;
                    can_rx7_data[5] = CAN0DATH;
                    can_rx7_data[4] = CAN0DATL;
                    can_rx7_data[7] = CAN0DATH;
                    can_rx7_data[6] = CAN0DATL;
                    if(can_rx7_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx7_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

#if CAN_NUM_OBJ >= 8
                case 8:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx8_data[1] = CAN0DATH;
                    can_rx8_data[0] = CAN0DATL;
                    can_rx8_data[3] = CAN0DATH;
                    can_rx8_data[2] = CAN0DATL;
                    can_rx8_data[5] = CAN0DATH;
                    can_rx8_data[4] = CAN0DATL;
                    can_rx8_data[7] = CAN0DATH;
                    can_rx8_data[6] = CAN0DATL;
                    if(can_rx8_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx8_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

#if CAN_NUM_OBJ >= 9
                case 9:   /* RX object */
                    CAN0ADR = IF2DATA1;
                    can_rx9_data[1] = CAN0DATH;
                    can_rx9_data[0] = CAN0DATL;
                    can_rx9_data[3] = CAN0DATH;
                    can_rx9_data[2] = CAN0DATL;
                    can_rx9_data[5] = CAN0DATH;
                    can_rx9_data[4] = CAN0DATL;
                    can_rx9_data[7] = CAN0DATH;
                    can_rx9_data[6] = CAN0DATL;
                    if(can_rx9_flag)  // already set indicates an overrun
                        can_overrun_cnt++;
                    can_rx9_flag = 1;         /* set New_Msg */
                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    break;
#endif

            }
        }
        else{  /* no more interrupts to service */
            break;
        }
    }
    // Restore orig ADDR value so main routines aren't confused...
    CAN0ADR = old_can0addr;

//    P2_5_BLIP = 0;
}



/*
|-----------------------------------------------------------------
|  CAN_DECODE_TM11()  -   Decode TM11 message
|
|  This routine is called whenever a new TM11 message is
|  received from the master.   The message is decoded
|  and processes accordingly.
|
|  TM11 message comes from the master CPU to control
|  the Motor#1's motions.   It must be received periodically
|  otherwise a timeout will occur and all motions must
|  be stopped.
|
|  TM11 Packet Summary:
|     byte 0:  Motion Mode
|     byte 1:  Velocity Command
|     byte 2:  Debug Selector
|     byte 3:  GoTo Position, LSB
|     byte 4:  GoTo Position, MSB
|     byte 5:  Control Flags
|     byte 6:  reserved
|     byte 7:  reserved
|
|  Packet Format:
|     Byte 0:  Motion Command
|         bit 0.0 [0x01]:  Motion CMD.0
|         bit 0.1 [0x02]:  Motion CMD.1
|         bit 0.2 [0x04]:  Motion CMD.2
|         bit 0.3 [0x08]:  Motion CMD.3
|         Bits 0.3-0.0 form a 4-bit mode command:
|               0 [0x00] = CMD_OFF         All Off
|               1 [0x01] = CMD_STOP        Stop
|               2 [0x02] = CMD_RUN         GoTo Position
|               8 [0x08] = CMD_PWM         Motor PWM (Test Mode)
|               9 [0x09] = CMD_CYCLE       AutoCycle (Test Mode)
|                 (all other states are reserved)
|
|         bit 0.4 [0x10]:  reserved
|         bit 0.5 [0x20]:  reserved
|         bit 0.6 [0x40]:  reserved
|         bit 0.7 [0x80]:  reserved
|
|     Byte 1:  Command Velocity
|         bits 1.7-1.0 form a 8-bit unsigned value
|         which represents the desired motor speed in PWM
|         units.   Usefull range is 0..255
|
|     Byte 2:  Debug Value Selector
|         bit 2.0 [0x01]:  Reserved
|         bit 2.1 [0x02]:  Reserved
|         bit 2.2 [0x04]:  Reserved
|         bit 2.3 [0x08]:  Reserved
|
|         bit 2.4 [0x10]:  DBG_VAL_SEL.0
|         bit 2.5 [0x20]:  DBG_VAL_SEL.1
|         bit 2.6 [0x40]:  DBG_VAL_SEL.2
|         bit 2.7 [0x80]:  DBG_VAL_SEL.3
|         Bits 2.7-2.4 form a 4-bit value which selects which of several
|         values to send in CA2 CAN pkt for debug value.
|
|     Byte 3:  GoTo Position, LSB
|     Byte 4:  GoTo Position, MSB
|         bits 4.7-3.0 form a 16-bit 2's compliment integer value
|         which represents the desired GoTo position in mm.
|         The range 32767 to -32768 mm.
|
|     Byte 5:  Control Flags
|         bit 5.0 [0x01]:  Emergency Stop
|                     0 = normal, motions allowed
|                     1 = ALL STOP (emergency)
|
|         bit 5.1 [0x02]:  Drive Enable
|                     0 = no motions allowed
|                     1 = normal motions allowed
|
|         bit 5.2 [0x04]:  Travel Limit Bypass
|                     0 = normal, stop at travel limits
|                     1 = bypass travel limits (used for CAL mode)
|
|         bit 5.3 [0x08]:  Reserved
|
|         bit 5.4 [0x10]:  Simulation Mode
|                     0 = normal, motions allowed
|                     1 = simulate motions, no power
|
|         bit 5.5 [0x20]:  Software Reset
|                     0 = normal
|                     1 = execute software reset (0->1)
|
|         bit 5.6 [0x40]:  Reserved
|         bit 5.7 [0x80]:  Reserved
|
|     Byte 6:  Reserved (0x00 will be sent)
|
|     Byte 7:  Reserved (0x00 will be sent)
|
|-----------------------------------------------------------------
*/
void can_decode_tm11(void)
{
    xdata BYTE btemp;
    xdata int  itemp;

    static xdata BYTE last_user_vel_11 = 0x00;
    static xdata int  last_user_pos_11 = 0;
    static xdata BYTE last_control_flags_11 = 0;

    /* Command Velocity */
    btemp = can_rx2_data[1];  /* 0..255 */
    if(btemp != last_user_vel_11){
        set_mtr_user_vel(0, btemp);
        last_user_vel_11 = btemp;
    }

    /* debug value selector (for MC11) */
    mtr1_st[MTR_DBG_SEL] = can_rx2_data[2] >> 4;

    /* Goto Position */
    itemp = can_rx2_data[3] | (int)can_rx2_data[4]<<8;
    if(itemp != last_user_pos_11){
        set_mtr_user_pos(0, itemp);
        last_user_pos_11 = itemp;
    }

    /* Control Flags */
    if(can_rx2_data[5] != last_control_flags_11){
        /* update only bits which have changed */
        btemp = can_rx2_data[5] ^ last_control_flags_11;
        if(btemp & 0x01){  /* ESTOP changed? */
            set_estop(can_rx2_data[5] & 0x01);
        }
        if(btemp & 0x02){  /* Drive Enable changed? */
            set_drv_en(can_rx2_data[5] & 0x02);
        }
        if(btemp & 0x04){  /* Travel Limit Bypass Changed? */
            set_lmt_bypass(can_rx2_data[5] & 0x04);
        }
        if(btemp & 0x08){  /* Service Mode Changed? */
            set_service_mode(can_rx2_data[5] & 0x08);
        }
        if(btemp & 0x10){  /* Simulation Mode Changed? */
            set_sim_mode(can_rx2_data[5] & 0x10);
        }
        if(btemp & 0x20){  /* Software reset Changed? */
            if(can_rx2_data[5] & 0x20)
                do_sw_reset();
        }
        last_control_flags_11 = can_rx2_data[5];
    }

    /* Motion CMD */
    // Note: Set CMD after setting Goto and Vel to so motions will be sure
    //       to start with full set.
    btemp = can_rx2_data[0] & 0x0F;  /* Mode CMD */
    if(btemp != mtr1_st[MTR_USER_CMD]){
        set_mtr_user_cmd(0, btemp);
    }

}




/* TM21 is same as TM11 except for motor's axis */
void can_decode_tm21(void){

    xdata BYTE btemp;
    xdata int  itemp;

    static xdata BYTE last_user_vel = 0x00;
    static xdata int  last_user_pos = 0;
    static xdata BYTE last_control_flags = 0;


    /* Command Velocity */
    btemp = can_rx3_data[1];  /* 0..255 */
    if(btemp != last_user_vel){
        set_mtr_user_vel(1, btemp);
        last_user_vel = btemp;
    }

    /* debug value selector (for MC21) */
    mtr2_st[MTR_DBG_SEL] = can_rx3_data[2] >> 4;

    /* Goto Position */
    itemp = can_rx3_data[3] | (int)can_rx3_data[4]<<8;
    if(itemp != last_user_pos){
        set_mtr_user_pos(1, itemp);
        last_user_pos = itemp;
    }

    /* Control Flags */
    if(can_rx3_data[5] != last_control_flags){
        /* update only bits which have changed */
        // Note: only override locally set modes when these bits change..
        btemp = can_rx3_data[5] ^ last_control_flags;
        if(btemp & 0x01){  /* ESTOP changed? */
            set_estop(can_rx3_data[5] & 0x01);
        }
        if(btemp & 0x02){  /* Drive Enable changed? */
            set_drv_en(can_rx3_data[5] & 0x02);
        }
        if(btemp & 0x04){  /* Travel Limit Bypass Changed? */
            set_lmt_bypass(can_rx3_data[5] & 0x04);
        }
        if(btemp & 0x08){  /* Service Mode Changed? */
            set_service_mode(can_rx3_data[5] & 0x08);
        }
        if(btemp & 0x10){  /* Simulation Mode Changed? */
            set_sim_mode(can_rx3_data[5] & 0x10);
        }
        if(btemp & 0x20){  /* Software reset Changed? */
            if(can_rx3_data[5] & 0x20)
                do_sw_reset();
        }
        last_control_flags = can_rx3_data[5];
    }

    /* Motion CMD */
    // Note: Set CMD after setting Goto and Vel to so motions will be sure
    //       to start with full set.
    btemp = can_rx3_data[0] & 0x0F;  /* Mode CMD */
    if(btemp != mtr2_st[MTR_USER_CMD]){
        set_mtr_user_cmd(1, btemp);
    }
}

#if CAN_EVENT_MSG
/*
|------------------------------------------------------------------------
|  CAN_DECODE_TM_CMD()  -   Decode TM12 or TM22 CAN messages from TM
|
|  This routine will decode and process Event messages
|  from TM12 CAN packets.   These messages are
|  received from the MCPU to execute infrequent
|  tasks.    Each command packet received will result
|  in a MC12 response packet being sent.
|
|  The format of a command packet is:
|    byte 0:   Command Value
|    byte 1:   Subcommand value
|    byte 2:   Value #1, LSB
|    byte 3:   Value #1, MSB
|    byte 4:   Value #2, LSB
|    byte 5:   Value #2, MSB
|    byte 6:   Value #3, LSB
|    byte 7:   Value #3, MSB
|
|  Command Types:
|    00    No Operation - echo back data values
|    01    Reset - Execute software reset
|    02    Get Software Version
|    10    Get Motor Parameter
|    11    Set Motor Parameter
|    40    Set Motor Position (set CAL)
|    41    Get Home Delta
|    81    Set NV Configuration Parameter
|    82    Get NV Configuration Parameter
|    83    Load NV Configuration Defaults
|
|  Subcommand and data values vary according to the command type.
|
|  Command 01 - NOP
|  ---------------------------
|  Command Pkt:
|    byte 0:   00
|    byte 1:   data 1
|    byte 2:   data 2
|    byte 3:   data 3
|    byte 4:   data 4
|    byte 5:   data 5
|    byte 6:   data 6
|    byte 7:   data 7
|
|  Response:
|    byte 0:   00
|    byte 1:   data 1 (echo)
|    byte 2:   data 2 (echo)
|    byte 3:   data 3 (echo)
|    byte 4:   data 4 (echo)
|    byte 5:   data 5 (echo)
|    byte 6:   data 6 (echo)
|    byte 7:   data 7 (echo)
|
|  Command 01 - Reset
|  ---------------------------
|  Command Pkt:
|    byte 0:   01
|    byte 1:   00
|    byte 2:   AA    must be AA
|    byte 3:   55    must be 55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   01
|    byte 1:   00
|    byte 2:   AA
|    byte 3:   55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|  Response packet is sent prior to reset execution.
|
|  Command 02 - Get Software Version
|  ---------------------------------
|  Command Pkt:
|    byte 0:   02
|    byte 1:   00
|    byte 2:   00
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   02
|    byte 1:   00
|    byte 2:   Minor Revision Code: 8-bit integer value: YY=0-99
|    byte 3:   Major Revsion
|              bits 3.3-3.0: Major revision code: X=0-9
|              bits 3.7-3.4: reserved
|    byte 4:   LSB of YMD code
|    byte 5:   MSB of YMD code
|              bits 5.7-5.1 = Year, 7-bit integer, with base year 2000:
|                             0=2000 1=2001, 127=2127
|              bits 5.0-4.5 = Month, 4-bit integer:
|                             1=Jan.. 12=Dec
|              bits 4.4-4.0 = Day of Month, 5-bit integer
|                             1=day #1,  31=day #31
|    byte 6:   LSB of unit serial number
|    byte 7:   MSB of unit serial number
|
|  Command 81 - Set Configuration Parameter
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   81  - set config parameter
|    byte 1:   00
|    byte 2:   parameter number (0..63)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   81 - Report updated config value
|    byte 1:   00
|    byte 2:   Parameter number (0..63)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Command 10 - Get MTR Parameter
|  ------------------------------
|  Command Pkt:
|    byte 0:   10  - get Motor parameter
|    byte 1:   0
|    byte 2:   parameter number (0..63)
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   10 - Report current Motor value
|    byte 1:   00
|    byte 2:   Parameter number (0..63)
|    byte 3:   00
|    byte 4:   Current Parameter Value, LSB
|    byte 5:   Current Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|   (See table below for values)
|
|  Command 11 - Set MTR Parameter
|  ------------------------------
|  Command Pkt:
|    byte 0:   11  - set Motor parameter
|    byte 1:   0
|    byte 2:   parameter number (0..63)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   11 - Report current Motor value
|    byte 1:   00
|    byte 2:   Parameter number (0..63)
|    byte 3:   00
|    byte 4:   Current Parameter Value, LSB
|    byte 5:   Current Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|   (See table below for values)
|
|  Command 40 - Set Motor Position
|  -------------------------------
|  Command Pkt:
|    byte 0:   40  - set Motor position
|    byte 1:   0
|    byte 2:   New Position, LSB
|    byte 3:   New Position, MSB
|    byte 4:   Home CAL Flag (1=Update Home CAL)
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   40 - Report Motor Position Set
|    byte 1:   00
|    byte 2:   New Position, LSB
|    byte 3:   New Position, MSB
|    byte 4:   Home CAL Flag (1=Home CAL was updated)
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Command 41 - Get Home Delta
|  -------------------------------
|  Command Pkt:
|    byte 0:   41  - Get Home Delta
|    byte 1:   00
|    byte 2:   00
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   41 - Report Home Delta
|    byte 1:   00
|    byte 2:   Home Sensor Delta Position, LSB (ecnts)
|    byte 3:   Home Sensor Delta Position, MSB (ecnts)
|    byte 4:   Home Sensor Delta Position, LSB (mm/0.1Deg)
|    byte 5:   Home Sensor Delta Position, MSB (mm/0.1Deg)
|    byte 6:   00
|    byte 7:   00
|
|  Command 82 - Get Configuration Parameter
|  ----------------------------------------
|  Command Pkt:
|    byte 0:   82  - get config parameter
|    byte 1:   0 = current value, 1 = default value
|    byte 2:   parameter number (0..63)
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   82 - Report current config value
|    byte 1:   0 = current value, 1 = default value
|    byte 2:   Parameter number (0..63)
|    byte 3:   00
|    byte 4:   Current Parameter Value, LSB
|    byte 5:   Current Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Command 83 - Load NV defaults into NV
|  -------------------------------------
|  Command Pkt:
|    byte 0:   83
|    byte 1:   00
|    byte 2:   AA    must be AA
|    byte 3:   55    must be 55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   83
|    byte 1:   00
|    byte 2:   AA
|    byte 3:   55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|
|
|------------------------------------------------------------------------
*/
void can_decode_tm_cmd(BYTE ax)   // 0x01=MTR1, 0x02=MTR2
{

    xdata BYTE cmd, subcmd, btemp;
    xdata int data1, data2, data3;
    xdata BYTE *tm_can_rx_data;

    if (ax==0x01)  // motor 1
        tm_can_rx_data = can_rx4_data;
    else   // motor 2
        tm_can_rx_data = can_rx5_data;

    cmd    = tm_can_rx_data[0];
    subcmd = tm_can_rx_data[1];
    data1  = tm_can_rx_data[2] + (tm_can_rx_data[3] << 8);
    data2  = tm_can_rx_data[4] + (tm_can_rx_data[5] << 8);
    data3  = tm_can_rx_data[6] + (tm_can_rx_data[7] << 8);

    if((BYTE)mtr1_st[GBLp_DB_PRT] & DBPRT_TM_04) {
        if (motor1_online) {
            if (ax==0x01)   btemp = rotsw + rotsw - 0x01;
            else            btemp = rotsw + rotsw;
            W();printf("\nTM%bd2 cmd:%02bXh sub:%02bXh  Val1:% 5d[%04X]",
                            btemp, cmd, subcmd, data1, data1);
        }
        else {
            W();printf("\nTM%bd2 cmd:%02bXh sub:%02bXh  Val1:% 5d[%04X]",
                            ax, cmd, subcmd, data1, data1);
        }
        W();printf(" Val2:% 5d[%04X] Val3:% 5d[%04X]", data2, data2, data3, data3);
   }

    switch(cmd){
        case 0x00:  /* NOP with echo */
            break;

        case 0x01:   /* Reset */
            if((data1 == 0x55AA) /* security code? */
               && (service_mode)){  // Must be in Service Mode (V0.27)
                sw_rst_flg = 1;  /* do reset from main loop - after TX complete */
            }
            else {
                subcmd = 0xFF;   // return FAILED
            }
            break;

        case 0x02:   /* get SW Version */
            if (Version_Major > 0x09)
                data1 = Version_Minor | 0x0900;  /* Ver = 9.yy where yy=00-99 */
            else
                data1 = Version_Minor   /* 0-99 */
                       | ((Version_Major & 0x0F)<<8); /* 0..9 */
            data2 = (Version_Day & 0x1F)          /* day   #1..31*/
                   | ((Version_Month & 0x0F)<<5)  /* month #1..12 */
                   | ((Version_Year & 0x7F)<<9);  /* year 2000 + #00..127 */
            data3 = config[CFG_SERNO];
            break;

        case 0x11:   /* Set Motor Control Parameter */
          //if(tm_can_rx_data[2] < MTR_PARAMETER_SIZE-1){
            if(data1 < MTR_PARAMETER_SIZE-1){
                mtr_cfg_data_from_TM = data2;
                btemp = (BYTE)data1;
                if (ax==0x01)
                    update_mtr_run_param(btemp);        //Motor#1 control parameter
                else
                    update_mtr_run_param(0x80 | btemp); //Motor#2 control parameter
            }
            /* fall thru to next cmd for response */

        case 0x10:   /* Get Motor Control Parameter */
            if (tm_can_rx_data[2] < MTR_PARAMETER_SIZE-1) {
                tm_can_rx_data[2] += (BYTE)MTR_CFG_DAT_LOC_BASE;
                if (ax==0x01)
                    data2 = mtr1_st[tm_can_rx_data[2]];
                else
                    data2 = mtr2_st[tm_can_rx_data[2]];
            }
            else
                data2 = 0;
            data3 = 0;
            break;

        case 0x40:   /* Set Motor Position */
            if(service_mode){  // Must be in Service Mode (V0.27)
                if (ax==0x01) {
                    CAN_cmd_rxed_for_mtr1 = 1;
                    if (data2)
                        CAN_update_mtr1_home_pos = 1;
                    get_ew_cnt_from_M1_pos(data1);
                }
                else {
                    CAN_cmd_rxed_for_mtr2 = 1;
                    if (data2)
                        CAN_update_mtr2_home_pos = 1;
                    get_ew_cnt_from_M2_pos(data1);
                }
            }
            else {
                subcmd = 0xFF;   // return FAILED
            }
            break;

        case 0x41:   /* Get Home Delta */
            if (ax==0x01) {
                data1 = mtr1_st[MTR_HOME_POS_SHIFT];  /* Ecnts */
                home_update_mtr1 = 0;
            }
            else {
                data1 = mtr2_st[MTR_HOME_POS_SHIFT];  /* Ecnts */
                home_update_mtr2 = 0;
            }
            data2 = calc_pos_mm(ax-1, data1);  /* mm units */
            data3 = 0;
            break;


        case 0x81:   /* Set Config Parameter */
            if((tm_can_rx_data[2] < CONFIG_SIZE-1)  /* SERNO @63 not allowed */
               && (service_mode)){  // Must be in Service Mode (V0.27)
                config[tm_can_rx_data[2]] = data2;
                W();cfg_save();
                update_mtr_run_param(0xFF); // Update all motor run-time parameters with config[].
            }
            else {
                subcmd = 0xFF;   // return FAILED
                break;
            }
            /* fall thru to next cmd for response */

        case 0x82:   /* Get Config Parameter */
            if(tm_can_rx_data[2] < CONFIG_SIZE){
                if(subcmd == 0)  /* current config[] value */
                    data2 = config[tm_can_rx_data[2]];
                else   /* report default value */
                    data2 = cfg_def[tm_can_rx_data[2]];
            }
            else
                data2 = 0;
            data3 = 0;
            break;

        case 0x83:   /* Load config default values into NV memory */
            if((data1 == 0x55AA)  /* security code? */
               && (service_mode)){  // Must be in Service Mode (V0.27)
                W();printf("\nLoading CONFIG defaults...");
                for(btemp=0; btemp<CONFIG_SIZE-1; btemp++)//Don't update SERIAL_NUM in NV memory.
                    config[btemp] = cfg_def[btemp];
                W();cfg_save();  /* copy to FLASH sector */
            }
            else {
                subcmd = 0xFF;   // return FAILED
            }
            break;

        default:  /* all other cmds just echo */
            break;
    }


    if((BYTE)mtr1_st[GBLp_DB_PRT] & DBPRT_MC_08) {
        if (motor1_online) {
            if (ax==0x01)   btemp = rotsw + rotsw - 0x01;
            else            btemp = rotsw + rotsw;
            W();printf("\nMC%bd2 resp:%02bXh sub:%02bXh  Val1:% 5d[%04X]",
                            btemp, cmd, subcmd, data1, data1);
        }
        else {
            W();printf("\nMC%bd2 resp:%02bXh sub:%02bXh  Val1:% 5d[%04X]",
                            ax, cmd, subcmd, data1, data1);
        }
        W();printf(" Val2:% 5d[%04X] Val3:% 5d[%04X]", data2, data2, data3, data3);
    }

    /* format data to send - often echo of what we received */
    can_tx_data[0] = cmd;
    can_tx_data[1] = subcmd;
    can_tx_data[2] = LOWBYTE(data1);
    can_tx_data[3] = HIGHBYTE(data1);
    can_tx_data[4] = LOWBYTE(data2);
    can_tx_data[5] = HIGHBYTE(data2);
    can_tx_data[6] = LOWBYTE(data3);
    can_tx_data[7] = HIGHBYTE(data3);

    /* send response */
    if (ax==0x01)
        can_send(MC12_can_id);
    else
        can_send(MC22_can_id);
}
#endif

/*
|-------------------------------------------------------
|  CAN_SEND_MC11()  -   send Status of Motor#1
|
|  This routine will format and send the CAMP primary
|  status packet.   Typicaly this is executed every 50msec.
|
|  Packet Summary:
|     byte 0:  Motor Mode
|     byte 1:  AMP State
|     byte 2:  Position, LSB
|     byte 3:  Position, MSB
|     byte 4:  Error Code
|     byte 5:  GPIO, Sensors
|     byte 6:  Debug Value, LSB
|     byte 7:  Debug Value, MSB
|
|  Packet Format:
|     Byte 0:  Motor Mode
|         bit 0.0 [0x01]:  Motion Mode.0
|         bit 0.1 [0x02]:  Motion Mode.1
|         bit 0.2 [0x04]:  Motion Mode.2
|         bit 0.3 [0x08]:  Motion Mode.3
|            Bits 3..0 form a 4-bit Motion Mode value encoded as follows:
|               0 [0x00] = INIT_MODE       Amp is initializing
|               1 [0x01] = OFF_MODE        Motor OFF, Lift Down, Brake OFF
|               2 [0x02] = STOP_MODE       Motor OFF, Lift UP, Brake OFF
|               3 [0x03] = RUN_MODE        Motor ON, Lift UP, Brake OFF
|               9 [0x09] = FAULT_MODE      Disabled due to fault
|                 (all other states are reserved)
|
|         bit 0.4 [0x10]:  Error
|                     0 = no error, normal
|                     1 = stopped due to error
|
|         bit 0.5 [0x20]:  In Motion
|                     0 = motor is stopped
|                     1 = motor is moving
|
|         bit 0.6 [0x40]:  Amp On
|                     0 = Amp power is off
|                     1 = Amp power is ON
|
|         bit 0.7 [0x80]:  In Position
|                     0 = Motor has not achieved desired position
|                     1 = Motor is at desired position
|
|     Byte 1:  Amp Status
|         bit 1.0 [0x01]:  High Limit
|                     0 = Normal
|                     1 = Motor has stopped at High Travel Limit
|
|         bit 1.1 [0x02]:  Low Limit
|                     0 = Normal
|                     1 = Motor has stopped at Low Travel Limit
|
|         bit 1.2 [0x04]:  High Limit Zone
|                     0 = Normal
|                     1 = Motor is near High Travel Limit
|                         (slow down zone active)
|
|         bit 1.3 [0x08]:  Low Limit Zone
|                     0 = Normal
|                     1 = Motor is near Low Travel Limit
|                         (slow down zone active)
|
|         bit 1.4 [0x10]:  Motor Power Status
|                     0 = 24V Motor Power is too low
|                     1 = 24V Motor Power is OK
|
|         bit 1.5 [0x20]:  Home Sensor Switch
|                     0 = Home sensor is off
|                     1 = Home sensor is on
|
|         bit 1.6 [0x40]:  Reserved
|         bit 1.7 [0x80]:  Reserved
|
|     Byte 2:  LSB of Motor Position
|     Byte 3:  MSB of Motor Position
|         Bytes 2 and 3 form a 16-bit 2's compliment signed integer
|         value which represents the current position of the motor,
|         typically in 0.1mm increments.
|         Range:  -32768 to +32767
|
|     Byte 4:  Error Code
|         Byte 4 holds a code for the highest priority error currently
|         active.  0  none, 1..254 = error.
|         {all error codes are TBD}
|
|     Byte 5:   Amp Misc.
|         Byte 5 holds Misc.Status data
|         bit 5.0 [0x01]:  Home Sensor Event
|                     0 = home sensor not update
|                     1 = Home sensor data update occured, and
|                         delta value is ready to send via TM11 cmd 41
|                         Note: Cleared on read via cmd 41
|
|         bit 5.1 [0x02]:  reserved
|         bit 5.2 [0x04]:  reserved
|         bit 5.3 [0x08]:  reserved
|         bit 5.4 [0x10]:  reserved
|         bit 5.5 [0x20]:  reserved
|         bit 5.6 [0x40]:  reserved
|         bit 5.7 [0x80]:  reserved
|
|     Byte 6:  Diagnostic Value, LSB
|     Byte 7:  Diagnostic Value, MSB
|         16-bit value can be one of several diagnostic values, as seleced
|         in M41.
|
|             sel   Use
|           ----------------------------------------
|              0    Board Temp, 0-255 Deg C
|              1    Heat Sink Temp, 0-255 Deg C
|              2    Mtr Vel, mm/5msec
|              3    PWM Cmd (+/-255)
|              4    Drive Mtr Current, (adc)
|              5    Accumulated Motor Current (adc)
|              6    Motor Errors (bit mask)
|              7    24V supply (x0.1v)
|              8    24V Motor supply (x0.1v)
|              9    CPLD MSB:stat, LSB:cntrl (bit mask)
|             10    Mtr position (ecnts)
|             11    Home Sensor Delta on last update (ecnts)
|             12    Home Sensor Delta on last update (0.1mm)
|
|  Notes:
|   1)  Because some values to be sent are volatile and could
|       change spontaneously, this routine should be called from
|       the same thread as the motor control task (either main loop
|       or timer interrupt).
|-------------------------------------------------------
*/
void can_send_mc11(void)
{

    int itemp;

    can_tx_data[0] = LOWBYTE(mtr1_st[MTR_STATUS]);
    can_tx_data[1] = HIGHBYTE(mtr1_st[MTR_STATUS]);

    can_tx_data[2] = LOWBYTE(mtr1_st[MTR_POS_MM]);
    can_tx_data[3] = HIGHBYTE(mtr1_st[MTR_POS_MM]);

    can_tx_data[4] = LOWBYTE(mtr1_st[MTR_ERR_CODE]);
    can_tx_data[5] = 0x00;  // Reserved.
    if(home_update_mtr1)
        can_tx_data[5] |= 0x01;  // Home Update Event

    /* get requested debug value */
    switch(mtr1_st[MTR_DBG_SEL]){           // Values range from 0 to 15
        case 0:  /* board temperature */
            itemp = btemp_degc;
            break;
        case 1: /* heat sink temperature */
            itemp = hs_temp_degc;
            break;
        case 2:  /* Mtr Vel (encoder counts/50msec) */
            itemp = mtr1_st[MTR_VEL_EC_P_50MS];
            break;
        case 3:  /* PWM Cmd */
            itemp = mtr1_st[MTR_PWM_CMD];
            break;
        case 4:  /* Motor Current (adc) */
            itemp = mtr1_st[MTR_I];
            break;
        case 5:  /* Accumulated Motor Current (adc) */
            itemp = mtr1_st[MTR_I_ACCUM];
            break;
        case 6:  /* Motor Errors (16-bit) */
            itemp = mtr1_st[MTR_ERRORS];
            break;
        case 7: /* Circuit's 24V Monitor */
            itemp = mon_24;
            break;
        case 8: /* Motor's 24V Monitor */
            itemp = mon_24m;
            break;
        case 9: /* Mtr1's CPLD registers: Status(MS byte) and Control (LS byte) */
            itemp  = M1_stat;  itemp = (itemp << 8) & 0xFF00;
            itemp |= M1_cntl_r;
            break;
        case 10:  /* Motor#1's Position in Encoder Counts */
            itemp = mtr1_st[MTR_POS_EC];
            break;
        case 11:  /* Motor#1's Home Delta Shift (Ecnts) */
            itemp = mtr1_st[MTR_HOME_POS_SHIFT];
            break;
        case 12:  /* Motor#1's Home Delta Shift (x0.1mm) */
            itemp = calc_pos_mm(0, mtr1_st[MTR_HOME_POS_SHIFT]);  /* new position */
            break;
        default:
            itemp = 0;
            break;
    }

    can_tx_data[6] = LOWBYTE(itemp);
    can_tx_data[7] = HIGHBYTE(itemp);
    can_send(MC11_can_id);
}

/* Same format as MC11 */
void can_send_mc21(void)
{
    int itemp;

    can_tx_data[0] = LOWBYTE(mtr2_st[MTR_STATUS]);
    can_tx_data[1] = HIGHBYTE(mtr2_st[MTR_STATUS]);

    can_tx_data[2] = LOWBYTE(mtr2_st[MTR_POS_MM]);
    can_tx_data[3] = HIGHBYTE(mtr2_st[MTR_POS_MM]);

    can_tx_data[4] = LOWBYTE(mtr2_st[MTR_ERR_CODE]);
    can_tx_data[5] = 0x00;  // Reserved.
    if(home_update_mtr2)
        can_tx_data[5] |= 0x01;  // Home Update Event

    /* get requested debug value */
    switch(mtr2_st[MTR_DBG_SEL]){           // Values range from 0 to 15
        case 0:  /* board temperature */
            itemp = btemp_degc;
            break;
        case 1: /* heat sink temperature */
            itemp = hs_temp_degc;
            break;
        case 2:  /* Mtr Vel (encoder counts/50msec) */
            itemp = mtr2_st[MTR_VEL_EC_P_50MS];
            break;
        case 3:  /* PWM Cmd */
            itemp = mtr2_st[MTR_PWM_CMD];
            break;
        case 4:  /* Drive Motor Current (adc) */
            itemp = mtr2_st[MTR_I];
            break;
        case 5:  /* Accumulated Motor Current (adc) */
            itemp = mtr2_st[MTR_I_ACCUM];
            break;
        case 6:  /* Motor Errors (16-bit) */
            itemp = mtr2_st[MTR_ERRORS];
            break;
        case 7: /* Circuit's 24V Monitor */
            itemp = mon_24;
            break;
        case 8: /* Motor's 24V Monitor */
            itemp = mon_24m;
            break;
        case 9: /* Mtr2's CPLD registers: Status(MS byte) and Control (LS byte) */
            itemp  = M2_stat;  itemp = (itemp << 8) & 0xFF00;
            itemp |= M2_cntl_r;
            break;
        case 10:  /* Motor#2's Position in Encoder Counts */
            itemp = mtr2_st[MTR_POS_EC];
            break;
        case 11:  /* Motor#2's Home Delta Shift (ecnts) */
            itemp = mtr2_st[MTR_HOME_POS_SHIFT];
            break;
        case 12:  /* Motor#1's Home Delta Shift (x0.1mm) */
            itemp = calc_pos_mm(1, mtr2_st[MTR_HOME_POS_SHIFT]);  /* new position */
            break;
        default:
            itemp = 0;
            break;
    }
    can_tx_data[6] = LOWBYTE(itemp);
    can_tx_data[7] = HIGHBYTE(itemp);
    can_send(MC21_can_id);
}


/*
 |----------------------------------------------------------------------------
 |   CAN_SHOW_STAT()   -   show CAN debug status data
 |
 |   This routine can be called by the applications debug routines
 |   to dump the status of the CAN periperal on the debug port.   Each
 |   message object configured will also be shown.
 |--------------------------------------------------------------------------
 */
void can_show_stat(void)
{
    BYTE i, j;
    WORD arb;
    WORD mask;
    WORD ctrl;

    W();printf("\n** CAN Status ** ");
    W();printf("\nCANSTA:%02bX CANCN:%02bX rx_pkt_cnt:%5u tx_pkt_cnt:%5u ovrrun:%bd",
                    can_stat, CAN0CN, rx_pkt_cnt, tx_pkt_cnt, can_overrun_cnt);
    W();printf("\ncan_timer:%3bu tx_bsy:%bd  ", can_timer, (BYTE)can_tx_busy);

    /* show any configured message object */
    for(i=1; i<=CAN_NUM_OBJ; i++){
        SFRPAGE = CAN0_PAGE;   // CAN register page (1)

        // read back message object
        CAN0ADR = IF1CMDMSK;
        CAN0DAT = 0x0073;  // Rd+Mask+Arb+Ctrl+DataA+DataB
        CAN0ADR = IF1CMDRQST;
        CAN0DATL = i;

        CAN0ADR = IF1ARB2;
        arb = CAN0DAT;
        if(arb & 0x8000){  /* MsgVal? */

            SFRPAGE = CAN0_PAGE;   // CAN register page (1) (printf hacks this below)
            CAN0ADR = IF1MSK2;
            mask = CAN0DAT;

            CAN0ADR = IF1MSGC;
            ctrl = CAN0DAT;  // msg ctrl
            can_tx_data[1] = CAN0DATH;
            can_tx_data[0] = CAN0DATL;
            can_tx_data[3] = CAN0DATH;
            can_tx_data[2] = CAN0DATL;
            can_tx_data[5] = CAN0DATH;
            can_tx_data[4] = CAN0DATL;
            can_tx_data[7] = CAN0DATH;
            can_tx_data[6] = CAN0DATL;

            // Print values (note SFRPAGE is reset by printf)
            W();printf("\nmsg:%2bd id:%03X", i, (arb >> 2) & 0x7FF);
            if(arb & 0x2000)
               printf(" TX");
            else
               printf(" RX");
            W();printf(" Msk:%03X", (mask >> 2) & 0x7FF);
            W();printf(" Mctrl:%04X", ctrl);
            for(j=0; j<8; j++){  /* 8 data bytes */
                W();printf(" %02bX", can_tx_data[j]);
            }
        }
        else{
            W();printf("\nMsg:%2bd arb:%04X", i, arb);
        }
    }
    W();printf("\n");
}


/* end dmc_can.c */

