/*
|========================================================================
|
|  DMC.C -  Dual Motor Controller
|
|  This is the "main" program for the DMC board
|    168-91-031
|
|  This board controls two small DC motors as well as associated
|  lift and lock mechanisms.
|
|  This board is used on the AccuRay Patient Table product.
|
|  Created:   7/29/03   S. Taylor
|  Updated:  12/31/08   S. Taylor
|
|  Tools:
|     Keil C-compiler, Cygnal IDE
|
|
|  ** Routines Included in this module **
|   MAIN()  -  main processing loop
|   INIT() - system initialization
|   TIMER0_ISR()  -  Timer 0 interrupt service routine
|   CP0_ISR()  -   Comparator 0 interrupt
|   WAIT_CP0()  - wait for 24V power to come up
|   NV_RESTORE()  -   restore special NV values from Flash
|   NV_SAVE()  -   save special NV values in Flash
|   NV_STORE()  -  store EW values in NV buffer
|   NV_ERASE()  -   Erase NV save buffer
|   SHOW_VERS()  - print program version string on debug port
|   DELAY() -  delay 10msec x N
|   ANALOG_INIT()  -  initialize Analog sub-systems
|   ADC0_CONVERT()  -  initiate an ADC conversion and return result
|   ADC2_CONVERT()  -  initiate an 8-bit ADC conversion and return result
|   V24_CNV - convert 8-bit ADC value to 24V scaled value
|   GET_EW_CNT_FROM_M1_POS() - Update encoder count from Motor1's position
|   GET_EW_CNT_FROM_M2_POS() - Update encoder count from Motor2's position
|   DO_SW_RESET()  -   execute software reset
|   DO_DEBUG_EXIT()  -  Exit to Boot Loader
|   SHUT_DOWN()  -   turn off everything
|   PSU_CHECKS()  -  check power supply monitors
|   GET_BOARD_TEMP()  -  read board temp. ADC and convert to DegC
|   FIRST_MOTOR_ID_WITH_CAN()  -  find motor ID from RotSw
|   print_for_T0isr_every_20ms()
|=========================================================================
*/

#include <stdio.h>       // printf...
#include <ctype.h>       // toupper...
#include "regf040.h"     // SFR declarations
#include "dmc_uart.h"     // UART.C routines
#include "dmc_can.h"      // CAN.C routines
#include "dmc_cfg.h"      // CFG routines

#define DMC_C           // We are inside DMC.C
#include "dmc.h"        // global defines
#include "dmc_hst.h"    // HS temp sensor convert table

#include "dmc_mtr.h"      // Motor routines


//  *** Global Values ***
bit  task_flg;     /* set every 10msec */

WORD xdata  old_mtr_status;
BYTE xdata  old_rotsw;

#if ENB_PWR_FAIL
void wait_cp0(void);
void nv_save(void);
void nv_store(void);
void nv_erase(void);
#endif

// *** Local Prototypes ***
void init(void);
void show_vers(void);
void delay(int dly);


/*
|-------------------------------------------
|     MAIN  -  main processing loop
|-------------------------------------------
*/
void main (void) {
    static xdata BYTE task_num = 0;
    static xdata BYTE sec_scaler = 0;
    static xdata BYTE MPRT_timer = 0x00;

    init();
    delay(20);          /* 200msec */
    BLINK_LED_N = 1;    // Turn off LED (was turned on in init() call)
    COM_LED_N = 1;      // Turn off LED (was turned on in init() call)
    sw_rst_flg = 0;

    motor1_online = first_motor_id_with_CAN();  // Reads rotsw
    W();
    show_serno();

#if ENB_PWR_FAIL
    /* Here we wait until 24V supply is fully up, then we enable the
     | power fail interrupt.   Supply has noise and ripple on it, so
     | here wait long enough to ensure it is clean.  Normally power
     | is already up (due to 20msec LED delay above), but check here
     | to be sure.
     */
    wait_cp0();     // wait for 24V fully up */
    nv_restore();   // Restore critical values saved in FLASH */
    /* after restore, then OK to enable save CP0 IRQ */
    EIE1 |= 0x10;   // Enable CP0 interrupt for power-fail servicing.
    EIP1 |= 0x10;   // CP0 interrupt has higher priority for power-fail servicing.
#endif


    while(1){
        W();                //ver0.19_#1  Strobe Watchdog timer.

        if (motor1_online)
            can_update();   /* update CAN task */

        /* Execute Software Reset if commanded */
        /* (first wait for CAN TX to complete) */
        if(sw_rst_flg && !can_tx_busy) {
            sw_rst_flg = 0;

            if(service_mode)  // only allowed in service mode
                do_sw_reset();
        }


        if(task_flg){   /* every 10msec */

            task_flg = 0;



            can_tmr_task(); /* time for CAN timer task */

            if (!MPRT_timer) {
                MPRT_axis_data = ~MPRT_axis_data;
                W();print_for_T0isr_every_20ms((BYTE)MPRT_axis_data);
                MPRT_timer = 0x01;
            }
            else
                MPRT_timer--;

            // Execute next task every 50msec.
            // space out the tasks to minimize loading
            // Care should be taken to ensure that each task
            // consumes less than 2msec each.
            task_num++;
            switch(task_num){
                case 1:
                    W();print_mtr_error_messages(1);    // Motor#1
                    W();print_mtr_debug_messages(1);
#if ENB_EVT_TEST
                // Watch for rising edges of HOME Sensor and 
                //  HOME_EVENT occurances - we should always get both.
                // 
                // If we see a rise in Home status, then we need to also
                // see an event occur within at least 10msec.
                //
                if(INT0_event_db2){  // Did Home Sensor Rise?
                    INT0_event_db3 = 1;   // delay 10msec
                    INT0_event_db2 = 0;
                }
                else if(INT0_event_db3){  // wait 10msec before check..
                    if(!INT0_event_db1){
                        W();printf("\nHome Fault Evcnt:%u HmCnt:%u", home_event_cnt, home_rise_cnt);
                        if(mtr1_st[MTR_USER_CMD] == CMD_RUN)
                            set_mtr_user_cmd(0, CMD_STOP);
                    }
                    INT0_event_db1 = 0;
                    INT0_event_db3 = 0;
                }
#endif
                    break;

                case 2:
                    W();print_mtr_error_messages(2);    // Motor#2
                    W();print_mtr_debug_messages(2);
                    break;

                case 3:
                  //life_cycle();
                    W();
                    psu_checks();
                    // If either axis is moving, reset timer
                    if ((mtr1_st[MTR_STATUS] & ST_IN_MOTION)
                      ||  (mtr2_st[MTR_STATUS] & ST_IN_MOTION)) {
                        motor_idling_time = 0;
                    }
                    // 30 secs after motions stop - save NV
                    if (timer_1sec_tick) {
                        timer_1sec_tick = 0;
                        if (motor_idling_time < mtr1_st[GBLp_POS_UPD_TMR]) {
                            motor_idling_time++;
                            if (motor_idling_time >= mtr1_st[GBLp_POS_UPD_TMR]) {
                                W();nv_store();    /* Save critical values in NV */
                                W();printf("\nMotor positions saved after idle time.");
                            }
                        }
                        // else stop timer
                    }
                    break;

                case 4:
                    motor1_online = first_motor_id_with_CAN();  // Reads rotsw
                    do_debug_menu();     /* Debug Menu */
                    break;

                case 5:
                    sec_scaler++;
                    if(sec_scaler >= 5){  /* every 250msec */
                        sec_scaler = 0;
                        if (!(config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIPS))
                            BLINK_LED_N = ~BLINK_LED_N; //Toggle LED 1/0 from main loop.

                    }   /* end 250msec tasks */

                    /* Board Temperature (processor die) */
                    btemp_degc = get_board_temp();
                    task_num = 0;
                    break;
            }
        }
    }
}


/*
|------------------------------------------------------------
|   INIT() - system initialization
|
|   This routine is called once immediately after wakeup to
|   initialize the processor and all required routines.
|
|------------------------------------------------------------
*/
void init(void){
    int  n;
    BYTE addr;


    IE = 0x00;          /* EA = 0 */

    // Disable Watchdog Timer.
  //WDTCN = 0x00;   //ver0.19_#1      Setup Watchdog timer.  WDTCN.4=0 to write WDTCN
  //WDTCN = 0x07;   //WDTCN[2-0]=7    Timeout_Interval = 43.7msec = 4^(3+7) * (1/24MHz)
                    //NOTE:           WDT is setup for maximum timeout interval by default.
    WDTCN = 0xDE;
    WDTCN = 0xAD;
    test_wdog_tmr_reset = 0;        //ver0.19_#1    Flag for testing wdog with 'W' cmd.

    // Disable all interrupts
    EIE1 = 0x00;
    EIE2 = 0x00;
    IP = 0x00;           /* all low priority */
    EIP1 = 0x00;
    EIP2 = 0x00;


    SFRPAGE = 0;
    RSTSRC = 0x02;      // enable VDDMON reset (add V0.29)

    //  Configure I/O pins
    SFRPAGE = CONFIG_PAGE;        //Port SFR's on Configuration page (0xF)
    P0MDOUT = 0xF5;   // 1=push-pull outputs:   P0.7(CEX1), P0.6(CEX0), P0.5(NSS),
                      //                        P0.4(MOSI), P0.2(SCK), P0.0(TX0)
                      // 0=open-drain/input:    P0.3(MISO), P0.1(RX0)
    P0 = 0xFF;        // All outputs high (or input)
    P1MDIN = 0x1F;    // 0=Analog Input: P1.7-P1.5
                      // 1=Digital I/O: P1.0(CP1),P1.1(CP2),P1.2(INT0/),P1.3(T3),P1.4(T3EX)
    P1MDOUT = 0x03;   // 0=open drain/input P1.4(T3EX), P1.3(T3), P1.2(INT0/)
                      // 1=push-pull output: P1.0(CP1), P1.1(CP2)
    P1 = 0xFC;        // outputs CP1=0, CP2=0; write HIGH to inputs; analog - don't care
    P2MDOUT = 0x00;   // 0=open-drain/inputs: P2.1(T4EX), P2.0(T4)
                      // 1=push-pull outputs: none
    P2MDIN = 0x03;    // 0=Analog Inputs: P2.7-P2.2
                      // 1=Digital I/O: P2.1-P2.0
    P2 = 0xFF;        // all inputs or don't care
    P3 = 0xFF;        // outputs SYSCLK=1, LED1=1, LED2=1; inputs pulled high
    P3MDIN = 0xFF;    // 0=Analog Inputs: none
                      // 1=Digital I/O: P3.7-P3.0
    P3MDOUT = 0x07;   // 0=open-drain/inputs: P3.7-P3.4(RSW3-RSW0), P3.3(5V_DIGITAL_MON)
                      // 1=push-pull outputs: P3.2(LED2), P3.1(LED1), P3.0(SYSCLK)

    //   Setup SPI between Cygnal 8051F041 and CPLD.
    SFRPAGE = SPI0_PAGE;   // SPI page (0)
    SPI0CN  = 0x0F;   // SPI enabled in 4-wire Single-Master Mode, (NSSMD1=1)
    SPI0CFG = 0x47;   // NSS_pin/=HIGH (NSSMD0=1) and SCK_pin=LOW when idle.
                      // SDI is sampled on SCK's 1st edge (rising edge).
//  SPI0CKR = 0x07;   // SCK rate is 1.5MHz = (SYSCLK/2)/(SPI0CKR+1) = 12MHz/8
//  SPI0CKR = 0x02;   // SCK rate is 4.0MHz = (SYSCLK/2)/(SPI0CKR+1) = 12MHz/3
    SPI0CKR = 0x01;   // SCK rate is 6.0MHz = (SYSCLK/2)/(SPI0CKR+1) = 12MHz/2

    //   Setup crossbar assignments to I/O.
    SFRPAGE = CONFIG_PAGE;        //Port SFR's on Configuration page (0xF)
    XBR0 = 0x16;      // enable: CEX0 + CEX1 + UART0EN + SPI0EN (Xbar assigns 4 pins)
    XBR1 = 0x85;      // enable: SYSCLK + INT0 + CP1
    XBR3 = 0x8B;      // enable: CTXOUT + CP2 + T3EX + T3
    // Enable Crossbar
    XBR2 = 0x58;      // enable: WeakPullup(0), XBAR_Enable, T4EX, T4

    //  Configure and switch to Crystal Oscillator
    SFRPAGE = CONFIG_PAGE;          // switch to config page to config oscillator
    OSCXCN = 0x67;                  // start external oscillator; 24.0 MHz Crystal
    for (n=0; n<255; n++);          // delay about 1ms
    while ((OSCXCN & 0x80) == 0);   // wait for OSC to stabilize
    CLKSEL |= 0x01;                 // switch to external oscillator

    /* Setup Time Based Interrupt
     |    1.0 msec
     |    Timer 0 in 16-bit mode 1
     |    clk=sysclk/4
     |
     |     10 msec: reload = 65536-[(24000000/4)*10e-3] = 65536-60000=5536
     |    1.0 msec: reload = 65536-[(24000000/4)*1e-3] = 65536-6000=59536
     */
    SFRPAGE = TIMER01_PAGE;   /* 0 */
    CKCON = 0x11; // Timer1.clk=sysclk, timer0.clk=sysclk/4
    TMOD = 0x21;  // Timer1=8-bit autoreload (mode2)
                  // Timer0=16-bit timer (mode1)
    TL0 = TH0 = 0xFF;  // immediate reload
    TR0 = 1;      // start timer 0
    ET0 = 1;      // Enable Timer 0 Interrupt

    // Setup Ext0 interrupt, active-low, edge-triggered, high priority.
    // ** Note: should this occur AFTER the mtr_init() below??? ***
    IE0 = 0;    // Clear pending interrupt flag.
    EX0 = 1;
    PX0 = 1;
    IT0 = 1;    // triggered by falling edge.

    M1_cntl_old=M2_cntl_old=0xFF; M1_cntl=M2_cntl=0x00; // Force update of CNTL regs

    COM_LED_N = 0;              // Turn on LED in init()
    BLINK_LED_N = 0;            // Turn on LED in init()

    init_uart();     /* setup UART for 19200 baud debug terminal */
#if USE_IRQ
    EA = 1;          /* at this point only UART is enabled */
#endif

    show_vers();    // Watchdog is strobed.


    cfg_init();      /* load config[] values */


    W();            //ver0.19_#1  Strobe Watchdog timer.
    analog_init();  //              Init Analog systems
    W();            //ver0.19_#1 Turn on Watchdog if configuration chooses to enable.
    can_init();     //              Init can task
    W();            //ver0.19_#1  Strobe Watchdog timer.
    mtr_init();     //              Init motor control


    SFRPAGE = LEGACY_PAGE;        //Port SFR's on  page (0x0)
    reset_trig_by_wdog = 0;
    addr = RSTSRC;                  //ver0.19_#1 Wdog Error
    if (addr & 0x02) {
        W();printf("\nPwrOn Reset   RSTSRC:%2.2BXh  ", addr);
    }
    else if (addr & 0x01) {
        W();printf("\nRSTpn Reset   RSTSRC:%2.2BXh  ", addr);
    }
    else if (addr & 0x08) {
        reset_trig_by_wdog = 1;     //ver0.19_#1 Wdog Error
        W();printf("\nW-Dog Reset   RSTSRC:%2.2BXh  ", addr);
    }
    else {
        W();printf("\nOther Reset   RSTSRC:%2.2BXh  ", addr);
    }

    if (WDTCN & 0x10) {
        W();printf("  Watchdog Is Enabled.");
    }
    else {
        W();printf("  Watchdog Is NOT Enabled.");
    }
    W();
    EA = 1;

    //
    // Interrupts:  CAN     CP0     Tmr0    Ext0
    // Priority:     0       1       0       1
    //
}


/*
|-------------------------------------------------------------------------
|  TIMER0_ISR()  -  Timer 0 interrupt service routine
|
|  This routine is called every 1 msec as a result of Timer0 overflow.
|
|-------------------------------------------------------------------------
*/
void Timer0_ISR (void) interrupt 1
{
    /* note: SFRPAGE automatically set to page 0 */
    TR0 = 0;    /* stop timer 0 */
    TH0 = HIGHBYTE(TIMER_1MS);  /* 1 msec */
    TL0 = LOWBYTE(TIMER_1MS);
    TR0 = 1;   /* start timer 0 */

    if (CALL_SET_MTR_MODE) {    // Only true during mtr_init() function call
        set_mtr_mode(0, MTR_INIT_MODE_0);
        set_mtr_mode(1, MTR_INIT_MODE_0);
        pwm_set(0, 0);
        pwm_set(1, 0);
        CALL_SET_MTR_MODE = 0;
    }

    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP2)
        BLINK_LED_N=0; //tmr0_isr

    SFRPAGE = 0x00;             // Port SFR's on page (0x0)
    // V0.30 - read stat registers before calling update_motor_position()
              rd_cpld(M1_STAT);
    M1_stat = rd_cpld(M2_STAT);
    M2_stat = rd_cpld(0x00);
    update_motor_position();    // Also polls for Motor Over-Current where CPx is true.
    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP2)
        BLINK_LED_N=1; //tmr0_isr

    if (M1_stat & STAT__7)
        hw_drv_en=1;
    else
        hw_drv_en=0; //ver0.18_#5  hardware flag

    if (!timer_1msec) {
        timer_1msec = 0x04;     // Timer_1msec must equal zero once every 5msec.
        timer_5msec_tick = ~timer_5msec_tick;
        if (timer_5msec_tick) {
            task_flg = 1;   /* Time for next 10msec task in main loop */
            timer++;        /* global 10msec ticker */
            timer_10msec++;
            if (timer_10msec==100) {
                timer_10msec = 0;
                timer_1sec_tick = 1;
            }
        }
        //
        //  Execute mtr_update(0) & mtr_update(1) separately and once per 5msec.
        //  mtr_update(1) will execute 2msec after execution of mtr_update(0).
        //
        if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP2)
            BLINK_LED_N=0; //mtr(0)
        mtr_update(0);
        if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP2)
            BLINK_LED_N=1; //mtr(0)
    }
    else {
        timer_1msec--;
        if (timer_1msec==0x02) {
            if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP2)
                BLINK_LED_N=0; //mtr(0)
            mtr_update(1);
            if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP2)
                BLINK_LED_N=1; //mtr(0)
        }
    }
    /* Update CPLD registers and PWM cmds */
    update_uC_peripherals();
}


#if ENB_PWR_FAIL
/*
|----------------------------------------------------------------
|  CP0_ISR()  -   Comparator 0 interrupt
|
|  Interrupt handler for comparator 0.  Used for power fail
|  interrupt.
|----------------------------------------------------------------
*/
void CP0_ISR (void) interrupt 10
{


    EA = 0;   /* disable all interrupts */
    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=0; // CP0_isr

    // make sure motors are OFF (V0.29)
    if((M1_cntl_r & MTR_EN)
      || (M2_cntl_r & MTR_EN)) {
        wr_cpld(M1_CNTL, MTR_OFF);
        wr_cpld(M2_CNTL, MTR_OFF);
        pf_err_flg = 1;     // pfail occurred while running - declare fault on resume
        // Note: this adds about 10usec.
    }
    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=1; // CP0_isr

    /* Save critical values in NV */
    WW();nv_save();

    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=0; // CP0_isr
    SFRPAGE = CPT0_PAGE;   /* 1 */
    CPT0CN &= ~0x10;  /* clear IRQ flag */


    // Print debug message (not-ISR version) (V0.27)
    send_str("\nPfail..");

    /* Normally we will loose power soon and we want to stay here
     | until power has failed completely (voltage monitor will
     | assert reset).   However if the source of this interrupt
     | was a false alarm due to a power glitch, then we need
     | to recover and resume normal operations.   Note: if motions
     | were active, then some loss of operations will ensue..
     */
    wait_cp0();  /* wait until 24V comes backup fully (or die here!) */

    send_str(" Resume\n");  // V0.27

    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=1; // CP0_isr
    /* resume original operations */
    EA = 1;
}

/*
|------------------------------------------------------
|   WAIT_CP0()  - wait for 24V power to come up
|
|   This routine waits for 24V power to come up past
|   the CP0 threshold of 18.0V, then waits an additional
|   35msec to ensure it is fully up.    It is used
|   both at startup and shutdown.
|------------------------------------------------------
*/
void wait_cp0(void)
{
    static WORD xdata cnt;    //Note: static allows this routine to be callable from 2 threads (without linker warning)
    //
    //  Analog comparators #0 enabled to trigger a Falling-Edge CP0 interrupt
    //  if 24V power falls below 18V.  -ve Hysteresis disabled for max. sensitivity.
    //
    SFRPAGE = CPT0_PAGE;        //Port SFR's on Comparator#0's page (0x1)
    CPT0CN = 0x80;  // Analog Comparator#0 enabled with no hysteresis.
    CPT0MD = 0x10;  // 100ns (fastest) response time.
                    // Comparator Falling-Edge interrupt is enabled (CPT0MD.4=1)
    cnt = 0x8000;
    /* Wait awhile (~35msec) to ensure power is UP */
    while(cnt > 0){
        WW();                   //ver0.19_#1 waiting for 24V power to rise to optimum 24V
        if((CPT0CN & 0x40)==0){  /* voltage is still too low */
            cnt = 0x8000;   /* restart timer */
            CPT0CN &= ~0x10;  /* clear IRQ flag */
        }
        else {            /* voltage now OK */
            cnt--;
        }
    }
}





/*
|----------------------------------------------------------------
|  NV_RESTORE()  -   restore special NV values from Flash
|
|  This routine is called once during system initialization
|  to restore special non-volatile values from FLASH memory
|  and to setup FLASH memory for later storage.
|
|  Two values are saved/restored:
|      int mtr1_st[MTR_POS_EC]
|      int mtr2_st[MTR_POS_EC]
|  Note: value of 0xFFFF (-1) is not allowed, since this
|        would be confused with an erased location (FFFF).
|        0x8000 (-37678) will be stored in place of -1
|
|  The restored values are compared against the stored
|  checksum value, and if they don't agree, then errors
|  are generated for each axis, since the position data
|  is likely bad!
|
|  Note: do all updates here in such a way that interrupts
|        are disabled while setting positions.  Don't let
|        new encoder counts disrupt this process...
|----------------------------------------------------------------
*/
void nv_restore(void)
{
#if ENB_POS_CHKSUM
    xdata WORD i, j, k, m;
#else
    xdata WORD i, j, k;
#endif

    W();

    SFRPAGE = 0;

    FLSCL = 0x80;     /* Flash writes disabled (for now) */
    PSCTL = 0x00;     /* access normal CODE space (disable scratchpad) */

    /* find first blank location */
#if ENB_POS_CHKSUM  // V0.29
    for(i=0; i<256; i+=3) {
        if(nv_dat_rd[i] == 0xFFFF)
            break;
    }

    if(i < 3) {  /* buffer is currently empty (all FF's) */
        /* no values found - assume buffer never stored... */
        j = 0;   // mtr1
        k = 0;   // mtr2
        m = 0;   // will cause error below..
    }
    else {
        /* recover NV values */
        j = nv_dat_rd[i-3];
        if (j == 0x8000)  // Converting -32768 to -1
            j = 0xFFFF;
        k = nv_dat_rd[i-2];
        if (k == 0x8000)  // Converting -32768 to -1
            k = 0xFFFF;
        m = nv_dat_rd[i-1];        // checksum
    }

    // Now j, k hold positions to restore
    // m holds stored checksum

    if(i <= 253){  /* is there room for 1 more? */
        /* remember where to store next values */
        nv_nxt_ndx = i;
    }
    else{   /* buffer is full.  So it's time to erase the buffer. */
        nv_erase();    // now: nv_nxt_ndx = 0
    }

    // check checksum...
    if(m != ~(j+k)){
        W();printf("\nError Restoring Positions: ");
        nv_pos_err = 1;  // declare ERR_POS_LOST (see: update_motor_position())
    }
    else {
        W();printf("\nRestored: ");
    }
    W();printf("M1_EC:%d M2_EC:%d chk:%d ndx:%bu", j, k, m, nv_nxt_ndx);
    W();

#else       // old logic without checksum..
    for(i=0; i<256; i+=2) {
        if(nv_dat_rd[i] == 0xFFFF)
            break;
    }
    if(i < 2) {  /* buffer is currently empty (all FF's) */
        /* no values found - assume buffer never stored... */
        ea_flg = EA;
        EA = 0;
        j = mtr1_st[MTR_POS_EC] = 0;
        k = mtr2_st[MTR_POS_EC] = 0;
        EA = ea_flg;       /* restore EA */
    }
    else {
        /* recover NV values */
        ea_flg = EA;
        EA = 0;
        mtr1_st[MTR_POS_EC] = nv_dat_rd[i-2];
        if (mtr1_st[MTR_POS_EC] == 0x8000)  // Converting -32768 to -1
            mtr1_st[MTR_POS_EC] = 0xFFFF;
        mtr2_st[MTR_POS_EC] = nv_dat_rd[i-1];
        if (mtr2_st[MTR_POS_EC] == 0x8000)  // Converting -32768 to -1
            mtr2_st[MTR_POS_EC] = 0xFFFF;
        j = mtr1_st[MTR_POS_EC];
        k = mtr2_st[MTR_POS_EC];
        EA = ea_flg;       /* restore EA */
    }

    if(i <= 254){  /* is there room for 1 more? */
        /* remember where to store next values */
        nv_nxt_ndx = i;
    }
    else{   /* buffer is full.  So it's time to erase the buffer. */
        nv_erase();    // now: nv_nxt_ndx = 0
    }
    W();printf("\nRestored M1_EC:%d M2_EC:%d from NV.  Next storage @ nv_nxt_ndx:%bu",
                                                        j, k, nv_nxt_ndx);
    W();
#endif



    // Zero the Encoder counters.
    // All changes from here are incremental.
    ea_flg = EA;
    EA = 0;
    SFRPAGE = TMR3_PAGE;//Port SFR's on Timer/Counter#3's page (0x1)
    TMR3 = 0;  //TMR3 = mtr1_st[MTR_POS_EC];
    SFRPAGE = TMR4_PAGE;//Port SFR's on Timer/Counter#4's page (0x2)
    TMR4 = 0;  //TMR4 = mtr2_st[MTR_POS_EC];

    // Set Positions (inside EA=0 to ensure no extra updates here..)
    mtr1_st[MTR_POS_EC] = j;
    mtr2_st[MTR_POS_EC] = k;

    EA = ea_flg;

    SFRPAGE = LEGACY_PAGE;        //Port SFR's on page (0x0)
}

/*
|----------------------------------------------------------------
|  NV_SAVE()  -   save special NV values in Flash
|
|  This routine is called to save special critical values
|  into FLASH memory.   Typically this occurs as part
|  of the power down handling, from the power fail interrupt.
|  It is also called after motions complete.
|
|  A 512 byte FLASH sector is used for storage.   Each store
|  operation will store the values in the next free locations.
|
|  Note: location is saved to index loation: nv_nxt_ndx.
|  This location must be already erased.
|
|  nv_nxt_ndx is advanced.
|----------------------------------------------------------------
*/
void nv_save(void)
{
    // calling routine should have already disabled interrupts!
    EA = 0;         // Hold off interrupts during this wildness.

    // do we need a watchdog strobe here???

    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=0; // CP0_isr
    SFRPAGE = 0;
    FLSCL = 0x81;   // Enable FLASH erase/writes from software application.
    PSCTL = 0x01;   // Enable FLASH write only (SFLE=0,PSEE=0,PSWE=1).
                    //
    //      IMPORTANT NOTE:
    //      When PSWE=1, a MOVX write operation will
    //      write to FLASH instead of XDATA.
    //      Therefore, no XDATA variable (eg. nv_nxt_ndx)
    //      should be updated while PSWE=1.  However, it's okay
    //      to read an XDATA variable (eg. mtr1_st[MTR_POS_EC]).
    //

    /*
     |  Write 16-bit values into NV memory.
     |  Since it's illegal to write -1 into NV memory, use -32768 to represent -1.
     */
    if (mtr1_st[MTR_POS_EC] == 0xFFFF)
        nv_dat_wr[nv_nxt_ndx] = 0x8000;
    else
        nv_dat_wr[nv_nxt_ndx] = mtr1_st[MTR_POS_EC];

    if (mtr2_st[MTR_POS_EC] == 0xFFFF)
        nv_dat_wr[nv_nxt_ndx+1] = 0x8000;
    else
        nv_dat_wr[nv_nxt_ndx+1] = mtr2_st[MTR_POS_EC];

#if ENB_POS_CHKSUM
    // store check value
    nv_dat_wr[nv_nxt_ndx+2] = ~(mtr1_st[MTR_POS_EC]+mtr2_st[MTR_POS_EC]);
#endif

    PSCTL = 0x00;       // Disable FLASH write (SFLE=0,PSEE=0,PSWE=0)
    FLSCL = 0x80;       // Disable access to FLASH from appl. software (FLWE=0)*/

#if ENB_POS_CHKSUM
    nv_nxt_ndx += 3;    // Location for the next saving operation.
                        // Writing to XDATA is legal only after PSWE=0.
#else
    nv_nxt_ndx += 2;    // Location for the next saving operation.
                        // Writing to XDATA is legal only after PSWE=0.
#endif

    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=1; // CP0_isr


    // calling routine must restore interrupts

}


/*
|----------------------------------------------------------------
|   NV_SET()  -  write value to NV Save buffer
|  This routine is used for debug purposes to write directly
|  into the nv save buffer.
|----------------------------------------------------------------
*/
void nv_set(BYTE addr, int val)
{
    ea_flg = EA;
    EA = 0;
    SFRPAGE = 0;
    FLSCL = 0x81;   // Enable FLASH erase/writes from software application.
    PSCTL = 0x01;   // Enable FLASH write only (SFLE=0,PSEE=0,PSWE=1).
    nv_dat_wr[addr] = val;
    PSCTL = 0x00;       // Disable FLASH write (SFLE=0,PSEE=0,PSWE=0)
    FLSCL = 0x80;       // Disable access to FLASH from appl. software (FLWE=0)*/
    EA = ea_flg;

    W();printf("\nnv_set addr:%bu val:%d", addr, val);
}


/*
|----------------------------------------------------------------
|   NV_STORE()  -  store EC values in NV buffer
|
|   This routine is called from various routines to save the
|   current motor positions into NV.
|    1)  After moves complete
|    2)  From debug command
|    3)  During calibration commands
|    4)  Shutdown() {software reset and exit to boot}
|
|   Note: this routine will erase buffer if it would end up
|   being full after the store.  We always want to leave at
|   least one location empty in buffer to support power fail
|   storage.
|
|   Note: care is taken here to ensure interrupts are disabled
|         during save and that no position updates (due to
|         encoder ticks) occur during save.
|----------------------------------------------------------------
*/
void nv_store(void)
{
#if ENB_POS_CHKSUM
    xdata WORD x, y, z;


    /* Don't let buffer be full after this operation, so
     | if it is, then erase and then store at beginning.
     | Always leave room for power down to store one more set.
     | i.e. loc 252-254 must always be erased after
     |      exiting here.
     */
    if(nv_nxt_ndx > 249){ /* room for one more? */
        W();nv_erase();   // now: nv_nxt_ndx = 0
    }


    // grab current positions to check later...
    // don't allow encoder updates until save is done..
    ea_flg = EA;
    EA = 0;
    x = mtr1_st[MTR_POS_EC];
    y = mtr2_st[MTR_POS_EC];
    z = ~(x+y);   // checksum
    W();nv_save();
    EA = ea_flg;    // re-enable after save is done..

    W();printf("\nnv_store: M1_EC:%d M2_EC:%d chk:%d ndx:%bu ",
        x, y, z, nv_nxt_ndx);

    // verify values stored match our current position..
    //   (ie NV isn't corrupted)
    if(x == 0xFFFF)
        x = 0x8000;
    if(nv_dat_rd[nv_nxt_ndx-3] != x){
        W();printf("\nsave_err0: %d should be %d", nv_dat_rd[nv_nxt_ndx-3], x);
        nv_pos_err = 1;  // declare ERR_POS_LOST;
    }

    if(y == 0xFFFF)
        y = 0x8000;
    if(nv_dat_rd[nv_nxt_ndx-2] != y){
        W();printf("\nsave_err1: %d should be %d", nv_dat_rd[nv_nxt_ndx-2], y);
        nv_pos_err = 1;  // declare ERR_POS_LOST;
    }

    if(nv_dat_rd[nv_nxt_ndx-1] != z){
        W();printf("\nsave_err2: %d should be %d", nv_dat_rd[nv_nxt_ndx-1], z);
        nv_pos_err = 1;  // declare ERR_POS_LOST;
    }
    W();

#else  // old non-checksum verison
    /* Don't let buffer be full after this operation, so
     | if it is, then erase and then store at beginning.
     | Always leave room for power down to store one more set.
     | i.e. loc 254 and 255 must always be erased after
     |      exiting here.
     */
    if(nv_nxt_ndx >= 254){ /* buffer now full? */
        W();nv_erase();
        W();nv_save();
    }
    else{
        W();nv_save();
    }

    W();printf("\nnv_store: M1_EC:%d M2_EC:%d nv_nxt_ndx:%bu ",
        mtr1_st[MTR_POS_EC], mtr2_st[MTR_POS_EC], nv_nxt_ndx);
#endif


}


/*
|----------------------------------------------------------------
|  NV_ERASE()  -   Erase NV save buffer
|
|  This routine will erase and intialize the special NV Flash
|  save buffer.   This is called whenever the buffer is full.
|
|----------------------------------------------------------------
*/
void nv_erase(void){

    W();printf("\nnv_erase");             // added V.27
    ea_flg = EA;
    EA = 0;         // Hold off interrupts during this wildness.
    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=0; // CP0_isr

    SFRPAGE = 0;    // V0.29 - (otherwise erase didn't work!)
    FLSCL = 0x81;   // Enable FLASH erase/writes from appl. software
    PSCTL = 0x03;   // Enable FLASH erase/write (SFLE=0,PSEE=1,PSWE=1).
    nv_dat_wr[0] = 0x00;   // Dummy write to initiate sector erase.
    PSCTL = 0x00;       // Disable FLASH write (SFLE=0,PSEE=0,PSWE=0).
    FLSCL = 0x80;       // Disable access to FLASH from appl. software (FLWE=0).
    nv_nxt_ndx = 0;     // Next store will be at beginning

    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP1)
        BLINK_LED_N=1; // CP0_isr
    EA = ea_flg;
}

#endif  // #if ENB_PWR_FAIL



/*
|-------------------------------------------------------------------------
|   SHOW_VERS()  - print program version string on debug port
|--------------------------------------------------------------------------
*/
void show_vers(void)
{
    /* Show version string in format of
     |   "Version Name, 1.23 3/15/02 - Mar 15 08:19:50 2002"
     |   where Version Name and version #'s are defined
     |   in project.h file.
     */
    W();printf("\n%s, %bd.%02bd - ",
        Version_Name,
        Version_Major,
        Version_Minor);
    W();printf(" %s  %s",
        __DATE__,
        __TIME__);
}

/*
|-----------------------------------------------
|   SHOW_SERNO()  -  show unit serial number
|-----------------------------------------------
*/
void show_serno(void)
{
    W();printf("\nUnit Serial Number: %u", config[CFG_SERNO]);
}


/*
|---------------------------------------
|   DELAY() -  delay 10msec x N
|   Watchdog is strobed once every 10msec.
|---------------------------------------
*/
void delay(int dly)
{
    int stime, old_time;

    stime = timer;
    old_time = stime;
    while(timer - stime < dly){
        if (old_time != timer) {
            old_time = timer;
            W();                //ver0.19_#1  Strobe Watchdog timer.
        }
    }
}


/*
|---------------------------------------------------------------
|  ANALOG_INIT()  -  initialize Analog sub-systems
|
|  ADC0 - 12-bit ADC
|  ADC2 -  8-bit ADC
|  DAC0/1 - DAC outputs
|  REF0 - Analog reference
|---------------------------------------------------------------
*/
void analog_init(void){

    SFRPAGE = ADC0_PAGE;   /* 0 */
    REF0CN = 0x07;   /* use internal VREF, enable Temp sensor */

    HVA0CN = 0x00;  // HVAMP disabled

//  ADC0CF = 0x70;   /* use SYSCLK/16, PGA gain = 1 */
    ADC0CF = 0xF8;   /* use SYSCLK/32, PGA gain = 1 */
    ADC0CN = 0xC0;   /* ADC0 enabled, LP tracking mode, manual start, right justify */

    AMX0CF = 0x00;   /* all single-ended inputs */

    AMX0SL = 0x00;   /* select MUX ch: 0 (updated later) */

    SFRPAGE = ADC2_PAGE;   /* 2 */
    AMX2CF = 0x00;   /* all single-ended inputs */
    AMX2SL = 0x00;   /* select ch 0 (for now) */
    ADC2CF = 0x39;   /* SYSCLK/8, gain = 1 */
    ADC2CN = 0xC0;   /* ADC2 enabled, LP tracking mode, manual start */

    SFRPAGE = DAC0_PAGE;   /* 0 */
    DAC0CN = 0x80;   /* Enable DAC0 - SW updates, right justified */
    DAC0L = 0;
    DAC0H = 0;

    SFRPAGE = DAC1_PAGE;   /* 0 */
    DAC1CN = 0x80;   /* Enable DAC1 - SW updates, right justified */
    DAC1L = 0;
    DAC1H = 0;

}


/*
|-----------------------------------------------------------------------
|   ADC0_CONVERT()  -  initiate an ADC conversion and return result
|
|   This routine will initiate a conversion using ADC0, then
|   wait for and return the 12-bit result.
|
|   These channels are available:
|     0 = MTR_1_SEN,    Mtr#1 Instantaneous current
|     1 = MTR_1_I_FILT, Mtr#1 Filtered current
|     2 = MTR_2_SEN,    Mtr#2 Instantaneous current
|     3 = MTR_2_I_FILT, Mtr#2 Filtered current
|     4 = I24, 24V supply current (HVDA), Motor Supply Current
|     5 = AGND
|     6 = P3EVEN (not available)
|     7 = P3ODD (not available)
|     8 = Temp Sensor
|
|   Result is returned as 16-bit unsigned value, left justified.
|
|  *** Note *** This routine doesn't seem to work correctly when
|  called from TIMER IRQ routine?  Not sure why but we hang here!
|------------------------------------------------------------------
*/
WORD  adc0_convert(BYTE ch)
{

    SFRPAGE = ADC0_PAGE;   /* 0 */

    AMX0SL = ch;    /* select MUX channel */
    AD0INT = 0;
    AD0BUSY = 1;    /* start conversion */
    while(!AD0INT){};
    return(ADC0);   /* return 16-bit value */

}

/*
|-------------------------------------------------------------------------
|   ADC2_CONVERT()  -  initiate an 8-bit ADC conversion and return result
|
|   This routine will initiate a conversion using ADC2, then
|   wait for and return the 8-bit result.
|
|   These channels are available:
|     0 = not used
|     1 = not used
|     2 = 24V_MON, logic supply voltage, scale: 12V/V
|     3 = 24VP_MON, brake supply voltage, scale: 12V/V
|     4 = SEN_24V_MON, sensor supply voltage, scale: 12V/V
|     5 = BRK_2_MON, Brake #2 output voltage, scale: 12V/V
|     6 = BRK_1_MON, Brake #1 output voltage, scale: 12V/V
|     7 = HSTEMP, thermistor voltage
|
|   Result is returned as 8-bit unsigned value, left justified.
|------------------------------------------------------------------
*/
BYTE adc2_convert(BYTE ch)
{
    SFRPAGE = ADC2_PAGE;   /* 2 */

    AMX2SL = ch;    /* select MUX channel */
    AD2INT = 0;
    AD2BUSY = 1;    /* start conversion */
    while(!AD2INT){};
    return(ADC2);   /* return 16-bit value */
}


/*
|-------------------------------------------------------------
|    V24_CNV - convert 8-bit ADC value to 24V scaled value
|-------------------------------------------------------------
*/
BYTE v24_cnv(BYTE adc)
{
    WORD val;

    if(adc >= 65535/V24_SCALE)
        return(255);  /* 25.5v */
    val = adc;
    val = val * V24_SCALE;  /* 292 */

    return(HIGHBYTE(val+128));
}



/*
 |-------------------------------------------------------------------------
 |   GET_EW_CNT_FROM_M1_POS() - Update encoder count from Motor1's position
 |-------------------------------------------------------------------------
 */
void get_ew_cnt_from_M1_pos(int new_pos)
{
    xdata int old_mtr_pos_ec, new_mtr_pos_ec;
    xdata int sign;
    xdata int abs_pos;
    xdata BYTE axis, c;

    /* do calc on absolute value, so rounding will work cleanly */
    if(new_pos < 0){
        sign = -1;
        abs_pos = -new_pos;
    }
    else{
        sign = 1;
        abs_pos = new_pos;
    }

    /*
     |  Calc backwards to get encoder position which would result in desired position
     |      POS = EWC * M/(2^15);       EWC = POS * (2^15)/M;
     |
     |      Half of the denominator is added to the numerator for rounding.
     |          EWC = ((POS * (2^15)) + (M/2))/M
     */
    new_mtr_pos_ec  = (((long)abs_pos << (BYTE)mtr1_st[MTRp_EW_POS_SHIFTER])
             + ((WORD)mtr1_st[MTRp_EW_POS_SCALAR]>>1)) / (WORD)mtr1_st[MTRp_EW_POS_SCALAR];
    new_mtr_pos_ec *= sign;  /* restore orig. sign */

    EA = 0;
    old_mtr_pos_ec = mtr1_st[MTR_POS_EC];
    mtr1_st[MTR_POS_EC] = new_mtr_pos_ec; // Automatically updated by mtr_update() in tmrISR
    EA = 1;

#if ENB_PWR_FAIL
    if (config[CFG_DB_CALC_N_OP] & DB_NV_SAVE_EWC_CALC) {
        W();nv_store();
        W();printf("  Saved to NV.  Next_index:%bu", nv_nxt_ndx);
    }
#endif

    if (CAN_cmd_rxed_for_mtr1) {
        CAN_cmd_rxed_for_mtr1 = 0;
        if (CAN_update_mtr1_home_pos) {
            CAN_update_mtr1_home_pos = 0;
            mtr1_st[MTRp_HOME_POS_EC] += new_mtr_pos_ec - old_mtr_pos_ec;
            config[CFG_MTR1_HOME_POS_EC] = mtr1_st[MTRp_HOME_POS_EC];
            W();cfg_save();
            W();printf("\n    New Home_Pos is: %d(ec)", mtr1_st[MTRp_HOME_POS_EC]);
        }
    }
    else {
        W();printf("\n    Update Home_Pos[ec] with new value (y/n): ");
        while (!RI0) W();   c=getchar();    //ver0.19_#1
        if (c == 'y' || c == 'Y') {
            mtr1_st[MTRp_HOME_POS_EC] += new_mtr_pos_ec - old_mtr_pos_ec;
            config[CFG_MTR1_HOME_POS_EC] = mtr1_st[MTRp_HOME_POS_EC];
            W();cfg_save();
            W();printf("\n    New Home_Pos is: %d(ec)", mtr1_st[MTRp_HOME_POS_EC]);
        }
    }

    if (motor1_online) {
        axis = rotsw + rotsw - 0x01;
        W();printf("\n  Mtr#%bd new Pos:%d  Enc:%d", axis, new_pos, mtr1_st[MTR_POS_EC]);
    }
    else {
        W();printf("\n  Mtr#1 new Pos:%d  Enc:%d", new_pos, mtr1_st[MTR_POS_EC]);
    }
}


/*
 |-------------------------------------------------------------------------
 |   GET_EW_CNT_FROM_M2_POS() - Update encoder count from Motor2's position
 |-------------------------------------------------------------------------
 */
void get_ew_cnt_from_M2_pos(int new_pos)
{
    xdata int old_mtr_pos_ec, new_mtr_pos_ec;
    xdata int sign;
    xdata int abs_pos;
    xdata BYTE axis, c;

    /* do calc on absolute value, so rounding will work cleanly */
    if(new_pos < 0){
        sign = -1;
        abs_pos = -new_pos;
    }
    else{
        sign = 1;
        abs_pos = new_pos;
    }

    /*
     |  Calc backwards to get encoder position which would result in desired position
     |      POS = EWC * M/(2^15);       EWC = POS * (2^15)/M;
     |
     |      Half of the denominator is added to the numerator for rounding.
     |          EWC = ((POS * (2^15)) + (M/2))/M
     */
    new_mtr_pos_ec  = (((long)abs_pos << (BYTE)mtr2_st[MTRp_EW_POS_SHIFTER])
             + ((WORD)mtr2_st[MTRp_EW_POS_SCALAR]>>1)) / (WORD)mtr2_st[MTRp_EW_POS_SCALAR];
    new_mtr_pos_ec *= sign;  /* restore orig. sign */

    EA = 0;
    old_mtr_pos_ec = mtr2_st[MTR_POS_EC];
    mtr2_st[MTR_POS_EC] = new_mtr_pos_ec; // Automatically updated by mtr_update() in tmrISR
    EA = 1;

#if ENB_PWR_FAIL
    if (config[CFG_DB_CALC_N_OP] & DB_NV_SAVE_EWC_CALC) {
        W();nv_store();
        W();printf("  Saved to NV.  Next_index:%bu", nv_nxt_ndx);
    }
#endif

    if (CAN_cmd_rxed_for_mtr2) {
        CAN_cmd_rxed_for_mtr2 = 0;
        if (CAN_update_mtr2_home_pos) {
            CAN_update_mtr2_home_pos = 0;
            mtr2_st[MTRp_HOME_POS_EC] += new_mtr_pos_ec - old_mtr_pos_ec;
            config[CFG_MTR2_HOME_POS_EC] = mtr2_st[MTRp_HOME_POS_EC];
            W();cfg_save();
            W();printf("\n    New Home_Pos is: %d(ec)", mtr2_st[MTRp_HOME_POS_EC]);
        }
    }
    else {
        W();printf("\n    Update Home_Pos[ec] with new value (y/n): ");
        while (!RI0) W();   c=getchar();    //ver0.19_#1
        if (c == 'y' || c == 'Y') {
            mtr2_st[MTRp_HOME_POS_EC] += new_mtr_pos_ec - old_mtr_pos_ec;
            config[CFG_MTR2_HOME_POS_EC] = mtr2_st[MTRp_HOME_POS_EC];
            W();cfg_save();
            W();printf("\n    New Home_Pos is: %d(ec)", mtr2_st[MTRp_HOME_POS_EC]);
        }
    }

    if (motor1_online) {
        axis = rotsw + rotsw;
        W();printf("\n  Mtr#%bd new Pos:%d  Enc:%d", axis, new_pos, mtr2_st[MTR_POS_EC]);
    }
    else {
        W();printf("\n  Mtr#2 new Pos:%d  Enc:%d", new_pos, mtr2_st[MTR_POS_EC]);
    }
}


/*
|-------------------------------------------------------------------------
|  DO_SW_RESET()  -   execute software reset
|--------------------------------------------------------------------------
*/
void do_sw_reset(void)
{
    W();printf("\n** Software Reset...");
#if USE_IRQ
    while(tx_busy){};  /* wait for message to send. */
#endif
    shut_down();  /* turn everything off */
    EA = 0;

    SFRPAGE = 0;
    RSTSRC = 0x03;  /* force H/W reset (V0.29 - Keep VDDMON enabled!) */
}


/*
|-------------------------------------------------------------------------
|  DO_DEBUG_EXIT()  -  Exit to Boot Loader
|--------------------------------------------------------------------------
*/
void do_debug_exit(void)
{
    void (*f)(void);

    W();printf("\n** Exiting to Boot Loader...");
    shut_down();  /* turn everything off */
#if USE_IRQ
    while(tx_busy){};  /* wait for all messages to fininsh. */
#endif
    EA = 0;

    /* jump to absolute addr 0x00AB */
    f = 0x00AB;
    f();
}




/*
 |-------------------------------------------------------------------------
 |  SHUT_DOWN()  -   turn off everything
 |
 |  This routine will turn off or disable anything needed to ensure
 |  a stable condition.  Typically it is used just prior to reset or
 |  system shutdown.
 |
 |  If present motor positions are different from data stored in NV, call nv_save().
 |--------------------------------------------------------------------------
 */
void shut_down(void)  /* turn everything off */
{

    BLINK_LED_N = 1;        // Turn off all LEDs for shut_down()
    COM_LED_N = 1;          // Turn off all LEDs for shut_down()

    W();nv_store();         // save motor positions

    M1_cntl = 0x00;         // Turn off motor H-bridge drivers
    M2_cntl = 0x00;

    // Turn OFF motors - if needed (V0.29)
    if((M1_cntl_r & MTR_EN)
      || (M2_cntl_r & MTR_EN)) {
        wr_cpld(M1_CNTL, MTR_OFF);
        wr_cpld(M2_CNTL, MTR_OFF);
        pf_err_flg = 1;     // pfail occurred while running - declare fault on resume
        // Note: this adds about 10usec.
    }

}



/*
|---------------------------------------------------------------
|   PSU_CHECKS()  -  check power supply monitors
|---------------------------------------------------------------
*/
void psu_checks(void){


    // Convert 8-bit ADC values to real units
    adc2_val[ADC2_MON_24] = adc2_convert(ADC2_MON_24);
    mon_24 = v24_cnv(adc2_val[ADC2_MON_24]);

    adc2_val[ADC2_MON_24M] = adc2_convert(ADC2_MON_24M);
    mon_24m = v24_cnv(adc2_val[ADC2_MON_24M]);
    if (sim_mode)
        mtr_pwr_ok = 1;
    else {
        if (mon_24m >= mtr1_st[GBLp_MIN_VOLT])
            mtr_pwr_ok = 1;
        else
            mtr_pwr_ok = 0;
    }

    adc2_val[ADC2_HS_TEMP] = adc2_convert(ADC2_HS_TEMP);
    hs_temp_degc = adc2degc[adc2_val[ADC2_HS_TEMP]];
}


/*
|-------------------------------------------------------------------
|   GET_BOARD_TEMP()  -  read board temp. ADC and convert to DegC
|
|   Use built in die temperature sensor on Cygnal 8051C040 to
|   determine board temperature.
|
|   Temp (degC) ~= ((adc-1319)*843)/4096
|
|   Note: Equation is derived from data sheet description, based
|         on Vref = 2.41v.
|
|-------------------------------------------------------------------
*/
BYTE get_board_temp(void)
{
    int itemp;

    #define  BTEMP_SCALE   843
    #define  BTEMP_OFFS   1319

    /* convert ADC channel - store result for debug */
    itemp = adc0_val[ADC0_BTEMP] = adc0_convert(ADC0_BTEMP);

    /* convert to Deg C */
    itemp = itemp - 1319;
    itemp = ((long)itemp * 843L) >> 12;
    if(itemp < 0)
        return(0);
    else
        return((BYTE)itemp);
}



/*
|-------------------------------------------------------------------
|  FIRST_MOTOR_ID_WITH_CAN()  -  find motor ID from RotSw
|-------------------------------------------------------------------
*/
BYTE first_motor_id_with_CAN(void)
{
    xdata BYTE btemp;
                                                            // Comes from the
    btemp = (~P3 >> 4) & 0x0F;     // Read Rotary Switch    // get_rotsw() function.
    if (btemp != old_rotsw){                                //
        W();printf("\nrotsw: %bd", btemp);                      //
        old_rotsw = btemp;                                  //
    }                                                       //

    rotsw = btemp;  // Atomic transfer of data can survive an interrupt.
    switch (rotsw) {
        case 0x01:  // Mtr#1 for X-axis (rotsw @ pos#1)
                    // Mtr#2 for Y-axis (rotsw @ pos#1)
                    return(0x01);

        case 0x02:  // Mtr#3 for Z-axis (rotsw @ pos#2)
                    // Mtr#4 for Z-axis (rotsw @ pos#2)
                    return(0x03);

        case 0x03:  // Mtr#5 for P-axis (rotsw @ pos#3)
                    // Mtr#6 for R-axis (rotsw @ pos#3)
                    return(0x04);

        case 0x04:  // Mtr#7 for W-axis (rotsw @ pos#4)
                    // Mtr#8 is a spare (rotsw @ pos#4)
                    return(0x06);

        case 0x00:  // Mtr#1&2 any axis (rotsw @ pos#0)
                    sw_drv_en = 1;     // With rotsw=0, no CAN msg controls DRV_EN
                    if (!(config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIPS))  // unless used for blipping...
                        COM_LED_N = 1;  //ver0.18_#4 turn off CAN Comm LED when rotsw is 0.

        default:
                    return(0x00);
    }
}


/*
/*
 |-------------------------------------------------------------------
 |  print_for_T0isr_every_20ms()
 |
 |  Must revise:  PRT1, PRT4, PRT8 phased out for "Mtr Mode:" prints
 |                  PRT8 now used for "Mtr Stat:" prints
 |
 |  Function-calling Tree:
 |    Caller                Function-Call Branches (branch#)        Print Flags
 |    ===============   =========================================   ================
 |    mtr_update()      set_mtr_error, printf for OVER-CURR  (1)    PRT1, PRT2, PRT3
 |                      set_mtr_error, printf for OVER-TEMP  (2)    PRT4, PRT5, PRT6
 |                      printf, set_mtr_mode for MODE_LOGIC  (4)    PRT7, PRT8
 |                      printf for MTR_STATUS                (8)    PRT9
 |                      set_mtr_error, printf for H-B O-TMP (16)    PRT7
 |
 |    set_mtr_error()   set_mtr_mode(), printf()                    PRT1,2 or PRT4,5
 |    set_mtr_mode()    printf()                                    PRT1,4 and PRT8
 |
 |
 |  Allocation of Print flags:
 |    mtr_update():     PRT1, PTR2, PRT3, PRT4, PTR5, PRT6, PRT7, PTR8
 |    set_mtr_error():  PRT1, PRT2,       PRT4, PRT5
 |    set_mtr_mode():   PRT1,             PRT4,                   PRT8
 |
 |
 |-------------------------------------------------------------------
 */
void print_for_T0isr_every_20ms(BYTE mtr_axis)
{
    xdata BYTE ax;
    xdata int *mprt_data, itemp;

//  Print Flag PRT2A and PRT2B
//      W();printf("\nmtr#%bd Error: %bd [%04X] - %s", ax, ecode, mtr_st[MTR_ERRORS],
//                                                  err_nam[ecode]);
    if (Tmr0_Print  &  PRT2A_SET_MTR_ERROR) {
        Tmr0_Print &= ~PRT2A_SET_MTR_ERROR;
        W();printf("\nmtr#%bd Error: %bd [%04X] - %s", Tmr0_Prt2a_Byte0, Tmr0_Prt2a_Byte1,
                                                   Tmr0_Prt2a_Word0, Tmr0_Prt2a_Str);
    }
    if (Tmr0_Print  &  PRT2B_SET_MTR_ERROR) {
        Tmr0_Print &= ~PRT2B_SET_MTR_ERROR;
        W();printf("\nmtr#%bd Error: %bd [%04X] - %s", Tmr0_Prt2b_Byte0, Tmr0_Prt2b_Byte1,
                                                   Tmr0_Prt2b_Word0, Tmr0_Prt2b_Str);
    }

//  Print Flag PRT3A and PRT3B
//          W();printf("\nmtr#%bd Ilmt:%d  CP_count:%d", ax, mtr_st[MTR_I],
//                                                       mtr_st[MTR_OVER_I_EVENTS]);
    if (Tmr0_Print  &  PRT3A_MTR_UPD_OVRCUR) {
        Tmr0_Print &= ~PRT3A_MTR_UPD_OVRCUR;
        W();printf("\nmtr#%bd Ilmt:%d CP_count:%d", Tmr0_Prt3a_Byte0, Tmr0_Prt3a_Int0,
                                                                  Tmr0_Prt3a_Int1);
    }
    if (Tmr0_Print  &  PRT3B_MTR_UPD_OVRCUR) {
        Tmr0_Print &= ~PRT3B_MTR_UPD_OVRCUR;
        W();printf("\nmtr#%bd Ilmt:%d CP_count:%d", Tmr0_Prt3b_Byte0, Tmr0_Prt3b_Int0,
                                                                  Tmr0_Prt3b_Int1);
    }

//  Print Flag PRT5A and PRT5B
//      W();printf("\nmtr#%bd Error: %bd [%04X] - %s", ax, ecode, mtr_st[MTR_ERRORS],
//                                                  err_nam[ecode]);
    if (Tmr0_Print  &  PRT5A_SET_MTR_ERROR) {
        Tmr0_Print &= ~PRT5A_SET_MTR_ERROR;
        W();printf("\nmtr#%bd Error: %bd [%04X] - %s", Tmr0_Prt5a_Byte0, Tmr0_Prt5a_Byte1,
                                                   Tmr0_Prt5a_Word0, Tmr0_Prt5a_Str);
    }
    if (Tmr0_Print  &  PRT5B_SET_MTR_ERROR) {
        Tmr0_Print &= ~PRT5B_SET_MTR_ERROR;
        W();printf("\nmtr#%bd Error: %bd [%04X] - %s", Tmr0_Prt5b_Byte0, Tmr0_Prt5b_Byte1,
                                                   Tmr0_Prt5b_Word0, Tmr0_Prt5b_Str);
    }

//  Print Flag PRT6
//          W();printf("\nHeat-Sink OverTemp:%bddegC", hs_temp_degc);
    if (Tmr0_Print  &  PRT6__MTR_UPD_OVRTEM) {
        Tmr0_Print &= ~PRT6__MTR_UPD_OVRTEM;
        W();printf("\nHeat-Sink OverTemp:%bddegC", Tmr0_Prt6__Byte0 );
    }

//  Print Flag PRT7A and PRT7B  (for Motor Driver's H-bridge over-temp fault)
//      W();printf("\nmtr#%bd Error: %bd [%04X] - %s", ax, ecode, mtr_st[MTR_ERRORS],
//                                                  err_nam[ecode]);
    if (Tmr0_Print  &  PRT7A_SET_MTR_ERROR) {
        Tmr0_Print &= ~PRT7A_SET_MTR_ERROR;
        W();printf("\nmtr#%bd Error: %bd [%04X] - %s", Tmr0_Prt7a_Byte0, Tmr0_Prt7a_Byte1,
                                                   Tmr0_Prt7a_Word0, Tmr0_Prt7a_Str);
    }
    if (Tmr0_Print  &  PRT7B_SET_MTR_ERROR) {
        Tmr0_Print &= ~PRT7B_SET_MTR_ERROR;
        W();printf("\nmtr#%bd Error: %bd [%04X] - %s", Tmr0_Prt7b_Byte0, Tmr0_Prt7b_Byte1,
                                                   Tmr0_Prt7b_Word0, Tmr0_Prt7b_Str);
    }

//  Print Flag PRT8A and PRT8B
//  Equivalent Action is:
//          W();printf("\nm1 Stat:%04Xh SC:%04bXh Ev:%d P=%d GP=%d",
//                              mtr_st[MTR_STATUS],
//                              ((int)M1_cntl) | (((int)M1_stat) << 8),
//                              mtr_st[MTR_IN_POS_EVENTS],
//                              mtr_st[MTR_POS_EC],         // optional mm
//                              mtr_st[MTR_GOTO_POS_EC]     // optional mm
//                    );
//

//            OR
//          W();printf("\nm2 Stat:%04Xh SC:%04bXh r:%d p:%d",
//                              mtr_st[MTR_STATUS], M_cntl_r, Retry_Cnt, Mtr_Pos_mm);
    if (mtr1_st[GBLp_DB_PRT] & DBPRT_CIRC_BUFF_PRT) {
        if (mtr_axis) {
            mprt_data = mprt2_data;
            if (motor1_online)
                ax = rotsw + rotsw;
            else
                ax = 0x02;
        }
        else {
            mprt_data = mprt1_data;
            if (motor1_online)
                ax = rotsw + rotsw - 0x01;
            else
                ax = 0x01;
        }
        if (mprt_data[MPRT_NEXT_IN_PTR] != mprt_data[MPRT_NEXT_OUT_PTR]) {
            itemp  = mprt_data[MPRT_NEXT_OUT_PTR];
            itemp *= MPRT_BUF_DATA_SIZE;
            itemp += MPRT_BASE_ADDR;
            W();printf("\nm%bd Stat:%04Xh ", ax, mprt_data[itemp++]);   // MPRT_Data#1
            W();printf(         "SC:%04Xh ", mprt_data[itemp++]);       // MPRT_Data#2
            W();printf(         "Ev:%d ",    mprt_data[itemp++]);       // MPRT_Data#3
            W();printf(         "P=%d ",     mprt_data[itemp++]);       // MPRT_Data#4
            W();printf(         "GP=%d ",    mprt_data[itemp++]);       // MPRT_Data#5
          //W();printf(         "??=%d ",    mprt_data[itemp++]);       // MPRT_Data#6
#if ENB_EVT_TEST            /* special test for HOME EVENT debugging */
            W();printf(         "cnt:%u ", home_rise_cnt);
#endif
            if (mprt_data[MPRT_BUFFER_OVERRUN]) printf("OVR");
            EA = 0;
            mprt_data[MPRT_NEXT_OUT_PTR]++;
            mprt_data[MPRT_NEXT_OUT_PTR] &= MPRT_BUFFER_SIZE-1;
            mprt_data[MPRT_BUFFER_OVERRUN] = 0;
            EA = 1;
        }
    }
    else {
        if (Tmr0_Print  &  PRT8A_SET_MTR_MD_LOG) {
            Tmr0_Print &= ~PRT8A_SET_MTR_MD_LOG;
            if (motor1_online) {
                ax = mtr_axis;  // Dummy statement to use mtr_axis.
                ax = rotsw + rotsw - 0x01;
                W();printf("\nm%bd Stat:%04Xh c:%1bXh r:%d p:%d", ax,Tmr0_Prt8a_Word0,
                                    Tmr0_Prt8a_Byte0,Tmr0_Prt8a_Word1,Tmr0_Prt8a_Int0);
                W();printf(" [ %dec]",Tmr0_Prt8a_Int1);
            }
            else {
                W();printf("\nm1 Stat:%04Xh c:%1bXh r:%d p:%d", Tmr0_Prt8a_Word0,
                                    Tmr0_Prt8a_Byte0,Tmr0_Prt8a_Word1,Tmr0_Prt8a_Int0);
                W();printf(" [ %dec]",Tmr0_Prt8a_Int1);
            }
        }
        if (Tmr0_Print  &  PRT8B_SET_MTR_MD_LOG) {
            Tmr0_Print &= ~PRT8B_SET_MTR_MD_LOG;
            if (motor1_online) {
                ax = rotsw + rotsw;
                W();printf("\nm%bd Stat:%04Xh c:%1bXh r:%d p:%d", ax,Tmr0_Prt8b_Word0,
                                    Tmr0_Prt8b_Byte0,Tmr0_Prt8b_Word1,Tmr0_Prt8b_Int0);
                W();printf(" [ %dec]",Tmr0_Prt8b_Int1);
            }
            else {
                W();printf("\nm2 Stat:%04Xh c:%1bXh r:%d p:%d", Tmr0_Prt8b_Word0,
                                    Tmr0_Prt8b_Byte0,Tmr0_Prt8b_Word1,Tmr0_Prt8b_Int0);
                W();printf(" [ %dec]",Tmr0_Prt8b_Int1);
            }
        }
    }
    W();
}


/* end DMC.C */
