/*
|=============================================================
|   DMC.H   -   Defines for DMC.C
|
|=============================================================
*/


/*  Version numbers follow form of:  x.yy
 |      x = major version:  0..9
 |      y = minor version: 00..99
 */
#define Version_Name   "DMC"
#define Version_Major  0x00
#define Version_Minor  (BYTE)31
#define Version_Year     9    /* base year 2000 */
#define Version_Month    1    /* Jan */
#define Version_Day     28


#define DMC_BOARD               1
#define CAN_EVENT_MSG           1

#define ENB_PWR_FAIL            1
#define ENB_WDOG_LOGIC          1
#define ENB_NVSAVE_DBG          1    /* 1=enable nv_save debug cmds */
#define ENB_POS_CHKSUM          1    /* 1=store checksum with position */

#define ENB_EVT_TEST            0    /* special test for HOME EVENT debugging */

// Common Timer Reloads
//    10 msec: reload = 65536-[(24000000/4)*10e-3] = 65536-60000=5536
#define  TIMER_10MS    5536
#define  TIMER_1MS    59536

// *** Common Defines **
#if !defined(BYTE_DEF)
  typedef unsigned char BYTE;
  typedef unsigned int WORD;
  typedef unsigned long;
  #define BYTE_DEF
#endif

#if !defined(min)
  #define MAX(a,b) ((a) > (b)) ? (a) : (b))
  #define MIN(a,b) ((a) < (b)) ? (a) : (b))
  #define RANGE_LMT(a, l, h) (((a) > (h)) ? (h) : (((a) < (l)) ? (l) : (a)))
#endif

#if !defined(LOWBYTE)
  #define LOWBYTE(word)   ((BYTE)( (word)&0xFF) )
  #define HIGHBYTE(word)  (LOWBYTE( (word)>>8 ) )
  #define DIM(x)          (sizeof(x) / sizeof(x[0]))
#endif

//  *** Global Values ***
//  These values are owned by DMC.C module and
//  are "extern" to other modules.
//
#if defined(DMC_C)
  #define  _EXTN9_            // inside CAMP.C module
#else
  #define  _EXTN9_  extern    // all other modules
#endif

_EXTN9_ BYTE xdata rotsw;       // rotary switch 0..9
   #define  TTL_DMCS      0x04  // If 3 DMC units are in Accuray System, TTL_DMCS=4

_EXTN9_ WORD xdata timer;       // inc every 10msec.
_EXTN9_ WORD xdata timer_1msec; // inc every 1msec.
_EXTN9_ WORD xdata timer_10msec;// inc every 10msec.
_EXTN9_ bit  timer_5msec_tick;
_EXTN9_ bit  timer_1sec_tick;
_EXTN9_ WORD xdata adc0_val[9];  // ADC0 values (12-bit ADC)
   #define  ADC0_MTR_1_ISEN  0   // AIN0.0 - X Drive Motor current sense
   #define  ADC0_POT_1       1   // AIN0.1 - X POT
   #define  ADC0_MTR_1_IFILT 1   // AIN0.1 - X Drive Motor current (low-pass filtered)
   #define  ADC0_MTR_2_ISEN  2   // AIN0.2 - Y Drive Motor current sense
   #define  ADC0_POT_2       3   // AIN0.3 - Y POT
   #define  ADC0_MTR_2_IFILT 3   // AIN0.3 - Y Drive Motor current (low-pass filtered)
   #define  ADC0_I24         4   // HVDA
   #define  ADC0_HVREF       5   // HVREF input
   #define  ADC0_BTEMP       8   // Temp Sensor
_EXTN9_ xdata BYTE adc2_val[8];  // ADC2 values (8-bit ADC)
   //                        0   // ADC2.0 = not used  (LED_D6)
   #define  ADC2_HS_TEMP     7   // HeatSink temperature
   #define  ADC2_MON_24M     6   // 24VM monitor scale: 12V/V = 292adc/0.1v
   #define  ADC2_MON_24      5   // 24V monitor scale: 12V/V = 292adc/0.1v
   #define  V24_SCALE      292   // 12V/V scaler to yield 0.1V
_EXTN9_ WORD xdata mon_24;     // 24V monitor (x0.1v)
_EXTN9_ WORD xdata mon_24m;    // 24V motor monitor (x0.1v)
_EXTN9_ WORD xdata mtr_1_ma;   // Motor 1 current (ma)
_EXTN9_ WORD xdata mtr_2_ma;   // Motor 2 current (ma)
_EXTN9_ signed char xdata hs_temp_degc;   // HeatSink Temp (DegC)
_EXTN9_ BYTE xdata btemp_degc;   // board Temp (DegC)
_EXTN9_ int  xdata i24_ma;     // 24V current sense (mA)

_EXTN9_ bit  ea_flg;           // hold copy of EA flag bit
_EXTN9_ bit  mtr_pwr_ok;       // 1=24V motor power is OK

_EXTN9_ xdata WORD life_count;      // Lifecycle completed counts
_EXTN9_ xdata WORD life_tmr;        // lifecycle delay timer
_EXTN9_ xdata BYTE life_st;         // current lifecycle state
_EXTN9_ xdata BYTE life_ax;         // lifecycle axis 0,1
_EXTN9_ xdata int  life_time;       // Time to spend in eachstate (x50msec)
_EXTN9_ xdata int  life_vel;        // how fast to drive
_EXTN9_ xdata BYTE life_enb;        // operations to run: 0x01=brake, 0x02=lift, 0x03=MTR
_EXTN9_ bit  sw_rst_flg;      // 1=execute Software reset

// V0.31 - no longer used
// _EXTN9_ bit         INT0_event_mtr1; // INT0 ISR occurred
// _EXTN9_ bit         INT0_event_mtr2; // INT0 ISR occurred

#if ENB_EVT_TEST            /* V0.31 special test for HOME EVENT debugging */
_EXTN9_ bit         INT0_event_db1;  //
_EXTN9_ bit         INT0_event_db2;  //
_EXTN9_ bit         INT0_event_db3;  //
_EXTN9_ xdata WORD  home_event_cnt;  // cnt # of times Home Event is triggered
_EXTN9_ xdata WORD  home_rise_cnt;   // cnt # of times home sensor rising edge is seen
#endif


_EXTN9_ bit         test_wdog_tmr_reset;        //ver0.19_#1
_EXTN9_ bit         reset_trig_by_wdog;         //ver0.19_#1

#define USER_TIMEOUT_W_WDOG      500
_EXTN9_ bit         Tmr0_isr_strobing_wdog;
_EXTN9_ xdata int   stb_wdog_user_timer;

_EXTN9_ xdata int   old_loop_count;
_EXTN9_ xdata int   mtr_accel_limit, mtr_decel_limit;
_EXTN9_ xdata int   i_remaining_distance;

#define M1_CNTL     0x10
#define M2_CNTL     0x20
#define M1_STAT     0x30
#define M2_STAT     0x40

// Used by M1_stat and M2_stat
  #define  LO_LIM_SW    0x01    /* Low Limit Switch (1=switch closed) */
  #define  HI_LIM_SW    0x02    /* High Limit Switch (1=switch closed) */
  #define  HOME_SENS    0x04    /* Home Sensor (1=switch closed) */
  #define  OVER_TEMP    0x08    /* Motor Overtemp (1=fault) */
  #define  HOME_EVENT   0x10    /* Home Sensor Change (1=event change occurred) */
  #define  OVER_CURRENT 0x20    /* Motor OVer-Current (1=current limit exceeded) */
  #define  DRIVE_EN     0x80    /* Drive Enable (1=enabled) */

// Used by M1_ctrl and M2_ctrl
  #define  MTR_EN       0x01    /* Motor Enable (1=motor enabled) */
  #define  BRK_REQ      0x02    /* Request to brake motor (1=brake motor) */
  #define  MTR_DIR      0x04    /* Motor Direction (1=drive plus) */

_EXTN9_ BYTE        M1_stat;    // Motor#1's Status Bits from CPLD
_EXTN9_ BYTE        M1_cntl;    // Motor#1's Control Bits written to CPLD
_EXTN9_ BYTE        M1_cntl_r;  // Motor#1's Control Bits read from CPLD
_EXTN9_ BYTE        M1_cntl_old;// Motor#1's old Control Bits written to CPLD
_EXTN9_ bit         M1_dir;     // Motor#1's Direction
_EXTN9_ BYTE xdata  M1_enc_old; // Motor#1's encoder old count
_EXTN9_ BYTE xdata  M1_enc;     // Motor#1's encoder present count
_EXTN9_ char xdata  M1_enc_diff;// Motor#1's encoder counts since last 1msec period
_EXTN9_ int  xdata  M1_enc_home;// Motor#1's encoder count for the home
_EXTN9_ WORD xdata  M1_dac;     // Motor#1's threshold DAC value
_EXTN9_ WORD xdata  M1_dac_old; // Motor#1's threshold DAC old value
_EXTN9_ WORD xdata  M1_I_thr;   // Motor#1's threshold current
_EXTN9_ WORD xdata  M1_adc;     // Motor#1's sense ADC 12-bit value
_EXTN9_ WORD xdata  M1_I_sen;   // Motor#1's sense current
_EXTN9_ BYTE xdata  M1_pwm;     // Motor#1's PWM value
_EXTN9_ BYTE xdata  M1_pwm_old; // Motor#1's PWM old value

_EXTN9_ BYTE        M2_stat;    // Motor#2's Status Bits from CPLD
_EXTN9_ BYTE        M2_cntl;    // Motor#2's Control Bits written to CPLD
_EXTN9_ BYTE        M2_cntl_r;  // Motor#2's Control Bits read from CPLD
_EXTN9_ BYTE        M2_cntl_old;// Motor#2's old Control Bits written to CPLD
_EXTN9_ bit         M2_dir;     // Motor#2's Direction
_EXTN9_ BYTE xdata  M2_enc_old; // Motor#2's encoder old count
_EXTN9_ BYTE xdata  M2_enc;     // Motor#2's encoder present count
_EXTN9_ char xdata  M2_enc_diff;// Motor#2's encoder counts since last 1msec period
_EXTN9_ int  xdata  M2_enc_home;// Motor#2's encoder count for the home
_EXTN9_ WORD xdata  M2_dac;     // Motor#2's threshold DAC value
_EXTN9_ WORD xdata  M2_dac_old; // Motor#2's threshold DAC old value
_EXTN9_ WORD xdata  M2_I_thr;   // Motor#2's threshold current
_EXTN9_ WORD xdata  M2_adc;     // Motor#2's sense ADC 12-bit value
_EXTN9_ WORD xdata  M2_I_sen;   // Motor#2's sense current
_EXTN9_ BYTE xdata  M2_pwm;     // Motor#2's PWM value
_EXTN9_ BYTE xdata  M2_pwm_old; // Motor#2's PWM old value

_EXTN9_ xdata BYTE  mtr2_sel;   // 0=select Motor#1, 1=select Motor#2
sbit   M1_CP_OUT    = P1^0;     // Comparator Output Port Pin
sbit   M2_CP_OUT    = P1^1;     // Comparator Output Port Pin

_EXTN9_ bit         CALL_SET_MTR_MODE;
_EXTN9_ bit         no_comm_for_mtr1_in_motion;
_EXTN9_ bit         no_comm_for_mtr2_in_motion;
_EXTN9_ BYTE xdata  motor1_online;

_EXTN9_ int  xdata  mtr_cfg_data_from_TM;
_EXTN9_ int  xdata  old_mtr_err_code;

_EXTN9_ WORD xdata  Tmr0_Print;         // Print flags for Tmr0 ISR
//  #define  PRT1A_SET_MTR_MODE   0x0001    // Print for set_mtr_mode()
//  #define  PRT1B_SET_MTR_MODE   0x0002    // Print for set_mtr_mode()
    #define  PRT2A_SET_MTR_ERROR  0x0004    // Print for set_mtr_error()
    #define  PRT2B_SET_MTR_ERROR  0x0008    // Print for set_mtr_error()
    #define  PRT3A_MTR_UPD_OVRCUR 0x0010    // Print for mtr_update()
    #define  PRT3B_MTR_UPD_OVRCUR 0x0020    // Print for mtr_update()
//  #define  PRT4A_SET_MTR_MODE   0x0040    // Print for set_mtr_mode()
//  #define  PRT4B_SET_MTR_MODE   0x0080    // Print for set_mtr_mode()
    #define  PRT5A_SET_MTR_ERROR  0x0100    // Print for set_mtr_error()
    #define  PRT5B_SET_MTR_ERROR  0x0200    // Print for set_mtr_error()
    #define  PRT6__MTR_UPD_OVRTEM 0x0400    // Print for mtr_update()
    #define  PRT7A_SET_MTR_ERROR  0x0800    // Print for mtr_update() - H-bridge o-Temp
    #define  PRT7B_SET_MTR_ERROR  0x1000    // Print for mtr_update() - H-bridge o-Temp
//  #define  PRT7A_MTR_UPD_HB_OVT 0x0800    // Print for mtr_update() - H-bridge o-Temp
//  #define  PRT7B_MTR_UPD_HB_OVT 0x1000    // Print for mtr_update() - H-bridge o-Temp
    #define  PRT8A_SET_MTR_MD_LOG 0x2000    // Print for set_mtr_mode()
    #define  PRT8B_SET_MTR_MD_LOG 0x4000    // Print for set_mtr_mode()



#define  MPRT_BUFFER_SIZE      32 // Can keep data for 31 events (155msec) before buffer overrun.
#define  MPRT_BUF_DATA_SIZE     6
#define  MPRT_BUFFER_TTL_SIZE   MPRT_BUFFER_SIZE * MPRT_BUF_DATA_SIZE
#define  MPRT_BUFFER_OVERRUN    0
#define  MPRT_NEXT_IN_PTR       1
#define  MPRT_NEXT_OUT_PTR      2
#define  MPRT_BASE_ADDR         3
#define  MPRT_TTL_SIZE          MPRT_BUFFER_TTL_SIZE + MPRT_BASE_ADDR
_EXTN9_ int  xdata mprt1_data[MPRT_TTL_SIZE];
_EXTN9_ int  xdata mprt2_data[MPRT_TTL_SIZE];
_EXTN9_ BYTE xdata  return_to_init;



_EXTN9_ BYTE xdata  Tmr0_Prt8a_Byte0;
_EXTN9_ WORD xdata  Tmr0_Prt8a_Word0;
_EXTN9_ WORD xdata  Tmr0_Prt8a_Word1;
_EXTN9_ int  xdata  Tmr0_Prt8a_Int0;
_EXTN9_ int  xdata  Tmr0_Prt8a_Int1;
_EXTN9_ BYTE xdata  Tmr0_Prt8b_Byte0;
_EXTN9_ WORD xdata  Tmr0_Prt8b_Word0;
_EXTN9_ WORD xdata  Tmr0_Prt8b_Word1;
_EXTN9_ int  xdata  Tmr0_Prt8b_Int0;
_EXTN9_ int  xdata  Tmr0_Prt8b_Int1;



_EXTN9_ BYTE xdata  Tmr0_Prt2a_Byte0;
_EXTN9_ BYTE xdata  Tmr0_Prt2a_Byte1;
_EXTN9_ WORD xdata  Tmr0_Prt2a_Word0;
_EXTN9_ char xdata *Tmr0_Prt2a_Str;
_EXTN9_ BYTE xdata  Tmr0_Prt2b_Byte0;
_EXTN9_ BYTE xdata  Tmr0_Prt2b_Byte1;
_EXTN9_ WORD xdata  Tmr0_Prt2b_Word0;
_EXTN9_ char xdata *Tmr0_Prt2b_Str;

_EXTN9_ BYTE xdata  Tmr0_Prt3a_Byte0;
_EXTN9_ int  xdata  Tmr0_Prt3a_Int0;
_EXTN9_ int  xdata  Tmr0_Prt3a_Int1;
_EXTN9_ BYTE xdata  Tmr0_Prt3b_Byte0;
_EXTN9_ int  xdata  Tmr0_Prt3b_Int0;
_EXTN9_ int  xdata  Tmr0_Prt3b_Int1;

_EXTN9_ BYTE xdata  Tmr0_Prt5a_Byte0;
_EXTN9_ BYTE xdata  Tmr0_Prt5a_Byte1;
_EXTN9_ WORD xdata  Tmr0_Prt5a_Word0;
_EXTN9_ char xdata *Tmr0_Prt5a_Str;
_EXTN9_ BYTE xdata  Tmr0_Prt5b_Byte0;
_EXTN9_ BYTE xdata  Tmr0_Prt5b_Byte1;
_EXTN9_ WORD xdata  Tmr0_Prt5b_Word0;
_EXTN9_ char xdata *Tmr0_Prt5b_Str;

_EXTN9_ BYTE xdata  Tmr0_Prt6__Byte0;

_EXTN9_ BYTE xdata  Tmr0_Prt7a_Byte0;
_EXTN9_ BYTE xdata  Tmr0_Prt7a_Byte1;
_EXTN9_ WORD xdata  Tmr0_Prt7a_Word0;
_EXTN9_ char xdata *Tmr0_Prt7a_Str;
_EXTN9_ BYTE xdata  Tmr0_Prt7b_Byte0;
_EXTN9_ BYTE xdata  Tmr0_Prt7b_Byte1;
_EXTN9_ WORD xdata  Tmr0_Prt7b_Word0;
_EXTN9_ char xdata *Tmr0_Prt7b_Str;


_EXTN9_ WORD xdata  motor_idling_time;
_EXTN9_ bit         motor1_idling_time_reset_flag;
_EXTN9_ bit         motor2_idling_time_reset_flag;

#if ENB_PWR_FAIL
/* Define magic ptrs to save FLASH values
 | This uses a full 512 byte FLASH sector
 | from 0xFA00 to 0xFBFF.  This limits the usable
 | code size to areas below this.
 */
//  Values can be READ from this sector
#define  nv_dat_rd ((int code *) 0xFA00)

//  Values can be WRITTEN to this sector (PSWE=1)
#define  nv_dat_wr ((int xdata *) 0xFA00)

_EXTN9_ BYTE data nv_nxt_ndx;      /* next location to save in FLASH */
_EXTN9_ BYTE xdata pf_err_flg;     /* 0=Norm, 1=Pwr Fail occurred while runnning */
_EXTN9_ BYTE xdata nv_pos_err;     /* 1=Error saving/restoring NV positions */
#endif


/*  Port Usage   */

/*     TX0         P0^0        RS232 debug port transmit  */
/*     RX0         P0^1        RS232 debug port receive */
/*     SDA         P0^2        I2C data I/O pin to EEPROM */
/*     SCL         P0^3        I2C clock out pin to EEPROM */
/*     CEX0        P0^4        PWM CH 1 output to CPLD */
/*     ALE         P0^5        ALE to CPLD */
/*     RD/         P0^6        Read strobe to CPLD */
/*     WR/         P0^7        Write strobe to CPLD */

/*     CEX1        P1^1        PWM CH2 output to CPLD */
/*     HS_TEMP     P1^1        Heatsink temperature sensor */
/*     24V_MON     P1^2        24V voltage monitor */
/*     24VM_MON    P1^3        24VM voltage monitor */
/*     BRK_2_ISEN  P1^4        Brake 2 current sense */
/*     LIFT_2_ISEN P1^5        Lift motor 2 current sense */
/*     BRK_1_ISEN  P1^6        Brake 1 current sense */
/*     LIFT_1_ISEN P1^7        Lift motor 1 current sense */

/*     INT0/       P2^0        Interrupt Input from CPLD */
/*     T3          P2^1        Timer 3 Encoder Count input from CPLD */
/*     T3EX        P2^2        Timer 3 Encode Direction input from CPLD */
/*     T4          P2^3        Timer 4 Encoder Count input from CPLD */
/*     T4EX        P2^4        Timer 4 Encode Direction input from CPLD */
/*     SYSCLK/     P2^5        24.0Mhz system clock output */
sbit   P2_6      = P2^6;    /* LED_T2 */
  #define  LED_T2  P2_6
sbit   P2_7      = P2^7;    /* LED_T1 also I/O to CPLD */
  #define  LED_T1  P2_7

sbit   LED_D1    = P3^1;    /* P3.1 LED_D1 output (0=ON) */
sbit   LED_D2    = P3^2;    /* P3.2 LED_D2 output (0=ON) */
#define BLINK_LED_N LED_D1    /* blink for ... (TBD) */
#define COM_LED_N   LED_D2    /* blink on CAN RX or TX */

// Bits for Motor STAT registers
  #define  STAT__0      0x01
  #define  STAT__1      0x02
  #define  STAT__2      0x04
  #define  STAT__3      0x08
  #define  STAT__4      0x10
  #define  STAT__5      0x20
  #define  STAT__6      0x40
  #define  STAT__7      0x80

// Bits for Motor CNTL registers
  #define  MTR_1_EN     0x01    /* Drive Motor #1 Enable (1=run) */
  #define  MTR_1_BRK    0x02    /* Drive Motor #1 Brake (1=BRAKE ON) */
  #define  MTR_1_DIR    0x04    /* Drive Motor #1 direction (1=plus) */
  /*                    0x08       reserved */
  /*                    0x10       reserved */
  /*                    0x20       reserved */
  /*                    0x40       reserved */
  /*                    0x80       reserved */
  #define  MTR_OFF      0x00    /* Mtr 1 OFF */
  #define  MTR_ON       MTR_1_EN
  #define  MTR_BRK      MTR_1_BRK
  #define  MTR_DIR_PLUS MTR_1_DIR

_EXTN9_ xdata   BYTE        rx_led_cnt_slow;
_EXTN9_ xdata   BYTE        tx_led_cnt_slow;




// *** DMC.C Prototypes ***
void init(void);
void show_vers(void);
void show_serno(void);
void delay(int dly);
void analog_init(void);
WORD adc0_convert(BYTE ch);
BYTE adc2_convert(BYTE ch);
void get_ew_cnt_from_M1_pos(int);
void get_ew_cnt_from_M2_pos(int);
void do_sw_reset(void);
void do_debug_exit(void);
void shut_down(void);
void psu_checks(void);
BYTE get_board_temp(void);
void life_cycle(void);
void life_stop(void);
void life_show(void);
BYTE first_motor_id_with_CAN(void);
void print_for_T0isr_every_20ms(BYTE);
void nv_save(void);
void nv_store(void);
void nv_restore(void);
void nv_set(BYTE addr, int val);
BYTE v24_cnv(BYTE adc);


// *** DMC_DBG.C prototypes ***
void do_debug_menu(void);
void show_debug_data(void);
void do_position_menu(void);
BYTE get_int(int *val);
void call_nv_restore(void);
void W(void);
void WW(void);
BYTE chk_svc_mode(void);
BYTE chk_cmd_ok(void);
BYTE chk_nv_mode(void);
#undef _EXTN9_

/* end dmc.h */
