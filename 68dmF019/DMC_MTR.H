/*
|-------------------------------------------------------------------
|  DA_MTR.H  -  defines for MTR.C
|-------------------------------------------------------------------
*/

// *** Global Values ***
// Values defined here are owned by MTR.C module and
// are "extern" to other modules.
//
#ifdef  MTR_C
  #define   _EXTRN_          // inside MTR.C
#else
  #define   _EXTRN_  extern  // all other modules
#endif

#define   LOOP_FREQ               200   // hertz (loop every 5msec)
#define   IN_MOTION_DLY           100   // loop count before clearing IN_MOTION

#define   MTR_PARAMETER_SIZE     32      // Maximum number of motor parameters available to TM.

#define   NUM_MTR_STATE          64
_EXTRN_ int  xdata mtr1_st[NUM_MTR_STATE];  /* Motor#1 */
_EXTRN_ int  xdata mtr2_st[NUM_MTR_STATE];  /* Motor#2 */
  #define   MTR_MODE              0     // actual mtr mode
     #define  MTR_INIT_MODE_0        0   // initializing
     #define  MTR_OFF_MODE_1         1   // MtrOff, Brake OFF, (freewheel OK)
     #define  MTR_STOP_MODE_2        2   // MtrON, Brake ON, Ready to run
     #define  MTR_RUN_P_MODE_3       3   // MtrON, Brake OFF, Moving in +ve direction
     #define  MTR_RUN_N_MODE_4       4   // MtrON, Brake OFF, Moving in -ve direction
     #define  MTR_FAULT_MODE_9       9   // Disabled due to fault

  #define   MTR_USER_CMD          1
     #define  CMD_OFF                0   // All OFF (free wheel)
     #define  CMD_STOP               1   // Stop (motor brake on)
     #define  CMD_RUN                2   // GoTo Position
     #define  CMD_PWM_TEST           8   // Test mode (not implemented)
     #define  CMD_CYCLE_TEST         9   // Test mode (not implemented)
     #define  CMD_LEAVE_INIT        10   // Leave initialization state

  #define   MTR_STATUS            2
     #define   ST_MOTMODE_0        0x0001   // Mtr Mode.0
     #define   ST_MOTMODE_1        0x0002   // Mtr Mode.1
     #define   ST_MOTMODE_2        0x0004   // Mtr Mode.2
     #define   ST_MOTMODE_3        0x0008   // Mtr Mode.3
     #define   ST_ERROR            0x0010   // Error occurred
     #define   ST_IN_MOTION        0x0020   // 1=axis in motion
     #define   ST_H_BRIDGE_CHOP    0x0040   // 1=AMP power ON
     #define   ST_IN_POSITION      0x0080   // 1=@Target in Position
     #define   ST_HI_LMT           0x0100   // 1=Stopped @ High Travel Limit
     #define   ST_LO_LMT           0x0200   // 1=Stopped @ Low Travel Limit
     #define   ST_HI_ZONE          0x0400   // 1=In High Decel Zone
     #define   ST_LO_ZONE          0x0800   // 1=In Low Decel Zone
     #define   ST_MTR_PWR          0x1000   // 1=Motor Power OK
     #define   ST_HOME_SENSOR      0x2000   // 1=Home Sensor has been tripped
     #define   ST_HI_LMT_SW        0x4000   // 1=High Limit Switch is closed
     #define   ST_LO_LMT_SW        0x8000   // 1=Low Limit Switch is closed

  #define  MTR_ERRORS             3  // Error Bits
     #define  ERR_MTR_EM_STOP      0x0001    // (1) EMERGENCY STOP Command from TM
     #define  ERR_NO_COMM          0x0002    // (2) Lost COMM with CPU
     #define  ERR_NO_PWR_TO_RUN    0x0004    // (3) Mtr Pwr failed while RUN cmd active
     #define  ERR_MTR_ILMT         0x0008    // (4) Motor overcurrent (OC comparator active too long)
     #define  ERR_MTR_DISCONNECT   0x0010    // (5) Motor disconnected fault
     #define  ERR_ECW_DISCONNECT   0x0020    // (6) Encoder String Pot disconnected fault
     #define  ERR_HS_OVTEMP        0x0040    // (7) Heatsink overtemp
     #define  ERR_H_B_OVTEMP       0x0080    // (8) H-Bridge over-temperature
     #define  ERR_MTR_DRV_EN_FLT   0x0100    // (9) Motor-Drive Enable fault
     #define  ERR_WDOG_TRIGD_RST   0x0200    //(10) A Watchdog-Reset-Triggered fault
  #define  MTR_POS_MM             4  // drive motor position (0.1mm)
  #define  MTR_POS_EC             5  // encoder wheel 16-bit signed count (encoder counts)
  #define  MTR_USER_POS_MM        6  // requested position (0.1mm)
  #define  MTR_GOTO_POS_MM        7  // target position (0.1mm)
  #define  MTR_GOTO_POS_EC        8  // target position (encoder counts)
  #define  MTR_POS_EC_OLD         9  // old encoder wheel 16-bit signed count (encoder counts)
  #define  MTR_VEL_EC_P_50MS     10  // actual motor velocity (encoder counts/50msec)
  #define  MTR_I                 11  // filtered motor current (adc)
  #define  MTR_I_ACCUM           12  // current filter accum (adc<<n)
  #define  MTR_OVER_I_EVENTS     13  // Motor Over-Current Cycle Event Counter
  #define  MTR_USER_VEL          14  // requested velocity (PWM)
  #define  MTR_LOOP_CNT          15  // Loop Count (inc each loop)
  #define  MTR_PWM_CMD           16  // current PWM cmd
  #define  MTR_OLD_STATUS        17  // old MTR_STATUS
  #define  MTR_INMOT_CNT         18  // InMotion timeout timer
  #define  MTR_ERR_CODE          19  // Error code 0..255
  #define  MTR_DBG_SEL           20  // What debug value to send in DA41/51
  #define  MTR_PRT_FLAGS_OLD     21  // Old Printing Flags
  #define  MTR_PRT_FLAGS_NEW     22  // New Printing Flags
  #define  MTR_DEBUGGING         23  // Debug-Printing Flags
  #define  MTR_DBG_DATA          24  //
     #define  DBG_POS_ACCURACY     0x0001    // (1) Precision Delta of EWC at Home Sensor Pos
     #define  DBG_MTR_OVER_I       0x0002    // (2) Motor Over-Current (TBD)
//      :            :               :           :     :          :
     #define  DBG_NO_PWR_TO_RUN    0x0080    // (8) Mtr Pwr failed while RUN cmd active
  #define  MTR_HOME_POS_SHIFT    25  // Home Delta
  #define  MTR_IN_POS_EVENTS     26  //  InPosition Event Counter
  #define  MTR_IN_POS_EVENTS_OLD 27  //  InPosition Event Counter
  #define  MTR_VEL_50MS_TMR      28  // Counter to mark 50msec periods for motor velocity calculation.
  #define  MTR_REM_DISTANCE_EC   29  // Remaining distance
  #define  MTR_RUN_ENC_FREEZE    30  // Change in encoder counts in 500msec
  #define  MTR_WAIT_TO_CHK_MIN_I 31  // Data for debugging

  #define  MTR_CFG_DAT_LOC_BASE  32
  #define  MTRp_SLOWDOWN_WIDTH   32  // Slowdown width surrounding target position
  #define  MTRp_STOPPING_WIDTH   33  // Stopping zone width where PWM=0 (0.1mm)
  #define  MTRp_IN_POS_WIDTH     34  // InPosition zone width (0.1mm)
  #define  MTRp_MECH_MN          35  // Low Travel Limit [0.1mm]
  #define  MTRp_MECH_MX          36  // High Travel Limit [0.1mm]
  #define  MTRp_HOME_POS_EC      37  // READ-ONLY: motor's home position (Enc Counts)
  #define  MTRp_EW_POS_OFFSET    38
  #define  MTRp_EW_POS_SCALAR    39
  #define  MTRp_EW_POS_SHIFTER   40
  #define  MTRp_DIR_FLG          41
     #define M_D_FLG_TRIP_HOME      0x0001   // Flag for Motor direction to trip home sensor
     #define M_D_FLG_REVERSAL       0x0002   // Flag for Motor direction reversal
     #define M_D_FLG_EW_PH_REV      0x0004   // Flag for Motor's String encoder's phase reversal
  #define  MTRp_IN_POS_RETRY     42  // Max number of retries to get In-Position
  #define  MTRp_I_FLT_LIM        43  // Motor current limit (adc)
  #define  MTRp_MIN_I_MOTION     44  // Minimum motor current (adc) that causes motor motion
  #define  MTRp_OVER_I_CNT_LIM   45  // Motor Over-Current Cycle Count Limit (msec)
  #define  MTRp_I_THRESHOLD      46  // motor current threshold (dac)
  #define  MTRp_PWM_POS_MN       47  // +ve Creep PWM
  #define  MTRp_PWM_NEG_MX       48  // -ve Creep PWM
  #define  MTRp_PWM_ACCEL        49  //
  #define  MTRp_PWM_DECEL        50  //
  #define  MTRp_ERR_MASK         51  // Error Mask
  #define  MTRp_SMALL_I_TIMER    52  // Time[5msec] for (mtr_I < min_I) to cause motor disconnect error
  #define  MTRp_SPARE_53         53  // Spare Motor settings data
  #define  MTRp_SPARE_54         54  // Spare Motor settings data
  #define  MTRp_SPARE_55         55  // Spare Motor settings data

  #define  MTR_CFG_GBL_LOC_BASE  56
  #define  GBLp_DB_PRT           56  // Applies to both motors: Debug Print flags
  #define  GBLp_MIN_VOLT         57  // Applies to both motors: Minimum 24V voltage
  #define  GBLp_M2_FOLLOWS_1     58  // Applies to both motors: motor#2 must follow motor#1
  #define  GBLp_MTR_I_FILTER     59  // Applies to both motors: "Filter-Shifter" for motor current measurements
  #define  GBLp_POS_UPD_TMR      60  // Applies to both motors: timer for motor position update
  #define  GBLp_MTR_MAX_PWM      61  // Applies to both motors: maximum pwm cmd
  #define  GBLp_TLMT_Z_WIDTH     62  // Applies to both motors: width of the motor's travel-limit zone.
  #define  GBLp_SPARE_63         63  // spare data for both motors
  #define  MTR_CFG_GBL_LOC_END   64


/*** Values Common to Motor 1 & Motor 2 ***/
_EXTRN_ bit  ignore_tvl_limits;         // 1=bypass travel limits
_EXTRN_ bit  loc_cmd_to_ignore_tvl_lim; // 1=bypass travel limits
_EXTRN_ bit  hw_drv_en;                 // ver0.18_#5  Both flags (hw_drv_en & sw_drv_en)
_EXTRN_ bit  sw_drv_en;                 //             must be 1 before it is OK to drive!
_EXTRN_ bit  estop;                     // 1=emergency stop!
_EXTRN_ bit  sim_mode;                  // 1=simulation mode (no power)
_EXTRN_ bit  sim_mode_select;           // 1=debug select of simulation mode (no power)
_EXTRN_ bit  mtr1_i_limit_warning;      // 1=mtr#1's current has exceeded threshold
_EXTRN_ bit  mtr2_i_limit_warning;      // 1=mtr#2's current has exceeded threshold
_EXTRN_ bit  CAN_cmd_rxed_for_mtr1;     // 1=CAN event message received for DMC's mtr#1
_EXTRN_ bit  CAN_cmd_rxed_for_mtr2;     // 1=CAN event message received for DMC's mtr#2
_EXTRN_ bit  CAN_update_mtr1_home_pos;  // 1=CAN event message requesting mtr1's home position update
_EXTRN_ bit  CAN_update_mtr2_home_pos;  // 1=CAN event message requesting mtr2's home position update
_EXTRN_ bit  MPRT_axis_data;            // 1 for mtr#2_data, 0 for mtr#1_data
_EXTRN_ bit  mtr1_drv_causes_motion;    // 1=mtr#1's Bridge Driver is causing motion
_EXTRN_ bit  mtr2_drv_causes_motion;    // 1=mtr#2's Bridge Driver is causing motion

_EXTRN_ const char *dbg_nam[]
  #ifdef MTR_C
    = {
   "Dbg_Clear",                 /* 0: No Error */
   "Dbg_EW_delta_cnt_at_home",  /* 1: Precision Delta of EWC at Home Sensor Pos */
   "Dbg_Mtr_Over_Current",      /* 2: Motor Over-Current (TBD) */
   }
  #endif
;


_EXTRN_ const char *err_nam[]
  #ifdef MTR_C
    = {
   "Err_Clear",                  /* 0: No Error */
   "Err_Em_Stop_Cmd_from_TM",    /* 1: Emergency-Stop command from TM */
   "Err_Lost_Comm_w_TM",         /* 2: Lost COMM with CPU */
   "Err_Pwr_Fail_in_RUN_cmd",    /* 3: Motor Power failed during RUN command */
   "Err_Mtr_Overcurrent",        /* 4: Motor overcurrent (OC comparator output active for too long)*/
   "Err_Mtr_Disconnected?",      /* 5: Motor disconnected fault */
   "Err_Enc_Pot_Disconnected?",  /* 6: Encoder String Pot disconnected fault */
   "Err_HS_Overtemp",            /* 7: Heatsink over-temperature */
   "Err_H-Bridge_Overtemp",      /* 8: H-Bridge over-temperature */
   "Err_Mtr_Drv_Enable_Fault",   /* 9: Motor Drive Enable Fault */
   "Err_WatchDog_RST_Triggered", /*10: Fault condition has triggered a watchdog Reset*/
   }
  #endif
;





/* -- Function Prototypes --  */
void mtr_init(void);
BYTE rd_cpld(BYTE);
void wr_cpld(BYTE, BYTE);
void update_motor_position(void);
void update_uC_peripherals(void);
void show_mtr_data(BYTE);
void show_mtr_param_data(BYTE);
int  calc_ew_cnt_from_T0isr(BYTE, int);

void mtr_update(BYTE ax);
int  effective_min_tvl(int *);
int  effective_max_tvl(int *);
void set_mtr_mode(BYTE ax, BYTE new_mode);
void pwm_set(BYTE ax, int cmd);
void pwm_init(void);
void update_mtr_run_param(BYTE);

void set_mtr_user_cmd(BYTE ax, BYTE new_cmd);
void set_mtr_user_vel(BYTE ax, BYTE new_vel);
void set_mtr_user_pos(BYTE ax, int new_pos);

void set_estop(BYTE new_estop);
void set_drv_en(BYTE new_drv_en);
void set_lmt_bypass(BYTE new_bypass);
void set_sim_mode(BYTE new_mode);
void set_mtr_error(BYTE ax, WORD new_err);
void clr_mtr_error(BYTE ax);
void print_mtr_error_messages(BYTE axis);
void print_mtr_debug_messages(BYTE axis);
