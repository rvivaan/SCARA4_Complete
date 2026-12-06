/* s4_config.h - compile-time configuration of the SCARA4 firmware.
 * Joint order: J1, Z, J2, J3. Joint units: rad (J1, J2, J3), m (Z, + = up).
 * Joint zero = the exported SolidWorks pose (same as the MATLAB code).
 * Values marked ASSUMED must be checked on the real robot. */
#ifndef S4_CONFIG_H
#define S4_CONFIG_H
#include <stdint.h>

#define S4_NAX            4
#define S4_F_CTRL         1000.0f      /* control loop [Hz]                         */
#define S4_F_STEP_ISR     40000.0f     /* step generator interrupt [Hz]             */
#define S4_USTEP          16           /* TMC2209 microstepping (MRES)              */
#define S4_FULLSTEPS      200
#define S4_ROTOR_TEETH    50
#define S4_F_STEP_MAX     25000.0f     /* STEP rate limit [Hz]                      */
#define S4_ENC_BITS       14           /* MT6701 SSI resolution                     */
#define S4_ENC_CHECK_CRC  1            /* 0 = ignore the MT6701 CRC                 */

/* motor rad per joint unit: belt ratios and 2*pi/lead for Z (T8, 8 mm lead) */
static const float S4_GEAR[S4_NAX]  = { 20.0f, 785.3981634f, 16.0f, 4.5f };

/* controller gains (KI = KP^2/4 -> critically damped) */
static const float S4_KP[S4_NAX]    = { 20.0f, 60.0f, 40.0f, 80.0f };
static const float S4_KI[S4_NAX]    = { 100.0f, 900.0f, 400.0f, 1600.0f };
#define S4_LEAD_MAX_FS    0.8f         /* field lead limit [full steps]             */
#define S4_VEL_FILT       0.3f

/* trajectory limits (rad/s, m/s, rad/s^2, m/s^2) */
static const float S4_VMAX[S4_NAX]  = { 1.5f, 0.03f, 2.0f, 4.0f };
static const float S4_AMAX[S4_NAX]  = { 8.0f, 0.4f, 10.0f, 20.0f };

/* TMC2209 (SilentStepStick, Rsense = 0.11 ohm) */
#define S4_RSENSE         0.11f
static const uint8_t S4_TMC_ADDR[S4_NAX] = { 0, 1, 2, 3 };     /* MS1/MS2 straps     */
static const float S4_IRUN_A[S4_NAX]  = { 1.0f, 1.0f, 1.0f, 0.7f };   /* A rms     */
static const float S4_IHOLD_A[S4_NAX] = { 0.5f, 0.6f, 0.5f, 0.35f };  /* Z >= 0.4 A */
#define S4_TMC_TPOWERDOWN 20           /* ~0.44 s after standstill -> IHOLD         */
#define S4_TMC_TPWMTHRS   3750         /* StealthChop below ~1 rps, SpreadCycle above */

/* wiring polarity: set so that a positive joint move = positive encoder count  ASSUMED */
static const uint8_t S4_DIR_INVERT[S4_NAX] = { 0, 0, 0, 0 };
static const uint8_t S4_ENC_INVERT[S4_NAX] = { 0, 0, 0, 0 };

/* homing (micro switches on J1, Z, J2; J3 has none)                               ASSUMED */
static const int8_t S4_HOME_DIR[S4_NAX]    = { -1, +1, -1, 0 };   /* 0 = no switch     */
static const float  S4_HOME_SPEED[S4_NAX]  = { 0.15f, 0.005f, 0.2f, 0.0f };
static const float  S4_HOME_POS[S4_NAX]    = { -2.15f, 0.105f, -0.90f, 0.0f }; /* joint value at the switch */
static const float  S4_HOME_BACKOFF[S4_NAX]= { 0.05f, 0.002f, 0.05f, 0.0f };
#define S4_HOME_ORDER { 1, 0, 2 }      /* Z first (up, away from the table), then J1, J2 */

#endif
