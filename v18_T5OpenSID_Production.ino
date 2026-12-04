/* Work log v16

// change CAN error pop-ups during setup (modify CAN_ERROR state so that each time combo triggers pop-up) DONE
// add flag to turn off possibility of writing to RAM if default preset is used NOT NEEDED
// add possibility to use default preset addresses when symboltable download fails after X download fail attempts (writing to RAM musty be disabled then) NOT NEEDED
// reduce max counter liveIndex in UI_VIEW to sizeof(symboltable) - 2; last 2 symbols pgm_mod and pgm_status shall not be visible there DONE
// SID at 10fps flag implemenatation DONE

PGM_STATUS
    -

DTC PANEL
    - DTCs mapping to ODB2 format TBD

SCALEVALUE()
    - added 3 bar mapsensor support 
    -

ACTIVE FUEL ALOGORITHM
    - Base architecture DONE
    - added xtfFF indication to AFR_VIEW / Lambda (SET)

SYMBOLS
    - Remove Last, Medellast symbols as they are same to P_manifold
    - Add P_manifold10 next to P_manifold (for debug)
    - Narrow missfire symbols to:
            { "Mis200_1"         }, // Mi1o
            { "Mis200_2"         }, // Mi2o
            { "Mis200_3"         }, // Mi3o
            { "Mis200_4"         }, // Mi4o
            { "Mis200_limit"       }, // MiTo
            { "Mis1000_1"        }, // Mi1e
            { "Mis1000_2"        }, // Mi2e
            { "Mis1000_3"        }, // Mi3e
            { "Mis1000_4"        }, // Mi4e
            { "Mis1000_limit"      }, // MiTe

    - Figure out missfire counter implementation (must be external)
    - Remove unused knock symbols
    - Add Open_loop! symbol for Active fuel algorith comparision. Save to flash once read.
    - consider symbols cache in findsymbolinflash() for optimization

DIAGNOSTIC POP-UPS
    - List of alerts TBD

CAN ERROR()
    -if CAN0 disconnected and restore in setup(), CAN ERROR pops up once when in the loop(). TBA

POWER SAVING
    - not optimized SW: 155mA
    - disableUnusedPeripherals(): 5mA saving
    - __WTI(): 25mA saving
    - disableUSBPLL(): 50 mA saving
    - all together 155mA -> 79mA
*/

//ifdef != #if - might be used for serial && USB pll disable in code


#include <Arduino.h>
#include <due_can.h>
#include <DueFlashStorage.h>
DueFlashStorage flash;
#include "SID_settings.h"

SID_Settings settings;
#define Serial SerialUSB
#define SW_VERSION 18

//Debug flags
#define SERIAL_ENABLE                   0       //enable serial by USB
#define DEBUG_SRAM                      0       //debug SRAM write low-level
#define DEBUG_SETUP                     0       //debug system initialization
#define DEBUG_CAN                       0       //debug can communication
#define DEBUG_FLASH_PRESETS             0      //debug flash presets general
#define DEBUG_LIVE                      0       //debug symbol pooling
#define DEBUG_SETTINGS                  0      //debug button state
#define DEBUG_SID_FPS                   0
#define DEBUG_DTC                       0
#define DEBUG_ACTIVE_FUEL               0
#define DEBUG_MISFIRE                   0

#if DEBUG_SID_FPS
uint32_t sidFramesCounter = 0;
uint32_t sidFpsTimer = 0;
#endif


#define SYMBOLTABLE_DOWNLOAD_DISABLE    0       //disable symboltable download and use defaultSymbolsRAM[] instead
#define SID_TEXT_ID                     0x33F   //T7 ECU IDs - unused in T5 system
//#define SID_REFRESH_MS                  100     //100ms = 10Hz not needed, Hz are defined later

#define SYMBOL_LINE_MAX                 96      //bufor size for symbols 
#define CAN_TIMEOUT_MS                  250     //general CAN timeout
#define SYMBOLTABLE_RETRY_MS            2000    
#define SW_VER_TIMEOUT_MS               500


//Flash memory map

//#define FLASH_ADDR_SYMBOLTABLE          0
//#define FLASH_ADDR_SIXVIEW              (FLASH_ADDR_SYMBOLTABLE + LIVE_COUNT)
//#define FLASH_ADDR_AFR                  ((FLASH_ADDR_SIXVIEW + 6 + 3) & ~3)   // Alignment to 4

#define FLASH_ADDR_SYMBOLTABLE          0
#define FLASH_ADDR_SIXVIEW              (FLASH_ADDR_SYMBOLTABLE + sizeof(FlashSymbolTable))
#define FLASH_ADDR_AFR                  (FLASH_ADDR_SIXVIEW + 16) // Mały margines
//#define FLASH_SETTINGS_ADDR             (FLASH_ADDR_AFR + 16)

#define SRAM_WRITE_RETRIES              5       
#define SRAM_ACK_TIMEOUT_MS             100     // Write to RAM ECU ack timeout

#define CAN_ERROR_ENTER                 15      // CAN error hysteresis high limit
#define CAN_ERROR_EXIT                  2       // CAN error hysteresis low limit
#define CAN_ERROR_WARNING_MS            3000

#define POP_UP_DURATION_MS              3000

// TYPES
// ======================================================
enum LiveType : uint8_t
{
    LIVE_U8  = 1,
    LIVE_U16 = 2,
    LIVE_U32 = 4,
    LIVE_BYTES = 0xFF
};

enum SidState { 
    SID_IDLE,
    SID_ACTIVE,
    SID_ERROR
};
SidState sidState = SID_IDLE;

enum SixMode 
{ 
    SIX_VALUES, 
    SIX_NAMES, 
    SIX_EDIT 
};
SixMode  sixMode  = SIX_VALUES;

enum ViewMode
{
    UI_LIVE,        // VIEW LIVE, STARE
    UI_SIX,         // VIEW SIX, STARE
    UI_WELCOME,
    UI_MENU,          // AFR PANEL, PGM MOD, itd.
    UI_AFR_VIEW,      // live AFR view
    UI_AFR_CFG,       // menu config (ENT / DEFAULT)
    UI_AFR_EDIT,      // edit A/B
    UI_PGM_MOD,
    UI_SETTINGS,
    UI_DTC,
    UI_DTC_CLEAR_CONFIRM,
    UI_MESSAGE        // pop-up messages
};
ViewMode viewMode = UI_LIVE;
ViewMode uiReturnAfterMessage = UI_LIVE;

enum T5MenuItem
{
    T5MENU_AFRVIEW,
    T5MENU_AFRCONFIG,
    T5MENU_PGM,
    T5MENU_SETTINGS,
    T5MENU_DTC,
    T5MENU_ANTILAG,
    T5MENU_COUNT
};
T5MenuItem T5MenuIndex = T5MENU_AFRVIEW;

// MISSFIRE DIAGNOSTICS
struct MisfireState
{
    uint16_t prevMis200 = 0;

    uint16_t rem200 = 0;

    uint32_t totalEvents = 0;

    bool initialized = false;
};

MisfireState misfireState[4];
uint32_t lastMisfireUpdate = 0;
bool inMisfireProcessing = false;

uint32_t prevIgnCounter = 0;

uint8_t ignRemainder = 0;

struct ActiveDTC
{
    const char* symbolName;
    uint8_t status;
    uint16_t address;
};
ActiveDTC activeDTCs[64]; //reduce do 32??

const char* DTC_PRESET[] =
{
    "Adapt_error",
    "Adapt_fel",
    "Airpump_error",
    "Cat_error",
    "Cyl_fel",
    "Dog_error",
    "Dog_fel",
    "Hast_error",
    "Hast_fel",
    "Idle_error",
    "Idle_fel",
    "Kam_fel",
    "Kat_fel",
    "Kat_tro_fel",
    "Kyl_error",
    "Kyl_fel",
    "Luft_error",
    "Luft_fel",
    "Mis_CVS_error",
    "Mis_heating_error",
    "Purge_error",
    "Purge_fel",
    "R_sond_error",
    "RAM_error",
    "RAM_fel",
    "ROM_error",
    "ROM_fel",
    "Sonc_fel",
    "Sond_error",
    "Sond_omsl_error",
    "Sync_error",
    "Trott_error",
    "Trott_fel",
    "Tryck_error",
    "Tryck_fel",
    "VSS_error",

    "Knock_error",
    "Crankshaft_error",
    "MIL_req_error",
    "Int_error",
    "VSS2_error",

    "Battery_error",
    "Tank_error",
    "Int_error",
    "APC_error",
    "MIL_req_error",
    "Det12_error",
    "Det34_error",
    "Brake_error",
    "Rpm_out_error"

};
static constexpr size_t DTC_PRESET_COUNT =
    sizeof(DTC_PRESET) / sizeof(DTC_PRESET[0]);



struct LiveSymbol
{
    char     name[24];
    uint16_t address;
    uint8_t  size;
    LiveType type;
};

//AFR config in RAM
struct AfrConfig
{
    float A;
    float B;
};
AfrConfig afrConfig;   

//AFR config in flash
struct AfrFlashData {
    float A;
    float B;
    uint8_t valid;
};
AfrFlashData afrFlash;

float afrGain   = 0;
float afrOffset = 0;

struct AfrView
{
    const char *name;
};

struct PgmFlag {
    uint8_t byteIndex;   // 0..5
    uint8_t mask;        // 0x01,0x02,0x04...
    const char *name;    // short name for 9-3 SID1 & SID2 / 9-5 <MY03 SID
    const char *nameLong;   // long name for MY03+ SID
};

const PgmFlag pgmFlags[] = {
    // BYTE 0
    {0, 0x01, "Afst Enr",  "1 Afterstart enrich"},
    {0, 0x02, "WOT Enr ",  "2 WOT enrichment"},
    {0, 0x04, "IPOLwait",  "3 IPOL wait"},
    {0, 0x08, "TempCorr",  "4 Temp correction"},
    {0, 0x10, "CLoop En",  "5 Closed loop"},
    {0, 0x20, "Adapt On",  "6 Adaptivity"},
    {0, 0x40, "IdleCtrl",  "7 Idle control"},
    {0, 0x80, "StartEnr",  "8 Cranking enrich"},

    // BYTE 1
    {1, 0x01, "FxInjE51",  "9 Constant injection"},
    {1, 0x02, "CL trans",  "10 Closed loop trans"},
    {1, 0x04, "Fuel cut",  "11 Fuel cut"},
    {1, 0x08, "FxInjIdl",  "12 Constant inj idle"},
    {1, 0x10, "AccelEnr",  "13 Accelerat enrich"},
    {1, 0x20, "DecelEnl",  "14 Decelerat enlean"},
    {1, 0x40, "Car 104 ",  "15 Car 104"},
    {1, 0x80, "AdaptIdl",  "16 Idle fuel adapt"},

    // BYTE 2
    {2, 0x01, "TPS Corr",  "17 TPS correction"},
    {2, 0x02, "Idle map",  "18 Idle fuel map"},
    {2, 0x04, "LambdaAC",  "19 A/C correction"},
    {2, 0x08, "AMOS On ",  "20 AMOS"},
    {2, 0x10, "CL idle ",  "21 Idle fuel corr"},
    {2, 0x20, "Purge On",  "22 Purge control"},
    {2, 0x40, "ICtrAdap",  "23 Idle ctrl adapt"},
    {2, 0x80, "CL idle ",  "24 Closed loop idle"},

    // BYTE 3
    {3, 0x01, "HeatedPl",  "25 Heatplates"},
    {3, 0x02, "AutoTran",  "26 Auto gearbox"},
    {3, 0x04, "Load Ctr",  "27 Load control"},
    {3, 0x08, "ETS/TCS ",  "28 ETC / TCS"},
    {3, 0x10, "APC Ctrl",  "29 Boost control"},
    {3, 0x20, "HighIdle",  "30 Higher idle start"},
    {3, 0x40, "GL adapt",  "31 Global adaptation"},
    {3, 0x80, "CLt corr",  "32 Closed loop tCorr"},

    // BYTE 4
    {4, 0x01, "LBuffIdl",  "33 Load buff on idle"},
    {4, 0x02, "FixIgn12",  "34 Fixed ign 1 2 R"},
    {4, 0x04, "NoFc R12",  "35 No fuelcut 1 2 R"},
    {4, 0x08, "Air-pump",  "36 Air-pump control"},
    {4, 0x10, "NA car:(",  "37 Non-turbo car :("},
    {4, 0x20, "KnockOFF",  "38 Knock detect off"},
    {4, 0x40, "ConstIgn",  "39 Const ign angle"},
    {4, 0x80, "PurgeY94",  "40 Purge valve MY94"},

    // BYTE 5
    {5, 0x80, "IMMO ON ",  "41 VSS (immobilizer)"},
    {5, 0x10, "TankDiag",  "42 Tank press diag"},
};
static constexpr size_t PGM_FLAG_COUNT =
    sizeof(pgmFlags) / sizeof(pgmFlags[0]);

//move strings from LIVE PRESET[] PROGMEM to RAM
struct LivePresetName {
    char name[24];
};

// These symbols are downloaded from ECU if SYMBOLTABLE_DOWNLOAD_DISABLE 0
const LivePresetName LIVE_PRESET[] PROGMEM = {
    //Section GENERIC
    { "Rpm"              }, // Rpm   --  Rpm value 1:1
    { "Lambdaint"        }, // Lamb  --  Unit: raw, +/- 128, T7: +/- 2500
    { "Ign_angle"        }, // Igna  --  Unit: TBD, T7 0,1°
    { "Kyl_temp"         }, // Teng  --  Unit: 1st
    { "Lufttemp"         }, // Tair  --  Unit: 1st
    { "Ign_offset!"      }, // Ioff  --  Uniu: TBD, T7: 0.1°. General ignition adaption offset.
    { "PWM_ut10"         }, // PWM   --  Unit: 1%, T7: 0.1%. APC PWM
    { "Adapt_injfaktor!" }, // Amul  --  Unit: TBD, T7: 0.01%.  Global adaptation (+/- 25%)
    { "Apc_adapt"        }, // APCa? --  Unit: TBD, T7:
    { "Apc_decrese"      }, // APCd  --  Unit: TBD, T7:
    { "Adapt_inj_imat!"  }, // aIdl  --  Unit: TBD (1%?). Idle map adaptation
    { "AD_EGR"           }, // WBL   --  Unit: Rescale to 0.01 * lambda . AD_EGR raw
    { "Insptid_ms10"     }, // DuCy  --  Unit: 0.1%
    { "Medeltrot"        }, // TPS   --  Unit: 0-100%. Some error however. Average TPS value 
    { "P_medel"          }, // Pinl(Pdif?)  --  Unit: TBD, T7: 0.01 bar. Average inlet manifold pressure
    { "Regl_tryck"       }, // Preq  --  Unit: TBD, Boost target
    { "Max_tryck"        }, // Pmax  --  Unit: TBD, Boost peak?
    { "Knock_offset1234" }, // Koff  --  Unit: TBD. Knock ignition offsett for all 4 cylinders
    { "P_fak"            }, // Pfac  --  Unit: TBD. PID boost regulator P factor.
    { "I_fak"            }, // Ifac  --  Unit: TBD. PID boost regulator I factor.
    { "D_fak"            }, // Dfac  --  Unit: TBD. PID boost regulator D factor.
    { "TQ"               }, // Meng  --  Unit: Shall be 1Nm. Engine torque.
    { "Bil_hast"         }, // k/mh  --  Unit: Shall be k/mh. Car speed.
    { "Batt_volt"        }, // Vbat  --  Unit: 0.01 V. Battery voltage
    { "Gear"             }, // Gear  --  Unit: int (what is for reverse?). Selected gear.

    //Knock counters
    { "Knock_count_cyl1" }, // Knk1
    { "Knock_count_cyl2" }, // Knk2
    { "Knock_count_cyl3" }, // Knk3
    { "Knock_count_cyl4" }, // Knk4

    //Missfire catalitic converter overheat
    { "Misfire_1"        }, // Mi1o
    { "Misfire_2"        }, // Mi2o
    { "Misfire_3"        }, // Mi3o
    { "Misfire_4"        }, // Mi4o

    //Knock offsets 
    { "Knock_offset1"    }, // Kof1   Ignition angle knock offset cylinder 1
    { "Knock_offset2"    }, // Kof2   Ignition angle knock offset cylinder 2
    { "Knock_offset3"    }, // Kof3   Ignition angle knock offset cylinder 3
    { "Knock_offset4"    }, // Kof4   Ignition angle knock offset cylinder 4

    //Diagnostic symbols, not present in UI_LIVE
    { "Pgm_status"       }, // program status
    { "Pgm_mod!"         }  // program flags
};



static constexpr size_t LIVE_COUNT =  //Local symboltable size
    sizeof(LIVE_PRESET) / sizeof(LIVE_PRESET[0]);

static constexpr size_t LIVE_UI_COUNT = LIVE_COUNT - 2; //limit for UI display, 2 last symbols in symboltable shall not be visible in UI_LIVE and UI_SIX

static constexpr size_t MAX_SYMBOLS = LIVE_COUNT + DTC_PRESET_COUNT;

//static constexpr size_t MAX_SYMBOLS =  //limits number of symbols downloaded from ECU
    //sizeof(LIVE_PRESET) / sizeof(LIVE_PRESET[0]);


struct FlashSymbolTable {
    char version[24];   // 12 signs + \0
    uint16_t count;
    uint32_t crc; 
    LiveSymbol symbols[MAX_SYMBOLS];
    uint8_t valid;      // 0xA5 = correct save
};
FlashSymbolTable flashTable;


// preset used id symboltable download is skipped
const LiveSymbol defaultSymbolsRAM[] = {

    //Section GENERIC
    { "Rpm",               0x1066, 2, LIVE_U16 }, // Rpm   --  Rpm value 1:1
    { "Lambdaint",         0x1031, 1, LIVE_U8  }, // Lamb  --  Unit: raw, +/- 128, T7: +/- 2500 Lambda integrator.
    { "Ign_angle",         0x10B4, 2, LIVE_U16 }, // Igna  --  Unit: TBD, T7 0,1° Ignition angle.
    { "Kyl_temp",          0x102E, 1, LIVE_U8  }, // Teng  --  Unit: 1st Engine coolant temperature.
    { "Lufttemp",          0x1033, 1, LIVE_U8  }, // Tair  --  Unit: 1st Intake air temperature.
    { "Ign_offset!",       0x5AA6, 2, LIVE_U16 }, // Ioff  --  Uniu: TBD, T7: 0.1°. General ignition adaption offset.
    { "PWM_ut10",          0x3359, 1, LIVE_U8  }, // PWM   --  Unit: 1%, T7: 0.1%. APC PWM
    { "Adapt_injfaktor!",  0x4A7C, 1, LIVE_U8  }, // Amul  --  Unit: TBD, T7: 0.01%.  Global adaptation (+/- 25%)
    { "Apc_adapt",         0x345A, 2, LIVE_U16 }, // APCa  --  Unit: TBD, T7: APC adaptation value
    { "Apc_decrese",       0x334E, 1, LIVE_U8  }, // APCd  --  Unit: TBD, T7: APC adaptation value
    { "Adapt_inj_imat!",   0x4A7E, 1, LIVE_U8  }, // Iadp  --  Unit: TBD (1%?). Idle map adaptation
    { "AD_EGR",            0x1016, 1, LIVE_U8  }, // WBL   --  Unit: Rescale to 0.01 * lambda . AD_EGR raw
    { "Insptid_ms10",      0x1062, 2, LIVE_U16 }, // DuCy  --  Unit: Shall be 1% (Check)
    { "Medeltrot",         0x1038, 1, LIVE_U8  }, // TPS   --  Unit: 0-220. Average TPS value 
    { "P_medel",           0x3356, 1, LIVE_U8  }, // Pinl  --  Unit: TBD, T7: 0.01 bar. Average inlet manifold pressure
    { "Regl_tryck",        0x3353, 1, LIVE_U8  }, // Preq  --  Unit: TBD, Boost target
    { "Max_tryck",         0x3352, 1, LIVE_U8  }, // Pmax  --  Unit: TBD, Boost peak?
    { "Knock_offset1234",  0x10BC, 2, LIVE_U16 }, // Ioff  --  Unit: TBD. Knock ignition offsett for all 4 cylinders
    { "P_fak",             0x347C, 2, LIVE_U16 }, // Pfac  --  Unit: TBD. PID boost regulator P factor.
    { "I_fak",             0x347A, 2, LIVE_U16 }, // Ifac  --  Unit: TBD. PID boost regulator I factor.
    { "D_fak",             0x3478, 2, LIVE_U16 }, // Dfac  --  Unit: TBD. PID boost regulator D factor.
    { "TQ",                0x1074, 2, LIVE_U16 }, // Meng  --  Unit: Shall be 1Nm. Engine torque.
    { "Bil_hast",          0x101C, 1, LIVE_U8  }, // k/mh  --  Unit: Shall be k/mh. Car speed.
    { "Batt_volt",         0x101B, 1, LIVE_U8  }, // Vbat  --  Unit: 0.01 V. Battery voltage
    { "Gear",              0x3355, 1, LIVE_U8  }, // Gear  --  Unit: int (what is for reverse?). Selected gear.


    //Knock counters
    { "Knock_count_cyl1",  0x1D0A, 2, LIVE_U16 }, // Knk1
    { "Knock_count_cyl2",  0x1D0C, 2, LIVE_U16 }, // Knk2
    { "Knock_count_cyl3",  0x1D0E, 2, LIVE_U16 }, // Knk3
    { "Knock_count_cyl4",  0x1D10, 2, LIVE_U16 }, // Knk4

    //Missfire 
    {"Misfire_1",          0x10EA, 2, LIVE_U16 }, //Mif1
    {"Misfire_2",          0x10EC, 2, LIVE_U16 }, //Mif2
    {"Misfire_3",          0x10EE, 2, LIVE_U16 }, //Mif3
    {"Misfire_4",          0x10F0, 2, LIVE_U16 }, //Mif4

    //Knock offsets 
    { "Knock_offset1",     0x10BE, 2, LIVE_U16 }, // Kof1   Ignition angle knock offset cylinder 1
    { "Knock_offset2",     0x10C0, 2, LIVE_U16 }, // Kof2   Ignition angle knock offset cylinder 2
    { "Knock_offset3",     0x10C2, 2, LIVE_U16 }, // Kof3   Ignition angle knock offset cylinder 3
    { "Knock_offset4",     0x10C4, 2, LIVE_U16 }, // Kof4   Ignition angle knock offset cylinder 4

    //Diagnostic symbols, not present in UI_LIVE
    { "Pgm_status",        0x1039, 6, LIVE_BYTES}, // program status
    { "Pgm_mod!",          0x76A2, 6, LIVE_BYTES}  // program flags
};
const uint16_t DEFAULT_SYMBOLS_RAM_COUNT =
    sizeof(defaultSymbolsRAM) / sizeof(defaultSymbolsRAM[0]);


const char LIVE_MENU_NAMES[][5] PROGMEM =
{
    // Section GENERIC
    "Rpm",   // Rpm
    "Lamb",  // Lambdaint
    "Igna",  // Ign_angle
    "Teng",  // Kyl_temp
    "Tair",  // Lufttemp
    "Ioff",  // Ign_offset_adapt!
    "PWM",   // PWM_ut10
    "Amul",  // Adapt_injfaktor!
    "APCa",  // Apc_adapt
    "APCd",  // Apc_decrese
    "Iadp",  // Adapt_inj_imat!
    "WBL",   // AD_EGR
    "DuCy",  // Insptid_ms10
    "TPS",   // Medeltrot
    "Pinl",  // P_medel
    "Preq",  // Regl_tryck
    "Pmax",  // Max_tryck
    "Koff",  // Knock_offset1234
    "Pfac",  // P_fak
    "Ifac",  // I_fak
    "Dfac",  // D_fak
    "Meng",  // TQ
    "k/mh",  // Bil_hast
    "Vbat",  // Batt_volt
    "Gear",  // Gear

    // Knock counters
    "Knk1",  // Knock_count_cyl1
    "Knk2",  // Knock_count_cyl2
    "Knk3",  // Knock_count_cyl3
    "Knk4",  // Knock_count_cyl4

    // Mis200
    "Mif1",
    "Mif2",
    "Mif3",
    "Mif4",

    // Knock offsets
    "Kof1",
    "Kof2",
    "Kof3",
    "Kof4",

    // Diagnostic (UI_LIVE do not show these)
    "PgSt",  // Pgm_status
    "PgMd"   // Pgm_mod!
};


const char *T5MENU_TEXT[] =
{
    " <AFR VIEW> ",
    "<AFR CONFIG>",
    " <PGM_MOD!> ",
    " <SETTINGS> ",
    "    <DTC>   ",
    " <ANTI-LAG> "
};

#define ACTIVE_SETTINGS_NUMBER 3 //number of actually used settings
const char* settingsNames[] =
{
    " MY03+ SID  ",
    "SID at 10fps",
    " 3-Bar Map  ",
    "Max-perf log",
    "Openloop WBL",
    "Bio-power T5",
    "Anit-lag Sys",
    "Diag Pop-ups"
};
constexpr uint8_t SETTINGS_COUNT =
    sizeof(settingsNames) / sizeof(settingsNames[0]);

AfrView afrViews[] =
{
    { "Lambda" },
    { "AFR(E00)"},
    { "AFR(E85)"},
    { "AFR(Meth)"},
    { "AFR(LPG)"},
};
constexpr uint8_t AFR_VIEW_COUNT =
    sizeof(afrViews) / sizeof(afrViews[0]);

// SYMBOLTABLE STREAM STATE
// ======================================================
static constexpr uint8_t READ_SYMBOLS_CMD[] = {'S', 0x0D}; //SYMBOLTABLE COMMAND
static constexpr uint8_t READ_VERSION_CMD[] = {'s', 0x0D}; //SW VERSION COMMAND
static char symbolLine[SYMBOL_LINE_MAX];
static uint8_t symbolLinePos = 0;
static bool symbolTableFinished = false;
static uint32_t symbolLineCount = 0;
static bool waitingForValidStart = true;
static uint32_t tableStartTime = 0;
static uint32_t flushStartTime = 0;
static char ecuVersion[32];
const LiveSymbol* pgmSymbol = nullptr;

//SID buttons previous state flags
bool comboPrev = false;
bool upPrev = false;
bool downPrev = false;
bool clrPrev = false;
bool setPrev = false;
//Steering wheel buttons previous state flags
bool volMinusPrev = false;
bool volPlusPrev = false;
bool seekPlusPrev = false;
bool seekMinusPrev = false;
bool SRCPrev = false;
bool NXTPrev = false;
//View mode indexes
bool freezeActive = false;
int afrCfgIndex = 0;   // 0=EDIT, 1=DEFAULT 
int afrEditIndex = 0;  // 0=A, 1=B
int afrViewIndex = 0;     // Lambda, E00, E85...
bool afrShowCorrection; // to show xtrFF view
int freezeIndex = -1;
int liveIndex = 1;
int pgmIndex = 0;
bool pgmNeedRead = false;
bool pgmEngineRunning = false;
bool pgmEntryHandled = false; // used for UI_PGM_MOD pop-up messages

uint8_t activeDTCCount = 0;
uint8_t dtcIndex = 0;
bool dtcNeedRead = false;
bool dtcClearConfirm = false;

uint8_t sixSlots[10] = {1,2,3,4,5,6,7,8,9,10};  
uint8_t sixSlotsFlash[10];
uint8_t sixSlotsEditStart[10];

uint8_t sixEditSlot = 0;
uint8_t sixEditPreset = 1;
int settingsIndex = 0; 


uint32_t lastRefresh = 0; //SID REFRESH
uint8_t canTimeoutCnt = 0;

void disableUnusedPeripherals()
{
    // Analog
    pmc_disable_periph_clk(ID_ADC);
    pmc_disable_periph_clk(ID_DACC);

    // PWM
    pmc_disable_periph_clk(ID_PWM);

    // Serial interfaces
    pmc_disable_periph_clk(ID_UART);
    pmc_disable_periph_clk(ID_USART0);
    pmc_disable_periph_clk(ID_USART1);
    pmc_disable_periph_clk(ID_USART2);
    pmc_disable_periph_clk(ID_USART3);

    // SPI / I2C
    pmc_disable_periph_clk(ID_SPI0);
    pmc_disable_periph_clk(ID_TWI0);
    pmc_disable_periph_clk(ID_TWI1);

    // Timer Counters
    pmc_disable_periph_clk(ID_TC0);
    pmc_disable_periph_clk(ID_TC1);
    pmc_disable_periph_clk(ID_TC2);
    pmc_disable_periph_clk(ID_TC3);
    pmc_disable_periph_clk(ID_TC4);
    pmc_disable_periph_clk(ID_TC5);
    pmc_disable_periph_clk(ID_TC6);
    pmc_disable_periph_clk(ID_TC7);
    pmc_disable_periph_clk(ID_TC8);

    // Multimedia
    pmc_disable_periph_clk(ID_SSC);
    pmc_disable_periph_clk(ID_HSMCI);
    pmc_disable_periph_clk(ID_EMAC);

    // Random generator
    pmc_disable_periph_clk(ID_TRNG);
}

void disableUSBPLL()
{
    // Disable UTMI USB PLL (480 MHz)
    PMC->CKGR_UCKR &= ~CKGR_UCKR_UPLLEN;
    USBDevice.detach();
}

static inline void configPins(Pio *pio, uint32_t mask)
{
    pio->PIO_PER  = mask;      // GPIO
    pio->PIO_ODR  = mask;      // Input
    pio->PIO_PUER = mask;      // Pull-up
}

void configureUnusedPins()
{
    // PIOA
    configPins(PIOA,
          0xFFFFFFFFUL
        & ~(1UL << 0)      // CAN0 TX
        & ~(1UL << 1)      // CAN0 RX
        & ~(1UL << 13)     // SWDIO
        & ~(1UL << 14));   // SWCLK

    // PIOB
    configPins(PIOB,
          0xFFFFFFFFUL
        & ~(1UL << 14)     // CAN1 TX
        & ~(1UL << 15));   // CAN1 RX

    // Entire ports

    configPins(PIOC, 0xFFFFFFFFUL);
    configPins(PIOD, 0xFFFFFFFFUL);
}
// ======================================================
// FLASH CFG HELPERS
// ======================================================

//Flash symboltable checksum
uint32_t calculateCRC32(const uint8_t* data, size_t len)
{
    uint32_t crc = 0xFFFFFFFF;

    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];

        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 1)
                crc = (crc >> 1) ^ 0xEDB88320;
            else
                crc >>= 1;
        }
    }

    return ~crc;
}


void loadAfrFromFlash() {

    byte *dst = (byte*)&afrFlash;

    for (uint32_t i = 0; i < sizeof(afrFlash); i++)
        dst[i] = flash.read(FLASH_ADDR_AFR + i);

    if (afrFlash.valid != 0xA5) {
        afrFlash.valid = 0xA5;
        afrFlash.A = 0.7f;
        afrFlash.B = 1.3f;
        saveAfrToFlash();
    }

    afrGain   = (afrFlash.B - afrFlash.A) * 100.0f / 255.0f;
    afrOffset = afrFlash.A * 100.0f;

    #if DEBUG_SETUP
        Serial.print("[AFR FLASH] Loaded to RAM A(0V)=");
        Serial.print(afrFlash.A,3);
        Serial.print(" B(5V)=");
        Serial.println(afrFlash.B,3);
    #endif
}

void saveAfrToFlash() {

    AfrFlashData tmp;
    byte *dst = (byte*)&tmp;

    // read flash setting
    for (uint32_t i = 0; i < sizeof(tmp); i++)
        dst[i] = flash.read(FLASH_ADDR_AFR + i);

    // check if flash = RAM
    if (memcmp(&tmp, &afrFlash, sizeof(afrFlash)) == 0) {
        #if DEBUG_SETUP
            Serial.println("[AFR FLASH] Unchanged, skip write");
        #endif
        return;
    }

    afrFlash.valid = 0xA5;
    bool ok = flash.write(FLASH_ADDR_AFR, (byte*)&afrFlash, sizeof(afrFlash));

    #if DEBUG_SETUP
        if (ok) {
            Serial.print("OK  A=");
            Serial.print(afrFlash.A, 3);
            Serial.print("  B=");
            Serial.println(afrFlash.B, 3);
        } 
        else
            Serial.println("[AFR FLASH] Save AFR config to flash failed!");
    #endif
}



// ======================================================
// SID RENDERS
// ======================================================

//used to handle CANBUS error, SID_ERROR render
void CANError()
{
    static uint8_t phase = 0;
    static uint32_t phaseTimer = 0;
    static uint32_t retryTimer = 0;
    static uint32_t renderTimer = 0;

    uint32_t now = millis();

    /* ============================
       RENDER (co 100 ms)
       ============================ */
    if (now - renderTimer > /*SID_REFRESH_MS*/333)
    {
        renderTimer = now;

        if (phase == 0)
        {
            sidSendMessage(
                "CAN OFFLINE!", "CHECK WIRING",
                "CAN off! Check wiring",
                "T5 OpenSID disabled"
            );
        }
        else if (phase == 2)
        {
            sidSendMessage(
                "CAN ONLINE ", "-> SID_IDLE",
                "CAN restored",
                "T5 OpenSID recovered"
            );
        }
    }

    /* ============================
       LOGIKA STANU
       ============================ */

    if (phase == 0)
    {
        if (phaseTimer == 0)
            phaseTimer = now;

        if (now - phaseTimer > CAN_ERROR_WARNING_MS)
        {
            phase = 1;
            phaseTimer = 0;
            retryTimer = now;
        }
        return;
    }

    if (phase == 1)
    {
        if (now - retryTimer > SW_VER_TIMEOUT_MS)
        {
            retryTimer = now;
            sendCommand(READ_VERSION_CMD, sizeof(READ_VERSION_CMD));
        }

        if (canTimeoutCnt <= CAN_ERROR_EXIT)
        {
            phase = 2;
            phaseTimer = now;
        }
        return;
    }

    if (phase == 2)
    {
        if (now - phaseTimer > 3000)
        {   
            sidState = SID_IDLE;
            phase = 0;
        }
        return;
    }
}

//Adaptive sub-render based on MY2003+ SID flag
void sidSendTextAdaptive(const char* line1, const char* line2)
{
    bool wide = settings.isEnabled(0);   // 0 = MY03+ SID

    sidRequest();

    if (!wide)
    {
        // ====== STARY SID (12 znaków) ======
        sendCAN(SID_TEXT_ID,0x45,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
        sendCAN(SID_TEXT_ID,0x04,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
        sendCAN(SID_TEXT_ID,0x03,0x96,0x81,line1[10],line1[11],0,0,0);

        sendCAN(SID_TEXT_ID,0x02,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
        sendCAN(SID_TEXT_ID,0x01,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
        sendCAN(SID_TEXT_ID,0x00,0x96,0x82,line2[10],line2[11],0,0,0);
    }
    else
    {
        // ====== MY03+ (24 znaki) ======
        sendCAN(SID_TEXT_ID,0x49,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
        sendCAN(SID_TEXT_ID,0x08,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
        sendCAN(SID_TEXT_ID,0x07,0x96,0x81,line1[10],line1[11],line1[12],line1[13],line1[14]);
        sendCAN(SID_TEXT_ID,0x06,0x96,0x81,line1[15],line1[16],line1[17],line1[18],line1[19]);
        sendCAN(SID_TEXT_ID,0x05,0x96,0x81,line1[20],line1[21],line1[22],line1[23],0);

        sendCAN(SID_TEXT_ID,0x04,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
        sendCAN(SID_TEXT_ID,0x03,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
        sendCAN(SID_TEXT_ID,0x02,0x96,0x82,line2[10],line2[11],line2[12],line2[13],line2[14]);
        sendCAN(SID_TEXT_ID,0x01,0x96,0x82,line2[15],line2[16],line2[17],line2[18],line2[19]);
        sendCAN(SID_TEXT_ID,0x00,0x96,0x82,line2[20],line2[21],line2[22],line2[23],0);
    }
}

void sidSendSettings()
{
    char line1[25];//888888888 13
    char line2[25]; //88888888 13

    memset(line1, ' ', 12);
    memset(line2, ' ', 12);
    line1[12] = '\0';
    line2[12] = '\0';

    strncpy(line1, settingsNames[settingsIndex], 12);

    if (settings.isEnabled(settingsIndex))
        memcpy(line2, " >ON<  OFF  ", 12);
    else
        memcpy(line2, "  ON  >OFF< ", 12);

    sidRequest();
    sendCAN(SID_TEXT_ID,0x45,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
    sendCAN(SID_TEXT_ID,0x04,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
    sendCAN(SID_TEXT_ID,0x03,0x96,0x81,line1[10],line1[11],0,0,0);
    sendCAN(SID_TEXT_ID,0x02,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
    sendCAN(SID_TEXT_ID,0x01,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
    sendCAN(SID_TEXT_ID,0x00,0x96,0x82,line2[10],line2[11],0,0,0);
}

//Classic openSID render 
void sidSendLiveText()
{
    char line1[25];//8888888888 13
    char line2[25];//8888888888  13
    memset(line1, ' ', 12);
    memset(line2, ' ', 12);
    line1[12] = '\0';
    line2[12] = '\0';

    char name[5];
    uint32_t raw;
    int32_t v;
    int pos;

    LivePresetName preset;

    /* ================= ROW 1 ================= */

    int symIdx1 = freezeActive ? freezeIndex : liveIndex - 1;

    if (symIdx1 >= 0 && symIdx1 < (int)LIVE_UI_COUNT) {

        memcpy_P(&preset, &LIVE_PRESET[symIdx1], sizeof(preset));
        const LiveSymbol* s = findSymbolInFlash(preset.name);

        getLiveMenuName(symIdx1, name);

        pos = 0;

        if (freezeActive)
            pos += snprintf(&line1[pos], 13 - pos, "** ");
        else
            pos += snprintf(&line1[pos], 13 - pos, "%d ", symIdx1 + 1);

        pos += snprintf(&line1[pos], 13 - pos, "%s ", name);

        if (!s) {
            // 🔥 SYMBOL NIE ISTNIEJE
            snprintf(&line1[pos], 13 - pos, "%*s", 12 - pos, "N/A");
        }
        else if (readLiveSymbol(*s, raw)) {
            v = scaleValue(s->name, raw);
            snprintf(&line1[pos], 13 - pos, "%*ld", 12 - pos, (long)v);
        }
        else {
            snprintf(&line1[pos], 13 - pos, "%*s", 12 - pos, "ERR");
        }
    }

    /* ================= ROW 2 ================= */

    int symIdx2 = liveIndex;

    if (symIdx2 >= 0 && symIdx2 < (int)LIVE_UI_COUNT) {

        memcpy_P(&preset, &LIVE_PRESET[symIdx2], sizeof(preset));
        const LiveSymbol* s = findSymbolInFlash(preset.name);

        getLiveMenuName(symIdx2, name);

        pos = 0;
        pos += snprintf(&line2[pos], 13 - pos, "%d ", symIdx2 + 1);
        pos += snprintf(&line2[pos], 13 - pos, "%s ", name);

        if (!s) {
            snprintf(&line2[pos], 13 - pos, "%*s", 12 - pos, "N/A");
        }
        else if (readLiveSymbol(*s, raw)) {
            v = scaleValue(s->name, raw);
            snprintf(&line2[pos], 13 - pos, "%*ld", 12 - pos, (long)v);
        }
        else {
            snprintf(&line2[pos], 13 - pos, "%*s", 12 - pos, "ERR");
        }
    }

    sidRequest();
    sendCAN(SID_TEXT_ID,0x45,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
    sendCAN(SID_TEXT_ID,0x04,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
    sendCAN(SID_TEXT_ID,0x03,0x96,0x81,line1[10],line1[11],0,0,0);
    sendCAN(SID_TEXT_ID,0x02,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
    sendCAN(SID_TEXT_ID,0x01,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
    sendCAN(SID_TEXT_ID,0x00,0x96,0x82,line2[10],line2[11],0,0,0);
}



//Get symbol names for UI LIVE from LIVE_MENU_NAMES[]
void getLiveMenuName(int index, char *out) {
    strncpy_P(out, LIVE_MENU_NAMES[index], 4);
    out[4] = '\0';
}

// UI SIX SYMBOL RENDER
void sidSendSixText() {

    char line1[25];
    char line2[25];

    memset(line1, ' ', 24);
    memset(line2, ' ', 24);
    line1[24] = '\0';
    line2[24] = '\0';

    bool extended = settings.isEnabled(0);
    uint8_t perLine = extended ? 5 : 3;
    uint8_t visibleSlots = extended ? 10 : 6;

    for (int i = 0; i < visibleSlots; i++)
    {
        int presetIdx;

        if (sixMode == SIX_EDIT && i == sixEditSlot)
            presetIdx = sixEditPreset - 1;
        else
            presetIdx = sixSlots[i] - 1;

        if (presetIdx < 0 || presetIdx >= (int)LIVE_UI_COUNT)
            continue;

        LivePresetName preset;
        memcpy_P(&preset, &LIVE_PRESET[presetIdx], sizeof(preset));

        const LiveSymbol* s = findSymbolInFlash(preset.name);

        uint32_t raw = 0;
        int32_t val = 0;

        if (s && readLiveSymbol(*s, raw))
            val = scaleValue(s->name, raw);

        char buf[5] = "    ";

        if (sixMode == SIX_NAMES ||
        (sixMode == SIX_EDIT && i == sixEditSlot))
        {
            getLiveMenuName(presetIdx, buf);
        }
        else
        {
            if (!s)
                memcpy(buf, " N/A", 4);
            else
                snprintf(buf, 5, "%4ld", (long)val);
        }

        char* dst = (i < perLine) ? line1 : line2;
        int pos = (i % perLine) * 4;

        memcpy(dst + pos, buf, 4);
    }

sidSendTextAdaptive(line1, line2);
}

char uiMsgLine1[25];
char uiMsgLine2[25];
uint32_t uiMsgUntil = 2000;   //much higher than 0 to prevent SID messages freeze

//wrapper for older SIDs
void showMessage(const char *l1,
                 const char *l2,
                 uint16_t durationMs,
                 ViewMode returnTo)
{
    showMessage(l1, l2, l1, l2, durationMs, returnTo);
}


//UI MESSAGE (TIMED POP-UPS) RENDER support for MY03+ SID
void showMessage(const char *shortL1,
                 const char *shortL2,
                 const char *longL1,
                 const char *longL2,
                 uint16_t durationMs,
                 ViewMode returnTo)
{
    bool extended = settings.isEnabled(0);

    const char *l1 = extended ? longL1 : shortL1;
    const char *l2 = extended ? longL2 : shortL2;

    const uint8_t lineLen = extended ? 24 : 12;

    // Bufory globalne masz już zadeklarowane jako 25 znaków
    // uiMsgLine1[25]
    // uiMsgLine2[25]

    // BEZPIECZNE kopiowanie
    snprintf(uiMsgLine1, lineLen + 1, "%s", l1 ? l1 : "");
    snprintf(uiMsgLine2, lineLen + 1, "%s", l2 ? l2 : "");

    uiReturnAfterMessage = returnTo;
    uiMsgUntil = millis() + durationMs;
    viewMode = UI_MESSAGE;
    lastRefresh = 0;
}


//wrapper for SID 9-3
void sidSendMessage(const char* line1,
                    const char* line2)
{
    sidSendMessage(line1, line2, line1, line2);
}
// SID MESSAGE RENDER
void sidSendMessage(
    const char* shortLine1,
    const char* shortLine2,
    const char* longLine1,
    const char* longLine2)
{
    bool extended = settings.isEnabled(0);

    char line1[25] = {0};
    char line2[25] = {0};

    const char* l1 = extended ? longLine1 : shortLine1;
    const char* l2 = extended ? longLine2 : shortLine2;

    if (!extended)
    {
        if (l1) snprintf(line1, sizeof(line1), "%s", l1);
        if (l2) snprintf(line2, sizeof(line2), "%s", l2);
    }
    else
    {
        if (l1) snprintf(line1, sizeof(line1), "%s", l1);
        if (l2) snprintf(line2, sizeof(line2), "%s", l2);
    }

    sidSendTextAdaptive(line1, line2);
}

// T5_MENU RENDER
void sidSendT5Menu()
{
    char line1[25];
    char line2[25];

    bool extended = settings.isEnabled(0);
    uint8_t len = extended ? 24 : 12;

    memset(line1, ' ', len);
    memset(line2, ' ', len);

    line1[len] = 0;
    line2[len] = 0;

    if (!extended)
        snprintf(line1, sizeof(line1), " T5 OpenSID ");
    else
        snprintf(line1, sizeof(line1), " T5 OpenSID High Res");

    snprintf(line2, sizeof(line2), "%s", T5MENU_TEXT[T5MenuIndex]);
    sidSendTextAdaptive(line1, line2);
}


/*/ AFR VIEW RENDER 
void sidSendAfrView(){
    char line1[25];  //88888888888 13
    char line2[25]; //8888888888 13
    memset(line1, ' ', 12);
    memset(line2, ' ', 12);
    line1[12] = 0;
    line2[12] = 0;

    strncpy(line1, afrViews[afrViewIndex].name, 12);
    // read AD_EGR
    uint32_t raw = 0;
    float afr = 0.0f;

    // find AD_EGR in flashTable.symbols
    for (uint16_t i = 0; i < flashTable.count; i++)
    {
        if (!strcmp(flashTable.symbols[i].name, "AD_EGR"))
        {
            readLiveSymbol(flashTable.symbols[i], raw);
            afr = computeAfr(
                (uint8_t)raw,
                afrViewIndex,
                afrFlash.A,
                afrFlash.B
            );
            break;
        }
    }

    snprintf(line2, 12, "%.2f", afr);

    sidRequest();
    sendCAN(SID_TEXT_ID, 0x45,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
    sendCAN(SID_TEXT_ID, 0x04,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
    sendCAN(SID_TEXT_ID, 0x03,0x96,0x81,line1[10],line1[11],0,0,0);
    sendCAN(SID_TEXT_ID, 0x02,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
    sendCAN(SID_TEXT_ID, 0x01,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
    sendCAN(SID_TEXT_ID, 0x00,0x96,0x82,line2[10],line2[11],0,0,0);
}*/


// AFR VIEW RENDER 
void sidSendAfrView(){
    char line1[25];  //88888888888 13
    char line2[25]; //8888888888 13
    memset(line1, ' ', 12);
    memset(line2, ' ', 12);
    line1[12] = 0;
    line2[12] = 0;

    strncpy(line1, afrViews[afrViewIndex].name, 12);
    // read AD_EGR
    uint32_t raw = 0;
    float afr = 0.0f;

    // find AD_EGR in flashTable.symbols
    for (uint16_t i = 0; i < flashTable.count; i++)
    {
        if (!strcmp(flashTable.symbols[i].name, "AD_EGR"))
        {
            readLiveSymbol(flashTable.symbols[i], raw);
            afr = computeAfr(
                (uint8_t)raw,
                afrViewIndex,
                afrFlash.A,
                afrFlash.B
            );
            break;
        }
    }

    snprintf(line2, 12, "%.2f", afr);

    sidRequest();
    sendCAN(SID_TEXT_ID, 0x45,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
    sendCAN(SID_TEXT_ID, 0x04,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
    sendCAN(SID_TEXT_ID, 0x03,0x96,0x81,line1[10],line1[11],0,0,0);
    sendCAN(SID_TEXT_ID, 0x02,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
    sendCAN(SID_TEXT_ID, 0x01,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
    sendCAN(SID_TEXT_ID, 0x00,0x96,0x82,line2[10],line2[11],0,0,0);
}

// AFR CFG RENDER 
void sidSendAfrConfig() {
    char line1[25], line2[25];  //888888888888 13
    memset(line1,' ',12);
    memset(line2,' ',12);
    line1[12]=0;
    line2[12]=0;

    if (afrCfgIndex == 0){
        memcpy(line1, "> EDIT     ", 12);
        memcpy(line2, "  LOAD DEF ", 12);
    }
    else {
        memcpy(line1, "  EDIT     ", 12);
        memcpy(line2, "> LOAD DEF ", 12);
    }

    sidRequest();
    sendCAN(SID_TEXT_ID,0x45,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
    sendCAN(SID_TEXT_ID,0x04,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
    sendCAN(SID_TEXT_ID,0x03,0x96,0x81,line1[10],line1[11],0,0,0);
    sendCAN(SID_TEXT_ID,0x02,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
    sendCAN(SID_TEXT_ID,0x01,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
    sendCAN(SID_TEXT_ID,0x00,0x96,0x82,line2[10],line2[11],0,0,0);
}

// AFR EDIT RENDER
void sidSendAfrEdit() {
    char line1[25], line2[25]; //8888888888888888  13
    memset(line1,' ',12);
    memset(line2,' ',12);
    line1[12]=0;
    line2[12]=0;

    if (afrEditIndex == 0)
        snprintf(line1,12,"> 0V: %.2f", afrConfig.A);
    else
        snprintf(line1,12,"  0V: %.2f", afrConfig.A);

    if (afrEditIndex == 1)
        snprintf(line2,12,"> 5V: %.2f", afrConfig.B);
    else
        snprintf(line2,12,"  5V: %.2f", afrConfig.B);

    sidRequest();
    sendCAN(SID_TEXT_ID,0x45,0x96,0x81,line1[0],line1[1],line1[2],line1[3],line1[4]);
    sendCAN(SID_TEXT_ID,0x04,0x96,0x81,line1[5],line1[6],line1[7],line1[8],line1[9]);
    sendCAN(SID_TEXT_ID,0x03,0x96,0x81,line1[10],line1[11],0,0,0);
    sendCAN(SID_TEXT_ID,0x02,0x96,0x82,line2[0],line2[1],line2[2],line2[3],line2[4]);
    sendCAN(SID_TEXT_ID,0x01,0x96,0x82,line2[5],line2[6],line2[7],line2[8],line2[9]);
    sendCAN(SID_TEXT_ID,0x00,0x96,0x82,line2[10],line2[11],0,0,0);
}

uint8_t pgmModRaw[6];
//PGM_MOD MENU RENDER. Prints text from pgmModRaw after AND-ed by getPgmFlagState()
void sidSendPgmMod()
{
    if (!pgmSymbol) return;

    bool extended = settings.isEnabled(0);
    const uint8_t lineLen = extended ? 24 : 12;

    char line1[25] = {0};
    char line2[25] = {0};

    for (int row = 0; row < 2; row++) {
        int idx = pgmIndex + row;
        if (idx >= PGM_FLAG_COUNT) continue;

        PgmFlag f;
        memcpy_P(&f, &pgmFlags[idx], sizeof(PgmFlag));

        bool on = (pgmModRaw[f.byteIndex] & f.mask) != 0;
        char* target = (row == 0) ? line1 : line2;

        if (!extended) {

            char name8[9];
            strncpy(name8, f.name, 8);
            name8[8] = 0;
            snprintf(target, 13, "%-8s %s", name8, on ? " ON" : "OFF");
        }
        else
            snprintf(target, 25, "%s %s",f.nameLong, on ? "ON" : "OFF");
    }

    sidSendTextAdaptive(line1, line2);
}

//DTC panel render
void sidSendDTC()
{

    char line1[25];
    char line2[25];

    bool extended = settings.isEnabled(0);
    uint8_t len = extended ? 24 : 12;

    memset(line1,' ',len);
    memset(line2,' ',len);

    line1[len] = 0;
    line2[len] = 0;

    if (dtcClearConfirm)
        {
            snprintf(line1,sizeof(line1),"Clear DTCs?");
            snprintf(line2,sizeof(line2),"Y:SET N:CLR");

            sidSendTextAdaptive(line1,line2);
            return;
        }

    //snprintf(line1, sizeof(line1),"   <%d/%d>",activeDTCCount ? dtcIndex + 1 : 0,activeDTCCount);
    // centers top row depending on DTCs amount
    char tmp[16];

    snprintf(tmp, sizeof(tmp),
            "<%d/%d>",
            activeDTCCount ? dtcIndex + 1 : 0,
            activeDTCCount);

    int pad = (12 - strlen(tmp)) / 2;

    memset(line1, ' ', 12);
    line1[12] = 0;

    memcpy(line1 + pad, tmp, strlen(tmp));

    if(activeDTCCount == 0)
        snprintf(line2,sizeof(line2),"No DTCs");
    else
        snprintf(line2,sizeof(line2),"%s",activeDTCs[dtcIndex].symbolName);

    sidSendTextAdaptive(line1,line2);
}

// ======================================================
// CAN HELPERS
// ======================================================

// Timeout handling for CAN messages + error counter handling
bool waitForCanFrame(CAN_FRAME &rx) {
    uint32_t start = millis();

    while (!Can0.available())
    {
        if (millis() - start > CAN_TIMEOUT_MS) {
            
            if (canTimeoutCnt < CAN_ERROR_ENTER)
                canTimeoutCnt++;

            if (canTimeoutCnt >= CAN_ERROR_ENTER){
                
                canTimeoutCnt = CAN_ERROR_ENTER;

                #if DEBUG_CAN
                    Serial.print("[waitForCanFrame()] canTimeoutCnt limit reached! ");
                    Serial.println(CAN_ERROR_ENTER);
                #endif

                sidState = SID_ERROR;
            }
            return false;
        }
    }
    Can0.read(rx);

    if (canTimeoutCnt > 0)
        canTimeoutCnt--;

    return true;
}

// ECU requests for symboltable or SW version
bool sendCommand(const uint8_t *cmd, size_t len)
{
    CAN_FRAME rx;
    for (size_t i = 0; i < len; ++i) {

        sendCAN_ECU(0x05, 0xC4, cmd[i], 0, 0, 0, 0, 0, 0);
        if (!waitForCanFrame(rx)) {
            #if DEBUG_CAN
                Serial.println("[sendcommand()] Send command to ECU failed.");
            #endif
            return false;
        }
    }
    #if DEBUG_CAN
        Serial.println("[sendcommand()] Send command to ECU success.");
    #endif
    return true;
}

// ======================================================
// SYMBOLTABLE HELPERS
// ======================================================

// LOAD SYMBOLTABLE FLASH AREA TO RAM
void loadSymboltableFromFlash()
{
    byte *dst = (byte*)&flashTable;
    for (uint32_t i = 0; i < sizeof(FlashSymbolTable); i++)
        dst[i] = flash.read(FLASH_ADDR_SYMBOLTABLE + i);

    // ================= CRC VALIDATION =================
    if (flashTable.valid == 0xA5)
    {
        uint32_t crcCalc = calculateCRC32(
            (uint8_t*)&flashTable,
            offsetof(FlashSymbolTable, crc)
        );

        if (crcCalc != flashTable.crc)
        {
            #if DEBUG_SETUP
                Serial.println("[loadSymboltableFromFlash()] Symboltable CRC fail.");
            #endif
            flashTable.valid = 0;  // wymusi download
        }
    }
}

// SAVE DOWNLOADED SYMBOLTABLE FROM BUFFER TO FLASH 
void saveFlash() {

    flashTable.valid = 0;   // wyłączamy najpierw valid

    flashTable.crc = calculateCRC32(
        (uint8_t*)&flashTable,
        offsetof(FlashSymbolTable, crc)
    );

    flashTable.valid = 0xA5;

    flash.write(FLASH_ADDR_SYMBOLTABLE,
                (byte*)&flashTable,
                sizeof(FlashSymbolTable));
}

// HEX PARSER
uint16_t hex4ToU16(const char *s) {
    uint16_t v = 0;
    for (int i = 0; i < 4; i++)
    {
        char c = s[i];
        v <<= 4;
        if (c >= '0' && c <= '9') v |= c - '0';
        else if (c >= 'A' && c <= 'F') v |= c - 'A' + 10;
    }
    return v;
}

// PARSE ONE SYMBOL LINE in symboltable
bool parseSymbolLineToStruct(const char *line, LiveSymbol &out)
{
    if (strlen(line) < 9) return false;

    uint16_t addr = hex4ToU16(line);
    uint16_t len  = hex4ToU16(line + 4);

    out.address = addr;
    out.size = len;

    if (len == 1)
        out.type = LIVE_U8;
    else if (len == 2)
        out.type = LIVE_U16;
    else if (len == 4)
        out.type = LIVE_U32;
    else if (len > 4)
        out.type = LIVE_BYTES;
    else
        return false; // len == 0 albo coś dziwnego

    strncpy(out.name, line + 8, sizeof(out.name) - 1);
    out.name[sizeof(out.name) - 1] = '\0';

    return true;
}

// command for SW version, check || download and validation
bool requestECUSoftwareVersion()
{
    symbolLinePos = 0;
    ecuVersion[0] = '\0';

    #if DEBUG_SETUP
        Serial.println("Requesting ECU software version...");
    #endif

    if (!sendCommand(READ_VERSION_CMD, sizeof(READ_VERSION_CMD)))
        return false;

    CAN_FRAME rx;

    while (true)
    {
        sendCAN_ECU(0x05, 0xC6, 0, 0, 0, 0, 0, 0, 0); //ACK

        if (!waitForCanFrame(rx))
            return false;

        uint8_t b = rx.data.byte[2];
        if (b == 0x0D) continue;

        if (b == 0x0A)
        {
            symbolLine[symbolLinePos] = '\0';
            strncpy(ecuVersion, symbolLine, sizeof(ecuVersion) - 1);
            ecuVersion[sizeof(ecuVersion) - 1] = '\0';
            break;
        }
        else if (symbolLinePos < SYMBOL_LINE_MAX - 1)
        {
            symbolLine[symbolLinePos++] = (char)b;
        }
    }

    // validate 1st step: starting "A5" + 12 signs
    if (strncmp(ecuVersion, "A5", 2) != 0 || strlen(ecuVersion) != 12)
    {
        #if DEBUG_SETUP
            Serial.print("Invalid ECU version: ");
            Serial.println(ecuVersion);
        #endif
        return false;
    }
    // validate 2nd: all signs ASCII printable
    for (int i = 0; i < 12; i++)
    {
        char c = ecuVersion[i];

        if (c < 32 || c > 126) return false; // only printable ASCII allowed
    }
    #if DEBUG_SETUP
        Serial.print("ECU version OK: ");
        Serial.println(ecuVersion);
    #endif
    return true;
}

//download only live preset symbols from ECU
bool isSymbolInLivePreset(const char *name) {
    LivePresetName preset;
    for (uint16_t i = 0; i < LIVE_COUNT; i++) {
        memcpy_P(&preset, &LIVE_PRESET[i], sizeof(preset));
        if (strcmp(preset.name, name) == 0)
            return true;
    }
    return false;
}

#if DEBUG_SETUP
void printFlashSymbolTable() {

    if (flashTable.valid != 0xA5) {
        Serial.println("Flash data INVALID");
        return;
    }

    Serial.print("Version: ");
    Serial.println(flashTable.version);
    Serial.print("Symbol count: ");
    Serial.println(flashTable.count);

    for (uint16_t i = 0; i < flashTable.count; i++) {
        LiveSymbol &s = flashTable.symbols[i];

        Serial.print(i);
        Serial.print(": ");
        Serial.print(s.name);
        Serial.print(" 0x");
        Serial.print(s.address, HEX);
        Serial.print(" len=");
        Serial.print(s.size);
        Serial.print(" type=");

        if (s.type == LIVE_U8)
            Serial.println("U8");
        else if (s.type == LIVE_U16)
            Serial.println("U16");
        else if (s.type == LIVE_U32)
            Serial.println("U32");
        else
            Serial.println("BYTES");
    }
    Serial.println("===== END FLASH SYMBOL TABLE =====");
}
#endif

// SYMBOL TABLE PARSER
void parseSymbolLine(const char *line, size_t len) {
    
    if (len == 0) return;

    if (!strcmp(line, "END")) {

        symbolTableFinished = true;

        if (waitingForValidStart) {

            uint32_t t = millis() - flushStartTime;
            #if DEBUG_SETUP
            Serial.print("[parseSymbolLine()] Flush time: ");
            Serial.print(t);
            Serial.println(" ms");
            #endif
        }
        else {
            uint32_t t = millis() - tableStartTime;
            #if DEBUG_SETUP
            Serial.print("[parseSymbolLine()] Symbol table read time: ");
            Serial.print(t);
            Serial.println(" ms");
            #endif
        }
        return;
    }
    // 1st line - SW VERSION 
    if (symbolLineCount == 0)
    {
        if (strncmp(line, "A5", 2) != 0 || strlen(line) != 12) {

            waitingForValidStart = true;
            flushStartTime = millis();
            return;
        }
        else {

            waitingForValidStart = false;
            strncpy(flashTable.version, line, sizeof(flashTable.version) - 1);
            flashTable.version[sizeof(flashTable.version) - 1] = '\0';
        }
    }
    else {

        if (!waitingForValidStart) {

            LiveSymbol tmp;

            if (parseSymbolLineToStruct(line, tmp)) {

                if (isRequiredSymbol(tmp.name))
                {
                    if (flashTable.count < MAX_SYMBOLS)
                        flashTable.symbols[flashTable.count++] = tmp;
                }
            }
        }
    }

    if (!waitingForValidStart)
        symbolLineCount++;
}

/*
    bool timeout(CAN_FRAME &rx) {
    uint32_t start = millis();
    while (!Can0.available())
    {
        if (millis() - start > CAN_TIMEOUT_MS)
            return false;
    }
    Can0.read(rx);
    return true;
    }
    */

//download symboltable
bool loadSymbolsStreamed() {
    symbolLinePos = 0;
    symbolTableFinished = false;
    symbolLineCount = 0;
    waitingForValidStart = true;
    flashTable.count = 0;
    tableStartTime = millis();

    if (!sendCommand(READ_SYMBOLS_CMD, sizeof(READ_SYMBOLS_CMD)))
        return false;

    CAN_FRAME rx;

    while (!symbolTableFinished) {

        sendCAN_ECU(0x05, 0xC6, 0, 0, 0, 0, 0, 0, 0); //ack

        if (!waitForCanFrame(rx))
            return false;

        uint8_t b = rx.data.byte[2];
        if (b == 0x0D) 
          continue;
        if (b == 0x0A) {

            symbolLine[symbolLinePos] = '\0';
            parseSymbolLine(symbolLine, symbolLinePos);
            symbolLinePos = 0;
        }
        else if (symbolLinePos < SYMBOL_LINE_MAX - 1)
            symbolLine[symbolLinePos++] = (char)b;
    }
    return !waitingForValidStart;
}

//return pointer to flash symbol
const LiveSymbol* findSymbolInFlash(const char* name) {
    if (flashTable.valid != 0xA5)
        return nullptr;

    for (uint16_t i = 0; i < flashTable.count; i++) {
        if (!strcmp(flashTable.symbols[i].name, name)) {
            return &flashTable.symbols[i];
        }
    }
    return nullptr;
}

bool saveSixSlotsIfChanged()
{
    uint8_t sixSlotsFlash[10];

    for (int i = 0; i < 10; i++) sixSlotsFlash[i] = flash.read(FLASH_ADDR_SIXVIEW + i);

    if (memcmp(sixSlots, sixSlotsFlash, 10) == 0) return false;

    for (int i = 0; i < 10; i++) flash.write(FLASH_ADDR_SIXVIEW + i, sixSlots[i]);

    return true;
}

// ======================================================
// CAN HELPERS
// ======================================================

void sendCAN(uint32_t id,
             uint8_t b0,uint8_t b1,uint8_t b2,uint8_t b3,
             uint8_t b4,uint8_t b5,uint8_t b6,uint8_t b7)
{
    CAN_FRAME tx;
    tx.id = id;
    tx.extended = false;
    tx.length = 8;
    tx.data.byte[0]=b0; tx.data.byte[1]=b1;
    tx.data.byte[2]=b2; tx.data.byte[3]=b3;
    tx.data.byte[4]=b4; tx.data.byte[5]=b5;
    tx.data.byte[6]=b6; tx.data.byte[7]=b7;
    Can1.sendFrame(tx);
}

void sendCAN_ECU(uint32_t id,
                 uint8_t b0,uint8_t b1,uint8_t b2,uint8_t b3,
                 uint8_t b4,uint8_t b5,uint8_t b6,uint8_t b7)
{
    CAN_FRAME tx;
    tx.id = id;
    tx.extended = false;
    tx.length = 8;
    tx.data.byte[0]=b0; tx.data.byte[1]=b1;
    tx.data.byte[2]=b2; tx.data.byte[3]=b3;
    tx.data.byte[4]=b4; tx.data.byte[5]=b5;
    tx.data.byte[6]=b6; tx.data.byte[7]=b7;

    #if DEBUG_SRAM
        debugPrintCanTx(tx.id, tx.data.byte);
    #endif

    Can0.sendFrame(tx);
}

#if DEBUG_SRAM
void debugPrintCanTx(uint32_t id, const uint8_t *d)
{
    Serial.print("[CAN TX] ID=0x");
    Serial.print(id, HEX);
    Serial.print(" DATA=");
    for (int i = 0; i < 8; i++) {
        if (d[i] < 0x10) Serial.print("0");
        Serial.print(d[i], HEX);
        Serial.print(" ");
    }
    Serial.println();
}
#endif

// ======================================================
// T5 SRAM WRITE HELPERS
// ======================================================

// ASCII WRITE WAAAADD<CR>
bool writeSRAM_T5(uint16_t address, uint8_t value) {
    char cmd[10];
    snprintf(cmd, sizeof(cmd), "W%04X%02X\r", address, value);

    #if DEBUG_SRAM
        Serial.print("[SRAM WRITE] CMD=\"");
        Serial.print(cmd);
        Serial.println("\"");
    #endif

    for (int attempt = 1; attempt <= SRAM_WRITE_RETRIES; attempt++) {

        bool ok = true;

        for (int i = 0; cmd[i] != '\0'; i++) {

            uint8_t frame[8] = {
                0xC4,
                (uint8_t)cmd[i],
                0x00,0x00,0x00,0x00,0x00,0x00
            };

            sendCAN_ECU(
                0x06,
                frame[0], frame[1], frame[2], frame[3],
                frame[4], frame[5], frame[6], frame[7]
            );

            if (!waitAck(0xC6, 10)) {
                ok = false;
                break;
            }
        }

        if (ok)
            return true;

        delay(2);
    }

    return false;
}

//Timeout for SRAM wiring commands
bool waitAck(uint8_t opcode, uint8_t timeoutMs)
{
    CAN_FRAME rx;
    uint32_t t0 = millis(); // enough for timeout store

    while (millis() - t0 < timeoutMs) {   
        if (Can0.available()) {
            Can0.read(rx);
            if (rx.id == 0x0C && rx.data.byte[0] == opcode)
                return true;
        }
    }
    #if DEBUG_SRAM
        Serial.println("ECU ACK TIMEOUT");
    #endif
    return false;
}

// BLOCK WRITE <0xA5> FUNCTION
bool writeSRAM_Block_T5(uint32_t address, const uint8_t* data, uint8_t len) {

    if (len == 0 || len > 6)
        return false;

    const uint32_t timeoutMs = 10;

    // =====================================================
    // PHASE 1 – COMMAND FRAME
    // A5 00 00 AA BB LL 00 00
    // =====================================================

    sendCAN_ECU(0x05,0xA5,0x00,0x00,(address >> 8) & 0xFF,address & 0xFF,len,0x00,0x00);

    if (!waitAck(0xA5, timeoutMs)) {
        #if DEBUG_SRAM
            Serial.println("[SRAM A5] CMD ACK FAIL");
        #endif
        return false;
    }

    // =====================================================
    // PHASE 2 – DATA FRAME
    // 00 D0 D1 D2 D3 D4 D5 00
    // =====================================================

    uint8_t d0 = (len > 0) ? data[0] : 0x00;
    uint8_t d1 = (len > 1) ? data[1] : 0x00;
    uint8_t d2 = (len > 2) ? data[2] : 0x00;
    uint8_t d3 = (len > 3) ? data[3] : 0x00;
    uint8_t d4 = (len > 4) ? data[4] : 0x00;
    uint8_t d5 = (len > 5) ? data[5] : 0x00;

    sendCAN_ECU(0x05,0x00,d0,d1,d2,d3,d4,d5,0x00);

    if (!waitAck(0x00, timeoutMs)) {
        #if DEBUG_SRAM
            Serial.println("[SRAM A5] DATA ACK TIMEOUT");
        #endif
        return false;
    }
    #if DEBUG_SRAM
        Serial.println("[SRAM A5] WRITE OK");
    #endif
    return true;
}

// USED TO DETERMINE WRITE METHOD (BLOCK METHOD <A5> WHEN ONGINE OFF, ASCII METHOD <W> WHEN ENGINE RUNNING. ASCII METHOD NEEDS RAM UNLOCKED)
bool isEngineRunning() {
    const LiveSymbol* s = findSymbolInFlash("Rpm");
    if (!s) {
        #if DEBUG_SRAM
            Serial.println("isEngineRunning(): Could not find Rpm! symbol address in flash.");
        #endif
        return false;
    }
    uint32_t raw;
    if (!readLiveSymbol(*s, raw)){
        #if DEBUG_SRAM
            Serial.println("isEngineRunning(): Read Rpm! symbol failed.");
        #endif
        return false;
    }
    //return 1; //for testing
    return (raw > 0);
}

//AUTO-DETERMINE RAM WRITE METHOD IN PGM_MOD! VIEW, DEPENDING ON ENGINE STATE
bool writeSRAM_T5_Auto(uint32_t address, const uint8_t* data, uint8_t len) {
    bool engineRunning = isEngineRunning();

    if (!engineRunning) {
        #if DEBUG_SRAM
            Serial.println("[SRAM] Engine OFF → BLOCK MODE");
        #endif
        return writeSRAM_Block_T5(address, data, len);
    } 
    
    else {
        #if DEBUG_SRAM
            Serial.println("[SRAM] Engine RUNNING → ASCII MODE");
        #endif
        for (uint8_t i = 0; i < len; i++) {

            if (!writeSRAM_T5(address + i, data[i])) {
                return false;
            }
        }
        return true;
    }
}

// ======================================================
// SID HELPERS
// ======================================================

void sidRequest(){
    sendCAN(0x358, 0x21,0x00,0x03,0x32,0,0,0,0);
}

void sidRelease(){
    sendCAN(0x358, 0x21,0x00,0xFF,0x32,0,0,0,0);
}

void sidBeep() {
  sendCAN(0x430, 0x80, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
}

//=====================================================
// Datalogging
//=====================================================

// Get AFR & lambda calcs for AFR_VIEW
float computeAfr(uint8_t adEgrRaw, uint8_t viewIndex, float A, float B) {
    // STAG AFR: Lambda = 0,12 * (ADC_voltage) + 0,7
    // A: Lambda for 0V
    // B: Lambda for 5V
    float x = adEgrRaw / 255.0f;   //linear interpolation to 0.0 – 1.0

    switch (viewIndex)
    {
        case 0: // Lambda
            return x * (B - A) + A;

        case 1: // AFR(E00)
            return (x * (B - A) + A) * 14.7f;

        case 2: // AFR(E85)
            return (x * (B - A) + A) * 9.8f;

        case 3: // AFR(Meth)
            return (x * (B - A) + A) * 6.4f;

        case 4: // AFR(LPG)
            return (x * (B - A) + A) * 15.5f;

        default:
            return x * (B - A) + A;
    }
}

/*/ Read live symbol values (U8 and U16 only)
bool readLiveSymbol(const LiveSymbol &s, uint32_t &raw) {
    
    raw = 0;
    uint16_t addr = s.address + 5; //only 16-byte adresses

    sendCAN_ECU(0x05,0xC7,addr >> 24, addr >> 16, addr >> 8, addr, 0x00, 0x00, 0x00);

    uint32_t t0 = millis();
    CAN_FRAME rx;

    if (!waitForCanFrame(rx))
        return false;

    if (s.type == LIVE_U8)
        raw = rx.data.byte[7];
    else
        raw = ((uint32_t)rx.data.byte[7] << 8) | rx.data.byte[6];

    ///////////////////////////////////////////////////////////////////////////////
    #if DEBUG_LIVE
    if (!inMisfireProcessing){
        int32_t scaled = scaleValue(s.name, raw);

        Serial.print("{\"");
        Serial.print(s.name);
        Serial.print("\",\"0x");

        if (s.type == LIVE_U8)
        {
            if (raw < 0x10) Serial.print("0");
            Serial.print(raw, HEX);
        }
        else
        {
            if (raw < 0x1000) Serial.print("0");
            if (raw < 0x0100) Serial.print("0");
            if (raw < 0x0010) Serial.print("0");
            Serial.print(raw, HEX);
        }

        Serial.print("\",\"");
        Serial.print(scaled);

        Serial.print("\",\"0x");
        Serial.print(s.address, HEX);
        Serial.println("\"}");
    }
    #endif
    
    ////////////////////////////////////////////////////////////////////////////////

    return true;
}
*/

// Read live symbol values
bool readLiveSymbol(const LiveSymbol &s, uint32_t &raw)
{
    raw = 0;

    uint16_t addr = s.address + 5;    // only 16-bit addresses

    sendCAN_ECU(
        0x05,
        0xC7,
        addr >> 24,
        addr >> 16,
        addr >> 8,
        addr,
        0x00,
        0x00,
        0x00);

    CAN_FRAME rx;

    if (!waitForCanFrame(rx))
        return false;

    switch (s.type)
    {
        case LIVE_U8:
            raw = rx.data.byte[7];
            break;

        case LIVE_U16:
            raw =
                ((uint32_t)rx.data.byte[7] << 8) |
                 (uint32_t)rx.data.byte[6];
            break;

        case LIVE_U32:
            raw =
                ((uint32_t)rx.data.byte[7] << 24) |
                ((uint32_t)rx.data.byte[6] << 16) |
                ((uint32_t)rx.data.byte[5] << 8 ) |
                 (uint32_t)rx.data.byte[4];
            break;

        default:
            return false;
    }

#if DEBUG_LIVE
    if (!inMisfireProcessing)
    {
        int32_t scaled = scaleValue(s.name, raw);

        Serial.print("{\"");
        Serial.print(s.name);
        Serial.print("\",\"0x");

        switch (s.type)
        {
            case LIVE_U8:
                if (raw < 0x10) Serial.print("0");
                Serial.print(raw, HEX);
                break;

            case LIVE_U16:
                if (raw < 0x1000) Serial.print("0");
                if (raw < 0x0100) Serial.print("0");
                if (raw < 0x0010) Serial.print("0");
                Serial.print(raw, HEX);
                break;

            case LIVE_U32:
                if (raw < 0x10000000UL) Serial.print("0");
                if (raw < 0x01000000UL) Serial.print("0");
                if (raw < 0x00100000UL) Serial.print("0");
                if (raw < 0x00010000UL) Serial.print("0");
                if (raw < 0x00001000UL) Serial.print("0");
                if (raw < 0x00000100UL) Serial.print("0");
                if (raw < 0x00000010UL) Serial.print("0");
                Serial.print(raw, HEX);
                break;
        }

        Serial.print("\",\"");
        Serial.print(scaled);

        Serial.print("\",\"0x");
        Serial.print(s.address, HEX);
        Serial.println("\"}");
    }
#endif

    return true;
}


// Symbols scaling
int32_t scaleValue(const char *n, uint32_t r) {

    if (!strcmp(n,"Rpm"))
        return (int32_t)r * 10;

    if (!strcmp(n,"Lambdaint") || !strcmp(n,"Adapt_injfaktor!") || !strcmp(n,"Adapt_inj_imat!"))
        return (((int32_t)r-128) * 2500) >> 7;   // +/- 128 >> +-/ 2500 like in T7. Should I got with 1,25 scalina like T5Suite2?

    if (!strcmp(n,"Insptid_ms10"))
        return (int32_t)r;        // 0.1 ms → *100

    if (!strcmp(n,"Batt_volt"))
        return (int32_t)r;        // 0.1 V → *100

    if (!strcmp(n,"Medeltrot"))
        return ((int32_t)r - 34) * 0.45;  //8bit value, actual max 221. 255-34=221.  /2,2 for 0-100% resolution

    if (!strcmp(n,"Lufttemp") || !strcmp(n,"Kyl_temp")) {
        int32_t t = (r > 128) ? -(256 - r) : r;
        return t;
    }

    if (!strcmp(n,"Knock_average") || !strcmp(n,"Spik_count"))
        return (int32_t)r;

    if (!strcmp(n,"AD_EGR")) {
        return (int32_t)(r * afrGain + afrOffset);
    }

    if (!strcmp(n,"Apc_decrese"))
        return (int32_t)r;

    if (!strcmp(n,"P_medel") || !strcmp(n,"P_Manifold10") || !strcmp(n,"Max_tryck") || !strcmp(n,"Regl_tryck") || !strcmp(n,"P_Manifold") || !strcmp(n,"Medeltryck")){
        if(settings.isEnabled(2))
            return ((int32_t)r * 1.2 - 100); // 3bar map
        else
            return ((int32_t)r * 1 - 100); // 2.5bar map
    }
    if (!strcmp(n,"Ign_angle") || !strcmp(n,"Knock_offset1234") || !strcmp(n,"Knock_offset1") || !strcmp(n,"Knock_offset2") || !strcmp(n,"Knock_offset3") || !strcmp(n,"Knock_offset4") || !strcmp(n,"Ign_offset!")) {
        int32_t v = (r > 32000) ? -(65536 - r) : r;
        return v;   // 0.1 deg → *100
    }

    if (!strcmp(n,"Apc_adapt")) {
        int32_t v = (r > 32000) ? -(65536 - r) : r;
        return v;   // 0.1 deg → *100
    }

    if (!strcmp(n,"P_fak") || !strcmp(n,"I_fak") || !strcmp(n,"D_fak")){
        int32_t v = (r > 32000) ? -(65535 - r) : r;
        return v;   // 0.1 deg → *100
    }

    return (int32_t)r;
}

//READ PGM_MOD! SYMBOL BASED ON SYMBOLTABLE ADDRESS IN MEMORY. MAPS DATA TO pgmModRaw[6].
bool readPgmMod() {

    for (int i = 0; i < 6; i++)
        pgmModRaw[i] = 0;

    const LiveSymbol* s = findSymbolInFlash("Pgm_mod!");
    if (!s) return false;
    // READ SRAM BLOCK
    sendCAN_ECU(0x05, 0xC7, (s->address + 5) >> 24, (s->address + 5) >> 16, (s->address + 5) >> 8, (s->address + 5), 0x00, 0x00, 0x00 );

    CAN_FRAME rx;
    if (!waitForCanFrame(rx))
        return false;

    // ECU sends reversed bytes: byte7 = first data byte
    for (int i = 0; i < 6; i++)
        pgmModRaw[i] = rx.data.byte[7 - i];

    return true;
}

//AND pgmModRaw with pgmFlags[]
bool getPgmFlagState(int index) {
    PgmFlag f;
    memcpy_P(&f, &pgmFlags[index], sizeof(PgmFlag));
    return (pgmModRaw[f.byteIndex] & f.mask) != 0;
}

//read DTCs when enter DTC menu
void readAllDTC()
{
    activeDTCCount = 0;

    for (uint16_t i = 0; i < DTC_PRESET_COUNT; i++)
    {
        const LiveSymbol* s =
            findSymbolInFlash(DTC_PRESET[i]);

        if (!s)
        {
            #if DEBUG_DTC
                Serial.print("[DTC] Missing symbol: ");
                Serial.println(DTC_PRESET[i]);
            #endif
            continue;
        }

        uint32_t raw = 0;

        if (!readLiveSymbol(*s, raw))
        {
            #if DEBUG_DTC
                Serial.print("[DTC] Read failed: ");
                Serial.print(DTC_PRESET[i]);
            #endif
            continue;
        }

        uint8_t status = raw & 0xFF;
        #if DEBUG_DTC
            Serial.print("[DTC] ");
            Serial.print(DTC_PRESET[i]);

            Serial.print(" status=0x");
            if (status < 0x10)
                Serial.print('0');
            Serial.print(status, HEX);

            if (status & 0x08)
                Serial.print(" CONFIRMED");

            Serial.print(" addr=0x");
            Serial.println(s->address, HEX);
        #endif

        if (status & 0x08)      // confirmedDTC
        {
            if (activeDTCCount < 64)
            {
                activeDTCs[activeDTCCount].symbolName =
                    DTC_PRESET[i];

                activeDTCs[activeDTCCount].status =
                    status;

                activeDTCs[activeDTCCount].address =
                    s->address;

                activeDTCCount++;
            }
        }
    }
    #if DEBUG_DTC
        Serial.print("===== ACTIVE DTC COUNT = ");
        Serial.print(activeDTCCount);
        Serial.println(" =====");
    #endif
}

// clear active DTCs
bool clearAllDTC()
{
    for (uint8_t i = 0; i < activeDTCCount; i++)
    {
        uint8_t zero = 0;

        bool ok = writeSRAM_T5_Auto(activeDTCs[i].address,&zero,1);

        #if DEBUG_DTC
            Serial.print("[DTC CLEAR] ");
            Serial.print(activeDTCs[i].symbolName);
            Serial.print(" addr=0x");
            Serial.print(activeDTCs[i].address, HEX);
            Serial.print(" ");

            Serial.println(ok ? "OK" : "FAIL");
        #endif
    }

    readAllDTC();
    #if DEBUG_DTC
        Serial.print("===== DTC CLEAR DONE, ACTIVE=");
        Serial.print(activeDTCCount);
        Serial.println(" =====");
    #endif
}

//DTC helper
bool isSymbolInDTCPreset(const char* name)
{
    for (uint16_t i = 0; i < DTC_PRESET_COUNT; i++)
    {
        if (!strcmp(name, DTC_PRESET[i]))
            return true;
    }

    return false;
}

//DTC wrapper
bool isRequiredSymbol(const char* name)
{
    if (isSymbolInLivePreset(name))
        return true;

    if (isSymbolInDTCPreset(name))
        return true;

    return false;
}

//DTC dispatcher sniffer
bool readRawRamByte(uint16_t addr, uint8_t &value)
{
    sendCAN_ECU(
        0x05,
        0xC7,
        0x00,
        0x00,
        (addr + 5) >> 8,
        (addr + 5) & 0xFF,
        0x00,
        0x00,
        0x00);

    CAN_FRAME rx;

    if (!waitForCanFrame(rx))
        return false;

    value = rx.data.byte[7];

    return true;
}

// DEBUG FOR OBD2 MAPPING
#if DEBUG_DTC
void dumpDtcSubcodes()
{
    for (uint16_t a = 0x4030; a <= 0x4060; a++)
    {
        uint8_t v;

        if (readRawRamByte(a, v))
        {
            Serial.print("0x");

            if (a < 0x1000)
                Serial.print("0");

            Serial.print(a, HEX);

            Serial.print(" = 0x");

            if (v < 0x10)
                Serial.print("0");

            Serial.println(v, HEX);
        }
    }
}
#endif

void setup()
{
    #if SERIAL_ENABLE
        Serial.begin(115200);
        while (!Serial);
        delay(200);
        Serial.print("SW version: v");
        Serial.println(SW_VERSION);
    #else
        disableUSBPLL();
    #endif


    Can0.begin(615384); //T5 CAN init
    Can1.begin(47619);  //SID CAN init
    Can1.watchFor();
    Can0.watchFor();
    settings.load();
    loadSymboltableFromFlash(); //LOAD SYMBOLTABLE FROM FLASH TO RAM IF PRESENT
    loadAfrFromFlash();  //LOAD AFR CONFIG PARAMETERS FROM FLASH TO RAM.

    disableUnusedPeripherals();

    if (SYMBOLTABLE_DOWNLOAD_DISABLE) {

        #if DEBUG_SETUP
        Serial.println("SYMBOLTABLE_DOWNLOAD_DISABLE = 1");
        Serial.println("Using preset symbol table.");
        #endif

        flashTable.count = DEFAULT_SYMBOLS_RAM_COUNT;
        flashTable.valid = 0xA5;
        strcpy(flashTable.version, "DEF.ADDRESS ");

        for (int i = 0; i < DEFAULT_SYMBOLS_RAM_COUNT; i++)
            flashTable.symbols[i] = defaultSymbolsRAM[i];
    }

    else {
        #if DEBUG_SETUP
        Serial.println("SYMBOLTABLE_DOWNLOAD_DISABLE = 0");
        Serial.println("ECU version synchronization...");
        #endif

        while (!requestECUSoftwareVersion()) {
            #if DEBUG_SETUP
            Serial.println("ECU version invalid or no response, retrying...");
            delay(SW_VER_TIMEOUT_MS);
            #endif
        }
        #if DEBUG_SETUP
        Serial.println("ECU version sync OK.");
        #endif

        while (true)
        {
            // CASE 1: FLASH-SAVED SW VERSION MATCHES ECU SW VERSION
            if (flashTable.valid == 0xA5)
            {
                #if DEBUG_SETUP
                Serial.print("Flash version: ");
                Serial.println(flashTable.version);
                #endif

                if (!strcmp(flashTable.version, ecuVersion)) {
                    #if DEBUG_SETUP
                    Serial.println("Flash symbol table matches ECU version.");
                    Serial.println("Symbol table will NOT be requested.");
                    break; 
                    #endif
                }
                #if DEBUG_SETUP
                    else Serial.println("Flash symbol table version differs from ECU.");
                #endif
            }
            #if DEBUG_SETUP
                else Serial.println("No valid symbol table in flash.");
            #endif

            // CASE 2: FLASH EMPTY OR NOT MATCHING ECU VERSION → DOWNLOAD SYMBOLTABLE FROM ECU
            bool ok = loadSymbolsStreamed();
            if (ok) {
                flashTable.valid = 0xA5;
                saveFlash();
                #if DEBUG_SETUP
                    Serial.println("Symbol table saved to flash.");
                    //printFlashSymbolTable();  //remeber to on if debug setup is on (declaration is also within ifdef)
                #endif
                break;   
            }
            // CASE 3: ERROR → RETRY
            #if DEBUG_SETUP
                Serial.println("Symbol table error, retrying...");
            #endif
            delay(SYMBOLTABLE_RETRY_MS);
        }
    }

    // LOAD 6-SYMBOL VIEW PRESET
    bool extended = settings.isEnabled(0);
    uint8_t visibleSlots = extended ? 10 : 6;
    for (int i = 0; i < visibleSlots; i++)
        sixSlotsFlash[i] = flash.read(FLASH_ADDR_SIXVIEW + i);

    bool valid = true;
    
    for (int i = 0; i < visibleSlots; i++) {
        if (sixSlotsFlash[i] == 0 || sixSlotsFlash[i] >= LIVE_UI_COUNT) {
            valid = false;
            break;
        }
    }

    if (valid) {
        memcpy(sixSlots, sixSlotsFlash, sizeof(sixSlots));
        #if DEBUG_FLASH_PRESETS
            Serial.println("[FLASH: SIX VIEW] sixSlots preset loaded");
        #endif
    }
    #if DEBUG_FLASH_PRESETS
        else Serial.println("[FLASH: SIX VIEW] No preset change, using defaults");
    #endif

    //LOAD OPEN LOOP TRESHOLD FOR ACTIVE FUEL ALGORITHM
    const LiveSymbol* openLoopSym =
        findSymbolInFlash("Open_loop!");

    #if DEBUG_SETUP
        Serial.println("---- SETUP COMPLETED ----");
    #endif
}

void loop()
{
    CAN_FRAME rx;


    if (sidState == SID_ERROR) {

        //combo buttons handler
        if (Can1.available()) {
            Can1.read(rx);
            if (rx.id == 0x290) {
                bool up    = rx.data.byte[3] & (1<<4);
                bool down  = rx.data.byte[3] & (1<<5);
                bool combo = up && down;
                if (combo && !comboPrev)
                    {
                        sidSendMessage(
                        "CAN OFFLINE!","CHECK WIRING",
                        "CAN off! Check wiring","T5 OpenSID disabled"
                        );
                    }
    
            }
        }
      CANError();
    }
    else {

              // Clear CAN dummy (ACKs from write())
        while (Can0.available()) {
            CAN_FRAME dummy;
            Can0.read(dummy);
        }

        if (Can1.available()) {
            Can1.read(rx);

            if (rx.id == 0x290) {
                bool clr   = rx.data.byte[3] & (1<<7);
                bool set   = rx.data.byte[3] & (1<<6);
                bool up    = rx.data.byte[3] & (1<<4);
                bool down  = rx.data.byte[3] & (1<<5);
                
                bool volPlus    = rx.data.byte[2] & (1<<6);
                bool volMinus   = rx.data.byte[2] & (1<<7);
                bool SCR        = rx.data.byte[2] & (1<<5);
                bool NXT        = rx.data.byte[2] & (1<<2);
                //bool seekPlus   = rx.data.byte[2] & (1<<4);
                //bool seekMinus  = rx.data.byte[2] & (1<<3);
                up   = up   || volPlus;
                down = down || volMinus;
                set  = set  || SCR;
                clr  = clr  || NXT;
                bool combo = up && down;

            /* =====================================================
            GLOBAL COMBO (TRIGGERS ANYTIME)
            ===================================================== */
            if (combo && !comboPrev) {
                // OFF → LIVE
                if (sidState == SID_IDLE) {
                    sidState = SID_ACTIVE;
                    viewMode = UI_WELCOME;
                    liveIndex = 1;
                    freezeActive = false;
                    lastRefresh = 0;
                }
                // UI / AFR → LIVE OFF
                else if (viewMode >= UI_MENU) {
                    sidRelease();
                    sidState = SID_IDLE;
                    viewMode = UI_WELCOME;
                    liveIndex = 1; 
                    freezeActive = false;
                }
                // LIVE → SIX
                else if (viewMode == UI_LIVE) {
                    viewMode = UI_SIX;
                    sixMode = SIX_VALUES;
                }
                // SIX → OFF
                else {
                    sidRelease();
                    sidState = SID_IDLE;
                    viewMode = UI_LIVE;
                }
            }

            /* =====================================================
            OTHER BUTTONS READ – ONLY WHEN SID_ACTIVE
            ===================================================== */
            else if (sidState == SID_ACTIVE) {

                if (viewMode != UI_MESSAGE) {

                    switch (viewMode) {

                        /* ================= LIVE ================= */
                        case UI_LIVE:

                            // FREEZE UPPER ROW
                            if (set && !setPrev && liveIndex > 1 && !freezeActive) {
                                freezeActive = true;
                                freezeIndex = liveIndex - 1;
                            }
                            // CLR (RESET INDEX OR EXIT )
                            else if (clr && !clrPrev) {
                                if (freezeActive) {
                                    freezeActive = false;
                                    freezeIndex = -1;
                                }
                                else if (liveIndex > 1) {

                                    if (liveIndex <= 10) {
                                        liveIndex = 1;
                                    } else {
                                        liveIndex = ((liveIndex - 1) / 10) * 10;
                                        if (liveIndex == 0)
                                            liveIndex = 1;
                                    }
                                }
                                else if (liveIndex == 1)
                                    viewMode = UI_WELCOME;
                            }
                            // SCROLL UP
                            else if (up && !upPrev && liveIndex < (int)LIVE_UI_COUNT - 1) {
                                liveIndex++;
                            }
                            // LIVE → WELCOME
                            else if (down && !downPrev && liveIndex == 1 && !freezeActive) {
                                viewMode = UI_WELCOME;
                            }
                            //SCROLL DOWN
                            else if (down && !downPrev && liveIndex > 1) {
                                liveIndex--;
                            }
                            break;

                        /* ================= SIX ================= */
                        case UI_SIX:

                            // ENTER NAMES
                            if (set && !setPrev) {
                                if (sixMode == SIX_VALUES) {
                                    sixMode = SIX_NAMES;
                                }
                                //ENTER EDIT
                                else if (sixMode == SIX_NAMES) {
                                    sixMode = SIX_EDIT;
                                    sixEditSlot = 0;
                                    sixEditPreset = sixSlots[0];
                                }
                                // CHANGE POSITION BY SET BUTTON
                                else if (sixMode == SIX_EDIT) {
                                    sixSlots[sixEditSlot] = sixEditPreset;
                                    sixEditSlot++;
                                    // SAVE END EXIT IF REACH LAST POSITION
                                    bool extended = settings.isEnabled(0);
                                    uint8_t visibleSlots = extended ? 10 : 6;

                                    if (sixEditSlot >= visibleSlots) {
                                        saveSixSlotsIfChanged();
                                        sixMode = SIX_VALUES;
                                    }
                                    else
                                        sixEditPreset = sixSlots[sixEditSlot];
                                }
                            }
                            //EXIT EDIT
                            else if (clr && !clrPrev) {
                                if (sixMode == SIX_VALUES)
                                    viewMode = UI_LIVE;
                                else {
                                    saveSixSlotsIfChanged();
                                    sixMode = SIX_VALUES;
                                }
                            }
                            //SCROLL SYMBOLS
                            else if (sixMode == SIX_EDIT) {
                                if (up && !upPrev && sixEditPreset < (int)LIVE_UI_COUNT - 1)
                                    sixEditPreset++;

                                if (down && !downPrev && sixEditPreset > 1)
                                    sixEditPreset--;
                            }
                            break;


                        case UI_WELCOME:
                            // Enter UI_MENU
                            if (down && !downPrev) {
                                viewMode = UI_MENU;
                                liveIndex = 1;
                            }
                            // Enter Live View
                            else if (up && !upPrev) {
                                viewMode = UI_LIVE;
                                T5MenuIndex = T5MENU_AFRVIEW;
                            }
                            break;


                        /* ================= UI MENU T5 ================= */
                        case UI_MENU:
                            //ENTER EACH SUB-VIEW
                            if (set && !setPrev) {
                                //ENTER AFR VIEW
                                if (T5MenuIndex == T5MENU_AFRVIEW) {
                                    afrViewIndex = 0;
                                    viewMode = UI_AFR_VIEW;
                                }
                                //ENTER AFR CONFIG
                                else if (T5MenuIndex == T5MENU_AFRCONFIG) {
                                    afrCfgIndex = 0;
                                    viewMode = UI_AFR_CFG;
                                }
                                //ENTER PGM_MOD! MENU
                                else if (T5MenuIndex == T5MENU_PGM) {
                                    pgmIndex = 0;
                                    pgmNeedRead = true;   // used for POP-UP message, and pgm_mod! refresh outside render
                                    pgmEngineRunning = isEngineRunning(); // flag used to determine write to RAM method depending on engine state

                                    if (!pgmSymbol) {
                                        pgmSymbol = findSymbolInFlash("Pgm_mod!");

                                        if (!pgmSymbol) {
                                            break;
                                        }
                                    }
                                    viewMode = UI_PGM_MOD; // return inside UI_PGM_MOD after POP-UP message
                                }
                                // Enter SID settings menu
                                else if (T5MenuIndex == T5MENU_SETTINGS) {
                                    settingsIndex = 0;
                                    viewMode = UI_SETTINGS;
                                }
                                // Enter DTC menu
                                else if (T5MenuIndex == T5MENU_DTC)
                                {
                                    if (SYMBOLTABLE_DOWNLOAD_DISABLE)
                                    {
                                        showMessage("Load symbols","required","Must load symboltable","from ECU first",POP_UP_DURATION_MS,UI_MENU);
                                    }
                                    else
                                    {
                                        dtcIndex = 0;
                                        dtcNeedRead = true;
                                        dtcClearConfirm = false;
                                        viewMode = UI_DTC;
                                    }
                                }
                                // Enter last (antilag) menu
                                else
                                    showMessage("UNDER", "DEVELOPMENT", "Under development.", "visit trionictuning.com", POP_UP_DURATION_MS, UI_MENU);
                            }

                            else if (clr && !clrPrev) {
                                viewMode = UI_WELCOME;
                                liveIndex = 1;
                                T5MenuIndex = T5MENU_AFRVIEW;
                            }
                            else if (up && !upPrev) {
                                if (T5MenuIndex == T5MENU_AFRVIEW) {
                                    viewMode = UI_WELCOME;
                                } else {
                                    T5MenuIndex = (T5MenuItem)(T5MenuIndex - 1);
                                }
                            }
                            else if (down && !downPrev && T5MenuIndex < T5MENU_COUNT - 1) {
                                T5MenuIndex = (T5MenuItem)(T5MenuIndex + 1);
                            }
                            break;

                        /* ================= AFR VIEW ================= */
                        case UI_AFR_VIEW:

                            if (up && !upPrev && afrViewIndex < AFR_VIEW_COUNT - 1 && !afrShowCorrection){
                                afrViewIndex++;
                            }
                            else if (down && !downPrev && afrViewIndex > 0 && !afrShowCorrection){
                                afrViewIndex--;
                            }
                            else if (set && !setPrev && afrViewIndex == 0)
                                afrShowCorrection = !afrShowCorrection;
                            else if (clr && !clrPrev && afrShowCorrection){
                                afrShowCorrection = false;
                            }

                            else if (clr && !clrPrev && afrShowCorrection == false){
                                if (afrViewIndex > 0) afrViewIndex = 0;
                                else viewMode = UI_MENU;
                            }
                            break;

                        /* ================= AFR CONFIG ================= */
                        case UI_AFR_CFG:
                            if (up && !upPrev && afrCfgIndex > 0)
                                afrCfgIndex--;
                            else if (down && !downPrev && afrCfgIndex < 1)
                                afrCfgIndex++;
                            else if (set && !setPrev) {
                                if (afrCfgIndex == 0) {
                                    afrConfig.A = afrFlash.A;
                                    afrConfig.B = afrFlash.B;
                                    afrEditIndex = 0;
                                    viewMode = UI_AFR_EDIT;
                                } else {
                                    afrFlash.A = 0.7f;
                                    afrFlash.B = 1.3f;
                                    saveAfrToFlash();
                                    showMessage("Default cfg", "loaded.", "Default configuration", "loaded. (STAG AFR)", POP_UP_DURATION_MS, UI_AFR_CFG);
                                    //viewMode = UI_AFR_EDIT;
                                }
                            }
                            else if (clr && !clrPrev)
                                viewMode = UI_MENU;
                            break;

                            /* ================= AFR EDIT ================= */
                            case UI_AFR_EDIT:

                                if (up && !upPrev) {
                                    if (afrEditIndex == 0) afrConfig.A += 0.01f;
                                    else afrConfig.B += 0.01f;
                                }
                                else if (down && !downPrev) {
                                    if (afrEditIndex == 0) afrConfig.A -= 0.01f;
                                    else afrConfig.B -= 0.01f;
                                }
                                else if (set && !setPrev) {
                                    if (afrEditIndex == 0) {
                                        afrEditIndex = 1;   // tylko przejście na B
                                    }
                                    else {
                                        // DOPIERO TU zapis
                                        afrFlash.A = afrConfig.A;
                                        afrFlash.B = afrConfig.B;
                                        saveAfrToFlash();
                                        showMessage("AFR config", "saved.", "AFR configuration has ", "been saved to flash.", POP_UP_DURATION_MS, UI_AFR_CFG);
                                    }
                                }
                                else if (clr && !clrPrev) {
                                    viewMode = UI_AFR_CFG;   // wyjście BEZ zapisu
                                }
                                break;

                        /* ================= PGM_MOD================= */
                            case UI_PGM_MOD:

                                if (up && !upPrev && pgmIndex < PGM_FLAG_COUNT - 1) pgmIndex++;
                                    
                                else if (down && !downPrev && pgmIndex > 0) pgmIndex--;

                                else if (set && !setPrev) {

                                    if (!pgmSymbol) break;
                                    PgmFlag f;
                                    memcpy_P(&f, &pgmFlags[pgmIndex], sizeof(PgmFlag));
                                    bool current = (pgmModRaw[f.byteIndex] & f.mask) != 0;
                                    if(current) pgmModRaw[f.byteIndex] &= ~f.mask;
                                    else pgmModRaw[f.byteIndex] |= f.mask;
                                    bool ok = writeSRAM_T5_Auto(pgmSymbol->address, pgmModRaw, 6);
                                    if(ok) pgmNeedRead = true;
                            }

                            else if (clr && !clrPrev) {

                                if (pgmIndex > 0)
                                {
                                    if (pgmIndex <= 10)
                                        pgmIndex = 0;
                                    else
                                        pgmIndex = ((pgmIndex - 1) / 10) * 10 - 1;
                                }
                                else
                                {
                                    pgmEntryHandled = false;
                                    viewMode = UI_MENU;
                                }
                            }
                            break;
                        
                        /* ================= SID SETTINGS ================= */
                        case UI_SETTINGS:
                            #if DEBUG_SETTINGS
                                Serial.print("Setting index: ");
                                Serial.println(settingsIndex);
                            #endif

                            if (up && !upPrev) {
                                settingsIndex++;
                                if (settingsIndex > ACTIVE_SETTINGS_NUMBER - 1)//SETTINGS_COUNT docelowo kiedy wszytskie 8 bedzie)
                                    settingsIndex = 0;
                            }
                            else if (down && !downPrev) {
                                settingsIndex--;
                                if (settingsIndex < 0)
                                    settingsIndex = ACTIVE_SETTINGS_NUMBER - 1 ;//SETTINGS_COUNT - 1;
                                else
                                    settingsIndex--;
                            }
                            else if (set && !setPrev){
                                settings.toggle(settingsIndex);
                                #if DEBUG_SETTINGS
                                    Serial.println("toggle()");
                                #endif
                            }
                            else if (clr && !clrPrev) {
                                if(settingsIndex > 0)
                                    settingsIndex = 0;
                                else{
                                    settings.save();
                                    settingsIndex = 0;
                                    viewMode = UI_MENU;
                                }
                            }
                        break;

                        /* ================= DTC Panel ================= */
                        case UI_DTC:

                            if (!dtcClearConfirm)
                            {
                                if (up && !upPrev)
                                {
                                    if (activeDTCCount > 0 &&
                                        dtcIndex < activeDTCCount - 1)
                                        dtcIndex++;
                                }

                                else if (down && !downPrev)
                                {
                                    if (dtcIndex > 0)
                                        dtcIndex--;
                                }

                                else if (set && !setPrev)
                                {
                                    dtcClearConfirm = true;
                                }

                                else if (clr && !clrPrev)
                                {
                                    dtcIndex = 0;
                                    viewMode = UI_MENU;
                                }
                            }
                            else
                            {
                                // popup "Clear DTCs?"

                                if (set && !setPrev)
                                {
                                    clearAllDTC();

                                    dtcClearConfirm = false;

                                    showMessage(
                                        "DTC clear",
                                        "done",
                                        "Diagnostic codes",
                                        "cleared from RAM",
                                        POP_UP_DURATION_MS,
                                        UI_DTC);
                                }

                                else if (clr && !clrPrev)
                                {
                                    dtcClearConfirm = false;
                                }
                            }

                        break;

                        /* ================= MESSAGE (UNDER DEV. PLACEHOLDER)================= */
                        case UI_MESSAGE:
                            if (clr && !clrPrev)
                                viewMode = UI_MENU;
                        break;

                        default:
                            break;
                    }
                }
            }



                comboPrev = combo;
                clrPrev   = clr;
                setPrev   = set;
                upPrev    = up;
                downPrev  = down;
            }
        }

        /* =======================
          AUTO EXIT MESSAGE
          ======================= */
        if (viewMode == UI_MESSAGE && uiMsgUntil && millis() > uiMsgUntil) {

            viewMode = uiReturnAfterMessage;
            uiMsgUntil = 0;
            lastRefresh = 0;
        }

            /* =======================
            PGM_MOD REFRESH // 
            ======================= */
            if (viewMode == UI_PGM_MOD && pgmNeedRead) {

                // Clear CAN dummy (ACKs from write())
                while (Can0.available()) {
                    CAN_FRAME dummy;
                    Can0.read(dummy);
                }

                if (readPgmMod()) {
                    pgmNeedRead = false;
                }
            }

            // ===============================
            // ONE-TIME ENTRY HANDLER PGM_MOD
            // ===============================
            if (viewMode == UI_PGM_MOD && !pgmEntryHandled) {

                pgmEntryHandled = true;

                if (isEngineRunning())
                    showMessage("Eng ON, only", "unlocked bin", "Engine ON. Edit is", "possible if bin unlocked.", POP_UP_DURATION_MS, UI_PGM_MOD);
                else
                    showMessage("Eng OFF flag", "write enable", "Engine OFF. Edit is", "possible on all binaries.", POP_UP_DURATION_MS, UI_PGM_MOD);
            }

            /* =======================
            DTC HANDLER
            ======================= */
            if (viewMode == UI_DTC && dtcNeedRead)
            {
                readAllDTC();
                #if DEBUG_DTC
                    dumpDtcSubcodes();
                #endif
                dtcNeedRead = false;
            }

        /* =======================
          RENDER
          ======================= */
        uint16_t sidRefreshMs = settings.isEnabled(1) ? 100 : 333; // slow/fast SID refresh

        if (sidState == SID_ACTIVE && millis() - lastRefresh > /*SID_REFRESH_MS*/ sidRefreshMs) {

            if (viewMode == UI_LIVE)
                sidSendLiveText();
            else if (viewMode == UI_WELCOME){
                bool extended = settings.isEnabled(0);
                if(extended && SYMBOLTABLE_DOWNLOAD_DISABLE)
                    sidSendMessage(" T5 OpenSID ", flashTable.version, " T5 OpenSID High Res", "Preset symbol addresses"); // must be done this way because flashTable.version may hold also proper SW ver.
                else
                    sidSendMessage(" T5 OpenSID ", flashTable.version, " T5 OpenSID High Res", flashTable.version);
            }
            else if (viewMode == UI_SETTINGS)
                sidSendSettings();
            else if (viewMode == UI_SIX)
                sidSendSixText();
            else if (viewMode == UI_MENU)
                sidSendT5Menu();
            else if (viewMode == UI_AFR_VIEW)
                sidSendAfrView();
            else if (viewMode == UI_MESSAGE)
                sidSendMessage(uiMsgLine1, uiMsgLine2, uiMsgLine1, uiMsgLine2);
            else if (viewMode == UI_AFR_CFG)
                sidSendAfrConfig();
            else if (viewMode == UI_AFR_EDIT)
                sidSendAfrEdit();
            else if (viewMode == UI_PGM_MOD)
                sidSendPgmMod();
            else if (viewMode == UI_DTC)
                sidSendDTC();

            #if DEBUG_SID_FPS
            sidFramesCounter++;
            #endif

            lastRefresh = millis();
        }
    }

#if DEBUG_SID_FPS

if (millis() - sidFpsTimer >= 1000)
{
    sidFpsTimer = millis();

    Serial.print("[SID FPS] ");

    if (settings.isEnabled(1))
        Serial.print("FAST ");
    else
        Serial.print("SLOW ");

    Serial.print("renders/s = ");
    Serial.println(sidFramesCounter);

    sidFramesCounter = 0;
}

#endif

__WFI();  //switch micro to interrupt operation
}

