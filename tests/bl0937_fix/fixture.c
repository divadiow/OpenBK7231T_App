/* Real driver/calibration C is inserted by run_tests.py. Hardware, configuration
 * storage and publication are the only substituted boundaries. */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "drv_pwrCal.h"
#define ENABLE_DRIVER_BL0937 1
#define PLATFORM_BEKEN 1
#define portTICK_PERIOD_MS 2u
typedef uint32_t portTickType;
typedef int commandResult_t;
enum { CMD_RES_OK, CMD_RES_ERROR, CMD_RES_BAD_ARGUMENT, CMD_RES_NOT_ENOUGH_ARGUMENTS };
enum { CFG_OBK_VOLTAGE, CFG_OBK_CURRENT, CFG_OBK_POWER, CFG_OBK_POWER_MAX };
enum { IOR_BL0937_SEL_n, IOR_BL0937_SEL, IOR_BL0937_CF, IOR_BL0937_CF1 };
#define LOG_INFO 0
#define LOG_FEATURE_ENERGYMETER 0
#define INTERRUPT_FALLING 0
#define ADDLOG_ERROR(...) ((void)0)
#define ADDLOG_INFO(...) ((void)0)
#define GLOBAL_INT_DECLARATION() unsigned saved_irq
#define GLOBAL_INT_DISABLE() do { saved_irq = irq_depth; irq_depth++; } while (0)
#define GLOBAL_INT_RESTORE() do { irq_depth = saved_irq; if (!irq_depth && sampling) { calculation_stage=true; g_vc_pulses += late_cf1; g_p_pulses += late_cf; } } while (0)
extern volatile uint32_t g_vc_pulses, g_p_pulses;
extern bool g_sel, g_invertSEL;
static unsigned irq_depth, late_cf1, late_cf, publishes, sel_writes, cfg_writes;
static bool sampling, configured_invert, calculation_stage, expected_sel, expected_inverted;
static uint32_t tick_snapshot, tick_after;
static float cfg_values[4], observed_v, observed_c, observed_p, token_number;
static bool cfg_valid[4];
static const char *test_name;
static unsigned failures;
#define CHECK(c,m) do { if (!(c)) { if(failures<12) fprintf(stderr,"FAIL [%s] %s (line %d)\n",test_name,m,__LINE__); failures++; } } while(0)
static bool near(float a, float b) { return isfinite(a) && isfinite(b) && fabsf(a-b) <= fmaxf(0.000001f,fabsf(b)*0.000002f); }
uint32_t xTaskGetTickCount(void) { return irq_depth || !sampling || !calculation_stage ? tick_snapshot : tick_after; }
int PIN_FindPinIndexForRole(int role, int fallback) {
    if(role == IOR_BL0937_SEL_n && configured_invert) return 24;
    return fallback;
}
void HAL_PIN_Setup_Output(int pin) { (void)pin; }
void HAL_PIN_Setup_Input_Pullup(int pin) { (void)pin; }
void HAL_PIN_SetOutputValue(int pin, bool value) { (void)pin; (void)value; sel_writes++; }
void HAL_DetachInterrupt(int pin) { (void)pin; }
void HAL_AttachInterrupt(int pin,int mode,void(*cb)(int)) { (void)pin;(void)mode;(void)cb; }
void BL_Shared_Init(void) {}
void CMD_RegisterCommand(const char*n,commandResult_t(*f)(const void*,const char*,const char*,int),void*c) {(void)n;(void)f;(void)c;}
void Tokenizer_TokenizeString(const char *args,int mode) {(void)mode; token_number=strtof(args,NULL);}
int Tokenizer_CheckArgsCountAndPrintWarning(const char*c,int n) {(void)c;(void)n;return 0;}
float Tokenizer_GetArgFloat(int n) {(void)n;return token_number;}
const char *CMD_GetResultString(int result) {(void)result;return "bad argument";}
float CFG_GetPowerMeasurementCalibrationFloat(int i,float fallback) {return cfg_valid[i]?cfg_values[i]:fallback;}
void CFG_SetPowerMeasurementCalibrationFloat(int i,float value) {cfg_valid[i]=true;cfg_values[i]=value;cfg_writes++;}
void addLogAdv(int level,int feature,const char*text) {(void)level;(void)feature;(void)text;}
void BL_ProcessUpdate(float v,float c,float p,float f,float e) {(void)f;(void)e;observed_v=v;observed_c=c;observed_p=p;publishes++;}

/* CALIBRATION_SOURCE */
/* DRIVER_SOURCE */

static void reset_fixture(uint32_t start,bool sel,bool inverted,float vc,float ic,float pc) {
    sampling=false;calculation_stage=false;irq_depth=0;late_cf1=late_cf=0;configured_invert=inverted;
    tick_snapshot=tick_after=start;g_sel=sel;g_invertSEL=inverted;
    memset(cfg_valid,0,sizeof(cfg_valid));res_v=res_c=res_p=0;last_p=0;
    g_vc_pulses=g_p_pulses=0;
    PwrCal_Init(PWR_CAL_MULTIPLY,vc,ic,pc);
    BL0937_Init_Pins();
    /* Clear only test observation state, not driver acquisition state. */
    cfg_writes=publishes=sel_writes=0;
    observed_v=observed_c=observed_p=0;
}
static void sample_at(uint32_t tick,uint32_t later,uint32_t cf1,uint32_t cf) {
    tick_snapshot=tick;tick_after=later;g_vc_pulses+=cf1;g_p_pulses+=cf;
    calculation_stage=false;expected_sel=g_sel;expected_inverted=g_invertSEL;
    sampling=true;BL0937_RunEverySecond();sampling=false;
    CHECK(irq_depth==0,"driver leaked interrupt mask");
    uint32_t vb,cb,pb;
    memcpy(&vb,&observed_v,4);memcpy(&cb,&observed_c,4);memcpy(&pb,&observed_p,4);
    printf("%u:%08x,%08x,%08x:%u,%u:%u:%u\n",tick,vb,cb,pb,g_vc_pulses,g_p_pulses,g_sel,publishes);
}
static void standard_start(void) {
    reset_fixture(0,true,false,0.24f,0.01f,1.2f);
    sample_at(500,500,1000,1000);sample_at(1000,1000,500,1000);
    CHECK(near(observed_v,240)&&near(observed_c,5)&&near(observed_p,1200),"nominal startup");
}
static void test_windows(void) {
    standard_start();sample_at(1700,1700,1400,1400);
    CHECK(near(observed_v,240)&&near(observed_c,5),"1.4-second voltage changed retained current");
    sample_at(2000,2000,300,600);
    CHECK(near(observed_v,240)&&near(observed_c,5),"0.6-second current amplified retained voltage");
    sample_at(4500,4500,5000,5000);sample_at(4510,4510,10,20);
    CHECK(near(observed_v,240)&&near(observed_c,5)&&near(observed_p,1200),"5-second /20ms catch-up amplified old counts");
    CHECK(cfg_writes==0,"ordinary sampling changed persisted calibration");
}
static void test_snapshot(void) {
    reset_fixture(0,true,false,0.24f,0.01f,0.04f);
    late_cf1=2;late_cf=3;sample_at(500,990,1000,1000);
    CHECK(near(observed_v,240)&&near(observed_p,40),"post-unmask timestamp changed first reading");
    CHECK(g_vc_pulses==2&&g_p_pulses==3,"post-boundary pulses were lost");
    late_cf1=late_cf=0;
    sample_at(1000,1000,498,997);
    CHECK(near(observed_v,240)&&near(observed_c,5)&&near(observed_p,40),"subsequent reading uses old post-unmask stamp");
}
static void test_zero(void) {
    standard_start();
    unsigned old_publishes=publishes,old_sel=sel_writes;
    uint32_t old_v=res_v,old_c=res_c,old_p=res_p,old_stamp=pulseStamp;
    float old_last=last_p;bool old_mode=g_sel;
    sample_at(1000,1000,7,2);
    CHECK(publishes==old_publishes&&sel_writes==old_sel,"zero-duration callback published or switched SEL");
    CHECK(g_vc_pulses==7&&g_p_pulses==2,"zero-duration callback discarded pulses");
    CHECK(res_v==old_v&&res_c==old_c&&res_p==old_p&&pulseStamp==old_stamp&&g_sel==old_mode&&last_p==old_last,"zero-duration callback changed acquisition history");
    sample_at(1500,1500,993,998);
    CHECK(near(observed_v,240)&&near(observed_c,5)&&near(observed_p,1200),"next valid sample did not retain zero-window pulses");
}
static void test_calibration(void) {
    reset_fixture(0,true,false,0.1f,0.02f,1.0f);
    sample_at(700,700,1400,1400);
    CHECK(CalibrateVoltage(NULL,"VoltageSet","240",0)==CMD_RES_OK,"voltage calibration command failed");
    CHECK(near(cfg_values[CFG_OBK_VOLTAGE],0.24f),"voltage calibration used count instead of Hz");
    CHECK(CalibratePower(NULL,"PowerSet","1200",0)==CMD_RES_OK,"power calibration command failed");
    CHECK(near(cfg_values[CFG_OBK_POWER],1.2f),"power calibration used count instead of Hz");
    sample_at(1000,1000,300,600);
    CHECK(CalibrateCurrent(NULL,"CurrentSet","5",0)==CMD_RES_OK,"current calibration command failed");
    CHECK(near(cfg_values[CFG_OBK_CURRENT],0.01f),"current calibration used count instead of Hz");
    sample_at(1500,1500,1000,1000);
    CHECK(near(observed_v,240)&&near(observed_c,5)&&near(observed_p,1200),"calibration does not survive a different window duration");
}
static void test_fractional(void) {
    reset_fixture(0,true,false,0.24f,0.01f,1.5f);
    sample_at(501,501,1002,1);
    CHECK(near(observed_p,1.497005988f),"one pulse/501ticks was rounded to an integer frequency");
    CHECK(CalibratePower(NULL,"PowerSet","1.497005988",0)==CMD_RES_OK,"fractional power raw value was lost");
    CHECK(near(cfg_values[CFG_OBK_POWER],1.5f),"fractional power calibration is incorrect");
}
static void test_startup_wrap(void) {
    reset_fixture(UINT32_MAX-249u,true,false,0.24f,0.01f,1.2f);
    sample_at(250,250,1000,1000);
    CHECK(near(observed_v,240)&&near(observed_c,0)&&near(observed_p,1200),"wrap/startup does not leave unmeasured phase at zero");
    CHECK(CalibrateCurrent(NULL,"CurrentSet","5",0)==CMD_RES_ERROR,"unmeasured startup channel allowed calibration");
    reset_fixture(0,true,true,0.24f,0.01f,1.2f);
    sample_at(500,500,500,1000);
    CHECK(near(observed_v,0)&&near(observed_c,5),"inverted first phase is not current");
    sample_at(1200,1200,1400,1400);
    CHECK(near(observed_v,240)&&near(observed_c,5),"inverted retained duration is wrong");
}
static void test_reinit(void) {
    standard_start();last_p=NAN;g_vc_pulses=77;g_p_pulses=88;
    tick_snapshot=tick_after=1200;sampling=false;
    BL0937_Init_Pins();
    CHECK(g_vc_pulses==0&&g_p_pulses==0&&res_v==0&&res_c==0&&res_p==0&&last_p==0,"pin reinitialization leaked old counts or power cache");
    CHECK(CalibrateVoltage(NULL,"VoltageSet","240",0)==CMD_RES_ERROR,"pin reinitialization retained old voltage calibration sample");
    CHECK(CalibrateCurrent(NULL,"CurrentSet","5",0)==CMD_RES_ERROR,"pin reinitialization retained old current calibration sample");
    CHECK(CalibratePower(NULL,"PowerSet","1200",0)==CMD_RES_ERROR,"pin reinitialization retained old power calibration sample");
    sample_at(1700,1700,1000,1000);
    CHECK(near(observed_v,240)&&near(observed_c,0)&&near(observed_p,1200),"first post-reinit sample reused old phase");
}
static void test_finite_power(void) {
    standard_start();sample_at(1500,1500,1000,5000);
    CHECK(near(observed_p,1200)&&near(last_p,1200),"finite PowerMax hold-last changed");
    last_p=6000;sample_at(2000,2000,500,5000);
    CHECK(near(observed_p,6000)&&near(last_p,6000),"finite hold-last policy changed when cached power exceeds current maximum");
    last_p=NAN;sample_at(2500,2500,1000,5000);
    CHECK(isfinite(observed_p)&&near(observed_p,0),"PowerMax fallback published poisoned last_p");
    power_cal=NAN;sample_at(3000,3000,500,1000);
    CHECK(isfinite(last_p)&&isfinite(observed_p),"nonfinite raw power poisoned cache/publication");
    power_cal=1.2f;sample_at(3500,3500,1000,0);
    CHECK(near(observed_p,0)&&near(last_p,0),"legitimate zero power retained an old nonzero sample");
    voltage_cal=NAN;unsigned old=publishes;sample_at(4000,4000,500,1000);
    CHECK(publishes==old,"nonfinite voltage reached shared publication");
}
static void test_legacy(void) {
    reset_fixture(0,true,false,0.25f,0.02f,1.5f);
    float v,c,p;PwrCal_Scale(1000,12.5f,40,&v,&c,&p);
    CHECK(near(v,250)&&near(c,0.25f)&&near(p,60),"legacy multiply API changed");
    CHECK(CalibrateVoltage(NULL,"VoltageSet","240",0)==CMD_RES_OK&&near(voltage_cal,0.24f),"legacy voltage calibration changed");
    CHECK(CalibratePower(NULL,"PowerSet","80",0)==CMD_RES_OK&&near(power_cal,2),"legacy power calibration changed");
    memset(cfg_valid,0,sizeof(cfg_valid));PwrCal_Init(PWR_CAL_DIVIDE,4,2,5);
    PwrCal_Scale(1000,12.5f,40,&v,&c,&p);
    CHECK(near(v,250)&&near(c,6.25f)&&near(p,8),"legacy divide API changed");
}


#include "captures.inc"
static void replay(const capture_t *cap) {
    const capture_row_t *first=cap->rows;
    uint32_t before=first->snapshot-first->snapshot_elapsed;
    bool voltage=first->sel!=first->inverted;
    uint32_t old_duration=voltage?first->i_elapsed:first->v_elapsed;
    reset_fixture(before-old_duration,!first->sel,first->inverted,cap->vcal,cap->ical,cap->pcal);
    sample_at(before,before,voltage?first->raw_c:first->raw_v,0);
    for(unsigned i=0;i<cap->count;i++) {
        const capture_row_t *r=&cap->rows[i];
        sample_at(r->snapshot,r->calculation,r->cf1,r->raw_p);
        CHECK(near(observed_v,r->want_v)&&near(observed_c,r->want_c)&&near(observed_p,r->want_p),"hardware replay does not use count's actual acquisition window");
    }
    CHECK(cfg_writes==0,"capture replay rewrote calibration");
    printf("Replayed %u %s rows using per-file calibration\n",cap->count,cap->name);
}
int main(int argc,char **argv) {
    if(argc!=2) return 2;
    test_name=argv[1];
    if(!strcmp(test_name,"windows"))test_windows();
    else if(!strcmp(test_name,"snapshot"))test_snapshot();
    else if(!strcmp(test_name,"zero"))test_zero();
    else if(!strcmp(test_name,"calibration"))test_calibration();
    else if(!strcmp(test_name,"fractional"))test_fractional();
    else if(!strcmp(test_name,"startup_wrap"))test_startup_wrap();
    else if(!strcmp(test_name,"reinit"))test_reinit();
    else if(!strcmp(test_name,"finite_power"))test_finite_power();
    else if(!strcmp(test_name,"legacy"))test_legacy();
    else if(!strcmp(test_name,"capture_low"))replay(&captures[0]);
    else if(!strcmp(test_name,"capture_load"))replay(&captures[1]);
    else if(!strcmp(test_name,"capture_quiet"))replay(&captures[2]);
    else return 2;
    if(failures)fprintf(stderr,"%u failed checks\n",failures);
    return failures?1:0;
}
