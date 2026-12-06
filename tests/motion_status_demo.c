#include "motion_app.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks, failures;
static const PositionControllerConfig config={
    .kp_position_per_s=.5f,.kp_speed=2,.ki_speed=8,
    .speeed_limit_rad_s=.8f,.voltage_limit_v=6,.dt_s=.01f
};
static bool near(float a,float b) { return isfinite(a) && isfinite(b) && fabsf(a-b)<1e-6f; }
static void check(const char *name,bool ok)
{
    ++checks;
    failures+=!ok;
    printf("[%s] %s\n",ok ? "PASS" : "FAIL",name);
}
static MotionApp fresh(float voltage_limit)
{
    MotionApp app={0};
    PositionControllerConfig cfg=config;
    cfg.voltage_limit_v=voltage_limit;
    if(!motion_app_init(&app,&cfg)) exit(3);
    return app;
}
static MotionApp running(void)
{
    MotionApp app=fresh(6);
    if(!motion_app_set_target(&app,1) || !motion_app_start(&app,0,0,true)) exit(3);
    return app;
}
static bool matches(const MotionApp *app,MotionState state,MotionFault fault,float target,
                    float position,float speed,float requested,float applied,bool valid)
{
    MotionStatus status={0};
    return motion_app_get_status(app,&status) && status.state==state && status.fault==fault &&
           near(status.target_position_rad,target) && near(status.measured_position_rad,position) &&
           near(status.measured_speed_rad_s,speed) && near(status.voltage_requested_v,requested) &&
           near(status.voltage_applied_v,applied) && status.feedback_valid==valid;
}
static bool read_only(const MotionApp *app)
{
    unsigned char before[sizeof *app];
    memcpy(before,app,sizeof *app);
    for(unsigned i=0;i<20;++i){
        MotionStatus status={0};
        if(!motion_app_get_status(app,&status) || memcmp(before,app,sizeof *app)!=0) return false;
    }
    return true;
}
int main(void)
{
    MotionApp app=fresh(6);
    MotionStatus status={0};
    if(!motion_app_get_status(&app,&status)){
        puts("[PENDING] Implement status capture in lifecycle paths and motion_app_get_status.");
        puts("36 checks prepared; 0 executed.");
        return 2;
    }
    unsigned char before[sizeof app];
    check("initial state has no feedback sample",matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,0,0,0,0,0,false));

    bool ok=motion_app_set_target(&app,1);
    check("target change alone does not invent feedback",ok && matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,1,0,0,0,0,false));

    ok=motion_app_start(&app,.2f,.1f,true);
    check("accepted START captures feedback but no control output",ok &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,1,.2f,.1f,0,0,true) &&
          near(app.controller.speed_integrator.integral_v,0));

    ok=motion_app_step(&app,.3f,.2f,true);
    check("successful tick stores feedback and requested/applied voltage",ok &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,1,.3f,.2f,.312f,.312f,true) &&
          near(app.controller.speed_integrator.integral_v,.012f));

    check("twenty reads do not advance PI",read_only(&app) && near(app.controller.speed_integrator.integral_v,.012f));

    ok=motion_app_set_target(&app,-1);
    check("online target updates before next output tick",ok &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,-1,.3f,.2f,.312f,.312f,true));

    ok=motion_app_step(&app,.3f,.2f,true);
    check("next tick uses old integral and new target",ok &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,-1,.3f,.2f,-1.756f,-1.756f,true) &&
          near(app.controller.speed_integrator.integral_v,-.056f));

    motion_app_stop(&app);
    check("STOP clears both voltages and retains feedback",matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,-1,.3f,.2f,0,0,true) &&
          near(app.controller.speed_integrator.integral_v,0));

    ok=motion_app_step(&app,.35f,.1f,true);
    check("stopped tick still refreshes coast feedback",ok && matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,-1,.35f,.1f,0,0,true));

    ok=motion_app_step(&app,NAN,.2f,true);
    check("bad stopped feedback flags invalid and retains finite pair",ok &&
          matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,-1,.35f,.1f,0,0,false));

    ok=motion_app_step(&app,.4f,INFINITY,true);
    check("one bad component rejects the entire feedback pair",ok &&
          matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,-1,.35f,.1f,0,0,false));

    ok=motion_app_step(&app,.36f,.05f,true);
    check("healthy stopped feedback becomes valid again",ok &&
          matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,-1,.36f,.05f,0,0,true));

    unsigned char before_status[sizeof status];
    memset(&status,0xA5,sizeof status);
    memcpy(before_status,&status,sizeof status);
    ok=motion_app_get_status(NULL,&status);
    check("NULL app preserves old output",!ok && memcmp(before_status,&status,sizeof status)==0);

    memcpy(before,&app,sizeof app);
    ok=motion_app_get_status(&app,NULL);
    check("NULL status preserves app",!ok && memcmp(before,&app,sizeof app)==0);

    PositionControllerConfig bad=config;
    bad.dt_s=0;
    ok=motion_app_init(&app,&bad);
    check("rejected init preserves sample and whole app",!ok && memcmp(before,&app,sizeof app)==0);

    ok=motion_app_set_target(&app,NAN);
    check("rejected target preserves sample and whole app",!ok && memcmp(before,&app,sizeof app)==0);

    ok=motion_app_start(&app,.8f,.4f,false);
    check("rejected START must not capture its feedback",!ok && memcmp(before,&app,sizeof app)==0);

    ok=motion_app_clear_fault(&app,.8f,.4f,true);
    check("rejected CLEAR must not capture its feedback",!ok && memcmp(before,&app,sizeof app)==0);

    app=fresh(1);
    if(!motion_app_set_target(&app,10) || !motion_app_start(&app,0,0,true)) return 3;
    ok=motion_app_step(&app,0,0,true);
    check("limited tick distinguishes requested 1.6 from applied 1.0",ok &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,10,0,0,1.6f,1,true));

    check("reading a limited tick never accumulates integral",read_only(&app) &&
          near(app.controller.speed_integrator.integral_v,0) &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,10,0,0,1.6f,1,true));

    motion_app_stop(&app);
    check("STOP after saturation cannot retain requested voltage",matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,10,0,0,0,0,true));

    app=running();
    ok=motion_app_step(&app,.2f,.1f,false);
    check("communication fault zeros outputs but records finite feedback",!ok &&
          matches(&app,MOTION_FAULT,MOTION_FAULT_COMM_TIMEOUT,1,.2f,.1f,0,0,true) &&
          near(app.controller.speed_integrator.integral_v,0));

    ok=motion_app_step(&app,.25f,.05f,true);
    check("faulted healthy tick refreshes feedback without clearing fault",!ok &&
          matches(&app,MOTION_FAULT,MOTION_FAULT_COMM_TIMEOUT,1,.25f,.05f,0,0,true));

    ok=motion_app_step(&app,NAN,0,true);
    check("faulted bad tick flags invalid without replacing finite values",!ok &&
          matches(&app,MOTION_FAULT,MOTION_FAULT_COMM_TIMEOUT,1,.25f,.05f,0,0,false));

    motion_app_stop(&app);
    check("STOP in fault retains reason and feedback validity",matches(&app,MOTION_FAULT,MOTION_FAULT_COMM_TIMEOUT,1,.25f,.05f,0,0,false));

    memcpy(before,&app,sizeof app);
    ok=motion_app_clear_fault(&app,.4f,.2f,false);
    check("failed CLEAR preserves invalid sample",!ok && memcmp(before,&app,sizeof app)==0);

    ok=motion_app_clear_fault(&app,.3f,0,true);
    check("successful CLEAR captures feedback but never publishes trial voltage",ok &&
          matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,1,.3f,0,0,0,true) &&
          near(app.controller.speed_integrator.integral_v,0));

    ok=motion_app_start(&app,.35f,.01f,true);
    check("new START captures new feedback with zero outputs",ok &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,1,.35f,.01f,0,0,true));

    ok=motion_app_step(&app,NAN,0,true);
    check("running bad feedback faults and retains last finite pair",!ok &&
          matches(&app,MOTION_FAULT,MOTION_FAULT_FEEDBACK_INVALID,1,.35f,.01f,0,0,false));

    memcpy(before,&app,sizeof app);
    ok=motion_app_clear_fault(&app,NAN,0,true);
    check("bad feedback CLEAR cannot update cache",!ok && memcmp(before,&app,sizeof app)==0);

    ok=motion_app_step(&app,.37f,.02f,true);
    check("healthy fault feedback does not auto-recover state",!ok &&
          matches(&app,MOTION_FAULT,MOTION_FAULT_FEEDBACK_INVALID,1,.37f,.02f,0,0,true));

    PositionControllerConfig overflow=config;
    overflow.kp_position_per_s=FLT_MAX;
    app=(MotionApp){0};
    if(!motion_app_init(&app,&overflow) || !motion_app_set_target(&app,FLT_MAX) ||
       !motion_app_start(&app,0,0,true)) return 3;
    ok=motion_app_step(&app,0,0,true);
    check("control failure exposes zero requested/applied with valid feedback",!ok &&
          matches(&app,MOTION_FAULT,MOTION_FAULT_CONTROL_FAILED,FLT_MAX,0,0,0,0,true));

    MotionApp other=running();
    unsigned char before_other[sizeof other];
    memcpy(before_other,&other,sizeof other);
    motion_app_stop(&app);
    check("sample is per instance",read_only(&app) && memcmp(before_other,&other,sizeof other)==0);

    app=running();
    if(!motion_app_step(&app,.2f,.1f,true) || !motion_app_get_status(&app,&status)) return 3;
    memcpy(before,&app,sizeof app);
    status.measured_position_rad=99;
    status.state=MOTION_FAULT;
    MotionStatus again={0};
    ok=motion_app_get_status(&app,&again);
    check("returned status is an independent copy",ok && near(again.measured_position_rad,.2f) &&
          again.state==MOTION_RUNNING && memcmp(before,&app,sizeof app)==0);

    if(motion_app_step(&app,0,0,false)) return 3;
    ok=motion_app_init(&app,&config);
    check("successful reinit resets all cached fields",ok &&
          matches(&app,MOTION_STOPPED,MOTION_FAULT_NONE,0,0,0,0,0,false));

    if(!motion_app_set_target(&app,1) || !motion_app_start(&app,.1f,.2f,true)) return 3;
    memcpy(before,&app,sizeof app);
    ok=motion_app_start(&app,.9f,.9f,true);
    check("duplicate START does not overwrite feedback snapshot",!ok &&
          memcmp(before,&app,sizeof app)==0 &&
          matches(&app,MOTION_RUNNING,MOTION_FAULT_NONE,1,.1f,.2f,0,0,true));

    printf("Checks: %u, failed: %u\n",checks,failures);
    return failures ? 1 : 0;
}