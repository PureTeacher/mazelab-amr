#include "motor_core.h"
#include <string.h>

static void Coast(MotorWheel *w, uint32_t now)
{
    if (w->phase==MOTOR_RUN || w->phase==MOTOR_WAKE) w->stopped_at=now;
    w->phase=MOTOR_COAST; w->direction=0; w->duty=0;
}
void MotorCore_Init(MotorCore *m, uint32_t now)
{
    memset(m,0,sizeof(*m));
    m->wheel[0].stopped_at=now; m->wheel[1].stopped_at=now;
}
void MotorCore_Stop(MotorCore *m, uint32_t now)
{
    Coast(&m->wheel[0],now); Coast(&m->wheel[1],now);
    m->active=0; m->command[0]=m->command[1]=0;m->closed_side=0;
}
int MotorCore_Begin(MotorCore *m, int32_t left, int32_t right,
                    uint32_t duration_ms, uint32_t now)
{
    /* Deliberately bounded single-wheel commissioning. No pulse extension,
       simultaneous wheels, implicit retries, geometry, or navigation. */
    if (m->active || (left==0)==(right==0) ||
        left < -MOTOR_BENCH_MAX_DUTY || left > MOTOR_BENCH_MAX_DUTY ||
        right < -MOTOR_BENCH_MAX_DUTY || right > MOTOR_BENCH_MAX_DUTY ||
        duration_ms < 50U || duration_ms > MOTOR_BENCH_MAX_MS) {
        MotorCore_Stop(m,now); return 0;
    }
    m->command[0]=left; m->command[1]=right;
    m->closed_side=0;
    m->active=1; m->started_at=m->serviced_at=now; m->duration_ms=duration_ms;
    return 1;
}
int MotorCore_ClosedBegin(MotorCore *m,unsigned side,uint32_t duration_ms,uint32_t now)
{
    if(m->active || side>1U || duration_ms<500U || duration_ms>MOTOR_CLOSED_MAX_MS) {
        MotorCore_Stop(m,now);return 0;
    }
    m->command[0]=m->command[1]=0;m->closed_side=side+1U;
    m->active=1;m->started_at=m->serviced_at=now;m->duration_ms=duration_ms;return 1;
}
int MotorCore_NavBegin(MotorCore *m,uint32_t duration_ms,uint32_t now)
{
    if(m->active || duration_ms<500U || duration_ms>MOTOR_NAV_MAX_MS) {
        MotorCore_Stop(m,now);return 0;
    }
    m->command[0]=m->command[1]=0;m->closed_side=3U;
    m->active=1;m->started_at=m->serviced_at=now;m->duration_ms=duration_ms;return 1;
}
int MotorCore_ClosedSet(MotorCore *m,int32_t left,int32_t right,uint32_t now)
{
    /* Updates never extend the deadline or refresh the Control heartbeat. */
    if(!m->active || !m->closed_side || m->closed_side>3U || MotorCore_Expired(m,now) ||
       left < -MOTOR_CLOSED_MAX_DUTY || left > MOTOR_CLOSED_MAX_DUTY ||
       right < -MOTOR_CLOSED_MAX_DUTY || right > MOTOR_CLOSED_MAX_DUTY ||
       (m->closed_side==1U && right) || (m->closed_side==2U && left)) {
        MotorCore_Stop(m,now);return 0;
    }
    m->command[0]=left;m->command[1]=right;return 1;
}
uint32_t MotorCore_Expired(const MotorCore *m, uint32_t now)
{
    if (!m->active) return 0;
    if ((uint32_t)(now-m->started_at)>=m->duration_ms) return 1;
    if ((uint32_t)(now-m->serviced_at)>=MOTOR_WATCHDOG_MS) return 2;
    return 0;
}
static void Step(MotorWheel *w, int32_t command, uint32_t now)
{
    int32_t direction=command>0?1:-1;
    uint32_t target=(uint32_t)(command>0?command:-command);
    if (!command) { Coast(w,now); return; }
    if (w->phase==MOTOR_RUN) {
        if (w->direction!=direction) { Coast(w,now); w->phase=MOTOR_WAIT; return; }
        if ((uint32_t)(now-w->ramp_at)>=10U) {
            w->duty=w->duty+20U<target?w->duty+20U:target;
            w->ramp_at=now;
        }
        return;
    }
    if (w->phase==MOTOR_WAKE) {
        if (w->direction!=direction) { Coast(w,now); w->phase=MOTOR_WAIT; return; }
        if ((uint32_t)(now-w->phase_at)>=MOTOR_WAKE_MS) {
            w->phase=MOTOR_RUN; w->duty=target<20U?target:20U; w->ramp_at=now;
        }
        return;
    }
    if (w->last_direction && direction!=w->last_direction &&
        (uint32_t)(now-w->stopped_at)<MOTOR_REVERSE_MS) {
        w->phase=MOTOR_WAIT; return;
    }
    w->phase=MOTOR_WAKE; w->direction=w->last_direction=direction; w->phase_at=now;
}
void MotorCore_Tick(MotorCore *m, uint32_t now)
{
    if (!m->active || MotorCore_Expired(m,now)) { MotorCore_Stop(m,now); return; }
    m->serviced_at=now;
    Step(&m->wheel[0],m->command[0],now); Step(&m->wheel[1],m->command[1],now);
}
uint32_t MotorCore_Compare(const MotorWheel *w)
{
    uint32_t pulse;
    if (w->phase!=MOTOR_RUN || !w->duty || w->duty>1000U) return 0;
    pulse=(MOTOR_PWM_COUNTS*w->duty)/1000U;
    return w->direction<0?MOTOR_PWM_COUNTS-pulse:pulse;
}
