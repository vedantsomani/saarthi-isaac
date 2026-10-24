#include "blackbox.h"
#include <math.h>
BlackboxTrigger blackbox_detect(const BlackboxConfig *c,const FlightSample *s) {
 for(unsigned i=0;i<3;i++) if(!isfinite(s->position[i])||!isfinite(s->velocity[i])||!isfinite(s->attitude[i])||!isfinite(s->gyro[i])) return BB_TRIGGER_INTERNAL_ERROR;
 if(!isfinite(s->altitude)) return BB_TRIGGER_INTERNAL_ERROR;
 if((s->flags & BB_FLAG_BATTERY_VALID) && !isfinite(s->battery_voltage)) return BB_TRIGGER_INTERNAL_ERROR;
 if(s->flags & BB_FLAG_MOTORS_VALID) for(unsigned i=0;i<4;i++) if(!isfinite(s->motor[i])) return BB_TRIGGER_INTERNAL_ERROR;
 /* Widen before multiplication: squaring binary32 telemetry or limits in
    float can overflow and silently suppress a threshold crossing. */
 double a=0,g=0;
 for(unsigned i=0;i<3;i++) { g+=(double)s->gyro[i]*s->gyro[i];
  if(s->flags & BB_FLAG_ACCEL_VALID) { if(!isfinite(s->accel[i])) return BB_TRIGGER_INTERNAL_ERROR; a+=(double)s->accel[i]*s->accel[i]; }
 }
 if(a>(double)c->acceleration_limit*c->acceleration_limit) return BB_TRIGGER_HIGH_ACCEL;
 if(g>(double)c->angular_rate_limit*c->angular_rate_limit) return BB_TRIGGER_HIGH_ANGULAR_RATE;
 if(fabsf(s->attitude[0])>c->attitude_limit||fabsf(s->attitude[1])>c->attitude_limit) return BB_TRIGGER_ATTITUDE_LIMIT;
 if(s->velocity[2]<-c->descent_limit) return BB_TRIGGER_ALTITUDE_DROP;
 if(s->flags & BB_FLAG_COLLISION) return BB_TRIGGER_SIM_CRASH;
 return BB_TRIGGER_NONE;
}
