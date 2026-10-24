#include "blackbox.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
static double now(void) { LARGE_INTEGER v,f;QueryPerformanceCounter(&v);QueryPerformanceFrequency(&f);return (double)v.QuadPart/(double)f.QuadPart*1e6; }
#else
static double now(void) { struct timespec t;timespec_get(&t,TIME_UTC);return t.tv_sec*1e6+t.tv_nsec/1000.0; }
#endif
static Blackbox b;
static double durations[10000];
static int cmp(const void *a,const void *c) { double x=*(const double *)a,y=*(const double *)c;return (x>y)-(x<y); }
int main(void) {
 BlackboxConfig c=blackbox_default_config();blackbox_init(&b,&c);FlightSample s={0};uint8_t bytes[92]={0};volatile uint16_t check=0;
 volatile BlackboxTrigger detected=BB_TRIGGER_NONE;
 for(int mode=0;mode<4;mode++) {
  double sum=0;
  for(unsigned i=0;i<10000;i++) { s.timestamp_ms=i*10;double t=now();
   if(mode==0) blackbox_push(&b,&s);
   else if(mode==1) check=blackbox_crc16(bytes,90);
   else if(mode==2) blackbox_event(&b,i,BB_EVENT_CONTROL_MODE_CHANGE,(int32_t)i);
   else detected=blackbox_detect(&c,&s);
   durations[i]=now()-t;sum+=durations[i];
  }
  qsort(durations,10000,sizeof(double),cmp);
  printf("%s average_us=%.3f p95_us=%.3f maximum_us=%.3f\n",mode==0?"push_with_crc_and_detection":mode==1?"crc90":mode==2?"event":"trigger_detection",sum/10000,durations[9499],durations[9999]);
 }
 printf("Blackbox RAM usage: %.3f KiB (%zu bytes); sample=%zu; history=%zu; post_storage=%zu; event=%zu; checksum_guard=%u; trigger_guard=%u\n",sizeof(b)/1024.0,sizeof(b),sizeof(s),sizeof(s)*BLACKBOX_CAPACITY,sizeof(b.samples),sizeof(b.events),check,(unsigned)detected);return 0;
}
