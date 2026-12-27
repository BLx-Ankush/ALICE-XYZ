#pragma once
// ESP32-S3 linker instrumentation. Count calls on the control task only.
// Calls internal to a prelinked library or ROM may bypass --wrap.
#include <Arduino.h>
namespace tick_audit {
static TaskHandle_t volatile task=nullptr;
static volatile uint32_t calls=0;
static volatile uintptr_t origin[4]={};
inline void IRAM_ATTR count(uintptr_t pc){
 if(task && !xPortInIsrContext() && xTaskGetCurrentTaskHandle()==task){if(calls<4)origin[calls]=pc; ++calls;}
}
struct Scope{
 Scope(){task=xTaskGetCurrentTaskHandle();}
 ~Scope(){task=nullptr;}
};
}
extern "C" {
#define WATCH(name,args,pass) \
 void* __real_##name args; \
 void* IRAM_ATTR __wrap_##name args {tick_audit::count(reinterpret_cast<uintptr_t>(__builtin_return_address(0)));return __real_##name pass;}
WATCH(malloc,(size_t n),(n))
WATCH(calloc,(size_t a,size_t n),(a,n))
WATCH(realloc,(void *p,size_t n),(p,n))
WATCH(heap_caps_malloc,(size_t n,uint32_t caps),(n,caps))
WATCH(heap_caps_calloc,(size_t a,size_t n,uint32_t caps),(a,n,caps))
WATCH(heap_caps_realloc,(void *p,size_t n,uint32_t caps),(p,n,caps))
#undef WATCH
}
inline bool auditProbe(){
 tick_audit::Scope scope;
 void* (*volatile fn)(size_t)=malloc;
 void* ptr=fn(13);bool hit=ptr&&tick_audit::calls>0;
 free(ptr);tick_audit::calls=0;
 return hit;
}
