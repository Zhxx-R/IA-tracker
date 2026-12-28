// Rate of a fixed dependent instruction chain on the test machine. No controller instrumentation.
#include <ctime>
#include <cstdio>
#include <cstdint>
static int64_t ns(clockid_t c) {timespec t;clock_gettime(c,&t);return 1000000000LL*t.tv_sec+t.tv_nsec;}
extern "C" double us(){
    uint64_t v=7;
    auto t=ns(CLOCK_THREAD_CPUTIME_ID);
    for(int j=0;j<5000;++j) {
        asm volatile (".rept 32\n imulq $3,%0,%0\n .endr":"+r"(v));
    }
    return (ns(CLOCK_THREAD_CPUTIME_ID)-t)*.001;
}
