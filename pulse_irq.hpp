#pragma once

#include <cstdint>

// ---- 割り込み禁止（ごく短い間だけ使う） ----
// snapshot()、post_immediate()、PrioritySwapBuffer の commit() などで、数命令の間だけ割り込みを止める。
// 実機（arm-none-eabi-gcc）では CPSR の I ビットで IRQ を止めて、元に戻す。
// パルス ISR を FIQ にしている場合や、FSP の割り込み禁止の仕組みを使う場合は、ここを置き換える。
// PC のサンプルには割り込みがないので、何もしない。
#if defined(__GNUC__) && defined(__arm__)
inline uint32_t pulse_irq_save() {
    uint32_t cpsr;
    __asm volatile("mrs %0, cpsr\n\tcpsid i" : "=r"(cpsr) : : "memory");
    return cpsr;
}
inline void pulse_irq_restore(uint32_t cpsr) {
    __asm volatile("msr cpsr_c, %0" : : "r"(cpsr) : "memory");
}
#else
inline uint32_t pulse_irq_save() { return 0; }
inline void     pulse_irq_restore(uint32_t) {}
#endif
