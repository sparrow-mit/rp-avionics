.syntax unified
.cpu cortex-m33
.thumb

/* Full 68-entry Armv8-M vector table for RP2350 (16 Cortex-M33 exceptions + 52 IRQs).
 * Armv8-M VTOR requires power-of-two alignment >= 68 * 4 B -> 512 B (.p2align 9). */
.section .vectors, "ax"
.p2align 9
.global __vectors_start__
__vectors_start__:
    .word __stack_top          /* 0: Initial Main Stack Pointer (0x20082000, SCRATCH_Y top) */
    .word Reset_Handler        /* 1: Reset */
    .word Default_Handler      /* 2: NMI */
    .word Default_Handler      /* 3: HardFault */
    .word Default_Handler      /* 4: MemManage */
    .word Default_Handler      /* 5: BusFault */
    .word Default_Handler      /* 6: UsageFault */
    .word Default_Handler      /* 7: SecureFault */
    .word 0                    /* 8: Reserved */
    .word 0                    /* 9: Reserved */
    .word 0                    /* 10: Reserved */
    .word Default_Handler      /* 11: SVCall */
    .word Default_Handler      /* 12: DebugMon */
    .word 0                    /* 13: Reserved */
    .word Default_Handler      /* 14: PendSV */
    .word Default_Handler      /* 15: SysTick */
    /* External peripheral interrupts IRQ0..IRQ51 (RP2350 NUM_IRQS = 52) */
    .rept 52
    .word Default_Handler
    .endr

.section .text.Reset_Handler, "ax"
.global Reset_Handler
.thumb_func
.type Reset_Handler, %function
Reset_Handler:
    cpsid i                        /* Firmware is 100% polled; mask IRQs immediately */

    /* Match pico-sdk crt0.S: only Core 0 runs C startup; park Core 1 if ever entered */
    ldr r0, =0xD0000000            /* SIO_BASE + SIO_CPUID */
    ldr r0, [r0]
    cbz r0, 0f
9:  wfe
    b 9b

0:  ldr r0, =__stack_top
    msr msp, r0

    /* Disable and clear any NVIC IRQs left enabled/pending across soft reboot */
    ldr r0, =0xE000E180            /* NVIC_ICER0..1 */
    movs r1, #0
    mvns r1, r1
    str r1, [r0, #0]
    str r1, [r0, #4]
    ldr r0, =0xE000E280            /* NVIC_ICPR0..1 */
    str r1, [r0, #0]
    str r1, [r0, #4]

    ldr r0, =0xE000ED08            /* SCB->VTOR */
    ldr r1, =__vectors_start__
    str r1, [r0]
    dsb
    isb

    ldr r0, =__data_start__
    ldr r1, =__data_end__
    ldr r2, =__data_load__
1:  cmp r0, r1
    bhs 2f
    ldr r3, [r2]
    str r3, [r0]
    adds r0, #4
    adds r2, #4
    b 1b

2:  ldr r0, =__bss_start__
    ldr r1, =__bss_end__
    movs r2, #0
3:  cmp r0, r1
    bhs 4f
    str r2, [r0]
    adds r0, #4
    b 3b

4:  bl clocks_init
    bl main
5:  b 5b
.size Reset_Handler, . - Reset_Handler

.section .text.Default_Handler, "ax"
.thumb_func
.type Default_Handler, %function
Default_Handler:
    movs r0, #0                    /* fast flicker on LED = unexpected CPU fault */
    bl rp_blink_code_forever
    b Default_Handler
.size Default_Handler, . - Default_Handler
