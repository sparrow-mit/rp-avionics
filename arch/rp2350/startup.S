.syntax unified
.cpu cortex-m33
.fpu fpv5-sp-d16
.thumb

.section .vectors, "a"
.align 7
.global __vectors_start__
__vectors_start__:
    .word __stack_top
    .word Reset_Handler
    .word Default_Handler      /* NMI */
    .word Default_Handler      /* HardFault */
    .word Default_Handler      /* MemManage */
    .word Default_Handler      /* BusFault */
    .word Default_Handler      /* UsageFault */
    .word Default_Handler      /* SecureFault */
    .word 0, 0, 0
    .word Default_Handler      /* SVCall   (reserved for FreeRTOS) */
    .word Default_Handler      /* DebugMon */
    .word 0
    .word Default_Handler      /* PendSV   (reserved for FreeRTOS) */
    .word Default_Handler      /* SysTick  (reserved for FreeRTOS) */

.section .text.Reset_Handler, "ax"
.global Reset_Handler
.thumb_func
.type Reset_Handler, %function
Reset_Handler:
    ldr r0, =0xE000ED08            /* SCB->VTOR */
    ldr r1, =__vectors_start__
    str r1, [r0]
    ldr r0, =0xE000ED88            /* SCB->CPACR: CP10/CP11 full access */
    ldr r1, [r0]
    orr r1, r1, #(0xF << 20)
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
    b Default_Handler
.size Default_Handler, . - Default_Handler
