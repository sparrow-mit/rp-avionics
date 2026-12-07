/* RP2350 IMAGE_DEF block (Arm, Secure, executable). Must sit in the first 4 KB of flash. */
.syntax unified
.cpu cortex-m33
.thumb

.section .image_def, "a"
.align 2
.global __image_def
__image_def:
    .word 0xffffded3     /* block start marker */
    .word 0x10210142     /* IMAGE_TYPE item: Arm, Secure, exe */
    .word 0x000001ff     /* LAST item */
    .word 0x00000000     /* next block = self */
    .word 0xab123579     /* block end marker */
