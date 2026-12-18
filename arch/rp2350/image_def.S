/* RP2350 PICOBIN IMAGE_DEF block (Arm Cortex-M33, Secure, executable).
 * Matches official pico-sdk embedded_start_block.inc.S for flash builds:
 * sits at 0x10000110 right after the 68-entry vector table at 0x10000000. */
.syntax unified
.cpu cortex-m33
.thumb

.section .image_def, "a"
.p2align 2
.global __image_def
__image_def:
    .word 0xffffded3         /* PICOBIN_BLOCK_MARKER_START */
    .word 0x10210142         /* IMAGE_TYPE (0x42, 1 word): EXE | SECURITY_S | CPU_ARM | CHIP_RP2350 */
    .word 0x000001ff         /* PICOBIN_BLOCK_ITEM_2BS_LAST (1 preceding item word) */
    .word 0x00000000         /* relative link to next block in loop (0 = self) */
    .word 0xab123579         /* PICOBIN_BLOCK_MARKER_END */
