.syntax unified
.thumb
.section .Reset, "ax"
.global __pre_init
.thumb_func
__pre_init:
    ldr r0, =__ram_image_load
    ldr r1, =__ram_image_start
    ldr r2, =__ram_image_end
1:
    cmp r1, r2
    bhs 2f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 1b
2:
    ldr r0, =__vector_table
    ldr r1, =__ram_vectors
    ldr r2, =__vector_table_end
3:
    cmp r0, r2
    bhs 4f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 3b
4:
    ldr r0, =0xe000ed08  /* SCB VTOR */
    ldr r1, =__ram_vectors
    dsb
    str r1, [r0]
    dsb
    isb
    bx lr
.ltorg
