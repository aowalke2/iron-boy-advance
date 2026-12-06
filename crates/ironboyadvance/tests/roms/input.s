.arm
.text

start:
    mov r0, #0x04000000
    add r0, r0, #0x130
    mov r4, #0x03000000
    add r4, r4, #0x100

wait_for_press:
    ldrh r1, [r0]
    mvn r1, r1
    mov r1, r1, lsl #22
    movs r1, r1, lsr #22
    beq wait_for_press
    str r1, [r4]

wait_for_release:
    ldrh r1, [r0]
    mvn r1, r1
    mov r1, r1, lsl #22
    movs r1, r1, lsr #22
    bne wait_for_release
    mov r2, #1
    str r2, [r4, #4]

spin:
    b spin
