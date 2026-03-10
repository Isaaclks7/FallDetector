/*
 * mov_avg.s
 *
 * Created on: 2/2/2026
 * Author: Hitesh B, Hou Linxin
 */
.syntax unified
 .cpu cortex-m4
 .thumb
 .global mov_avg
 .equ N_MAX, 8
 .bss
 .align 4

 .text
 .align 2
@ CG2028 Assignment, Sem 2, AY 2025/26
@ (c) ECE NUS, 2025
@ Write Student 1’s Name here: Lim Kai Sheng Isaac (A0272935W)
@ Write Student 2’s Name here: Wong Yi Hao (A0281962W)
@ You could create a look-up table of registers here:
@ R0: N (buffer size)
@ R1 accel_buff (pointer to an int buffer containing the most recent samples
@ write your program from here:
mov_avg:
 	PUSH {r2-r11, lr}

 	MOV r2, #0 @ result = 0
 	MOV r3, #0 @ Counter i = 0
	MOV r5, r1 @ copy r1 to r5

loop:
	CMP r3, r0 @ compare i with N
	BGE end	   @ if i >= N, exit loop
	LDR r4, [r5], #4 @ load accel_buff and increment to next sample
	ADD r2, r2, r4 @ add accel_buff[i] to result
	ADD r3, r3, #1 @ increment i
	B loop @ go to start of loop
end:
	SDIV r2, r2, r0 @ perform signed division by N to get average
	MOV r0, r2 @ move return result to R0

 	POP {r2-r11, pc}
