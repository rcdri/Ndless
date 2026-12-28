/****************************************************************************
 * Ndless interrupt handlers
 *
 * The contents of this file are subject to the Mozilla Public
 * License Version 1.1 (the "License"); you may not use this file
 * except in compliance with the License. You may obtain a copy of
 * the License at http://www.mozilla.org/MPL/
 *
 * Software distributed under the License is distributed on an "AS
 * IS" basis, WITHOUT WARRANTY OF ANY KIND, either express or
 * implied. See the License for the specific language governing
 * rights and limitations under the License.
 *
 * The Original Code is Ndless code.
 *
 * The Initial Developer of the Original Code is Olivier ARMAND
 * <olivier.calc@gmail.com>.
 * Portions created by the Initial Developer are Copyright (C) 2010-2013
 * the Initial Developer. All Rights Reserved.
 *
 * Contributor(s): 
 *                 Geoffrey ANNEHEIM <geoffrey.anneheim@gmail.com>
 ****************************************************************************/

#include <os.h>
#include <syscall-list.h>
#include "ndless.h"

extern void *ints_next_descriptor_ptr; // but static
extern void ints_swi_handler(void);

void ints_setup_handlers(void) {
	void **adr_ptr = (void**)INTS_INIT_HANDLER_ADDR;
	// The address is used by nspire_emu for OS version detection and must be restored to the OS value
	*adr_ptr = *(void**)(OS_BASE_ADDRESS + INTS_INIT_HANDLER_ADDR);
	*(adr_ptr + 2) = &ints_swi_handler;
	// also change the SWI handler in the OS code, required by the N-ext convention
	*(void**)(OS_BASE_ADDRESS + INTS_SWI_HANDLER_ADDR) = &ints_swi_handler;
 	ints_next_descriptor_ptr = &ut_next_descriptor;
}

/* The syscall has to find its stack arguments at sp, so the caller's return state cannot simply be pushed there.
 * It is kept on the caller's stack nevertheless, below it a copy of the arguments for the syscall. With no global
 * state, syscalls may be nested, used by several tasks at once and left without returning (as by luaL_error).
 * The longest argument list in syscall-list.h needs 9 stack words, the rest is for variadic syscalls.
 *
 * Existing resident programs get the address of the OS syscalls table from this handler. They check for the signature
 * before it, the instructions at +0, +0x68 and +0x6C, read sc_addrs_ptr at +0xE0, and take a non-zero word at +0xE4
 * for a syscall in progress, during which they must not use any. Keep these where they are. */
#define SWI_ARGS_SIZE 104 /* bytes. 8 + a multiple of 12, and the stack must stay aligned to 8 */

asm(
" .arm \n"
" @ N-ext convention: a signature and a pointer to the descriptor, before the SWI handler address in the OS copy of the vectors \n"
" .long " STRINGIFY(NEXT_SIGNATURE) "\n"
"ints_next_descriptor_ptr: .long 0 \n"
"ints_swi_handler: .global ints_swi_handler  @ caution: 1) only supports calls from the svc mode (i.e. the mode used by the OS) 2) destroys the caller's mode lr \n"
" stmfd	sp!, {r0-r3} \n"
" mrs	r0, spsr \n"
" tst	r0, #0b100000     @ caller in thumb state? \n"
" addne	lr, lr, #1        @ so that the final 'bx lr' of the syscall switches back to thumb state \n"
" bicne	r0, #0b100000     @ clear the caller's thumb bit. The syscall is run in 32-bit state \n"
" stmfd	sp!, {r0, lr} \n"
" sub	sp, #" STRINGIFY(SWI_ARGS_SIZE) "\n"
" add	r3, sp, #" STRINGIFY(SWI_ARGS_SIZE) " + 24 @ the caller's sp \n"
" mov	r12, sp \n"
" ldmia	r3!, {r1, r2}     @ first 2 words of the stack arguments, the others are copied below \n"
" stmia	r12!, {r1, r2} \n"
" msr	spsr, r0 \n"
" subs  pc, pc, #4        @  move spsr to cpsr (restore the ints mask) \n"
"@ extract the syscall number from the comment field of the swi instruction \n"
" tst	lr, #1            @ was the caller in thumb state? \n"
" ldreq	r0, [lr, #-4]     @ ARM state \n"
" biceq	r0, r0, #0xFF000000 \n"
" ldrneh r0, [lr, #-3]    @ thumb state (-2-1, because of the previous +1) \n"
" bicne	r0, r0, #0xFF00 \n"
" mov	r1, r0            @ syscall number \n"
" and	r1, #0xE00000   @ keep the 3-bit flag \n"
" bic	r0, #0xE00000   @ clear the flag \n"
" cmp	r1, #" STRINGIFY(__SYSCALLS_ISEXT) "\n"
" ldreq	r2, =sc_ext_table \n"
" beq	have_address \n"
" cmp	r1, #" STRINGIFY(__SYSCALLS_ISEMU) "\n"
" ldreq	r2, =emu_sysc_table \n"
" ldrne	r2, sc_addrs_ptr  @ OS syscalls table \n"
"have_address: \n"
" ldr	r0, [r2, r0, lsl #2] @ syscall address \n"
" cmp	r1, #" STRINGIFY(__SYSCALLS_ISVAR) "\n"
" bne	jmp_to_syscall \n"
" str	r0, [sp, #" STRINGIFY(SWI_ARGS_SIZE) " + 8] @ return it: overwrite the saved r0 \n"
" adr	r0, back_to_caller \n"

"jmp_to_syscall: \n"
" .rept	(" STRINGIFY(SWI_ARGS_SIZE) " - 8) / 12 \n"
" ldmia	r3!, {r1, r2, lr} \n"
" stmia	r12!, {r1, r2, lr} \n"
" .endr \n"
" mov	r12, r0 \n"
" add	r0, sp, #" STRINGIFY(SWI_ARGS_SIZE) " + 8 \n"
" ldmia	r0, {r0-r3} \n"
" adr	lr, back_to_caller \n"
" bx	r12 \n"

" .skip	0xE0 - (. - ints_swi_handler) @ see above \n"
"sc_addrs_ptr: .global sc_addrs_ptr \n" // Defined here to access it relative to pc
" .long 0 \n"
" .long 0, 0, 0, 0 @ was the state of up to 2 syscalls in progress \n"

"back_to_caller: \n"
" add	sp, #" STRINGIFY(SWI_ARGS_SIZE) "\n" // Drop the copy of the arguments
" stmfd	sp!, {r0, r1} \n"
" mrs	r0, cpsr \n"
" ldr	r1, [sp, #8] \n" // The caller's spsr
" and	r1, #0xFFFFFF3F \n" // Remove the mask
" and	r0, #0x80 \n" // Keep the IRQ mask (FIQ always enabled for lcd_compat)
" orr	r1, r0 \n" // Keep the new mask
" msr	cpsr, r1 \n" // swi *must* restore cpsr. GCC may optimize with a cmp just after the swi for instance
" ldmfd	sp!, {r0, r1} \n"
" ldr	lr, [sp, #4] \n"
" add	sp, #24 \n" // Must not change the flags
" bx	lr \n" // Back to the caller
);

