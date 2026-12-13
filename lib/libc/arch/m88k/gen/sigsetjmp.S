/* $OpenBSD: sigsetjmp.S,v 1.17 2016/09/22 18:23:58 guenther Exp $ */
/*-
 * Copyright (c) 2002 Steve Murphree, Jr.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. All advertising materials mentioning features or use of this software
 *    must display the following acknowledgement:
 *      This product includes software developed by Steve Murphree, Jr.
 * 4. The name of the author may not be used to endorse or promote products
 *    derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "SYS.h"

#define	JMP_MASK	84
#define	JMP_SAVEMASK	100

/*
 * C library -- sigsetjmp, siglongjmp
 *
 *	siglongjmp(a,v)
 * will generate a "return(v)" from the last call to
 *	sigsetjmp(a,savemask)
 * by restoring saved registers, as well as the signal mask if the
 * `savemask' parameter was non-zero.
 *
 * On m88k, sigjmp_buf contains _JBLEN + 1 longs (see <machine/setjmp.h>).
 *
 * The buffer layout used by sigsetjmp and siglongjmp is as follows:
 *
 * sigjmp_buf[0]	return address
 * sigjmp_buf[1]	unused
 * sigjmp_buf[2 to 19]	r14 to r31
 * sigjmp_buf[20]	setjmp type
 * sigjmp_buf[21 to 24]	signal mask (if saved)
 * sigjmp_buf[25]	value of `savemask' parameter
 */

#define	SIGSETJMP_SIG	0x582e

/*
int sigsetjmp(sigjmp_buf env, int savemask);
 */
ENTRY(__sigsetjmp14)
	st	r1, r2,0	/* save registers to the environment buffer */
	st	r14,r2,8
	st	r15,r2,12
	st	r16,r2,16
	st	r17,r2,20
	st	r18,r2,24
	st	r19,r2,28
	st	r20,r2,32
	st	r21,r2,36
	st	r22,r2,40
	st	r23,r2,44
	st	r24,r2,48
	st	r25,r2,52
	st	r26,r2,56
	st	r27,r2,60
	st	r28,r2,64
	st	r29,r2,68
	st	r30,r2,72
	st	r31,r2,76
	or	r4,r0,SIGSETJMP_SIG	/* r4 now contains setjmp type */
	st	r4,r2,80
	bcnd.n	eq0,r3,1f	/* skip signal stuff if savemask == 0 */
	 st	r3,r2,JMP_SAVEMASK	/* save `savemask' value */

	addu	r4,r2,JMP_MASK	/* oset = &env's signal mask */
	or	r3,r0,0		/* set = NULL */
	or	r2,r0,1		/* how = SIG_BLOCK */
	__DO_SYSCALL(__sigprocmask14)
	or	r0,r0,r0	/* ignore mask syscall errors */
1:
	jmp.n	r1		/* return 0 */
	 or	r2,r0,0

/*
void siglongjmp(sigjmp_buf env, int val);
 */
ENTRY(__siglongjmp14)
	bcnd	eq0,r2,2f	/* check for bad environment buffer address. */
	ld	r4,r2,80	/* check setjmp type. */
	cmp	r4,r4,SIGSETJMP_SIG	/* should be SIGSETJMP_SIG */
	bb1	ne,r4,2f	/* if != SIGSETJMP_SIG, abort. */

	ld	r14,r2,8	/* restore registers from the environment buffer */
	ld	r15,r2,12
	ld	r16,r2,16
	ld	r17,r2,20
	ld	r18,r2,24
	ld	r19,r2,28
	ld	r20,r2,32
	ld	r21,r2,36
	ld	r22,r2,40
	ld	r23,r2,44
	ld	r24,r2,48
	ld	r25,r2,52
	ld	r26,r2,56
	ld	r27,r2,60
	ld	r28,r2,64
	ld	r29,r2,68
	ld	r30,r2,72
	ld	r4,r2,JMP_SAVEMASK	/* get `savemask' value */
	bcnd.n	eq0,r4,1f
	 ld	r31,r2,76

	or	r5,r2,0		/* preserve env and val across the syscall */
	or	r6,r3,0
	addu	r3,r2,JMP_MASK	/* set = &env's signal mask */
	or	r4,r0,0		/* oset = NULL */
	or	r2,r0,3		/* how = SIG_SETMASK */
	__DO_SYSCALL(__sigprocmask14)
	or	r0,r0,r0	/* ignore mask syscall errors */

	or	r2,r5,0		/* restore env and val */
	or	r3,r6,0

1:
	bcnd.n	ne0,r3,1f
	 ld	r1,r2,0		/* restore r1 */
	or	r3,r0,1		/* never return zero! */
1:
	jmp.n	r1
	 or	r2,r3,r0

2:	subu	r31,r31,16	/* get a temporary stack */
	st	r1,r31,0	/* save r1 on stack (return address) */
#ifdef PIC
	st	r25,r31,4
	/* Use this libc object's GOT; the saved context retains caller r25. */
	or	r10,r1,0
	or.u	r25,r0,hi16(.Lgot_sigsetjmp3#abdiff)
	bsr.n	.Lgot_sigsetjmp3
	 or	r25,r25,lo16(.Lgot_sigsetjmp3#abdiff)
.Lgot_sigsetjmp3:
	addu	r25,r25,r1
	or	r1,r10,0
#endif
#ifdef PIC
	bsr	_C_LABEL(longjmperror)#plt
#else
	bsr	_C_LABEL(longjmperror)
#endif
#ifdef PIC
	bsr	_C_LABEL(abort)#plt	/* NO RETURN */
#else
	bsr	_C_LABEL(abort)	/* NO RETURN */
#endif
#ifdef PIC
	ld	r25,r31,4
#endif
	ld	r1,r31,0	/* restore r1 from stack */
	jmp.n	r1	/* this should not happen but we are prepared */
	 addu	r31,r31,16	/* restore the stack */
