/* Target-dependent code for the Motorola 88000 series.

   Copyright 2004 Free Software Foundation, Inc.

   This file is part of GDB.

   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation; either version 2 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program; if not, write to the Free Software
   Foundation, Inc., 59 Temple Place - Suite 330,
   Boston, MA 02111-1307, USA.  */

#include "defs.h"
#include "arch-utils.h"
#include "dis-asm.h"
#include "frame.h"
#include "gdbcore.h"
#include "gdbtypes.h"
#include "inferior.h"
#include "regcache.h"
#include "regset.h"
#include "symtab.h"
#include "value.h"

#include "gdb_assert.h"
#include "gdb_string.h"

#include "m88k-tdep.h"

/* Fetch the instruction at PC.  */

static unsigned long
m88k_fetch_instruction (CORE_ADDR pc)
{
  return read_memory_unsigned_integer (pc, 4);
}

/* Register information.  */

/* Return the name of register REGNUM.  */

static const char *
m88k_register_name (int regnum)
{
  static char *register_names[] =
  {
    "r0",  "r1",  "r2",  "r3",  "r4",  "r5",  "r6",  "r7",
    "r8",  "r9",  "r10", "r11", "r12", "r13", "r14", "r15",
    "r16", "r17", "r18", "r19", "r20", "r21", "r22", "r23",
    "r24", "r25", "r26", "r27", "r28", "r29", "r30", "r31",
    "epsr", "fpsr", "fpcr", "sxip", "snip", "sfip"
  };

  if (regnum >= 0 && regnum < ARRAY_SIZE (register_names))
    return register_names[regnum];

  return NULL;
}

/* Return the GDB type object for the "standard" data type of data in
   register REGNUM. */

static struct type *
m88k_register_type (int regnum)
{
  /* SXIP, SNIP, SFIP and R1 contain code addresses.  */
  if ((regnum >= M88K_SXIP_REGNUM && regnum <= M88K_SFIP_REGNUM)
      || regnum == M88K_R1_REGNUM)
    return builtin_type_void_func_ptr;

  /* R30 and R31 typically contains data addresses.  */
  if (regnum == M88K_R30_REGNUM || regnum == M88K_R31_REGNUM)
    return builtin_type_void_data_ptr;

  return builtin_type_int32;
}


static CORE_ADDR
m88k_addr_bits_remove (CORE_ADDR addr)
{
  /* All instructures are 4-byte aligned.  The lower 2 bits of SXIP,
     SNIP and SFIP are used for special purposes: bit 0 is the
     exception bit and bit 1 is the valid bit.  */
  return addr & ~0x3;
}

/* Use the program counter to determine the contents and size of a
   breakpoint instruction.  Return a pointer to a string of bytes that
   encode a breakpoint instruction, store the length of the string in
   *LEN and optionally adjust *PC to point to the correct memory
   location for inserting the breakpoint.  */
   
static const unsigned char *
m88k_breakpoint_from_pc (CORE_ADDR *pc, int *len)
{
  /* tb 0,r0,511 */
  static unsigned char break_insn[] = { 0xf0, 0x00, 0xd1, 0xff };

  *len = sizeof (break_insn);
  return break_insn;
}

static CORE_ADDR
m88k_read_pc (ptid_t ptid)
{
  CORE_ADDR pc = read_register_pid (M88K_SXIP_REGNUM, ptid);

  if ((pc & 2) == 0)
    {
      pc = read_register_pid (M88K_SNIP_REGNUM, ptid);
      if ((pc & 2) == 0)
        pc = read_register_pid (M88K_SFIP_REGNUM, ptid);
    }
  return m88k_addr_bits_remove (pc);
}

static void
m88k_write_pc (CORE_ADDR pc, ptid_t ptid)
{
  /* According to the MC88100 RISC Microprocessor User's Manual,
     section 6.4.3.1.2:

     "... can be made to return to a particular instruction by placing
     a valid instruction address in the SNIP and the next sequential
     instruction address in the SFIP (with V bits set and E bits
     clear).  The rte resumes execution at the instruction pointed to
     by the SNIP, then the SFIP."

     The E bit is the least significant bit (bit 0).  The V (valid)
     bit is bit 1.  This is why we logical or 2 into the values we are
     writing below.  It turns out that SXIP plays no role when
     returning from an exception so nothing special has to be done
     with it.  We could even (presumably) give it a totally bogus
     value.  */

  write_register_pid (M88K_SXIP_REGNUM, pc, ptid);
  write_register_pid (M88K_SNIP_REGNUM, pc | 2, ptid);
  write_register_pid (M88K_SFIP_REGNUM, (pc + 4) | 2, ptid);
}


/* The functions on this page are intended to be used to classify
   function return values.  */

/* Check whether TYPE is "Integral or Pointer".  */

static int
m88k_integral_or_pointer_p (const struct type *type)
{
  switch (TYPE_CODE (type))
    {
    case TYPE_CODE_INT:
    case TYPE_CODE_BOOL:
    case TYPE_CODE_CHAR:
    case TYPE_CODE_ENUM:
    case TYPE_CODE_RANGE:
      {
	/* We have byte, half-word, word and extended-word/doubleword
           integral types.  */
	int len = TYPE_LENGTH (type);
	return (len == 1 || len == 2 || len == 4 || len == 8);
      }
      return 1;
    case TYPE_CODE_PTR:
    case TYPE_CODE_REF:
      {
	/* Allow only 32-bit pointers.  */
	return (TYPE_LENGTH (type) == 4);
      }
      return 1;
    default:
      break;
    }

  return 0;
}

/* Check whether TYPE is "Floating".  */

static int
m88k_floating_p (const struct type *type)
{
  switch (TYPE_CODE (type))
    {
    case TYPE_CODE_FLT:
      {
	int len = TYPE_LENGTH (type);
	return (len == 4 || len == 8);
      }
    default:
      break;
    }

  return 0;
}

static int
m88k_pc_in_call_dummy (CORE_ADDR pc, CORE_ADDR sp, CORE_ADDR frame_address)
{
  return 0;
}

static void
m88k_unsupported_call (void)
{
  error ("Inferior function calls and forced returns are not supported on m88k.");
}

static void
m88k_store_struct_return (CORE_ADDR addr, CORE_ADDR sp)
{
  m88k_unsupported_call ();
}


/* Determine whether TYPE should be returned using the structure
   convention.  */

static int
m88k_use_struct_convention (int gcc_p, struct type *type)
{
  return (!m88k_integral_or_pointer_p (type) && !m88k_floating_p (type));
}

static void
m88k_extract_return_value (struct type *type, char *regbuf, char *valbuf)
{
  int len = TYPE_LENGTH (type);
  int offset = M88K_R2_REGNUM * 4;

  /* Read the contents of R2 and (if necessary) R3.  */
  gdb_assert (len <= 4 || len == 8);
  if (len < 4)
    offset += 4 - len;
  /* Just stripping off any unused bytes should preserve the
     signed-ness just fine.  */
  memcpy (valbuf, regbuf + offset, len);
}

static void
m88k_store_return_value (struct type *type, char *valbuf)
{
  int len = TYPE_LENGTH (type);
  int offset = M88K_R2_REGNUM * 4;

  gdb_assert (len <= 4 || len == 8);
  if (len < 4)
    offset += 4 - len;
  /* Write the contents to R2 and (if necessary) R3.  */
  /* ??? Do we need to do any sign-extension here?  */
  write_register_bytes (offset, valbuf, len);
}

/* Default frame unwinder.  */

struct m88k_saved_reg
{
  CORE_ADDR addr;
};

struct m88k_prologue
{
  int sp_offset;
  int fp_offset;
  struct m88k_saved_reg *saved_regs;
};

struct frame_extra_info
{
  CORE_ADDR locals_address;
};

/* Prologue analysis.  */

/* Macros for extracting fields from instructions.  */

#define BITMASK(pos, width) (((0x1 << (width)) - 1) << (pos))
#define EXTRACT_FIELD(val, pos, width) ((val) >> (pos) & BITMASK (0, width))
#define	SUBU_OFFSET(x)	((unsigned)(x & 0xFFFF))
#define	ST_OFFSET(x)	((unsigned)((x) & 0xFFFF))
#define	ST_SRC(x)	EXTRACT_FIELD ((x), 21, 5)
#define	ADDU_OFFSET(x)	((unsigned)(x & 0xFFFF))

/* Possible actions to be taken by the prologue analyzer for the
   instructions it encounters.  */

enum m88k_prologue_insn_action
{
  M88K_PIA_SKIP,		/* Ignore.  */
  M88K_PIA_NOTE_ST,		/* Note register store.  */
  M88K_PIA_NOTE_STD,		/* Note register pair store.  */
  M88K_PIA_NOTE_SP_ADJUSTMENT,	/* Note stack pointer adjustment.  */
  M88K_PIA_NOTE_FP_ASSIGNMENT,	/* Note frame pointer assignment.  */
  M88K_PIA_NOTE_BRANCH,		/* Note branch.  */
  M88K_PIA_NOTE_PROLOGUE_END	/* Note end of prologue.  */
};

/* Table of instructions that may comprise a function prologue.  */

struct m88k_prologue_insn
{
  unsigned long insn;
  unsigned long mask;
  enum m88k_prologue_insn_action action;
};

struct m88k_prologue_insn m88k_prologue_insn_table[] =
{
  /* Various register move instructions.  */
  { 0x58000000, 0xf800ffff, M88K_PIA_SKIP },     /* or/or.u with immed of 0 */
  { 0xf4005800, 0xfc1fffe0, M88K_PIA_SKIP },     /* or rd,r0,rs */
  { 0xf4005800, 0xfc00ffff, M88K_PIA_SKIP },     /* or rd,rs,r0 */

  /* Various other instructions.  */
  { 0x58000000, 0xf8000000, M88K_PIA_SKIP },     /* or/or.u */

  /* Stack pointer setup: "subu sp,sp,n" where n is a multiple of 8.  */
  { 0x67ff0000, 0xffff0007, M88K_PIA_NOTE_SP_ADJUSTMENT },

  /* Frame pointer assignment: "addu r30,r31,n".  */
  { 0x63df0000, 0xffff0000, M88K_PIA_NOTE_FP_ASSIGNMENT },

  /* Store to stack instructions; either "st rx,sp,n" or "st.d rx,sp,n".  */
  { 0x241f0000, 0xfc1f0000, M88K_PIA_NOTE_ST },  /* st rx,sp,n */
  { 0x201f0000, 0xfc1f0000, M88K_PIA_NOTE_STD }, /* st.d rs,sp,n */

  /* Instructions needed for setting up r25 for pic code.  */
  { 0x5f200000, 0xffff0000, M88K_PIA_SKIP },     /* or.u r25,r0,offset_high */
  { 0xcc000002, 0xffffffff, M88K_PIA_SKIP },     /* bsr.n Lab */
  { 0x5b390000, 0xffff0000, M88K_PIA_SKIP },     /* or r25,r25,offset_low */
  { 0xf7396001, 0xffffffff, M88K_PIA_SKIP },     /* Lab: addu r25,r25,r1 */

  /* Various branch or jump instructions which have a delay slot --
     these do not form part of the prologue, but the instruction in
     the delay slot might be a store instruction which should be
     noted.  */
  { 0xc4000000, 0xe4000000, M88K_PIA_NOTE_BRANCH },
                                      /* br.n, bsr.n, bb0.n, or bb1.n */
  { 0xec000000, 0xfc000000, M88K_PIA_NOTE_BRANCH }, /* bcnd.n */
  { 0xf400c400, 0xfffff7e0, M88K_PIA_NOTE_BRANCH }, /* jmp.n or jsr.n */

  /* Catch all.  Ends prologue analysis.  */
  { 0x00000000, 0x00000000, M88K_PIA_NOTE_PROLOGUE_END }
};

/* Do a full analysis of the function prologue at PC and update CACHE
   accordingly.  Bail out early if LIMIT is reached.  Return the
   address where the analysis stopped.  If LIMIT points beyond the
   function prologue, the return address should be the end of the
   prologue.  */

static CORE_ADDR
m88k_analyze_prologue (CORE_ADDR pc, CORE_ADDR limit,
		       struct m88k_prologue *cache)
{
  CORE_ADDR end = limit;

  /* Provide a dummy cache if necessary.  */
  if (cache == NULL)
    {
      size_t sizeof_saved_regs =
	(M88K_R31_REGNUM + 1) * sizeof (struct m88k_saved_reg);

      cache = alloca (sizeof (struct m88k_prologue));
      cache->saved_regs = alloca (sizeof_saved_regs);

      /* We only initialize the members we care about.  */
      cache->saved_regs[M88K_R1_REGNUM].addr = -1;
      cache->fp_offset = -1;
    }

  while (pc < limit)
    {
      struct m88k_prologue_insn *pi = m88k_prologue_insn_table;
      unsigned long insn = m88k_fetch_instruction (pc);

      while ((insn & pi->mask) != pi->insn)
	pi++;

      switch (pi->action)
	{
	case M88K_PIA_SKIP:
	  /* If we have a frame pointer, and R1 has been saved,
             consider this instruction as not being part of the
             prologue.  */
	  if (cache->fp_offset != -1
	      && cache->saved_regs[M88K_R1_REGNUM].addr != -1)
	    return min (pc, end);
	  break;

	case M88K_PIA_NOTE_ST:
	case M88K_PIA_NOTE_STD:
	  /* If no frame has been allocated, the stores aren't part of
             the prologue.  */
	  if (cache->sp_offset == 0)
	    return min (pc, end);

	  /* Record location of saved registers.  */
	  {
	    int regnum = ST_SRC (insn) + M88K_R0_REGNUM;
	    ULONGEST offset = ST_OFFSET (insn);

	    cache->saved_regs[regnum].addr = offset;
	    if (pi->action == M88K_PIA_NOTE_STD && regnum < M88K_R31_REGNUM)
	      cache->saved_regs[regnum + 1].addr = offset + 4;
	  }
	  break;

	case M88K_PIA_NOTE_SP_ADJUSTMENT:
	  /* A second stack pointer adjustment isn't part of the
             prologue.  */
	  if (cache->sp_offset != 0)
	    return min (pc, end);

	  /* Store stack pointer adjustment.  */
	  cache->sp_offset = -SUBU_OFFSET (insn);
	  break;

	case M88K_PIA_NOTE_FP_ASSIGNMENT:
	  /* A second frame pointer assignment isn't part of the
             prologue.  */
	  if (cache->fp_offset != -1)
	    return min (pc, end);

	  /* Record frame pointer assignment.  */
	  cache->fp_offset = ADDU_OFFSET (insn);
	  break;

	case M88K_PIA_NOTE_BRANCH:
	  /* The branch instruction isn't part of the prologue, but
             the instruction in the delay slot might be.  Limit the
             prologue analysis to the delay slot and record the branch
             instruction as the end of the prologue.  */
	  limit = min (limit, pc + 2 * M88K_INSN_SIZE);
	  end = pc;
	  break;

	case M88K_PIA_NOTE_PROLOGUE_END:
	  return min (pc, end);
	}

      pc += M88K_INSN_SIZE;
    }

  return end;
}

/* An upper limit to the size of the prologue.  */
const int m88k_max_prologue_size = 128 * M88K_INSN_SIZE;

/* Return the address of first real instruction of the function
   starting at PC.  */

static CORE_ADDR
m88k_skip_prologue (CORE_ADDR pc)
{
  struct symtab_and_line sal;
  CORE_ADDR func_start, func_end;

  /* This is the preferred method, find the end of the prologue by
     using the debugging information.  */
  if (find_pc_partial_function (pc, NULL, &func_start, &func_end))
    {
      sal = find_pc_line (func_start, 0);

      if (sal.end < func_end && pc <= sal.end)
	return sal.end;
    }

  return m88k_analyze_prologue (pc, pc + m88k_max_prologue_size, NULL);
}

static CORE_ADDR m88k_frame_saved_pc (struct frame_info *);

static CORE_ADDR
m88k_frame_register (struct frame_info *fi, int regnum)
{
  char buf[4];

  get_saved_register (buf, NULL, NULL, fi, regnum, NULL);
  return extract_unsigned_integer (buf, 4);
}

static void
m88k_init_extra_frame_info (int fromleaf, struct frame_info *fi)
{
  struct m88k_prologue prologue;
  struct m88k_saved_reg saved_regs[M88K_R31_REGNUM + 1];
  CORE_ADDR start_pc, limit, frame_sp, entry_sp, locals_address;
  int regnum;

  if (fi->saved_regs != NULL)
    return;

  if (fi->next != NULL)
    fi->pc = m88k_frame_saved_pc (fi->next);
  limit = fi->pc;
  if (fi->next != NULL && limit != 0)
    limit--;
  start_pc = get_pc_function_start (limit);

  prologue.sp_offset = 0;
  prologue.fp_offset = -1;
  prologue.saved_regs = saved_regs;
  for (regnum = 0; regnum <= M88K_R31_REGNUM; regnum++)
    saved_regs[regnum].addr = -1;
  if (start_pc != 0)
    m88k_analyze_prologue (start_pc,
                          min (limit, start_pc + m88k_max_prologue_size),
                          &prologue);

  /* Calculate the stack pointer used in the prologue.  */
  if (prologue.fp_offset != -1)
    frame_sp = m88k_frame_register (fi, M88K_R30_REGNUM)
      - prologue.fp_offset;
  else
    {
      /* If we know where the return address is saved, we can take a
         solid guess at what the frame pointer should be.  */
      if (saved_regs[M88K_R1_REGNUM].addr != (CORE_ADDR) -1)
        prologue.fp_offset = saved_regs[M88K_R1_REGNUM].addr - 4;
      frame_sp = m88k_frame_register (fi, M88K_R31_REGNUM);
    }

  entry_sp = frame_sp - prologue.sp_offset;
  locals_address = 0;
  if (prologue.fp_offset != -1)
    locals_address = frame_sp + prologue.fp_offset;

  fi->extra_info = (struct frame_extra_info *)
    frame_obstack_alloc (sizeof (struct frame_extra_info));
  fi->extra_info->locals_address = locals_address;

  /* SP is a value in the old frame interface; other entries are addresses.  */
  frame_saved_regs_zalloc (fi);
  for (regnum = M88K_R0_REGNUM; regnum < M88K_R31_REGNUM; regnum++)
    if (saved_regs[regnum].addr != (CORE_ADDR) -1)
      fi->saved_regs[regnum] = frame_sp + saved_regs[regnum].addr;
  fi->saved_regs[M88K_R31_REGNUM] = entry_sp;

  /* Identify SXIP with the return address in R1.  */
  fi->saved_regs[M88K_SXIP_REGNUM] = fi->saved_regs[M88K_R1_REGNUM];
  fi->frame = entry_sp;
}

static void
m88k_frame_init_saved_regs (struct frame_info *fi)
{
  if (fi->saved_regs == NULL)
    m88k_init_extra_frame_info (0, fi);
}

static CORE_ADDR
m88k_frame_chain (struct frame_info *fi)
{
  m88k_frame_init_saved_regs (fi);
  return fi->frame;
}

static CORE_ADDR
m88k_frame_saved_pc (struct frame_info *fi)
{
  m88k_frame_init_saved_regs (fi);
  if (fi->saved_regs[M88K_R1_REGNUM] != 0)
    return m88k_addr_bits_remove
      (read_memory_unsigned_integer (fi->saved_regs[M88K_R1_REGNUM], 4));
  return m88k_addr_bits_remove (m88k_frame_register (fi, M88K_R1_REGNUM));
}

static void
m88k_get_saved_register (char *raw_buffer, int *optimizedp, CORE_ADDR *addrp,
                         struct frame_info *fi, int regnum,
                         enum lval_type *lvalp)
{
  if (fi != NULL && fi->next != NULL
      && regnum >= M88K_SXIP_REGNUM && regnum <= M88K_SFIP_REGNUM)
    {
      CORE_ADDR pc = m88k_frame_saved_pc (fi->next);

      pc += (regnum - M88K_SXIP_REGNUM) * 4;
      if (raw_buffer != NULL)
        store_unsigned_integer (raw_buffer, 4, pc);
      if (optimizedp != NULL)
        *optimizedp = 0;
      if (lvalp != NULL)
        *lvalp = not_lval;
      if (addrp != NULL)
        *addrp = 0;
      return;
    }

  generic_unwind_get_saved_register (raw_buffer, optimizedp, addrp,
                                    fi, regnum, lvalp);
}

static CORE_ADDR
m88k_saved_pc_after_call (struct frame_info *fi)
{
  return m88k_addr_bits_remove (read_register (M88K_R1_REGNUM));
}

static int
m88k_frameless_function_invocation (struct frame_info *fi)
{
  return 0;
}



static CORE_ADDR
m88k_frame_base_address (struct frame_info *fi)
{
  m88k_frame_init_saved_regs (fi);
  return fi->extra_info->locals_address;
}



/* Core file support.  */

/* Supply register REGNUM from the buffer specified by GREGS and LEN
   in the general-purpose register set REGSET to register cache
   REGCACHE.  If REGNUM is -1, do this for all registers in REGSET.  */

static void
m88k_supply_gregset (const struct regset *regset,
		     struct regcache *regcache,
		     int regnum, const void *gregs, size_t len)
{
  const char *regs = gregs;
  int i;

  for (i = 0; i < M88K_NUM_REGS; i++)
    {
      if (regnum == i || regnum == -1)
	regcache_raw_supply (regcache, i, regs + i * 4);
    }
}

/* Motorola 88000 register set.  */

static struct regset m88k_gregset =
{
  NULL,
  m88k_supply_gregset
};

/* Return the appropriate register set for the core section identified
   by SECT_NAME and SECT_SIZE.  */

static const struct regset *
m88k_regset_from_core_section (struct gdbarch *gdbarch,
			       const char *sect_name, size_t sect_size)
{
  if (strcmp (sect_name, ".reg") == 0 && sect_size >= M88K_NUM_REGS * 4)
    return &m88k_gregset;

  return NULL;
}


static struct gdbarch *
m88k_gdbarch_init (struct gdbarch_info info, struct gdbarch_list *arches)
{
  struct gdbarch *gdbarch;

  /* If there is already a candidate, use it.  */
  arches = gdbarch_list_lookup_by_info (arches, &info);
  if (arches != NULL)
    return arches->gdbarch;

  /* Allocate space for the new architecture.  */
  gdbarch = gdbarch_alloc (&info, NULL);

  /* There is no real `long double'.  */
  set_gdbarch_long_double_bit (gdbarch, 64);
  set_gdbarch_long_double_format (gdbarch, &floatformat_ieee_double_big);

  set_gdbarch_num_regs (gdbarch, M88K_NUM_REGS);
  set_gdbarch_register_name (gdbarch, m88k_register_name);
  set_gdbarch_register_virtual_type (gdbarch, m88k_register_type);
  set_gdbarch_register_size (gdbarch, 4);
  set_gdbarch_register_bytes (gdbarch, M88K_NUM_REGS * 4);
  set_gdbarch_max_register_raw_size (gdbarch, 4);
  set_gdbarch_max_register_virtual_size (gdbarch, 4);

  /* Register numbers of various important registers.  */
  set_gdbarch_sp_regnum (gdbarch, M88K_R31_REGNUM);
  set_gdbarch_fp_regnum (gdbarch, M88K_R30_REGNUM);
  set_gdbarch_pc_regnum (gdbarch, M88K_SXIP_REGNUM);
  set_gdbarch_ps_regnum (gdbarch, M88K_EPSR_REGNUM);

  /* Core file support.  */
  set_gdbarch_regset_from_core_section
    (gdbarch, m88k_regset_from_core_section);

  set_gdbarch_print_insn (gdbarch, print_insn_m88k);

  set_gdbarch_skip_prologue (gdbarch, m88k_skip_prologue);

  /* Stack grows downward.  */
  set_gdbarch_inner_than (gdbarch, core_addr_lessthan);

  /* Call dummy code.  */
  set_gdbarch_use_generic_dummy_frames (gdbarch, 0);
  set_gdbarch_call_dummy_location (gdbarch, ON_STACK);
  set_gdbarch_call_dummy_p (gdbarch, 0);
  set_gdbarch_call_dummy_start_offset (gdbarch, 0);
  set_gdbarch_call_dummy_length (gdbarch, 0);
  set_gdbarch_call_dummy_breakpoint_offset_p (gdbarch, 0);
  set_gdbarch_call_dummy_stack_adjust_p (gdbarch, 0);
  set_gdbarch_pc_in_call_dummy (gdbarch, m88k_pc_in_call_dummy);
  set_gdbarch_fix_call_dummy (gdbarch, generic_fix_call_dummy);
  set_gdbarch_push_dummy_frame (gdbarch, m88k_unsupported_call);
  set_gdbarch_pop_frame (gdbarch, m88k_unsupported_call);
  set_gdbarch_store_struct_return (gdbarch, m88k_store_struct_return);

  /* Return value info */
  set_gdbarch_use_struct_convention (gdbarch, m88k_use_struct_convention);
  set_gdbarch_deprecated_extract_return_value (gdbarch,
                                             m88k_extract_return_value);
  set_gdbarch_deprecated_store_return_value (gdbarch, m88k_store_return_value);

  set_gdbarch_addr_bits_remove (gdbarch, m88k_addr_bits_remove);
  set_gdbarch_breakpoint_from_pc (gdbarch, m88k_breakpoint_from_pc);
  set_gdbarch_decr_pc_after_break (gdbarch, 0);
  set_gdbarch_read_pc (gdbarch, m88k_read_pc);
  set_gdbarch_write_pc (gdbarch, m88k_write_pc);

  set_gdbarch_function_start_offset (gdbarch, 0);
  set_gdbarch_frame_args_skip (gdbarch, 0);
  set_gdbarch_frame_num_args (gdbarch, frame_num_args_unknown);
  set_gdbarch_frame_chain (gdbarch, m88k_frame_chain);
  set_gdbarch_frame_chain_valid (gdbarch, generic_func_frame_chain_valid);
  set_gdbarch_frame_saved_pc (gdbarch, m88k_frame_saved_pc);
  set_gdbarch_frame_init_saved_regs (gdbarch, m88k_frame_init_saved_regs);
  set_gdbarch_init_extra_frame_info (gdbarch, m88k_init_extra_frame_info);
  set_gdbarch_frameless_function_invocation
    (gdbarch, m88k_frameless_function_invocation);
  set_gdbarch_frame_args_address (gdbarch, m88k_frame_base_address);
  set_gdbarch_frame_locals_address (gdbarch, m88k_frame_base_address);
  set_gdbarch_saved_pc_after_call (gdbarch, m88k_saved_pc_after_call);
  set_gdbarch_get_saved_register (gdbarch, m88k_get_saved_register);

  /* Hook in ABI-specific overrides, if they have been registered.  */
  gdbarch_init_osabi (info, gdbarch);

  return gdbarch;
}


/* Provide a prototype to silence -Wmissing-prototypes.  */
void _initialize_m88k_tdep (void);

void
_initialize_m88k_tdep (void)
{
  gdbarch_register (bfd_arch_m88k, m88k_gdbarch_init, NULL);
}
