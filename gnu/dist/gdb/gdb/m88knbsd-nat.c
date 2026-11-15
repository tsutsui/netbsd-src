/* Native-dependent code for Motorola 88000 BSD's.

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
#include "inferior.h"
#include "regcache.h"
#include "target.h"

#include <sys/types.h>
#include <sys/ptrace.h>
#include <machine/reg.h>

#include "m88k-tdep.h"
#include "gdbcore.h"

/* Supply the general-purpose registers stored in GREGS to the register cache.  */

static void
m88kbsd_supply_gregset (const void *gregs)
{
  const char *regs = gregs;
  int regnum;

  for (regnum = 0; regnum < M88K_NUM_REGS; regnum++)
    supply_register (regnum, regs + regnum * 4);
}

/* Collect the general-purpose registers from the register cache and store them
   in GREGS.  */

static void
m88kbsd_collect_gregset (void *gregs, int regnum)
{
  char *regs = gregs;
  int i;

  for (i = 0; i < M88K_NUM_REGS; i++)
    {
      if (regnum == -1 || regnum == i)
	regcache_collect (i, regs + i * 4);
    }
}


/* Fetch register REGNUM from the inferior.  If REGNUM is -1, do this
   for all registers.  */

void
fetch_inferior_registers (int regnum)
{
  struct reg regs;

  if (ptrace (PT_GETREGS, PIDGET (inferior_ptid),
	      (PTRACE_ARG3_TYPE) &regs, 0) == -1)
    perror_with_name ("Couldn't get registers");

  m88kbsd_supply_gregset (&regs);
}

/* Store register REGNUM back into the inferior.  If REGNUM is -1, do
   this for all registers.  */

void
store_inferior_registers (int regnum)
{
  struct reg regs;

  if (ptrace (PT_GETREGS, PIDGET (inferior_ptid),
	      (PTRACE_ARG3_TYPE) &regs, 0) == -1)
    perror_with_name ("Couldn't get registers");

  m88kbsd_collect_gregset (&regs, regnum);

  /* GDB 5.3 register assignment does not call the write_pc hook.  */
  if (regnum == M88K_SXIP_REGNUM)
    {
      regs.sxip &= ~3;
      regs.snip = regs.sxip | 2;
      regs.sfip = (regs.sxip + 4) | 2;
    }

  if (ptrace (PT_SETREGS, PIDGET (inferior_ptid),
	      (PTRACE_ARG3_TYPE) &regs, 0) == -1)
    perror_with_name ("Couldn't write registers");

  if (regnum == M88K_SXIP_REGNUM)
    {
      supply_register (M88K_SXIP_REGNUM, &regs.sxip);
      supply_register (M88K_SNIP_REGNUM, &regs.snip);
      supply_register (M88K_SFIP_REGNUM, &regs.sfip);
    }
}


/* Core file support.  */

static void
m88knbsd_fetch_core_registers (char *core_reg_sect, unsigned core_reg_size,
                              int which, CORE_ADDR ignore)
{
  if (which != 0)
    return;
  if (core_reg_size < sizeof (struct reg))
    {
      warning ("Wrong size register set in core file.");
      return;
    }
  m88kbsd_supply_gregset (core_reg_sect);
}

static struct core_fns m88knbsd_core_fns =
{
  bfd_target_unknown_flavour,
  default_check_format,
  default_core_sniffer,
  m88knbsd_fetch_core_registers,
  NULL
};

static struct core_fns m88knbsd_elfcore_fns =
{
  bfd_target_elf_flavour,
  default_check_format,
  default_core_sniffer,
  m88knbsd_fetch_core_registers,
  NULL
};

/* Provide a prototype to silence -Wmissing-prototypes.  */
void _initialize_m88knbsd_nat (void);

void
_initialize_m88knbsd_nat (void)
{
  add_core_fns (&m88knbsd_core_fns);
  add_core_fns (&m88knbsd_elfcore_fns);
}
