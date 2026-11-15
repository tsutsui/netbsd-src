/* Target-dependent code for Motorola 88000 BSD's.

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
#include "osabi.h"

#include "nbsd-tdep.h"
#include "symtab.h"
#include "symfile.h"
#include "objfiles.h"
#include "solib-svr4.h"

/* NetBSD ELF.  */

static void
m88knbsd_init_abi (struct gdbarch_info info, struct gdbarch *gdbarch)
{
  /* NetBSD ELF uses SVR4-style shared libraries.  */
  set_gdbarch_in_solib_call_trampoline (gdbarch, in_plt_section);
  set_solib_svr4_fetch_link_map_offsets
    (gdbarch, nbsd_ilp32_solib_svr4_fetch_link_map_offsets);
}




/* Provide a prototype to silence -Wmissing-prototypes.  */
void _initialize_m88knbsd_tdep (void);

void
_initialize_m88knbsd_tdep (void)
{
  gdbarch_register_osabi (bfd_arch_m88k, GDB_OSABI_NETBSD_ELF,
                          m88knbsd_init_abi);
}
