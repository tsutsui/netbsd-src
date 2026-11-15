# Target: Motorola m88k running NetBSD ELF
TDEPFILES= m88k-tdep.o m88knbsd-tdep.o corelow.o nbsd-tdep.o \
	solib.o solib-svr4.o
GDB_MULTI_ARCH= GDB_MULTI_ARCH_PURE
