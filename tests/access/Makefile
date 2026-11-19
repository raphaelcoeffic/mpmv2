# Host unit test of src/core/access.c: CRC and hop table against the
# MULTI-Module code and the formula traced in the firmwares (doc/access.md),
# and the two sync words' framing (frame.c) for one RX.
#   make -C tests/access        build and run it
TESTS = access
CODE = $(SRC)/core/access.c $(SRC)/core/frame.c
DEPS = $(SRC)/core/access.h $(SRC)/core/frame.h
INC = -I$(SRC)/core
include ../rules.mk
