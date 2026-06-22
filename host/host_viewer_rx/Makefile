CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra
LDFLAGS ?=
LDLIBS ?= -lusb-1.0

.PHONY: all clean ctrl_roundtrip main

all: ctrl_roundtrip

ctrl_roundtrip: ctrl_roundtrip.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS) $(LDLIBS)

main: main.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS) $(LDLIBS)

clean:
	rm -f ctrl_roundtrip main

