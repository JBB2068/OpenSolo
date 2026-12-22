CFLAGS ?= -O2 -Wall -Wextra -Wno-address-of-packed-member -Wno-unused-parameter

all: test_mavlink_frame
	./test_mavlink_frame

test_mavlink_frame: test_mavlink_frame.c ../mavlink_frame.h
	$(CC) $(CFLAGS) -o $@ test_mavlink_frame.c

clean:
	rm -f test_mavlink_frame

.PHONY: all clean
