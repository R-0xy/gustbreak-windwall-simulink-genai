CC ?= cc
CFLAGS = -std=c11 -O2 -Wall -Wextra -Werror
LDFLAGS = -lm

TARGET = gustbreak_sil_runner
SRCS = gustbreak_ladrc_c11.c gustbreak_sil_runner.c

all: $(TARGET)

$(TARGET): $(SRCS) gustbreak_ladrc_c11.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) $(LDFLAGS)

clean:
	rm -f $(TARGET) *.o

.PHONY: all clean
