CC ?= gcc
CFLAGS ?= -std=c99 -O2 -Wall -Wextra -Werror

UNAME_S := $(shell uname -s 2>/dev/null || echo Windows)

ifeq ($(UNAME_S),Darwin)
    TARGET := libecu_core.dylib
    SHARED_FLAGS := -dynamiclib -fPIC
else ifeq ($(UNAME_S),Linux)
    TARGET := libecu_core.so
    SHARED_FLAGS := -shared -fPIC
else
    TARGET := ecu_core.dll
    SHARED_FLAGS := -shared
endif

.PHONY: all clean

all: $(TARGET)

$(TARGET): ecu_core.c ecu_core.h
	$(CC) $(CFLAGS) $(SHARED_FLAGS) ecu_core.c -o $(TARGET)

clean:
	rm -f libecu_core.dylib libecu_core.so ecu_core.dll *.o
