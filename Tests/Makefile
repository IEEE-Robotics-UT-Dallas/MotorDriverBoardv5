# Host unit tests for the hardware-independent firmware modules.
# Usage: make -C Tests        (native gcc, e.g. WSL)

CORE   := ../CubeIDE\ Project/Core
CFLAGS := -std=c11 -Wall -Wextra -Werror -O1 -I$(CORE)/Inc
SRCS   := test_main.c $(CORE)/Src/battery_guard.c $(CORE)/Src/pid.c $(CORE)/Src/kinematics.c

run: test_runner
	./test_runner

test_runner: $(SRCS)
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lm

clean:
	rm -f test_runner

.PHONY: run clean
