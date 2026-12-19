CC ?= cc
PYTHON ?= python3
CFLAGS ?= -O3
CHECK_FLAGS := -std=c11 -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror
CPPFLAGS += -Iinclude -Ibench
C_SOURCE := src/chassis.c
HEADER := include/chassis.h
BUILD := build

.PHONY: all test test-c test-python sanitize benchmark plots demo clean
all: $(BUILD)/libchassis.so $(BUILD)/test_chassis $(BUILD)/step_timing

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/libchassis.so: $(C_SOURCE) $(HEADER) Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) -fPIC -shared $(C_SOURCE) -o $@ -lm

$(BUILD)/test_chassis: $(C_SOURCE) $(HEADER) tests/test_chassis.c bench/fixture.h Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) $(C_SOURCE) tests/test_chassis.c -o $@ -lm

$(BUILD)/step_timing: $(C_SOURCE) $(HEADER) bench/step_timing.c bench/fixture.h Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) $(C_SOURCE) bench/step_timing.c -o $@ -lm

test-c: $(BUILD)/test_chassis
	$(BUILD)/test_chassis

test-python: $(BUILD)/libchassis.so
	$(PYTHON) -m unittest discover -s tests -p 'test_*.py' -v

test: test-c test-python

sanitize: | $(BUILD)
	$(CC) $(CPPFLAGS) -O1 -g $(CHECK_FLAGS) -fsanitize=address,undefined -fno-omit-frame-pointer $(C_SOURCE) tests/test_chassis.c -o $(BUILD)/test_sanitized -lm
	$(BUILD)/test_sanitized

benchmark: all
	$(PYTHON) -m bench.run

plots:
	$(PYTHON) -m bench.plot

demo: benchmark plots

clean:
	rm -rf $(BUILD)
