CC ?= cc
PYTHON ?= python3
CFLAGS ?= -O3
CHECK_FLAGS := -std=c11 -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror
CPPFLAGS += -Iinclude -Ibench
C_SOURCE := src/chassis.c
HEADER := include/chassis.h
SIL_SOURCE := src/sil_gateway.c
SIL_HEADER := include/sil_gateway.h
BUILD := build

.PHONY: all test test-c test-python sanitize benchmark sil-benchmark plots sil-plot demo clean
all: $(BUILD)/libchassis.so $(BUILD)/test_chassis $(BUILD)/step_timing $(BUILD)/test_sil $(BUILD)/sil_timing

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/libchassis.so: $(C_SOURCE) $(HEADER) $(SIL_SOURCE) $(SIL_HEADER) Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) -fPIC -shared $(C_SOURCE) $(SIL_SOURCE) -o $@ -lm

$(BUILD)/test_chassis: $(C_SOURCE) $(HEADER) tests/test_chassis.c bench/fixture.h Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) $(C_SOURCE) tests/test_chassis.c -o $@ -lm

$(BUILD)/step_timing: $(C_SOURCE) $(HEADER) bench/step_timing.c bench/fixture.h Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) $(C_SOURCE) bench/step_timing.c -o $@ -lm

$(BUILD)/test_sil: $(C_SOURCE) $(HEADER) $(SIL_SOURCE) $(SIL_HEADER) tests/test_sil.c Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) $(C_SOURCE) $(SIL_SOURCE) tests/test_sil.c -o $@ -lm

$(BUILD)/sil_timing: $(C_SOURCE) $(HEADER) $(SIL_SOURCE) $(SIL_HEADER) bench/sil_timing.c bench/fixture.h Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CHECK_FLAGS) $(C_SOURCE) $(SIL_SOURCE) bench/sil_timing.c -o $@ -lm

test-c: $(BUILD)/test_chassis $(BUILD)/test_sil
	$(BUILD)/test_chassis
	$(BUILD)/test_sil

test-python: $(BUILD)/libchassis.so
	$(PYTHON) -m unittest discover -s tests -p 'test_*.py' -v

test: test-c test-python

sanitize: | $(BUILD)
	$(CC) $(CPPFLAGS) -O1 -g $(CHECK_FLAGS) -fsanitize=address,undefined -fno-omit-frame-pointer $(C_SOURCE) tests/test_chassis.c -o $(BUILD)/test_sanitized -lm
	$(BUILD)/test_sanitized
	$(CC) $(CPPFLAGS) -O1 -g $(CHECK_FLAGS) -fsanitize=address,undefined -fno-omit-frame-pointer $(C_SOURCE) $(SIL_SOURCE) tests/test_sil.c -o $(BUILD)/test_sil_sanitized -lm
	$(BUILD)/test_sil_sanitized

benchmark: all
	$(PYTHON) -m bench.run

sil-benchmark: all
	$(PYTHON) -m bench.sil_benchmark

plots:
	$(PYTHON) -m bench.plot

sil-plot:
	$(PYTHON) -m bench.sil_plot

demo: benchmark plots

clean:
	rm -rf $(BUILD)
