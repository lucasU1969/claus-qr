# Tests en la PC de la logica sin hardware (como en la practica 7).
#   make -C tests
IDF   ?= $(HOME)/.platformio/packages/framework-espidf@3.50301.0
CJSON := $(IDF)/components/json/cJSON
CFLAGS := -std=c11 -Wall -Wextra -Werror -g -fsanitize=address,undefined \
          -I../esp32/include

all: test_motor_logic test_cmd_parser test_sonar_logic test_bat_logic \
     test_imu_logic test_enc_logic test_speed_ctrl test_fsm_logic \
     test_joy_logic test_backoff test_nav_logic
	./test_motor_logic
	./test_cmd_parser
	./test_sonar_logic
	./test_bat_logic
	./test_imu_logic
	./test_enc_logic
	./test_speed_ctrl
	./test_fsm_logic
	./test_joy_logic
	./test_backoff
	./test_nav_logic

test_motor_logic: test_motor_logic.c ../esp32/src/motor_logic.c
	$(CC) $(CFLAGS) $^ -o $@ -lm

test_cmd_parser: test_cmd_parser.c ../esp32/src/cmd_parser.c $(CJSON)/cJSON.c
	$(CC) $(CFLAGS) -isystem $(CJSON) $^ -o $@ -lm

test_sonar_logic: test_sonar_logic.c ../esp32/src/sonar_logic.c
	$(CC) $(CFLAGS) $^ -o $@

test_bat_logic: test_bat_logic.c ../esp32/src/bat_logic.c
	$(CC) $(CFLAGS) $^ -o $@ -lm

test_imu_logic: test_imu_logic.c ../esp32/src/imu_logic.c
	$(CC) $(CFLAGS) $^ -o $@ -lm

test_enc_logic: test_enc_logic.c ../esp32/src/enc_logic.c
	$(CC) $(CFLAGS) $^ -o $@ -lm

test_speed_ctrl: test_speed_ctrl.c ../esp32/src/speed_ctrl.c ../esp32/src/motor_logic.c
	$(CC) $(CFLAGS) $^ -o $@ -lm

test_fsm_logic: test_fsm_logic.c ../esp32/src/fsm_logic.c
	$(CC) $(CFLAGS) $^ -o $@

test_joy_logic: test_joy_logic.c ../esp32/src/joy_logic.c
	$(CC) $(CFLAGS) $^ -o $@ -lm

test_backoff: test_backoff.c ../esp32/src/backoff.c
	$(CC) $(CFLAGS) $^ -o $@

test_nav_logic: test_nav_logic.c ../esp32/src/nav_logic.c
	$(CC) $(CFLAGS) $^ -o $@ -lm

clean:
	rm -f test_motor_logic test_cmd_parser test_sonar_logic test_bat_logic test_imu_logic test_enc_logic test_speed_ctrl test_fsm_logic test_joy_logic test_backoff test_nav_logic

.PHONY: all clean
